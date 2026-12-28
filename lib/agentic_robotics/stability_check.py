"""Dynamic stability audit for any onboarded arm, with a likely cause per issue.

check_robot_physics (physics_check.py) reads the USD statically. This module
runs the robot: it checks joint state sanity, holds the home pose to measure
drift and jitter, tracks a demo move, and repeats it to measure repeatability.
Report-only: it never changes the robot. Fixes belong in onboarding.py (drives,
placement), controller.py (tracking) or scene.py (table).

Every issue is {"cause", "check", "detail"}; cause is one of
joints | drives | physics | collision | placement | controller.
"""
import numpy as np

from agentic_robotics.physics_check import check_robot_physics
from agentic_robotics.robot_registry import RobotSpec

# Thresholds. Radians, rad/s, N*m fractions.
LIMIT_TOL = 0.02
SETTLE_S = 2.0
MAX_DRIFT = 0.05
MAX_FINAL_VEL = 0.05
MAX_JITTER_RMS_VEL = 0.02
MAX_TRACKING_ERROR = 0.1
MAX_REPEAT_SPREAD = 0.02
SATURATION_FRACTION = 0.95
HOLD_SATURATED_FRACTION = 0.5  # fraction of hold steps above 95% effort that counts as "can't hold the pose"

# physics_check issue text -> cause, first match wins
_PHYSICS_CAUSES = (
    ("geometry floats", "placement"),  # before "joint": its text mentions the joint
    ("collider", "collision"),
    ("collision", "collision"),
    ("stiffness", "drives"),
    ("drive", "drives"),
    ("articulation", "joints"),
    ("anchor", "joints"),
    ("joint", "joints"),
    ("gap", "placement"),
    ("float", "placement"),
    ("sink", "placement"),
    ("support", "placement"),
)


def _cause_of(text: str) -> str:
    low = text.lower()
    for key, cause in _PHYSICS_CAUSES:
        if key in low:
            return cause
    return "physics"


def _issue(issues: list, cause: str, check: str, detail: str) -> None:
    issues.append({"cause": cause, "check": check, "detail": detail})


def _joint_state_checks(controller, spec: RobotSpec, issues: list) -> dict:
    state = controller.get_joint_state()
    pos = np.asarray(state["positions"], dtype=float)
    vel = np.asarray(state["velocities"], dtype=float)
    names = state["joint_names"]
    if len(pos) != len(spec.joints):
        _issue(issues, "joints", "dof_count", f"articulation has {len(pos)} DOF, registry expects {len(spec.joints)}")
    if list(names) != list(spec.joint_names):
        _issue(issues, "joints", "dof_order", f"articulation joints {names} differ from registry {list(spec.joint_names)}")
    if not (np.isfinite(pos).all() and np.isfinite(vel).all()):
        _issue(issues, "physics", "finite_state", "NaN/inf in joint positions or velocities (simulation blew up)")
    elif len(pos) == len(spec.joints):
        lower = np.array([j.lower for j in spec.joints])
        upper = np.array([j.upper for j in spec.joints])
        bad = [spec.joint_names[i] for i in range(len(pos)) if pos[i] < lower[i] - LIMIT_TOL or pos[i] > upper[i] + LIMIT_TOL]
        if bad:
            _issue(issues, "joints", "within_limits", f"joints outside registry limits: {bad}")
    return {"positions": pos.tolist(), "velocities": vel.tolist(), "joint_names": list(names)}


def _hold_checks(controller, spec: RobotSpec, issues: list, render: bool) -> dict:
    """Hold the home pose with gravity feed-forward (as move_to does) and watch."""
    from isaacsim.core.utils.types import ArticulationAction

    art, world = controller.articulation, controller.world
    view = getattr(art, "_articulation_view", art)
    home = np.asarray(spec.home_position, dtype=float)
    effort_limits = np.array([j.effort for j in spec.joints])

    steps = max(1, int(SETTLE_S / controller.physics_dt))
    vels, efforts = [], []
    for _ in range(steps):
        ff = view.get_generalized_gravity_forces()[0]
        art.apply_action(ArticulationAction(joint_positions=home, joint_efforts=ff))
        world.step(render=render)
        vels.append(np.asarray(art.get_joint_velocities(), dtype=float))
        efforts.append(np.abs(np.asarray(art.get_measured_joint_efforts(), dtype=float)))

    vels, efforts = np.array(vels), np.array(efforts)
    final_pos = np.asarray(art.get_joint_positions(), dtype=float)
    drift = np.abs(final_pos - home)
    final_vel = np.abs(vels[-1])
    half = vels[len(vels) // 2:]
    jitter_rms = np.sqrt(np.mean(half**2, axis=0))
    sat_frac = np.mean(efforts > SATURATION_FRACTION * effort_limits, axis=0)
    names = spec.joint_names

    for i in np.where(drift > MAX_DRIFT)[0]:
        _issue(issues, "drives", "hold_drift", f"{names[i]} sits {drift[i]:.3f} rad from home after {SETTLE_S}s hold (limit {MAX_DRIFT})")
    for i in np.where(final_vel > MAX_FINAL_VEL)[0]:
        _issue(issues, "controller", "settled", f"{names[i]} still moving at {final_vel[i]:.3f} rad/s after hold")
    for i in np.where(jitter_rms > MAX_JITTER_RMS_VEL)[0]:
        _issue(issues, "drives", "jitter", f"{names[i]} velocity RMS {jitter_rms[i]:.3f} rad/s while holding (oscillation; check drive damping)")
    for i in np.where(sat_frac > HOLD_SATURATED_FRACTION)[0]:
        _issue(issues, "drives", "hold_effort", f"{names[i]} is above {int(SATURATION_FRACTION * 100)}% of its {effort_limits[i]:g} N*m limit for {sat_frac[i]:.0%} of the hold: the pose is at the torque limit (hardware or limit config)")
    return {
        "drift": drift.tolist(), "final_velocity": final_vel.tolist(), "jitter_rms_velocity": jitter_rms.tolist(),
        "peak_effort": efforts.max(axis=0).tolist(), "saturated_fraction": sat_frac.tolist(),
    }


def _tracking_checks(controller, spec: RobotSpec, issues: list, render: bool, repeats: int) -> dict:
    # Same gentle demo move as run_controller_demo.py.
    target = [spec.home_position[i] + 0.25 * (j.upper - spec.home_position[i]) for i, j in enumerate(spec.joints)]
    names = spec.joint_names
    reached, moves = [], []
    for _ in range(repeats):
        controller.home(duration_s=1.5, render=render)
        m = controller.move_to(target, duration_s=2.5, render=render)
        moves.append(m)
        reached.append(m["reached"])
    last = moves[-1]
    err = np.abs(np.asarray(last["error"]))
    # A joint that cannot follow in one direction may just be pressing on the table (a UR shoulder lift does):
    # try the mirrored move, and only a joint that fails both ways is a tracking problem.
    blocked_one_way: list[str] = []
    if (err > MAX_TRACKING_ERROR).any():
        mirror = [spec.home_position[i] + 0.25 * (j.lower - spec.home_position[i]) for i, j in enumerate(spec.joints)]
        controller.home(duration_s=1.5, render=render)
        back = controller.move_to(mirror, duration_s=2.5, render=render)
        err_back = np.abs(np.asarray(back["error"]))
        both = (err > MAX_TRACKING_ERROR) & (err_back > MAX_TRACKING_ERROR)
        blocked_one_way = [names[i] for i in np.where((err > MAX_TRACKING_ERROR) & ~both)[0]]
        err = np.where(both, err, np.minimum(err, MAX_TRACKING_ERROR))  # tracked in one direction: not a fault
    for i in np.where(err > MAX_TRACKING_ERROR)[0]:
        _issue(issues, "controller", "tracking", f"{names[i]} ends {err[i]:.3f} rad off the demo target in both directions (limit {MAX_TRACKING_ERROR}); if it passes without the table (--no-table) the table is blocking it")
    for i, s in enumerate(last["effort_saturated"]):
        if s:
            _issue(issues, "drives", "move_effort", f"{names[i]} hit its effort limit during the demo move ({last['measured_effort'][i]:.1f} N*m)")
    spread = np.ptp(np.asarray(reached), axis=0) if repeats > 1 else np.zeros(len(spec.joints))
    for i in np.where(spread > MAX_REPEAT_SPREAD)[0]:
        _issue(issues, "controller", "repeatability", f"{names[i]} end pose varies {spread[i]:.3f} rad across {repeats} identical moves")
    return {"target": target, "blocked_one_way": blocked_one_way, "max_error": float(err.max()), "error": last["error"], "measured_effort": last["measured_effort"],
            "effort_saturated": last["effort_saturated"], "repeat_spread": spread.tolist(), "repeats": repeats}


def check_robot_stability(world, stage, controller, spec: RobotSpec, support_prim_path: str | None = None,
                          render: bool = False, repeats: int = 2) -> dict:
    issues: list = []
    report: dict = {"robot": spec.key, "issues": issues}

    physics = check_robot_physics(stage, spec.mount_prim, support_prim_path=support_prim_path)
    report["physics"] = physics
    for text in physics.get("issues", []):
        _issue(issues, _cause_of(str(text)), "physics_check", str(text))

    report["joint_state"] = _joint_state_checks(controller, spec, issues)
    report["hold"] = _hold_checks(controller, spec, issues, render)
    report["tracking"] = _tracking_checks(controller, spec, issues, render, repeats)

    causes = sorted({i["cause"] for i in issues})
    report["causes"] = causes
    report["ok"] = not issues
    return report
