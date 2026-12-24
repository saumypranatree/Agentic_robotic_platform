"""Reusable joint-space arm controller.

One class, driven entirely by a RobotSpec, controls any onboarded arm (SO-101,
reBot RS, or anything else added to robot_registry.py) the same way: clamp
the requested target to that robot's own joint limits, then move to it along
a minimum-jerk (smooth S-curve) trajectory spread over many physics steps.

That second part is not cosmetic: commanding a PD-driven joint straight to a
large new target in a single step produced a ~149 N*m torque spike on
reBot's joint 2 against its 36 N*m limit (see robot_registry.py). A
minimum-jerk ramp has zero velocity and acceleration at both ends, so the
position error -- and therefore the commanded torque -- starts and ends at
zero instead of jumping.
"""
import numpy as np

from agentic_robotics.steplog import step

from agentic_robotics.robot_registry import RobotSpec


def _min_jerk_scale(t: np.ndarray) -> np.ndarray:
    """0->1 S-curve with zero velocity/acceleration at both ends."""
    t = np.clip(t, 0.0, 1.0)
    return 10 * t**3 - 15 * t**4 + 6 * t**5


class ArmController:
    def __init__(self, articulation, spec: RobotSpec, world, physics_dt: float = 1.0 / 60.0):
        self.articulation = articulation
        self.spec = spec
        self.world = world
        self.physics_dt = physics_dt

    def get_joint_state(self) -> dict:
        return {
            "positions": self.articulation.get_joint_positions().tolist(),
            "velocities": self.articulation.get_joint_velocities().tolist(),
            "joint_names": list(self.articulation.dof_names),
            "lower": [j.lower for j in self.spec.joints],
            "upper": [j.upper for j in self.spec.joints],
            "units": [j.unit for j in self.spec.joints],
        }

    def _clamp(self, target: np.ndarray) -> np.ndarray:
        lower = np.array([j.lower for j in self.spec.joints])
        upper = np.array([j.upper for j in self.spec.joints])
        clamped = np.clip(target, lower, upper)
        if not np.allclose(clamped, target):
            out_of_range = {
                self.spec.joint_names[i]: (float(target[i]), float(clamped[i]))
                for i in range(len(target))
                if not np.isclose(clamped[i], target[i])
            }
            print(f"[ArmController] clamped out-of-range targets for {self.spec.key}: {out_of_range}")
        return clamped

    def move_to(self, target_positions, duration_s: float = 2.0, render: bool = True,
                gravity_compensation: bool = True) -> dict:
        from isaacsim.core.utils.types import ArticulationAction

        target = self._clamp(np.asarray(target_positions, dtype=float))
        start = np.asarray(self.articulation.get_joint_positions(), dtype=float)

        # Position-PD alone stalls out for any joint whose static holding
        # torque (gravity) is a large fraction of its own effort limit --
        # more gain can't fix that once the drive is already saturated
        # (confirmed on reBot RS: joint3/4 clip exactly at their 36/14 N*m
        # limits regardless of a 10x gain change). Feeding the articulation's
        # own gravity torque forward lets the PD term focus on tracking
        # error instead of also fighting gravity, so it saturates later.
        view = getattr(self.articulation, "_articulation_view", self.articulation)

        num_steps = max(1, int(duration_s / self.physics_dt))
        step(f"Moving {self.spec.key} to target over {duration_s}s ({num_steps} physics steps, gravity compensation {'on' if gravity_compensation else 'off'})")
        for i in range(1, num_steps + 1):
            s = _min_jerk_scale(np.array([i / num_steps]))[0]
            waypoint = start + (target - start) * s
            gravity_ff = view.get_generalized_gravity_forces()[0] if gravity_compensation else None
            self.articulation.apply_action(ArticulationAction(joint_positions=waypoint, joint_efforts=gravity_ff))
            self.world.step(render=render)

        final = np.asarray(self.articulation.get_joint_positions(), dtype=float)
        step(f"Reached target, max joint error {float(np.max(np.abs(final - target))):.4f} rad")
        effort_limits = np.array([j.effort for j in self.spec.joints])
        measured_effort = np.abs(np.asarray(self.articulation.get_measured_joint_efforts(), dtype=float))
        return {
            "target": target.tolist(),
            "reached": final.tolist(),
            "error": (final - target).tolist(),
            "max_error": float(np.max(np.abs(final - target))),
            "measured_effort": measured_effort.tolist(),
            # within 5% of its own limit -> likely torque-saturated, not under-tuned
            "effort_saturated": (measured_effort > 0.95 * effort_limits).tolist(),
            "steps": num_steps,
        }

    def home(self, duration_s: float = 2.0, render: bool = True) -> dict:
        return self.move_to(self.spec.home_position, duration_s=duration_s, render=render)
