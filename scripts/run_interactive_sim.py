"""Interactive agent entrypoint: start Isaac Sim once, leave it running, and
let a robot/scene get built up over time through one dispatch table exposed
on a local HTTP bridge. Front ends: the browser dashboard (dashboard/, served
by the bridge itself), the "isaac-sim" MCP server (scripts/mcp_server.py),
or plain curl -- all call the exact same dispatch functions defined below.

Normally started via `docker compose up` (see README). Bare metal:
    ./python.sh scripts/run_interactive_sim.py [--livestream] [--dashboard-dir DIR] [--port 8765]

Isaac Sim always runs headless here: its native GUI window segfaults inside
the Kit renderer on RTX 50-series (Blackwell) GPUs -- a known, unresolved
NVIDIA issue. --livestream streams the full UI to the dashboard over WebRTC
instead, which never touches the crashing native-window path.
"""

import argparse
import os
import time
import sys
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))

ap = argparse.ArgumentParser()
ap.add_argument("--livestream", action="store_true", help="stream the Isaac Sim UI over WebRTC to the dashboard")
ap.add_argument("--dashboard-dir", default=None, help="built dashboard (dashboard/dist) to serve at http://localhost:PORT/")
ap.add_argument("--port", type=int, default=8765)
ap.add_argument("--bridge-host", default="127.0.0.1")
args = ap.parse_args()

from agentic_robotics.isaac_app import launch_app  # noqa: E402

app = launch_app(headless=True, livestream=args.livestream)

from isaacsim.core.api import World  # noqa: E402

from agentic_robotics import scene_ops  # noqa: E402
from agentic_robotics.controller import ArmController  # noqa: E402
from agentic_robotics.onboarding import onboard_robot  # noqa: E402
from agentic_robotics.report import write_report  # noqa: E402
from agentic_robotics.robot_registry import BUILTIN_KEYS, ROBOTS, get_robot, load_custom_robots  # noqa: E402
from agentic_robotics.physics_check import check_robot_physics  # noqa: E402
from agentic_robotics import agent_loop, camera_view, jobs, motion_check, robot_build  # noqa: E402
from agentic_robotics.stability_check import check_robot_stability  # noqa: E402
from agentic_robotics.scene import TABLE_PATH, build_environment, table_mount_position  # noqa: E402
from isaacsim.core.utils.stage import get_current_stage  # noqa: E402
from agentic_robotics.sim_bridge import BridgeServer  # noqa: E402
from agentic_robotics.steplog import step  # noqa: E402

load_custom_robots()  # robots built from uploads in earlier sessions
world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()

bridge = BridgeServer(host=args.bridge_host, port=args.port, static_dir=args.dashboard_dir)


@dataclass
class _OnboardedRobot:
    articulation: object
    controller: ArmController


onboarded: dict[str, _OnboardedRobot] = {}
running = True
exit_code = 1  # if the loop ends because Isaac itself closed, treat it as a crash -> restart


def _onboard_robot(robot: str, position=None) -> dict:
    # One robot per session: once an arm is picked, the others stay locked
    # out until the session is restarted.
    if onboarded and robot not in onboarded:
        return {"error": f"This session already has '{next(iter(onboarded))}'. Only one robot "
                         "per session -- use Restart simulation to pick a different one."}
    spec = get_robot(robot)
    step(f"Resolved robot '{robot}' from the registry ({len(spec.joint_names)} joints)")
    # Arms always go on a table: create it if missing, mount the base on top.
    if not get_current_stage().GetPrimAtPath(TABLE_PATH).IsValid():
        step("No table in the scene -- creating one for the arm to stand on")
        build_environment(world, add_table=True)
    explicit = bool(position)
    position = list(position) if position else table_mount_position()
    report, articulation = onboard_robot(world, spec, position=position, rest_on=None if explicit else TABLE_PATH)
    spec = spec.in_order(list(articulation.dof_names)) or spec  # limits and home by the sim's joint order
    onboarded[robot] = _OnboardedRobot(articulation=articulation, controller=ArmController(articulation, spec, world))
    return report


def _list_robots() -> dict:
    return {
        "known": sorted(ROBOTS),
        "robots": [{"key": k, "display_name": ROBOTS[k].display_name, "num_dof": ROBOTS[k].num_dof,
                    "custom": k not in BUILTIN_KEYS} for k in sorted(ROBOTS)],
        "onboarded": sorted(onboarded),
    }


def _add_asset(source: str, prim_path: str, position=(0.0, 0.0, 0.0),
                orientation=(1.0, 0.0, 0.0, 0.0), scale=(1.0, 1.0, 1.0)) -> dict:
    return scene_ops.add_asset(world, source, prim_path, tuple(position), tuple(orientation), tuple(scale))


def _add_primitive(shape: str, prim_path: str, position=(0.0, 0.0, 0.0),
                    scale=(1.0, 1.0, 1.0), color=None) -> dict:
    return scene_ops.add_primitive(world, shape, prim_path, tuple(position), tuple(scale), color)


def _build_environment(add_table: bool = True) -> dict:
    return build_environment(world, add_table=add_table)


def _attach_sensor(robot: str, mount_link: str, sensor: str) -> dict:
    return scene_ops.attach_sensor(world, robot, mount_link, sensor)


def _require_onboarded(robot: str) -> _OnboardedRobot | None:
    return onboarded.get(robot)


def _move_to(robot: str, joint_positions, duration_s: float = 2.0) -> dict:
    entry = _require_onboarded(robot)
    if entry is None:
        return {"error": f"'{robot}' has not been onboarded yet in this session. Call onboard_robot first."}
    return entry.controller.move_to(joint_positions, duration_s=duration_s)


def _home(robot: str, duration_s: float = 2.0) -> dict:
    entry = _require_onboarded(robot)
    if entry is None:
        return {"error": f"'{robot}' has not been onboarded yet in this session. Call onboard_robot first."}
    return entry.controller.home(duration_s=duration_s)


def _camera_info(robot: str) -> dict:
    """Does this onboarded robot carry a camera, and which camera prims does it have?"""
    if _require_onboarded(robot) is None:
        return {"error": f"'{robot}' has not been onboarded yet in this session. Call onboard_robot first."}
    return camera_view.info(get_current_stage(), get_robot(robot).mount_prim)


def _view_camera(robot: str, camera: str | None = None) -> dict:
    """Make the streamed viewport look through the robot's camera."""
    if _require_onboarded(robot) is None:
        return {"error": f"'{robot}' has not been onboarded yet in this session. Call onboard_robot first."}
    found = camera_view.view_path(get_current_stage(), get_robot(robot).mount_prim, camera)
    if "error" in found:
        return found
    found["viewport_camera"] = camera_view.show(found["camera"])
    found["pose"] = camera_view.pose(get_current_stage(), found["camera"])
    step(f"Viewing through {found['camera']}" + ("".join(f"; {n}" for n in found["notes"])))
    return found


def _capture_camera(robot: str, camera: str | None = None, label: str | None = None) -> dict:
    """Save a PNG from the robot's camera and check the camera really follows its mount link: its pose relative to
    that link must not change when the arm moves (T_world_camera = T_world_link x T_link_camera)."""
    entry = _require_onboarded(robot)
    if entry is None:
        return {"error": f"'{robot}' has not been onboarded yet in this session. Call onboard_robot first."}
    stage = get_current_stage()
    found = camera_view.view_path(stage, get_robot(robot).mount_prim, camera)
    if "error" in found:
        return found
    cam = found["camera"]
    link = camera_view.mount_frame(stage, cam)
    out = Path(__file__).resolve().parents[1] / "runs" / "captures"
    out.mkdir(parents=True, exist_ok=True)
    result = {"camera": cam, "created": found["created"], "mount_link": link, "pose": camera_view.pose(stage, cam)}
    home = entry.controller.get_joint_state()
    rel0 = camera_view.relative_pose(stage, link, cam) if link else None
    errors = []
    names, pos = home["joint_names"], list(home["positions"])
    for i in sorted({0, min(3, len(pos) - 1)}):  # the base joint and a mid-arm joint, each moved a little
        target = list(pos)
        target[i] += 0.4
        entry.controller.move_to(target, duration_s=2.0)
        if rel0:
            errors.append({"joint": names[i], **camera_view.pose_error(rel0, camera_view.relative_pose(stage, link, cam))})
    entry.controller.move_to(pos, duration_s=2.0)
    result["follows_mount_link"] = errors
    shot = camera_view.capture(cam, str(out / f"{label or robot}.png"))
    result["image"] = shot
    step(f"Captured {cam}: " + (f"{shot['path']} (non-blank: {shot['nonblank']})" if shot.get("ok") else str(shot)))
    return result


def _capture_view(robot: str, label: str | None = None, target: str | None = None, offset: list | None = None) -> dict:
    """A picture of the robot from outside, looking at its camera's mount link (or `target`), saved to runs/captures."""
    if _require_onboarded(robot) is None:
        return {"error": f"'{robot}' has not been onboarded yet in this session. Call onboard_robot first."}
    stage = get_current_stage()
    if target is None:
        found = camera_view.view_path(stage, get_robot(robot).mount_prim, None)
        target = camera_view.mount_frame(stage, found["camera"]) if "camera" in found else None
    if not target:
        return {"error": "no camera or target prim to look at; pass target=<prim path>"}
    out = Path(__file__).resolve().parents[1] / "runs" / "captures"
    out.mkdir(parents=True, exist_ok=True)
    shot = camera_view.capture_external(stage, target, str(out / f"{label or robot}_outside.png"), **({"offset": tuple(offset)} if offset else {}))
    step(f"Outside view of {target}: " + (shot["path"] if shot.get("ok") else str(shot)))
    return {"target": target, "image": shot}


def _view_reset() -> dict:
    return {"camera": camera_view.reset_view()}


def _test_move(robot: str) -> dict:
    """Nudge every joint 0.3 rad one way, then the other if the first is blocked (see motion_check)."""
    entry = _require_onboarded(robot)
    if entry is None:
        return {"error": f"'{robot}' has not been onboarded yet in this session. Call onboard_robot first."}
    state = entry.controller.get_joint_state()
    step(f"Test move: nudging {len(state['positions'])} joints by {motion_check.NUDGE_RAD} rad")
    return motion_check.run(lambda t: entry.controller.move_to(t, duration_s=2.0), entry.controller.home, state)


def _get_joint_state(robot: str) -> dict:
    entry = _require_onboarded(robot)
    if entry is None:
        return {"error": f"'{robot}' has not been onboarded yet in this session. Call onboard_robot first."}
    return entry.controller.get_joint_state()


def _get_scene_state() -> dict:
    return scene_ops.get_scene_state()


def _check_physics(robot: str) -> dict:
    if _require_onboarded(robot) is None:
        return {"error": f"'{robot}' has not been onboarded yet in this session. Call onboard_robot first."}
    spec = get_robot(robot)
    step("Auditing gravity, rigid bodies, colliders, joints and placement")
    result = check_robot_physics(get_current_stage(), spec.mount_prim, support_prim_path=TABLE_PATH)
    step(f"Checked {len(result['links'])} links, {len(result['joints'])} joints: "
         + ("no issues" if result["ok"] else f"{len(result['issues'])} issue(s)"))
    return result


def _check_stability(robot: str) -> dict:
    entry = _require_onboarded(robot)
    if entry is None:
        return {"error": f"'{robot}' has not been onboarded yet in this session. Call onboard_robot first."}
    spec = get_robot(robot)
    spec = spec.in_order(entry.controller.get_joint_state()["joint_names"]) or spec  # same order the controller uses
    step("Stability audit: joint state, hold drift/jitter, demo-move tracking, repeatability (the arm will move)")
    result = check_robot_stability(world, get_current_stage(), entry.controller, spec, support_prim_path=TABLE_PATH, render=True)
    step("Stability: " + ("no issues" if result["ok"] else f"{len(result['issues'])} issue(s), likely cause(s): {', '.join(result['causes'])}"))
    return result


def _inspect_upload(upload_id: str, urdf: str | None = None) -> dict:
    try:
        return robot_build.inspect_upload(upload_id, urdf)
    except robot_build.BuildError as exc:
        return {"error": str(exc)}


def _build_robot(upload_id: str, key: str, display_name: str, mount_link: str | None = None, urdf: str | None = None,
                 camera_usd: str | None = None, replace_gripper: bool = False,
                 xyz: str = "0 0 0", rpy: str = "0 0 0", camera_urdf: str | None = None,
                 auto_place: bool = True, camera_mass_kg: float | None = None) -> dict:
    """URDF upload (+ camera USD) -> registered robot with a final USD. Refuses
    to overwrite a robot that is on the stage right now."""
    if key in onboarded:
        return {"error": f"'{key}' is on the stage now; restart the simulation before rebuilding it"}
    try:
        return robot_build.build_robot(upload_id=upload_id, key=key, display_name=display_name,
                                       mount_link=mount_link, urdf=urdf, camera_usd=camera_usd,
                                       replace_gripper=replace_gripper, xyz=xyz, rpy=rpy,
                                       camera_urdf=camera_urdf, auto_place=auto_place, camera_mass_kg=camera_mass_kg)
    except (robot_build.BuildError, robot_build.UrdfError) as exc:
        return {"error": str(exc)}


def _usd_companions(path) -> list[str]:
    """Every file a USD pulls in (sublayers, references, textures), as absolute paths."""
    from pxr import UsdUtils
    layers, assets, _missing = UsdUtils.ComputeAllDependencies(str(path))
    return [layer.realPath for layer in layers if layer.realPath] + [str(a) for a in assets]


def _import_path(path: str, kind: str, upload_id: str | None = None) -> dict:
    """Copy a robot folder or camera from a path on the user's machine into an upload (see upload.import_path)."""
    from agentic_robotics import upload
    first = upload_id is None
    if first:
        upload_id = f"u{int(time.time() * 1000):x}"
    try:
        out = upload.import_path(upload_id, path, kind, host_home=os.environ.get("HOST_HOME", ""), companions=_usd_companions)
    except upload.UploadError as exc:
        if first:
            upload.delete_upload(upload_id)  # nothing half-imported is left behind
        return {"error": str(exc)}
    upload.open_permissions(upload.upload_dir(upload_id))
    step(f"Imported {kind} from {path}: {out['files']} file(s)")
    return out


def _submit_job(upload_id: str, camera: str | None = None, xyz: str = "0 0 0", rpy: str = "0 0 0",
                mount_mode: str = "end_effector", mount_link: str | None = None, auto_place: bool = True,
                replace_gripper: bool = False, camera_mass_kg: float | None = None) -> dict:
    """Queue the agent pipeline (a host watcher runs the orchestrator agent) for an uploaded
    robot, with an optional camera (none = the plain robot). Everything the agents are told is validated here,
    not taken from the browser."""
    if onboarded:
        return {"error": f"'{next(iter(onboarded))}' is on the stage; the pipeline needs an empty session "
                         "(one robot per session). Use Restart simulation first."}
    try:
        info = robot_build.inspect_upload(upload_id)
    except robot_build.BuildError as exc:
        return {"error": str(exc)}
    kind, mount = None, {"mode": "end_effector"}
    if camera:
        kinds = {"usd": info["camera_usd_candidates"], "urdf": info["camera_urdf_candidates"]}
        kind = next((k for k, files in kinds.items() if camera in files), None)
        if kind is None:
            return {"error": f"camera {camera!r} is not in the upload; found {kinds}"}
        try:
            offset = [float(v) for v in str(xyz).split()]
            assert len(offset) == 3 and all(abs(v) <= 1.0 for v in offset)
        except (ValueError, AssertionError):
            return {"error": f"offset must be three numbers in metres, each within 1 m (x y z), not {xyz!r}"}
        xyz = " ".join(f"{v:g}" for v in offset)
        if mount_mode not in ("end_effector", "link"):
            return {"error": f"mount_mode must be 'end_effector' or 'link', not {mount_mode!r}"}
        if mount_mode == "link" and mount_link not in info["links"]:
            return {"error": f"link {mount_link!r} is not in the robot; links: {info['links']}"}
        mount = {"mode": mount_mode, **({"link": mount_link} if mount_mode == "link" else {})}
        if camera_mass_kg is not None:
            try:
                assert kind == "usd" and 0 < float(camera_mass_kg) <= robot_build.MAX_CAMERA_MASS_KG
            except (AssertionError, TypeError, ValueError):
                return {"error": f"camera mass must be a number above 0 and at most {robot_build.MAX_CAMERA_MASS_KG} kg, "
                                 "and only applies to a camera USD (a camera URDF carries its own mass)"}
    else:
        xyz, rpy = "0 0 0", "0 0 0"  # nothing to place
        replace_gripper, camera_mass_kg = False, None
    key = jobs.unique_key(info["suggested_key"], set(ROBOTS))
    job = jobs.new_job(upload_id, {"kind": kind, "path": camera} if camera else None, key, info.get("robot") or key, xyz, rpy, mount=mount, auto_place=bool(auto_place),
                        replace_gripper=bool(replace_gripper), camera_mass_kg=camera_mass_kg)
    return {"job_id": job["id"], "robot_key": key, "camera_kind": kind}  # kind None: no camera


def _job_status(job_id: str) -> dict:
    try:
        job = jobs.read_job(job_id)
    except jobs.JobError as exc:
        return {"error": str(exc)}
    return {**job, "log": jobs.tail_log(job_id)}


def _agent_build(args: dict, call_tool) -> dict:
    """Runs on the HTTP thread (see BridgeServer.register_threaded)."""
    if not args.get("upload_id"):
        return {"error": "upload_id is required"}
    return agent_loop.run(str(args["upload_id"]), str(args.get("request", "")), call_tool,
                          model=args.get("model") or None, base_url=args.get("base_url") or None)


def _shutdown() -> dict:
    """Restart: exit non-zero so docker-compose's on-failure policy relaunches us."""
    global running, exit_code
    running = False
    exit_code = 1
    return {"shutdown": True}


def _exit() -> dict:
    """Exit for good: exit code 0 is not restarted by `restart: on-failure`."""
    global running, exit_code
    running = False
    exit_code = 0
    return {"exit": True}


for name, fn in {
    "onboard_robot": _onboard_robot,
    "list_robots": _list_robots,
    "add_asset": _add_asset,
    "add_primitive": _add_primitive,
    "build_environment": _build_environment,
    "attach_sensor": _attach_sensor,
    "move_to": _move_to,
    "home": _home,
    "get_joint_state": _get_joint_state,
    "get_scene_state": _get_scene_state,
    "check_physics": _check_physics,
    "check_stability": _check_stability,
    "inspect_upload": _inspect_upload,
    "build_robot": _build_robot,
    "import_path": _import_path,
    "test_move": _test_move,
    "camera_info": _camera_info,
    "view_camera": _view_camera,
    "view_reset": _view_reset,
    "capture_camera": _capture_camera,
    "capture_view": _capture_view,
    "submit_job": _submit_job,
    "job_status": _job_status,
    "shutdown": _shutdown,
    "exit": _exit,
}.items():
    bridge.register(name, fn)

bridge.register_threaded("agent_build", _agent_build)
bridge.start()

write_report("interactive_session", {
    "status": "ready",
    "port": args.port,
    "livestream": args.livestream,
    "dashboard": bool(args.dashboard_dir),
})

while app.is_running() and running:
    bridge.poll()
    world.step(render=True)

bridge.shutdown()
# Not app.close(): it terminates the process with exit code 0 itself, which
# would make Restart and Exit indistinguishable to docker's on-failure policy.
# The process dying releases the GPU and ports.
sys.stdout.flush()
sys.stderr.flush()
os._exit(exit_code)
