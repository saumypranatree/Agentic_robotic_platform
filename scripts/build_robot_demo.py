"""One-shot version of the dashboard's "Add robot" button, for testing and CI.

Takes an upload folder (robot URDF + meshes, optional camera USD), builds the
final USD, then onboards the new robot, moves it and runs the stability check.
Run with Isaac's python, with the sim container stopped (one GPU user at a time):

    ./python.sh scripts/build_robot_demo.py --robot-dir urdf/agilex-piper-urdf/agilex-piper \
        --camera-usd /path/camera.usd --key piper_cam --mount-link link6 [--replace-gripper] --headless
"""
import argparse
import io
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))

ap = argparse.ArgumentParser()
ap.add_argument("--robot-dir", required=True, help="folder with the URDF and its meshes")
ap.add_argument("--camera-usd", help="camera USD file")
ap.add_argument("--key", required=True)
ap.add_argument("--mount-link", required=True)
ap.add_argument("--xyz", default="0 0 0")
ap.add_argument("--rpy", default="0 0 0")
ap.add_argument("--replace-gripper", action="store_true")
ap.add_argument("--headless", action="store_true")
args = ap.parse_args()

from agentic_robotics.isaac_app import launch_app  # noqa: E402

app = launch_app(headless=args.headless)

from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.utils.stage import get_current_stage  # noqa: E402

from agentic_robotics import robot_build, upload  # noqa: E402
from agentic_robotics.controller import ArmController  # noqa: E402
from agentic_robotics.onboarding import onboard_robot  # noqa: E402
from agentic_robotics.report import write_report  # noqa: E402
from agentic_robotics.robot_registry import get_robot  # noqa: E402
from agentic_robotics.scene import TABLE_PATH, build_environment, table_mount_position  # noqa: E402
from agentic_robotics.stability_check import check_robot_stability  # noqa: E402

result: dict = {"args": vars(args)}
try:
    # Reproduce what the dashboard does: push every file through the upload rules.
    upload_id = f"demo_{args.key}"
    upload.delete_upload(upload_id)
    robot_dir = Path(args.robot_dir).resolve()
    for f in sorted(robot_dir.rglob("*")):
        if f.is_file() and f.suffix.lower() in upload.ALLOWED_EXT:
            data = f.read_bytes()
            upload.save_stream(upload_id, f"{robot_dir.name}/{f.relative_to(robot_dir)}", io.BytesIO(data), len(data))
    camera_rel = None
    if args.camera_usd:
        cam = Path(args.camera_usd).resolve()
        camera_rel = f"camera/{cam.name}"
        data = cam.read_bytes()
        upload.save_stream(upload_id, camera_rel, io.BytesIO(data), len(data))

    result["inspect"] = robot_build.inspect_upload(upload_id)
    result["build"] = robot_build.build_robot(
        upload_id=upload_id, key=args.key, display_name=args.key, mount_link=args.mount_link,
        camera_usd=camera_rel, replace_gripper=args.replace_gripper, xyz=args.xyz, rpy=args.rpy)

    world = World(stage_units_in_meters=1.0)
    build_environment(world, add_table=True)
    spec = get_robot(args.key)
    onboard_report, articulation = onboard_robot(world, spec, position=table_mount_position(), rest_on=TABLE_PATH)
    for _ in range(60):
        world.step(render=False)
    result["onboarding"] = onboard_report
    controller = ArmController(articulation, spec, world)
    result["stability"] = check_robot_stability(world, get_current_stage(), controller, spec,
                                                support_prim_path=TABLE_PATH, repeats=1)
    result["ok"] = True
except Exception as exc:  # noqa: BLE001 -- the report must say what failed, then close the app
    import traceback

    result["ok"] = False
    result["error"] = f"{type(exc).__name__}: {exc}"
    result["traceback"] = traceback.format_exc()
write_report(f"build_robot_{args.key}", result)
app.close()
