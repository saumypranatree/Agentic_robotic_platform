"""Robot-validation entrypoint: onboard a robot onto the table and run the
dynamic stability audit (joint state, hold drift/jitter, tracking, repeatability,
plus the static physics check). Report-only; writes runs/stability_<key>.json.

Run from the Isaac Sim install dir:
    ./python.sh /home/saumy/agentic_robotics/scripts/check_robot_stability.py --robot so101 [--headless] [--no-table]
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))

ap = argparse.ArgumentParser()
ap.add_argument("--robot", required=True, choices=["so101", "rebot_rs", "rebot_rs_new"])
ap.add_argument("--headless", action="store_true")
ap.add_argument("--no-table", action="store_true", help="onboard at the world origin like run_controller_demo.py")
ap.add_argument("--repeats", type=int, default=2)
args = ap.parse_args()

from agentic_robotics.isaac_app import launch_app  # noqa: E402

app = launch_app(headless=args.headless)

from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.utils.stage import get_current_stage  # noqa: E402

from agentic_robotics.controller import ArmController  # noqa: E402
from agentic_robotics.onboarding import onboard_robot  # noqa: E402
from agentic_robotics.report import write_report  # noqa: E402
from agentic_robotics.robot_registry import get_robot  # noqa: E402
from agentic_robotics.scene import TABLE_PATH, build_environment, table_mount_position  # noqa: E402
from agentic_robotics.stability_check import check_robot_stability  # noqa: E402

world = World(stage_units_in_meters=1.0)
build_environment(world, add_table=not args.no_table)

spec = get_robot(args.robot)
if args.no_table:
    onboard_report, articulation = onboard_robot(world, spec)
    support = None
else:
    onboard_report, articulation = onboard_robot(world, spec, position=table_mount_position(), rest_on=TABLE_PATH)
    support = TABLE_PATH

for _ in range(60):
    world.step(render=False)

controller = ArmController(articulation, spec, world)
report = {
    "robot": spec.key,
    "table": not args.no_table,
    "onboarding": onboard_report,
    "stability": check_robot_stability(world, get_current_stage(), controller, spec, support_prim_path=support, repeats=args.repeats),
}
write_report(f"stability_{spec.key}{'_notable' if args.no_table else ''}", report)

app.close()
