"""Physics-check agent entrypoint: onboard a robot onto the table and audit
its physics setup (gravity, rigid bodies/mass, colliders, joint drives, world
anchoring, resting on the table). Same checker for any robot in
robot_registry.py -- it works from the USD prim subtree alone.

Run from the Isaac Sim install dir:
    ./python.sh /home/saumy/agentic_robotics/scripts/check_robot_physics.py --robot so101 [--headless]
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))

ap = argparse.ArgumentParser()
ap.add_argument("--robot", required=True, choices=["so101", "rebot_rs", "rebot_rs_new"])
ap.add_argument("--headless", action="store_true")
args = ap.parse_args()

from agentic_robotics.isaac_app import launch_app  # noqa: E402

app = launch_app(headless=args.headless)

from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.utils.stage import get_current_stage  # noqa: E402

from agentic_robotics.onboarding import onboard_robot  # noqa: E402
from agentic_robotics.physics_check import check_robot_physics  # noqa: E402
from agentic_robotics.report import write_report  # noqa: E402
from agentic_robotics.robot_registry import get_robot  # noqa: E402
from agentic_robotics.scene import TABLE_PATH, build_environment, table_mount_position  # noqa: E402

world = World(stage_units_in_meters=1.0)
build_environment(world, add_table=True)

spec = get_robot(args.robot)
onboard_report, _articulation = onboard_robot(world, spec, position=table_mount_position(), rest_on=TABLE_PATH)

for _ in range(60):
    world.step(render=False)

report = {
    "robot": spec.key,
    "onboarding": onboard_report,
    "physics": check_robot_physics(get_current_stage(), spec.mount_prim, support_prim_path=TABLE_PATH),
}
write_report(f"physics_check_{spec.key}", report)

app.close()
