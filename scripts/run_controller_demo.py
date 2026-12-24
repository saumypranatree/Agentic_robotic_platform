"""Controller agent entrypoint: onboard a robot into an environment and move
it through a short, limit-respecting demo trajectory.

This is the reusable control framework exercised end to end -- the same
ArmController class drives any robot in robot_registry.py.

Run from the Isaac Sim install dir:
    ./python.sh /home/saumy/agentic_robotics/scripts/run_controller_demo.py --robot rebot_rs [--headless]
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))

ap = argparse.ArgumentParser()
ap.add_argument("--robot", required=True, choices=["so101", "rebot_rs", "rebot_rs_new"])
ap.add_argument("--no-table", action="store_true")
ap.add_argument("--headless", action="store_true")
args = ap.parse_args()

from agentic_robotics.isaac_app import launch_app  # noqa: E402

app = launch_app(headless=args.headless)

from isaacsim.core.api import World  # noqa: E402

from agentic_robotics.controller import ArmController  # noqa: E402
from agentic_robotics.onboarding import onboard_robot  # noqa: E402
from agentic_robotics.report import write_report  # noqa: E402
from agentic_robotics.robot_registry import get_robot  # noqa: E402
from agentic_robotics.scene import build_environment  # noqa: E402

world = World(stage_units_in_meters=1.0)
scene_report = build_environment(world, add_table=not args.no_table)

spec = get_robot(args.robot)
onboard_report, articulation = onboard_robot(world, spec)

controller = ArmController(articulation, spec, world)

# A gentle, limit-respecting demo move: 25% of the way from home toward each
# joint's upper limit, then back home. Exercises every joint without
# approaching any effort/position limit.
demo_target = [
    spec.home_position[i] + 0.25 * (j.upper - spec.home_position[i])
    for i, j in enumerate(spec.joints)
]

demo_report = {
    "home_1": controller.home(duration_s=1.5),
    "move_to_demo_target": controller.move_to(demo_target, duration_s=2.5),
    "home_2": controller.home(duration_s=1.5),
}

report = {
    "robot": spec.key,
    "display_name": spec.display_name,
    "scene": scene_report,
    "onboarding": onboard_report,
    "controller_demo": demo_report,
}

write_report(f"controller_demo_{spec.key}", report)

app.close()
