"""Onboarding agent entrypoint: load a robot into Isaac Sim and configure its joints.

Run from the Isaac Sim install dir:
    ./python.sh /home/saumy/agentic_robotics/scripts/onboard_robot.py --robot so101 [--headless]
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

from agentic_robotics.onboarding import onboard_robot  # noqa: E402
from agentic_robotics.report import write_report  # noqa: E402
from agentic_robotics.robot_registry import get_robot  # noqa: E402

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()

spec = get_robot(args.robot)
report, _articulation = onboard_robot(world, spec)
report["robot"] = spec.key
report["display_name"] = spec.display_name

write_report(f"onboard_{spec.key}", report)

app.close()
