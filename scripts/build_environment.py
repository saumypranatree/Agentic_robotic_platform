"""Environment agent entrypoint: build the scene a robot gets onboarded into.

Run from the Isaac Sim install dir:
    ./python.sh /home/saumy/agentic_robotics/scripts/build_environment.py [--no-table] [--headless]
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))

ap = argparse.ArgumentParser()
ap.add_argument("--no-table", action="store_true")
ap.add_argument("--reference-usd", default=None, help="Optional path to an existing scene USD to reference in")
ap.add_argument("--headless", action="store_true")
args = ap.parse_args()

from agentic_robotics.isaac_app import launch_app  # noqa: E402

app = launch_app(headless=args.headless)

from isaacsim.core.api import World  # noqa: E402

from agentic_robotics.report import write_report  # noqa: E402
from agentic_robotics.scene import build_environment  # noqa: E402

world = World(stage_units_in_meters=1.0)
report = build_environment(world, add_table=not args.no_table, reference_usd=args.reference_usd)

write_report("build_environment", report)

app.close()
