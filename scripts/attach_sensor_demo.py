"""attach-to-robot skill entrypoint: add a wrist-mount link+joint to a
robot's URDF, re-import it, and attach a functional camera or lidar prim
at the new mount point. Proves the general urdf_edit.py + usd_sensor.py
path on a robot that doesn't already have a sensor (SO-101 by default),
rather than only the one-off reBot RS case.

Run from the Isaac Sim install dir:
    ./python.sh /home/saumy/agentic_robotics/scripts/attach_sensor_demo.py \
        --robot so101 --mount-link wrist_link --sensor camera --headless
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))

ap = argparse.ArgumentParser()
ap.add_argument("--robot", required=True, choices=["so101", "rebot_rs", "rebot_rs_new"])
ap.add_argument("--mount-link", required=True, help="existing URDF link to attach the sensor near, e.g. wrist_link")
ap.add_argument("--sensor", required=True, choices=["camera", "lidar"])
ap.add_argument("--headless", action="store_true")
args = ap.parse_args()

from agentic_robotics.isaac_app import launch_app  # noqa: E402

app = launch_app(headless=args.headless)

from isaacsim.core.api import World  # noqa: E402

from agentic_robotics import scene_ops  # noqa: E402
from agentic_robotics.report import write_report  # noqa: E402
from agentic_robotics.scene import build_environment  # noqa: E402

world = World(stage_units_in_meters=1.0)
build_environment(world, add_table=False)

report = scene_ops.attach_sensor(world, args.robot, args.mount_link, args.sensor)
write_report(f"attach_{args.sensor}_{args.robot}", report)

app.close()
