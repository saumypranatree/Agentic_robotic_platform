---
name: arm-control
description: Use this skill to move an onboarded robot arm through joint-space targets using the platform's reusable controller (lib/agentic_robotics/controller.py). Use when someone says "move the <robot> to <pose>", "run the controller demo", "home the arm", or asks to control a robot that's already been onboarded.
---

# Arm control

## Overview

One `ArmController` class controls any robot in the catalog
(`lib/agentic_robotics/robot_registry.py`) the same way: it clamps any
requested joint target to that robot's own position limits, then moves to it
along a minimum-jerk trajectory spread over many physics steps -- never a
single discontinuous jump. That matters concretely: a single-step position
command to the reBot RS USD drove its joint 2 to about 149 N*m against a
36 N*m limit; the smooth ramp keeps commanded torque near zero at both ends
of the move instead.

This is sim-only today (drives an Isaac Sim `Articulation`). Real-hardware
control would plug in behind the same `move_to`/`home`/`get_joint_state`
interface as a separate backend -- not built yet, and out of scope for now.

## When to use it

- "Run the controller demo on SO-101" / "move the reBot arm"
- Validating a newly onboarded robot actually articulates correctly.

## Steps

1. The robot must already have a `RobotSpec` in
   `lib/agentic_robotics/robot_registry.py` (onboarding happens
   automatically as part of this script -- no need to run the onboarding
   skill first).
2. Run, from the Isaac Sim install directory:
   ```bash
   cd /home/saumy/isaacsim
   ./python.sh /home/saumy/agentic_robotics/scripts/run_controller_demo.py --robot <key> --headless
   ```
3. Read the JSON report (also saved to
   `runs/controller_demo_<key>.json`). Check `max_error` in each move's
   result is small (sub-degree) and that no `clamped out-of-range targets`
   warning was printed.
4. To drive custom targets rather than the canned demo, import
   `ArmController` directly in a new script: `controller.move_to([...],
   duration_s=2.0)`. Positions are radians, in the joint order given by
   `spec.joint_names`.

## Guardrails

- Targets are always clamped to the robot's registered joint limits before
  moving; out-of-range requests are logged, not silently dropped or raised.
- Moves are always interpolated (minimum-jerk), never single-step jumps.
