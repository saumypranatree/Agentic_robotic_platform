---
name: robot-onboard
description: Use this skill to bring a new robot arm into Isaac Sim -- load or import its model as USD and configure its joint drives. Use when someone says "onboard <robot>", "bring the <robot> arm into Isaac Sim", "load the SO-101", "import the reBot arm", or asks to add a new robot to the platform's robot catalog (lib/agentic_robotics/robot_registry.py).
---

# Robot onboarding

## Overview

Loads a robot arm into an Isaac Sim stage and wraps it as a controllable
articulation: if the robot already has a USD asset, references it directly;
otherwise imports its URDF through Isaac Sim's URDF importer
(`merge_fixed_joints=False`, matching the recipe already proven on this
robot catalog) and saves the result as a reusable USD. Either way it ends by
configuring PD joint drives sized to each joint's own effort limit.

This is read-only with respect to the robot's own model files (URDF/meshes
are never modified) and additive with respect to the repo (a generated USD
is written once, under `usd/robots/<key>/`, and reused on every later run).

## When to use it

- "Onboard SO-101" / "bring the reBot arm into Isaac Sim"
- Adding a brand-new robot: first add a `RobotSpec` entry to
  `lib/agentic_robotics/robot_registry.py` (joint names, limits, URDF or USD
  path), then run this skill against that key -- no other code changes
  needed.

## Steps

1. Know the robot's registry key (`so101` or `rebot_rs` today -- see
   `lib/agentic_robotics/robot_registry.py` for the full list and to add
   more).
2. Run, from the Isaac Sim install directory:
   ```bash
   cd /home/saumy/isaacsim
   ./python.sh /home/saumy/agentic_robotics/scripts/onboard_robot.py --robot <key> --headless
   ```
   Drop `--headless` to watch it happen in the Isaac Sim GUI.
3. Read the JSON report between `REPORT_JSON_START` / `REPORT_JSON_END` in
   stdout. Check `dof_match_expected: true` -- if false, the robot's URDF
   joint names/order don't match what's recorded in `robot_registry.py` and
   that entry needs correcting before trusting the controller skill with it.
4. First run for a URDF-only robot will also take longer because Isaac Sim
   builds its shader cache on first launch (one-time, a few minutes); later
   runs are fast.

## Guardrails

- Never edits the source URDF/mesh files.
- Never overwrites an existing generated USD silently -- if
  `usd/robots/<key>/` already has one, that's used as-is; delete it first if
  you want to force a re-import.
