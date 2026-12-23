---
name: robot-stability
description: Use this skill to validate an onboarded robot arm dynamically and diagnose what is wrong with it -- joint state and limits, drift/jitter while holding a pose, effort saturation, demo-move tracking error, repeatability, plus the static physics audit. Use when someone says "validate the robot", "is it stable", "what is wrong with the robot", "why does the arm miss its target", or after onboarding or changing the controller, drives or scene.
---

# Robot stability check

`lib/agentic_robotics/stability_check.py` runs the robot and reports `issues`,
each tagged with a likely `cause`: `joints | drives | physics | collision |
placement | controller`. It reuses `physics_check.check_robot_physics` for the
static part and `ArmController` for the dynamic part, and works for any robot
in `robot_registry.py` (no per-robot branches).

## Checks

| Check | Measures | Typical cause when it fails |
|---|---|---|
| joint state | DOF count/order vs registry, NaN, positions outside limits | joints / physics |
| hold | drift from home, final velocity, velocity RMS (jitter), time at >95% effort over a 2 s hold | drives / controller |
| tracking | per-joint error after the demo move, effort saturation | controller / drives |
| repeatability | end-pose spread over identical moves | controller |
| physics_check | gravity, mass, colliders, drives, anchoring, placement | as tagged |

Thresholds are constants at the top of `stability_check.py`.

## Steps

- **Live session:** `check_stability` MCP tool or `{"action": "check_stability", "args": {"robot": "<key>"}}` on the bridge. The robot must be onboarded, and it will move.
- **One-shot** (stop Docker first, one GPU user at a time), from the Isaac Sim install dir:
  ```bash
  ./python.sh /home/saumy/agentic_robotics/scripts/check_robot_stability.py --robot <key> --headless [--no-table]
  ```
  Read `runs/stability_<key>.json`; trust the file, not stdout.

## Isolating a cause

Run once with the table and once with `--no-table`. If tracking fails only
with the table, the table is blocking the joint (collision/placement), not
the controller or drives. Known case: SO-101's gripper ends 0.417 rad off the
demo target on the table and 0.066 rad without it.

## Guardrails

- Report-only. Fixes belong in `onboarding.py` (drives, placement),
  `controller.py` (tracking) or `scene.py` (table).
- A pass means the setup is stable in simulation; it does not prove the
  viewport looks right -- ask the user to confirm visually.
