---
name: physics-check
description: Use this skill to audit an onboarded robot's physics setup -- gravity, rigid bodies and mass, colliders, joint drives, world anchoring, and whether the base actually rests on its support surface or floats/sinks. Use when someone says "the robot is floating", "check the colliders", "is gravity applied", "why does the arm fall/sink/jitter", or after onboarding any new robot.
---

# Physics check

## Overview

`lib/agentic_robotics/physics_check.py` audits a robot straight from its USD
prim subtree -- no `RobotSpec`, no per-robot names -- so it works unchanged
on any robot already in the stage (SO-101, reBot RS, and anything added to
`robot_registry.py` later). It reports a list of `issues` plus the evidence:

- **gravity** -- the PhysicsScene gravity vector, and any link with
  `physxRigidBody:disableGravity` set
- **rigid bodies** -- every link is an enabled, non-kinematic rigid body with
  mass (`None`/0 means auto-computed from collider volume)
- **colliders** -- every link has an enabled collider; mesh approximation shown
- **joints** -- exactly one articulation root, the base anchored to the world
  (root fixed joint with an empty body0), every revolute/prismatic joint has a
  drive stiffness
- **placement** -- lowest point of the *base link* vs the top of the support
  prim: `gap_to_support_m` > 0 floats, < 0 sinks (tolerance 1 cm)

## When to use it

- A robot looks like it's hovering, sinking, collapsing, or ignoring gravity.
- Validating a newly onboarded robot before trusting its controller results.

## Steps

- **Live session:** the `check_physics` MCP tool / dashboard "Check physics"
  button / `{"action": "check_physics", "args": {"robot": "<key>"}}` on the
  bridge. The robot must already be onboarded.
- **One-shot:** from the Isaac Sim install dir
  ```bash
  ./python.sh /home/saumy/agentic_robotics/scripts/check_robot_physics.py --robot <key> --headless
  ```
  and read `runs/physics_check_<key>.json` -- trust the file, not stdout.

## Known finding: a robot's origin is not its lowest point

SO-101's base mesh starts 3 cm above its USD origin, so mounting its origin
at the tabletop height left it hovering 3 cm above the table even though
gravity, mass, colliders and drives were all correct. `onboard_robot(...,
rest_on=<prim path>)` fixes this for any robot: it measures the base link's
lowest point and sets the mounting height so it touches the surface
(`physics_check.resting_z`). The live session always onboards with
`rest_on` set to the table unless an explicit `position` is passed.

## Guardrails

- Read-only audit: it never modifies the stage.
- A passing check means the physics *setup* is sound; it does not prove the
  viewport looks right -- ask the user to confirm visually.
