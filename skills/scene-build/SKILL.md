---
name: scene-build
description: Use this skill to build the environment/scene a robot gets onboarded into -- ground plane, lighting, a static table, or a reference to an existing scene USD. Use when someone says "build the environment", "set up the scene", "load the environment for the robot", or "put a table in the scene".
---

# Environment / scene building

## Overview

Builds the physical surroundings a robot arm gets placed into: a ground
plane with physics, a light, and (by default) a small static table at a
reachable height. Can also reference an existing, already-built scene USD
(e.g. the LV-panel digital twin at
`/home/saumy/pranatree_work/robotics/robotic_arm_cad/lv_panel_v1/out/lv_panel_isaac_scene.usda`)
instead of or alongside the generated primitives.

Generating novel environments from a text description, or downloading
ready-made environments from asset libraries (Sketchfab, NVIDIA's asset
packs, Blender marketplaces, etc.), is explicitly **out of scope** for this
skill today -- that's the separate, later-stage environment-generation agent
the platform roadmap describes (see `docs/ARCHITECTURE.md`).

## When to use it

- Before onboarding a robot, to give it something to stand on/interact with.
- "Put a table in the scene" / "load the LV panel scene"

## Steps

1. Run, from the Isaac Sim install directory:
   ```bash
   cd /home/saumy/isaacsim
   ./python.sh /home/saumy/agentic_robotics/scripts/build_environment.py --headless
   # or, to reference an existing scene USD instead of/with the table:
   ./python.sh /home/saumy/agentic_robotics/scripts/build_environment.py \
       --reference-usd /path/to/scene.usd --headless
   ```
2. Read the JSON report (`REPORT_JSON_START` / `REPORT_JSON_END` in stdout,
   also saved to `runs/build_environment.json`) for what was created and at
   which prim paths.

## Guardrails

- Never modifies a referenced external scene USD -- it's only added as a
  reference into the current stage.
