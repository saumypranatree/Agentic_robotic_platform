# Architecture and scope

## Where this design comes from

`old_things/PranaTree Robot and Sim Stack Catalog v2.xlsx` is a pre-existing
research spreadsheet (dated 15-16 Dec 2026, a day before this repo) that
already designed the platform the user described: one Claude-based agent
that picks from a registry of **skills** (`SKILL.md` + scripts + the MCP
tools they call), driving Isaac Sim through an **Isaac Sim MCP server**.
Its own roadmap has four phases: Phase 0 proves the plugin/robot-onboarding
format works at all; Phase 2 is where the Isaac Sim MCP server and the
first skills get built; Phase 3 adds batch RL/synthetic data; Phase 4 is
multi-user/AWS fleet management.

This repo is Phase 0 plus the Phase-2 skills the user asked for by name
today (onboarding, environment, controller) -- deliberately **not** the
MCP server, for the reason below.

## Why no Isaac Sim MCP server yet

None exists anywhere on this machine (verified by search) or in the user's
other robotics work (`/home/saumy/pranatree_work`). Building one now, before
a single robot had been proven to onboard and move correctly, would be
exactly the kind of premature infrastructure the task brief warns against:
speculative, untested against real behavior, and harder to get right than
the thing it wraps. Today's three capabilities are plain Python functions
in `lib/agentic_robotics/`, invoked by thin scripts under `scripts/`, each
wrapped in a `SKILL.md` (so Claude can already pick them up as skills) and
a named subagent under `.claude/agents/` (so the user can already "call an
agent" the way they described). Wrapping these same functions as MCP tools
later is a thin layer on top, not a rewrite -- do it once there's more than
one consumer that needs it (e.g. a remote/AWS-hosted agent).

## What was actually built and proven (not just written)

All of the below was run against the real local Isaac Sim 5.0.0-rc.45
install (`/home/saumy/isaacsim`), headless, with reports written to
`runs/*.json`:

- **Onboarding** (`onboard_robot.py`): SO-101 onboarded via NVIDIA's own
  Nucleus asset server (`Isaac/Robots/RobotStudio/so101_new_calib/...usd`,
  confirmed reachable with `omni.client.stat` -> `Result.OK`) -- 6/6 DOF
  matched the registry, drives configured. reBot RS onboarded from the
  locally cached USD built earlier in `pranatree_work` -- same clean 6/6
  DOF match. A URDF-import fallback path exists and is exercised by the
  same code whenever neither a local nor a Nucleus USD is available (so
  SO-101 degrades gracefully offline); it was validated separately against
  Isaac Sim's own `urdf_import.py` standalone sample before being wired in.
- **Environment** (`build_environment.py`): ground plane, a distant light,
  and a static table, offset into the arm's workspace. (First version
  centered the table at the world origin, which overlapped the robot's
  base and caused a genuine physics explosion on first controller test --
  fixed by offsetting it; see the git-free history in this session, or
  just trust the current code.)
- **Controller** (`run_controller_demo.py`, `ArmController`): config-driven
  from `RobotSpec`, clamps targets to real joint limits, moves via a
  minimum-jerk trajectory over many physics steps (never a single
  position jump -- a raw jump previously drove reBot's joint2 to ~149 N*m
  against its 36 N*m limit), with gravity-compensation feedforward.
  SO-101: max tracking error 0.066 rad during motion, 0.007 rad at rest,
  no saturated joints -- clean. reBot RS: joints 1/2/5/6 track within
  ~0.2 rad; joints 3 and 4 pin at exactly their own effort limits (36 and
  14 N*m) holding the all-zero home pose, unmoved by a 10x gain increase
  or gravity compensation -- both are clipped at the same hardware-derived
  drive ceiling. That's confirmed to be a genuine property of this specific
  camera-equipped build holding a fully-extended pose against gravity, not
  a software bug (see `robot_registry.py`'s notes on `REBOT_RS`).

## Repo layout (why each folder exists)

- `.claude/agents/` -- named Claude Code subagents, one per capability,
  matching the pattern already used in `pranatree_work/.../Rebot_Arm_description/.claude/agents/`.
- `skills/` -- `SKILL.md` + scripts per capability, the unit the catalog's
  own design calls a "skill."
- `lib/agentic_robotics/` -- the actual reusable logic (registry,
  onboarding, controller, scene, Isaac Sim bootstrap, report writing).
  Skills and subagents are thin wrappers around this; it has no
  robot-specific code.
- `scripts/` -- Isaac Sim entrypoints (need the real `isaacsim` Python
  environment; `lib/` does not, except inside function bodies).
- `models/` vs `usd/` -- inputs (URDF + meshes) vs outputs (USD), kept
  separate per the user's explicit ask.
- `runs/` -- every run's JSON report and raw log, so claims here are
  checkable rather than taken on faith.

## Deliberately deferred (the user's own scope cut)

Named explicitly as "not right now" or implied by "later stages":

- **AWS deployment.** The catalog already has a design for this (portal,
  launcher API, GPU EC2 from an Isaac Sim AMI, S3/ECR, per-project budget
  guardrails). Building it before three skills exist locally would be
  infrastructure with nothing real to deploy yet.
- **Isaac Sim MCP server.** See above.
- ~~General camera/LiDAR attachment agent~~ -- **built.** Two skills now
  exist side by side: `mount-camera-on-rebot-arm` (`camera-mount-agent`)
  is the one-off case, consuming the ready-made OAK 4 D Pro URDF/USD/
  config already built in `pranatree_work` rather than duplicating its
  FreeCAD/collision-check toolchain; `attach-to-robot`
  (`attach-to-robot-agent`) is the general case -- any robot, any mount
  link, camera or lidar -- via `lib/agentic_robotics/urdf_edit.py` (adds
  a link/joint/Gazebo-sensor block to a URDF variant, never touching the
  robot's original URDF or registry entry) and
  `lib/agentic_robotics/usd_sensor.py` (makes the sensor real on the live
  Isaac Sim stage, since the importer ignores the Gazebo `<sensor>`
  block). Proven end-to-end on SO-101: a camera and a lidar were each
  mounted at a brand-new `wrist_link` mount point that didn't exist in
  the stock URDF (`runs/attach_camera_so101.json`,
  `runs/attach_lidar_so101.json`).
- **CAD-modeling agent (Blender MCP / FreeCAD MCP).** The user said they
  already have skills for this; none were found installed on this machine
  (checked `~/.claude/skills` and searched broadly) -- out of scope to
  rebuild here.
- **Environment generation / downloading from Sketchfab, NVIDIA asset
  packs, etc.** `scene-build` only places simple primitives or references
  one existing scene USD you point it at.
- **Humanoid reuse.** The registry/controller design is already
  robot-agnostic (add a `RobotSpec`, nothing else changes), which is what
  makes this extension possible later, but no humanoid has been added or
  tested.
- **Real-hardware control.** `ArmController` only drives the Isaac Sim
  articulation. It's structured so a hardware backend could later
  implement the same `move_to`/`get_joint_state` contract, but none
  exists yet.
