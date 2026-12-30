# agentic_robotics

Isaac Sim-based platform where onboarding a new robot
arm, building its scene, and controlling it are each a small, reusable
Claude Code skill/agent instead of bespoke one-off code. Runs locally today
against a local Isaac Sim 5.0 install;

## What's here right now

Three agents, each backed by a skill and a shared Python library, all
proven against a real local Isaac Sim 5.0 install on real robots:

- **robot-onboarding-agent** (`skills/robot-onboard/`) -- loads or imports
  a robot arm into Isaac Sim as USD and configures its joint drives.
- **environment-agent** (`skills/scene-build/`) -- builds the scene a
  robot gets placed into (ground plane, light, table, or a reference to an
  existing scene USD).
- **controller-agent** (`skills/arm-control/`) -- a reusable,
  config-driven `ArmController` that moves any registered robot arm
  through smooth, limit-respecting joint-space trajectories.

Two robots are registered today: **SO-101** (TheRobotStudio / Hugging
Face LeRobot) and the **Seeed reBot Arm B601 (RS)**. Adding a third means
adding one `RobotSpec` to `lib/agentic_robotics/robot_registry.py` -- no
other code changes.

## Layout

```
.claude/agents/   Named Claude Code subagents (one per capability above)
skills/           SKILL.md + scripts for each capability (the catalog's
                  own "agent + skills" design -- see old_things/)
lib/              Shared Python library: robot_registry, onboarding,
                  controller, scene, isaac_app, report
scripts/          Thin Isaac Sim entrypoints that use the library
models/           Source URDF + meshes per robot (inputs)
usd/              Generated/cached USD per robot and environment (outputs)
runs/             JSON reports + logs from every run, for proof/debugging
docs/             ARCHITECTURE.md -- scope, roadmap, what's deferred
old_things/       Pre-existing planning spreadsheet this design is based on
```

## Running it

Everything runs through Isaac Sim's own bundled Python interpreter, from
the Isaac Sim install directory:

```bash
cd /home/saumy/isaacsim

# Onboard a robot (loads/imports it, configures joint drives)
./python.sh /home/saumy/agentic_robotics/scripts/onboard_robot.py --robot so101 --headless
./python.sh /home/saumy/agentic_robotics/scripts/onboard_robot.py --robot rebot_rs --headless

# Build just the environment
./python.sh /home/saumy/agentic_robotics/scripts/build_environment.py --headless

# Onboard + build environment + run a controller demo, end to end
./python.sh /home/saumy/agentic_robotics/scripts/run_controller_demo.py --robot so101 --headless
```

Each run writes a JSON report to `runs/<name>.json`. Isaac Sim's
`SimulationApp.close()` can tear down before Python's stdout buffer
flushes, so the JSON file -- not captured stdout -- is the reliable
result; `lib/agentic_robotics/report.py` writes both, but trust the file.

First launch on this machine builds a shader cache (took ~2.5 minutes);
every launch since has started in under 10 seconds.

## Interactive session (Docker + browser dashboard + MCP)

Everything above is one-shot: launch, do a fixed sequence, write a report,
close. For a persistent session -- start Isaac Sim once and keep adding
robots/objects to the *same* live scene from a browser dashboard or by
asking an agent -- run the Docker setup.

### Prerequisites (host)

- Linux with an NVIDIA RTX GPU and a recent NVIDIA driver
- Docker + the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
- You accept the NVIDIA Omniverse licence (the container sets `ACCEPT_EULA=Y`)

### Start it

```bash
git clone <this repo> && cd agentic_robotics
docker compose up --build
```

First start takes several minutes (image pull, then shader/kernel caches
compile inside the fresh container). It's ready when the log prints
`REPORT_JSON_START {"status": "ready", ...}`. Then open:

**http://localhost:8765**

The dashboard shows the live Isaac Sim viewport (WebRTC stream) with
buttons to pick the SO-101, the reBot arm with camera, or the reBot arm (plain, no camera) from `usd/robots/rebot_rs_new/` (6 arm joints + 2 gripper joints), home/move it, drop a cube
on the table, and see the scene's top-level prims. The arm is always
mounted on a table (created automatically). One robot per session: once you
pick an arm, the other is locked out until you click **Restart simulation**,
which restarts Isaac Sim with an empty scene (takes a minute or two).
**Exit simulation** (click twice to confirm) closes Isaac Sim for good and frees the GPU; start it again with `docker compose up`. The compose policy is `restart: on-failure`: Restart exits with code 1 and is relaunched, Exit exits with 0 and stays stopped.

Stop with `Ctrl+C` / `docker compose down`. The repo is bind-mounted into
the container, so edits to `lib/` or `scripts/` take effect on
`docker compose restart` -- no rebuild. Only edits to `dashboard/` need
`docker compose up --build`.

### Why Docker + browser, not a native window

Isaac Sim's native GUI window segfaults inside the Kit renderer after
15 s - 6 min on RTX 50-series (Blackwell) GPUs -- reproduced 6/6 times on
this machine across hybrid/dedicated GPU modes and inside Docker, and a
known unresolved NVIDIA issue across Isaac Sim 5.0-6.0.1. Headless
rendering has never crashed, so Isaac Sim always runs headless here and
streams its viewport to the browser instead.

Docker uses `network_mode: host` because NVIDIA documents WebRTC
(TCP 49100 signalling, UDP 47998 media) as not working through bridge-mode
port mapping. The command bridge/dashboard listens on `127.0.0.1:8765`
only, and the stream has no auth -- don't expose either port beyond
localhost / a trusted network.

### Driving it from an agent (MCP) or curl

With the container running, register the MCP server (`.mcp.json` at the
repo root already does this for Claude Code) and ask the agent to onboard a
robot, move it, or add something to the scene. The MCP server
(`scripts/mcp_server.py`) runs on the host in the project's own `venv`
(`python3 -m venv venv && venv/bin/pip install -r requirements.txt`).

Every front end -- dashboard buttons, MCP tools, curl -- posts to the same
endpoint and runs the same dispatch function:

```bash
curl -s -X POST http://127.0.0.1:8765/command \
  -d '{"action":"onboard_robot","args":{"robot":"so101"}}'
```

Actions: `list_robots`, `onboard_robot`, `home`, `move_to`,
`get_joint_state`, `build_environment`, `add_primitive`, `add_asset`,
`attach_sensor`, `get_scene_state`, `shutdown`. A failing action returns
`{"error": ..., "traceback": ...}` instead of killing the session; fixing
an actual code bug still needs `docker compose restart`.

## Known real finding from testing

The reBot RS arm's all-zero "home" pose is torque-saturated on 2 of its
6 joints for this specific camera-equipped build: holding it pins
joint3's measured effort at exactly its 36 N*m limit and joint4's at
exactly its 14 N*m limit, regardless of a 10x gain increase or added
gravity-compensation feedforward -- both are clipped at the same
hardware-derived drive limit. That's a genuine property of this robot
build at this pose, not a controller bug; see the notes on `REBOT_RS` in
`lib/agentic_robotics/robot_registry.py`. SO-101 and reBot's other four
joints track cleanly (sub-0.07 rad error during motion, sub-0.01 rad at
rest).
tach-to-robot/` and
the "Interactive session" section above.

## Benchmarking

**Robot performance** (headless Isaac Sim; stop the Docker session first with `docker compose down`):

    python3 scripts/benchmark_robots.py --repeats 3                    # all robots
    python3 scripts/benchmark_robots.py --robot so101 --baseline runs/benchmark_<old>.json

Each run onboards the robot, homes it, moves to the demo target, homes again and runs the physics check. It prints mean/min/max per metric (tracking error per move, saturated joints, physics issues, timings) and saves `runs/benchmark_<timestamp>.json`. With `--baseline`, it also prints the change against an earlier run, so a controller change shows up as a regression or improvement.

**Skill triggering**: `evals/skills.json` has prompts with the skill each should trigger, plus near-miss prompts that should trigger none. Run them with the `skill-creator` skill's eval flow for trigger rate and pass rate.

## Robot validation

`check_stability` (MCP tool / bridge action) and `scripts/check_robot_stability.py` run a dynamic audit of an onboarded arm: joint-state sanity, hold drift/jitter/effort, demo-move tracking, repeatability, plus the static physics check. Each issue carries a likely cause (joints, drives, physics, collision, placement, controller). Use the `robot-validation-agent`; see `skills/robot-stability/SKILL.md`. The one-shot script writes `runs/stability_<key>.json` (`--no-table` isolates table collisions).

## Adding a robot

Add a `RobotSpec` to `lib/agentic_robotics/robot_registry.py` (joint names, limits, effort; `unit="m"` for prismatic joints) and its label to `ROBOT_LABELS` in `dashboard/src/main.ts`. The dashboard builds one slider per joint from the robot's own joint list, so 6, 8 or 10 joints need no UI change. The agents (controller, physics, stability, validation) read the same spec.

## Attaching a device to a robot

`skills/attach-device-to-robot/` is the workflow for adding, swapping or removing any device (camera, lidar, IMU, gripper, tool, payload) on any robot. Its helpers need only Python: `inspect_robot_urdf.py <urdf>` prints the link/joint tree, and `attach_device_urdf.py` writes a new URDF variant (the base file is never edited, and running it twice gives the same file). For the Isaac Sim camera or lidar prim, use `attach-to-robot`.

## Upload a robot and a camera (agent pipeline)

In the dashboard, **Add robot** is a two-entry list (reBot arm, SO-101 arm). Under **Upload a robot**, pick the robot's folder (URDF + meshes, or its USD when there is no URDF). Only after that does the camera step appear: a camera **USD file**, or a camera **URDF folder** (the RealSense in `urdf/` is one). Instead of the folder picker you can paste a path from the file manager (e.g. `/home/you/robots/piper`, a robot folder, its `.urdf` or its USD file; for the camera a USD file or a URDF folder) and press **Add robot** (it stays idle until something is pasted). The sim reads your home folder through a read-only mount (`docker-compose.yml`: `${HOME}:/host_home:ro`), only inside it, never through symlinks or hidden folders such as `.ssh`, and copies only URDF/mesh/image/USD files under the same limits as an upload. Picking the camera only stages it: a **3. Where does the camera go?** box appears (on the end effector, or clamped on a link you choose, plus a tick-box that places it flush on the link's outer surface automatically, measured from the geometry, and an optional extra x y z offset in metres; see `skills/place-device-on-link/SKILL.md`), and the **Add the camera to the robot** button starts the agents:

```
dashboard --job--> jobs/<id>/ --> scripts/agent_watcher.py (host) --> claude -p --agent robot-orchestrator-agent
   robot-orchestrator-agent (ONE agent; it invokes each stage's skill with the Skill tool and runs the sim_cli actions)
     1 intake      inspect_upload               (find the end effector, never guess; no mount link needed without a camera)
     2 build       skills attach-device-to-robot, add-robot-from-urdf, place-device-on-link -> build_robot (camera merged into the URDF, then URDF -> USD; a robot given as USD is composed directly)
     3 onboard     skills robot-onboard, scene-build -> onboard_robot (robot placed on the table)
     4 physics     skill physics-check -> check_physics (colliders, gravity, gap to the table)
     5 controller  skill arm-control -> get_joint_state, test_move, home
     6 validate    skill robot-stability -> check_stability
```

The agents reach the sim only through `python3 scripts/sim_cli.py <action> '<json>'` (plain HTTP to the bridge). The orchestrator writes `jobs/<id>/result.json`; the watcher does not take its word: a job is `ok` or `findings` only if the sim confirms the robot is on the stage. The dashboard shows the agents' log live. `agent-robo-start` starts the watcher with the sim; `agent-robo-stop` stops both. The camera is optional: **Add robot to the simulation** works with or without one (one robot per session; use Restart simulation for a different camera). The orchestrator calls the skills through the Skill tool, and the watcher fails a job whose stage action never ran (an agent cannot skip a stage and still pass) (the repo's `skills/` is exposed to Claude Code by the `.claude/skills` symlink), and Activity lines show `Stage n/6 (name): skill: <skill>` as each skill is used. The robot appears with joint sliders, and the final USD is in `usd/robots/custom/<key>/`.

What the pipeline checks, beyond "it loaded": the end effector is found from the URDF (a 6-axis wrist is not mistaken for a gripper); a camera asset authored far from its own origin is re-centred on the mount frame and given a box collider; `test_move` nudges every joint 0.3 rad and tries the opposite way when one is blocked (an arm pressing on its table is not a drive fault); the physics audit measures, per joint, the gap between a link's geometry and its parent's (a payload floating away from its mount is flagged with the offset that would close it) next to its gravity, rigid-body, collider and drive checks; the stability audit counts a joint as not tracking only if it fails both directions.

**View camera:** once a robot carries a camera, the dashboard shows **View camera** (and **Back to normal view**). It uses Isaac Sim's own `isaacsim.core.utils.viewports.set_active_viewport_camera`, then reads the viewport's camera back to confirm. A camera USD with camera prims is viewed through its RGB camera (a list appears if there are several); a geometry-only camera (a URDF device) gets a camera prim created on it, looking outward along the mount link's tool axis, and the result says it is an "eye in hand" view rather than the lens direction. Works for any robot (`camera_info`, `view_camera`, `view_reset` actions). The three old log panels are one **Activity** list: sim steps, the agents' own lines and a folded raw result per action.

Limits: one robot per session (use Restart simulation between runs); the agent run uses your Claude Code login and costs tokens (cap: `AGENT_JOB_BUDGET_USD`, default 8; `AGENT_JOB_TIMEOUT_MIN`, default 30); a camera URDF adds geometry only (no render camera prim), a camera USD keeps its cameras. Without Claude, `scripts/robot_lifecycle.py` runs the same stages as a plain script. Tests (no Isaac Sim, no Claude): `tests/test_upload.py`, `tests/test_build.py`, `tests/test_jobs_watcher.py`. See `skills/add-robot-from-urdf/SKILL.md` for what is supported.

## Running the orchestrator without Claude

The same job, skills and sim actions can be run by a local model instead of Claude:

```
scripts/start_local_model.sh                               # llama-server on http://127.0.0.1:8080
AGENT_RUNTIME=local python3 scripts/agent_watcher.py       # the dashboard button now uses that model
```

`AGENT_RUNTIME` is `claude` (default) or `local`. For another OpenAI-compatible server (Ollama, vLLM) set
`AGENT_BASE_URL` and `AGENT_MODEL`; the model must support tool calls. `scripts/local_agent.py` is the agent: the model
chooses the steps, and code refuses a stage out of order, a stage whose skill was not loaded, build arguments that differ
from the job, and a verdict the replies do not support. It cannot open pictures.

## Running the whole pipeline as a script

`scripts/robot_lifecycle.py` runs the upload-to-validated-robot flow against the running sim with no model and no Claude: `preflight → upload → inspect → build → onboard → joints → move → stability`. Each stage has an explicit pass check and the first failure stops the run. Plain standard library, so it runs on the host:

```
python3 scripts/robot_lifecycle.py --robot-dir urdf/agilex-piper-urdf/agilex-piper \
    --camera-usd /path/camera.usd --key my_robot [--mount-link link6] [--replace-gripper] [--restart]
```

The report goes to `runs/lifecycle_<key>.json`. Status is `ok` (all stages passed, stability clean), `findings` (all stages passed, the stability audit listed issues; they are reported, not hidden) or `failed` (`failed_stage` and the stage's `error` say where). The sim holds one robot per session: if one is already onboarded, pass `--restart` (about a minute) or the run stops at preflight. `python3 tests/test_lifecycle.py` tests it against a fake bridge and needs no Isaac Sim.
