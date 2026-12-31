# agentic_robotics

Add any robot arm to NVIDIA Isaac Sim 5.0 from its URDF or USD, optionally with a camera in place of its gripper,
and have it built, onboarded, physics-checked, moved and validated from a browser dashboard. One orchestrator agent runs
the job by following the skills in `skills/`; the work itself is done by Python code. The agent can be Claude Code or a
local model, so Claude is not required.

- [Architecture](#architecture)
- [Set up on a new computer](#set-up-on-a-new-computer) (local model or Claude)
- [How a job runs](#upload-a-robot-and-a-camera-agent-pipeline)
- [Changelog](CHANGELOG.md)

## What's here

| Skill | What it does |
|---|---|
| `robot-pipeline` | Stage order, pass conditions and report format for one job |
| `add-robot-from-urdf`, `place-device-on-link`, `attach-device-to-robot` | Build the robot (URDF or USD) and mount the camera flush on the flange |
| `robot-onboard`, `scene-build` | Load the robot onto the table and configure its drives |
| `physics-check`, `robot-stability` | Colliders, mass, gravity, resting height; holding and tracking tests |
| `arm-control` | Joint-space motion |

`.claude/agents/` holds `robot-orchestrator-agent` (runs a whole job) and single-purpose agents for manual use.
Built-in robots: SO-101 (TheRobotStudio / Hugging Face LeRobot) and the Seeed reBot Arm B601 (RS), with and without a
camera. Added robots are saved under `usd/robots/custom/` (not in git).

Known limits: one robot per sim session and one job at a time; the local model cannot look at pictures; on some arms
(seen on a Franka and an SO-101 with a camera) a joint does not hold still in the stability check.

## Architecture

One orchestrator agent runs each job. It can be Claude Code or a local model; both read the same skills and send the same
actions to Isaac Sim in Docker.

```mermaid
flowchart TD
    D[Browser dashboard] -->|job| W[agent_watcher.py]
    W -->|AGENT_RUNTIME=claude| C[Orchestrator agent<br/>Claude Code]
    W -->|AGENT_RUNTIME=local| L[Orchestrator agent<br/>local_agent.py + llama.cpp]
    C --> P[robot-pipeline skill<br/>stage order and pass rules]
    L --> P
    P --> S[Stage skills<br/>build, onboard, physics, control, stability]
    S -->|sim_cli.py, HTTP 8765| B
    subgraph Docker container
        B[HTTP bridge and actions] --> K[lib/agentic_robotics<br/>build, place camera, move, check]
        K --> I[Isaac Sim 5.0]
    end
```

## Layout

```
skills/           SKILL.md + scripts for each capability
.claude/agents/   Agent definitions for Claude Code (.claude/skills links to skills/)
lib/              Python library: robot build and import, camera placement, physics and stability checks, jobs
scripts/          Sim entry point, host watcher, local agent, sim_cli, single-step scripts
dashboard/        Browser dashboard (TypeScript), built into the Docker image
evaluation/       Scripts that run many robots and cameras and record the results
tests/            Tests; some run inside the sim container
models/           URDF + meshes of the built-in robots
usd/              Robot and environment USDs; added robots go to usd/robots/custom/
runs/             JSON reports and pictures from runs
docs/             ARCHITECTURE.md: scope, roadmap, what is deferred
```

## Set up on a new computer

The dashboard, Isaac Sim and the robot code run in Docker. The agent that drives a job runs on the host, against a
model served by llama.cpp on the same machine (steps 1 to 6; Claude Code is not needed), or with Claude Code
(steps 1 and 2, then [Use Claude Code instead](#use-claude-code-instead)).

### What the computer needs

| | |
|---|---|
| OS | Linux (tested: Ubuntu 24.04). Windows and macOS will not work: the setup uses Linux host networking |
| GPU | NVIDIA RTX. Tested on an RTX 5060 Laptop with 8 GB, driver 580.196.07, which is tight. NVIDIA's [stated requirements](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/requirements.html) are likely higher; check them |
| RAM | Tested with 23 GB |
| Disk | About 60 GB free: Isaac Sim image 23 GB, model 5.7 GB, llama.cpp 1.1 GB, plus caches and robots |
| Software | NVIDIA driver, Docker with Compose v2, NVIDIA Container Toolkit, git, Python 3.12 (standard library only) |

Internet is needed for the first setup. After that, jobs run locally (robot and camera files you add must be complete:
a USD that points to online assets still fetches them).

### 1. Check the GPU works inside Docker

```bash
nvidia-smi
docker run --rm --gpus all ubuntu nvidia-smi
```

Both must list your GPU. If the second fails, install the
[NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).

### 2. Get the code and build

```bash
git clone https://github.com/saumypranatree/Agentic_robotic_platform.git
cd Agentic_robotic_platform
git checkout feature/version1.0
mkdir -p jobs
docker compose build        # downloads Isaac Sim (large)
```

If the image download is refused, log in to NVIDIA's registry (`docker login nvcr.io`, needs a free NGC API key).

### 3. Install llama.cpp (the model server)

```bash
D=$HOME/.local/opt/llama.cpp-b13815
B=https://github.com/ggml-org/llama.cpp/releases/download/b13815
mkdir -p $D /tmp/llama && cd /tmp/llama
curl -fLO $B/llama-b13815-bin-ubuntu-cuda-12.8-x64.tar.gz
curl -fLO $B/cudart-llama-b13815-bin-ubuntu-cuda-12.8-x64.tar.gz
sha256sum -c <<'EOF'
d39b18d61535d2dd11d6012a1dd3222b339f72bc6cf1bfc9bfda489f863554d0  llama-b13815-bin-ubuntu-cuda-12.8-x64.tar.gz
38d4cafe98e9939aaef831f360598672c0e9e1621d88c2186c67905c2548cdf6  cudart-llama-b13815-bin-ubuntu-cuda-12.8-x64.tar.gz
EOF
for f in *.tar.gz; do tar xzf $f -C $D --strip-components=1; done
mkdir -p $HOME/.local/bin
printf '#!/bin/sh\nexport LD_LIBRARY_PATH="%s"\nexec "%s/llama-server" "$@"\n' $D $D > $HOME/.local/bin/llama-server
chmod +x $HOME/.local/bin/llama-server
export PATH=$HOME/.local/bin:$PATH
llama-server --list-devices      # must list your GPU
```

Stop if a checksum says FAILED.

### 4. Download the model (5.7 GB, Apache 2.0)

```bash
M=$HOME/.local/share/llama-models && mkdir -p $M && cd $M
curl -fL -C - -O https://huggingface.co/unsloth/Qwen3.5-9B-GGUF/resolve/main/Qwen3.5-9B-Q4_K_M.gguf
echo "03b74727a860a56338e042c4420bb3f04b2fec5734175f4cb9fa853daf52b7e8  Qwen3.5-9B-Q4_K_M.gguf" | sha256sum -c
```

### 5. Start it (every time)

Run from the repo folder, in this order. **The simulator must start before the model**, or the model takes GPU memory
the simulator needs and the simulator can crash.

```bash
docker compose up -d
python3 scripts/sim_cli.py wait          # repeat until it prints a robot list (first start takes several minutes)
nohup scripts/start_local_model.sh > jobs/model.log 2>&1 &
AGENT_RUNTIME=local nohup python3 scripts/agent_watcher.py > jobs/watcher.log 2>&1 &
```

Open http://localhost:8765 on the same computer.

`AGENT_RUNTIME=local` matters: without it the watcher tries to start Claude and every job fails.

### 6. Check it works

In the dashboard, upload a robot (URDF folder or USD) and a camera USD, then press "Add robot to the simulation".
The activity panel should show `Starting robot-orchestrator-agent (local model, ...)` and six stages. A job took 8 to 12
minutes on the tested laptop. Look at the camera picture yourself: the local model cannot see images.

### Use Claude Code instead

Do steps 1 and 2, then install Claude Code ([instructions](https://code.claude.com/docs/en/setup)) and sign in once from
the repo folder. No llama.cpp or model is needed. Each job uses your Claude account, up to $8 by default
(`AGENT_JOB_BUDGET_USD`).

```bash
curl -fsSL https://claude.ai/install.sh | bash
claude                                   # sign in, then /exit
docker compose up -d
python3 scripts/sim_cli.py wait
nohup python3 scripts/agent_watcher.py > jobs/watcher.log 2>&1 &
```

Run only one watcher at a time.

### Stop

```bash
pkill -f scripts/agent_watcher.py
pkill -f "llama-server -m"
docker compose down
```


## Running single steps with a local Isaac Sim install (no Docker)

Everything runs through Isaac Sim's own bundled Python interpreter, from
the Isaac Sim install directory:

```bash
cd <isaac-sim-folder>   # REPO below is the folder you cloned this repository into
REPO=$HOME/Agentic_robotic_platform

# Onboard a robot (loads/imports it, configures joint drives)
./python.sh $REPO/scripts/onboard_robot.py --robot so101 --headless
./python.sh $REPO/scripts/onboard_robot.py --robot rebot_rs --headless

# Build just the environment
./python.sh $REPO/scripts/build_environment.py --headless

# Onboard + build environment + run a controller demo, end to end
./python.sh $REPO/scripts/run_controller_demo.py --robot so101 --headless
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
git clone https://github.com/saumypranatree/Agentic_robotic_platform.git && cd Agentic_robotic_platform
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
