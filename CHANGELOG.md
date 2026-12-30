# Changelog

One entry per commit, newest first. `git show <hash>` shows the full change.

## Camera as end effector, USD robots, running without Claude (30 December 2026)

| Change | What changed |
|---|---|
| Docs | `DEPLOY.md`: setup on another computer without Claude. This changelog. README: running with a local model |
| Evaluation | Scripts to download NVIDIA robot and camera assets and check camera mounts across many arms |
| Local agent | `scripts/local_agent.py` runs the whole job with a local model (llama.cpp, Ollama, vLLM). `AGENT_RUNTIME=local` switches the dashboard's watcher to it. Code refuses skipped stages, changed build settings and unsupported "ok" results |
| Pipeline skill | `skills/robot-pipeline` holds the stage order and pass conditions, so the orchestrator agent is short and any agent can follow it |
| Sensor mount skill | `skills/robot-ee-sensor-mount`: swap a gripper for a camera or LiDAR as a separate overlay file |
| Dashboard | Robot can be given as URDF or USD; clearer layout; clear-log button; full job log; typed camera path is no longer ignored |
| Camera and USD robots | Camera replaces the gripper, sits flush on the flange with the lens facing out, and has mass and a collider. Works for URDF and USD robots, including one-jaw arms (SO-100, SO-101) |
| Cleanup | Removed tracked result pictures |

## Skill-driven orchestrator (28 to 29 December 2026)

| Commit | What changed |
|---|---|
| `c6151ff` | Re-ran OpenManipulator-Y, Panda and Sawyer after the fixes |
| `4629463` | The end effector is decided in code; the agent asks when it is unclear instead of guessing |
| `0ee645f` | Joints are matched to the sim's order by name (grippers no longer report a false mismatch) |
| `8118bb4` | Resting height skips a pinned link with no geometry (fixed OpenManipulator-Y onboarding) |
| `17685d5` | Camera view check and a robot x camera evaluation matrix |
| `d4b8e73` | Removed an unused demo script, two retired agents and old reports |
| `8f0f232` | "Add robot to the simulation": one orchestrator agent runs six stages through skills |

## Upload pipeline and camera placement (28 December 2026)

| Commit | What changed |
|---|---|
| `b94abfa` | "View camera" button for any camera, one activity log |
| `04fc430` | Camera is placed automatically on the outer face of its link |
| `a91e81b` | Fixed sim divergence on mimic joints and a NaN that broke the dashboard |
| `c6d43c5` | Camera mounting choices, fairer test move, validator detects a floating camera |
| `f33e6e3` | Robot and camera can be given as a pasted path |
| `8e2486a` | Orchestrator agent runs the upload pipeline (URDF robot, camera as USD or URDF) |
| `fa05638` | Scripted robot lifecycle with offline tests (no model needed) |
| `00f4626` | First local-model agent loop for building a robot |
| `ee7f21d` | Upload a URDF and camera from the dashboard and build a camera-equipped USD |
| `d21ce5a` | Dashboard: robot labels, "Achieved so far" panel, step summaries |

## Platform foundation (21 to 24 December 2026)

| Commit | What changed |
|---|---|
| `3c697fb` | Skill to attach a device to a robot, with URDF inspect and attach helpers |
| `ad7d93c` | reBot RS added as a third robot, with unit-aware joints |
| `8179bef` | First stable build |
| `377e04e`, `3e30307` | README updates |
| `e32849b` | Isaac Sim sessions driven by MCP and a browser dashboard |
