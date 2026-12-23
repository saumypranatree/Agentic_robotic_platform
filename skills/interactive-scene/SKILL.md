---
name: interactive-scene
description: Use this skill to drive a persistent Isaac Sim session (Docker, streamed to a browser dashboard) -- onboarding robots, moving them, and adding objects to the live scene -- through the "isaac-sim" MCP server or the dashboard at http://localhost:8765, instead of a one-shot headless script. Use when someone says "open Isaac Sim", "add <robot> to the scene", "add a <object> to the scene", or wants to keep building up one live scene over multiple requests.
---

# Interactive scene session

Everything else in this repo (`onboard_robot.py`, `attach_sensor_demo.py`,
`run_controller_demo.py`) launches Isaac Sim, does one fixed thing, writes a
report, and closes. This skill is for the opposite case: a scene that stays
open across many separate requests.

## Starting the session

```bash
cd /home/saumy/agentic_robotics
docker compose up -d --build
```

Isaac Sim runs headless inside the container and streams its viewport over
WebRTC to the browser dashboard at http://localhost:8765 (buttons per
robot, table/cube, home, scene list). The same port serves the command
bridge (`POST /command`). First start takes several minutes; it's ready
when `docker compose logs` shows `REPORT_JSON_START {"status": "ready"`.
Never try the native GUI window: it segfaults in the Kit renderer on this
machine's RTX 5060 (known NVIDIA Blackwell issue).

## Driving it

Two front ends, same underlying actions, nothing implemented twice:

- **The MCP server** (`scripts/mcp_server.py`, registered as `isaac-sim` in
  `.mcp.json`) -- call its tools directly: `onboard_robot`, `list_robots`,
  `add_asset`, `add_primitive`, `build_environment`, `attach_sensor`,
  `move_to`, `home`, `get_joint_state`, `get_scene_state`, `shutdown_sim`.
  It runs in the project's own `venv`, never `./python.sh` -- the `mcp` SDK
  does not belong in Isaac Sim's bundled Python.
- **The browser dashboard** at http://localhost:8765 -- the same actions,
  reached by clicking a button.

Both routes call the exact same dispatch functions in
`scripts/run_interactive_sim.py`, which in turn call existing skills'
code unchanged:

| Dispatch action | Backed by |
|---|---|
| `onboard_robot` | `robot-onboard` skill -> `onboarding.onboard_robot()` |
| `move_to` / `home` / `get_joint_state` | `arm-control` skill -> `controller.ArmController` |
| `build_environment` | `scene-build` skill -> `scene.build_environment()` |
| `attach_sensor` | `attach-to-robot` skill -> `urdf_edit.py` + `usd_sensor.py` |
| `add_asset` / `add_primitive` / `get_scene_state` | new: `lib/agentic_robotics/scene_ops.py` |

`skills/mount-camera-on-rebot-arm` is not part of this dispatch table --
it stays separate as the fixed reBot RS + OAK 4D Pro case.

## The one hard rule

Kit/USD/physics state must only be touched from the main thread. The
bridge's HTTP handler runs on a background thread and only enqueues a
command; the main loop's `bridge.poll()`, called once per frame, is what
actually runs it. Never call Kit/USD APIs directly from inside the HTTP
handler.

## If an action fails

The bridge wraps every dispatch call in try/except and returns
`{"error": ..., "traceback": ...}` over the same tool call -- that error IS
the notification, there's no separate watcher. If the cause is a real code
bug (not a bad input, and not a robot reporting its own physical limit --
see `REBOT_RS`'s torque-saturation note in `robot_registry.py`), fix the
code, then **restart** `run_interactive_sim.py`: editing a `.py` file on
disk does not hot-reload into the already-running process, and a robot
onboarded before the fix needs to be onboarded again after it.

## You can't see the stream

The viewport is a WebRTC video in the user's browser. Confirm results with
`get_scene_state` / the action's own JSON result, and ask the user to look
at the dashboard for anything visual -- never claim something looks right.

`onboard_robot` mounts the arm on a table top (creating the table if
missing); pass `position` only to override that.

One robot per session: after the first `onboard_robot`, onboarding a
different robot returns an error. To switch arms or clear the scene, use the
dashboard's Restart simulation button or call `shutdown_sim`: Docker restarts Isaac Sim with an empty scene (wait for
the bridge to answer again). To close Isaac Sim for good (frees the GPU), use
the dashboard's Exit simulation button (two clicks) or `exit_sim`; it stays
stopped until `docker compose up`.

## Sharing this with someone else

See the "Interactive session" section of the top-level `README.md` for the
Docker + X11 passthrough setup (`docker-compose.yml`) that lets someone
else run the same session on their own Linux machine.
