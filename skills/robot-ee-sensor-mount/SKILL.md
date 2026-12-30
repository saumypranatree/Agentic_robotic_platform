---
name: robot-ee-sensor-mount
description: Swap a robot arm's gripper for a camera or LiDAR USD without touching the robot's own USD - strip the gripper from the URDF, build the arm-only USD, then author a .usda overlay that mounts the sensor on the flange with a lens camera aimed along the flange axis. Use when the user wants a sensor USD that has its own markers (mount_back / lens_optical) mounted on an arm and kept as a separate overlay file; for the dashboard job use add-robot-from-urdf instead.
---

# Robot end-effector sensor mount (USD overlay)

Mounts a sensor USD on a robot's flange as a **sublayer overlay** (`.usda`), so the robot USD is never edited. Two
parts: `strip_gripper_urdf.py` removes the gripper from the URDF, `attach_sensor_usd.py` writes the overlay.

## When to use this and when not to

| | `add-robot-from-urdf` (build_robot) | this skill |
|---|---|---|
| Output | one merged robot USD, registered in the dashboard, driven by the orchestrator's build stage | an overlay `.usda` next to an untouched arm-only USD; you register it by hand |
| Camera input | USD file or device URDF | sensor USD (camera, LiDAR, mount) |
| End effector | decided in code (`inspect_upload`, `end_effector`) | you name the link (`--mount-link`) |
| Camera physics | box collider, mass, ignores its mount link | `--attachment-mode collider`: box collider + mass on the flange link |
| Lens | uses the camera USD's own camera prims | adds a `UsdGeom.Camera` outside the housing aimed away from the link |

If a job is started from the dashboard, or the robot itself only exists as a USD, use `add-robot-from-urdf`. Use this skill when the sensor must stay a separate
overlay file, or when you want the aimed lens camera.

## Steps

### 1. Find the flange link - do not use the script's ranking alone

`strip_gripper_urdf.py inspect` ranks links by NAME (`flange`, `ee_link`, `wrist_3_link`, `link_6` ...). Checked on the
seven robots in `urdf/`: right on Piper, ARX L5, iiwa14, UR10e and Panda (picks `link7`, the parent of the hand); on
the Sawyer its top pick is `right_l0`, the shoulder, and `strip` from there deletes the whole arm. So take the link
from the platform instead: `python3 scripts/sim_cli.py inspect_upload '{"upload_id": "<id>"}'` -> `end_effector`
(structural, decided in code), or `replace_mount` when that is set: the link the whole gripper is bolted to. If `end_effector` is null the arm is ambiguous: stop and ask the user for the link.

`strip --keep-link <link>` removes **everything below that link** (gripper, tool frames, anything else), so the link
must be the last arm link before the gripper.

```bash
python3 skills/robot-ee-sensor-mount/scripts/strip_gripper_urdf.py strip robot.urdf --keep-link link6 --output arm_only.urdf
```

### 2. Build the arm-only USD with the platform's importer

Put `arm_only.urdf` (and the meshes it names) in its own folder, import that folder (`import_path`), then
`build_robot` with no camera. Do not edit URDF XML by hand. Result: `usd/robots/custom/<key>/<key>.usd`.

### 3. Attach the sensor (needs the USD libraries)

`pxr` is not on the host. Run the script in the sim container with the USD libraries from the extension cache (no
app, no GPU needed; the repo is mounted at `/workspace/agentic_robotics`, the home folder read-only at `/host_home`):

```bash
docker exec agentic_robotics-isaac-sim-1 /workspace/agentic_robotics/skills/robot-ee-sensor-mount/scripts/run_usd.sh \
  /workspace/agentic_robotics/skills/robot-ee-sensor-mount/scripts/attach_sensor_usd.py \
  --robot-usd /workspace/agentic_robotics/usd/robots/custom/<key>/<key>.usd \
  --sensor-usd /host_home/<path to camera>.usd --mount-link link6 \
  --attachment-mode collider --mass-kg 0.3 --output /workspace/agentic_robotics/runs/<key>_camera.usda
```

- `--attachment-mode passive`: visual only (no collider, no mass). Fine for a virtual sensor.
- `--attachment-mode collider`: adds a box collider and `--mass-kg` to the flange link. **There is no separate rigid
  body mode**: the original `rigid` mode put a RigidBodyAPI and a fixed joint inside the link, which threw the arm
  out of the scene in the sim (and fails the validator's own nested-body check).
- `--flange-axis`: leave it out; the flange face is found from the arm's last joint, else from the link's geometry (else `+Z`).
- Alignment: with a `mount_back` marker the marker is put on the link origin. Otherwise the sensor's back goes on the
  link's outer face and its lens is turned to look away from the link, with the same code `build_robot` uses
  (`lib/agentic_robotics/placement.py`). The output's `lens_from` says how the lens direction was found; `null` means it
  was not, and the sensor was **not turned**: ask the user.
- The original script only slid the sensor along the flange axis from the link **origin**: a camera whose lens is not on
  that axis ended up side-on and sunk into the wrist.
- Fixed in this copy: the script crashed when the sensor USD's root already had transform ops (the alignment is now
  on its own parent Xform), and the overlay had no default prim/up axis/units, so Isaac Sim loaded an empty prim.

### 4. Register, onboard, check

1. Copy the arm's `usd/robots/custom/<key>/spec.json` to `usd/robots/custom/<key>_camera/spec.json`; set `key`,
   `display_name`, `mount_prim` (`/World/<CamelCaseKey>`) and `usd_path` (the overlay, container path).
2. Restart the simulation (the registry is read at start), then `onboard_robot`, `check_physics`, `test_move`,
   `check_stability` as for any robot, and `capture_camera` with `camera=<prim path of ee_camera>` and
   `capture_view` for an outside picture.
3. Static check: `run_usd.sh .../validate_mount.py --usd <overlay>.usda --urdf arm_only.urdf` (one articulation root,
   no nested rigid bodies, valid fixed joints). Passing it is not proof the arm is stable: run the sim checks.

## Verified on this repo (Piper arm-only + Orbbec Gemini335L, Isaac Sim 5.0)

- passive: onboard ok (6 joints), `check_physics` no issues, `test_move` ok, `check_stability` ok, camera follows
  `link6` (0.0 mm / 0.0 deg).
- collider: same results, `link6` has 2 colliders. The added mass is **not** confirmed: `check_physics` reads the link's
  own mass attribute and still shows 1.2 kg.
- not verified: that the lens sees what a user wants, the `lens_optical`/`mount_back` marker path (no test camera
  has the markers), LiDAR, other robots, Xacro input (expand to URDF first).

## Gotchas

- Stage units: read `UsdGeom.GetStageMetersPerUnit` of both stages. The script scales its offsets by the robot's
  units only; a sensor USD in other units must be scaled first (the `build_robot` path does this for you).
- A sensor USD that carries its own `ArticulationRootAPI` or rigid bodies has them stripped.
- ROS/MoveIt users: the pruned URDF needs its `.srdf` `<disable_collisions>` regenerated for the new mount.
- One robot per simulation session: restart between runs.
