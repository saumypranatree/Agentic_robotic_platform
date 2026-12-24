---
name: attach-device-to-robot
description: Add, replace or remove a device (camera, lidar, IMU, depth sensor, GPS, force sensor, gripper, tool, any payload) on any robot (arm, humanoid, rover, quadruped, drone, mobile manipulator) in its URDF / USD / MJCF description, with frames, mass, collision, sim sensor and validation. Robot-agnostic and device-agnostic. Use when the user wants a sensor or tool mounted on, swapped on or taken off a robot.
---

# Attach / swap / remove a device on any robot

Never edit the robot or device files in place. Write a **generator** (script) that takes `base robot + device + mount` and writes a new variant file. Removing the device = use the base file again. Running the generator twice must give the same file.

Helpers (stdlib python, tested on `ReBot_Arm_RS.urdf`):
- `scripts/inspect_robot_urdf.py robot.urdf` : tree, movable joints and limits, leaf links, mimic joints, floating base, mass, mesh path style, sensor/tool-like links, warnings.
- `scripts/attach_device_urdf.py --base ... --device ... --parent LINK --xyz .. --rpy .. --prefix p_ [--remove-subtree LINK] [--optical LINK:rgb] --out ...` : fixed mount joint, name prefixing, mesh path rebasing, subtree removal, integrity checks (exit 1 on failure).
Platform example of the same pattern with a real camera: `skills/mount-camera-on-rebot-arm/SKILL.md`. For the Isaac Sim sensor prim see `skills/attach-to-robot/SKILL.md` (`urdf_edit.py`, `usd_sensor.py`, `scripts/attach_sensor_demo.py`).

## In this platform

- Helpers live next to this file: `skills/attach-device-to-robot/scripts/` (stdlib python, run with plain `python3`, no Isaac Sim needed).
- Robot URDFs come from the registry: `robot_registry.get_robot(<key>).urdf_path` (`models/<robot>/urdf/`). It is `None` for a USD-only robot such as `rebot_rs_new`; then work from its USD (step 2 covers reading the prim tree) or from the matching URDF of the same arm. Save the variant next to it and never overwrite the base file.
- To use a variant in the sim, add a `RobotSpec` for it in `lib/agentic_robotics/robot_registry.py` (see the "Adding a robot" section of the README), then onboard and run `check_stability` to confirm nothing regressed.
- Overlap with `attach-to-robot`: that skill edits a URDF through `urdf_edit.py` and attaches a camera or lidar prim; this one is the device-agnostic, validated workflow (intake, frames, mass, collision, regression checks). Use this one for any device or tool, and call `attach-to-robot` for the sim sensor prim.

## Workflow (do the steps in order, ask where marked)

### 1. Intake: what is known, what must be asked
Need all four. Anything missing from files or the user: ask, with concrete options. Never guess a dimension, mass, pose or orientation (state what is quoted, measured or estimated).
1. **Robot description**: format (URDF / xacro / USD / MJCF / SDF), path, and whether a base file may be copied.
2. **Device**: type, model, datasheet, 3D file (STEP/STL/OBJ/USD), mass, mounting interface (bolt pattern, connector), sensor parameters.
3. **Mount**: parent link, pose relative to it, purpose (what must it see or measure), add / replace / remove.
4. **Targets**: which outputs (URDF, USD for Isaac Sim, MJCF, SDF) and which consumers (MoveIt, cuRobo, Lula, ros2_control, a controller, a dataset generator).

### 2. Inspect the robot (never assume the structure)
Run `inspect_robot_urdf.py`. For USD or MJCF, read the prim / body tree the same way (USD: `Usd.PrimRange`, `UsdPhysics.*Joint`, articulation root; MJCF: `<body>` tree, `<joint>`, `<site>`).
Record: root link, base type (fixed to world or free/floating), up axis and forward axis of the base frame, unit scale (mm vs m, `metersPerUnit`), movable chain from base to the mount link, existing devices on the robot.
Link naming differs per robot (`gripper_end`, `tool0`, `ee_link`, `link_eef`, `head_link`, `base_link`, `imu_link`); do not hard-code names. Prefer ROS conventions if the robot has them: `base_link`, `tool0` (tool flange), `base_footprint` (mobile).

### 3. Write the device spec (one small file next to the generator)
```yaml
name: oak4d            # prefix for every link/joint/material
type: camera           # camera | depth_camera | lidar | imu | gps | force_torque | tactile | gripper | tool | payload | other
source: {model: ..., datasheet: ..., cad: ...}      # cite the file; "quoted" vs "measured" for mass
frame_convention: {up: +Z, forward: +X, verified: false}   # from the CAD file; verified only by a photo or the user
mass_kg: 0.674  mass_source: quoted      # COM and inertia: from CAD volume or a primitive; label as estimate
mount: {parent: <link>, xyz: [..], rpy: [..], interface: "4 x M3 on 26.8 mm square", source: ...}
collision: convex_hull | boxes | none
sensor: { ... see section 5 ... }
```
Unknown field = "unknown, ask", not a default.

### 4. Choose the attach point (decide with the user, show a picture)
Decide the link by what the device must do, not by name:
- **Hand-eye / wrist** (camera, tool changer, F/T sensor): last wrist link (flange). F/T sensors go *between* flange and tool.
- **Replace the end effector**: remove the gripper subtree (and its mimic/drive joints), keep or recreate a TCP frame at the new working point, say what happens to the old TCP frame.
- **Fixed to the body**: chassis / base_link / torso (lidar, GPS, IMU, depth camera). Pick a link that does not move relative to the thing being measured.
- **On a moving non-leaf link** (head, neck, pan-tilt, forearm): allowed, but the pose changes with joints; record which joints move it.
- **Leaf link ambiguity** (humanoid has hands, feet, head; mobile manipulators have two tips): never pick "the" end effector yourself, ask.

Show the mount on a render (frame axes drawn at the mount, old vs new) before building. Save the before and after images and give their paths.

### 5. Frames and sensor conventions (the usual source of silent bugs)
- Body-style frame (ROS REP-103): x forward, y left, z up. **Camera optical frame**: z forward, x right, y down; from a body frame it is `rpy = (-pi/2, 0, -pi/2)` (the script's `--optical` flag). Only the optical frame is used for intrinsics and point clouds.
- **USD camera prim** looks along **-Z** with +Y up; **MuJoCo camera** looks along -z, y up (180 deg about X from an optical frame). A camera prim that looks parallel to the scene renders plain background: print its world forward/up and check.
- **Lidar**: 2D scan plane normal and zero-angle direction; 3D rotating: axis up. Needs a clear 360 deg (or its own FOV) without the robot body; minimum range from the datasheet. Isaac Sim RTX lidar uses a config (rays, rpm, ranges); do not invent them, take them from the datasheet.
- **IMU**: at rest it must read +g along "up" (specific force), 0 angular rate. Position matters on a rigid body (offset from COM adds centripetal/tangential terms); mount orientation matters (sign flips). Noise density, bias, rate from the datasheet; if missing, mark the model noise-free and say so.
- **GPS**: needs open sky in the real world; in sim only a frame and a geodetic origin.
- **Force/torque, tactile**: frame at the sensing surface; sign convention (reaction on parent or child) from the datasheet.
- **Stereo / multi-lens devices**: one body + one frame per lens (left/right names from the datasheet, not from the CAD file) + baseline; extrinsics between lenses stay inside the device.
- **Identical devices** (4 cameras, 2 lidars, left/right wrist): different `--prefix` each (`cam_front_`, `cam_rear_`), mirrored mounts flip signs of y and roll.
- Add stable names the consumers use: `<name>_link` (body), `<name>_<sensor>_optical_frame`, plus `tcp`-style frame if the device defines a working point.
- Calibration: the CAD pose is **nominal**. Keep the calibrated extrinsics (from hand-eye or lidar-to-body calibration) in a separate file that overrides the mount; record `nominal` vs `calibrated`.

### 6. Build with the generator
1. Copy the pattern of `attach_device_urdf.py` (or call it). Add the device links under the parent through one fixed joint named `<name>_mount_joint`.
2. Keep frame-only links (no mass) if consumers need them; the Isaac URDF importer drops massless fixed links when `merge_fixed_joints=True`, so set `merge_fixed_joints=False` and give frame links a tiny inertial (1e-4 kg), or the frames vanish.
3. Mass: add the device mass, COM and inertia to the mount link or its own link. Parallel-axis shift if you fold it into the parent. Do not scale a mesh to make it fit.
4. Collision: use a convex hull or boxes; never the full visual mesh. Disable collision between the device and its parent / neighbours (URDF/PhysX filtered pairs, MJCF `contype`/`exclude`), else it self-collides at the mount.
5. Meshes: rebase relative paths; `package://` needs the package root; check units (STL in mm needs `scale="0.001 0.001 0.001"` or a converted copy); STEP files can be Y-up or mirrored.
6. Outputs per target: URDF always; USD via the Isaac URDF importer (the platform does this in `lib/agentic_robotics/onboarding.py`, `_import_from_urdf`, and caches the result at the robot's `usd_path`); MJCF via a builder; sensors added as sim prims in the sensor layer (USD `Camera`/`Lidar`/IMU prim under the device frame; MJCF `<camera>`, `<site>` + `<sensor>`).
7. Nested rigid bodies in USD: a device that is its own rigid body under a rigid-body link needs a joint, or must not carry RigidBodyAPI (the Seeed reBot USD failed this way: `CreateJoint - no bodies defined at body0 and body1`, 0 DOF). Do not add children inside instanced meshes; add the device as a sibling Xform with the parent's transform.
8. Name the output `<robot>_<device>[_<variant>].<ext>` and keep the base file untouched.

### 7. Validate (all of it, report each line pass / fail / not run)
- Structure: one root, no duplicate names, every joint's links exist, no link with two parents (script checks this).
- **Kinematics regression**: forward kinematics of every original link and joint unchanged to 1e-6 m vs the base (compare before/after at several joint samples). A replaced end effector changes only the removed subtree.
- Mass: total = base + device (minus removed parts); print both.
- Mount pose: the device frame in the world equals what the user approved (print position and forward/up vectors).
- Sim load (Isaac Sim headless): stage opens, articulation found, DOF count equals base DOF (minus removed joints), no PhysX errors in the log, base stays fixed or free as in the base, joints still reach targets, no NaN after N steps.
- **Sensor really works** (the step usually skipped): camera renders a non-empty image that changes when the arm moves; lidar returns hits at a known object at a known distance; IMU reads +g at rest and the right sign after a known rotation; F/T reads the weight of a known mass. Open the image / print the numbers; do not claim "it works" from "it loads".
- **Self-occlusion**: how much of the field of view / scan is blocked by the robot itself (cast rays or render with the robot's own mask). Report the fraction and the directions.
- **Reachability / clearance** for movable mounts: sample reachable poses, count device-vs-robot and device-vs-scene collisions (the repo found 1.9% for the OAK wrist), minimum working distance of the device (camera minimum focus / stereo minimum depth, lidar minimum range from the datasheet) versus the closest object.
- Consumers: update planner / IK / controller configs that list links or joints (MoveIt SRDF end-effector group and planning group, cuRobo / Lula robot descriptor and collision spheres, ros2_control joint list, controller gains, keyboard/teleop scripts). A removed gripper joint still named in a controller is a runtime error.
- Show a before / after image with its path and a tree diff (links and joints added / removed).

### 8. Report
State plainly: what was attached, where (parent, pose, source of the pose), what mass and inertia were used and their source, outputs and their paths, validation lines, **what was not verified**, open questions.

## Edge cases to check (each one has bitten a robot-device project)
**Structure**
- Robot has no URDF, only USD or MJCF: author the device as a separate layer / included file, not in the robot file.
- Floating base (humanoid, rover, quadruped, drone): do not add a world-fixed joint, do not fix the articulation root to the world; the base frame moves with the robot.
- Closed kinematic chains and parallel robots: URDF cannot hold loops, MJCF needs equality constraints; attach to a link, not to a loop joint.
- Mimic joints (parallel gripper fingers): removing one finger breaks the other; remove both with their drives.
- Several leaf links, several roots (mobile manipulator = base + arm), two arms with mirrored links: ask which one, apply the mirror rule.
- Wheeled rovers: sensors go on the chassis frame, not on suspension / rocker / bogie links that move; check `base_link` versus `base_footprint` height (ground clearance changes the lidar height).
- Humanoid: head camera belongs on the head link after the neck joints (pose moves with the neck), IMU on pelvis / torso, F/T at wrist or ankle; "end effector" is ambiguous.
- Drone: IMU belongs at the flight controller location with the vibration source in mind; gimbal camera = device with its own joints; propeller wash and prop blockage in FOV.
- Existing sensor already at the same place or with the same name (the repo arm already has `oak4d_pro_link`): detect and ask replace / keep both; otherwise duplicate frames and topics.
- Device with its own joints (pan-tilt, gimbal, rotating lidar head, gripper swap): keep joints, limits, effort, drives, damping; add them to the controller list.
- Tool changer / swappable interface: keep a generic `tool0` frame (flange) and a device `<name>_mount` frame so devices swap without touching the robot.
- Removal: remove the links and joints, then fix every reference (controllers, planners, scripts, TCP frame); regenerate from base instead of editing the variant.

**Geometry and numbers**
- STEP/STL up axis and handedness differ; mesh in mm; mesh origin not at the mount face; verify bbox size against the datasheet.
- Left/right lens names or the "up" direction known only from the CAD file: mark `verified: false`, ask for a photo of the real unit.
- Mass / COM / inertia missing: ask. If the user gives "quoted, not weighed", keep the label. A payload rating of the arm that is not in a spec: say "no spec found", do not invent one.
- Heavier end effector: check gravity sag with P-only drives, joint effort limits, controller gains; rerun the joint tracking test (repo: joint 2 torque spike 149 N*m versus 36 limit with raw step commands; use smooth trajectories).
- Cable bend radius, connector clearance, vent and thermal faces: not modelled by default; list them as not verified.
- Mount interface check: hole pattern, thread, wall thickness, flange recess match between holder and robot (use the CAD scripts); a printed holder needs its own mass and strength check.
- Coordinate clash with existing frames: the new mount must not change any original link pose (regression above).

**Simulation**
- Importer drops massless links; `merge_fixed_joints` fuses them and mass: choose deliberately.
- Self-collision off in Isaac (repo USD): decide and say so; a device colliding with its parent at rest is a mount bug.
- Instanceable USD meshes show 0 meshes in a plain traversal (use instance proxies).
- Revolute limits stored in degrees in imported USD, radians in URDF: convert, do not compare raw.
- Drive gains per degree vs per radian (divide by 57.3); damping 0 oscillates; gripper drives need stiffer gains.
- Sensor rendering needs GPU and warm-up frames; capture writes need ~240 frames before the file exists; a headless renderer can hang or lose its shader cache (repo had both).
- Multiple identical robots or devices in one scene: unique prim paths and topic namespaces.
- Sensor latency, rolling shutter, noise: the sim default is ideal; say so when comparing to real data (this project is also a CV learning vehicle: explain the real-vs-simulated differences).

**Process**
- Ask before building when the pose, parent link, frame convention or mass is not in a source file; show the picture first.
- Back up before large changes; log decisions as deviations.
- Regenerate USD/MJCF from the URDF generator; never hand-edit the outputs.
- Vendor CAD licences: record them next to the mesh files.
