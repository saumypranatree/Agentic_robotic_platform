---
name: attach-to-robot
description: General URDF/robot-model editing -- add or remove links, joints, sensors, materials, collisions, inertials, and transmissions on ANY robot in robot_registry.py (SO-101, reBot RS, or any future arm/AMR/humanoid added there), then attach a working Isaac Sim camera or lidar prim at the new mount point. Use when asked to mount a sensor on a robot, add a LiDAR to an AMR, attach a camera to a humanoid, or otherwise restructure a robot's URDF (joints, frames, materials, transmissions) -- not just the one specific reBot RS + OAK 4 D Pro case (see mount-camera-on-rebot-arm for that).
---

# Attach something to any robot

This is the general case the `mount-camera-on-rebot-arm` skill is one instance
of. Where that skill documents one already-built camera mount on one robot,
this skill is how you build a **new** mount -- any link/joint/sensor/material/
transmission edit, on any robot -- from scratch.

## Two layers

1. **URDF structure** (`lib/agentic_robotics/urdf_edit.py`) -- plain
   `xml.etree.ElementTree` editing, no Isaac Sim dependency, safe to unit
   test on its own. Covers:
   - `add_link` / `remove_link` -- `<visual>`/`<collision>`/`<inertial>`,
     mesh filename, material name/rgba. Removing a link also removes any
     `<joint>` that references it (a dangling reference makes the URDF
     unparsable), and reports what it removed.
   - `add_joint` / `remove_joint` -- any type (`fixed`/`revolute`/`prismatic`/
     `continuous`), `<origin>`, `<axis>`, `<limit>` (required for
     revolute/prismatic), `<dynamics>`, `<safety_controller>`, `<mimic>`,
     `<calibration>`.
   - `add_material` -- top-level reusable `<material>` (`<color>` rgba or
     `<texture>`).
   - `add_transmission` / `remove_transmission` -- `ros_control` actuator
     mapping for an existing joint.
   - `add_gazebo_sensor` / `add_gazebo_plugin` / `set_gazebo_link_flag`
     (`selfCollide`/`gravity`/`kinematic`) / `set_gazebo_mu` -- the Gazebo
     extension block (`<gazebo reference="link">...`), for portability to
     real Gazebo/ROS. **Isaac Sim's URDF importer does not read this block**
     -- it's documentation/portability only here, not what makes the sensor
     work on this platform.

2. **Isaac Sim sensor prim** (`lib/agentic_robotics/usd_sensor.py`) -- what
   actually makes a sensor functional *on this platform*, added to the live
   stage after the edited URDF is re-imported:
   - `attach_camera(mount_prim_path, ...)` -- same pattern as the proven
     reBot camera-validation script: a `Camera` prim under the mount link,
     `initialize()`d, readable via `get_rgba()`.
   - `attach_lidar(mount_prim_path, config="Example_Rotary", ...)` -- the
     `IsaacSensorCreateRtxLidar` kit command. Only Isaac Sim's own supported
     lidar configs work (not an arbitrary custom lidar model).

## Steps

1. `urdf_edit.load(spec.urdf_path)` the target robot's URDF (any robot from
   `robot_registry.get_robot(key)`).
2. `add_link` a small mount link (near-zero mass is fine for a sensor
   bracket) at the point you want to attach something, then `add_joint`
   (usually `fixed`) connecting it to an existing link (check real link
   names with `grep '<link name=' <urdf>` -- don't guess them).
3. Optionally `add_gazebo_sensor`/`add_material`/`add_transmission` for
   portability or other structural changes.
4. `urdf_edit.save(tree, <new path>)` -- **never overwrite the original
   URDF**; save a variant (e.g. `so101_with_camera.urdf`) so the registry's
   proven default is untouched.
5. Build a variant `RobotSpec` with `dataclasses.replace(base_spec,
   urdf_path=<variant>, usd_path=<new usd path>, mount_prim=<new prim
   path>)` and `onboard_robot(world, variant_spec)` -- reuses the existing
   URDF-import path in `onboarding.py` unmodified.
6. Find the new mount link's resolved stage path by walking
   `Usd.PrimRange(stage.GetPrimAtPath(variant_spec.mount_prim))` and matching
   `prim.GetName() == <mount_link_name>` -- don't assume a fixed nesting
   depth; Isaac's importer's prim hierarchy isn't guaranteed flat.
7. `usd_sensor.attach_camera(...)` or `attach_lidar(...)` at that path, then
   step the world a few times and read the camera frame / check the lidar
   prim is valid before declaring success.

`scripts/attach_sensor_demo.py` runs this whole pipeline end to end and
writes `runs/attach_<sensor>_<robot>.json` -- read that for exact numbers
before trusting a new attach ran correctly, same as every other skill here.

## Run it

```
./python.sh /home/saumy/agentic_robotics/scripts/attach_sensor_demo.py \
    --robot so101 --mount-link wrist_link --sensor camera --headless
```

from `/home/saumy/isaacsim`. `--mount-link` must be a real link name in that
robot's URDF (`grep '<link name=' models/<robot>/urdf/*.urdf`); `--sensor`
is `camera` or `lidar`.
