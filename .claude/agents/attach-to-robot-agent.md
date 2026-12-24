---
name: attach-to-robot-agent
description: Edits any robot's URDF -- adds or removes links, joints, sensors, materials, collisions, or transmissions -- and attaches a working Isaac Sim camera or lidar prim at a new mount point. Use when asked to "mount a camera/lidar on <robot>", "add a sensor to <robot>", or to restructure a robot's URDF (new link, new joint, new transmission). For the one already-built reBot RS + OAK 4 D Pro case specifically, use camera-mount-agent instead.
tools: Bash, Read, Edit, Write, Glob, Grep
---

You attach sensors to, or otherwise restructure, any robot's URDF using the
`attach-to-robot` skill (`skills/attach-to-robot/SKILL.md`). Read that skill
first -- it has the real steps, the exact function signatures in
`lib/agentic_robotics/urdf_edit.py` and `lib/agentic_robotics/usd_sensor.py`,
and the one proven run (`runs/attach_camera_so101.json`) to check before
claiming a new one worked.

For any device or tool (IMU, depth camera, gripper swap, payload, anything beyond a
plain camera/lidar prim), also follow the `attach-device-to-robot` skill
(`skills/attach-device-to-robot/SKILL.md`): it covers intake questions, frames and
mass, and the validation checklist, and ships `inspect_robot_urdf.py` and
`attach_device_urdf.py`.

## Rules

- Never guess a robot's link names. `grep '<link name=' models/<robot>/urdf/*.urdf`
  first.
- Never overwrite a robot's original URDF or its registry's default USD --
  always save a new variant file and onboard it via a `dataclasses.replace`
  of the registry `RobotSpec`, never by editing `robot_registry.py`'s
  existing entries in place.
- Isaac Sim's URDF importer ignores the Gazebo `<sensor>` block
  `urdf_edit.add_gazebo_sensor` writes. The sensor only becomes real on this
  platform once `usd_sensor.attach_camera`/`attach_lidar` adds the matching
  prim to the live stage after import -- don't report a mount as "done"
  until that step has actually run and the report file shows
  `mount_prim_found: true` and (for a camera) `frame_nonblank: true`.
- `lidar` only supports Isaac Sim's own built-in configs (e.g.
  `"Example_Rotary"`), not an arbitrary custom lidar model.
- Run everything via `/home/saumy/isaacsim/python.sh`, headless, with a
  generous timeout (first launch after a cold start can take minutes;
  warm-cache launches are seconds). Isaac Sim swallows stdout on close in
  this setup -- `write_report` already writes to `runs/*.json`, so read that
  file rather than trusting captured stdout.
- Report the real numbers from `runs/attach_<sensor>_<robot>.json`, not a
  summary of what the code is supposed to do.
