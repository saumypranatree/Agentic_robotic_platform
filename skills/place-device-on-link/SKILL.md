---
name: place-device-on-link
description: Put a camera, sensor or tool flush on the outer surface of the link it is mounted on, for ANY robot, instead of at the link's origin (which is usually buried inside the arm, so the device is invisible or floats). Use when a mounted camera/sensor is "not visible", "inside the arm", "floating", "in the wrong place", or when choosing the xyz offset for attach-device-to-robot / build_robot. Measures the geometry; no per-robot numbers.
---

# Place a device on a link's outer surface

## Why this is needed
A URDF link's frame origin is its joint, not its outside. On a UR10e `wrist_3_link` the origin is the wrist's
rotation centre; the flange face is 12 cm away along y. A device attached at `xyz="0 0 0"` sits inside the housing:
the build "succeeds" and the camera is not visible. Link axes differ per robot, so there is no universal offset.

## What it does (`lib/agentic_robotics/placement.py`, used by `build_robot`)
1. Import the robot with the device at the link origin, only to measure.
2. Take the mount link's own geometry (child links excluded) as a box in the link's frame, and the device's box.
3. Outward direction = the axis from the link origin to the centre of that box with the largest component, and its
   sign (the way the link extends away from its joint; the tool axis on a tip link).
4. Shift the device so its inner face touches the link's face in that direction, centred on the other two axes.
5. Write that into the device joint's `origin xyz` in the merged URDF and import again. Register once.
Your own `xyz` is then an **extra offset from that spot** (default `0 0 0` = flush on the face).

## How to use it
- Automatic: `build_robot(..., auto_place=true)` (the default). The reply has
  `placement: {mode, face, mount_xyz, auto_delta_m}`; report the face (`+y`, `-z`, ...).
- Manual: `auto_place=false` and give `xyz` from the link origin (the old behaviour).
- To check any robot afterwards: `check_physics` lists, per joint, the gap between a link's geometry and its parent's
  (`attachments`) with `closing_offset_m`; a device with a gap over 1 cm is reported, over 5 cm as floating.

## When it cannot decide (and says so)
- The mount link has no geometry (a bare `tool0` frame): the origin already is the flange; nothing is moved.
- The link's geometry is centred within 1 cm of its origin: no clear outer side. The device stays at the origin plus
  your offset, with a warning in `warnings`.
- A **middle** link of the arm (a clamp on the forearm) is placed on its far end face, at the next joint, not on a
  side. Give an `xyz` offset for a side mount.

## Not handled
Orientation: the device keeps `rpy` as given (default 0), so a camera's lens may not face outward. Set `rpy` for that.
The face is a bounding-box face: on a curved or stepped link the device touches the box, not every part of the surface.

## Verified on (live sim, default offset)
UR10e wrist_3 (+y), ARX L5 link6 (+x), KUKA iiwa14 link7 (+z), AgileX Piper link6 (+z), with a camera USD and a camera
URDF: gap 0.0 m in each, no placement finding from the physics audit.
