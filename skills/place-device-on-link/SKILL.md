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
3. Outward direction = the arm's last rotation axis (a tool flange is square to it), on the side facing away from the
   previous link (`camera_view.tool_face`). The flange centre is on that same axis. Only when the joints do not tell:
   the box axis reaching farthest from the link origin, centred on the box. (The shape alone put the Sawyer's camera on
   the side of its wrist and the ARX L5's 37 mm above its flange.)
4. Turn a camera so its lens looks in that direction and its back faces the link (`mount_pose`). The lens direction is
   read from the camera's own camera prim, else from the side its lens parts (mesh/material named lens, pupil, glass)
   sit on. The roll is a quarter turn that keeps the image upright at the robot's zero pose; if the lens points
   straight up or down, the camera's long side follows the face's long side.
5. Shift the device so its back touches the link's face in that direction, centred on the flange axis.
   - The face is the link's surface **under the device** (`physics_check.surface_reach`), not the far end of the whole
     link: a camera built into the side of a wrist (TM12) sticks out further than the flange.
   - The device's back is its **body** (`placement.seated_box`): a thin connector behind it (the Sensing cameras' plug,
     Unitree Z1 case) is let into the face, at most 2 cm, instead of holding the body off it.
6. Write that into the device joint (the `origin` in the merged URDF, or the fixed joint in the USD of a robot that came as USD), import again, and measure the result:
   `back_gap_mm`, `off_centre_mm` and `lens_off_axis_deg` should all be about 0. Register once.
Your own `xyz` is then an **extra offset from that spot** (default `0 0 0` = flush on the face).

## How to use it
- Automatic: `build_robot(..., auto_place=true)` (the default). The reply has
  `placement: {link, mode, face, mount_xyz, mount_rpy, lens_from, back_gap_mm, off_centre_mm, lens_off_axis_deg}`; report the face, where the
  lens direction came from, and the three check values. A non-zero `rpy` of your own replaces the automatic turn.
- Manual: `auto_place=false` and give `xyz` from the link origin (the old behaviour).
- To check any robot afterwards: `check_physics` lists, per joint, the gap between a link's geometry and its parent's
  (`attachments`) with `closing_offset_m`; a device with a gap over 1 cm is reported, over 5 cm as floating.

## When it cannot decide (and says so)
- The mount link has no geometry (a bare `tool0` or `flange` frame): the build uses the link with a shape it is fixed
  to instead (`placement.link` names it). When there is none, the origin already is the flange; nothing is moved.
- The link's geometry is centred within 1 cm of its origin: no clear outer side. The device stays at the origin plus
  your offset, with a warning in `warnings`.
- A **middle** link of the arm (a clamp on the forearm) is placed on its far end face, at the next joint, not on a
  side. Give an `xyz` offset for a side mount.

## Not handled
A camera model with no camera prim and no lens parts is placed but not turned, with a warning: ask the user for `rpy`,
do not guess. Lens parts give no "up", so such a camera's image could be upside down (never sideways).
The device touches the highest point of the surface under it: on a curved or stepped face there can still be a gap
elsewhere. `back_gap_mm` is measured against the same numbers it was placed with, so it cannot prove contact on its own:
**look at the picture** from outside before reporting a mount as flush.

## Verified on (live sim, default offset)
UR10e wrist_3 (+y), ARX L5 link6 (+x), KUKA iiwa14 link7 (+z), AgileX Piper link6 (+z), with a camera USD and a camera
URDF: gap 0.0 m in each, no placement finding from the physics audit. With the turn (`evaluation/check_mount.py`): Piper,
UR10e, iiwa14, ARX L5 and Panda, back within 0.04 mm of the face, lens within 0.04 deg of its axis.
