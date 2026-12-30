---
name: add-robot-from-urdf
description: Add a new robot arm to the platform from an uploaded URDF (with its meshes) or, when there is no URDF, from the robot's USD file, and optionally put a camera USD on its end effector, ending with a final robot USD that appears in the dashboard and can be onboarded, moved and validated like any other robot. Use when someone uploads a robot URDF or a robot USD, says "add this robot", "mount this camera on the arm", or wants a camera-equipped USD of a robot.
---

# Add a robot from a URDF or a USD

The same pipeline backs the dashboard's **Upload a robot** section and the
MCP tools. The tools do all file, USD and validation work; the agent chooses
inputs and reacts to errors.

## URDF or USD: the same steps

`inspect_upload` says which one it found (`robot_kind`). A URDF wins when both are there. Every step, option and report
field below is the same for both; only the build differs inside:

| | robot URDF | robot USD (no URDF) |
|---|---|---|
| Joints, limits, end effector, gripper | read from the URDF | read from the USD's physics (degrees turned into radians), same rules |
| Gripper replaced | its links are cut from a copy of the URDF | its links and joints are switched off in `<key>.usd`, a new file that references a copy of the robot's own; the source is never edited |
| Camera frame | merged into the URDF, then imported | a link fixed to the mount link in `<key>.usd` |
| Camera | USD or device URDF | USD only |

A robot USD must be in metres, Z up, with a default prim, rigid bodies and joints. Refused with the reason: a model
without physics, closed loops, mobile bases, spherical or free joints. Give it by path (`import_path`, dashboard "Read
robot"): the files it references in its own folder come with it.

## Steps

1. **Upload.** Dashboard: pick the robot folder (URDF + meshes) and optionally a
   camera USD. MCP: `upload_robot_folder(folder, camera_usd)` -> `upload_id`.
   The sim refuses unsafe paths, odd file types and oversize files and says why.
2. **Inspect.** `inspect_upload(upload_id)` returns the links, movable joints,
   the detected end-effector link, gripper links, warnings and camera candidates.
   If `end_effector` is null or `candidates` has several links, ask the user which
   link the camera goes on. Never guess it.
3. **Decide about the gripper.** If the robot already has gripper links and the
   camera should sit at the tip, ask whether to keep or replace it. The dashboard checkbox "Replace the
   robot's gripper with the camera" sets `replace_gripper` in the job; follow the job, never decide it. `true` removes
   the whole gripper before the camera frame is added, so the camera takes its place and the robot has fewer joints; it
   needs a camera. The whole gripper means the fingers and, when the link they hang off is itself bolted on (a Panda's
   hand, an OnRobot body), that link too: the camera then goes on the arm's own flange (`replace_mount`). When the
   fingers hang straight off a wrist link that a joint moves (Piper, SO-100), that link belongs to the arm and stays. If no gripper is detected nothing is removed, the camera still mounts on the
   mount link, and the report has a warning saying so. When the end effector is a tool frame that belongs to the gripper,
   the frame is removed too and the camera goes on the flange they were bolted to (`placement.link` names it).
   **One moving jaw (SO-100, SO-101).** Only the moving jaw is a separate link; the fixed jaw is drawn into the last
   link (`jaw_link` in the inspection, usually `gripper`). With `replace_gripper` the build removes the moving jaw AND
   hides that link's shape and colliders, keeping the link, its joint (wrist roll) and mass; the camera sits on that
   joint. The reply warns "the fixed jaw is part of the shape of ...": repeat it in the report. The hidden shape also
   held the wrist-roll motor's housing, so the camera looks a little detached from the forearm side: that is expected.
   A large camera can overload these small arms; `test_move` then reports the blocked joints. Report it, do not rebuild.
4. **Build.** `build_robot(upload_id, key, mount_link, camera_usd | camera_urdf,
   replace_gripper, xyz, rpy)`. A camera is either a USD file (`camera_usd`) or a device URDF with its
   meshes (`camera_urdf`, merged by the attach skill; geometry only, no render camera prim); never both.
   Camera files are uploaded under `camera/`. A camera split over several USD files (Luxonis OAK) must be imported by
   path (`import_path`, or the dashboard's "Use path"): the files it references in its own folder are copied with it. The
   browser's single-file picker sends only the one file, so its geometry would be missing. The camera's back is placed flush on the mount link's outer face with its lens looking away from the arm
   automatically (`auto_place`, default true; see `skills/place-device-on-link/SKILL.md`); `xyz` is an extra offset. For a URDF it copies the file, adds the camera frame with
   `skills/attach-device-to-robot/scripts/attach_device_urdf.py`, imports it to USD,
   references the camera USD on that frame (the camera's own physics is replaced by the camera physics below,
   units are scaled), checks the joint count, registers the robot and returns `usd_path`. Files land in
   `usd/robots/custom/<key>/`.
   **Camera physics** (camera USD): an invisible box collider the size of the camera; a mass (`camera_mass_kg`
   when given, else estimated from the box volume at 1000 kg/m3 and reported as `estimated`) with a solid-box
   inertia; and a filtered pair so the camera does not collide with its mount link. The report has
   `camera_mass` {kg, source}, `camera_collider` and `camera_ignores`. A camera **URDF** keeps the `<inertial>` and
   `<collision>` of its own file (a camera mass cannot be given for it).
5. **Use it.** `onboard_robot(key)` puts it on the table (drives, controller,
   sliders come from its own joint list), then `move_to`, `check_physics`,
   `check_stability` as for any robot.

## What it supports

Fixed-base arms with revolute or prismatic joints and meshes referenced by
relative path. Clear errors, not crashes, for: xacro files, floating bases,
`package://` or absolute mesh paths, missing meshes, a camera USD without a
default prim, unknown links, and keys that are not lowercase letters, digits,
`_` or `-`, or that belong to a built-in robot.

## Known limits (state them, do not hide them)

- `auto_place=false` with a camera needs an `xyz` or `rpy`; without one the build is refused (the camera would sit inside
  the arm).

- A camera USD that cannot see closer than 5 cm (USD's default is 1 m) gets a near limit of 1 cm, named in `warnings`.
- A robot USD often has no real effort limit; one is then assumed and named in `warnings`. The drives always get this
  platform's gains, not the ones in the USD.
- One moving part at the tip (SO-100's jaw) looks like an arm's last link; it counts as a gripper only when its link or
  joint name says jaw, finger, gripper or claw.

- Joint effort and velocity missing from the URDF get defaults and a warning, so
  drive gains and stability thresholds for that robot are approximate.
- Mimic joints (for example two gripper fingers) are driven as independent
  joints. The physics check then reports "no drive stiffness" for them; the hold
  test is the proof that they stay put.
- The camera mass and inertia are those of a solid box, centred on the camera's bounding box; an estimated
  mass is a guess from size alone (say "estimated"). The mount link's own mass and inertia are not recomputed
  with the camera on it.
- The camera USD is copied into the robot folder (it can be tens of MB), and a
  camera USD that references other files must have them uploaded too.
- One robot per session: rebuilding a robot that is on the stage needs a restart.
- The upload port has no login. Keep it on this machine.

## Related
`robot-pipeline` (the whole job, stage by stage), `attach-device-to-robot` (the URDF editing engine), `robot-onboard`,
`robot-stability`, `robot-validation-agent`.
