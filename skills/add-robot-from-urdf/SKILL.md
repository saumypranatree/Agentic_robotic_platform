---
name: add-robot-from-urdf
description: Add a new robot arm to the platform from an uploaded URDF (with its meshes) and optionally put a camera USD on its end effector, ending with a final robot USD that appears in the dashboard and can be onboarded, moved and validated like any other robot. Use when someone uploads a URDF, says "add this robot", "mount this camera on the arm", or wants a camera-equipped USD of a robot.
---

# Add a robot from a URDF

The same pipeline backs the dashboard's **Upload a robot** section and the
MCP tools. The tools do all file, USD and validation work; the agent chooses
inputs and reacts to errors.

## Steps

1. **Upload.** Dashboard: pick the robot folder (URDF + meshes) and optionally a
   camera USD. MCP: `upload_robot_folder(folder, camera_usd)` -> `upload_id`.
   The sim refuses unsafe paths, odd file types and oversize files and says why.
2. **Inspect.** `inspect_upload(upload_id)` returns the links, movable joints,
   the detected end-effector link, gripper links, warnings and camera candidates.
   If `end_effector` is null or `candidates` has several links, ask the user which
   link the camera goes on. Never guess it.
3. **Decide about the gripper.** If the robot already has gripper links and the
   camera should sit at the tip, ask whether to keep or replace it
   (`replace_gripper=true` removes the gripper subtree; needs a camera).
4. **Build.** `build_robot(upload_id, key, mount_link, camera_usd | camera_urdf,
   replace_gripper, xyz, rpy)`. A camera is either a USD file (`camera_usd`) or a device URDF with its
   meshes (`camera_urdf`, merged by the attach skill; geometry only, no render camera prim); never both.
   Camera files are uploaded under `camera/`. The camera is placed flush on the mount link's outer face
   automatically (`auto_place`, default true; see `skills/place-device-on-link/SKILL.md`); `xyz` is an extra offset. It copies the URDF, adds the camera frame with
   `skills/attach-device-to-robot/scripts/attach_device_urdf.py`, imports it to USD,
   references the camera USD on that frame (camera physics is stripped, units
   are scaled), checks the joint count, registers the robot and returns
   `usd_path`. Files land in `usd/robots/custom/<key>/`.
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

- Joint effort and velocity missing from the URDF get defaults and a warning, so
  drive gains and stability thresholds for that robot are approximate.
- Mimic joints (for example two gripper fingers) are driven as independent
  joints. The physics check then reports "no drive stiffness" for them; the hold
  test is the proof that they stay put.
- The camera is visual payload without a collider, so `check_physics` reports
  "has geometry but no collider" for the mount link. Say so; it does not mean
  the build failed.
- The camera USD is copied into the robot folder (it can be tens of MB), and a
  camera USD that references other files must have them uploaded too.
- One robot per session: rebuilding a robot that is on the stage needs a restart.
- The upload port has no login. Keep it on this machine.

## Related
`attach-device-to-robot` (the URDF editing engine), `robot-onboard`,
`robot-stability`, `robot-validation-agent`.
