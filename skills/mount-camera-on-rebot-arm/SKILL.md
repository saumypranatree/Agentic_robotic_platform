---
name: mount-camera-on-rebot-arm
description: Replace the gripper of the reBot RS arm with a rigid wrist camera (Luxonis OAK 4 D Pro, holder "D") in URDF and Isaac Sim USD. Use when onboarding the reBot RS arm with a wrist camera into this platform, or when asked about the camera already mounted on it.
---

# Mount a camera on the reBot RS wrist (OAK 4 D Pro, holder D)

This camera mount was built and validated in a separate CAD source-of-truth
repo, `/home/saumy/pranatree_work/robotics/robotic_arm_cad/rebot_arm/Rebot_Arm_description`
(call it `$R`; its own skill is `$R/.claude/skills/mount-camera-on-rebot-arm/SKILL.md`).
This platform consumes the **ready-made outputs** of that work -- it does
not duplicate the CAD/FreeCAD/collision-check toolchain that produced them.

## Ready-made outputs (already in this repo -- use these first)

- URDF: [models/rebot_rs/urdf/ReBot_Arm_RS_oak4d_D.urdf](../../models/rebot_rs/urdf/ReBot_Arm_RS_oak4d_D.urdf)
  (gripper removed, all added joints fixed, meshes in metres, no scale)
- Isaac USD: [usd/robots/rebot_rs/ReBot_Arm_RS_oak4d_D.usd](../../usd/robots/rebot_rs/ReBot_Arm_RS_oak4d_D.usd)
  (needs the `configuration/` folder beside it, also present)
- Camera config/intrinsics: [usd/robots/rebot_rs/oak4d_pro_config.json](../../usd/robots/rebot_rs/oak4d_pro_config.json)
- **This is already the default `REBOT_RS` entry in
  [robot_registry.py](../../lib/agentic_robotics/robot_registry.py)** --
  onboarding `rebot_rs` through the `robot-onboard` skill already loads
  this camera-equipped arm, not a bare one. There is nothing extra to run
  to "use" this skill day to day.

## Robot facts
Joints (revolute, rad, effort N*m) are unchanged from the bare arm --
joint1 -2.8..2.8 (36); joint2 0..3.14 (36); joint3 0..3.14 (36); joint4
-1.57..1.57 (14); joint5 -1.57..1.57 (14); joint6 -3.14..3.14 (14). The
camera link chain adds no DOF (all fixed joints), confirmed by this
platform's own onboarding runs (`num_dof: 6` in `runs/onboard_rebot_rs.json`).

## Link chain added (all fixed, identity from link6)
link6 -> `oak4_D_adapter_link` -> `oak4_D_cradle_link` -> `oak4_D_cap_right_link`;
camera `oak4d_pro_link` is a child of the cradle at xyz 0 0 0.0904 (m).
Frames: `oak4_rgb_optical_frame`, `oak4_stereo_pos_x_optical_frame` (+0.0375),
`oak4_stereo_neg_x_optical_frame` (-0.0375). `tcp` = RGB optical frame;
`gripper_end` is kept as an empty legacy frame (old TCP pose differs).
Optics: RGB f 4.7442 mm, sensor 6.4 x 4.8 mm (~68 x 53 deg); stereo
f ~2.35-2.41 mm, 3.84 x 2.4 mm, baseline 75 mm. Mass: camera 0.674 kg
(quoted, not weighed); printed holder ~0.114 kg solid PETG (upper bound).

## Regenerate or adapt to a different camera -- do this in `$R`, not here

This repo does not hold the FreeCAD/trimesh/fcl/MuJoCo collision-checking
toolchain that built the mount (holder CAD, URDF/MJCF/USD generation,
7/7 kinematics regression, exact-mesh collision sweep, RRT trajectory
validation) -- that's CAD-authoring work that belongs in the CAD
source-of-truth repo, not in this simulation/control platform. To
regenerate the mount, swap the camera, or port the pattern to another
camera (D405/D435i/Gemini2/UVC32 are already supported there for both RS
and DM), work in `$R/Camera/scripts/` per `$R`'s own SKILL.md, then copy
the new ready-made URDF + USD into this repo's `models/` and `usd/`
exactly as was done here.

## Known issues (tell the user, do not hide)
- 224 of 11,781 reachable poses (1.9%) collide: camera/holder vs base_link,
  link1, link2 (no simple joint-limit fix). The USD has self-collision
  OFF. A planner needs an exact-mesh keep-out check; this platform's
  `ArmController` does not do that yet -- it only clamps to joint limits.
- Isaac: raw step commands spike torque (joint2 ~149 N*m vs 36 N*m limit)
  -- this platform's `ArmController.move_to()` already handles this via a
  minimum-jerk trajectory, never a single `apply_action` jump.
- At this platform's own "home" pose (all joints at 0), joints 3 and 4
  are torque-saturated holding the arm's weight against gravity (see
  `REBOT_RS`'s notes in `robot_registry.py` and `runs/controller_demo_rebot_rs.json`)
  -- confirmed with this camera attached, not caused by it.

## Not verified
Flange thread (M3 assumed), camera "up" axis and left/right lens names
(STEP only), connector/vent positions vs the real unit, real camera
weight/COM, print fit, any Isaac RGB render of this camera (headless
renderer hung in the source repo), live articulation in the Isaac GUI,
payload rating of the arm (no vendor spec found).
