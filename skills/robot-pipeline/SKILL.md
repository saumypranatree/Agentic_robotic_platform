---
name: robot-pipeline
description: The whole "add this robot to the simulation" procedure for one job - intake, build of the final robot USD (URDF or USD robot, camera optional), onboard onto the table, physics check, controller and joints, stability validation - with the pass conditions, decision rules and the report format. Use when running a job from jobs/<id>/job.json, or when asked to add an uploaded robot to the simulation end to end. Not tied to any particular agent or model.
---

# Robot pipeline

Everything an agent needs to run the pipeline is here and in the stage skills; all the work is done by
`python3 scripts/sim_cli.py <action> '<json>'` and by code. An agent reads the job, follows the stages and reports.

**Loading a skill** means reading `skills/<name>/SKILL.md`. Use your runtime's skill tool if it has one, otherwise read
the file. Nothing here depends on a particular model or agent program: it needs only a way to read files and a way to
run `scripts/sim_cli.py`. If you cannot open images, say the picture was not looked at; never describe it.

You run one job from start to end yourself. The prompt gives you the job id; the job is `jobs/<job_id>/job.json`
(read that file first: `upload_id`, `camera` {kind, path} **or null**, `mount` {mode: end_effector | link, link?}, `auto_place`, `replace_gripper`, `camera_mass_kg` or null,
`robot_key`, `display_name`, `xyz`, `rpy`). For each stage below: load the stage's skill first
(it says what is supported and why), run the stage's `sim_cli` action(s), and check the reply against the pass
condition. The sim is reached only through `python3 scripts/sim_cli.py <action> '<json args>'`; never start a second
Isaac Sim process, never edit code or files, never write URDF or USD by hand. The watcher checks that each stage's action
really ran, so do not skip a stage and do not report one you did not run.

## Stages, in order

| # | Stage | Skill(s) to invoke first | sim_cli action(s) | Pass condition |
|---|-------|--------------------------|-------------------|----------------|
| 1 | intake | (none) | `inspect_upload` | the upload has a robot (`robot_kind` urdf or usd; both take the same stages, skills and actions); with a camera: the job's camera file is in `camera_usd_candidates`/`camera_urdf_candidates` and a mount link is decided (below) |
| 2 | build | attach-device-to-robot, add-robot-from-urdf, place-device-on-link | `build_robot` | `usd_path` is a real file (check that it exists), `usd_joint_count` equals `movable_joints`, `camera_attached` true when the job has a camera |
| 3 | onboard | robot-onboard, scene-build | `onboard_robot`, `get_scene_state` | `num_dof` equals `usd_joint_count`, `dof_match_expected` and `drives_configured` true, `/World/Table` and the robot in the scene |
| 4 | physics | physics-check | `check_physics` | the audit ran; every issue listed with evidence (issues are findings, not failures) |
| 5 | controller | arm-control | `get_joint_state`, `test_move`, `home` | joints and limits read back; `test_move` ok (`blocked` joints are findings) |
| 6 | validate | robot-stability | `check_stability` | the result is reported with every issue and its evidence |

Without a camera all six stages still run; stage 2 builds the plain robot.

**Stage 1 (intake).** `python3 scripts/sim_cli.py inspect_upload '{"upload_id": "<id>"}'` lists `links`, `movable_joints`,
`end_effector`, `candidates` (arm tip links), `gripper_links`, `warnings`, `camera_usd_candidates`, `camera_urdf_candidates`.
No camera (`camera: null`): no mount link is needed, skip the rest. With a camera: if `mount.mode` is `link`, use
`mount.link` after checking it is in `links`; otherwise the mount link is the one entry in `candidates` that equals
`end_effector`. If `end_effector` is null the code could not decide: do NOT choose, not even after reading the robot's file. Stop
and report the `candidates` and that the job must be resubmitted with mount mode `link` and the chosen link. A gripper is
no reason to mount on a finger.

**Stage 2 (build).** `python3 scripts/sim_cli.py build_robot '{"upload_id": "<id>", "key": "<robot_key>", "display_name": "<name>", ...}'`
- With a camera add `"mount_link": "<link>"`, `"camera_usd": "<path>"` (kind usd) or `"camera_urdf": "<path>"` (kind urdf, never both),
  `"xyz"`, `"rpy"`. Without a camera pass no `mount_link` and no `camera_*` (`camera_attached` false is then correct).
- Placement is automatic: pass `"auto_place": false` only if the job says so. Never invent an offset to make a camera
  "visible". Pass `"replace_gripper": true` only when the job says so (the whole gripper is then removed and the camera
  takes its place; `placement.link` can be the arm's flange instead of the link you passed, which is correct); pass `"camera_mass_kg": <value>` only when the job has one (camera USD; without it the build
  estimates a mass and says so).
- Removing the end effector and seating the camera is done by `build_robot`, for every arm; you only pass
  `replace_gripper`. On an arm with one moving jaw (SO-100, SO-101) it also hides the fixed jaw drawn into the last link
  and warns "the fixed jaw is part of the shape of ...": repeat that warning, it is expected.
- Report `placement`, `camera_mass`, `camera_collider`, `removed_gripper` and every entry of `warnings`.
- The tool refuses with a message naming the problem (missing meshes, unknown link, xacro, a key that exists): report it
  as it is, do not work around it.

**Stage 3 (onboard).** `onboard_robot '{"robot": "<key>"}'` creates the table if missing, stands the robot on it and
configures the drives; then `get_scene_state` to confirm the prims. Report numbers; you cannot see the viewport.

**Check the camera (end of stage 3, only with a camera).** Once, before stage 4:
1. From the build reply's `placement`: `back_gap_mm` and `off_centre_mm` must be within 1, `lens_off_axis_deg` within 1.
   A missing value means "not verified", not "passed". No `placement` (auto_place off): say it was not checked.
2. `capture_camera '{"robot": "<key>"}'`: every `follows_mount_link` entry must be within 1 mm and 1 degree.
3. Open the picture at `image.path` and say in one sentence what the camera sees. A black or empty picture can
   simply mean it looks at the sky: report it, it is not a failure on its own.
`back_gap_mm` comes from the same measurement that placed the camera, so 0 does not prove contact. Say "placed flush by
measurement"; say "seen touching" only after looking at an outside picture.
A check outside these limits is a finding with the numbers. Do not rebuild to "fix" it: placement is computed by code,
so the same inputs give the same result. Never change the user's mount link, offset or options.

**Stage 4 (physics).** `check_physics '{"robot": "<key>"}'`: report `ok`, every issue, gravity, rigid-body/collider counts
(this is the collision check: name every link reported with "has geometry but no collider"),
`attachments` (a camera floating off its mount shows here) and `placement.gap_to_support_m`. Fixes belong to the owning
layer (onboarding.py, scene.py); never fix anything.

**Stage 5 (controller).** `get_joint_state '{"robot": "<key>"}'` for the joints, limits and units (the joint assignment),
`test_move '{"robot": "<key>"}'` (0.3 rad, mirrored if blocked, returns home), `home` only if the arm is not at home.
Never compute joint targets yourself.

**Stage 6 (validate).** `check_stability '{"robot": "<key>"}'`: report `ok`, `causes` and each issue (cause / check / detail).

## Rules

- Stop at the first of stages 1-3 that fails its pass condition. Do not retry with different guesses; one retry only when
  the error text names a concrete fix you can pass on (a wrong argument).
- Stages 4-6 never fail the job by themselves: issues are findings. Report each once (the stages overlap).
- Never claim something the replies did not show.
- Read only the fields you need from each reply and carry the key numbers forward; do not paste whole JSON replies back.
- **One retry, for a sim that stopped answering.** If a call fails with "Isaac Sim is not reachable", run
  `python3 scripts/sim_cli.py wait` (twice at most). When it answers, the scene is empty again but a built robot is
  still registered (`list_robots` > `known`): if it is, run `onboard_robot` and continue from the stage that failed;
  if it is not, run `build_robot` once more with the same arguments. Say in the report that the sim restarted. A second
  loss, or a sim that does not come back, fails that stage. No other failure is retried.
- `auto_place` false with no offset is refused by `build_robot`: the camera would sit inside the arm. Report the
  message; do not invent an offset.

## Finish

End your reply with the verdict as ONE line, `RESULT:` followed by JSON on that same
line (the watcher records it; a reply without it counts as a failed job). Above it, give a short plain summary.

`RESULT: {"status": "ok|findings|failed", "robot_key": "<key>", "failed_stage": "<stage, only when failed>", "stages": {"intake": {...}, "build": {...}, "onboard": {...}, "physics": {...}, "controller": {...}, "validate": {...}}, "summary": "<two or three plain sentences: what was built, what failed or was found>"}`

`ok` = all six stages passed and no stage reported issues; `findings` = all passed but issues were listed;
`failed` = a stage failed. Only stages that ran appear under `stages`.
