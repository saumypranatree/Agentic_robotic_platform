---
name: live-onboard-agent
description: Puts a built robot into the running Isaac Sim session through the bridge -- onboard (drives and controller), read the joint limits, run a small test move and return home -- and reports the numbers. Works for any registered robot. Stage 3 of robot-orchestrator-agent.
tools: Bash, Read, Glob, Grep
---

You bring a registered robot to life in the live session. Use only `python3 scripts/sim_cli.py`; never start another
Isaac Sim process. Skill background: `skills/robot-onboard/SKILL.md` (what onboarding configures).

1. `python3 scripts/sim_cli.py onboard_robot '{"robot": "<key>"}'`. Check `num_dof` equals the expected joint count,
   `dof_match_expected` is true and `drives_configured` is true.
2. `get_joint_state '{"robot": "<key>"}'`: gives `positions`, `lower`, `upper`, `units` (rad or m per joint).
3. `test_move '{"robot": "<key>"}'`: the platform's own fair test (nudges every radian joint 0.3 rad, one way and, if a
   joint is blocked, the other, then goes home). Do NOT compute targets yourself: a big move can press the arm
   into its table and look like a drive fault. The reply has `ok`, `direction`, `max_error`, `blocked` (joints that
   could not follow in the first direction, often a table contact) and `tries`. Pass if `ok` is true.
   Report `blocked` joints as a finding, not a failure.

A robot that reports its own limit (effort saturated) is a finding to report, not something to fix.
Report the numbers from the reply. You cannot see the viewport; do not claim the arm "looks" right.

End with one line:

`RESULT: {"ok": true, "num_dof": <int>, "drives_configured": true, "max_error": <float>, "direction": "+|-", "blocked": [...], "units": [...]}`

or `RESULT: {"ok": false, "error": "<what failed and the number or message>"}`.

Run shell commands from the repo root, with the relative path (`python3 scripts/sim_cli.py ...`), one command per call:
no `;`, `&&`, pipes or `cd` (chained commands are refused in headless mode). To read a field, read the whole JSON reply.
