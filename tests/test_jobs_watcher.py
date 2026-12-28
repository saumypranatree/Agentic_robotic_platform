"""Job queue + host watcher, offline: a fake `claude` binary stands in for the real agent run.

    python3 tests/test_jobs_watcher.py
"""
import json
import os
import stat
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))
sys.path.insert(0, str(ROOT / "scripts"))
from agentic_robotics import jobs as J  # noqa: E402
import agent_watcher as W  # noqa: E402
import sim_cli  # noqa: E402

CAM = {"kind": "usd", "path": "camera/c.usd"}


def raises(fn, text, exc=J.JobError):
    try:
        fn()
    except exc as e:
        assert text in str(e), (text, str(e))
        return
    raise AssertionError(f"expected {exc.__name__} containing {text!r}")


def test_queue():
    root = Path(tempfile.mkdtemp())
    a = J.new_job("u1", CAM, "arm_a", "Arm A", root=root)
    b = J.new_job("u1", CAM, "arm_b", "Arm B", root=root)
    assert J.read_job(a["id"], root)["status"] == J.QUEUED
    assert (root / a["id"]).stat().st_mode & 0o777 == 0o777  # the host user and the container both write here
    first = J.claim_next(root)
    assert first["id"] == a["id"] and first["status"] == J.RUNNING
    assert J.claim_next(root)["id"] == b["id"]  # each job claimed once, oldest first
    J.log(a["id"], "hello", root)
    assert J.tail_log(a["id"], root)[-1].endswith("hello")
    assert J.read_result(a["id"], root) is None
    (root / a["id"] / "result.json").write_text("not json")
    assert J.read_result(a["id"], root) is None
    (root / a["id"] / "result.json").write_text('["list"]')
    assert J.read_result(a["id"], root) is None
    raises(lambda: J.new_job("u1", {"kind": "stl", "path": "x"}, "k", "K", root=root), "camera needs")
    nocam = J.new_job("u1", None, "plain", "Plain", root=root)  # a robot without a camera
    assert J.read_job(nocam["id"], root)["camera"] is None and J.claim_next(root)["robot_key"] == "plain"
    assert J.read_job(a["id"], root)["mount"] == {"mode": "end_effector"}  # the default
    assert J.read_job(a["id"], root)["auto_place"] is True and J.new_job("u1", CAM, "k9", "K", root=root, auto_place=False)["auto_place"] is False
    assert J.claim_next(root)["robot_key"] == "k9"  # queued after b, ahead of c below
    c = J.new_job("u1", CAM, "arm_c", "Arm C", root=root, mount={"mode": "link", "link": "link3"})
    assert J.read_job(c["id"], root)["mount"] == {"mode": "link", "link": "link3"}
    for bad in ({"mode": "link"}, {"mode": "elsewhere"}, {"mode": "link", "link": ""}):
        raises(lambda: J.new_job("u1", CAM, "k", "K", root=root, mount=bad), "mount must be")
    assert J.claim_next(root)["id"] == c["id"]
    for bad in ("../x", "j/../../etc", "", "J123456", "jab"):
        raises(lambda: J.read_job(bad, root), "bad job id")
    raises(lambda: J.read_job("jabcdef12", root), "no job")
    assert J.unique_key("Piper Arm!", {"piper_arm"}) != "piper_arm"
    assert J.unique_key("9lives", set())[0].isalpha()


def test_stale_jobs_fail_on_watcher_start():
    root = Path(tempfile.mkdtemp())
    j = J.new_job("u", CAM, "k", "K", root=root)
    J.claim_next(root)
    W.fail_stale(root)
    after = J.read_job(j["id"], root)
    assert after["status"] == J.FAILED and "watcher stopped" in after["summary"]


def test_event_summaries():
    ids = {}
    # one agent: a stage skill names its stage, a sim action tags the stage too
    lines, stage = W.summarize_event({"type": "assistant", "message": {"content": [
        {"type": "tool_use", "name": "Skill", "input": {"skill": "physics-check"}}]}}, ids)
    assert stage == "physics" and lines == ["[robot-orchestrator-agent] Stage 4/6 (physics): skill: physics-check"], (lines, stage)
    lines, stage = W.summarize_event({"type": "assistant", "message": {"content": [
        {"type": "tool_use", "name": "Bash", "input": {"command": "python3 scripts/sim_cli.py check_physics '{\"robot\": \"a\"}'"}}]}}, ids)
    assert stage == "physics" and lines[0].startswith("[robot-orchestrator-agent] $ python3 scripts/sim_cli.py check_physics"), lines
    lines, stage = W.summarize_event({"type": "assistant", "message": {"content": [
        {"type": "tool_use", "name": "Skill", "input": {"skill": "something-else"}}]}}, ids)
    assert stage is None and lines == ["[robot-orchestrator-agent] skill: something-else"], lines
    assert W.sim_action("python3 scripts/sim_cli.py --help") is None and W.sim_action("cat x") is None
    assert W.missing_stages({"inspect_upload", "build_robot"}) == ["onboard", "physics", "controller", "validate"]
    assert W.missing_stages(None) == [] and W.missing_stages(set(W.ACTION_STAGE)) == []
    # a nested sub-agent (manual use) is still attributed through parent_tool_use_id
    W.summarize_event({"type": "assistant", "message": {"content": [
        {"type": "tool_use", "id": "tu1", "name": "Agent", "input": {"subagent_type": "physics-check-agent", "description": "audit"}}]}}, ids)
    assert ids == {"tu1": "physics-check-agent"}
    lines, stage = W.summarize_event({"type": "assistant", "parent_tool_use_id": "tu1", "message": {"content": [
        {"type": "tool_use", "name": "Skill", "input": {"skill": "physics-check"}}]}}, ids)
    assert lines == ["[physics-check-agent] Stage 4/6 (physics): skill: physics-check"], lines
    lines, _ = W.summarize_event({"type": "assistant", "parent_tool_use_id": "unknown", "message": {"content": [
        {"type": "text", "text": "hello"}]}}, ids)
    assert lines == ["[sub-agent] hello"], lines
    lines, _ = W.summarize_event({"type": "assistant", "message": {"content": [{"type": "tool_use", "name": "Read",
                                  "input": {"file_path": "/x/job.json"}}]}})
    assert lines == ["[robot-orchestrator-agent] Read /x/job.json"], lines
    lines, _ = W.summarize_event({"type": "user", "parent_tool_use_id": "tu1", "message": {"content": [
        {"type": "tool_result", "is_error": True, "content": "denied"}, {"type": "tool_result", "content": "fine"}]}}, ids)
    assert lines == ["[physics-check-agent] tool error: denied"], lines
    lines, _ = W.summarize_event({"type": "result", "subtype": "success", "num_turns": 7, "total_cost_usd": 1.234})
    assert "success" in lines[0] and "$1.23" in lines[0], lines
    assert len(W.STAGES) == 6 and set(W.ACTION_STAGE.values()) == set(W.STAGES) == set(W.SKILL_STAGE.values()) | {"intake"}
    # shapes seen in real streams: string content, string blocks, a non-dict message, block lists with junk
    for odd in ({"type": "user", "message": {"content": ["plain string", {"type": "tool_result", "content": "x"}]}},
                {"type": "user", "message": "just text"}, {"type": "assistant", "message": {"content": [None, 3, "s"]}},
                {"type": "user", "message": {"content": "prompt text"}}):
        assert W.summarize_event(odd) == ([], None), odd
    for junk in ({}, {"type": "assistant"}, {"type": "assistant", "message": {"content": "str"}}, {"type": "system"}):
        assert W.summarize_event(junk) == ([], None), junk


def test_final_state_trusts_only_the_sim():
    job = {"robot_key": "arm_a"}
    ok = {"status": "ok", "summary": "built"}
    assert W.final_state(job, ok, ["arm_a"], 0, False) == ("ok", "built")
    assert W.final_state(job, {"status": "findings", "summary": "s"}, ["arm_a"], 0, False)[0] == "findings"
    st, why = W.final_state(job, ok, [], 0, False)  # the agent claims success but the robot is not on the stage
    assert st == "failed" and "not on the stage" in why, (st, why)
    assert W.final_state(job, ok, None, 0, False)[0] == "failed"  # sim unreachable: cannot confirm
    st, why = W.final_state(job, {"status": "failed", "failed_stage": "build", "summary": "bad mesh"}, [], 0, False)
    assert st == "failed" and "build" in why and "bad mesh" in why
    assert W.final_state(job, None, ["arm_a"], 0, False)[0] == "failed"
    assert W.final_state(job, {"status": "great"}, ["arm_a"], 0, False)[0] == "failed"
    assert "timed out" in W.final_state(job, ok, ["arm_a"], -9, True)[1]


def test_parse_result():
    P = W.parse_result
    assert P('text\nRESULT: {"status": "ok"}') == {"status": "ok"}
    assert P('RESULT: {"status": "ok"}\n') == {"status": "ok"}
    assert P('`RESULT: {"status": "failed"}`') == {"status": "failed"}
    assert P('RESULT: {"a": 1}\nlater\nRESULT: {"a": 2}') == {"a": 2}  # the last one counts
    for bad in ("", None, "no verdict here", "RESULT: not json", "RESULT: [1, 2]", 'RESULT {"a": 1}'):
        assert P(bad) is None, bad


def test_command_is_locked_down():
    cmd = W.build_command("claude", "3")
    assert cmd[:3] == ["claude", "-p", "--agent"] and cmd[3] == W.ORCHESTRATOR
    assert "--dangerously-skip-permissions" not in cmd and "bypassPermissions" not in cmd
    allowed = cmd[cmd.index("--allowedTools") + 1:]
    assert allowed == W.ALLOWED_TOOLS, allowed
    assert "Skill" in allowed and "Agent" in allowed
    assert "Bash" not in allowed and not any(a.startswith(("Write", "Edit")) for a in allowed), allowed  # read-only agents
    assert cmd[cmd.index("--max-budget-usd") + 1] == "3"


FAKE = r'''#!/usr/bin/env python3
import json, os, sys
prompt = sys.stdin.read()
job = prompt.split("job ")[1].split(".")[0]
mode = os.environ["FAKE_MODE"]
def emit(e): print(json.dumps(e), flush=True)
emit({"type": "system", "subtype": "init"})
emit({"type": "assistant", "message": {"content": [{"type": "tool_use", "name": "Skill", "input": {"skill": "robot-onboard"}}]}})
acts = ["inspect_upload", "build_robot", "onboard_robot", "check_physics", "test_move", "check_stability"]
if mode == "skip":
    acts.remove("check_physics")
for a in acts:
    emit({"type": "assistant", "message": {"content": [{"type": "tool_use", "name": "Bash",
          "input": {"command": "python3 scripts/sim_cli.py " + a + " '{}'"}}]}})
if mode == "hang":
    import time; time.sleep(60)
reply = ""
if mode != "crash":
    status = {"ok": "ok", "lie": "ok", "skip": "ok", "fail": "failed"}[mode]
    body = {"status": status, "robot_key": "arm_a", "summary": "done" if status == "ok" else "mesh missing"}
    if status == "failed":
        body["failed_stage"] = "build"
    reply = "All done.\nRESULT: " + json.dumps(body)
else:
    reply = "I got stuck."
print("not json, a plain CLI line")
emit({"type": "result", "subtype": "success", "num_turns": 3, "total_cost_usd": 0.5, "result": reply})
sys.exit(1 if mode == "crash" else 0)
'''


def run_with(mode, onboarded, timeout_min="30"):
    root = Path(tempfile.mkdtemp())
    fake = root / "fakeclaude"
    fake.write_text(FAKE)
    fake.chmod(fake.stat().st_mode | stat.S_IXUSR)
    os.environ.update(AGENT_CLAUDE_BIN=str(fake), FAKE_MODE=mode, JOBS_DIR=str(root), AGENT_JOB_TIMEOUT_MIN=timeout_min)
    sim_cli.call = lambda action, args=None, timeout=0: (
        {"onboarded": onboarded} if onboarded is not None else {"error": "unreachable"})
    job = J.new_job("u1", CAM, "arm_a", "Arm A", root=root)
    W.run_job(J.claim_next(root), root)
    return J.read_job(job["id"], root), J.tail_log(job["id"], root)


def test_run_job_end_to_end_with_fake_claude():
    job, log = run_with("ok", ["arm_a"])
    assert job["status"] == "ok" and job["summary"] == "done" and job["stage"] == "done", job
    text = "\n".join(log)
    assert "[robot-orchestrator-agent] Stage 3/6 (onboard): skill: robot-onboard" in text and "$ python3 scripts/sim_cli.py check_physics" in text and "plain CLI line" in text and "agent run finished" in text, text
    job, _ = run_with("lie", [])  # result.json says ok, the sim has no robot
    assert job["status"] == "failed" and "not on the stage" in job["summary"], job
    job, _ = run_with("skip", ["arm_a"])  # the agent never ran the physics check but says ok
    assert job["status"] == "failed" and "never ran: physics" in job["summary"], job
    assert "check_physics" not in J.read_result(job["id"], Path(os.environ["JOBS_DIR"]))["actions_seen"]
    job, _ = run_with("fail", [])
    assert job["status"] == "failed" and "failed at build" in job["summary"] and "mesh missing" in job["summary"], job
    job, _ = run_with("crash", ["arm_a"])
    assert job["status"] == "failed" and "without writing a valid result" in job["summary"], job
    job, _ = run_with("ok", None)  # sim cannot confirm
    assert job["status"] == "failed" and "could not be asked" in job["summary"], job


def test_timeout_stops_the_agent():
    job, _ = run_with("hang", ["arm_a"], timeout_min="0.02")  # 1.2 s
    assert job["status"] == "failed" and "timed out" in job["summary"], job


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
    print("jobs/watcher tests passed")
