"""local_agent with a scripted model and a fake sim: the rules hold whatever the model does. No GPU, no Isaac Sim."""
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))
sys.path.insert(0, str(ROOT / "scripts"))
import agent_watcher as W  # noqa: E402
import local_agent as L  # noqa: E402

JOB = {"id": "jabcdef1", "upload_id": "u1", "camera": {"kind": "usd", "path": "camera/c.usd"}, "mount": {"mode": "end_effector"},
       "auto_place": True, "replace_gripper": True, "camera_mass_kg": None, "robot_key": "arm", "display_name": "Arm",
       "xyz": "0 0 0", "rpy": "0 0 0"}
BUILD = {"upload_id": "u1", "key": "arm", "mount_link": "l2", "camera_usd": "camera/c.usd", "replace_gripper": True}
ME = {"robot": "arm"}


def sim(action, **args):
    return {"tool_calls": [{"id": "c", "function": {"name": "sim", "arguments": json.dumps({"action": action, "args": args})}}]}


def skill(*names):
    return {"tool_calls": [{"id": n, "function": {"name": "load_skill", "arguments": json.dumps({"name": n})}} for n in names]}


def verdict(status, **more):
    return {"content": "Summary.\nRESULT: " + json.dumps({"status": status, "robot_key": "arm", "summary": "s", **more})}


GOOD = [sim("inspect_upload", upload_id="u1"), skill("attach-device-to-robot", "add-robot-from-urdf", "place-device-on-link"),
        sim("build_robot", **BUILD), skill("robot-onboard", "scene-build"), sim("onboard_robot", **ME), sim("capture_camera", **ME),
        skill("physics-check"), sim("check_physics", **ME), skill("arm-control"), sim("test_move", **ME),
        skill("robot-stability"), sim("check_stability", **ME)]


@pytest.fixture
def play(monkeypatch, capsys):
    def run(replies, job=JOB, **answers):
        calls, seen = [], []

        def call(action, args=None, timeout=0):
            calls.append((action, args))
            default = {"inspect_upload": {"end_effector": "l2", "candidates": ["l2"]}}
            return answers.get(action, default.get(action, {"ok": True, "issues": []}))

        script = iter(replies)

        def chat(messages, base_url, model, tools=None, timeout=0):
            seen[:] = messages
            return next(script)

        monkeypatch.setattr(L.sim_cli, "call", call)
        text, _ = L.orchestrate(job, chat)
        events = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
        return W.parse_result(text), calls, seen, events
    return run


def test_whole_job(play):
    result, calls, _, events = play([*GOOD, verdict("ok")])
    assert result["status"] == "ok"
    assert [a for a, _ in calls] == ["inspect_upload", "build_robot", "onboard_robot", "capture_camera", "check_physics", "test_move", "check_stability"]
    ids, actions, stages = {}, set(), []
    for event in events:  # the watcher reads these events exactly like Claude's
        stages.append(W.summarize_event(event, ids)[1])
        for block in event["message"]["content"]:
            actions.add(W.sim_action((block.get("input") or {}).get("command", "")))
    assert W.missing_stages(actions) == [] and [s for s in dict.fromkeys(stages) if s] == W.STAGES


def test_refuses_skipped_skill_and_stage(play):
    result, calls, seen, events = play([sim("build_robot", **BUILD), sim("inspect_upload", upload_id="u1"), sim("build_robot", **BUILD),
                                        verdict("failed", failed_stage="build")])
    assert [a for a, _ in calls] == ["inspect_upload"] and result["status"] == "failed"
    replies = [m["content"] for m in seen if m["role"] == "tool"]
    assert "stage intake is not done" in replies[0] and "load the skills of stage build" in replies[2]
    assert not any(W.summarize_event(e)[1] == "build" for e in events)  # a refused call is no evidence for the watcher


@pytest.mark.parametrize("change", [{"replace_gripper": False}, {"mount_link": "l1"}, {"camera_usd": None}, {"xyz": "0 0 0.05"}, {"key": "other"}])
def test_build_arguments_must_be_the_jobs(play, change):
    _, calls, seen, _ = play([*GOOD[:2], sim("build_robot", **{**BUILD, **change}), verdict("failed", failed_stage="build")])
    assert "build_robot" not in [a for a, _ in calls]
    assert next(iter(change)) in [m["content"] for m in seen if m["role"] == "tool"][-1]


def test_undecided_end_effector_is_never_guessed(play):
    _, calls, seen, _ = play([*GOOD[:3], verdict("failed", failed_stage="intake")], inspect_upload={"end_effector": None, "candidates": ["a", "b"]})
    assert [a for a, _ in calls] == ["inspect_upload"]
    assert "Do not choose one" in [m["content"] for m in seen if m["role"] == "tool"][-1]


def test_verdict_must_match_the_replies(play):
    result, _, seen, _ = play([*GOOD[:3], verdict("ok"), *GOOD[3:], verdict("ok"), verdict("findings")],
                              check_physics={"ok": False, "issues": ["link5: no collider"]})
    asks = [m["content"] for m in seen if m["role"] == "user"][1:]
    assert "these stages are not done" in asks[0] and "link5: no collider" in asks[1] and result["status"] == "findings"
    assert play([{"content": "done!"}] * 4)[0]["status"] == "failed"  # never a verdict


def test_build_fails_twice_then_stops(play):
    _, calls, seen, _ = play([*GOOD[:2], *[sim("build_robot", **BUILD)] * 3, verdict("failed", failed_stage="build")], build_robot={"error": "bad mesh"})
    assert [a for a, _ in calls].count("build_robot") == 2 and "failed twice" in [m["content"] for m in seen if m["role"] == "tool"][-1]


def test_no_camera_needs_no_mount_link(play):
    plain = {"upload_id": "u1", "key": "arm"}
    job = {**JOB, "camera": None, "replace_gripper": False}
    assert play([*GOOD[:2], sim("build_robot", **plain), *GOOD[3:], verdict("ok")], job=job)[0]["status"] == "ok"


def test_runtime_is_a_setting(monkeypatch):
    monkeypatch.setenv("AGENT_RUNTIME", "local")
    assert W.agent_command("8")[0][-1].endswith("local_agent.py")
    monkeypatch.setenv("AGENT_RUNTIME", "x")
    with pytest.raises(ValueError):
        W.agent_command("8")
    monkeypatch.delenv("AGENT_RUNTIME")
    assert "--agent" in W.agent_command("8")[0]


def test_joint_errors_from_home_are_not_a_failure(play):
    result, _, _, events = play([*GOOD, sim("home", **ME), verdict("ok")], home={"error": [0.0001, 0.0002]})
    assert result["status"] == "ok" and "is_error" not in json.dumps(events)


def test_findings_the_model_leaves_out_are_still_reported(play):
    result = play([*GOOD, verdict("findings", stages={"validate": {"issues": []}})],
                  check_stability={"ok": False, "issues": ["joint1 drifts"]})[0]
    assert result["check_findings"] == ['check_stability: "joint1 drifts"'] and "joint1 drifts" in result["summary"]
