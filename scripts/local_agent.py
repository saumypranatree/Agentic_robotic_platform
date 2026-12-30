#!/usr/bin/env python3
"""The orchestrator agent on any model: runs one pipeline job through an OpenAI-compatible chat server
(llama.cpp's llama-server, Ollama, vLLM, ...) instead of Claude.

It follows the same skills (skills/robot-pipeline and the stage skills) and uses the same sim actions as the Claude
orchestrator. It reads the watcher's prompt on stdin and prints the same stream-json events, so the watcher treats both
alike. The model picks the steps; code refuses the ones that break the rules (a stage out of order, a stage whose skill
was not loaded, build arguments that differ from the job, a verdict the replies do not support), so a weak model fails
instead of building the wrong robot. Standard library only.

    echo "Run the robot pipeline for job <id>." | python3 scripts/local_agent.py
Env: AGENT_BASE_URL (default http://127.0.0.1:8080/v1, llama-server), AGENT_MODEL (llama-server ignores it).
"""
from __future__ import annotations

import json
import os
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))
sys.path.insert(0, str(ROOT / "scripts"))
import agent_watcher as watcher  # noqa: E402
import sim_cli  # noqa: E402
from agentic_robotics import agent_loop, jobs  # noqa: E402

BASE_URL = os.environ.get("AGENT_BASE_URL") or "http://127.0.0.1:8080/v1"
MODEL = os.environ.get("AGENT_MODEL") or "local"
MAX_STEPS = 50
MAX_BUILDS = 2  # the first try, and one more when the error names a fix
MAX_BAD_VERDICTS = 3
MAX_VALUE_CHARS = 1200  # of one field of a sim reply: the audits return whole tables
# Every action the pipeline skill names, by stage. The stage's own action (watcher.ACTION_STAGE) proves it ran.
STAGE_ACTIONS = {"intake": ["inspect_upload"], "build": ["build_robot"],
                 "onboard": ["onboard_robot", "get_scene_state", "capture_camera"], "physics": ["check_physics"],
                 "controller": ["get_joint_state", "test_move", "home"], "validate": ["check_stability"]}
STAGE_OF = {action: stage for stage, actions in STAGE_ACTIONS.items() for action in actions}
PROOF = {stage: action for action, stage in watcher.ACTION_STAGE.items()}
ANYTIME = ["list_robots", "wait"]

RULES = """You are the robot orchestrator agent. You run one job from start to end by calling tools, following the
robot-pipeline skill below. In this runtime:
- `load_skill` loads a stage's skill. Load the skills the stage table names before you run that stage's action.
- `sim` runs one sim_cli action: where the skill says `python3 scripts/sim_cli.py <action> '<json>'`, call sim with that
  action and those arguments. There is no shell, and you cannot read other files or open pictures.
- Work one stage at a time, in order. Read every reply before the next call.
- When all stages are done, or one of stages 1-3 failed, answer without a tool call: a short summary, then the RESULT line."""

TOOLS = [
    {"type": "function", "function": {
        "name": "load_skill", "description": "Load the instructions of one skill.",
        "parameters": {"type": "object", "properties": {
            "name": {"type": "string", "enum": list(watcher.SKILL_STAGE)}}, "required": ["name"]}}},
    {"type": "function", "function": {
        "name": "sim", "description": "Run one action on the simulator and get its JSON reply.",
        "parameters": {"type": "object", "properties": {
            "action": {"type": "string", "enum": [*STAGE_OF, *ANYTIME]},
            "args": {"type": "object", "description": "the action's JSON arguments, as the robot-pipeline skill shows them"}},
            "required": ["action", "args"]}}},
]


def skill_text(name: str) -> str:
    return re.sub(r"\A---.*?---\s*", "", (ROOT / "skills" / name / "SKILL.md").read_text(), flags=re.S)


def compact(reply: dict) -> str:
    """The reply as the model reads it: host paths, and no field longer than MAX_VALUE_CHARS."""
    out = {}
    for key, value in reply.items():
        text = json.dumps(value)
        out[key] = value if len(text) <= MAX_VALUE_CHARS else text[:MAX_VALUE_CHARS] + " ... (cut)"
    return json.dumps(out).replace(sim_cli.CONTAINER_REPO, sim_cli.HOST_REPO)


def failure(reply: dict) -> str:
    """The error message of a sim reply, or "". `home` and `move_to` use the key `error` for a list of joint errors."""
    error = reply.get("error")
    return "" if not error or isinstance(error, list) else str(error)


class Run:
    """What has happened in this job so far, and what may happen next."""

    def __init__(self, job: dict):
        self.job = job
        self.skills: set[str] = set()
        self.done: set[str] = set()  # stages whose own action came back without an error
        self.ran: set[str] = set()  # actions that reached the sim
        self.builds = 0
        self.inspected: dict = {}
        self.findings: list[str] = []

    def build_problem(self, args: dict) -> str | None:
        """The build arguments must be the job's: the user chose them, not the model."""
        job, camera = self.job, self.job.get("camera")
        want = {"upload_id": job["upload_id"], "key": job["robot_key"], "replace_gripper": bool(job.get("replace_gripper")),
                "auto_place": job.get("auto_place", True), "camera_mass_kg": job.get("camera_mass_kg"),
                "xyz": job.get("xyz") or "0 0 0", "rpy": job.get("rpy") or "0 0 0",
                "camera_usd": None, "camera_urdf": None, "mount_link": None}
        if camera:
            want["camera_" + camera["kind"]] = camera["path"]
            mount = job.get("mount") or {}
            want["mount_link"] = mount["link"] if mount.get("mode") == "link" else self.inspected.get("end_effector")
            if not want["mount_link"]:
                return ("the end effector could not be decided, so there is no mount link. Do not choose one: finish with "
                        f"status failed, failed_stage intake, and list the candidates {self.inspected.get('candidates')}")
        absent = {"replace_gripper": False, "auto_place": True, "xyz": "0 0 0", "rpy": "0 0 0"}
        wrong = [f"{name} must be {json.dumps(value) if value is not None else 'left out'}"
                 for name, value in want.items() if (args.get(name) if args.get(name) is not None else absent.get(name)) != value]
        return "these arguments differ from the job: " + "; ".join(wrong) if wrong else None

    def refuse(self, action: str, args: dict) -> str | None:
        """Why this call may not run now, or None."""
        if action in ANYTIME:
            return None
        stage = STAGE_OF.get(action)
        if stage is None:
            return f"unknown action {action!r}; the actions are {[*STAGE_OF, *ANYTIME]}"
        # Stages 1-3 must have worked; a later stage only has to have been run
        for earlier in watcher.STAGES[:watcher.STAGES.index(stage)]:
            if earlier not in self.done and (earlier in watcher.STAGES[:3] or PROOF[earlier] not in self.ran):
                return f"stage {earlier} is not done: run {PROOF[earlier]} first"
        if action != PROOF[stage] and stage == "onboard" and "onboard" not in self.done:
            return "run onboard_robot first"
        missing = [s for s, of in watcher.SKILL_STAGE.items() if of == stage and s not in self.skills]
        if missing:
            return f"load the skills of stage {stage} first: {', '.join(missing)}"
        if action == "build_robot":
            if "build" in self.done:
                return "the robot is already built; go on with onboard_robot"
            if self.builds >= MAX_BUILDS:
                return "build_robot already failed twice: stop and report stage build as failed"
            return self.build_problem(args)
        if action == "inspect_upload":
            return None if args.get("upload_id") == self.job["upload_id"] else f"upload_id must be {self.job['upload_id']!r}"
        if action != "get_scene_state" and args.get("robot") != self.job["robot_key"]:
            return f"robot must be {self.job['robot_key']!r}"
        return None

    def sim(self, action: str, args: dict) -> dict:
        problem = self.refuse(action, args)
        if problem:
            return {"error": "not run: " + problem}
        if action == "build_robot":
            self.builds += 1
        reply = sim_cli.wait() if action == "wait" else sim_cli.call(action, args)
        if "not reachable" not in str(failure(reply)):
            self.ran.add(action)
        stage = STAGE_OF.get(action)
        if failure(reply):
            if stage in watcher.STAGES[3:]:
                self.findings.append(f"{action}: {reply['error']}")
            return reply
        if stage and action == PROOF[stage]:
            self.done.add(stage)
        if action == "inspect_upload":
            self.inspected = reply
        elif action == "build_robot":
            path = str(reply.get("usd_path") or "").replace(sim_cli.CONTAINER_REPO, sim_cli.HOST_REPO)
            reply = {**reply, "usd_path_exists": bool(path) and Path(path).is_file()}
        if reply.get("issues"):
            self.findings += [f"{action}: {json.dumps(issue)}" for issue in reply["issues"]]
        elif reply.get("ok") is False:
            self.findings.append(f"{action}: ok is false, blocked joints {reply.get('blocked')}")
        return reply

    def verdict_problem(self, text: str) -> str | None:
        """Why the model's final answer cannot be accepted, or None."""
        verdict = watcher.parse_result(text)
        if verdict is None:
            return "the answer needs the verdict as one last line: RESULT: {json}, as the robot-pipeline skill shows"
        if verdict.get("status") not in jobs.FINISHED:
            return f"status must be one of {jobs.FINISHED}"
        if verdict["status"] == jobs.FAILED:
            return None
        missing = [s for s in watcher.STAGES if PROOF[s] not in self.ran or (s in watcher.STAGES[:3] and s not in self.done)]
        if missing:
            return f"these stages are not done: {', '.join(missing)}. Run them, or report status failed"
        if verdict["status"] == jobs.OK and self.findings:
            return "status ok is wrong, the checks found issues. Use status findings and report: " + "; ".join(self.findings)[:1500]
        return None


def emit(event: dict) -> None:
    print(json.dumps(event), flush=True)


def emit_tool(name: str, args: dict) -> None:
    emit({"type": "assistant", "message": {"content": [{"type": "tool_use", "name": name, "input": args}]}})


def failed(run: Run, why: str) -> str:
    stage = next((s for s in watcher.STAGES if PROOF[s] not in run.ran), "validate")
    return "RESULT: " + json.dumps({"status": "failed", "robot_key": run.job["robot_key"], "failed_stage": stage, "summary": why})


def orchestrate(job: dict, chat=agent_loop.chat) -> tuple[str, int]:
    """Runs the job. Returns (final text with the RESULT line, number of model turns)."""
    run = Run(job)
    asked = {k: job.get(k) for k in ("id", "upload_id", "camera", "mount", "auto_place", "replace_gripper", "camera_mass_kg",
                                     "robot_key", "display_name", "xyz", "rpy")}
    messages = [{"role": "system", "content": RULES + "\n\n" + skill_text("robot-pipeline")},
                {"role": "user", "content": f"Run the pipeline for this job (its job.json): {json.dumps(asked)}"}]
    bad_verdicts = 0
    for turn in range(1, MAX_STEPS + 1):
        try:
            message = chat(messages, BASE_URL, MODEL, tools=TOOLS, timeout=900)
        except agent_loop.AgentError as exc:
            return failed(run, str(exc)), turn
        text, calls = (message.get("content") or "").strip(), message.get("tool_calls") or []
        messages.append({"role": "assistant", "content": text, **({"tool_calls": calls} if calls else {})})
        if text:
            emit({"type": "assistant", "message": {"content": [{"type": "text", "text": text}]}})
        if not calls:
            problem = run.verdict_problem(text)
            if problem is None:
                verdict = watcher.parse_result(text)
                if run.findings:  # what the checks said goes in the result as they said it, not only in the model's words
                    verdict["check_findings"] = run.findings
                    verdict["summary"] = f"{verdict.get('summary', '')} Found by the checks: {'; '.join(run.findings)}"[:1500]
                return f"{text[:text.rfind('RESULT:')]}RESULT: {json.dumps(verdict)}", turn
            bad_verdicts += 1
            if bad_verdicts > MAX_BAD_VERDICTS:
                return failed(run, f"the model gave no valid verdict: {problem}"), turn
            messages.append({"role": "user", "content": "Not finished: " + problem})
            continue
        for call in calls:
            function = call.get("function") or {}
            name, raw = function.get("name"), function.get("arguments")
            try:
                args = raw if isinstance(raw, dict) else json.loads(raw or "{}")
                if name == "sim" and isinstance(args, dict) and isinstance(args.get("args"), str):
                    args["args"] = json.loads(args["args"] or "{}")
                if not isinstance(args, dict) or not isinstance(args.get("args", {}), dict):
                    raise ValueError("arguments must be a JSON object")
            except ValueError as exc:
                reply = {"error": f"could not read the arguments: {exc}"}
            else:
                if name == "load_skill" and args.get("name") in watcher.SKILL_STAGE:
                    emit_tool("Skill", {"skill": args["name"]})
                    run.skills.add(args["name"])
                    reply = {"skill": skill_text(args["name"])}
                elif name == "load_skill":
                    reply = {"error": f"no stage skill {args.get('name')!r}; there are {list(watcher.SKILL_STAGE)}"}
                elif name == "sim":
                    action, sim_args = str(args.get("action")), args.get("args") or {}
                    problem = run.refuse(action, sim_args)
                    if problem:  # logged as text: the watcher counts a sim command as proof that the stage ran
                        emit({"type": "assistant", "message": {"content": [
                            {"type": "text", "text": f"refused {action}: {problem}"}]}})
                    else:
                        emit_tool("Bash", {"command": f"python3 scripts/sim_cli.py {action} '{json.dumps(sim_args)}'"})
                    reply = run.sim(action, sim_args)
                else:
                    reply = {"error": f"no tool {name!r}; there are load_skill and sim"}
            if failure(reply) and not failure(reply).startswith("not run"):
                emit({"type": "user", "message": {"content": [
                    {"type": "tool_result", "is_error": True, "content": str(reply["error"])}]}})
            messages.append({"role": "tool", "tool_call_id": call.get("id", name), "name": name,
                             "content": reply["skill"] if "skill" in reply else compact(reply)})
    return failed(run, f"the model used all {MAX_STEPS} steps without finishing"), MAX_STEPS


def main() -> int:
    found = re.search(r"\bjob (j[a-z0-9]+)", sys.stdin.read())
    if not found:
        print("the prompt names no job", file=sys.stderr)
        return 2
    text, turns = orchestrate(jobs.read_job(found.group(1)))
    emit({"type": "result", "subtype": "success", "num_turns": turns, "result": text})
    return 0


if __name__ == "__main__":
    sys.exit(main())
