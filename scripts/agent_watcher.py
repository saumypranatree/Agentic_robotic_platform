#!/usr/bin/env python3
"""Host process: runs the orchestrator agent for jobs the dashboard queues.

The dashboard lives in the sim container and cannot start Claude; this watcher runs on the host.
It claims the oldest queued job in jobs/, runs

    claude -p --agent robot-orchestrator-agent ...      (AGENT_RUNTIME=claude, the default)
    python3 scripts/local_agent.py                      (AGENT_RUNTIME=local: any OpenAI-compatible model server)

turns the agent's stream into readable lines in jobs/<id>/agent.log (the dashboard shows them), and
then decides the job's final status ITSELF: the agent's own report is only trusted if the live sim
confirms the robot is on the stage. Standard library only.

    python3 scripts/agent_watcher.py            # foreground; agent-robo-start runs it in the background
Env: AGENT_RUNTIME (claude | local; local also reads AGENT_BASE_URL and AGENT_MODEL, see local_agent.py),
     AGENT_CLAUDE_BIN (default: claude), AGENT_JOB_BUDGET_USD (default 8), AGENT_JOB_TIMEOUT_MIN (default 30).
"""
from __future__ import annotations

import fcntl
import json
import os
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))
sys.path.insert(0, str(ROOT / "scripts"))
import sim_cli  # noqa: E402
from agentic_robotics import jobs  # noqa: E402

ORCHESTRATOR = "robot-orchestrator-agent"
# The agents may only reach the sim through the bridge CLI, run the skill's own scripts and look at files.
# They cannot write anything: the orchestrator's verdict comes back as the last line of its reply and the
# watcher writes result.json. Everything else is denied in headless mode.
ALLOWED_TOOLS = [
    "Agent", "Skill", "Read", "Glob", "Grep",
    # the same commands whether the agent writes the path relative to the repo or absolute
    *(f"Bash(python3 {prefix}scripts/sim_cli.py *)" for prefix in ("", f"{ROOT}/")),
    *(f"Bash(python3 {prefix}skills/attach-device-to-robot/scripts/*)" for prefix in ("", f"{ROOT}/")),
]
# The six pipeline stages in running order. The orchestrator is one agent: a stage is shown when it calls the stage's
# skill, and counts as done only if the sim saw the stage's action (a run that skips one is not a pass).
STAGES = ["intake", "build", "onboard", "physics", "controller", "validate"]
SKILL_STAGE = {"attach-device-to-robot": "build", "add-robot-from-urdf": "build", "place-device-on-link": "build",
               "robot-onboard": "onboard", "scene-build": "onboard", "physics-check": "physics",
               "arm-control": "controller", "robot-stability": "validate"}
ACTION_STAGE = {"inspect_upload": "intake", "build_robot": "build", "onboard_robot": "onboard",
                "check_physics": "physics", "test_move": "controller", "check_stability": "validate"}
_ACTION_RE = re.compile(r"sim_cli\.py\s+(\w+)")


def sim_action(command: str) -> str | None:
    """The sim_cli action a shell command runs, if it is one."""
    match = _ACTION_RE.search(command or "")
    return match.group(1) if match else None


def stage_label(stage: str) -> str:
    return f"Stage {STAGES.index(stage) + 1}/{len(STAGES)} ({stage})"


POLL_S = 2.0
_child: subprocess.Popen | None = None  # the running agent process, so stopping the watcher stops it too


def _short(text, n: int = 160) -> str:
    text = " ".join(str(text).split())
    return text if len(text) <= n else text[: n - 1] + "…"


def summarize_event(event: dict, agents: dict | None = None) -> tuple[list[str], str | None]:
    """One stream-json event -> (log lines, the pipeline stage it belongs to, if it is a stage skill or sim action).

    Every line starts with `[who]`: the agent that produced it. `agents` maps the id of each Agent tool call to the
    sub-agent it started (filled in here as delegations go by), which is how events from inside a sub-agent are
    attributed: they carry the id of the call that started it as parent_tool_use_id."""
    agents = agents if agents is not None else {}
    kind = event.get("type")
    parent = event.get("parent_tool_use_id")
    who = agents.get(parent, "sub-agent") if parent else ORCHESTRATOR
    tag = f"[{who}] "
    lines: list[str] = []
    stage = None
    message = event.get("message")
    content = message.get("content") if isinstance(message, dict) else None
    # A user turn can carry a plain string, and blocks are not always dicts: keep only the dict blocks.
    content = [b for b in content if isinstance(b, dict)] if isinstance(content, list) else []
    if kind == "assistant":
        for block in content:
            if block.get("type") == "text" and block.get("text", "").strip():
                lines.append(f"{tag}{_short(block['text'])}")
            elif block.get("type") == "tool_use":
                name, args = block.get("name"), block.get("input") or {}
                if name in ("Agent", "Task"):  # not used by the orchestrator now; kept for manual nested runs
                    agent = args.get("subagent_type", "?")
                    if block.get("id"):
                        agents[block["id"]] = agent
                    lines.append(f"{tag}delegating to {agent}: {_short(args.get('description', ''), 80)}")
                elif name == "Skill":
                    stage = SKILL_STAGE.get(args.get("skill"))
                    lines.append(f"{tag}{stage_label(stage) + ': ' if stage else ''}skill: {args.get('skill', '?')}")
                elif name == "Bash":
                    command = args.get("command", "")
                    stage = ACTION_STAGE.get(sim_action(command))
                    lines.append(f"{tag}$ {_short(command)}")
                else:
                    target = args.get("file_path") or args.get("pattern") or args.get("path") or ""
                    lines.append(f"{tag}{name} {_short(target, 100)}")
    elif kind == "user":
        for block in content:
            if block.get("type") == "tool_result" and block.get("is_error"):
                lines.append(f"{tag}tool error: {_short(block.get('content', ''))}")
    elif kind == "result":
        cost = event.get("total_cost_usd")
        lines.append(f"agent run finished: {event.get('subtype')}, {event.get('num_turns')} turns"
                     + (f", ${cost:.2f}" if isinstance(cost, (int, float)) else ""))
    return lines, stage


def parse_result(text: str | None) -> dict | None:
    """The orchestrator's verdict: the last line of its reply that starts with RESULT: and holds a JSON object."""
    for line in reversed(str(text or "").splitlines()):
        line = line.strip().strip("`").strip()
        if line.startswith("RESULT:"):
            try:
                data = json.loads(line[len("RESULT:"):])
            except json.JSONDecodeError:
                return None
            return data if isinstance(data, dict) else None
    return None


def missing_stages(actions: set[str] | None) -> list[str]:
    """Stages whose sim action never ran. None = not tracked (no evidence to judge by)."""
    if actions is None:
        return []
    return [stage for action, stage in ACTION_STAGE.items() if action not in actions]


def final_state(job: dict, result: dict | None, onboarded: list[str] | None, exit_code: int | None,
                timed_out: bool, actions: set[str] | None = None) -> tuple[str, str]:
    """(status, summary). The agent's report counts only if the sim confirms it, and every stage's action ran."""
    if timed_out:
        return jobs.FAILED, "the agent run timed out and was stopped"
    if result is None:
        return jobs.FAILED, f"the orchestrator ended (exit code {exit_code}) without writing a valid result.json"
    status, summary = result.get("status"), str(result.get("summary") or "")
    if status not in jobs.FINISHED:
        return jobs.FAILED, f"result.json has an unknown status {status!r}"
    if status == jobs.FAILED:
        stage = result.get("failed_stage")
        return jobs.FAILED, (f"failed at {stage}: " if stage else "") + summary
    if onboarded is None:
        return jobs.FAILED, "the agent reported success but the sim could not be asked to confirm it"
    if job["robot_key"] not in onboarded:
        return jobs.FAILED, (f"the agent reported {status} but {job['robot_key']!r} is not on the stage "
                             f"(onboarded: {onboarded})")
    skipped = missing_stages(actions)
    if skipped:
        return jobs.FAILED, f"the agent reported {status} but these stages never ran: {', '.join(skipped)}"
    return status, summary


def build_command(claude_bin: str, budget: str) -> list[str]:
    return [*shlex.split(claude_bin), "-p", "--agent", ORCHESTRATOR, "--output-format", "stream-json", "--verbose",
            "--max-budget-usd", budget, "--allowedTools", *ALLOWED_TOOLS]


def agent_command(budget: str) -> tuple[list[str], str]:
    """The agent process for a job and what to call it in the log. Both read the prompt on stdin and print stream-json."""
    runtime = os.environ.get("AGENT_RUNTIME", "claude")
    if runtime == "local":
        return [sys.executable, str(ROOT / "scripts" / "local_agent.py")], "local model"
    if runtime != "claude":
        raise ValueError(f"AGENT_RUNTIME must be 'claude' or 'local', not {runtime!r}")
    return build_command(os.environ.get("AGENT_CLAUDE_BIN", "claude"), budget), f"Claude, budget ${budget}"


def run_job(job: dict, root: Path = jobs.JOBS_ROOT) -> None:
    job_id = job["id"]
    budget = os.environ.get("AGENT_JOB_BUDGET_USD", "8")
    timeout_s = float(os.environ.get("AGENT_JOB_TIMEOUT_MIN", "30")) * 60
    command, label = agent_command(budget)
    jobs.log(job_id, f"Starting {ORCHESTRATOR} ({label}, limit {timeout_s / 60:g} min)", root)
    # The prompt goes in on stdin: --allowedTools takes a list and would swallow a positional prompt.
    prompt = (f"Run the robot pipeline for job {job_id}. Read jobs/{job_id}/job.json first, then follow your "
              "instructions.")
    proc = subprocess.Popen(command, cwd=ROOT, stdin=subprocess.PIPE,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    global _child
    _child = proc
    timed_out = threading.Event()
    final_text = None
    agent_ids: dict = {}  # Agent tool-call id -> sub-agent name, for attributing nested events
    actions: set[str] = set()  # sim_cli actions the agent ran: the evidence that each stage happened

    def stop() -> None:
        timed_out.set()
        proc.kill()

    timer = threading.Timer(timeout_s, stop)
    timer.start()
    try:
        proc.stdin.write(prompt)
        proc.stdin.close()
        for raw in proc.stdout:
            try:
                event = json.loads(raw)
            except json.JSONDecodeError:
                if raw.strip():
                    jobs.log(job_id, _short(raw), root)  # a plain error line from the CLI itself
                continue
            if not isinstance(event, dict):
                continue
            if event.get("type") == "result":
                final_text = event.get("result")
            lines, stage = summarize_event(event, agent_ids)
            message = event.get("message")
            for block in (message.get("content") if isinstance(message, dict) and isinstance(message.get("content"), list) else []):
                if isinstance(block, dict) and block.get("type") == "tool_use" and block.get("name") == "Bash":
                    action = sim_action((block.get("input") or {}).get("command", ""))
                    if action:
                        actions.add(action)
            if stage:
                jobs.update_job(job_id, root, stage=stage)
            for line in lines:
                jobs.log(job_id, line, root)
        proc.wait()
    finally:
        timer.cancel()
        if proc.poll() is None:
            proc.kill()
    verdict = parse_result(final_text)
    if verdict is not None:
        verdict["actions_seen"] = sorted(actions)
        jobs.write_result(job_id, verdict, root)
    reply = sim_cli.call("list_robots", timeout=20)
    onboarded = reply.get("onboarded") if isinstance(reply.get("onboarded"), list) else None
    status, summary = final_state(job, jobs.read_result(job_id, root), onboarded, proc.returncode, timed_out.is_set(),
                              actions)
    jobs.update_job(job_id, root, status=status, stage="done", summary=summary)
    jobs.log(job_id, f"Job {status}: {summary}", root)


def fail_stale(root: Path = jobs.JOBS_ROOT) -> None:
    """A job left 'running' by a watcher that died has no agent behind it any more."""
    for job in jobs.list_jobs(root):
        if job["status"] == jobs.RUNNING:
            jobs.update_job(job["id"], root, status=jobs.FAILED, stage="done",
                            summary="the watcher stopped while this job was running")
            jobs.log(job["id"], "Marked failed: the watcher stopped while this job was running", root)


def main() -> int:
    root = jobs.JOBS_ROOT
    root.mkdir(exist_ok=True)
    os.chmod(root, 0o777)
    lock = open(root / ".watcher.lock", "w")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print("another agent watcher is already running", file=sys.stderr)
        return 1
    fail_stale(root)
    current: dict = {}

    def terminate(*_):
        if _child is not None and _child.poll() is None:
            _child.kill()
        if current:
            jobs.update_job(current["id"], root, status=jobs.FAILED, stage="done",
                            summary="the watcher was stopped while this job was running")
        os._exit(0)

    signal.signal(signal.SIGTERM, terminate)
    print(f"agent watcher up, watching {root}", flush=True)
    while True:
        job = jobs.claim_next(root)
        if job is None:
            time.sleep(POLL_S)
            continue
        current.clear()
        current.update(job)
        try:
            run_job(job, root)
        except Exception as exc:  # noqa: BLE001 -- one bad job must not kill the watcher
            jobs.update_job(job["id"], root, status=jobs.FAILED, stage="done",
                            summary=f"watcher error: {type(exc).__name__}: {exc}")
            jobs.log(job["id"], f"watcher error: {type(exc).__name__}: {exc}", root)
        current.clear()


if __name__ == "__main__":
    sys.exit(main())
