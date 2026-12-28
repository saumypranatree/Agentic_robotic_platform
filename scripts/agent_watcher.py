#!/usr/bin/env python3
"""Host process: runs the orchestrator agent for jobs the dashboard queues.

The dashboard lives in the sim container and cannot start Claude; this watcher runs on the host.
It claims the oldest queued job in jobs/, runs

    claude -p --agent robot-orchestrator-agent ...

turns the agent's stream into readable lines in jobs/<id>/agent.log (the dashboard shows them), and
then decides the job's final status ITSELF: the agent's own report is only trusted if the live sim
confirms the robot is on the stage. Standard library only.

    python3 scripts/agent_watcher.py            # foreground; agent-robo-start runs it in the background
Env: AGENT_CLAUDE_BIN (default: claude), AGENT_JOB_BUDGET_USD (default 8), AGENT_JOB_TIMEOUT_MIN (default 30).
"""
from __future__ import annotations

import fcntl
import json
import os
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
    "Agent", "Read", "Glob", "Grep",
    # the same commands whether the agent writes the path relative to the repo or absolute
    *(f"Bash(python3 {prefix}scripts/sim_cli.py *)" for prefix in ("", f"{ROOT}/")),
    *(f"Bash(python3 {prefix}skills/attach-device-to-robot/scripts/*)" for prefix in ("", f"{ROOT}/")),
    "Bash(ls *)", "Bash(test *)",
]
# Which pipeline stage a delegation to each agent belongs to (shown in the dashboard).
STAGE_OF = {"upload-intake-agent": "intake", "camera-attach-agent": "build",
            "live-onboard-agent": "onboard", "robot-validation-agent": "validate"}
POLL_S = 2.0
_child: subprocess.Popen | None = None  # the running agent process, so stopping the watcher stops it too


def _short(text, n: int = 160) -> str:
    text = " ".join(str(text).split())
    return text if len(text) <= n else text[: n - 1] + "…"


def summarize_event(event: dict) -> tuple[list[str], str | None]:
    """One stream-json event -> (log lines, pipeline stage if the orchestrator just delegated to one)."""
    kind = event.get("type")
    indent = "   " if event.get("parent_tool_use_id") else ""  # events from inside a subagent
    lines: list[str] = []
    stage = None
    message = event.get("message")
    content = message.get("content") if isinstance(message, dict) else None
    # A user turn can carry a plain string, and blocks are not always dicts: keep only the dict blocks.
    content = [b for b in content if isinstance(b, dict)] if isinstance(content, list) else []
    if kind == "assistant":
        for block in content:
            if block.get("type") == "text" and block.get("text", "").strip():
                lines.append(f"{indent}{_short(block['text'])}")
            elif block.get("type") == "tool_use":
                name, args = block.get("name"), block.get("input") or {}
                if name in ("Agent", "Task"):
                    agent = args.get("subagent_type", "?")
                    stage = STAGE_OF.get(agent)
                    lines.append(f"→ delegating to {agent}: {_short(args.get('description', ''), 80)}")
                elif name == "Bash":
                    lines.append(f"{indent}$ {_short(args.get('command', ''))}")
                else:
                    target = args.get("file_path") or args.get("pattern") or args.get("path") or ""
                    lines.append(f"{indent}{name} {_short(target, 100)}")
    elif kind == "user":
        for block in content:
            if block.get("type") == "tool_result" and block.get("is_error"):
                lines.append(f"{indent}tool error: {_short(block.get('content', ''))}")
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


def final_state(job: dict, result: dict | None, onboarded: list[str] | None, exit_code: int | None,
                timed_out: bool) -> tuple[str, str]:
    """(status, summary). The agent's report counts only if the sim confirms it."""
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
    return status, summary


def build_command(claude_bin: str, budget: str) -> list[str]:
    return [*shlex.split(claude_bin), "-p", "--agent", ORCHESTRATOR, "--output-format", "stream-json", "--verbose",
            "--max-budget-usd", budget, "--allowedTools", *ALLOWED_TOOLS]


def run_job(job: dict, root: Path = jobs.JOBS_ROOT) -> None:
    job_id = job["id"]
    claude_bin = os.environ.get("AGENT_CLAUDE_BIN", "claude")
    budget = os.environ.get("AGENT_JOB_BUDGET_USD", "8")
    timeout_s = float(os.environ.get("AGENT_JOB_TIMEOUT_MIN", "30")) * 60
    jobs.log(job_id, f"Starting {ORCHESTRATOR} (budget ${budget}, limit {timeout_s / 60:g} min)", root)
    # The prompt goes in on stdin: --allowedTools takes a list and would swallow a positional prompt.
    prompt = (f"Run the robot pipeline for job {job_id}. Read jobs/{job_id}/job.json first, then follow your "
              "instructions.")
    proc = subprocess.Popen(build_command(claude_bin, budget), cwd=ROOT, stdin=subprocess.PIPE,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    global _child
    _child = proc
    timed_out = threading.Event()
    final_text = None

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
            lines, stage = summarize_event(event)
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
        jobs.write_result(job_id, verdict, root)
    reply = sim_cli.call("list_robots", timeout=20)
    onboarded = reply.get("onboarded") if isinstance(reply.get("onboarded"), list) else None
    status, summary = final_state(job, jobs.read_result(job_id, root), onboarded, proc.returncode, timed_out.is_set())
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
