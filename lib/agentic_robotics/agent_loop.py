"""A small tool-calling agent loop for the upload-and-build pipeline.

It talks to any OpenAI-compatible chat endpoint (Ollama by default), so the
model is a setting, not a dependency: AGENT_BASE_URL and AGENT_MODEL. The
tools are the same deterministic bridge actions the dashboard button and the
MCP server use; the model only chooses inputs and reacts to errors. It cannot
touch files or USD, so a weak model can fail but cannot corrupt anything.

Whether the robot was built is decided by a build_robot call that returned
without an error, never by what the model says.
"""

from __future__ import annotations

import json
import os
import re
import urllib.error
import urllib.request
from pathlib import Path

from .steplog import step

DEFAULT_BASE_URL = os.environ.get("AGENT_BASE_URL", "http://localhost:11434/v1")
DEFAULT_MODEL = os.environ.get("AGENT_MODEL", "")
MAX_STEPS = 8
MAX_BUILD_CALLS = 3
MAX_TOOL_RESULT_CHARS = 3000
SKILL = Path(__file__).resolve().parents[2] / "skills" / "add-robot-from-urdf" / "SKILL.md"

RULES = """You add a robot to a simulator by calling tools. Rules:
- The inspect result of the upload is already below. Do not call inspect_upload unless you need it again.
- Choose mount_link from the inspect result's links. Use the end effector it detected unless the user said otherwise.
- If the end effector is unclear (null, or several candidates) and the user did not say, call ask_user. Never guess a link.
- replace_gripper is true only if the user asked to replace or remove the gripper.
- key: lowercase letters, digits, _ or -. Use the user's name for it if they gave one, else the suggested key.
- Call build_robot once with your choices. If it returns an error, read it, fix the input it names, and call it again.
- When build_robot succeeds, reply with one short sentence and stop."""

TOOLS = [
    {"type": "function", "function": {
        "name": "inspect_upload", "description": "Read the uploaded robot again: links, end effector, gripper links.",
        "parameters": {"type": "object", "properties": {"upload_id": {"type": "string"}}, "required": ["upload_id"]}}},
    {"type": "function", "function": {
        "name": "build_robot",
        "description": "Build and register the robot (and attach the camera). Returns the final USD path or an error.",
        "parameters": {"type": "object", "properties": {
            "upload_id": {"type": "string"},
            "key": {"type": "string", "description": "lowercase letters, digits, _ or -"},
            "mount_link": {"type": "string", "description": "a link name from the inspect result"},
            "camera_usd": {"type": "string", "description": "camera path from the inspect result, or omit for no camera"},
            "replace_gripper": {"type": "boolean"},
            "xyz": {"type": "string", "description": "offset in metres, e.g. '0 0 0.05'"},
            "rpy": {"type": "string", "description": "rotation in radians, e.g. '0 0 0'"}},
            "required": ["upload_id", "key", "mount_link"]}}},
    {"type": "function", "function": {
        "name": "ask_user", "description": "Ask the user one question when a required choice is unclear. Ends the run.",
        "parameters": {"type": "object", "properties": {"question": {"type": "string"}}, "required": ["question"]}}},
]
ALLOWED = {t["function"]["name"] for t in TOOLS}


class AgentError(Exception):
    pass


def _skill_text() -> str:
    try:
        text = SKILL.read_text()
    except OSError:
        return ""
    return re.sub(r"\A---.*?---\s*", "", text, flags=re.S)


def chat(messages: list, base_url: str, model: str, timeout: float = 300.0, tools: list | None = None) -> dict:
    """One non-streaming chat completion with tools. Returns the assistant message."""
    body = json.dumps({"model": model, "messages": messages, "tools": tools or TOOLS, "temperature": 0, "stream": False}).encode()
    request = urllib.request.Request(base_url.rstrip("/") + "/chat/completions", data=body,
                                     headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return json.loads(response.read())["choices"][0]["message"]
    except urllib.error.HTTPError as exc:
        detail = exc.read().decode(errors="replace")[:300]
        raise AgentError(f"the model server answered HTTP {exc.code}: {detail}") from None
    except (urllib.error.URLError, TimeoutError, ConnectionError) as exc:
        raise AgentError(f"cannot reach the model server at {base_url} ({exc}). Is it running, and is "
                         "AGENT_MODEL pulled?") from None
    except (KeyError, IndexError, json.JSONDecodeError):
        raise AgentError("the model server's answer was not an OpenAI-style chat completion") from None


def run(upload_id: str, request: str, call_tool, model: str | None = None, base_url: str | None = None,
        chat_fn=chat, max_steps: int = MAX_STEPS) -> dict:
    """call_tool(name, args) -> dict runs a bridge action. Returns
    {built, robot, usd_path, needs_input, final, steps, error}."""
    model, base_url = model or DEFAULT_MODEL, base_url or DEFAULT_BASE_URL
    if not model:
        return {"error": "no model chosen: set AGENT_MODEL (for example to a model you pulled with `ollama pull`)"}
    inspected = call_tool("inspect_upload", {"upload_id": upload_id})
    if inspected.get("error"):
        return {"error": inspected["error"]}
    summary = {k: inspected.get(k) for k in ("urdf", "links", "movable_joints", "end_effector", "candidates",
                                              "gripper_links", "camera_usd_candidates", "suggested_key", "warnings")}
    messages = [
        {"role": "system", "content": RULES + "\n\n" + _skill_text()},
        {"role": "user", "content": f"upload_id: {upload_id}\nInspect result:\n{json.dumps(summary)}\n\nUser request: "
                                    f"{request.strip() or '(none: build it with the camera on the end effector, keep the gripper)'}"},
    ]
    out = {"built": False, "robot": None, "usd_path": None, "needs_input": None, "final": "", "steps": 0, "error": None}
    builds = 0
    step(f"Agent ({model}) started on upload {upload_id}")
    try:
        for n in range(1, max_steps + 1):
            out["steps"] = n
            msg = chat_fn(messages, base_url, model)
            calls = msg.get("tool_calls") or []
            messages.append({"role": "assistant", "content": msg.get("content") or "", **({"tool_calls": calls} if calls else {})})
            if not calls:
                out["final"] = (msg.get("content") or "").strip()
                break
            for call in calls:
                fn = call.get("function", {})
                name = fn.get("name", "")
                raw = fn.get("arguments", "{}")
                try:
                    args = raw if isinstance(raw, dict) else json.loads(raw or "{}")
                    if not isinstance(args, dict):
                        raise ValueError("arguments must be a JSON object")
                except (ValueError, json.JSONDecodeError) as exc:
                    result = {"error": f"could not read the arguments as JSON: {exc}"}
                else:
                    if name not in ALLOWED:
                        result = {"error": f"unknown tool '{name}'; use one of {sorted(ALLOWED)}"}
                    elif name == "ask_user":
                        out["needs_input"] = str(args.get("question", "")).strip() or "The agent needs more information."
                        step(f"Agent asks: {out['needs_input']}")
                        return out
                    elif name == "build_robot" and builds >= MAX_BUILD_CALLS:
                        result = {"error": f"build_robot was already tried {MAX_BUILD_CALLS} times; stop and explain"}
                    else:
                        args.setdefault("upload_id", upload_id)  # a small model may forget it
                        if name == "build_robot":
                            builds += 1
                            args.setdefault("display_name", args.get("key", ""))
                        step(f"Agent calls {name}({', '.join(f'{k}={v!r}' for k, v in args.items() if k != 'upload_id')})")
                        result = call_tool(name, args)
                        if name == "build_robot" and not result.get("error"):
                            out.update(built=True, robot=result.get("robot"), usd_path=result.get("usd_path"))
                if result.get("error"):
                    step(f"Agent tool {name} failed: {str(result['error'])[:160]}", "error")
                text = json.dumps(result)
                messages.append({"role": "tool", "tool_call_id": call.get("id", name), "name": name,
                                 "content": text[:MAX_TOOL_RESULT_CHARS]})
            if out["built"]:
                # Let the model say one closing line, but do not let it undo anything.
                try:
                    out["final"] = (chat_fn(messages, base_url, model).get("content") or "").strip()
                except AgentError:
                    pass  # the robot is built; a missing closing line does not change that
                break
        else:
            out["error"] = f"the agent used all {max_steps} steps without finishing"
    except AgentError as exc:
        out["error"] = str(exc)
    if not out["built"] and not out["needs_input"] and not out["error"]:
        out["error"] = "the agent stopped without building the robot: " + (out["final"] or "no reply")
    step("Agent finished: " + (f"built '{out['robot']}'" if out["built"] else out["needs_input"] or out["error"]),
         "ok" if out["built"] else "error")
    return out
