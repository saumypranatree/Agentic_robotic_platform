"""agent_loop with a scripted model: every branch, no GPU, no Isaac Sim."""
import json
import sys
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "lib"))
from agentic_robotics import agent_loop as A  # noqa: E402

INSPECT = {"urdf": "r/a.urdf", "links": ["base", "l1", "l2"], "movable_joints": ["j1", "j2"], "end_effector": "l2",
           "candidates": ["l2"], "gripper_links": [], "camera_usd_candidates": ["camera/c.usd"],
           "suggested_key": "arm1", "warnings": []}


def tc(name, args, cid="c1"):
    return {"id": cid, "type": "function", "function": {"name": name, "arguments": args if isinstance(args, str) else json.dumps(args)}}


def scripted(replies):
    it = iter(replies)
    seen = []

    def chat_fn(messages, base_url, model):
        seen.append(messages)
        return next(it)
    chat_fn.seen = seen
    return chat_fn


def tools(build=None):
    calls = []

    def call_tool(name, args):
        calls.append((name, args))
        if name == "inspect_upload":
            return INSPECT if args.get("upload_id") == "u1" else {"error": "no upload named 'x'"}
        if name == "build_robot":
            return build(args) if build else {"robot": args["key"], "usd_path": "/x/y.usd"}
        raise AssertionError(name)
    call_tool.calls = calls
    return call_tool


def main():
    # 1. happy path; the model forgets upload_id and display_name, the loop fills them in
    ct = tools()
    out = A.run("u1", "camera on the tip", ct, model="m", chat_fn=scripted([
        {"tool_calls": [tc("build_robot", {"key": "arm1", "mount_link": "l2", "camera_usd": "camera/c.usd"})]},
        {"content": "Built arm1."}]))
    assert out["built"] and out["robot"] == "arm1" and out["final"] == "Built arm1." and not out["error"], out
    built = [a for n, a in ct.calls if n == "build_robot"][0]
    assert built["upload_id"] == "u1" and built["display_name"] == "arm1"
    # 2. error -> model corrects -> success
    def build(args):
        return {"error": "mount link 'l9' is not in the URDF"} if args["mount_link"] == "l9" else {"robot": args["key"], "usd_path": "/u"}
    out = A.run("u1", "", tools(build), model="m", chat_fn=scripted([
        {"tool_calls": [tc("build_robot", {"key": "a", "mount_link": "l9"})]},
        {"tool_calls": [tc("build_robot", {"key": "a", "mount_link": "l2"})]},
        {"content": "ok"}]))
    assert out["built"] and out["steps"] == 2, out
    # 3. garbage arguments and unknown tools are reported back to the model, not crashes
    out = A.run("u1", "", tools(), model="m", chat_fn=scripted([
        {"tool_calls": [tc("build_robot", "{not json")]},
        {"tool_calls": [tc("rm_rf", {})]},
        {"tool_calls": [tc("build_robot", {"key": "a", "mount_link": "l2"})]},
        {"content": "done"}]))
    assert out["built"], out
    # 4. ask_user ends the run without building
    ct = tools()
    out = A.run("u1", "", ct, model="m", chat_fn=scripted([{"tool_calls": [tc("ask_user", {"question": "Which link?"})]}]))
    assert out["needs_input"] == "Which link?" and not out["built"] and not any(n == "build_robot" for n, _ in ct.calls), out
    # 5. the model claims success without building: not a success
    out = A.run("u1", "", tools(), model="m", chat_fn=scripted([{"content": "I built it!"}]))
    assert not out["built"] and out["error"] and "without building" in out["error"], out
    # 6. step limit
    out = A.run("u1", "", tools(), model="m", max_steps=3, chat_fn=scripted([{"tool_calls": [tc("inspect_upload", {})]}] * 3))
    assert not out["built"] and "3 steps" in out["error"], out
    # 7. build retries are capped
    out = A.run("u1", "", tools(lambda a: {"error": "nope"}), model="m", max_steps=6, chat_fn=scripted(
        [{"tool_calls": [tc("build_robot", {"key": "a", "mount_link": "l2"})]}] * 5 + [{"content": "giving up"}]))
    assert not out["built"], out
    # 8. setup problems: no model, bad upload
    assert "AGENT_MODEL" in A.run("u1", "", tools(), model="", chat_fn=scripted([]))["error"]
    assert "no upload" in A.run("zzz", "", tools(), model="m", chat_fn=scripted([]))["error"]
    # 9. a failed closing message after a successful build still counts as built
    def flaky(messages, base_url, model):
        if len(messages) <= 3:
            return {"tool_calls": [tc("build_robot", {"key": "a", "mount_link": "l2"})]}
        raise A.AgentError("server went away")
    out = A.run("u1", "", tools(), model="m", chat_fn=flaky)
    assert out["built"] and not out["error"], out
    # 10. the real HTTP path against a local OpenAI-style server, and its failure modes
    replies = [{"role": "assistant", "content": "", "tool_calls": [tc("build_robot", {"key": "h", "mount_link": "l2"})]},
               {"role": "assistant", "content": "all done"}]
    got = []

    class H(BaseHTTPRequestHandler):
        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            got.append(body)
            data = json.dumps({"choices": [{"message": replies[len(got) - 1]}]}).encode()
            self.send_response(200); self.send_header("Content-Length", str(len(data))); self.end_headers(); self.wfile.write(data)

        def log_message(self, *a):
            pass
    srv = HTTPServer(("127.0.0.1", 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    out = A.run("u1", "x", tools(), model="tiny", base_url=f"http://127.0.0.1:{srv.server_port}/v1")
    srv.shutdown()
    assert out["built"] and out["final"] == "all done", out
    assert got[0]["model"] == "tiny" and got[0]["temperature"] == 0 and {t["function"]["name"] for t in got[0]["tools"]} == A.ALLOWED
    assert "Inspect result" in got[0]["messages"][1]["content"] and "arm1" in got[0]["messages"][1]["content"]
    assert "Add a robot from a URDF" in got[0]["messages"][0]["content"], "skill text is not in the system prompt"
    assert "name: add-robot-from-urdf" not in got[0]["messages"][0]["content"], "frontmatter leaked into the prompt"
    out = A.run("u1", "", tools(), model="m", base_url="http://127.0.0.1:9/v1")
    assert out["error"] and "cannot reach the model server" in out["error"], out
    print("agent loop tests passed")


if __name__ == "__main__":
    main()
