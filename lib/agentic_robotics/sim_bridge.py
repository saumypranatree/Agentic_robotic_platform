"""Local HTTP command bridge into a persistent, interactive Isaac Sim session.

Kit/USD/physics state must only be touched from the main thread. The HTTP
server runs on a background thread; its handler enqueues a command and
blocks on an Event until the main loop's poll() (called once per frame)
drains the queue, runs the matching dispatch function, and sets the result.
Every front end (browser dashboard, MCP server, curl) goes through the same
POST path -- one implementation, and one error-handling path, per action.

If static_dir is given, GET requests serve files from it (the built browser
dashboard), so the dashboard and the command API share one origin and port.
"""
import json
import mimetypes
import queue
import threading
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from agentic_robotics import upload
from agentic_robotics.steplog import since, step


def _summarize(action: str, result) -> str:
    """One line on what a finished action achieved, for the dashboard's step log."""
    if not isinstance(result, dict):
        return ""
    parts = []
    if "num_dof" in result:
        parts.append(f"{result['num_dof']} joints, drives configured: {result.get('drives_configured')}")
    if "max_error" in result:
        parts.append(f"max joint error {result['max_error']:.4f}")
        sat = result.get("effort_saturated") or []
        names = result.get("joint_names") or []
        hit = [names[i] if i < len(names) else str(i) for i, v in enumerate(sat) if v]
        parts.append("saturated: " + (", ".join(hit) if hit else "none"))
    if "ok" in result and "causes" in result:
        parts.append("no issues" if result["ok"] else f"{len(result.get('issues', []))} issue(s): {', '.join(result['causes'])}")
    elif "ok" in result:
        parts.append("passed" if result["ok"] else f"{len(result.get('issues', []))} issue(s)")
    if "positions" in result and "max_error" not in result:
        parts.append(f"{len(result['positions'])} joint positions read")
    if action == "get_scene_state" and "prims" in result:
        parts.append(f"{len(result['prims'])} top-level prims")
    return "; ".join(parts)


def json_safe(value):
    """Replace NaN and +-inf with None, recursively.

    A diverged simulation produces NaN, which Python's json.dumps writes as the bare token NaN: not valid JSON,
    so a browser's JSON.parse (and any strict client) fails on the whole reply and hides what went wrong.
    """
    if isinstance(value, float):
        return value if value - value == 0 else None  # nan and inf both fail this
    if isinstance(value, dict):
        return {k: json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(v) for v in value]
    return value


class BridgeServer:
    def __init__(self, host: str = "127.0.0.1", port: int = 8765, static_dir: str | None = None):
        static_root = Path(static_dir).resolve() if static_dir else None
        self._actions: dict = {}
        self._threaded: dict = {}
        self._queue: "queue.Queue" = queue.Queue()
        bridge = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args) -> None:
                pass  # keep stdout clean -- Isaac swallows it on close anyway

            def _handle_upload(self, query: dict) -> None:
                # Runs on the HTTP thread: file I/O only, never touches Kit.
                try:
                    length = int(self.headers.get("Content-Length", ""))
                except ValueError:
                    self._respond(411, {"error": "Content-Length is required"})
                    return
                try:
                    upload_id = query.get("upload", [""])[0]
                    rel = query.get("path", [""])[0]
                    upload.check_file(rel, length)  # refuse before reading the body
                    self._respond(200, upload.save_stream(upload_id, rel, self.rfile, length))
                except upload.UploadError as exc:
                    # The body is unread: close so the client is not left half-sending.
                    self.close_connection = True
                    self._respond(400, {"error": str(exc)})

            def do_POST(self) -> None:
                url = urlparse(self.path)
                if url.path == "/upload":
                    self._handle_upload(parse_qs(url.query))
                    return
                length = int(self.headers.get("Content-Length", 0))
                body = self.rfile.read(length) if length else b"{}"
                try:
                    command = json.loads(body)
                except json.JSONDecodeError as exc:
                    self._respond(400, {"error": f"invalid JSON: {exc}"})
                    return
                action, args = command.get("action"), command.get("args") or {}
                if action in bridge._threaded:
                    try:
                        result = bridge._threaded[action](args, bridge._enqueue_and_wait)
                    except Exception as exc:  # noqa: BLE001 -- the handler thread must answer, not die
                        step(f"{action} failed: {type(exc).__name__}: {exc}", "error")
                        result = {"error": f"{type(exc).__name__}: {exc}"}
                else:
                    result = bridge._enqueue_and_wait(action, args)
                self._respond(200, result)

            def do_GET(self) -> None:
                url = urlparse(self.path)
                if url.path == "/steps":
                    last = int(parse_qs(url.query).get("since", ["0"])[0])
                    self._respond(200, {"steps": since(last)})
                    return
                if static_root is None:
                    self._respond(404, {"error": "no dashboard configured"})
                    return
                rel = self.path.split("?", 1)[0].lstrip("/") or "index.html"
                target = (static_root / rel).resolve()
                if not target.is_relative_to(static_root) or not target.is_file():
                    self._respond(404, {"error": f"not found: {self.path}"})
                    return
                ctype = mimetypes.guess_type(target.name)[0] or "application/octet-stream"
                self._send(200, target.read_bytes(), ctype)

            def _respond(self, status: int, payload: dict) -> None:
                self._send(status, json.dumps(json_safe(payload), allow_nan=False).encode(), "application/json")

            def _send(self, status: int, data: bytes, ctype: str) -> None:
                self.send_response(status)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

        self._server = ThreadingHTTPServer((host, port), Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)

    def register(self, name: str, fn) -> None:
        self._actions[name] = fn

    def register_threaded(self, name: str, fn) -> None:
        """For actions that must call other actions (an agent loop): fn(args, call_tool) runs on the
        HTTP handler thread, and call_tool(action, args) goes through the main-thread queue. Running
        such an action on the main thread would wait on itself forever."""
        self._threaded[name] = fn

    def start(self) -> None:
        self._thread.start()

    def shutdown(self) -> None:
        self._server.shutdown()

    def _enqueue_and_wait(self, action: str, args: dict) -> dict:
        event = threading.Event()
        result_box: dict = {}
        self._queue.put((action, args, event, result_box))
        event.wait()
        return result_box["result"]

    def poll(self) -> None:
        """Drain and run every queued command. Call once per frame, main thread only."""
        while True:
            try:
                action, args, event, result_box = self._queue.get_nowait()
            except queue.Empty:
                return
            result_box["result"] = self.dispatch(action, args)
            event.set()

    def dispatch(self, action: str, args: dict | None = None) -> dict:
        """Run one action by name. Main thread only."""
        fn = self._actions.get(action)
        if fn is None:
            return {"error": f"unknown action '{action}'. Known actions: {sorted(self._actions)}"}
        logged = action not in ("list_robots", "job_status")  # polled by the dashboard; not agent steps
        if logged:
            step(f"{action} {json.dumps(args)}" if args else action, "start")
        try:
            result = fn(**(args or {}))
        except Exception as exc:  # one bad command must not kill the persistent session
            if logged:
                step(f"{action} failed: {type(exc).__name__}: {exc}", "error")
            return {"error": f"{type(exc).__name__}: {exc}", "traceback": traceback.format_exc()}
        if logged:
            if isinstance(result, dict) and isinstance(result.get("error"), str):
                step(f"{action} failed: {result['error']}", "error")
            else:
                detail = _summarize(action, result)
                step(f"{action} done" + (f": {detail}" if detail else ""), "ok")
        return result
