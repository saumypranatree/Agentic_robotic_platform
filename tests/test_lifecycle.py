"""Offline tests for scripts/robot_lifecycle.py against a fake bridge (no Isaac Sim, no model).

    python3 tests/test_lifecycle.py
"""
import importlib.util
import json
import sys
import tempfile
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("robot_lifecycle", ROOT / "scripts" / "robot_lifecycle.py")
L = importlib.util.module_from_spec(spec)
spec.loader.exec_module(L)
L.RESTART_PAUSE_S = 0

TMP = Path(tempfile.mkdtemp())
ROBOT = TMP / "arm"
(ROBOT / "meshes").mkdir(parents=True)
(ROBOT / "arm.urdf").write_text("<robot/>")
(ROBOT / "meshes" / "a.stl").write_bytes(b"x")
CAM = TMP / "cam.usd"
CAM.write_bytes(b"usd")
USD = TMP / "arm.usd"
USD.write_bytes(b"usd")

JS = {"positions": [0.0, 0.0], "joint_names": ["j1", "j2"], "lower": [-1.0, 0.0], "upper": [1.0, 0.04],
      "units": ["rad", "m"]}


class Fake:
    """Canned bridge. `over` replaces the reply for an action; `state` tracks the one-robot-per-session rule."""

    def __init__(self, over=None, onboarded=()):
        self.over, self.onboarded, self.calls, self.uploads = over or {}, list(onboarded), [], []

    def reply(self, action, args):
        self.calls.append(action)
        if action in self.over:
            return self.over[action]
        if action == "list_robots":
            return {"known": ["so101"], "onboarded": self.onboarded}
        if action == "shutdown":
            self.onboarded = []
            return {"shutdown": True}
        if action == "inspect_upload":
            return {"urdf": "arm/arm.urdf", "links": ["base", "l1", "l2"], "end_effector": "l2", "gripper_links": [],
                    "warnings": []}
        if action == "build_robot":
            return {"usd_path": str(USD), "usd_joint_count": 2, "camera_attached": bool(args["camera_usd"]),
                    "camera_prim": "/x/cam", "camera_prims": 4, "removed_gripper": False, "warnings": []}
        if action == "onboard_robot":
            return {"num_dof": 2, "dof_match_expected": True, "drives_configured": True}
        if action == "get_joint_state":
            return JS
        if action == "move_to":  # the real one returns the per-joint error list under "error"
            return {"error": [0.01, 0.0], "max_error": 0.01, "effort_saturated": [False, False]}
        if action == "home":
            return {}
        if action == "check_stability":
            return {"ok": True, "causes": [], "issues": []}
        return {"error": f"unknown action {action}"}


def serve(fake):
    class H(BaseHTTPRequestHandler):
        def do_POST(self):
            n = int(self.headers["Content-Length"])
            body = self.rfile.read(n)
            if self.path.startswith("/upload"):
                fake.uploads.append(self.path)
                out = {"ok": True}
            else:
                req = json.loads(body)
                out = fake.reply(req["action"], req["args"])
            data = json.dumps(out).encode()
            self.send_response(200)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *a):
            pass
    srv = HTTPServer(("127.0.0.1", 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    L.BRIDGE = f"http://127.0.0.1:{srv.server_port}"
    return srv


def go(fake, *extra, key="new_arm", camera=True):
    srv = serve(fake)
    out = TMP / f"{key}.json"
    argv = ["x", "--robot-dir", str(ROBOT), "--key", key, "--out", str(out), *extra]
    if camera:
        argv += ["--camera-usd", str(CAM)]
    old, sys.argv = sys.argv, argv
    try:
        code = L.main()
    finally:
        sys.argv = old
        srv.shutdown()
    return code, json.loads(out.read_text())


def stages(report):
    return [(s["stage"], s["ok"]) for s in report["stages"]]


def test_happy_path():
    f = Fake()
    code, r = go(f)
    assert code == 0 and r["status"] == "ok", r
    assert [s for s, ok in stages(r)] == ["preflight", "upload", "inspect", "build", "onboard", "joints", "move", "stability"]
    assert all(ok for _, ok in stages(r))
    assert len(f.uploads) == 3, f.uploads  # urdf, mesh and the camera; the .urdf/.stl/.usd are all allowed types
    assert r["stages"][2]["detail"]["mount_link"] == "l2"  # detected end effector


def test_findings_are_not_failures_but_are_reported():
    issues = [{"cause": "collision", "check": "physics_check", "detail": "no collider"}]
    code, r = go(Fake({"check_stability": {"ok": False, "causes": ["collision"], "issues": issues}}), key="k2")
    assert code == 0 and r["status"] == "findings" and r["stability"]["issues"] == issues, r


def test_stops_at_first_failure():
    cases = {
        "inspect_upload": ("inspect", {"error": "no .urdf file"}),
        "build_robot": ("build", {"error": "missing mesh"}),
        "onboard_robot": ("onboard", {"error": "boom"}),
        "get_joint_state": ("joints", {**JS, "positions": [0.0]}),
        "move_to": ("move", {"error": [0.5, 0.0], "max_error": 0.5}),
        "check_stability": ("stability", {"error": "arm fell over"}),
    }
    for action, (stage, reply) in cases.items():
        code, r = go(Fake({action: reply}), key="k3")
        assert code == 1 and r["status"] == "failed" and r["failed_stage"] == stage, (action, r)
        assert stages(r)[-1] == (stage, False), (action, stages(r))  # nothing runs after the failure


def test_build_checks_its_own_result():
    code, r = go(Fake({"build_robot": {"usd_path": str(USD), "usd_joint_count": 2, "camera_attached": False}}), key="k4")
    assert r["failed_stage"] == "build" and "camera was not attached" in r["stages"][-1]["error"], r
    code, r = go(Fake({"build_robot": {"usd_path": str(TMP / "none.usd"), "usd_joint_count": 2,
                                       "camera_attached": True}}), key="k5")
    assert r["failed_stage"] == "build" and "no USD file" in r["stages"][-1]["error"], r
    code, r = go(Fake({"onboard_robot": {"num_dof": 3, "dof_match_expected": True}}), key="k6")
    assert r["failed_stage"] == "onboard" and "3 DOF" in r["stages"][-1]["error"], r
    code, r = go(Fake({"onboard_robot": {"num_dof": 2, "dof_match_expected": False}}), key="k7")
    assert r["failed_stage"] == "onboard", r


def test_inspect_checks_mount_link():
    code, r = go(Fake(), "--mount-link", "nolink", key="k8")
    assert r["failed_stage"] == "inspect" and "nolink" in r["stages"][-1]["error"], r
    code, r = go(Fake({"inspect_upload": {"links": ["a"], "urdf": "x"}}), key="k9")
    assert r["failed_stage"] == "inspect" and "no end-effector" in r["stages"][-1]["error"], r


def test_preflight_rules():
    f = Fake(onboarded=["old"])
    code, r = go(f, key="k10")
    assert r["failed_stage"] == "preflight" and "--restart" in r["stages"][-1]["error"] and "shutdown" not in f.calls, r
    f = Fake(onboarded=["old"])
    code, r = go(f, "--restart", key="k11")
    assert r["status"] == "ok" and "shutdown" in f.calls, r
    code, r = go(Fake({"list_robots": {"known": ["k12"], "onboarded": []}}), key="k12")
    assert r["failed_stage"] == "preflight" and "already exists" in r["stages"][-1]["error"], r
    code, r = go(Fake({"list_robots": {"error": "sim not reachable"}}), key="k13")
    assert r["failed_stage"] == "preflight", r


def test_upload_rules():
    srv = serve(Fake())
    out = TMP / "u.json"
    old, sys.argv = sys.argv, ["x", "--robot-dir", str(TMP / "missing"), "--key", "k14", "--out", str(out)]
    try:
        L.main()
    finally:
        sys.argv = old
        srv.shutdown()
    r = json.loads(out.read_text())
    assert r["failed_stage"] == "upload" and "not a folder" in r["stages"][-1]["error"], r
    code, r = go(Fake(), key="k15", camera=False)  # no camera: build is called without one and still passes
    assert r["status"] == "ok" and r["stages"][1]["detail"]["camera"] is None, r


def test_sim_down():
    L.BRIDGE = "http://127.0.0.1:9"
    out = TMP / "d.json"
    old, sys.argv = sys.argv, ["x", "--robot-dir", str(ROBOT), "--key", "k16", "--out", str(out)]
    try:
        assert L.main() == 1
    finally:
        sys.argv = old
    assert json.loads(out.read_text())["failed_stage"] == "preflight"


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
    print("lifecycle tests passed")
