#!/usr/bin/env python3
"""Scripted orchestrator: URDF folder (+ camera USD) -> robot in the live sim, validated.

No model is involved. It calls the running sim's bridge (http://127.0.0.1:8765) and runs the
stages below in a fixed order. Each stage has an explicit pass check; the first failure stops
the run and the report says which stage failed and why. Plain standard library, so it runs on
the host with any python3.

  preflight -> upload -> inspect -> build -> onboard -> joints -> move -> stability

status in the report:
  ok        every stage passed and the stability audit found no issues
  findings  every stage passed, the stability audit reported issues (listed, not hidden)
  failed    a stage failed; `failed_stage` and its `error` say where

    python3 scripts/robot_lifecycle.py --robot-dir urdf/agilex-piper-urdf/agilex-piper \
        --camera-usd /path/camera.usd --key piper_pipeline [--mount-link link6] [--replace-gripper] [--restart]

The sim holds one robot per session. If one is already onboarded, pass --restart to restart the
sim first (takes a minute or two); otherwise the run stops at preflight.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))
from agentic_robotics.upload import ALLOWED_EXT, MAX_FILE_BYTES  # noqa: E402  (pure python, no Isaac)

BRIDGE = "http://127.0.0.1:8765"
MOVE_TOLERANCE_RAD = 0.1  # max joint error accepted after the test move
RESTART_PAUSE_S = 15  # let the old sim process exit before polling for the new one


class StageFailed(Exception):
    pass


def post(action: str, args: dict | None = None, timeout: int = 300) -> dict:
    body = json.dumps({"action": action, "args": args or {}}).encode()
    req = urllib.request.Request(BRIDGE, data=body, headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read())
    except urllib.error.HTTPError as exc:
        return {"error": json.loads(exc.read() or b"{}").get("error", f"HTTP {exc.code}")}
    except (urllib.error.URLError, ConnectionError, TimeoutError) as exc:
        return {"error": f"sim not reachable: {exc}"}


def need(result: dict, what: str) -> dict:
    # move_to uses "error" for its per-joint error list, so only a string means failure
    if isinstance(result.get("error"), str):
        raise StageFailed(f"{what}: {result['error']}")
    return result


def upload_file(upload_id: str, rel: str, path: Path) -> str | None:
    q = urllib.parse.urlencode({"upload": upload_id, "path": rel})
    req = urllib.request.Request(f"{BRIDGE}/upload?{q}", data=path.read_bytes(), method="POST")
    try:
        with urllib.request.urlopen(req, timeout=120):
            return None
    except urllib.error.HTTPError as exc:
        return json.loads(exc.read() or b"{}").get("error", f"HTTP {exc.code}")


def wait_for_sim(want_empty: bool, timeout_s: int) -> dict:
    deadline = time.time() + timeout_s
    last = {}
    while time.time() < deadline:
        last = post("list_robots", timeout=10)
        if not last.get("error") and (not want_empty or not last.get("onboarded")):
            return last
        time.sleep(5)
    raise StageFailed(f"sim did not come back within {timeout_s}s: {last}")


def run(args: argparse.Namespace, report: dict) -> None:
    stages: list[dict] = report["stages"]

    def stage(name: str, fn):
        t0 = time.time()
        entry = {"stage": name, "ok": False}
        stages.append(entry)
        try:
            entry["detail"] = fn()
            entry["ok"] = True
        except StageFailed as exc:
            entry["error"] = str(exc)
            report["failed_stage"] = name
            raise
        finally:
            entry["seconds"] = round(time.time() - t0, 1)
            print(f"[{'ok' if entry['ok'] else 'FAIL'}] {name} ({entry['seconds']}s)"
                  + ("" if entry["ok"] else f": {entry.get('error')}"), flush=True)

    ctx: dict = {}

    def preflight():
        state = need(post("list_robots", timeout=10), "sim")
        if args.key in state.get("known", []):
            raise StageFailed(f"a robot called '{args.key}' already exists; pick a new --key")
        if state.get("onboarded"):
            if not args.restart:
                raise StageFailed(f"session already has {state['onboarded']} onboarded (one robot per session); "
                                  "re-run with --restart")
            post("shutdown", timeout=10)
            time.sleep(RESTART_PAUSE_S)
            wait_for_sim(want_empty=True, timeout_s=args.restart_timeout)
        return {"onboarded_before": state.get("onboarded", [])}

    def upload():
        root = Path(args.robot_dir).expanduser().resolve()
        if not root.is_dir():
            raise StageFailed(f"{root} is not a folder")
        ctx["upload_id"] = "o" + uuid.uuid4().hex[:12]
        sent, refused = 0, []
        for f in sorted(root.rglob("*")):
            if f.is_symlink() or not f.is_file() or f.suffix.lower() not in ALLOWED_EXT \
                    or f.stat().st_size > MAX_FILE_BYTES:
                continue
            err = upload_file(ctx["upload_id"], f"{root.name}/{f.relative_to(root).as_posix()}", f)
            if err:
                refused.append({"file": f.relative_to(root).as_posix(), "reason": err})
            else:
                sent += 1
        if not sent:
            raise StageFailed(f"no files accepted; refused: {refused[:5]}")
        ctx["camera_rel"] = None
        if args.camera_usd:
            cam = Path(args.camera_usd).expanduser().resolve()
            if not cam.is_file():
                raise StageFailed(f"{cam} is not a file")
            err = upload_file(ctx["upload_id"], f"camera/{cam.name}", cam)
            if err:
                raise StageFailed(f"camera upload refused: {err}")
            ctx["camera_rel"] = f"camera/{cam.name}"
        return {"upload_id": ctx["upload_id"], "robot_files_sent": sent, "refused": refused,
                "camera": ctx["camera_rel"]}

    def inspect():
        info = need(post("inspect_upload", {"upload_id": ctx["upload_id"]}), "inspect_upload")
        links = [l if isinstance(l, str) else l.get("name") for l in info.get("links", [])]
        mount = args.mount_link or info.get("end_effector")
        if not mount:
            raise StageFailed("no end-effector detected; pass --mount-link")
        if links and mount not in links:
            raise StageFailed(f"mount link '{mount}' is not in the URDF (links: {links})")
        ctx["mount"] = mount
        return {"urdf": info.get("urdf"), "mount_link": mount, "detected": info.get("end_effector"),
                "gripper_links": info.get("gripper_links"), "warnings": info.get("warnings")}

    def build():
        res = need(post("build_robot", {
            "upload_id": ctx["upload_id"], "key": args.key, "display_name": args.key,
            "mount_link": ctx["mount"], "camera_usd": ctx["camera_rel"],
            "replace_gripper": args.replace_gripper, "xyz": args.xyz, "rpy": args.rpy}), "build_robot")
        if ctx["camera_rel"] and not res.get("camera_attached"):
            raise StageFailed("build returned but the camera was not attached")
        # the sim reports container paths; the repo is bind-mounted at /workspace/agentic_robotics
        host_usd = Path(str(res.get("usd_path", "")).replace("/workspace/agentic_robotics", str(ROOT), 1))
        if not host_usd.is_file():
            raise StageFailed(f"build returned no USD file: {res.get('usd_path')}")
        ctx["dof"] = res["usd_joint_count"]
        return {k: res.get(k) for k in ("usd_path", "usd_joint_count", "camera_attached", "camera_prim",
                                        "camera_prims", "removed_gripper", "warnings")}

    def onboard():
        res = need(post("onboard_robot", {"robot": args.key}), "onboard_robot")
        if res.get("dof_match_expected") is not True:
            raise StageFailed(f"joint names differ from the spec: {res.get('dof_names')} vs {res.get('expected_joint_names')}")
        if res.get("num_dof") != ctx["dof"]:
            raise StageFailed(f"sim has {res.get('num_dof')} DOF, built USD has {ctx['dof']}")
        return {"num_dof": res["num_dof"], "drives_configured": res.get("drives_configured")}

    def joints():
        js = need(post("get_joint_state", {"robot": args.key}), "get_joint_state")
        ctx["js"] = js
        n = len(js["positions"])
        if n != ctx["dof"] or not (len(js["lower"]) == len(js["upper"]) == len(js["units"]) == n):
            raise StageFailed(f"joint state has {n} entries, expected {ctx['dof']}")
        return {"joint_names": js["joint_names"], "units": js["units"]}

    def move():
        js = ctx["js"]
        # a target 25% of the way from the lower to the upper limit, clipped to stay off the stops
        target = [lo + 0.25 * (hi - lo) if lo < 0 < hi else (lo + hi) / 2 * 0.5
                  for lo, hi in zip(js["lower"], js["upper"])]
        res = need(post("move_to", {"robot": args.key, "joint_positions": target, "duration_s": 2.0}), "move_to")
        if res["max_error"] > MOVE_TOLERANCE_RAD:
            raise StageFailed(f"max joint error {res['max_error']:.3f} > {MOVE_TOLERANCE_RAD}")
        post("home", {"robot": args.key, "duration_s": 2.0})
        return {"max_error": res["max_error"], "saturated": any(res.get("effort_saturated", []))}

    def stability():
        res = need(post("check_stability", {"robot": args.key}, timeout=600), "check_stability")
        report["stability"] = {"ok": res["ok"], "causes": res.get("causes"), "issues": res.get("issues")}
        return {"ok": res["ok"], "causes": res.get("causes"), "issue_count": len(res.get("issues", []))}

    for name, fn in (("preflight", preflight), ("upload", upload), ("inspect", inspect), ("build", build),
                     ("onboard", onboard), ("joints", joints), ("move", move), ("stability", stability)):
        stage(name, fn)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot-dir", required=True)
    ap.add_argument("--camera-usd")
    ap.add_argument("--key", required=True)
    ap.add_argument("--mount-link", help="default: the detected end effector")
    ap.add_argument("--replace-gripper", action="store_true")
    ap.add_argument("--xyz", default="0 0 0")
    ap.add_argument("--rpy", default="0 0 0")
    ap.add_argument("--restart", action="store_true", help="restart the sim first if a robot is already onboarded")
    ap.add_argument("--restart-timeout", type=int, default=240)
    ap.add_argument("--out", help="report path (default runs/lifecycle_<key>.json)")
    args = ap.parse_args()

    report: dict = {"args": vars(args), "stages": [], "status": "failed"}
    try:
        run(args, report)
        report["status"] = "ok" if report.get("stability", {}).get("ok") else "findings"
    except StageFailed:
        pass
    out = Path(args.out) if args.out else ROOT / "runs" / f"lifecycle_{args.key}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2, default=str))
    print(f"status: {report['status']}  report: {out}")
    return 0 if report["status"] in ("ok", "findings") else 1


if __name__ == "__main__":
    sys.exit(main())
