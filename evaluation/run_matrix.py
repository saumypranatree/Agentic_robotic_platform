#!/usr/bin/env python3
"""Run the real pipeline for every robot x camera combination and record what the SIM says (not the agent).

    python3 evaluation/run_matrix.py [--robots a,b] [--cameras none,realsense,orbbec]

One robot fits a sim session, so each run restarts the sim first. Needs the dashboard bridge, the agent watcher and
Claude Code. Results: runs/eval_matrix/results.json, pictures: runs/captures/<run>.png. Nothing here is mocked."""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import sim_cli  # noqa: E402

URDF = ROOT / "urdf"
ROBOTS = {"piper": "agilex-piper-urdf/agilex-piper", "arx_l5": "arx-l5-urdf/arx-l5",
          "panda": "franka-emika-panda-urdf/franka-emika-panda", "iiwa14": "kuka-iiwa-14-urdf/kuka-iiwa-14",
          "sawyer": "rethink-robotics-sawyer-urdf/rethink-robotics-sawyer",
          "ur10e": "universal-robots-ur10e-urdf/universal-robots-ur10e",
          "openmanipulator_y": "openmanipulator-y-f3m-urdf/openmanipulator-y-f3m"}
CAMERAS = {"none": None, "realsense": URDF / "realsense-d435i-urdf", "orbbec": URDF / "Orbbec_Gemini335L_Depth_09_26_2025.usd"}
OUT = ROOT / "runs" / "eval_matrix"


def call(action, args=None, timeout=120):
    return sim_cli.call(action, args or {}, timeout=timeout)


def restart_sim() -> float:
    start = time.time()
    try:
        call("shutdown", timeout=20)
    except Exception:  # noqa: BLE001 -- the bridge dies mid-reply
        pass
    while "error" not in call("list_robots", timeout=5):  # wait for the old sim to go away
        if time.time() - start > 60:
            break
        time.sleep(2)
    while "error" in call("list_robots", timeout=5):
        if time.time() - start > 400:
            raise RuntimeError("the sim did not come back in 400 s")
        time.sleep(3)
    return round(time.time() - start, 1)


def run_one(robot: str, camera: str) -> dict:
    rec = {"run": f"{robot}__{camera}", "robot": robot, "camera": camera}
    t0 = time.time()
    try:
        rec["restart_s"] = restart_sim()
        up = call("import_path", {"path": str(URDF / ROBOTS[robot]), "kind": "robot"})
        rec["upload"] = up
        args = {"upload_id": up["upload_id"]}
        if CAMERAS[camera]:
            cam = call("import_path", {"path": str(CAMERAS[camera]), "kind": "camera", "upload_id": up["upload_id"]})
            rec["camera_import"] = cam
            args.update(camera=cam["camera"], mount_mode="end_effector")
        job = call("submit_job", args)
        rec["job"] = job
        jid = job["job_id"]
        while True:
            st = call("job_status", {"job_id": jid}, timeout=30)
            if st.get("status") not in ("queued", "running"):
                break
            if time.time() - t0 > 1200:
                st = {"status": "timeout"}
                break
            time.sleep(8)
        rec["job_status"] = st.get("status")
        log = (ROOT / "jobs" / jid / "agent.log")
        rec["agent_log"] = str(log)
        result = ROOT / "jobs" / jid / "result.json"
        rec["result"] = json.loads(result.read_text()) if result.exists() else None
        for line in (log.read_text().splitlines() if log.exists() else []):
            if "agent run finished" in line:
                rec["agent_run"] = line.split("Z  ", 1)[-1]
        robots = call("list_robots", timeout=20)
        rec["on_stage"] = robots.get("onboarded")
        key = job["robot_key"]
        rec["robot_key"] = key
        if CAMERAS[camera] and key in (rec["on_stage"] or []):
            rec["camera_check"] = call("capture_camera", {"robot": key, "label": rec["run"]}, timeout=180)
    except Exception as exc:  # noqa: BLE001
        rec["error"] = f"{type(exc).__name__}: {exc}"
    rec["seconds"] = round(time.time() - t0, 1)
    return rec


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--robots", default=",".join(ROBOTS))
    ap.add_argument("--cameras", default=",".join(CAMERAS))
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / "results.json"
    results = json.loads(path.read_text()) if path.exists() else {}
    for robot in a.robots.split(","):
        for camera in a.cameras.split(","):
            rec = run_one(robot, camera)
            results[rec["run"]] = rec
            path.write_text(json.dumps(results, indent=1))
            print(rec["run"], rec.get("job_status"), rec.get("agent_run", ""), rec.get("error", ""), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
