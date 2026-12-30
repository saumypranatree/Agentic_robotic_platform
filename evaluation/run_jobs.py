"""Full dashboard jobs through the orchestrator agent (costs Claude usage), with the camera replacing the gripper.

    python3 evaluation/run_jobs.py piper:gemini335 sawyer:sg8_h120:right_l6      # robot:camera[:mount link]

Results: runs/camera_matrix/jobs.json."""
import json
import sys
import time

import run_matrix as M
from check_mount import CAMERAS, ROBOTS

PATH = M.ROOT / "runs" / "camera_matrix" / "jobs.json"


def run(robot, camera, link=None):
    M.restart_sim()
    up = M.call("import_path", {"path": str(ROBOTS[robot]), "kind": "robot"})
    cam = M.call("import_path", {"path": str(CAMERAS[camera]), "kind": "camera", "upload_id": up["upload_id"]})
    mount = {"mount_mode": "link", "mount_link": link} if link else {"mount_mode": "end_effector"}
    job = M.call("submit_job", {"upload_id": up["upload_id"], "camera": cam["camera"], "replace_gripper": True, **mount})
    if "job_id" not in job:
        return {"error": job}
    folder = M.ROOT / "jobs" / job["job_id"]
    deadline = time.time() + 900
    while not (folder / "result.json").exists() and time.time() < deadline:
        time.sleep(3)
    if not (folder / "result.json").exists():
        return {"job": job["job_id"], "error": "no result after 15 minutes"}
    result = json.loads((folder / "result.json").read_text())
    cost = [line for line in (folder / "agent.log").read_text().splitlines() if "agent run finished" in line]
    return {"job": job["job_id"], "result": result, "agent_run": cost[-1] if cost else None}


if __name__ == "__main__":
    out = json.loads(PATH.read_text()) if PATH.exists() else {}
    for arg in sys.argv[1:]:
        try:
            rec = run(*arg.split(":"))
        except Exception as exc:  # noqa: BLE001 -- the failure is the result
            rec = {"error": f"{type(exc).__name__}: {exc}"}
        out[arg] = rec
        PATH.write_text(json.dumps(out, indent=1))
        r = rec.get("result") or {}
        print(arg, rec.get("job"), r.get("status"), r.get("failed_stage"), rec.get("agent_run"), rec.get("error", ""), "|", r.get("summary"), flush=True)
