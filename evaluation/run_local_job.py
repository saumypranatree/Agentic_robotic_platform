"""One full job through the local model (AGENT_RUNTIME=local), without going through a running watcher's queue.

    python3 evaluation/run_local_job.py piper:orbbec      # robot:camera, names as in check_mount.py; gripper replaced
The sim must be up with an empty scene, and the model server running (scripts/start_local_model.sh)."""
import json
import os
import sys
import tempfile
import time
from pathlib import Path

import run_matrix as M
from check_mount import CAMERAS, ROBOTS

sys.path[:0] = [str(M.ROOT / "lib"), str(M.ROOT / "scripts")]
os.environ["AGENT_RUNTIME"] = "local"
import agent_watcher  # noqa: E402
from agentic_robotics import jobs  # noqa: E402

robot, camera = sys.argv[1].split(":")
up = M.call("import_path", {"path": str(ROBOTS[robot]), "kind": "robot"})
cam = M.call("import_path", {"path": str(CAMERAS[camera]), "kind": "camera", "upload_id": up["upload_id"]})
key = jobs.unique_key(f"local_{robot}", set(M.call("list_robots", {})["known"]))
with tempfile.TemporaryDirectory(dir=M.ROOT / "runs") as tmp:  # made as 'running', so no other watcher claims it
    job = jobs.new_job(up["upload_id"], {"kind": "urdf" if camera == "realsense" else "usd", "path": cam["camera"]}, key, key,
                       root=Path(tmp), replace_gripper=True)
    job = jobs.update_job(job["id"], Path(tmp), status=jobs.RUNNING, stage="starting")
    os.rename(Path(tmp) / job["id"], jobs.JOBS_ROOT / job["id"])
print(job["id"], key, flush=True)
start = time.time()
agent_watcher.run_job(job)
done = jobs.read_job(job["id"])
print(json.dumps({"status": done["status"], "summary": done["summary"], "minutes": round((time.time() - start) / 60, 1)}))
