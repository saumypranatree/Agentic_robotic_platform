"""File-based job queue between the dashboard (in the sim container) and the
host watcher that runs the orchestrator agent.

The container and the host share the repo through a bind mount, so a job is just
a folder, jobs/<id>/, holding job.json (state), agent.log (what the agents are
doing) and result.json (written by the orchestrator agent when it finishes).
No Isaac Sim imports: the same module runs in the container and on the host.
"""
from __future__ import annotations

import json
import os
import re
import secrets
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
JOBS_ROOT = REPO_ROOT / "jobs"

QUEUED, RUNNING, OK, FINDINGS, FAILED = "queued", "running", "ok", "findings", "failed"
FINISHED = (OK, FINDINGS, FAILED)
_ID_RE = re.compile(r"^j[a-z0-9]{6,24}$")
_LOG_TAIL = 2000  # a whole job: the dashboard counts lines, so a shorter tail would stop it updating


class JobError(ValueError):
    pass


def _dir(job_id: str, root: Path) -> Path:
    if not _ID_RE.match(job_id or ""):
        raise JobError(f"bad job id {job_id!r}")
    return root / job_id


def _open(path: Path) -> None:
    # The container writes as root, the watcher and the agents as the host user.
    os.chmod(path, 0o777 if path.is_dir() else 0o666)


def _write_json(path: Path, data: dict) -> None:
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(data, indent=2))
    _open(tmp)
    os.replace(tmp, path)


def new_job(upload_id: str, camera: dict | None, robot_key: str, display_name: str,
            xyz: str = "0 0 0", rpy: str = "0 0 0", root: Path = JOBS_ROOT, mount: dict | None = None, auto_place: bool = True,
            replace_gripper: bool = False, camera_mass_kg: float | None = None) -> dict:
    """camera = {"kind": "usd" | "urdf", "path": "<relative path in the upload>"}, or None for a robot without a camera
    mount = {"mode": "end_effector"} (the agents find the arm's tip) or {"mode": "link", "link": "<name>"}
    (the user chose the link the camera is clamped to)."""
    if camera is not None and (camera.get("kind") not in ("usd", "urdf") or not camera.get("path")):
        raise JobError("camera needs a kind ('usd' or 'urdf') and a path")
    root.mkdir(exist_ok=True)
    _open(root)
    job_id = "j" + time.strftime("%y%m%d%H%M%S") + secrets.token_hex(2)
    folder = _dir(job_id, root)
    folder.mkdir()
    _open(folder)
    now = time.time()
    mount = mount or {"mode": "end_effector"}
    if mount.get("mode") not in ("end_effector", "link") or (mount["mode"] == "link" and not mount.get("link")):
        raise JobError("mount must be {'mode': 'end_effector'} or {'mode': 'link', 'link': <name>}")
    job = {"id": job_id, "upload_id": upload_id, "camera": camera, "mount": mount, "auto_place": auto_place,
           "replace_gripper": bool(replace_gripper), "camera_mass_kg": camera_mass_kg, "robot_key": robot_key,
           "display_name": display_name, "xyz": xyz, "rpy": rpy, "status": QUEUED, "stage": "queued",
           "summary": "", "created": now, "updated": now}
    _write_json(folder / "job.json", job)
    log(job_id, "Job queued; waiting for the agent watcher", root)
    return job


def read_job(job_id: str, root: Path = JOBS_ROOT) -> dict:
    path = _dir(job_id, root) / "job.json"
    if not path.is_file():
        raise JobError(f"no job {job_id}")
    return json.loads(path.read_text())


def update_job(job_id: str, root: Path = JOBS_ROOT, **fields) -> dict:
    job = read_job(job_id, root)
    job.update(fields, updated=time.time())
    _write_json(_dir(job_id, root) / "job.json", job)
    return job


def list_jobs(root: Path = JOBS_ROOT) -> list[dict]:
    jobs = []
    for f in sorted(root.glob("j*/job.json")) if root.is_dir() else []:
        try:
            jobs.append(json.loads(f.read_text()))
        except (OSError, json.JSONDecodeError):
            continue  # being rewritten right now; the next poll sees it
    return sorted(jobs, key=lambda j: j["created"])


def claim_next(root: Path = JOBS_ROOT) -> dict | None:
    """Oldest queued job -> running. Only the single watcher calls this."""
    for job in list_jobs(root):
        if job["status"] == QUEUED:
            return update_job(job["id"], root, status=RUNNING, stage="starting")
    return None


def log(job_id: str, text: str, root: Path = JOBS_ROOT) -> None:
    path = _dir(job_id, root) / "agent.log"
    new = not path.exists()
    with path.open("a") as f:
        f.write(f"{time.strftime('%H:%M:%S', time.gmtime())}Z  {text}\n")  # UTC: the sim container and the host agree

    if new:
        _open(path)


def tail_log(job_id: str, root: Path = JOBS_ROOT, n: int = _LOG_TAIL) -> list[str]:
    path = _dir(job_id, root) / "agent.log"
    return path.read_text().splitlines()[-n:] if path.is_file() else []


def write_result(job_id: str, result: dict, root: Path = JOBS_ROOT) -> None:
    _write_json(_dir(job_id, root) / "result.json", result)


def read_result(job_id: str, root: Path = JOBS_ROOT) -> dict | None:
    """The orchestrator agent's own report, or None if it wrote none (or garbage)."""
    path = _dir(job_id, root) / "result.json"
    try:
        data = json.loads(path.read_text())
    except (OSError, json.JSONDecodeError):
        return None
    return data if isinstance(data, dict) else None


def unique_key(base: str, taken: set[str]) -> str:
    base = re.sub(r"[^a-z0-9_]+", "_", base.lower()).strip("_") or "robot"
    if not base[0].isalpha():
        base = "r_" + base
    base = base[:26]
    key, n = base, 2
    while key in taken or len(key) < 2:
        key, n = f"{base}_{n}", n + 1
    return key
