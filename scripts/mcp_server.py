"""MCP server for the interactive Isaac Sim session.

Runs under the project's own venv (never ./python.sh -- keeps the mcp SDK
out of Isaac Sim's bundled Python). Every tool except list_robots is a thin
JSON POST to the bridge started by scripts/run_interactive_sim.py; that
script must already be running, or every tool below returns a clear error
instead of hanging.

Register with Claude Code via .mcp.json (project root):
    {"mcpServers": {"isaac-sim": {"command": "<repo>/venv/bin/python3",
                                   "args": ["<repo>/scripts/mcp_server.py"]}}}
"""

import json
import sys
import urllib.error
import urllib.parse
import urllib.request
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))

from mcp.server.mcpserver import MCPServer  # noqa: E402

from agentic_robotics.robot_registry import ROBOTS  # noqa: E402

BRIDGE_URL = "http://127.0.0.1:8765"
NOT_RUNNING = {
    "error": "Isaac Sim isn't running. Start it first with "
    "'docker compose up' from the agentic_robotics repo root."
}

mcp = MCPServer("isaac-sim")


def _post(action: str, args: dict) -> dict:
    body = json.dumps({"action": action, "args": args}).encode()
    request = urllib.request.Request(BRIDGE_URL, data=body, headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(request, timeout=30) as response:
            return json.loads(response.read())
    except (urllib.error.URLError, ConnectionRefusedError):
        return NOT_RUNNING


@mcp.tool()
def onboard_robot(robot: str, position: list[float] | None = None) -> dict:
    """Load a registered robot (e.g. 'so101', 'rebot_rs', 'rebot_rs_new'; see list_robots) into the live Isaac Sim scene and configure its joint drives.
    Only one robot per session: once one is onboarded, onboarding a different one returns an error until the session restarts.
    The arm is mounted on a table top (the table is created if missing); position: optional base [x, y, z] in meters to override that."""
    return _post("onboard_robot", {"robot": robot, "position": position})


@mcp.tool()
def list_robots() -> dict:
    """List every robot known to the registry and which ones are already onboarded in the current session."""
    result = _post("list_robots", {})
    if result is NOT_RUNNING:
        return {"known": sorted(ROBOTS), "onboarded": None, "note": "Isaac Sim isn't running; showing the registry only."}
    return result


@mcp.tool()
def add_asset(source: str, prim_path: str, position: list[float] | None = None,
              orientation: list[float] | None = None, scale: list[float] | None = None) -> dict:
    """Reference any local or Nucleus-hosted USD file into the live scene at a given prim path and pose."""
    return _post("add_asset", {
        "source": source, "prim_path": prim_path,
        "position": position or [0.0, 0.0, 0.0],
        "orientation": orientation or [1.0, 0.0, 0.0, 0.0],
        "scale": scale or [1.0, 1.0, 1.0],
    })


@mcp.tool()
def add_primitive(shape: str, prim_path: str, position: list[float] | None = None,
                   scale: list[float] | None = None, color: list[float] | None = None) -> dict:
    """Add a basic physics primitive ('cube', 'sphere', or 'cylinder') to the live scene."""
    return _post("add_primitive", {
        "shape": shape, "prim_path": prim_path,
        "position": position or [0.0, 0.0, 0.0],
        "scale": scale or [1.0, 1.0, 1.0],
        "color": color,
    })


@mcp.tool()
def build_environment(add_table: bool = True) -> dict:
    """Add a light and, optionally, a table to the live scene."""
    return _post("build_environment", {"add_table": add_table})


@mcp.tool()
def attach_sensor(robot: str, mount_link: str, sensor: str) -> dict:
    """Edit a robot's URDF to add a new mount point near mount_link and attach a real camera or lidar prim there ('camera' or 'lidar')."""
    return _post("attach_sensor", {"robot": robot, "mount_link": mount_link, "sensor": sensor})


@mcp.tool()
def move_to(robot: str, joint_positions: list[float], duration_s: float = 2.0) -> dict:
    """Move an already-onboarded robot's joints to the given positions (radians) over a min-jerk trajectory."""
    return _post("move_to", {"robot": robot, "joint_positions": joint_positions, "duration_s": duration_s})


@mcp.tool()
def home(robot: str, duration_s: float = 2.0) -> dict:
    """Move an already-onboarded robot to its registry-defined home position."""
    return _post("home", {"robot": robot, "duration_s": duration_s})


@mcp.tool()
def get_joint_state(robot: str) -> dict:
    """Read an already-onboarded robot's current joint positions and velocities."""
    return _post("get_joint_state", {"robot": robot})


@mcp.tool()
def check_physics(robot: str) -> dict:
    """Audit an onboarded robot's physics: gravity, rigid bodies/mass, colliders, joint drives, world anchoring, and whether it rests on the table or floats/sinks. Returns ok plus a list of issues."""
    return _post("check_physics", {"robot": robot})


@mcp.tool()
def check_stability(robot: str) -> dict:
    """Run a dynamic stability audit on an onboarded robot (the arm moves): joint-state sanity, hold drift/jitter/effort, demo-move tracking and repeatability, plus the static physics check. Returns ok and issues, each with a likely cause (joints/drives/physics/collision/placement/controller)."""
    return _post("check_stability", {"robot": robot})


@mcp.tool()
def get_scene_state() -> dict:
    """List every prim currently under /World in the live scene."""
    return _post("get_scene_state", {})


@mcp.tool()
def shutdown_sim() -> dict:
    """Restart the Isaac Sim session: it exits and Docker starts a fresh one with an empty scene (takes a minute or two)."""
    return _post("shutdown", {})


def _upload_file(upload_id: str, rel: str, path: Path) -> str | None:
    query = urllib.parse.urlencode({"upload": upload_id, "path": rel})
    request = urllib.request.Request(f"{BRIDGE_URL}/upload?{query}", data=path.read_bytes(), method="POST")
    try:
        with urllib.request.urlopen(request, timeout=120):
            return None
    except urllib.error.HTTPError as exc:
        return json.loads(exc.read() or b"{}").get("error", f"HTTP {exc.code}")
    except (urllib.error.URLError, ConnectionRefusedError):
        return NOT_RUNNING["error"]


@mcp.tool()
def upload_robot_folder(folder: str, camera_usd: str | None = None) -> dict:
    """Upload a robot folder (URDF + meshes, or the robot's USD) from this machine, and optionally one camera USD file, to the sim.
    Returns an upload_id for inspect_upload and build_robot. The sim applies its own limits (file types, sizes,
    paths); files it refuses are listed under 'refused'. Only .urdf, mesh, image and .usd files are sent."""
    from agentic_robotics.upload import ALLOWED_EXT, MAX_FILE_BYTES

    root = Path(folder).expanduser().resolve()
    if not root.is_dir():
        return {"error": f"{folder} is not a folder"}
    upload_id = "m" + uuid.uuid4().hex[:12]
    sent, refused = 0, []
    for f in sorted(root.rglob("*")):
        if f.is_symlink() or not f.is_file():
            continue
        if f.suffix.lower() not in ALLOWED_EXT or f.stat().st_size > MAX_FILE_BYTES:
            continue
        error = _upload_file(upload_id, f"{root.name}/{f.relative_to(root).as_posix()}", f)
        if error == NOT_RUNNING["error"]:
            return NOT_RUNNING
        if error:
            refused.append({"file": f.relative_to(root).as_posix(), "reason": error})
        else:
            sent += 1
    result = {"upload_id": upload_id, "robot_files_sent": sent, "refused": refused}
    if camera_usd:
        cam = Path(camera_usd).expanduser().resolve()
        if not cam.is_file():
            return {**result, "error": f"{camera_usd} is not a file"}
        error = _upload_file(upload_id, f"camera/{cam.name}", cam)
        result["camera"] = None if error else f"camera/{cam.name}"
        if error:
            result["camera_error"] = error
    return result


@mcp.tool()
def inspect_upload(upload_id: str) -> dict:
    """Read an uploaded robot: its links, joints, the detected end-effector link, gripper links, warnings and
    camera USD candidates. Call this before build_robot to choose mount_link."""
    return _post("inspect_upload", {"upload_id": upload_id})


@mcp.tool()
def build_robot(upload_id: str, key: str, mount_link: str, display_name: str | None = None,
                camera_usd: str | None = None, replace_gripper: bool = False,
                xyz: str = "0 0 0", rpy: str = "0 0 0", camera_urdf: str | None = None, auto_place: bool = True) -> dict:
    """Build a robot from an upload (auto_place puts the camera flush on the mount link's outer face; xyz is then an extra offset): edit the URDF (add the camera frame at mount_link, optionally removing the
    gripper), import it to USD, attach the camera (a USD file as camera_usd, or a device URDF as camera_urdf), and register it as a robot called `key` (lowercase letters,
    digits, _ and -). Returns the final USD path; then use onboard_robot(key) to put it on the table. xyz is metres
    and rpy radians, in the mount link's frame. Errors say what to fix (missing meshes, unknown link, ...)."""
    return _post("build_robot", {"upload_id": upload_id, "key": key, "display_name": display_name or key,
                                 "mount_link": mount_link, "camera_usd": camera_usd,
                                 "camera_urdf": camera_urdf, "auto_place": auto_place, "replace_gripper": replace_gripper, "xyz": xyz, "rpy": rpy})


@mcp.tool()
def exit_sim() -> dict:
    """Close Isaac Sim for good (frees the GPU). Unlike shutdown_sim it is not restarted; start it again with `docker compose up`."""
    return _post("exit", {})


if __name__ == "__main__":
    mcp.run()
