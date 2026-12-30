"""Build robot + camera pairs through the bridge (no agent), then measure and photograph the mount in the live sim.

    python3 evaluation/check_mount.py piper:orbbec:replace ur10e:realsense usd_fr3:sg2_h100:replace

A robot named usd_<name> is a robot USD from fetch_isaac_assets.ROBOTS; the others are URDF folders.
Cameras: realsense, orbbec (urdf/), or a name from fetch_isaac_assets.CAMERAS. Results: runs/mount_fix/results.json, pictures: runs/captures/mount_<robot>_<camera>*.png."""
import json
import sys

import fetch_isaac_assets as assets
import run_matrix as M

OUT = M.ROOT / "runs" / "mount_fix"
ROBOTS = {**{k: M.URDF / v for k, v in M.ROBOTS.items()}, **{f"usd_{k}": assets.OUT / v for k, v in assets.ROBOTS.items()}}
CAMERAS = {**M.CAMERAS, **{k: assets.OUT / v for k, v in assets.CAMERAS.items()}}


def check(robot, camera, replace, mount=None):
    M.restart_sim()
    up = M.call("import_path", {"path": str(ROBOTS[robot]), "kind": "robot"})
    if "upload_id" not in up:
        return {"error": f"robot import: {up.get('error')}"}
    cam = M.call("import_path", {"path": str(CAMERAS[camera]), "kind": "camera", "upload_id": up["upload_id"]})
    if "camera" not in cam:
        return {"error": f"camera import: {cam.get('error')}"}
    info = M.call("inspect_upload", {"upload_id": up["upload_id"]})
    if info.get("error"):
        return {"error": f"inspect: {info['error']}"}
    link = mount or info["end_effector"]
    if not link:
        return {"error": f"end effector unclear, name the link: {info['candidates']}"}
    base = key = f"m_{robot[:12]}_{camera}"  # a robot key is at most 31 characters
    n = 2
    known = M.call("list_robots", {})["known"]
    while key in known:
        key, n = f"{base}_{n}", n + 1
    built = M.call("build_robot", {"upload_id": up["upload_id"], "key": key, "display_name": key, "mount_link": link,
                                   "camera_urdf" if camera == "realsense" else "camera_usd": cam["camera"], "replace_gripper": replace})
    rec = {"key": key, "mount_link": link, "placement": built.get("placement"), "warnings": built.get("warnings"), "camera_mass": built.get("camera_mass"),
           "camera_size_m": built.get("camera_size_m"), "removed_gripper": built.get("removed_gripper"), "error": built.get("error")}
    if rec["error"]:
        return rec
    onboard = M.call("onboard_robot", {"robot": key})
    if onboard.get("error"):
        return {**rec, "error": f"onboard: {onboard['error']}"}
    rec["physics_issues"] = M.call("check_physics", {"robot": key}).get("issues")
    rec["test_move"] = M.call("test_move", {"robot": key}).get("ok")
    M.call("home", {"robot": key})
    label = f"mount_{robot}_{camera}"
    shot = M.call("capture_camera", {"robot": key, "label": label})
    rec["camera"] = {k: shot.get(k) for k in ("camera", "pose", "follows_mount_link", "image", "error")}
    for name, offset in (("a", [0.35, -0.35, 0.2]), ("b", [0.3, -0.3, -0.1])):
        view = M.call("capture_view", {"robot": key, "label": f"{label}_{name}", "offset": offset})
        rec[f"view_{name}"] = view.get("error") or view["image"]["path"]
    return rec


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / "results.json"
    results = json.loads(path.read_text()) if path.exists() else {}
    for arg in sys.argv[1:]:
        robot, camera, *rest = arg.split(":")
        try:
            rec = check(robot, camera, "replace" in rest, next((r for r in rest if r != "replace"), None))
        except Exception as exc:  # noqa: BLE001 -- keep going, the failure is the result
            rec = {"error": f"{type(exc).__name__}: {exc}"}
        results[f"{robot}__{camera}"] = rec
        path.write_text(json.dumps(results, indent=1))
        print(robot, camera, json.dumps({k: rec.get(k) for k in ("error", "placement", "physics_issues", "test_move")}), flush=True)
