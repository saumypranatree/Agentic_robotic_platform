"""A robot given as a USD file: inspection and composition on a made-up arm, inside the sim container (pxr lives there;
no app is started).   python3 tests/test_usd_robot.py"""
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
CONTAINER = "agentic_robotics-isaac-sim-1"
INSIDE = "/workspace/agentic_robotics"


def test_usd_robot_in_the_container():
    up = subprocess.run(["docker", "ps", "--format", "{{.Names}}"], capture_output=True, text=True)
    if CONTAINER not in up.stdout.split():
        print("SKIPPED usd robot test: sim container is not running")
        return
    run = subprocess.run(["docker", "exec", CONTAINER, f"{INSIDE}/skills/robot-ee-sensor-mount/scripts/run_usd.sh",
                          f"{INSIDE}/tests/test_usd_robot.py", "inside"], capture_output=True, text=True)
    assert run.returncode == 0 and "USD ROBOT OK" in run.stdout, run.stdout[-1500:] + run.stderr[-3000:]


def inside():
    import hashlib
    import math
    import tempfile

    sys.path.insert(0, str(REPO / "lib"))
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    from agentic_robotics import robot_build as B
    from agentic_robotics.robot_import import UrdfError
    from agentic_robotics.usd_robot import inspect_usd

    work = Path(tempfile.mkdtemp())

    def arm(path, up="Z", anchor=True, slide=None):
        """base - j1 - l1 - j2 - flange - hand(+2 sliding fingers), boxes 0.1 m tall stacked along z."""
        path.parent.mkdir(parents=True, exist_ok=True)
        s = Usd.Stage.CreateNew(str(path))
        UsdGeom.SetStageUpAxis(s, up)
        UsdGeom.SetStageMetersPerUnit(s, 1.0)
        s.SetDefaultPrim(UsdGeom.Xform.Define(s, "/arm").GetPrim())
        heights = {"base": 0, "l1": .1, "flange": .2, "hand": .3, "f1": .4, "f2": .4}
        for name, z in heights.items():
            x = UsdGeom.Xform.Define(s, f"/arm/{name}")
            x.AddTranslateOp().Set(Gf.Vec3d(0, 0, z))
            UsdPhysics.RigidBodyAPI.Apply(x.GetPrim())
            cube = UsdGeom.Cube.Define(s, f"/arm/{name}/shape")
            cube.CreateSizeAttr(.1)
            cube.AddTranslateOp().Set(Gf.Vec3d(0, 0, .05))
        for name, kind, a, b in (("j1", "Revolute", "base", "l1"), ("j2", "Revolute", "l1", "flange"), ("jh", "Fixed", "flange", "hand"),
                                 ("jf1", "Prismatic", "hand", "f1"), ("jf2", "Prismatic", "hand", "f2")):
            j = getattr(UsdPhysics, f"{kind}Joint").Define(s, f"/arm/joints/{name}")
            j.CreateBody0Rel().SetTargets([f"/arm/{a}"])
            j.CreateBody1Rel().SetTargets([f"/arm/{b}"])
            j.CreateLocalPos0Attr(Gf.Vec3f(0, 0, heights[b] - heights[a]))
            j.CreateLocalRot0Attr(Gf.Quatf(1)), j.CreateLocalRot1Attr(Gf.Quatf(1)), j.CreateLocalPos1Attr(Gf.Vec3f(0))
            if kind != "Fixed":
                j.CreateAxisAttr("Z")
                lim = 90.0 if kind == "Revolute" else (slide or .04)
                j.CreateLowerLimitAttr(-lim), j.CreateUpperLimitAttr(lim)
                drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular" if kind == "Revolute" else "linear")
                drive.CreateMaxForceAttr(20.0 if name != "j2" else float("inf"))
        if anchor:
            UsdPhysics.FixedJoint.Define(s, "/arm/root_joint").CreateBody1Rel().SetTargets(["/arm/base"])
            UsdPhysics.ArticulationRootAPI.Apply(s.GetPrimAtPath("/arm"))
        s.GetRootLayer().Save()
        return path

    def camera(path):
        path.parent.mkdir(parents=True, exist_ok=True)
        s = Usd.Stage.CreateNew(str(path))
        UsdGeom.SetStageUpAxis(s, "Z")
        UsdGeom.SetStageMetersPerUnit(s, 1.0)
        s.SetDefaultPrim(UsdGeom.Xform.Define(s, "/cam").GetPrim())
        c = UsdGeom.Cube.Define(s, "/cam/body")
        c.CreateSizeAttr(1.0)
        c.AddScaleOp().Set(Gf.Vec3f(.09, .02, .03))
        UsdGeom.Camera.Define(s, "/cam/lens").AddRotateXYZOp().Set(Gf.Vec3f(90, 0, 0))  # looks along +y
        s.GetRootLayer().Save()

    # inspection: degrees become radians, the hand is part of the gripper, an endless effort limit is replaced and reported
    info = inspect_usd(arm(work / "a" / "arm.usd"))
    j = {x["name"]: x for x in info["joints"]}
    assert abs(j["j1"]["upper"] - math.pi / 2) < 1e-6 and abs(j["jf1"]["upper"] - .04) < 1e-6, j
    assert (info["end_effector"], info["gripper_links"], info["replace_mount"]) == ("hand", ["hand"], "flange"), info
    assert j["j2"]["effort"] == 20.0 and any("'j2'" in w for w in info["warnings"]), info["warnings"]
    for bad, text in ((dict(up="Y"), "Z up"), (dict(slide=100.0), "mobile bases")):
        try:
            inspect_usd(arm(work / text.replace(" ", "") / "arm.usd", **bad))
        except UrdfError as exc:
            assert text in str(exc), exc
        else:
            raise AssertionError(f"accepted a robot with {bad}")

    # the whole build, gripper replaced: camera back on the flange, lens along +z, robot file untouched
    source = arm(work / "up" / "u1" / "robot" / "arm" / "arm.usd", anchor=False)
    camera(work / "up" / "u1" / "camera" / "cam.usd")
    before = hashlib.md5(source.read_bytes()).hexdigest()
    B._register = lambda prepared, report: None
    kw = dict(upload_id="u1", key="tarm", display_name="t", mount_link="hand", camera_usd="camera/cam.usd", upload_root=work / "up", custom_dir=work / "out")
    assert B.inspect_upload("u1", root=work / "up")["camera_usd_candidates"] == ["camera/cam.usd"]
    try:
        B.build_robot(replace_gripper=True, auto_place=False, **kw)
    except B.BuildError as exc:
        assert "inside the arm" in str(exc), exc
    else:
        raise AssertionError("built a camera inside the arm")
    r = B.build_robot(replace_gripper=True, **kw)
    p = r["placement"]
    assert r["usd_joint_count"] == 2 and p["link"] == "flange" and p["face"] == "+z", r
    assert abs(p["back_gap_mm"]) < .1 and p["off_centre_mm"] < .1 and p["lens_off_axis_deg"] < .1, p
    s = Usd.Stage.Open(r["usd_path"])
    names = {q.GetName() for q in s.Traverse()}
    assert not names & {"hand", "f1", "f2", "jh", "jf1"} and {"cam_camera_mount", "base_anchor"} <= names, names
    roots = [q for q in s.Traverse() if q.HasAPI(UsdPhysics.ArticulationRootAPI)]
    assert len(roots) == 1, roots
    # the camera link stands where its joint puts it, or the physics would snap it away at the first step
    cache, fix = UsdGeom.XformCache(), UsdPhysics.Joint(next(q for q in s.Traverse() if q.GetName() == "cam_mount_joint"))
    at = cache.GetLocalToWorldTransform(s.GetPrimAtPath("/arm/flange")).Transform(Gf.Vec3d(fix.GetLocalPos0Attr().Get()))
    assert (at - cache.GetLocalToWorldTransform(s.GetPrimAtPath("/arm/cam_camera_mount")).ExtractTranslation()).GetLength() < 1e-6
    near = UsdGeom.Camera(next(q for q in s.Traverse() if q.IsA(UsdGeom.Camera))).GetClippingRangeAttr().Get()[0]
    assert abs(near - .01) < 1e-6 and any("near limit" in w for w in r["warnings"]), (near, r["warnings"])  # was USD's default, 1 m
    # gripper kept: every joint stays and the camera is on the hand
    r = B.build_robot(replace_gripper=False, **kw)
    assert r["usd_joint_count"] == 4 and r["placement"]["link"] == "hand", r["placement"]
    assert hashlib.md5(source.read_bytes()).hexdigest() == before
    print("USD ROBOT OK")


if __name__ == "__main__":
    inside() if "inside" in sys.argv else (test_usd_robot_in_the_container(), print("ok"))
