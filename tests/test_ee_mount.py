"""robot-ee-sensor-mount: gripper stripping on a made-up arm (host), overlay authoring (in the sim container if it runs).
python3 tests/test_ee_mount.py"""
import json
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
SCRIPTS = REPO / "skills" / "robot-ee-sensor-mount" / "scripts"
CONTAINER = "agentic_robotics-isaac-sim-1"

URDF = """<robot name="t"><link name="base"/><link name="l1"/><link name="flange"/><link name="gripper_base"/>
<link name="finger_l"/><link name="finger_r"/>
<joint name="j1" type="revolute"><parent link="base"/><child link="l1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
<joint name="j2" type="revolute"><parent link="l1"/><child link="flange"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
<joint name="jg" type="fixed"><parent link="flange"/><child link="gripper_base"/></joint>
<joint name="jfl" type="prismatic"><parent link="gripper_base"/><child link="finger_l"/><limit lower="0" upper="1" effort="1" velocity="1"/></joint>
<joint name="jfr" type="prismatic"><parent link="gripper_base"/><child link="finger_r"/><limit lower="0" upper="1" effort="1" velocity="1"/></joint>
</robot>"""


def test_strip_removes_everything_below_the_kept_link():
    d = Path(tempfile.mkdtemp())
    (d / "t.urdf").write_text(URDF)
    run = subprocess.run([sys.executable, str(SCRIPTS / "strip_gripper_urdf.py"), "strip", str(d / "t.urdf"), "--keep-link", "flange",
                          "--output", str(d / "arm.urdf")], capture_output=True, text=True)
    assert run.returncode == 0, run.stderr
    text = (d / "arm.urdf").read_text()
    assert 'name="flange"' in text and 'name="j2"' in text
    for gone in ("gripper_base", "finger_l", "finger_r", '"jg"', '"jfl"', '"jfr"'):
        assert gone not in text, gone


def test_strip_unknown_link_fails_without_writing():
    d = Path(tempfile.mkdtemp())
    (d / "t.urdf").write_text(URDF)
    run = subprocess.run([sys.executable, str(SCRIPTS / "strip_gripper_urdf.py"), "strip", str(d / "t.urdf"), "--keep-link", "nope",
                          "--output", str(d / "arm.urdf")], capture_output=True, text=True)
    assert run.returncode != 0 and not (d / "arm.urdf").exists()


def _container_up():
    out = subprocess.run(["docker", "ps", "--format", "{{.Names}}"], capture_output=True, text=True)
    return CONTAINER in out.stdout.split()


def test_overlay_loads_and_has_no_nested_bodies():
    """Needs the sim container (pxr lives there). Makes a one-link robot and a sensor with root transform ops."""
    if not _container_up():
        print("SKIPPED overlay test: sim container is not running")
        return
    work = REPO / "runs" / "ee_mount_test" / "unit"
    work.mkdir(parents=True, exist_ok=True)
    gen = work / "make_inputs.py"
    gen.write_text('''
from pxr import Usd, UsdGeom, UsdPhysics, Gf
import sys
out = sys.argv[1]
s = Usd.Stage.CreateNew(out + "/arm.usd"); UsdGeom.SetStageUpAxis(s, "Z"); UsdGeom.SetStageMetersPerUnit(s, 1.0)
r = UsdGeom.Xform.Define(s, "/arm"); s.SetDefaultPrim(r.GetPrim())
UsdGeom.Xform.Define(s, "/arm/link6"); UsdPhysics.RigidBodyAPI.Apply(s.GetPrimAtPath("/arm/link6"))
s.Save()
c = Usd.Stage.CreateNew(out + "/cam.usd"); UsdGeom.SetStageMetersPerUnit(c, 1.0)
root = UsdGeom.Xform.Define(c, "/cam"); c.SetDefaultPrim(root.GetPrim())
root.AddTranslateOp().Set(Gf.Vec3d(1, 2, 3)); root.AddScaleOp().Set(Gf.Vec3f(1, 1, 1))  # ops the script must not collide with
UsdGeom.Cube.Define(c, "/cam/body").CreateSizeAttr(0.04)
UsdPhysics.RigidBodyAPI.Apply(c.GetPrimAtPath("/cam/body"))  # a body inside the sensor: must be stripped
c.Save()
''')
    cwd = "/workspace/agentic_robotics/runs/ee_mount_test/unit"
    run_usd = "/workspace/agentic_robotics/skills/robot-ee-sensor-mount/scripts/run_usd.sh"
    sk = "/workspace/agentic_robotics/skills/robot-ee-sensor-mount/scripts"
    def dx(*a):
        return subprocess.run(["docker", "exec", CONTAINER, run_usd, *a], capture_output=True, text=True)
    r = dx(f"{cwd}/make_inputs.py", cwd)
    assert r.returncode == 0, r.stderr[-500:]
    for mode in ("passive", "collider"):
        r = dx(f"{sk}/attach_sensor_usd.py", "--robot-usd", f"{cwd}/arm.usd", "--sensor-usd", f"{cwd}/cam.usd", "--mount-link", "link6",
               "--attachment-mode", mode, "--output", f"{cwd}/out_{mode}.usda")
        assert r.returncode == 0, r.stderr[-500:]
        info = json.loads(r.stdout[r.stdout.index("{"):])
        assert info["ee_prim_path"] == "/arm/link6" and info["alignment_source"] == "bbox_rear_flush"
        assert (info["collider_box_m"] is not None) == (mode == "collider")
        v = dx(f"{sk}/validate_mount.py", "--usd", f"{cwd}/out_{mode}.usda")
        assert v.returncode == 0, v.stdout  # no nested rigid body, one articulation root at most
        head = (work / f"out_{mode}.usda").read_text()[:300]
        assert 'defaultPrim = "arm"' in head and "metersPerUnit" in head and "upAxis" in head


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
    print("ok")
