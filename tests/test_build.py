"""prepare_variant / inspect_upload on real third-party files (no Isaac Sim)."""
import io
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "lib"))
from agentic_robotics import robot_build as B, upload as U  # noqa: E402

PIPER = REPO / "urdf" / "agilex-piper-urdf" / "agilex-piper"
CAMERA = Path("/home/saumy/pranatree_work/oak_camera/oak_d_pro_w.usd")


def make_upload(root, uid="t1", with_camera=True, drop_mesh=None):
    for f in PIPER.rglob("*"):
        if f.is_file() and f.suffix.lower() in U.ALLOWED_EXT and f.name != drop_mesh:
            data = f.read_bytes()
            U.save_stream(uid, f"robot/agilex-piper/{f.relative_to(PIPER)}", io.BytesIO(data), len(data), root=root)
    if with_camera:
        data = CAMERA.read_bytes()
        U.save_stream(uid, "camera/oak/oak_d_pro_w.usd", io.BytesIO(data), len(data), root=root)


def fails(fn, needle):
    try:
        fn()
    except B.BuildError as e:
        assert needle in str(e), f"wanted {needle!r} in {e}"
        return
    raise AssertionError(f"expected BuildError containing {needle!r}")


def links_of(urdf):
    return {l.get("name") for l in ET.parse(urdf).getroot().findall("link")}


def end_effector_detection_tests():
    """A 6/7-axis arm with no gripper ends at its last link; two prismatic fingers are a gripper."""
    from agentic_robotics.robot_import import inspect_urdf
    cases = {"universal-robots-ur10e": ("wrist_3_link", []), "kuka-iiwa-14": ("link7", []),
             "agilex-piper": ("link6", ["link7", "link8"])}
    for folder, (tip, gripper) in cases.items():
        found = list((REPO / "urdf").glob(f"**/{folder}/*.urdf"))
        if not found:
            print(f"SKIPPED end-effector check for {folder}: no URDF under urdf/")
            continue
        info = inspect_urdf(found[0])
        assert info["end_effector"] == tip and info["gripper_links"] == gripper, (folder, info["end_effector"], info["gripper_links"])
    print("ok end effector detection")


def camera_urdf_tests():
    """A camera given as a device URDF folder (RealSense D435i) is merged by the attach skill."""
    rs = next(REPO.glob("urdf/realsense-d435i-urdf/*/realsense-d435i.urdf"), None) if (REPO / "urdf").is_dir() else None
    if rs is None:
        print("SKIPPED camera-URDF tests: no RealSense URDF under urdf/")
        return
    ur, cd = Path(tempfile.mkdtemp()), Path(tempfile.mkdtemp())
    for base, prefix in ((PIPER, "robot/agilex-piper"), (rs.parent, "camera/realsense-d435i")):
        for f in base.rglob("*"):
            if f.is_file() and f.suffix.lower() in U.ALLOWED_EXT:
                data = f.read_bytes()
                U.save_stream("t2", f"{prefix}/{f.relative_to(base)}", io.BytesIO(data), len(data), root=ur)
    info = B.inspect_upload("t2", root=ur)
    # the camera's URDF must not be taken for the robot, and is listed as a camera
    assert info["urdf"] == "robot/agilex-piper/agilex-piper.urdf", info["urdf"]
    assert info["camera_urdf_candidates"] == ["camera/realsense-d435i/realsense-d435i.urdf"], info
    kw = dict(upload_id="t2", key="piper_rs", display_name="Piper + RealSense", mount_link="link6",
              camera_urdf=info["camera_urdf_candidates"][0], xyz="0 0 0.05", upload_root=ur, custom_dir=cd)
    p = B.prepare_variant(**kw)
    assert p["camera_kind"] == "urdf" and p["spec"].num_dof == 8, p["camera_kind"]
    assert "cam_d435i" in links_of(p["variant_urdf"]), links_of(p["variant_urdf"])
    p2 = B.prepare_variant(**{**kw, "key": "piper_rs2", "replace_gripper": True})
    assert p2["spec"].num_dof == 6 and not ({"link7", "link8"} & links_of(p2["variant_urdf"]))
    fails(lambda: B.prepare_variant(**{**kw, "camera_urdf": "camera/none.urdf"}), "not in the upload")
    # no camera: the mount link is not needed, and a camera without one is refused
    plain = {k: v for k, v in kw.items() if k not in ("mount_link", "camera_urdf", "xyz")}
    p3 = B.prepare_variant(**{**plain, "key": "piper_plain"})
    assert p3["camera_kind"] is None and p3["spec"].num_dof == 8, p3["camera_kind"]
    fails(lambda: B.prepare_variant(**{k: v for k, v in kw.items() if k != "mount_link"}), "needs a mount link")
    fails(lambda: B.prepare_variant(**{**kw, "camera_usd": "camera/x.usd"}), "not both")
    shutil.rmtree(ur); shutil.rmtree(cd)


def main():
    if not PIPER.is_dir() or not CAMERA.is_file():
        print(f"SKIPPED: needs {PIPER} and {CAMERA} on this machine")
        return
    ur, cd = Path(tempfile.mkdtemp()), Path(tempfile.mkdtemp())
    make_upload(ur)
    info = B.inspect_upload("t1", root=ur)
    assert info["urdf"] == "robot/agilex-piper/agilex-piper.urdf", info["urdf"]
    assert info["end_effector"] == "link6" and info["gripper_links"] == ["link7", "link8"], info
    assert info["camera_usd_candidates"] == ["camera/oak/oak_d_pro_w.usd"]
    assert info["suggested_key"] == "piper_description"

    kw = dict(upload_id="t1", key="piper_cam", display_name="Piper with camera", mount_link="link6",
              camera_usd="camera/oak/oak_d_pro_w.usd", xyz="0 0 0.05", upload_root=ur, custom_dir=cd)
    # keep the gripper
    p = B.prepare_variant(**kw)
    assert p["spec"].num_dof == 8 and p["camera_link"] == "cam_camera_mount"
    assert "cam_camera_mount" in links_of(p["variant_urdf"]) and {"link7", "link8"} <= links_of(p["variant_urdf"])
    assert (cd / "piper_cam" / "camera" / "oak_d_pro_w.usd").is_file()
    orig = ET.parse(PIPER / "agilex-piper.urdf").getroot()
    base_copy = ET.parse(Path(p["variant_urdf"]).with_name("agilex-piper.urdf")).getroot()
    assert ET.tostring(orig) == ET.tostring(base_copy), "base URDF copy was modified"
    # the variant sits next to the meshes it names, so every mesh path still resolves
    v = Path(p["variant_urdf"])
    for m in ET.parse(v).getroot().iter("mesh"):
        assert (v.parent / m.get("filename")).is_file(), f"unresolved mesh in variant: {m.get('filename')}"
    # replace the gripper
    p = B.prepare_variant(**{**kw, "replace_gripper": True})
    assert p["spec"].num_dof == 6 and p["spec"].joint_names == tuple(f"joint{i}" for i in range(1, 7))
    assert not ({"link7", "link8"} & links_of(p["variant_urdf"])), "gripper links still present"
    assert "cam_camera_mount" in links_of(p["variant_urdf"])
    # joints keep base->tip order and the spec's units
    assert all(j.unit == "rad" for j in p["spec"].joints)

    # refusals
    fails(lambda: B.prepare_variant(**{**kw, "key": "so101"}), "built-in")
    fails(lambda: B.prepare_variant(**{**kw, "key": "Bad Key"}), "lowercase")
    fails(lambda: B.prepare_variant(**{**kw, "mount_link": "nope"}), "not in the URDF")
    fails(lambda: B.prepare_variant(**{**kw, "camera_usd": None, "replace_gripper": True}), "only applies when a camera")
    fails(lambda: B.prepare_variant(**{**kw, "camera_usd": "camera/other.usd"}), "not in the upload")
    fails(lambda: B.inspect_upload("nope", root=ur), "no upload")
    ur2 = Path(tempfile.mkdtemp()); make_upload(ur2, drop_mesh="link1.stl")
    fails(lambda: B.prepare_variant(**{**kw, "upload_root": ur2}), "link1.stl")
    # package:// meshes cannot be resolved from an upload
    ur3 = Path(tempfile.mkdtemp()); make_upload(ur3)
    f = ur3 / "t1" / "robot" / "agilex-piper" / "agilex-piper.urdf"
    f.write_text(f.read_text().replace("meshes/link1.stl", "package://x/meshes/link1.stl"))
    fails(lambda: B.prepare_variant(**{**kw, "upload_root": ur3}), "package://")
    # xacro and bad XML
    ur4 = Path(tempfile.mkdtemp())
    U.save_stream("t1", "r/a.urdf", io.BytesIO(b"<robot xmlns:xacro='x'><xacro:macro/></robot>"), 45, root=ur4)
    fails(lambda: B.inspect_upload("t1", root=ur4), "xacro")
    shutil.rmtree(ur); shutil.rmtree(cd)
    end_effector_detection_tests()
    camera_urdf_tests()
    print("build tests passed")


if __name__ == "__main__":
    main()
