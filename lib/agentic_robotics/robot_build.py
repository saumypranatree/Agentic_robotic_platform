"""Build a registered, simulation-ready robot from an uploaded URDF folder,
optionally with a camera USD fixed to the end effector.

Two layers so most of it is testable without Isaac Sim:
  prepare_variant()    pure Python: copy sources, edit the URDF with the
                       attach-device-to-robot skill's script, build the RobotSpec.
  import_and_attach()  needs Isaac Sim: URDF -> USD, reference the camera USD
                       onto the mount link, verify, register.
Both are deterministic. An agent (or the dashboard button) chooses the inputs;
nothing here asks a model to edit a file.
"""
from __future__ import annotations

import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from . import upload
from .upload import open_permissions
from .placement import add_xyz, place_on_outer_face
from .robot_import import UrdfError, camera_wrapper_urdf, inspect_urdf, spec_from_urdf
from .robot_registry import (
    BUILTIN_KEYS, CUSTOM_DIR, REPO_ROOT, RobotSpec, register_robot, save_custom_robot,
)
from .steplog import step

ATTACH_SCRIPT = REPO_ROOT / "skills" / "attach-device-to-robot" / "scripts" / "attach_device_urdf.py"
CAMERA_PREFIX = "cam_"
CAMERA_LINK = "camera_mount"
_KEY_RE = re.compile(r"^[a-z][a-z0-9_]{1,30}$")
USD_EXT = (".usd", ".usda", ".usdc", ".usdz")
CAMERA_DIR = "camera"  # uploads of the camera (a USD file, or a URDF folder) go under this folder


class BuildError(ValueError):
    """The robot cannot be built; the message says what to change."""


def find_files(upload_id: str, ext: tuple, root: Path = upload.UPLOAD_ROOT) -> list[str]:
    return [f for f in upload.list_files(upload_id, root) if f.lower().endswith(ext)]


def inspect_upload(upload_id: str, urdf: str | None = None, root: Path = upload.UPLOAD_ROOT) -> dict:
    """What the dashboard shows after an upload: the URDF's links and joints,
    the detected end effector, and any camera USD files that came with it."""
    try:
        # Camera files are uploaded under camera/; only the rest can be the robot.
        all_urdfs = find_files(upload_id, (".urdf",), root)
        urdfs = [f for f in all_urdfs if not f.startswith(CAMERA_DIR + "/")]
    except upload.UploadError as exc:
        raise BuildError(str(exc)) from None
    if not urdfs:
        raise BuildError("no .urdf file in the upload (xacro must be expanded to .urdf first)")
    if urdf is None:
        if len(urdfs) > 1:
            raise BuildError(f"several URDF files found, say which one: {urdfs}")
        urdf = urdfs[0]
    elif urdf not in urdfs:
        raise BuildError(f"{urdf!r} is not in the upload; found {urdfs}")
    try:
        info = inspect_urdf(upload.upload_dir(upload_id, root) / urdf)
    except UrdfError as exc:
        raise BuildError(str(exc)) from None
    info["urdf"] = urdf
    info["camera_usd_candidates"] = find_files(upload_id, USD_EXT, root)
    info["camera_urdf_candidates"] = [f for f in all_urdfs if f.startswith(CAMERA_DIR + "/")]
    info["suggested_key"] = re.sub(r"[^a-z0-9]+", "_", (info.get("robot") or "robot").lower()).strip("_")[:30] or "robot"
    return info


def _check_mesh_files(urdf_path: Path, robot_root: Path) -> list[str]:
    """Meshes the URDF names but the upload does not contain. package://,
    absolute paths and paths that leave the robot folder cannot be resolved
    from an upload, so they are reported too."""
    problems = []
    root = robot_root.resolve()
    for mesh in ET.parse(urdf_path).getroot().iter("mesh"):
        fn = mesh.get("filename", "")
        if fn.startswith(("package://", "file://")) or fn.startswith("/"):
            problems.append(f"{fn} (use a path relative to the URDF)")
            continue
        target = (urdf_path.parent / fn).resolve()
        if not target.is_relative_to(root):
            problems.append(f"{fn} (leaves the robot folder)")
        elif not target.is_file():
            problems.append(f"{fn} (missing from the upload)")
    return problems


def prepare_variant(
    upload_id: str,
    key: str,
    display_name: str,
    mount_link: str | None = None,
    urdf: str | None = None,
    camera_usd: str | None = None,
    replace_gripper: bool = False,
    xyz: str = "0 0 0",
    rpy: str = "0 0 0",
    upload_root: Path = upload.UPLOAD_ROOT,
    custom_dir: Path = CUSTOM_DIR,
    camera_urdf: str | None = None,
) -> dict:
    """Copy the sources next to the output, edit the URDF, build the RobotSpec.
    Nothing is registered yet."""
    if not _KEY_RE.match(key or ""):
        raise BuildError("robot key must be lowercase letters, digits and _, starting with a letter (2-31 characters)")
    if key in BUILTIN_KEYS:
        raise BuildError(f"'{key}' is a built-in robot; choose another key")
    info = inspect_upload(upload_id, urdf, upload_root)
    urdf = info["urdf"]
    has_camera = bool(camera_usd or camera_urdf)
    if has_camera and not mount_link:
        raise BuildError(f"a camera needs a mount link; links: {info['links']}")
    if mount_link and mount_link not in info["links"]:
        raise BuildError(f"mount link '{mount_link}' is not in the URDF; links: {info['links']}")
    if camera_usd and camera_urdf:
        raise BuildError("give the camera as a USD file or a URDF, not both")
    if replace_gripper and not (camera_usd or camera_urdf):
        raise BuildError("'replace gripper' only applies when a camera is attached")
    if replace_gripper and not info["gripper_links"]:
        raise BuildError("no gripper detected in this URDF, so there is nothing to replace")
    if camera_usd and not camera_usd.lower().endswith(USD_EXT):
        raise BuildError(f"camera file must be one of {USD_EXT}")
    if camera_usd and camera_usd not in info["camera_usd_candidates"]:
        raise BuildError(f"camera file {camera_usd!r} is not in the upload")
    if camera_urdf and camera_urdf not in info["camera_urdf_candidates"]:
        raise BuildError(f"camera URDF {camera_urdf!r} is not in the upload; found {info['camera_urdf_candidates']}")

    base = upload.upload_dir(upload_id, upload_root)
    src_urdf = base / urdf
    parts = Path(urdf).parts
    # The selected robot folder (first path part) holds the URDF and its meshes,
    # which are often sibling folders (urdf/ and meshes/); a bare upload is the root itself.
    robot_root = base / parts[0] if len(parts) > 1 else base
    rel_in_root = Path(*parts[1:]) if len(parts) > 1 else Path(parts[0])
    missing = _check_mesh_files(src_urdf, robot_root)
    if missing:
        raise BuildError("the URDF refers to meshes that cannot be found:\n  " + "\n  ".join(missing[:8])
                         + ("\n  ..." if len(missing) > 8 else ""))

    out = custom_dir / key
    if out.exists():
        shutil.rmtree(out)  # rebuilding the same key replaces it
    src_dir = out / "urdf"
    shutil.copytree(robot_root, src_dir, ignore=shutil.ignore_patterns(*[f"*{e}" for e in USD_EXT]))
    base_urdf = src_dir / rel_in_root
    step(f"Copied {upload_id}/{urdf} and its meshes to {src_dir}")

    variant = base_urdf
    camera_link = None
    if camera_usd:
        cam_dst = out / "camera"
        shutil.copytree((upload.upload_dir(upload_id, upload_root) / camera_usd).parent, cam_dst)
        camera_rel = f"camera/{Path(camera_usd).name}"
        wrapper = camera_wrapper_urdf(out / "camera_wrapper.urdf", CAMERA_LINK)
        variant = base_urdf.with_name(f"{base_urdf.stem}_{key}_cam.urdf")  # same folder: relative mesh paths must still resolve
        cmd = [sys.executable, str(ATTACH_SCRIPT), "--base", str(base_urdf), "--device", str(wrapper),
               "--parent", mount_link, "--xyz", xyz, "--rpy", rpy, "--prefix", CAMERA_PREFIX, "--out", str(variant)]
        if replace_gripper:
            for g in _gripper_roots(info):
                cmd += ["--remove-subtree", g]
        done = subprocess.run(cmd, capture_output=True, text=True)
        if done.returncode != 0:
            raise BuildError("attaching the camera frame failed: " + (done.stderr or done.stdout).strip()[-400:])
        camera_link = CAMERA_PREFIX + CAMERA_LINK
        step(f"Fixed camera frame '{camera_link}' to {mount_link}"
             + (" (gripper removed)" if replace_gripper else ""))
    elif camera_urdf:
        # A device URDF is merged into the robot URDF by the attach skill; its meshes come along as links.
        cam_parts = Path(camera_urdf).parts  # camera/<folder>/.../x.urdf
        cam_root = base / cam_parts[0] / cam_parts[1] if len(cam_parts) > 2 else base / cam_parts[0]
        cam_rel_urdf = Path(*cam_parts[2:]) if len(cam_parts) > 2 else Path(cam_parts[-1])
        missing = _check_mesh_files(base / camera_urdf, cam_root)
        if missing:
            raise BuildError("the camera URDF refers to meshes that cannot be found:\n  " + "\n  ".join(missing[:8]))
        cam_dst = out / "camera"
        shutil.copytree(cam_root, cam_dst)
        variant = base_urdf.with_name(f"{base_urdf.stem}_{key}_cam.urdf")
        cmd = [sys.executable, str(ATTACH_SCRIPT), "--base", str(base_urdf), "--device", str(cam_dst / cam_rel_urdf),
               "--parent", mount_link, "--xyz", xyz, "--rpy", rpy, "--prefix", CAMERA_PREFIX, "--out", str(variant)]
        if replace_gripper:
            for g in _gripper_roots(info):
                cmd += ["--remove-subtree", g]
        done = subprocess.run(cmd, capture_output=True, text=True)
        if done.returncode != 0:
            raise BuildError("attaching the camera URDF failed: " + (done.stderr or done.stdout).strip()[-400:])
        camera_rel = None
        step(f"Merged camera URDF {camera_urdf} onto {mount_link}" + (" (gripper removed)" if replace_gripper else ""))
    else:
        camera_rel = None

    spec, warnings = spec_from_urdf(variant, key, display_name, usd_path=out / f"{key}.usd")
    step(f"Spec from URDF: {spec.num_dof} joints ({', '.join(spec.joint_names)})")
    for w in warnings:
        step(f"Warning: {w}", "info")
    return {"spec": spec, "warnings": warnings, "variant_urdf": str(variant), "camera_link": camera_link,
            "camera_kind": "usd" if camera_usd else "urdf" if camera_urdf else None,
            "camera_rel": camera_rel, "out_dir": str(out), "removed_gripper": replace_gripper}


def _gripper_roots(info: dict) -> list[str]:
    """Top-most gripper links: finger leaves are removed one subtree each."""
    return list(info["gripper_links"])


def import_and_attach(prepared: dict, register: bool = True) -> dict:
    """USD half: needs Isaac Sim (omni.kit and pxr). register=False leaves the robot unregistered (the caller will
    measure it and may import again)."""
    from pxr import Sdf, Usd, UsdGeom, UsdPhysics

    from .onboarding import _import_from_urdf

    spec: RobotSpec = prepared["spec"]
    step("Importing the URDF to USD (slow, one time)")
    usd_path = Path(_import_from_urdf(spec))
    report = {"usd_path": str(usd_path), "camera_attached": False, "warnings": list(prepared["warnings"])}

    stage = Usd.Stage.Open(str(usd_path))
    joints = [p for p in stage.Traverse() if p.IsA(UsdPhysics.RevoluteJoint) or p.IsA(UsdPhysics.PrismaticJoint)]
    report["usd_joint_count"] = len(joints)
    if len(joints) != spec.num_dof:
        raise BuildError(f"USD has {len(joints)} movable joints but the URDF spec has {spec.num_dof}; "
                         "the import changed the robot, so it was not registered")

    _fix_mimic_joints(stage, spec, report)

    if prepared["camera_link"]:
        link = next((p for p in stage.Traverse() if p.GetName() == prepared["camera_link"]), None)
        if link is None:
            raise BuildError(f"the imported USD has no link named '{prepared['camera_link']}' "
                             "(the importer dropped the camera frame)")
        cam_path = Path(prepared["out_dir"]) / prepared["camera_rel"]
        cam_stage = Usd.Stage.Open(str(cam_path))
        cam_default = cam_stage.GetDefaultPrim()
        if not cam_default:
            raise BuildError(f"{cam_path.name} has no default prim; set one in the camera USD")
        # `camera_asset` is a wrapper this code owns (units scale, re-centring); the camera USD is referenced
        # one level below it, so the asset's own transform opinions never clash with ours.
        child = stage.DefinePrim(link.GetPath().AppendChild("camera_asset"), "Xform")
        stage.DefinePrim(child.GetPath().AppendChild("model"), "Xform").GetReferences().AddReference("./" + prepared["camera_rel"])
        # Units: scale the camera asset if its stage is not in the robot's units.
        mpu_robot, mpu_cam = UsdGeom.GetStageMetersPerUnit(stage), UsdGeom.GetStageMetersPerUnit(cam_stage)
        if abs(mpu_robot - mpu_cam) > 1e-9:
            factor = mpu_cam / mpu_robot
            UsdGeom.XformCommonAPI(child).SetScale((factor, factor, factor))
            report["warnings"].append(f"camera USD uses {mpu_cam} m/unit, robot {mpu_robot}: scaled by {factor:g}")
        _centre_if_far_from_origin(stage, link, child, report)
        if UsdGeom.GetStageUpAxis(stage) != UsdGeom.GetStageUpAxis(cam_stage):
            report["warnings"].append("camera USD and robot USD have different up axes: check the camera orientation")
        # The camera is payload, not a robot part: strip physics so it cannot add bodies or roots.
        stripped = 0
        for prim in Usd.PrimRange(child):
            for api in (UsdPhysics.RigidBodyAPI, UsdPhysics.ArticulationRootAPI, UsdPhysics.CollisionAPI):
                if prim.HasAPI(api):
                    prim.RemoveAPI(api)
                    stripped += 1
        _add_box_collider(stage, link, child, report)
        n_cam_prims = sum(1 for _ in Usd.PrimRange(child))
        if n_cam_prims < 2:
            raise BuildError("the camera USD referenced nothing (is its default prim empty?)")
        stage.GetRootLayer().Save()
        report.update(camera_attached=True, camera_prim=str(child.GetPath()), camera_prims=n_cam_prims,
                      physics_stripped=stripped)
        step(f"Camera attached at {child.GetPath()} ({n_cam_prims} prims, {stripped} physics APIs removed)")

    if prepared["camera_kind"] == "urdf":
        merged = [p.GetName() for p in stage.Traverse() if p.GetName().startswith(CAMERA_PREFIX)]
        if not merged:
            raise BuildError("the camera URDF was merged but no camera link survived the USD import")
        report["camera_attached"] = True
        report["camera_prims"] = len(merged)
        report["warnings"].append("camera URDF gives geometry only: no render camera prim was created")
        step(f"Camera URDF links in the USD: {len(merged)}")

    report["robot"] = spec.key
    report["joints"] = list(spec.joint_names)
    if register:
        _register(prepared, report)
    return report


def _register(prepared: dict, report: dict) -> None:
    spec: RobotSpec = prepared["spec"]
    register_robot(spec)
    save_custom_robot(spec)
    open_permissions(Path(prepared["out_dir"]))
    step(f"Registered '{spec.key}' ({spec.display_name})", "ok")


# A camera asset whose geometry sits farther than this from its own origin (in camera sizes) was authored at
# some place in a scene, not at its mounting point: attaching its origin would leave it floating.
FAR_FROM_ORIGIN_SIZES = 3.0


def _fix_mimic_joints(stage, spec: RobotSpec, report: dict) -> None:
    """Make URDF mimic joints the independent driven joints the rest of the platform assumes.

    The importer turns <mimic> into a PhysxMimicJointAPI on the follower, with the wrong axis for a prismatic
    joint, the wrong gearing, limits of +-inf and no drive: the follower slides off to metres and the physics
    diverges (NaN). Here the mimic is removed, the URDF limits are restored and a drive is authored, so both
    gripper fingers are ordinary DOFs with their own slider and limits.
    """
    import math

    from pxr import PhysxSchema, UsdPhysics

    by_name = {j.name: j for j in spec.joints}
    fixed = []
    for prim in stage.Traverse():
        mimics = [a.split(":", 1)[1] for a in prim.GetAppliedSchemas() if a.startswith("PhysxMimicJointAPI:")]
        if not mimics or prim.GetName() not in by_name:
            continue
        joint = by_name[prim.GetName()]
        for instance in mimics:
            prim.RemoveAPI(PhysxSchema.PhysxMimicJointAPI, instance)
        prismatic = prim.IsA(UsdPhysics.PrismaticJoint)
        scale = 1.0 if prismatic else 180.0 / math.pi  # USD revolute limits and drive gains are per degree
        api = UsdPhysics.PrismaticJoint(prim) if prismatic else UsdPhysics.RevoluteJoint(prim)
        api.CreateLowerLimitAttr().Set(joint.lower * scale)
        api.CreateUpperLimitAttr().Set(joint.upper * scale)
        drive = UsdPhysics.DriveAPI.Apply(prim, "linear" if prismatic else "angular")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr().Set(joint.effort * 150.0 / scale)  # same gains as onboarding, in USD units
        drive.CreateDampingAttr().Set(joint.effort * 15.0 / scale)
        fixed.append(joint.name)
    if fixed:
        stage.GetRootLayer().Save()
        report["warnings"].append(
            f"mimic joint(s) {fixed}: the importer's mimic constraint (wrong axis, no limits, no drive) was removed; "
            "they are independent joints with their URDF limits and a drive")
        step(f"Mimic joints made independent: {fixed}")


def _centre_if_far_from_origin(stage, link, child, report: dict) -> None:
    """Move a camera asset so its geometry is centred on the mount frame when its origin is not near it."""
    from pxr import Gf, Usd, UsdGeom

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    box = cache.ComputeRelativeBound(child, link).ComputeAlignedRange()
    if box.IsEmpty():
        raise BuildError("the camera USD has no geometry to place")
    centre, size = (box.GetMin() + box.GetMax()) * 0.5, max(box.GetSize())
    far = far0 = centre.GetLength()
    mpu = UsdGeom.GetStageMetersPerUnit(stage)
    report["camera_size_m"] = round(size * mpu, 4)
    if far > FAR_FROM_ORIGIN_SIZES * size:
        common = UsdGeom.XformCommonAPI(child)
        common.SetTranslate(Gf.Vec3d(-centre[0], -centre[1], -centre[2]))
        report["warnings"].append(
            f"camera geometry was {far * mpu:.2f} m from its own origin (it is {size * mpu * 1000:.0f} mm across): "
            "re-centred on the mount frame; use the offset (xyz) to move it onto the flange")
        again = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
        box = again.ComputeRelativeBound(child, link).ComputeAlignedRange()
        far = ((box.GetMin() + box.GetMax()) * 0.5).GetLength()  # measured again, not assumed
        ops = [(o.GetOpName(), str(o.Get())) for o in UsdGeom.Xformable(child).GetOrderedXformOps()]
        step(f"Camera geometry re-centred on the mount frame (was {far0 * mpu:.2f} m away, now {far * mpu:.3f} m); ops {ops}")
        if far > FAR_FROM_ORIGIN_SIZES * size:
            raise BuildError(f"could not move the camera onto the mount frame (still {far * mpu:.2f} m away)")
    report["camera_offset_m"] = round(far * mpu, 4)


def _add_box_collider(stage, link, child, report: dict) -> None:
    """One invisible box collider around the camera, on the mount link.

    The camera's own meshes lose their physics (payload, not a robot part), which left the mount link with
    geometry and no collider. A box the size of the camera makes it collide like a real object would, and is
    cheaper and more stable than the camera's visual mesh.
    """
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    box = cache.ComputeRelativeBound(child, link).ComputeAlignedRange()
    centre, size = (box.GetMin() + box.GetMax()) * 0.5, box.GetSize()
    cube = UsdGeom.Cube.Define(stage, link.GetPath().AppendChild("camera_collider"))
    cube.CreateSizeAttr(1.0)
    common = UsdGeom.XformCommonAPI(cube)
    common.SetTranslate(Gf.Vec3d(centre[0], centre[1], centre[2]))
    common.SetScale(Gf.Vec3f(size[0], size[1], size[2]))
    cube.CreatePurposeAttr(UsdGeom.Tokens.guide)  # not rendered
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    report["camera_collider"] = "box"
    step(f"Camera collider: box {size[0] * UsdGeom.GetStageMetersPerUnit(stage) * 1000:.0f} x "
         f"{size[1] * UsdGeom.GetStageMetersPerUnit(stage) * 1000:.0f} x {size[2] * UsdGeom.GetStageMetersPerUnit(stage) * 1000:.0f} mm")


def _measure_mount(usd_path) -> tuple | None:
    """(mount link box, camera box), both in the mount link's frame, from the imported USD; None when the mount
    link has no geometry of its own (a bare tool frame, where the origin already is the right place)."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    from .physics_check import _own_range

    stage = Usd.Stage.Open(str(usd_path))
    prims = list(Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()))
    paths = {str(p.GetPath()) for p in prims if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    joint = next((p for p in prims if p.GetName() == f"{CAMERA_PREFIX}mount_joint" and p.IsA(UsdPhysics.Joint)), None)
    if joint is None:
        raise BuildError("cannot place the camera: the imported USD has no camera mount joint")
    j = UsdPhysics.Joint(joint)
    b0, b1 = j.GetBody0Rel().GetTargets(), j.GetBody1Rel().GetTargets()
    if not (b0 and b1):
        raise BuildError("cannot place the camera: its mount joint is not between two links")
    parent, camera = stage.GetPrimAtPath(b0[0]), stage.GetPrimAtPath(b1[0])
    link_box = _own_range(parent, paths, UsdGeom, Usd, Gf, parent)
    cam_box = _own_range(camera, paths, UsdGeom, Usd, Gf, parent)
    if cam_box is None:
        raise BuildError("cannot place the camera: it has no geometry to measure")
    if link_box is None:
        return None
    as_tuple = lambda r: (tuple(r.GetMin()), tuple(r.GetMax()))  # noqa: E731
    return as_tuple(link_box), as_tuple(cam_box)


def _set_mount_xyz(variant_urdf: str, xyz: str) -> None:
    """Move the camera by rewriting the origin of its mount joint in the merged URDF."""
    tree = ET.parse(variant_urdf)
    joint = next((j for j in tree.getroot().iter("joint") if j.get("name") == f"{CAMERA_PREFIX}mount_joint"), None)
    origin = joint.find("origin") if joint is not None else None
    if origin is None:
        raise BuildError("cannot place the camera: the merged URDF has no camera mount joint origin")
    origin.set("xyz", xyz)
    tree.write(variant_urdf)


def build_robot(auto_place: bool = True, **kwargs) -> dict:
    """prepare_variant + import_and_attach. Raises BuildError with a message the
    dashboard can show; any other exception is a bug.

    auto_place: put the camera flush on the outer face of the mount link (measured from the geometry; see
    placement.py) instead of at the link's origin, which is usually buried inside the arm. `xyz` is then an
    extra offset from that spot. With auto_place=False, xyz is the offset from the link origin as before."""
    has_camera = bool(kwargs.get("camera_usd") or kwargs.get("camera_urdf"))
    user_xyz = kwargs.get("xyz", "0 0 0")
    auto = auto_place and has_camera
    if auto:
        kwargs["xyz"] = "0 0 0"  # first import at the link origin, only to measure
    prepared = prepare_variant(**kwargs)
    report = import_and_attach(prepared, register=not auto)
    report["variant_urdf"] = prepared["variant_urdf"]
    report["removed_gripper"] = prepared["removed_gripper"]
    if not auto:
        return report

    measured = _measure_mount(report["usd_path"])
    found = place_on_outer_face(*measured) if measured else None
    delta = found["delta"] if found else [0.0, 0.0, 0.0]
    final_xyz = add_xyz(user_xyz, delta)
    if final_xyz.split() != ["0", "0", "0"]:
        step(f"Camera placement: {(found['face'] + ' face of ' + str(kwargs.get('mount_link'))) if found else 'user offset only'}; "
             f"mount joint xyz {final_xyz}")
        _set_mount_xyz(prepared["variant_urdf"], final_xyz)
        warnings = report["warnings"]
        report = import_and_attach(prepared, register=False)  # the URDF changed, so the USD is rebuilt
        report["variant_urdf"], report["removed_gripper"] = prepared["variant_urdf"], prepared["removed_gripper"]
        report["warnings"] = warnings
    if found is None:
        report["warnings"].append("camera not auto-placed: the mount link has no geometry, or it is centred on its origin, "
                                  "so there is no clear outer face; it is at the link origin plus your offset")
    report["placement"] = {"mode": "auto" if found else "origin", "face": found["face"] if found else None,
                           "mount_xyz": final_xyz, "auto_delta_m": delta}
    _register(prepared, report)
    return report
