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

import math
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from . import upload
from .upload import open_permissions
from .physics_check import mesh_range
from .placement import add_xyz, mount_pose, outward_face, place_on_outer_face, seated_box
from .robot_import import UrdfError, camera_wrapper_urdf, inspect_urdf, solid_link, spec_from_info, spec_from_urdf, without_links
from .robot_registry import (
    BUILTIN_KEYS, CUSTOM_DIR, REPO_ROOT, RobotSpec, register_robot, save_custom_robot,
)
from .steplog import step

ATTACH_SCRIPT = REPO_ROOT / "skills" / "attach-device-to-robot" / "scripts" / "attach_device_urdf.py"
CAMERA_PREFIX = "cam_"
CAMERA_LINK = "camera_mount"
_KEY_RE = re.compile(r"^[a-z][a-z0-9_]{1,30}$")
CAMERA_DENSITY = 1000.0  # kg/m3: a guess for a plastic-and-electronics body, used only when no camera mass is given
MAX_CAMERA_MASS_KG = 5.0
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
    robot_usds = [] if urdfs else [f for f in find_files(upload_id, USD_EXT, root) if not f.startswith(CAMERA_DIR + "/")]
    if not urdfs and not robot_usds:
        raise BuildError("no .urdf or USD file of a robot in the upload (xacro must be expanded to .urdf first)")
    base = upload.upload_dir(upload_id, root)
    if robot_usds:  # only a USD: the robot is the file no other file of the upload pulls in
        from .usd_robot import top_files
        robots = robot_usds if urdf else top_files(base, robot_usds)
    else:
        robots = urdfs
    if urdf is None:
        if len(robots) != 1:
            raise BuildError(f"several {'USD' if robot_usds else 'URDF'} files found, say which one: {robots}")
        urdf = robots[0]
    elif urdf not in robots:
        raise BuildError(f"{urdf!r} is not in the upload; found {robots}")
    try:
        if robot_usds:
            from .usd_robot import inspect_usd
            info = inspect_usd(base / urdf)
        else:
            info = inspect_urdf(base / urdf)
    except UrdfError as exc:
        raise BuildError(str(exc)) from None
    info["urdf"] = urdf  # the robot's own file, URDF or USD
    info["robot_kind"] = "usd" if robot_usds else "urdf"
    info["camera_usd_candidates"] = [f for f in find_files(upload_id, USD_EXT, root) if f not in robot_usds]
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
    camera_mass_kg: float | None = None,
    solid_mount: bool = False,
) -> dict:
    """Copy the sources next to the output, add the camera frame, build the RobotSpec. Nothing is registered yet.
    A robot URDF is edited here; a robot USD is composed later, by usd_robot.compose.
    solid_mount: when the mount link is a bare frame, use the link with a shape it is fixed to (the placement needs a
    face to bolt onto)."""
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
        raise BuildError(f"mount link '{mount_link}' is not in the robot; links: {info['links']}")
    if camera_usd and camera_urdf:
        raise BuildError("give the camera as a USD file or a URDF, not both")
    if camera_mass_kg is not None:
        if not camera_usd:
            raise BuildError("a camera mass only applies to a camera USD; a camera URDF carries its own mass")
        if not 0 < float(camera_mass_kg) <= MAX_CAMERA_MASS_KG:
            raise BuildError(f"camera mass must be above 0 and at most {MAX_CAMERA_MASS_KG} kg, not {camera_mass_kg!r}")
    if replace_gripper and not (camera_usd or camera_urdf):
        raise BuildError("'replace gripper' only applies when a camera is attached")
    no_gripper = replace_gripper and not info["gripper_links"]
    removed = without_links(info, info["gripper_links"])["removed_links"] if replace_gripper else []
    if mount_link in removed:
        if not info["replace_mount"]:
            raise BuildError(f"mount link '{mount_link}' is part of the gripper being replaced; choose the link it is attached to")
        step(f"Mounting on '{info['replace_mount']}': '{mount_link}' belongs to the gripper being replaced")
        mount_link = info["replace_mount"]
    if has_camera and solid_mount:
        solid = solid_link(mount_link, {j["child"]: (j["name"], j["parent"]) for j in info["joints"]},
                           {j["name"]: j for j in info["joints"]}, set(info["links_with_geometry"]))
        if solid != mount_link:
            step(f"Mounting on '{solid}': '{mount_link}' is a bare frame fixed to it")
            mount_link = solid
    if no_gripper:
        replace_gripper = False  # nothing to remove: the camera still goes on the mount link
    stripped = mount_link if replace_gripper and mount_link == info["jaw_link"] else None
    jaw_note = (f"the fixed jaw is part of the shape of '{stripped}': that link keeps its joint and mass, its shape is "
                "hidden and the camera sits on the joint")
    if camera_usd and not camera_usd.lower().endswith(USD_EXT):
        raise BuildError(f"camera file must be one of {USD_EXT}")
    if camera_usd and camera_usd not in info["camera_usd_candidates"]:
        raise BuildError(f"camera file {camera_usd!r} is not in the upload")
    if camera_urdf and camera_urdf not in info["camera_urdf_candidates"]:
        raise BuildError(f"camera URDF {camera_urdf!r} is not in the upload; found {info['camera_urdf_candidates']}")

    base = upload.upload_dir(upload_id, upload_root)
    out = custom_dir / key
    if info["robot_kind"] == "usd":
        if camera_urdf:
            raise BuildError("a robot given as USD needs its camera as USD too: there is no URDF to merge a camera URDF into")
        kept = without_links(info, info["gripper_links"] if replace_gripper else [])
        spec, warnings = spec_from_info(kept, key, display_name, usd_path=out / f"{key}.usd")
        if out.exists():
            shutil.rmtree(out)  # rebuilding the same key replaces it
        parts = Path(urdf).parts
        shutil.copytree(base / parts[0] if len(parts) > 1 else base, out / "robot", ignore=shutil.ignore_patterns(CAMERA_DIR))
        step(f"Copied {upload_id}/{urdf} and the files it uses to {out / 'robot'}")
        if camera_usd:
            shutil.copytree((base / camera_usd).parent, out / "camera")
        step(f"Spec from USD: {spec.num_dof} joints ({', '.join(spec.joint_names)})")
        if no_gripper:
            warnings.append(f"replace gripper was asked for but no gripper was detected: nothing removed, the camera is on {mount_link}")
        if stripped:
            warnings.append(jaw_note)
        for w in warnings:
            step(f"Warning: {w}", "info")
        return {"stripped_link": stripped, "spec": spec, "warnings": warnings, "variant_urdf": None, "camera_link": CAMERA_PREFIX + CAMERA_LINK if camera_usd else None,
                "robot_usd": "robot/" + (Path(*parts[1:]) if len(parts) > 1 else Path(urdf)).as_posix(), "root_link": info["root_link"],
                "removed_links": kept.get("removed_links", []), "mount_xyz": xyz, "mount_rpy": rpy,
                "camera_kind": "usd" if camera_usd else None, "camera_rel": f"camera/{Path(camera_usd).name}" if camera_usd else None,
                "out_dir": str(out), "removed_gripper": replace_gripper, "mount_link": mount_link, "camera_mass_kg": camera_mass_kg}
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

    if stripped:
        tree = ET.parse(variant)
        link = next(e for e in tree.getroot().findall("link") if e.get("name") == stripped)
        for shape in link.findall("visual") + link.findall("collision"):
            link.remove(shape)
        tree.write(variant)
    spec, warnings = spec_from_urdf(variant, key, display_name, usd_path=out / f"{key}.usd")
    step(f"Spec from URDF: {spec.num_dof} joints ({', '.join(spec.joint_names)})")
    if no_gripper:
        warnings.append(f"replace gripper was asked for but no gripper was detected: nothing removed, the camera is on {mount_link}")
    if stripped:
        warnings.append(jaw_note)
    for w in warnings:
        step(f"Warning: {w}", "info")
    return {"stripped_link": stripped, "spec": spec, "warnings": warnings, "variant_urdf": str(variant), "camera_link": camera_link,
            "camera_kind": "usd" if camera_usd else "urdf" if camera_urdf else None,
            "camera_rel": camera_rel, "out_dir": str(out), "removed_gripper": replace_gripper,
            "mount_link": mount_link, "camera_mass_kg": camera_mass_kg}


def box_mass_inertia(size_m, mass_kg=None) -> tuple:
    """(mass, (ixx, iyy, izz), estimated) of a solid box with the camera's size in metres. A given mass is used as
    it is; without one the mass is the box volume times CAMERA_DENSITY and is reported as estimated."""
    x, y, z = size_m
    estimated = mass_kg is None
    mass = x * y * z * CAMERA_DENSITY if estimated else float(mass_kg)
    return mass, (mass / 12 * (y * y + z * z), mass / 12 * (x * x + z * z), mass / 12 * (x * x + y * y)), estimated


def _gripper_roots(info: dict) -> list[str]:
    """Top-most gripper links: finger leaves are removed one subtree each."""
    return list(info["gripper_links"])


def import_and_attach(prepared: dict, register: bool = True) -> dict:
    """USD half: needs Isaac Sim (omni.kit and pxr). register=False leaves the robot unregistered (the caller will
    measure it and may import again)."""
    from pxr import Sdf, Usd, UsdGeom, UsdPhysics

    from .onboarding import _import_from_urdf

    spec: RobotSpec = prepared["spec"]
    if prepared.get("robot_usd"):
        from .usd_robot import compose
        usd_path = compose(prepared, f"{CAMERA_PREFIX}mount_joint")
    else:
        step("Importing the URDF to USD (slow, one time)")
        usd_path = Path(_import_from_urdf(spec))
    report = {"usd_path": str(usd_path), "camera_attached": False, "warnings": list(prepared["warnings"])}

    stage = Usd.Stage.Open(str(usd_path))
    joints = [p for p in stage.Traverse() if p.IsA(UsdPhysics.RevoluteJoint) or p.IsA(UsdPhysics.PrismaticJoint)]
    report["usd_joint_count"] = len(joints)
    if len(joints) != spec.num_dof:
        raise BuildError(f"USD has {len(joints)} movable joints but the robot's spec has {spec.num_dof}; "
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
        _let_camera_see_close(child, mpu_robot, report)
        # The camera is payload, not a robot part: strip physics so it cannot add bodies or roots.
        stripped = 0
        for prim in Usd.PrimRange(child):
            for api in (UsdPhysics.RigidBodyAPI, UsdPhysics.ArticulationRootAPI, UsdPhysics.CollisionAPI):
                if prim.HasAPI(api):
                    prim.RemoveAPI(api)
                    stripped += 1
        _add_box_collider(stage, link, child, report, prepared.get("camera_mass_kg"), prepared.get("mount_link"))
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
MAX_NEAR_M, NEAR_M = 0.05, 0.01  # a near limit above the first is replaced by the second
FAR_FROM_ORIGIN_SIZES = 3.0


def _fix_mimic_joints(stage, spec: RobotSpec, report: dict) -> None:
    """Make URDF mimic joints the independent driven joints the rest of the platform assumes.

    The importer turns <mimic> into a PhysxMimicJointAPI on the follower, with the wrong axis for a prismatic
    joint, the wrong gearing, limits of +-inf and no drive: the follower slides off to metres and the physics
    diverges (NaN). Here the mimic is removed, the URDF limits are restored and a drive is authored, so both
    gripper fingers are ordinary DOFs with their own slider and limits.
    """
    import math

    from pxr import UsdPhysics

    by_name = {j.name: j for j in spec.joints}
    fixed = []
    for prim in stage.Traverse():
        mimics = [a.split(":", 1)[1] for a in prim.GetAppliedSchemas() if a.startswith("PhysxMimicJointAPI:")]
        if not mimics or prim.GetName() not in by_name:
            continue
        from pxr import PhysxSchema  # only the running app has it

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


def _let_camera_see_close(child, metres_per_unit: float, report: dict) -> None:
    """USD's default near limit is 1 unit (1 m): a camera on a wrist would not see the table it works on."""
    from pxr import Gf, Usd, UsdGeom

    changed = []
    for prim in Usd.PrimRange(child):
        if prim.IsA(UsdGeom.Camera):
            attr = UsdGeom.Camera(prim).GetClippingRangeAttr()
            near, far = attr.Get()
            if near * metres_per_unit > MAX_NEAR_M:
                attr.Set(Gf.Vec2f(NEAR_M / metres_per_unit, far))
                changed.append(f"{prim.GetName()} ({near * metres_per_unit:g} m)")
    if changed:
        report["warnings"].append(f"the camera could not see anything close to it: near limit of {', '.join(changed)} set to {NEAR_M:g} m")


def _centre_if_far_from_origin(stage, link, child, report: dict) -> None:
    """Move a camera asset so its geometry is centred on the mount frame when its origin is not near it."""
    from pxr import Gf, UsdGeom

    box = mesh_range(child, link)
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
        box = mesh_range(child, link)
        far = ((box.GetMin() + box.GetMax()) * 0.5).GetLength()  # measured again, not assumed
        ops = [(o.GetOpName(), str(o.Get())) for o in UsdGeom.Xformable(child).GetOrderedXformOps()]
        step(f"Camera geometry re-centred on the mount frame (was {far0 * mpu:.2f} m away, now {far * mpu:.3f} m); ops {ops}")
        if far > FAR_FROM_ORIGIN_SIZES * size:
            raise BuildError(f"could not move the camera onto the mount frame (still {far * mpu:.2f} m away)")
    report["camera_offset_m"] = round(far * mpu, 4)


def _add_box_collider(stage, link, child, report: dict, mass_kg=None, mount_link=None) -> None:
    """The camera's physics: an invisible box collider, a mass with a solid-box inertia, and no collision with the
    link it is bolted to.

    The camera's own meshes lose their physics (payload, not a robot part), which left the camera frame with
    geometry and no collider and a placeholder mass of 0.0001 kg. A box the size of the camera makes it collide
    like a real object would, and is cheaper and more stable than the camera's visual mesh. A mass that was not
    given is estimated from the box volume and labelled so in the report.
    """
    from pxr import Gf, UsdGeom, UsdPhysics

    box = mesh_range(child, link)
    centre, size = (box.GetMin() + box.GetMax()) * 0.5, box.GetSize()
    mpu = UsdGeom.GetStageMetersPerUnit(stage)
    cube = UsdGeom.Cube.Define(stage, link.GetPath().AppendChild("camera_collider"))
    cube.CreateSizeAttr(1.0)
    common = UsdGeom.XformCommonAPI(cube)
    common.SetTranslate(Gf.Vec3d(centre[0], centre[1], centre[2]))
    common.SetScale(Gf.Vec3f(size[0], size[1], size[2]))
    cube.CreatePurposeAttr(UsdGeom.Tokens.guide)  # not rendered
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    report["camera_collider"] = "box"
    step(f"Camera collider: box {size[0] * mpu * 1000:.0f} x {size[1] * mpu * 1000:.0f} x {size[2] * mpu * 1000:.0f} mm")

    mass, inertia, estimated = box_mass_inertia((size[0] * mpu, size[1] * mpu, size[2] * mpu), mass_kg)
    api = UsdPhysics.MassAPI.Apply(link)
    api.CreateMassAttr(mass)
    api.CreateCenterOfMassAttr(Gf.Vec3f(centre[0], centre[1], centre[2]))
    api.CreateDiagonalInertiaAttr(Gf.Vec3f(*(i / (mpu * mpu) for i in inertia)))
    api.CreatePrincipalAxesAttr(Gf.Quatf(1, 0, 0, 0))
    report["camera_mass"] = {"kg": round(mass, 4), "source": "estimated from the box volume" if estimated else "given",
                             "inertia": "solid box"}
    step(f"Camera mass {mass * 1000:.0f} g ({'estimated from the box volume at ' + format(CAMERA_DENSITY, 'g') + ' kg/m3' if estimated else 'given'})")

    if estimated and mass > 1.0:
        report["warnings"].append(f"the estimated camera mass is {mass:.1f} kg, which is heavy for a camera: give camera_mass_kg from its datasheet")
    mount = next((p for p in stage.Traverse() if p.GetName() == mount_link and p.HasAPI(UsdPhysics.RigidBodyAPI)), None) if mount_link else None
    if mount is not None:
        UsdPhysics.FilteredPairsAPI.Apply(link).CreateFilteredPairsRel().AddTarget(mount.GetPath())
        report["camera_ignores"] = mount_link
        step(f"Camera does not collide with its mount link '{mount_link}'")
    else:
        report["warnings"].append(f"could not find the mount link '{mount_link}' as a body: the camera is not set to ignore it")


MIN_FACE_RADIUS_M = 0.045  # how far from the flange axis a surface still counts as the face


def _measure_mount(usd_path, stripped: bool = False) -> dict | None:
    """The mount link's box, the camera's box, its lens direction (None if unknown) and world up, all in the mount
    link's frame, from the imported USD; None when the mount link has no geometry of its own (a bare tool frame,
    where the origin already is the right place)."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    from .camera_view import lens_axes, tool_face
    from .physics_check import _gprim_boxes, _own_range, surface_reach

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
    if link_box is None and not stripped:
        return None
    as_tuple = lambda r: (tuple(r.GetMin()), tuple(r.GetMax()))  # noqa: E731
    tool = tool_face(stage, parent, bare=stripped)
    if stripped:
        if tool is None:
            return None
        link_box = Gf.Range3d(Gf.Vec3d(*tool[1]), Gf.Vec3d(*tool[1]))  # no shape left: the face is the joint itself
    link_box, cam_box = as_tuple(link_box), as_tuple(cam_box)
    lens = lens_axes(stage, camera, parent)
    if lens:
        parts = [as_tuple(r) for _, r in _gprim_boxes(camera, paths, UsdGeom, Usd, Gf, parent)]
        cam_box = seated_box(cam_box, parts, lens["lens"])
    if tool and not stripped:
        (axis, sign), centre = tool
        radius = max(MIN_FACE_RADIUS_M, max(cam_box[1][i] - cam_box[0][i] for i in range(3) if i != axis) / 2)
        reach = surface_reach(parent, paths, parent, axis, sign, centre, radius)
        if reach is not None:
            lo, hi = list(link_box[0]), list(link_box[1])
            (hi if sign > 0 else lo)[axis] = reach
            link_box = tuple(lo), tuple(hi)
    world_up = UsdGeom.XformCache().GetLocalToWorldTransform(parent).GetInverse().TransformDir(Gf.Vec3d(0, 0, 1))
    return {"link_box": link_box, "cam_box": cam_box, "lens": lens,
            "world_up": list(world_up.GetNormalized()), "face": tool[0] if tool else outward_face(link_box),
            "flange_centre": tool[1] if tool else None}


def _mount_errors(measured: dict, face: str) -> dict:
    """How far the finished camera is from the intent: the gap between its back and the link's face, and the angle
    between its lens and that face's outward direction. Measured on the final USD, not on the plan."""
    axis, sign = "xyz".index(face[1]), 1 if face[0] == "+" else -1
    link, cam, lens = measured["link_box"], measured["cam_box"], measured["lens"]
    gap = (cam[0][axis] - link[1][axis]) if sign > 0 else (link[0][axis] - cam[1][axis])
    angle = math.degrees(math.acos(max(-1.0, min(1.0, sign * lens["lens"][axis])))) if lens else None
    middle = measured["flange_centre"]
    off = None if middle is None else math.hypot(*[(cam[0][i] + cam[1][i]) / 2 - middle[i] for i in range(3) if i != axis])
    return {"off_centre_mm": None if off is None else round(off * 1000, 2), "back_gap_mm": round(gap * 1000, 2), "lens_off_axis_deg": None if angle is None else round(angle, 2)}


def _set_mount_origin(prepared: dict, xyz: str, rpy: str) -> None:
    """Move and turn the camera: the origin of its mount joint, in the merged URDF or for the next USD composition."""
    if prepared.get("robot_usd"):
        prepared.update(mount_xyz=xyz, mount_rpy=rpy)
        return
    variant_urdf = prepared["variant_urdf"]
    tree = ET.parse(variant_urdf)
    joint = next((j for j in tree.getroot().iter("joint") if j.get("name") == f"{CAMERA_PREFIX}mount_joint"), None)
    origin = joint.find("origin") if joint is not None else None
    if origin is None:
        raise BuildError("cannot place the camera: the merged URDF has no camera mount joint origin")
    origin.set("xyz", xyz)
    origin.set("rpy", rpy)
    tree.write(variant_urdf)


def build_robot(auto_place: bool = True, **kwargs) -> dict:
    """prepare_variant + import_and_attach. Raises BuildError with a message the
    dashboard can show; any other exception is a bug.

    auto_place: bolt the camera's back onto the outer face of the mount link with its lens looking away from the link
    (measured from the geometry; see placement.py) instead of leaving it at the link's origin, which is usually buried
    inside the arm. `xyz` is then an extra offset from that spot; a non-zero `rpy` is used as given instead of the
    automatic turn. With auto_place=False, xyz and rpy are from the link origin."""
    has_camera = bool(kwargs.get("camera_usd") or kwargs.get("camera_urdf"))
    user_xyz, rpy = kwargs.get("xyz", "0 0 0"), kwargs.get("rpy", "0 0 0")
    own_rpy = any(float(v) for v in rpy.split())
    auto = auto_place and has_camera
    if auto:
        kwargs["xyz"] = "0 0 0"  # first import at the link origin, only to measure
    offsets = f"{kwargs.get('xyz') or ''} {kwargs.get('rpy') or ''}".split()
    if not auto and kwargs.get("camera_usd") and not any(float(v) for v in offsets):
        raise BuildError("automatic placement is off and no offset is given: the camera would sit at the mount link's "
                         "origin, inside the arm. Tick 'Place it flush' (auto_place) or give an offset")
    prepared = prepare_variant(solid_mount=auto, **kwargs)
    report = import_and_attach(prepared, register=not auto)
    report["variant_urdf"] = prepared["variant_urdf"]
    report["removed_gripper"] = prepared["removed_gripper"]
    if not auto:
        return report

    measured = _measure_mount(report["usd_path"], bool(prepared["stripped_link"]))
    lens = measured["lens"] if measured else None
    if measured and lens and not own_rpy:
        found = mount_pose(measured["link_box"], measured["cam_box"], lens["lens"], lens["up"], measured["world_up"], measured["face"], measured["flange_centre"])
        if found:
            rpy = " ".join(f"{v:g}" for v in found["rpy"])
    else:
        found = place_on_outer_face(measured["link_box"], measured["cam_box"], measured["face"], measured["flange_centre"]) if measured else None
    delta = found["delta"] if found else [0.0, 0.0, 0.0]
    final_xyz = add_xyz(user_xyz, delta)
    report["placement"] = {"link": prepared["mount_link"], "mode": "auto" if found else "origin", "face": found["face"] if found else None,
                           "mount_xyz": final_xyz, "mount_rpy": rpy, "auto_delta_m": delta,
                           "lens_from": "your rpy" if own_rpy else lens["source"] if lens else None}
    if found is None:
        report["warnings"].append("camera not auto-placed: the mount link has no geometry, or it is centred on its origin, "
                                  "so there is no clear outer face; it is at the link origin plus your offset")
    elif not lens and not own_rpy:
        report["warnings"].append("camera not turned: its model has no camera prim and no lens parts, so the way it looks is "
                                  "unknown; give rpy so the lens faces away from the arm")
    if any(float(v) for v in f"{final_xyz} {rpy}".split()):
        step(f"Camera placement: {('back on the ' + found['face'] + ' face of ' + str(prepared['mount_link'])) if found else 'user offset only'}; "
             f"mount joint xyz {final_xyz} rpy {rpy}")
        _set_mount_origin(prepared, final_xyz, rpy)
        kept = report
        report = import_and_attach(prepared, register=False)  # the mount changed, so the USD is rebuilt
        report.update(variant_urdf=kept["variant_urdf"], removed_gripper=kept["removed_gripper"],
                      warnings=kept["warnings"], placement=kept["placement"])
        if found:
            errors = _mount_errors(_measure_mount(report["usd_path"], bool(prepared["stripped_link"])), found["face"])
            report["placement"].update(errors)
            step(f"Camera mount check: back is {errors['back_gap_mm']} mm from the face, lens is {errors['lens_off_axis_deg']} deg off its axis")
            if not own_rpy and (errors["lens_off_axis_deg"] or 0) > 1.0:
                report["warnings"].append(f"the lens is {errors['lens_off_axis_deg']} deg off the mount axis")
    _register(prepared, report)
    return report
