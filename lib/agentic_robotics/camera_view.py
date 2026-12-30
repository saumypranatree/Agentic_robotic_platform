"""Look through a robot's camera in the simulation viewport.

Three cases, one function (`view_path`):
  * the camera USD carries real camera prims (OAK, Orbbec, the built-in reBot camera): look through one of those;
  * the camera is a device URDF (geometry only, e.g. a RealSense body): a camera prim is created on it, looking
    outward from the mount, along the tool axis the device was placed on (see placement.py). The build turns the
    device's lens side that way when it can be read from its lens parts (`lens_axes`); intrinsics are generic;
  * no camera at all: nothing to view.

Only `pick_camera` is pure (tested without Isaac Sim); the rest needs pxr / omni.kit and
imports them lazily.
"""
from __future__ import annotations

import re

CAMERA_PREFIX = "cam_"  # the prefix the build gives a merged camera device's links
VIEW_NAME = "view_camera"
PREFERRED = (re.compile(r"rgb|colou?r", re.I), re.compile(r"left|main", re.I))  # in this order
DEFAULT_VIEW = "/OmniverseKit_Persp"
FOCAL_MM, APERTURE_MM = 15.2, 20.955  # about a 69 degree horizontal view (RealSense D4xx RGB)
AXES = "xyz"


def pick_camera(paths: list[str]) -> str | None:
    """Which of several camera prims to look through: an RGB/colour one, else left/main, else the first by path
    (only the prim's own name is read, not its parents')."""
    if not paths:
        return None
    ordered = sorted(paths)
    for wanted in PREFERRED:
        hit = next((p for p in ordered if wanted.search(p.rsplit("/", 1)[-1])), None)
        if hit:
            return hit
    return ordered[0]


LENS_PART = re.compile(r"lens|pupil|glass", re.I)


def lens_axes(stage, device, frame) -> dict | None:
    """Where a camera device looks and which way is up, as directions in the `frame` prim's axes.

    From its own camera prim when it has one (a USD camera looks along -Z, +Y up), else from the side of the body its
    lens parts (mesh or material named lens/pupil/glass) sit on. None when neither tells: the caller must not guess."""
    from pxr import Gf, Usd, UsdGeom, UsdShade

    from .placement import lens_from_parts, up_from_shape

    cache = UsdGeom.XformCache()
    to_frame = cache.GetLocalToWorldTransform(frame).GetInverse()
    prims = list(Usd.PrimRange(device, Usd.TraverseInstanceProxies()))
    chosen = pick_camera([str(p.GetPath()) for p in prims if p.IsA(UsdGeom.Camera) and p.GetName() != VIEW_NAME])
    if chosen:
        m = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(chosen)) * to_frame
        return {"lens": list(m.TransformDir(Gf.Vec3d(0, 0, -1)).GetNormalized()),
                "up": list(m.TransformDir(Gf.Vec3d(0, 1, 0)).GetNormalized()), "source": f"camera prim {chosen.rsplit('/', 1)[-1]}"}
    boxes = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    body, lens = Gf.Range3d(), Gf.Range3d()
    for p in prims:
        if not p.IsA(UsdGeom.Mesh):
            continue
        r = boxes.ComputeRelativeBound(p, device).ComputeAlignedRange()
        body.UnionWith(r)
        material = UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0]
        if LENS_PART.search(p.GetName()) or LENS_PART.search(p.GetParent().GetName()) or (
                material and LENS_PART.search(material.GetPrim().GetName())):
            lens.UnionWith(r)
    if lens.IsEmpty():
        return None
    as_box = lambda r: (tuple(r.GetMin()), tuple(r.GetMax()))  # noqa: E731
    look = lens_from_parts(as_box(body), as_box(lens))
    if look is None:
        return None
    m = cache.GetLocalToWorldTransform(device) * to_frame
    turn = lambda v: list(m.TransformDir(Gf.Vec3d(*v)).GetNormalized())  # noqa: E731
    return {"lens": turn(look), "up": turn(up_from_shape(as_box(body), look)), "source": "lens parts of the model"}


def tool_face(stage, link, bare: bool = False) -> tuple[tuple[int, int], tuple] | None:
    """((axis index, sign), a point on the rotation axis = the flange centre) of the face of `link` a tool bolts onto, in the link's own axes: square to the arm's last
    rotation axis, on the side away from the link before it. None when the joints do not tell (no rotation above the
    link, or its axis is not along one of the link's axes). Fixed joints in between are walked through."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    from .physics_check import _own_range
    from .placement import side_away_from

    above, bodies, on_axis = {}, set(), None
    for p in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            bodies.add(str(p.GetPath()))
        if p.IsA(UsdPhysics.Joint):
            for t in UsdPhysics.Joint(p).GetBody1Rel().GetTargets():
                above.setdefault(str(t), p)

    def box(body):
        r = _own_range(body, bodies, UsdGeom, Usd, Gf, link)
        return None if r is None else (tuple(r.GetMin()), tuple(r.GetMax()))

    cache, body, seen, axis, before = UsdGeom.XformCache(), link, set(), None, []
    while str(body.GetPath()) in above and str(body.GetPath()) not in seen:
        seen.add(str(body.GetPath()))
        joint = above[str(body.GetPath())]
        parents = UsdPhysics.Joint(joint).GetBody0Rel().GetTargets()
        if not parents:
            break
        if axis is None and joint.IsA(UsdPhysics.RevoluteJoint):
            unit = Gf.Vec3d(*[float(a == UsdPhysics.RevoluteJoint(joint).GetAxisAttr().Get()) for a in "XYZ"])
            local = Gf.Rotation(Gf.Quatd(UsdPhysics.Joint(joint).GetLocalRot1Attr().Get())).TransformDir(unit)
            to_link = cache.GetLocalToWorldTransform(body) * cache.GetLocalToWorldTransform(link).GetInverse()
            v = to_link.TransformDir(local).GetNormalized()
            on_axis = tuple(to_link.Transform(Gf.Vec3d(UsdPhysics.Joint(joint).GetLocalPos1Attr().Get())))
            axis = max(range(3), key=lambda i: abs(v[i]))
            if abs(v[axis]) < 0.99:
                return None
        elif axis is None and not joint.IsA(UsdPhysics.FixedJoint):
            return None
        body = stage.GetPrimAtPath(parents[0])
        before.append(body)
        if axis is not None:
            break
    own = box(link)
    if own is None and bare and on_axis:  # a link whose shape was taken off: judge by where its joint is
        own = (on_axis, on_axis)
    if axis is None or own is None:
        return None
    for parent in before:
        parent_box = box(parent)
        sign = side_away_from(own, parent_box, axis) if parent_box else None
        if sign:
            return (axis, sign), on_axis
    return None


def _robot_prims(stage, robot_prim_path):
    from pxr import Usd

    root = stage.GetPrimAtPath(robot_prim_path)
    return [] if not root.IsValid() else list(Usd.PrimRange(root, Usd.TraverseInstanceProxies()))


def info(stage, robot_prim_path: str) -> dict:
    """What cameras does this robot have? {"has_camera", "camera_prims": [...], "device_links": [...]}"""
    from pxr import UsdGeom, UsdPhysics

    prims = _robot_prims(stage, robot_prim_path)
    cams = [str(p.GetPath()) for p in prims if p.IsA(UsdGeom.Camera) and p.GetName() != VIEW_NAME]
    links = [str(p.GetPath()) for p in prims
             if p.GetName().startswith(CAMERA_PREFIX) and p.HasAPI(UsdPhysics.RigidBodyAPI)]
    return {"has_camera": bool(cams or links), "camera_prims": cams, "device_links": links}


def _create_view_camera(stage, device_path: str, body_paths: set) -> tuple[str, list[str]]:
    """A camera prim on the device, looking outward from the link it is mounted on."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    from .physics_check import _own_range
    from .placement import outward_face

    device = stage.GetPrimAtPath(device_path)
    box = _own_range(device, body_paths, UsdGeom, Usd, Gf, device)
    if box is None:
        raise ValueError(f"{device_path} has no geometry to put a camera on")
    joint = next((p for p in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies())
                  if p.IsA(UsdPhysics.Joint) and [str(t) for t in UsdPhysics.Joint(p).GetBody1Rel().GetTargets()] == [device_path]), None)
    mount = stage.GetPrimAtPath(str(UsdPhysics.Joint(joint).GetBody0Rel().GetTargets()[0])) if joint else None
    notes, direction = [], None
    if mount is not None:
        link_box = _own_range(mount, body_paths, UsdGeom, Usd, Gf, mount)
        tool = tool_face(stage, mount)
        face = tool[0] if tool else outward_face(((*link_box.GetMin(),), (*link_box.GetMax(),))) if link_box is not None else None
        if face:
            axis, sign = face
            v = Gf.Vec3d(0, 0, 0)
            v[axis] = float(sign)
            xc = UsdGeom.XformCache()
            direction = xc.GetLocalToWorldTransform(device).GetInverse().TransformDir(xc.GetLocalToWorldTransform(mount).TransformDir(v))
            direction.Normalize()
            notes.append(f"looking outward from {mount.GetName()} along its {'+' if sign > 0 else '-'}{'xyz'[axis]} axis (the tool axis)")
    if direction is None:
        direction = Gf.Vec3d(1, 0, 0)  # ROS body convention (REP-103): x forward
        notes.append("the mount link has no clear outward side: looking along the device's +x axis (ROS convention)")
    f = direction
    least = min(range(3), key=lambda i: abs(f[i]))  # the device axis least aligned with f makes the "up" reference
    ref = Gf.Vec3d(0, 0, 0)
    ref[least] = 1.0
    back = -f
    lens = lens_axes(stage, device, device)
    if lens and abs(sum(a * b for a, b in zip(lens["up"], f))) < 0.5:
        ref = Gf.Vec3d(*lens["up"])  # the up the build levelled the device by
    right = Gf.Cross(ref, back).GetNormalized()
    up = Gf.Cross(back, right)
    rot = Gf.Matrix3d(right[0], right[1], right[2], up[0], up[1], up[2], back[0], back[1], back[2])
    centre = Gf.Vec3d(*[(box.GetMin()[i] + box.GetMax()[i]) / 2 for i in range(3)])
    half = sum(abs(f[i]) * (box.GetMax()[i] - box.GetMin()[i]) / 2 for i in range(3))
    path = f"{device_path}/{VIEW_NAME}"
    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateFocalLengthAttr(FOCAL_MM)
    cam.CreateHorizontalApertureAttr(APERTURE_MM)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.005, 100.0))
    m = Gf.Matrix4d(1.0)
    m.SetRotateOnly(rot)
    m.SetTranslateOnly(centre + f * (half + 0.001))  # just in front of the device's outer side
    xf = UsdGeom.Xformable(cam)
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(m)
    notes.append("this device is geometry only (no camera in its model): the view is an outward 'eye in hand' view, "
                 "with generic intrinsics; the build report says whether the lens side was found (placement.lens_from)")
    return path, notes


def view_path(stage, robot_prim_path: str, camera: str | None = None) -> dict:
    """The camera prim to look through (created when the robot only has a geometry-only camera device)."""
    from pxr import Usd, UsdPhysics

    found = info(stage, robot_prim_path)
    if camera:
        if camera not in found["camera_prims"]:
            return {"error": f"{camera!r} is not a camera of this robot; cameras: {found['camera_prims']}"}
        return {"camera": camera, "created": False, "notes": [], "available": found["camera_prims"]}
    chosen = pick_camera(found["camera_prims"])
    if chosen:
        return {"camera": chosen, "created": False, "notes": [], "available": found["camera_prims"]}
    if not found["device_links"]:
        return {"error": "this robot has no camera attached"}
    body_paths = {str(p.GetPath()) for p in _robot_prims(stage, robot_prim_path) if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    existing = stage.GetPrimAtPath(f"{found['device_links'][0]}/{VIEW_NAME}")
    if existing.IsValid():
        return {"camera": str(existing.GetPath()), "created": False, "notes": [], "available": []}
    path, notes = _create_view_camera(stage, found["device_links"][0], body_paths)
    return {"camera": path, "created": True, "notes": notes, "available": []}


def pose(stage, camera_path: str) -> dict:
    """World position of a camera prim and the world direction it looks (a USD camera looks down its -Z axis)."""
    from pxr import Gf, UsdGeom

    m = UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(camera_path))
    look = m.TransformDir(Gf.Vec3d(0, 0, -1)).GetNormalized()
    return {"position_m": [round(x, 4) for x in m.ExtractTranslation()], "looks_along": [round(x, 3) for x in look]}


def show(camera_path: str) -> str:
    """Make the streamed viewport look through this camera prim, with Isaac Sim's own helper
    (isaacsim.core.utils.viewports.set_active_viewport_camera), and return the camera the viewport now uses.

    That helper only logs a warning when the viewport extension is missing, so the result is read back."""
    from isaacsim.core.utils.viewports import set_active_viewport_camera
    from omni.kit.viewport.utility import get_active_viewport_camera_string

    set_active_viewport_camera(camera_path)
    active = get_active_viewport_camera_string()
    if active != camera_path:
        raise RuntimeError(f"asked the viewport to use {camera_path} but it uses {active!r}")
    return active


def reset_view() -> str:
    return show(DEFAULT_VIEW)


def _world(stage, path):
    from pxr import UsdGeom

    return UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(path))


def mount_frame(stage, camera_path: str) -> str | None:
    """The robot link the camera is fixed to: the first rigid body above the camera prim; when that body is the
    camera device's own link (a merged camera URDF), the body on the other end of the joint that holds it."""
    from pxr import Usd, UsdPhysics

    prim = stage.GetPrimAtPath(camera_path)
    body = prim
    while body.IsValid() and not body.HasAPI(UsdPhysics.RigidBodyAPI):
        body = body.GetParent()
    if not body.IsValid():
        body = None
    if body is None:
        return None
    if not body.GetName().startswith(CAMERA_PREFIX):
        return str(body.GetPath())
    for p in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
        if p.IsA(UsdPhysics.Joint):
            j = UsdPhysics.Joint(p)
            b0, b1 = j.GetBody0Rel().GetTargets(), j.GetBody1Rel().GetTargets()
            if b0 and b1 and b1[0] == body.GetPath():
                return str(b0[0])
    return str(body.GetPath())


def relative_pose(stage, link_path: str, camera_path: str) -> tuple[list[float], list[float]]:
    """T_link_camera = inverse(T_world_link) * T_world_camera, as (xyz in m, rotation matrix rows flattened)."""
    rel = _world(stage, camera_path) * _world(stage, link_path).GetInverse()
    rel = rel.RemoveScaleShear()  # a camera asset may carry a units scale; the rotation must be a pure one to compare
    return list(rel.ExtractTranslation()), [v for row in rel.ExtractRotationMatrix() for v in row]


def pose_error(a: tuple, b: tuple) -> dict:
    """Position difference in mm and rotation difference in degrees between two relative poses."""
    import math

    pos = math.sqrt(sum((x - y) ** 2 for x, y in zip(a[0], b[0]))) * 1000.0
    ra = [a[1][i * 3:(i + 1) * 3] for i in range(3)]
    rb = [b[1][i * 3:(i + 1) * 3] for i in range(3)]
    trace = sum(ra[k][j] * rb[k][j] for k in range(3) for j in range(3))
    ang = math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0))))
    return {"position_mm": round(pos, 3), "orientation_deg": round(ang, 3)}


def capture(camera_path: str, out_path: str, resolution=(640, 480), steps: int = 12) -> dict:
    """Render one RGB frame from the camera prim and save it as a PNG (needs the running sim)."""
    import numpy as np
    from isaacsim.core.api import SimulationContext
    from isaacsim.sensors.camera import Camera
    from PIL import Image

    cam = Camera(prim_path=camera_path, resolution=resolution)
    cam.initialize()
    sim = SimulationContext.instance()
    frame = None
    for _ in range(steps):  # the first frames of a new render product are empty
        sim.step(render=True)
        frame = cam.get_rgba()
    if frame is None or getattr(frame, "size", 0) == 0:
        return {"ok": False, "error": "the camera returned no frame"}
    img = np.asarray(frame)
    if img.dtype != np.uint8:
        img = np.clip(img * (255.0 if img.max() <= 1.0 else 1.0), 0, 255).astype(np.uint8)
    Image.fromarray(img[..., :3]).save(out_path)
    return {"ok": True, "path": out_path, "shape": list(img.shape), "std": round(float(img[..., :3].std()), 2),
            "nonblank": bool(img[..., :3].std() > 1.0)}


def capture_external(stage, target_path: str, out_path: str, offset=(0.45, -0.45, 0.3), resolution=(800, 600)) -> dict:
    """A picture of the robot from outside: a temporary camera `offset` metres (world frame) away from the
    prim `target_path`, looking at it. Shows how the camera sits on the arm (needs the running sim)."""
    from pxr import Gf, UsdGeom

    target = _world(stage, target_path).ExtractTranslation()
    eye = target + Gf.Vec3d(*offset)
    cam = UsdGeom.Camera.Define(stage, "/World/eval_view_camera")
    xf = UsdGeom.Xformable(cam)
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse())
    cam.GetFocalLengthAttr().Set(18.0)
    cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.02, 20.0))
    return capture(str(cam.GetPath()), out_path, resolution=resolution)
