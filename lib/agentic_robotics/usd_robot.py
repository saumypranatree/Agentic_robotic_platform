"""A robot that comes as a USD file instead of a URDF: the same inspection report as robot_import.inspect_urdf, and
the final USD (gripper switched off, camera frame bolted on) composed over an untouched copy of the robot's file.
Needs pxr, no running app."""
from __future__ import annotations

import math
from pathlib import Path

from .robot_import import UrdfError, analyse
from .steplog import step

JOINT_TYPES = {"PhysicsRevoluteJoint": "revolute", "PhysicsPrismaticJoint": "prismatic", "PhysicsFixedJoint": "fixed"}
MAX_TRAVEL_M = 10.0  # a "joint" that slides further is a mobile base driving over the floor
MAX_REAL_EFFORT = 1e5  # N*m; files use 3.4e38 and the like for "no limit"
MAX_REAL_VELOCITY = 50.0  # rad/s or m/s
GRAVITY = 9.81


def top_files(base: Path, files: list[str]) -> list[str]:
    """The USD files that no other one of them pulls in."""
    from pxr import UsdUtils

    used = set()
    for f in files:
        layers, assets, _ = UsdUtils.ComputeAllDependencies(str(base / f))
        me = (base / f).resolve()
        used |= {Path(p).resolve() for p in [x.realPath for x in layers if x.realPath] + [str(a) for a in assets]} - {me}
    return [f for f in files if (base / f).resolve() not in used]


def _open(path):
    from pxr import Tf, Usd, UsdGeom

    try:
        stage = Usd.Stage.Open(str(path))
    except Tf.ErrorException as exc:
        raise UrdfError(f"{Path(path).name} cannot be opened as USD: {exc}") from None
    if not stage.GetDefaultPrim():
        raise UrdfError(f"{Path(path).name} has no default prim; set it to the robot's root prim")
    if abs(UsdGeom.GetStageMetersPerUnit(stage) - 1.0) > 1e-6 or UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
        raise UrdfError(f"{Path(path).name} is in {UsdGeom.GetStageMetersPerUnit(stage)} m/unit with "
                        f"{UsdGeom.GetStageUpAxis(stage)} up; a robot USD must be in metres with Z up")
    return stage


def _bodies_and_joints(stage):
    """({name: prim} of the links, [(joint prim, parent link or None, child link or None)]), under the default prim."""
    from pxr import Usd, UsdPhysics

    bodies, joints = {}, []
    for p in Usd.PrimRange(stage.GetDefaultPrim()):
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            if p.GetName() in bodies:
                raise UrdfError(f"two links are both called '{p.GetName()}': link names must be unique")
            bodies[p.GetName()] = p
    paths = {p.GetPath(): n for n, p in bodies.items()}
    for p in Usd.PrimRange(stage.GetDefaultPrim()):
        if p.IsA(UsdPhysics.Joint):
            j = UsdPhysics.Joint(p)
            ends = [next((paths[t] for t in rel.GetTargets() if t in paths), None) for rel in (j.GetBody0Rel(), j.GetBody1Rel())]
            joints.append((p, *ends))
    return bodies, joints


def inspect_usd(path) -> dict:
    """The same report as robot_import.inspect_urdf, from the physics in a robot USD."""
    from pxr import Usd, UsdGeom, UsdPhysics, UsdUtils

    path = Path(path)
    stage = _open(path)
    bodies, found = _bodies_and_joints(stage)
    if not bodies:
        raise UrdfError(f"{path.name} has no rigid bodies: it is a model without physics, not a robot that can move")
    notes, joints, assumed = [], {}, {}
    paths = {p.GetPath() for p in bodies.values()}
    masses = [UsdPhysics.MassAPI(p).GetMassAttr().Get() or 0.0 for p in bodies.values()]

    for prim, parent, child in found:
        name = prim.GetName()
        if parent is None or child is None:
            if prim.GetTypeName() in ("PhysicsRevoluteJoint", "PhysicsPrismaticJoint"):
                raise UrdfError(f"joint '{name}' is not between two links of the robot")
            continue  # anchors the base to the world, or an empty slot for a tool
        if UsdPhysics.Joint(prim).GetExcludeFromArticulationAttr().Get():
            raise UrdfError(f"joint '{name}' closes a loop (excluded from the articulation): closed loops are not supported")
        kind = JOINT_TYPES.get(prim.GetTypeName())
        if kind is None:
            raise UrdfError(f"joint '{name}' is a {prim.GetTypeName()}: only revolute, prismatic and fixed joints are supported")
        if name in joints:
            raise UrdfError(f"two joints are both called '{name}': joint names must be unique")
        joint = dict(name=name, type=kind, parent=parent, child=child, lower=None, upper=None, effort=None, velocity=None, mimic=None)
        if kind != "fixed":
            turn = kind == "revolute"
            to_si = math.pi / 180.0 if turn else 1.0  # USD angles are in degrees
            get = lambda attr: prim.GetAttribute(attr).Get() if prim.HasAttribute(attr) else None  # noqa: E731
            lower, upper = get("physics:lowerLimit"), get("physics:upperLimit")
            if lower is None or upper is None or not (math.isfinite(lower) and math.isfinite(upper)):
                if not turn:
                    raise UrdfError(f"sliding joint '{name}' has no limits")
                joint["type"] = "continuous"
            else:
                joint.update(lower=lower * to_si, upper=upper * to_si)
                if not turn and upper - lower > MAX_TRAVEL_M:
                    raise UrdfError(f"joint '{name}' slides {upper - lower:.0f} m: mobile bases are not supported yet, only fixed-base arms")
            effort = get(f"drive:{'angular' if turn else 'linear'}:physics:maxForce")
            velocity = get("physxJoint:maxJointVelocity")
            if effort and 0 < effort <= MAX_REAL_EFFORT:
                joint["effort"] = effort
            if velocity and 0 < velocity * to_si <= MAX_REAL_VELOCITY:
                joint["velocity"] = velocity * to_si
            for api in prim.GetAppliedSchemas():
                if api.startswith("PhysxMimicJointAPI"):
                    target = prim.GetRelationship(f"physxMimicJoint:{api.split(':', 1)[1]}:referenceJoint").GetTargets()
                    joint["mimic"] = target[0].name if target else "?"
        joints[name] = joint

    for joint in joints.values():
        if joint["type"] != "fixed" and not joint["effort"]:
            alike = [j["effort"] for j in joints.values() if j["type"] == joint["type"] and j["effort"] and j is not joint]
            weight = sum(masses) * GRAVITY
            if alike or weight > 1.0:
                value, why = (min(alike), "the weakest similar joint") if alike else (round(weight, 1), "the robot's weight at 1 m")
                assumed[joint["name"]] = (value, why)
    for name, (value, why) in assumed.items():
        joints[name]["effort"] = value
        notes.append(f"joint '{name}': the USD gives no real effort limit, assumed {value:g} ({why})")

    def shaped(body):
        walk = iter(Usd.PrimRange(body, Usd.TraverseInstanceProxies()))
        for p in walk:
            if p != body and p.GetPath() in paths:
                walk.PruneChildren()
            elif p.IsA(UsdGeom.Gprim):
                return True
        return False

    info = analyse(str(path), stage.GetDefaultPrim().GetName(), list(bodies), joints, {n for n, p in bodies.items() if shaped(p)})
    missing = [m for m in UsdUtils.ComputeAllDependencies(str(path))[2] if not m.endswith(".mdl")]  # .mdl: Isaac's own materials
    if missing:
        notes.append(f"the USD refers to files that did not come with it: {sorted(Path(m).name for m in missing)[:4]}; "
                     "parts of the robot (an optional gripper, for example) may be missing")
    info["warnings"] += notes
    return info


def compose(prepared: dict, joint_name: str) -> Path:
    """Write <key>.usd: a reference to the robot's own file with the removed links and their joints switched off, the
    base bolted to the world, and (with a camera) an empty camera link fixed to the mount link."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    spec, out = prepared["spec"], Path(prepared["out_dir"])
    source = _open(out / prepared["robot_usd"])
    path = out / f"{spec.key}.usd"
    if path.exists():
        path.unlink()
    step(f"Composing {path.name} over {prepared['robot_usd']} (the robot's own file is not changed)")
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    robot = stage.DefinePrim("/" + source.GetDefaultPrim().GetName())
    stage.SetDefaultPrim(robot)
    stage.GetRootLayer().Export(str(path))
    stage = Usd.Stage.Open(str(path))  # on disk now, so the relative reference resolves
    stage.GetRootLayer().Reload(force=True)  # USD keeps layers in memory: without this a rebuild sees the last build
    robot = stage.GetDefaultPrim()
    robot.GetReferences().AddReference("./" + prepared["robot_usd"])
    stage.GetRootLayer().Save()
    stage.Reload()  # the same for the robot's own files

    bodies, joints = _bodies_and_joints(stage)
    gone = set(prepared["removed_links"])
    root = prepared["root_link"]
    anchored = False
    for prim, parent, child in joints:
        if parent in gone or child in gone:
            prim.SetActive(False)
        elif None in (parent, child) and root in (parent, child):
            j = UsdPhysics.Joint(prim)
            # The placing code moves anchors of one form only: a fixed joint from the world (no body 0) to the base.
            if prim.IsA(UsdPhysics.FixedJoint) and child == root and not j.GetBody0Rel().GetTargets() and not anchored:
                anchored = True
            else:
                prim.SetActive(False)
    for name in gone:
        if bodies[name].IsValid():  # a link inside an already switched-off one is gone with it
            bodies[name].SetActive(False)

    if prepared["stripped_link"]:  # the fixed jaw: hide the link's own shapes, keep the link, its joint and its mass
        body = bodies[prepared["stripped_link"]]
        for child in body.GetChildren():
            if not child.HasAPI(UsdPhysics.RigidBodyAPI) and any(p.IsA(UsdGeom.Gprim) for p in Usd.PrimRange(child, Usd.TraverseInstanceProxies())):
                child.SetActive(False)

    cache = UsdGeom.XformCache()
    if not anchored:
        pose = Gf.Transform(cache.GetLocalToWorldTransform(bodies[root]))
        fix = UsdPhysics.FixedJoint.Define(stage, robot.GetPath().AppendChild("base_anchor"))
        fix.CreateBody1Rel().SetTargets([bodies[root].GetPath()])
        fix.CreateLocalPos0Attr(Gf.Vec3f(pose.GetTranslation()))
        fix.CreateLocalRot0Attr(Gf.Quatf(pose.GetRotation().GetQuat()))
        fix.CreateLocalPos1Attr(Gf.Vec3f(0))
        fix.CreateLocalRot1Attr(Gf.Quatf(1))
        step(f"Base '{root}' fixed to the world (the USD had no fixed base joint)")
    if not any(p.HasAPI(UsdPhysics.ArticulationRootAPI) for p in stage.Traverse()):
        UsdPhysics.ArticulationRootAPI.Apply(robot)

    if prepared["camera_link"]:
        mount = bodies[prepared["mount_link"]]
        to_world = Gf.Transform(cache.GetLocalToWorldTransform(mount))
        x, y, z = (float(v) for v in prepared["mount_xyz"].split())
        roll, pitch, yaw = (math.degrees(float(v)) for v in prepared["mount_rpy"].split())
        turn = Gf.Rotation(Gf.Vec3d(1, 0, 0), roll) * Gf.Rotation(Gf.Vec3d(0, 1, 0), pitch) * Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw)
        rigid = Gf.Matrix4d(to_world.GetRotation(), to_world.GetTranslation())
        pose = Gf.Matrix4d(turn, Gf.Vec3d(x, y, z)) * rigid * cache.GetLocalToWorldTransform(robot).GetInverse()
        link = UsdGeom.Xform.Define(stage, robot.GetPath().AppendChild(prepared["camera_link"]))
        link.AddTranslateOp().Set(pose.ExtractTranslation())
        link.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(pose.ExtractRotationQuat())
        UsdPhysics.RigidBodyAPI.Apply(link.GetPrim())
        fix = UsdPhysics.FixedJoint.Define(stage, robot.GetPath().AppendChild(joint_name))
        fix.CreateBody0Rel().SetTargets([mount.GetPath()])
        fix.CreateBody1Rel().SetTargets([link.GetPath()])
        scale = to_world.GetScale()  # a joint's position is in its body's own, possibly scaled, axes
        fix.CreateLocalPos0Attr(Gf.Vec3f(x / scale[0], y / scale[1], z / scale[2]))
        fix.CreateLocalRot0Attr(Gf.Quatf(turn.GetQuat()))
        fix.CreateLocalPos1Attr(Gf.Vec3f(0))
        fix.CreateLocalRot1Attr(Gf.Quatf(1))
        step(f"Fixed camera frame '{prepared['camera_link']}' to {prepared['mount_link']}" + (" (gripper removed)" if gone else ""))
    stage.GetRootLayer().Save()
    return path
