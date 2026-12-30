"""Robot-agnostic audit of a robot's physics setup on the live USD stage.

Works from the prim subtree alone (no RobotSpec, no robot names), so it
applies unchanged to any robot already referenced into the stage. Checks:
  - gravity: scene gravity vector, and any link with gravity disabled
  - rigid bodies: every link is an enabled, non-kinematic rigid body with mass
  - colliders: every link has at least one enabled collider (and what shape
    approximation meshes use)
  - joints: articulation root present, root is anchored (or free), driven
    joints actually have a drive with stiffness
  - placement: lowest point of the robot vs the surface it should rest on

pxr/omni imports are lazy, like the rest of this package, so importing this
module is safe before the Kit app exists.
"""

FLOAT_TOLERANCE_M = 0.01
DETACHED_GAP_M = 0.05  # a link's geometry this far from its parent link's geometry is not attached to it


def check_robot_physics(stage, robot_prim_path: str, support_prim_path: str | None = None) -> dict:
    from pxr import Usd, UsdGeom, UsdPhysics

    root = stage.GetPrimAtPath(robot_prim_path)
    if not root.IsValid():
        return {"ok": False, "error": f"no prim at {robot_prim_path}"}

    issues: list[str] = []
    report: dict = {"robot_prim": robot_prim_path, "issues": issues}

    report["scene"] = _scene_info(stage, UsdPhysics, issues)

    bodies = [p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    body_paths = {str(p.GetPath()) for p in bodies}
    links = []
    for body in bodies:
        links.append(_link_info(body, body_paths, UsdPhysics, Usd, issues))
    report["links"] = links
    if not bodies:
        issues.append("no rigid bodies found under the robot (nothing will simulate)")

    report["joints"] = _joint_info(root, UsdPhysics, Usd, issues)
    report["attachments"] = _attachment_info(stage, root, bodies, body_paths, UsdPhysics, UsdGeom, Usd, issues)
    report["placement"] = _placement_info(stage, root, support_prim_path, UsdGeom, Usd, issues)

    report["ok"] = not issues
    return report


def _scene_info(stage, UsdPhysics, issues):
    from pxr import Usd

    scenes = [p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]
    if not scenes:
        issues.append("no PhysicsScene on the stage (no gravity, nothing simulates)")
        return {"physics_scene": None}
    scene = UsdPhysics.Scene(scenes[0])
    direction = scene.GetGravityDirectionAttr().Get()
    magnitude = scene.GetGravityMagnitudeAttr().Get()
    # USD uses (0,0,0) / -inf as "use the default": -Z up-axis, 9.81 m/s^2
    effective_mag = 9.81 if magnitude is None or magnitude < 0 else magnitude
    if effective_mag == 0:
        issues.append("scene gravity magnitude is 0")
    return {
        "physics_scene": str(scenes[0].GetPath()),
        "gravity_direction": list(direction) if direction is not None else None,
        "gravity_magnitude": effective_mag,
    }


def _link_info(body, body_paths, UsdPhysics, Usd, issues):
    path = str(body.GetPath())
    rb = UsdPhysics.RigidBodyAPI(body)
    enabled = rb.GetRigidBodyEnabledAttr().Get()
    kinematic = rb.GetKinematicEnabledAttr().Get()
    disable_gravity_attr = body.GetAttribute("physxRigidBody:disableGravity")
    gravity_disabled = bool(disable_gravity_attr.Get()) if disable_gravity_attr and disable_gravity_attr.IsValid() else False
    mass = None
    if body.HasAPI(UsdPhysics.MassAPI):
        mass = UsdPhysics.MassAPI(body).GetMassAttr().Get()

    colliders, geometry_count = _colliders_of(body, body_paths, UsdPhysics, Usd)
    info = {
        "geometry_count": geometry_count,
        "path": path,
        "rigid_body_enabled": enabled is not False,
        "kinematic": bool(kinematic),
        "gravity_disabled": gravity_disabled,
        "mass": mass,  # None/0 = auto-computed from collider volume x density
        "collider_count": len(colliders),
        "colliders": colliders[:6],
    }
    if enabled is False:
        issues.append(f"{path}: rigid body disabled")
    if kinematic:
        issues.append(f"{path}: kinematic body (ignores gravity and forces)")
    if gravity_disabled:
        issues.append(f"{path}: gravity disabled (physxRigidBody:disableGravity)")
    if not colliders and geometry_count:
        issues.append(f"{path}: has geometry but no collider")
    elif geometry_count and not any(c["enabled"] for c in colliders):
        issues.append(f"{path}: every collider is disabled")
    return info


def _colliders_of(body, body_paths, UsdPhysics, Usd):
    from pxr import UsdGeom

    found = []
    geometry = 0
    body_path = str(body.GetPath())
    # Don't descend into a child link's own subtree: its colliders belong to it.
    pred = Usd.TraverseInstanceProxies()
    it = iter(Usd.PrimRange(body, pred))
    for prim in it:
        p = str(prim.GetPath())
        if p != body_path and p in body_paths:
            it.PruneChildren()
            continue
        if prim.IsA(UsdGeom.Gprim):
            geometry += 1
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            attr = UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()
            approx = None
            if prim.HasAPI(UsdPhysics.MeshCollisionAPI):
                approx = UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get()
            found.append({"path": p, "type": prim.GetTypeName(), "enabled": attr is not False, "approximation": approx})
    # Frame-only links (tcp, camera optical frames) have no geometry and
    # need no collider.
    return found, geometry


def _joint_info(root, UsdPhysics, Usd, issues):
    arti_roots = [str(p.GetPath()) for p in Usd.PrimRange(root, Usd.TraverseInstanceProxies()) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if not arti_roots:
        issues.append("no ArticulationRootAPI under the robot (cannot be driven as an articulation)")
    elif len(arti_roots) > 1:
        issues.append(f"{len(arti_roots)} articulation roots under the robot (expected 1): {arti_roots}")

    anchored = []
    driven, undriven, mimic = [], [], []
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdPhysics.Joint):
            continue
        joint = UsdPhysics.Joint(prim)
        has_b0, has_b1 = bool(joint.GetBody0Rel().GetTargets()), bool(joint.GetBody1Rel().GetTargets())
        if not (has_b0 and has_b1):
            anchored.append(str(prim.GetPath()))
        if prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint):
            axis = "angular" if prim.IsA(UsdPhysics.RevoluteJoint) else "linear"
            drive = UsdPhysics.DriveAPI.Get(prim, axis)
            stiffness = drive.GetStiffnessAttr().Get() if drive else None
            (driven if drive and stiffness else undriven).append(str(prim.GetPath()))
            applied = [str(a) for a in prim.GetAppliedSchemas()]
            if any("Mimic" in a for a in applied) or any("mimic" in a.GetName().lower() for a in prim.GetAttributes() if a.HasAuthoredValue()):
                mimic.append({"joint": str(prim.GetPath()), "schemas": applied,
                              "attrs": {a.GetName(): str(a.Get()) for a in prim.GetAttributes() if "mimic" in a.GetName().lower()
                                        or "limit" in a.GetName().lower() or "drive" in a.GetName().lower()}})
    if not anchored:
        issues.append("robot is not anchored to the world (no joint with an empty body): it will fall and tumble")
    if undriven:
        issues.append(f"{len(undriven)} actuated joint(s) have no drive stiffness (they will go limp under gravity): {undriven[:4]}")
    return {
        "articulation_roots": arti_roots,
        "world_anchor_joints": anchored,
        "driven_joint_count": len(driven),
        "undriven_joint_count": len(undriven),
        "mimic_joints": mimic,
    }


def _gprim_boxes(body, body_paths, UsdGeom, Usd, Gf, frame):
    """(prim, box) for every piece of geometry that belongs to this link (not its child links'), each box in the
    local frame of the prim `frame`. A fixed frame makes the boxes independent of the arm's pose."""
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    to_frame = UsdGeom.XformCache().GetLocalToWorldTransform(frame).GetInverse()
    body_path = str(body.GetPath())
    out = []
    it = iter(Usd.PrimRange(body, Usd.TraverseInstanceProxies()))
    for prim in it:
        if str(prim.GetPath()) != body_path and str(prim.GetPath()) in body_paths:
            it.PruneChildren()
            continue
        if prim.IsA(UsdGeom.Gprim):
            world = cache.ComputeWorldBound(prim)
            if world.GetRange().IsEmpty():
                continue
            m = world.GetMatrix() * to_frame
            r = Gf.Range3d()
            for i in range(8):
                r.UnionWith(m.Transform(world.GetRange().GetCorner(i)))
            out.append((prim, r))
    return out


def surface_reach(body, body_paths, frame, axis: int, sign: int, centre, radius: float) -> float | None:
    """How far along `axis` (towards `sign`) the link's visible surface goes within `radius` of the line through
    `centre`: the coordinate of the face a device there really meets. Parts further off that line (a camera built into
    the side of a wrist) do not count. None when nothing of the link is that close to the line."""
    import numpy as np
    from pxr import Gf, Usd, UsdGeom

    n = 6  # each triangle is sampled on a grid this fine: a flat face may have no vertex inside the radius
    grid = np.array([(i, j, n - i - j) for i in range(n + 1) for j in range(n + 1 - i)], dtype=float) / n
    xforms = UsdGeom.XformCache()
    to_frame = xforms.GetLocalToWorldTransform(frame).GetInverse()
    across = [i for i in range(3) if i != axis]
    best = None
    for prim, box in _gprim_boxes(body, body_paths, UsdGeom, Usd, Gf, frame):
        if not prim.IsA(UsdGeom.Mesh):
            points = np.array([box.GetCorner(i) for i in range(8)])
        else:
            m = np.array(xforms.GetLocalToWorldTransform(prim) * to_frame)
            mesh = UsdGeom.Mesh(prim)
            v = np.asarray(mesh.GetPointsAttr().Get(), dtype=float) @ m[:3, :3] + m[3, :3]
            index, triangles, at = mesh.GetFaceVertexIndicesAttr().Get(), [], 0
            for count in mesh.GetFaceVertexCountsAttr().Get():
                triangles.extend((index[at], index[at + k], index[at + k + 1]) for k in range(1, count - 1))
                at += count
            if not triangles:
                continue
            points = (grid @ v[np.array(triangles)]).reshape(-1, 3)
        near = np.hypot(*(points[:, i] - centre[i] for i in across)) <= radius
        if near.any():
            reach = float((points[near, axis] * sign).max()) * sign
            if best is None or reach * sign > best * sign:
                best = reach
    return best


def mesh_range(root, frame):
    """Tight box (Gf.Range3d) of everything visible under `root`, in the axes of `frame`, from the mesh points.

    BBoxCache boxes the parts in world axes first, so for a link tilted in the world it returns a box around a tilted
    box: a camera on the Panda's hand came out five times its real volume."""
    import numpy as np
    from pxr import Gf, Usd, UsdGeom

    xforms, total = UsdGeom.XformCache(), Gf.Range3d()
    to_frame = xforms.GetLocalToWorldTransform(frame).GetInverse()
    boxes = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Gprim) or UsdGeom.Imageable(prim).ComputeVisibility() == UsdGeom.Tokens.invisible \
                or UsdGeom.Imageable(prim).ComputePurpose() not in (UsdGeom.Tokens.default_, UsdGeom.Tokens.render):
            continue
        m = xforms.GetLocalToWorldTransform(prim) * to_frame
        points = UsdGeom.PointBased(prim).GetPointsAttr().Get() if prim.IsA(UsdGeom.PointBased) else None
        if points:
            n = np.asarray(points, dtype=float) @ np.array(m)[:3, :3] + np.array(m)[3, :3]
            total.UnionWith(Gf.Range3d(Gf.Vec3d(*n.min(0).tolist()), Gf.Vec3d(*n.max(0).tolist())))
        elif not prim.IsA(UsdGeom.PointBased):  # a cube, sphere, ...: its own extent, turned once
            box = boxes.ComputeUntransformedBound(prim)
            box.Transform(m)
            total.UnionWith(box.ComputeAlignedRange())
    return total


def _own_range(body, body_paths, UsdGeom, Usd, Gf, frame):
    """Box of the geometry that belongs to this link, in the local frame of `frame`, or None."""
    box = None
    for _, r in _gprim_boxes(body, body_paths, UsdGeom, Usd, Gf, frame):
        box = r if box is None else box.UnionWith(r) or box
    return box


def _gap(a, b) -> float:
    """Distance between two axis-aligned boxes (0 when they touch or overlap)."""
    import math

    return math.sqrt(sum(max(0.0, a.GetMin()[i] - b.GetMax()[i], b.GetMin()[i] - a.GetMax()[i]) ** 2 for i in range(3)))


def _closing_offset(a, c) -> list[float]:
    """The translation that would bring box c to touch box a, per axis (0 where they already overlap)."""
    out = []
    for i in range(3):
        if c.GetMax()[i] < a.GetMin()[i]:
            out.append(a.GetMin()[i] - c.GetMax()[i])
        elif c.GetMin()[i] > a.GetMax()[i]:
            out.append(a.GetMax()[i] - c.GetMin()[i])
        else:
            out.append(0.0)
    return [round(v, 3) for v in out]


def _attachment_info(stage, root, bodies, body_paths, UsdPhysics, UsdGeom, Usd, issues):
    """Is every link's geometry actually next to the link it is jointed to?

    Catches a payload (camera, tool) that is correct on every physics property yet sits somewhere else in
    space: the gap between its geometry and its parent link's geometry is measured for every joint, with
    both boxes in the parent link's frame so the answer does not depend on the arm's pose.
    """
    from pxr import Gf

    by_path = {str(b.GetPath()): b for b in bodies}
    out = []
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdPhysics.Joint):
            continue
        joint = UsdPhysics.Joint(prim)
        b0, b1 = joint.GetBody0Rel().GetTargets(), joint.GetBody1Rel().GetTargets()
        if not (b0 and b1) or str(b0[0]) not in by_path or str(b1[0]) not in by_path:
            continue
        parent, child = str(b0[0]), str(b1[0])
        frame = by_path[parent]
        a = _own_range(by_path[parent], body_paths, UsdGeom, Usd, Gf, frame)
        c = _own_range(by_path[child], body_paths, UsdGeom, Usd, Gf, frame)
        if a is None or c is None:
            continue  # a frame-only link has no geometry to be misplaced
        gap = _gap(a, c)
        centre = lambda r: [round(x, 3) for x in (r.GetMin() + r.GetMax()) * 0.5]  # noqa: E731
        out.append({"joint": prim.GetName(), "parent": parent.rsplit("/", 1)[-1], "child": child.rsplit("/", 1)[-1], "gap_m": round(gap, 4),
                    "child_size_m": [round(x, 3) for x in c.GetSize()], "child_centre": centre(c), "parent_centre": centre(a),
                    "closing_offset_m": _closing_offset(a, c)})
        if gap > DETACHED_GAP_M:
            issues.append(f"{child}: geometry floats {gap:.2f} m away from its parent link {parent.rsplit('/', 1)[-1]} "
                          f"(gap > {DETACHED_GAP_M} m): it is not attached where its joint says; "
                          f"moving it by about {out[-1]['closing_offset_m']} m in the parent link's frame would touch it")
        elif gap > FLOAT_TOLERANCE_M:
            issues.append(f"{child}: geometry has a {gap * 1000:.0f} mm gap to its parent link {parent.rsplit('/', 1)[-1]}; "
                          f"moving it by about {out[-1]['closing_offset_m']} m in the parent link's frame would touch it")
    return out


def _base_prim(stage, root, UsdPhysics, Usd):
    """The link pinned to the world (body1 of a joint with an empty body0):
    the part of a fixed-base robot that actually rests on a surface. Falls
    back to the whole robot for free-floating ones. A URDF `world` frame is
    often the pinned link but has no geometry (its box is empty, so its
    height reads as +-3.4e38): follow the joints down to the first link that
    does."""
    from pxr import UsdGeom

    joints = [UsdPhysics.Joint(p) for p in Usd.PrimRange(root, Usd.TraverseInstanceProxies()) if p.IsA(UsdPhysics.Joint)]

    def target(joint, rel):
        targets = getattr(joint, rel)().GetTargets()
        prim = stage.GetPrimAtPath(targets[0]) if targets else None
        return prim if prim is not None and prim.IsValid() else None

    base = next((target(j, "GetBody1Rel") for j in joints if not j.GetBody0Rel().GetTargets() and target(j, "GetBody1Rel")), None)
    seen = set()
    while base is not None and str(base.GetPath()) not in seen:
        seen.add(str(base.GetPath()))
        if any(p.IsA(UsdGeom.Gprim) for p in Usd.PrimRange(base, Usd.TraverseInstanceProxies())):
            return base
        below = (target(j, "GetBody1Rel") for j in joints if target(j, "GetBody0Rel") == base)
        base = next((b for b in below if b is not None), None)
    return root


def _min_z(prim, UsdGeom, Usd):
    purposes = [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), purposes, useExtentsHint=False)
    return cache.ComputeWorldBound(prim).ComputeAlignedRange().GetMin()[2]


def _top_z(prim, UsdGeom, Usd):
    purposes = [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), purposes, useExtentsHint=False)
    return cache.ComputeWorldBound(prim).ComputeAlignedRange().GetMax()[2]


def resting_z(stage, robot_prim_path: str, support_prim_path: str) -> float:
    """World z for the robot's origin that puts the lowest point of its base
    link exactly on the top of the support prim, given where it is now.
    A robot's origin is rarely its lowest point (e.g. SO-101's base mesh sits
    3 cm above its origin), so mounting at the surface height leaves it hovering."""
    from pxr import Usd, UsdGeom, UsdPhysics

    root = stage.GetPrimAtPath(robot_prim_path)
    base = _base_prim(stage, root, UsdPhysics, Usd)
    origin_z = UsdGeom.XformCache().GetLocalToWorldTransform(root).ExtractTranslation()[2]
    support_top = _top_z(stage.GetPrimAtPath(support_prim_path), UsdGeom, Usd)
    return origin_z + (support_top - _min_z(base, UsdGeom, Usd))


def _placement_info(stage, root, support_prim_path, UsdGeom, Usd, issues):
    from pxr import UsdPhysics

    base = _base_prim(stage, root, UsdPhysics, Usd)
    info = {
        "base_link": str(base.GetPath()),
        "base_link_min_z": round(_min_z(base, UsdGeom, Usd), 4),
        "robot_min_z": round(_min_z(root, UsdGeom, Usd), 4),
    }
    if support_prim_path:
        support = stage.GetPrimAtPath(support_prim_path)
        if not support.IsValid():
            issues.append(f"support prim {support_prim_path} not found")
            return info
        support_top = _top_z(support, UsdGeom, Usd)
        gap_m = (info["base_link_min_z"] - support_top) * UsdGeom.GetStageMetersPerUnit(stage)
        info.update({"support_top_z": round(support_top, 4), "gap_to_support_m": round(gap_m, 4)})
        if gap_m > FLOAT_TOLERANCE_M:
            issues.append(f"robot floats {gap_m:.3f} m above {support_prim_path}")
        elif gap_m < -FLOAT_TOLERANCE_M:
            issues.append(f"robot sinks {-gap_m:.3f} m into {support_prim_path}")
    return info
