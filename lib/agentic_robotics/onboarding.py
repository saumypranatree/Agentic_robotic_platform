"""Onboards a robot into an open Isaac Sim stage: load (or import) its model,
wrap it as an articulation, and configure its joint drives.

Source priority per robot:
  1. A USD already cached locally in this repo (reBot RS today) -- fastest,
     no network needed.
  2. A ready-made USD on NVIDIA's own Nucleus asset server, if reachable
     (SO-101 today) -- better-authored than a fresh URDF import.
  3. Import fresh from the robot's own URDF (works fully offline) and cache
     the result under usd/robots/<key>/ so later runs skip straight to #1.
"""
from agentic_robotics.robot_registry import RobotSpec
from agentic_robotics.steplog import step


def onboard_robot(world, spec: RobotSpec, position=None, rest_on: str | None = None) -> dict:
    """position: world-frame base (x, y, z) in meters; None leaves the
    robot at its USD's own origin. rest_on: prim path of a surface to stand
    on -- overrides position's z so the base link's lowest point touches the
    surface's top (a robot's origin is rarely its lowest point)."""
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.stage import add_reference_to_stage

    report = {"robot": spec.key, "source": None, "prim_path": None, "position": position}

    nucleus_url = _resolve_nucleus_usd(spec) if spec.nucleus_relative_path else None

    # All three tiers converge here: each just resolves a source USD
    # path/URL, and get referenced into the stage the same way. (A USD
    # import command's own returned prim_path isn't reliably usable
    # directly when `dest_path` is set -- see _import_from_urdf.)
    step(f"Looking up {spec.key} model source")
    if spec.usd_path and spec.usd_path.exists():
        source_usd = str(spec.usd_path)
        step(f"Using cached USD {spec.usd_path.name}")
        report["source"] = f"local_usd:{source_usd}"
    elif nucleus_url:
        source_usd = nucleus_url
        step("Using ready-made USD from NVIDIA Nucleus")
        report["source"] = f"nucleus_usd:{source_usd}"
    else:
        step("No cached USD -- importing from URDF (slow, one time)")
        source_usd = _import_from_urdf(spec)
        report["source"] = f"urdf_import:{spec.urdf_path}"

    prim_path = spec.mount_prim
    step(f"Adding robot to the stage at {prim_path}")
    add_reference_to_stage(source_usd, prim_path)
    report["prim_path"] = prim_path
    if position is not None:
        if rest_on:
            from isaacsim.core.utils.stage import get_current_stage
            from agentic_robotics.physics_check import resting_z

            step(f"Computing height so the base rests on {rest_on}")
            position = [position[0], position[1], resting_z(get_current_stage(), prim_path, rest_on)]
            report["position"] = position
        step(f"Anchoring the base at {[round(float(v), 3) for v in position]}")
        _place_base(prim_path, position)

    step("Resetting physics and creating the articulation")
    world.reset()
    articulation = SingleArticulation(prim_path, name=spec.key)
    world.scene.add(articulation)
    world.reset()
    articulation.initialize()

    step(f"Articulation ready: {articulation.num_dof} joints")
    report["num_dof"] = articulation.num_dof
    report["dof_names"] = list(articulation.dof_names)
    report["expected_joint_names"] = list(spec.joint_names)
    # The sim orders joints by tree depth, the URDF by file order (a gripper's
    # branches differ). Same names in another order is fine: the caller takes
    # the spec in the sim's order, so position-based limits stay correct.
    ordered = spec.in_order(list(articulation.dof_names))
    report["dof_match_expected"] = ordered is not None
    report["dof_order_adjusted"] = ordered is not None and ordered.joint_names != spec.joint_names
    spec = ordered or spec

    step("Configuring joint drives (stiffness, damping, effort limits)")
    _configure_drives(articulation, spec)
    report["drives_configured"] = True

    return report, articulation


def _resolve_nucleus_usd(spec: RobotSpec) -> str | None:
    import omni.client
    from isaacsim.core.utils.nucleus import get_assets_root_path

    root = get_assets_root_path()
    if not root:
        return None
    url = root + spec.nucleus_relative_path
    result, _entry = omni.client.stat(url)
    return url if result == omni.client.Result.OK else None


def _import_from_urdf(spec: RobotSpec) -> str:
    """Builds a standalone USD from the robot's URDF and caches it at
    spec.usd_path. Does NOT put anything on the currently-open stage --
    the returned path still needs add_reference_to_stage(..., spec.mount_prim)
    by the caller, same as the local_usd/nucleus_usd tiers.
    """
    import omni.kit.commands

    if not spec.usd_path:
        raise ValueError(f"{spec.key}: URDF-import fallback needs usd_path set to cache the result")

    status, import_config = omni.kit.commands.execute("URDFCreateImportConfig")
    import_config.merge_fixed_joints = False
    import_config.fix_base = spec.fixed_base
    import_config.make_default_prim = True
    import_config.self_collision = False
    import_config.distance_scale = 1.0
    import_config.import_inertia_tensor = True

    spec.usd_path.parent.mkdir(parents=True, exist_ok=True)
    status, _prim_path = omni.kit.commands.execute(
        "URDFParseAndImportFile",
        urdf_path=str(spec.urdf_path),
        import_config=import_config,
        dest_path=str(spec.usd_path),
        get_articulation_root=True,
    )
    if not status or not spec.usd_path.exists():
        raise RuntimeError(f"URDF import failed for {spec.key} ({spec.urdf_path})")
    return str(spec.usd_path)


def _place_base(prim_path: str, position) -> None:
    """Move a fixed-base robot. Robot USDs pin the base with a root fixed
    joint whose body0 is empty, i.e. anchored to the *world* at localPos0 --
    moving only the prim's xform leaves physics snapping the base back to
    that anchor (so every robot ends up at the origin, interpenetrating)."""
    import numpy as np
    from isaacsim.core.prims import SingleXFormPrim
    from isaacsim.core.utils.stage import get_current_stage
    from pxr import Gf, Usd, UsdPhysics

    SingleXFormPrim(prim_path).set_world_pose(position=np.array(position, dtype=float))
    offset = Gf.Vec3f(*(float(v) for v in position))
    for prim in Usd.PrimRange(get_current_stage().GetPrimAtPath(prim_path)):
        if prim.IsA(UsdPhysics.FixedJoint) and not UsdPhysics.Joint(prim).GetBody0Rel().GetTargets():
            attr = UsdPhysics.Joint(prim).GetLocalPos0Attr()
            attr.Set((attr.Get() or Gf.Vec3f(0.0)) + offset)


def _configure_drives(articulation, spec: RobotSpec) -> None:
    import numpy as np

    joint_by_name = {j.name: j for j in spec.joints}
    dof_names = list(articulation.dof_names)

    # Gains scaled to each joint's own effort limit so a weaker joint
    # (e.g. reBot's wrist joints at 14 N*m vs its shoulder at 36 N*m) isn't
    # driven as hard as a stronger one -- avoids the torque-spike failure
    # mode found on this exact USD (see robot_registry.py notes).
    kps = np.array([joint_by_name[n].effort * 150.0 if n in joint_by_name else 2000.0 for n in dof_names])
    kds = np.array([joint_by_name[n].effort * 15.0 if n in joint_by_name else 200.0 for n in dof_names])

    articulation.get_articulation_controller().set_gains(kps=kps, kds=kds)
