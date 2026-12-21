"""Generic scene-generation primitives for the interactive session -- adding
arbitrary objects (and sensors) to the live stage, not tied to any specific
robot. Robot onboarding, environment building, and arm control are NOT
duplicated here; those stay owned by onboarding.py, scene.py, and
controller.py respectively.
"""

_PRIMITIVE_CLASSES = {
    "cube": "DynamicCuboid",
    "sphere": "DynamicSphere",
    "cylinder": "DynamicCylinder",
}


def add_asset(world, source: str, prim_path: str, position=(0.0, 0.0, 0.0),
              orientation=(1.0, 0.0, 0.0, 0.0), scale=(1.0, 1.0, 1.0)) -> dict:
    """References any local or Nucleus USD at `source` into the stage at
    `prim_path`, placed at the given pose."""
    from pxr import Gf, UsdGeom
    from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage

    add_reference_to_stage(source, prim_path)
    stage = get_current_stage()
    prim = stage.GetPrimAtPath(prim_path)
    xform = UsdGeom.Xformable(prim)
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(*position))
    xform.AddOrientOp().Set(Gf.Quatd(*orientation))
    xform.AddScaleOp().Set(Gf.Vec3f(*scale))
    world.reset()
    return {"prim_path": prim_path, "source": source, "valid": prim.IsValid()}


def add_primitive(world, shape: str, prim_path: str, position=(0.0, 0.0, 0.0),
                   scale=(1.0, 1.0, 1.0), color=None) -> dict:
    """Adds a basic dynamic primitive (cube/sphere/cylinder) to the stage."""
    import numpy as np
    from isaacsim.core.api import objects as isaac_objects

    if shape not in _PRIMITIVE_CLASSES:
        return {"error": f"unknown shape '{shape}'. Known shapes: {sorted(_PRIMITIVE_CLASSES)}"}

    cls = getattr(isaac_objects, _PRIMITIVE_CLASSES[shape])
    kwargs = dict(
        prim_path=prim_path,
        name=prim_path.rsplit("/", 1)[-1],
        position=np.array(position, dtype=float),
        scale=np.array(scale, dtype=float),
    )
    if color is not None:
        kwargs["color"] = np.array(color, dtype=float)
    obj = cls(**kwargs)
    world.scene.add(obj)
    world.reset()
    return {"prim_path": prim_path, "shape": shape}


def get_scene_state() -> dict:
    """Lists every prim under /World -- the only window an agent has into
    what's actually on the live stage."""
    from pxr import Usd
    from isaacsim.core.utils.stage import get_current_stage

    stage = get_current_stage()
    root = stage.GetPrimAtPath("/World")
    prims = [{"path": str(p.GetPath()), "type": p.GetTypeName()} for p in Usd.PrimRange(root)]
    return {"prims": prims}


def attach_sensor(world, robot_key: str, mount_link: str, sensor: str) -> dict:
    """Adds a new mount link+joint to `robot_key`'s URDF, re-imports that
    variant as a second, separate articulation on the live stage (the
    original onboarded robot, if any, is untouched), and attaches a working
    camera or lidar prim at the new mount point.

    Shared by scripts/attach_sensor_demo.py (one-shot) and the interactive
    session's `attach_sensor` dispatch action -- the orchestration across
    urdf_edit.py, onboarding.py, and usd_sensor.py lives here exactly once.
    """
    from dataclasses import replace

    from pxr import Usd
    from isaacsim.core.utils.stage import get_current_stage

    from agentic_robotics import urdf_edit, usd_sensor
    from agentic_robotics.onboarding import onboard_robot
    from agentic_robotics.robot_registry import get_robot

    base_spec = get_robot(robot_key)
    mount_link_name = f"{sensor}_mount_link"
    mount_joint_name = f"{sensor}_mount_joint"

    tree = urdf_edit.load(base_spec.urdf_path)
    root = tree.getroot()
    urdf_edit.add_link(root, mount_link_name, mass=1e-3)
    urdf_edit.add_joint(
        root, mount_joint_name, "fixed", parent=mount_link, child=mount_link_name,
        origin_xyz=(0.0, 0.0, 0.03), origin_rpy=(0.0, 0.0, 0.0),
    )
    urdf_edit.add_gazebo_sensor(
        root, mount_link_name, sensor_type=("camera" if sensor == "camera" else "ray"),
        sensor_name=f"{robot_key}_{sensor}", update_rate=30.0, frame_name=mount_link_name,
    )

    variant_urdf = base_spec.urdf_path.parent / f"{robot_key}_with_{sensor}.urdf"
    urdf_edit.save(tree, variant_urdf)

    variant_spec = replace(
        base_spec,
        urdf_path=variant_urdf,
        usd_path=base_spec.usd_path.parent / f"{robot_key}_with_{sensor}.usd",
        mount_prim=f"{base_spec.mount_prim}Sensor",
        # Without clearing this, onboard_robot's "prefer Nucleus" priority
        # would still pick the *original* robot's pre-built asset over our
        # edited URDF (see onboarding.py's source-tier comment).
        nucleus_relative_path=None,
    )

    onboard_report, _articulation = onboard_robot(world, variant_spec)
    stage = get_current_stage()

    mount_prim_path = None
    for prim in Usd.PrimRange(stage.GetPrimAtPath(variant_spec.mount_prim)):
        if prim.GetName() == mount_link_name:
            mount_prim_path = str(prim.GetPath())
            break

    report = {
        "robot": robot_key, "sensor": sensor, "mount_link": mount_link,
        "variant_urdf": str(variant_urdf), "onboarding": onboard_report,
        "mount_prim_found": mount_prim_path is not None, "mount_prim_path": mount_prim_path,
    }

    if mount_prim_path is None:
        report["error"] = f"could not find prim named '{mount_link_name}' under {variant_spec.mount_prim}"
        return report

    for _ in range(10):
        world.step(render=True)

    if sensor == "camera":
        camera = usd_sensor.attach_camera(mount_prim_path)
        for _ in range(5):
            world.step(render=True)
        frame = camera.get_rgba()
        report["sensor_prim_path"] = f"{mount_prim_path}/camera"
        report["frame_shape"] = list(frame.shape) if frame is not None else None
        report["frame_nonblank"] = bool(frame is not None and frame.size > 0 and float(frame.std()) > 0.0)
    else:
        lidar_path = usd_sensor.attach_lidar(mount_prim_path)
        for _ in range(5):
            world.step(render=True)
        report["sensor_prim_path"] = lidar_path
        report["lidar_prim_valid"] = bool(stage.GetPrimAtPath(lidar_path).IsValid())

    return report
