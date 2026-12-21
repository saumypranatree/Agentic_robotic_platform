"""Attaches a functional sensor prim to an already-onboarded robot's live USD
stage. Isaac Sim's URDF importer does not read the Gazebo <sensor> block
urdf_edit.py writes -- that block is for portability to real Gazebo/ROS.
Here, on this platform, the sensor becomes real by adding the matching
Isaac Sim sensor prim under the mount link's resolved stage path, the same
way isaac_sim_camera_validation.py (the proven reBot camera script) does it.

All isaacsim/omni imports are lazy (see isaac_app.py) so this module is safe
to import before SimulationApp exists.
"""


def attach_camera(mount_prim_path: str, name: str = "camera", resolution=(1280, 720),
                   translation=(0.0, 0.0, 0.0), orientation=None):
    """Adds a USD Camera prim as a child of `mount_prim_path` and returns the
    initialized isaacsim Camera wrapper. `mount_prim_path` is normally a
    fixed link added by urdf_edit.add_link/add_joint and then onboarded."""
    import numpy as np
    from isaacsim.sensors.camera import Camera

    prim_path = f"{mount_prim_path}/{name}"
    camera = Camera(
        prim_path=prim_path,
        translation=np.array(translation, dtype=float),
        orientation=np.array(orientation, dtype=float) if orientation is not None else None,
        resolution=resolution,
    )
    camera.initialize()
    return camera


def attach_lidar(mount_prim_path: str, name: str = "lidar", config: str = "Example_Rotary",
                  translation=(0.0, 0.0, 0.0), orientation=(1.0, 0.0, 0.0, 0.0)):
    """Creates a new RTX lidar prim as a child of `mount_prim_path` via the
    IsaacSensorCreateRtxLidar kit command, and returns its stage path.
    `config` must be one of Isaac Sim's supported lidar configs (e.g.
    "Example_Rotary"); arbitrary custom lidar models are not supported here."""
    import omni.kit.commands
    from pxr import Gf

    success, prim = omni.kit.commands.execute(
        "IsaacSensorCreateRtxLidar",
        path=f"/{name}",
        parent=mount_prim_path,
        config=config,
        translation=Gf.Vec3d(*translation),
        orientation=Gf.Quatd(*orientation),
    )
    if not success or prim is None or not prim.IsValid():
        raise RuntimeError(f"IsaacSensorCreateRtxLidar failed for parent={mount_prim_path} config={config}")
    return str(prim.GetPath())
