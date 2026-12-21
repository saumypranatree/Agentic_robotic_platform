"""General URDF editing: add/remove links, joints, materials, transmissions,
and Gazebo sensor/plugin extensions -- works on any robot's URDF, not tied
to one robot or one attachment. Operates on a plain xml.etree.ElementTree,
so it has no Isaac Sim dependency and is safe to import/test outside Kit.

Covers: <link> (<visual>/<collision>/<inertial>, mesh, material, rgba),
<joint> (<origin>, <parent>, <child>, <axis>, <limit>, <dynamics>,
<safety_controller>, <mimic>, <calibration>), top-level <material>
(<color>/<texture>), <transmission> (actuator mapping), and the Gazebo
extension block (<gazebo reference="link">...) for <sensor>, <material>,
<selfCollide>, <gravity>, <kinematic>, <mu>, <plugin>.

Isaac Sim's own URDF importer does not read the Gazebo extension block --
it's written for portability to real Gazebo/ROS, and for Isaac Sim is
informational until `usd_sensor.py` attaches the matching live sensor
prim after import.
"""
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Optional


def load(path) -> ET.ElementTree:
    return ET.parse(str(path))


def save(tree: ET.ElementTree, path) -> None:
    ET.indent(tree, space="  ")
    tree.write(str(path), encoding="utf-8", xml_declaration=True)


def _origin(parent: ET.Element, xyz=None, rpy=None) -> None:
    if xyz is None and rpy is None:
        return
    el = ET.SubElement(parent, "origin")
    el.set("xyz", " ".join(str(v) for v in (xyz or (0, 0, 0))))
    el.set("rpy", " ".join(str(v) for v in (rpy or (0, 0, 0))))


def find_link(root: ET.Element, name: str) -> Optional[ET.Element]:
    return root.find(f"./link[@name='{name}']")


def find_joint(root: ET.Element, name: str) -> Optional[ET.Element]:
    return root.find(f"./joint[@name='{name}']")


def add_link(
    root: ET.Element,
    name: str,
    *,
    mass: Optional[float] = None,
    inertia: Optional[dict] = None,  # {"ixx":..,"iyy":..,"izz":..,"ixy":0,"ixz":0,"iyz":0}
    inertial_origin_xyz=None,
    visual_mesh: Optional[str] = None,
    visual_rgba: Optional[tuple] = None,
    visual_material_name: Optional[str] = None,
    collision_mesh: Optional[str] = None,
    origin_xyz=None,
    origin_rpy=None,
) -> ET.Element:
    """Adds a <link>. Raises ValueError if a link with this name exists."""
    if find_link(root, name) is not None:
        raise ValueError(f"link '{name}' already exists")
    link = ET.SubElement(root, "link")
    link.set("name", name)

    if mass is not None:
        inertial = ET.SubElement(link, "inertial")
        _origin(inertial, inertial_origin_xyz or origin_xyz, origin_rpy)
        ET.SubElement(inertial, "mass").set("value", str(mass))
        i = inertia or {"ixx": 1e-6, "iyy": 1e-6, "izz": 1e-6, "ixy": 0, "ixz": 0, "iyz": 0}
        ET.SubElement(inertial, "inertia", {k: str(v) for k, v in i.items()})

    if visual_mesh is not None:
        visual = ET.SubElement(link, "visual")
        _origin(visual, origin_xyz, origin_rpy)
        geom = ET.SubElement(visual, "geometry")
        ET.SubElement(geom, "mesh").set("filename", visual_mesh)
        if visual_rgba is not None or visual_material_name is not None:
            mat = ET.SubElement(visual, "material")
            mat.set("name", visual_material_name or f"{name}_material")
            if visual_rgba is not None:
                ET.SubElement(mat, "color").set("rgba", " ".join(str(v) for v in visual_rgba))

    if collision_mesh is not None:
        collision = ET.SubElement(link, "collision")
        _origin(collision, origin_xyz, origin_rpy)
        geom = ET.SubElement(collision, "geometry")
        ET.SubElement(geom, "mesh").set("filename", collision_mesh)

    return link


def remove_link(root: ET.Element, name: str) -> dict:
    """Removes a <link> and any <joint> that references it as parent/child
    (a dangling joint reference would make the URDF unparsable), returning
    what was removed so the caller can report it."""
    link = find_link(root, name)
    removed_joints = []
    for joint in list(root.findall("./joint")):
        parent = joint.find("parent")
        child = joint.find("child")
        if (parent is not None and parent.get("link") == name) or (
            child is not None and child.get("link") == name
        ):
            root.remove(joint)
            removed_joints.append(joint.get("name"))
    if link is not None:
        root.remove(link)
    return {"link_removed": link is not None, "joints_removed": removed_joints}


def add_joint(
    root: ET.Element,
    name: str,
    joint_type: str,
    parent: str,
    child: str,
    *,
    origin_xyz=None,
    origin_rpy=None,
    axis: Optional[tuple] = None,
    limit: Optional[dict] = None,  # {"lower":.., "upper":.., "effort":.., "velocity":..}
    dynamics: Optional[dict] = None,  # {"damping":.., "friction":..}
    safety_controller: Optional[dict] = None,
    mimic: Optional[dict] = None,  # {"joint":.., "multiplier":.., "offset":..}
    calibration: Optional[dict] = None,  # {"rising":.., "falling":..}
) -> ET.Element:
    """Adds a <joint>. Raises ValueError if it already exists, or if its
    parent/child link isn't in the tree yet (add links first)."""
    if find_joint(root, name) is not None:
        raise ValueError(f"joint '{name}' already exists")
    if find_link(root, parent) is None:
        raise ValueError(f"parent link '{parent}' not found -- add it first")
    if find_link(root, child) is None:
        raise ValueError(f"child link '{child}' not found -- add it first")
    if joint_type in ("revolute", "prismatic") and limit is None:
        raise ValueError(f"joint_type='{joint_type}' requires limit={{lower,upper,effort,velocity}}")

    joint = ET.SubElement(root, "joint")
    joint.set("name", name)
    joint.set("type", joint_type)
    _origin(joint, origin_xyz, origin_rpy)
    ET.SubElement(joint, "parent").set("link", parent)
    ET.SubElement(joint, "child").set("link", child)
    if axis is not None:
        ET.SubElement(joint, "axis").set("xyz", " ".join(str(v) for v in axis))
    if limit is not None:
        ET.SubElement(joint, "limit", {k: str(v) for k, v in limit.items()})
    if dynamics is not None:
        ET.SubElement(joint, "dynamics", {k: str(v) for k, v in dynamics.items()})
    if safety_controller is not None:
        ET.SubElement(joint, "safety_controller", {k: str(v) for k, v in safety_controller.items()})
    if mimic is not None:
        ET.SubElement(joint, "mimic", {k: str(v) for k, v in mimic.items()})
    if calibration is not None:
        ET.SubElement(joint, "calibration", {k: str(v) for k, v in calibration.items()})
    return joint


def remove_joint(root: ET.Element, name: str) -> bool:
    joint = find_joint(root, name)
    if joint is None:
        return False
    root.remove(joint)
    return True


def add_material(root: ET.Element, name: str, rgba: Optional[tuple] = None, texture: Optional[str] = None) -> ET.Element:
    """Adds a top-level reusable <material>, referenceable by name from any
    <visual><material name="..."/>."""
    mat = ET.SubElement(root, "material")
    mat.set("name", name)
    if rgba is not None:
        ET.SubElement(mat, "color").set("rgba", " ".join(str(v) for v in rgba))
    if texture is not None:
        ET.SubElement(mat, "texture").set("filename", texture)
    return mat


def add_transmission(
    root: ET.Element, name: str, joint_name: str, actuator_name: str, hw_interface: str = "PositionJointInterface"
) -> ET.Element:
    """Standard ros_control actuator mapping for an existing joint."""
    if find_joint(root, joint_name) is None:
        raise ValueError(f"joint '{joint_name}' not found -- add it first")
    trans = ET.SubElement(root, "transmission")
    trans.set("name", name)
    ET.SubElement(trans, "type").text = "transmission_interface/SimpleTransmission"
    j = ET.SubElement(trans, "joint")
    j.set("name", joint_name)
    ET.SubElement(j, "hardwareInterface").text = hw_interface
    act = ET.SubElement(trans, "actuator")
    act.set("name", actuator_name)
    ET.SubElement(act, "hardwareInterface").text = hw_interface
    return trans


def remove_transmission(root: ET.Element, name: str) -> bool:
    trans = root.find(f"./transmission[@name='{name}']")
    if trans is None:
        return False
    root.remove(trans)
    return True


def _gazebo_block(root: ET.Element, link_name: str) -> ET.Element:
    block = root.find(f"./gazebo[@reference='{link_name}']")
    if block is None:
        block = ET.SubElement(root, "gazebo")
        block.set("reference", link_name)
    return block


def add_gazebo_sensor(
    root: ET.Element,
    link_name: str,
    sensor_type: str,  # "camera" | "imu" | "ray" (lidar)
    sensor_name: str,
    *,
    update_rate: float = 30.0,
    frame_name: Optional[str] = None,
    type_params: Optional[dict] = None,  # e.g. {"horizontal_fov": 1.57, "image": {"width": 1280, ...}}
) -> ET.Element:
    """Documents a sensor mount on `link_name` the Gazebo/ROS way, for
    portability. On this platform, the functional Isaac Sim sensor prim is
    attached separately after import -- see usd_sensor.py."""
    gazebo = _gazebo_block(root, link_name)
    sensor = ET.SubElement(gazebo, "sensor")
    sensor.set("type", sensor_type)
    sensor.set("name", sensor_name)
    ET.SubElement(sensor, "update_rate").text = str(update_rate)
    if frame_name is not None:
        ET.SubElement(sensor, "frame_name").text = frame_name
    for key, val in (type_params or {}).items():
        _dict_to_xml(sensor, key, val)
    return sensor


def _dict_to_xml(parent: ET.Element, tag: str, value) -> None:
    el = ET.SubElement(parent, tag)
    if isinstance(value, dict):
        for k, v in value.items():
            _dict_to_xml(el, k, v)
    else:
        el.text = str(value)


def add_gazebo_plugin(root: ET.Element, link_name: str, plugin_name: str, filename: str, params: Optional[dict] = None) -> ET.Element:
    gazebo = _gazebo_block(root, link_name)
    plugin = ET.SubElement(gazebo, "plugin")
    plugin.set("name", plugin_name)
    plugin.set("filename", filename)
    for k, v in (params or {}).items():
        _dict_to_xml(plugin, k, v)
    return plugin


def set_gazebo_link_flag(root: ET.Element, link_name: str, flag: str, value) -> None:
    """flag in {"selfCollide", "gravity", "kinematic"}."""
    gazebo = _gazebo_block(root, link_name)
    existing = gazebo.find(flag)
    if existing is not None:
        gazebo.remove(existing)
    ET.SubElement(gazebo, flag).text = str(value).lower() if isinstance(value, bool) else str(value)


def set_gazebo_mu(root: ET.Element, link_name: str, mu1: float, mu2: Optional[float] = None) -> None:
    gazebo = _gazebo_block(root, link_name)
    ET.SubElement(gazebo, "mu1").text = str(mu1)
    ET.SubElement(gazebo, "mu2").text = str(mu2 if mu2 is not None else mu1)
