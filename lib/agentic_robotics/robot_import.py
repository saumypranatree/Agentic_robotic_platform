"""Turn an uploaded URDF into data: an inspection report (links, joints,
end-effector candidates) and a RobotSpec, with no Isaac Sim needed.

The camera wrapper and variant builder also live here so the whole
URDF-side of "add a robot with a camera" is plain Python that can be unit
tested. The USD side (import, camera reference) is in robot_build.py.
"""
from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

from .robot_registry import JointSpec, RobotSpec, USD_DIR

# Used only when the URDF has no <limit effort/velocity>; every use is
# reported as a warning, so approximate drive gains are never silent.
DEFAULT_EFFORT = 10.0
DEFAULT_VELOCITY = 3.0
MIMIC_WARNING = "mimic joints present: they are driven as independent joints here, not mirrored"
MOVABLE = ("revolute", "continuous", "prismatic")
# One moving part at the tip is either a finger or the arm's own last link; only its name can tell them apart.
FINGER_NAME = re.compile(r"jaw|finger|gripper|claw", re.IGNORECASE)


class UrdfError(ValueError):
    """The URDF cannot be used by this platform; the message says why."""


def _f3(text, default="0 0 0"):
    return [float(v) for v in (text or default).split()]


def _parse(path) -> ET.Element:
    path = Path(path)
    if path.suffix.lower() == ".xacro" or "xacro" in path.read_text(errors="ignore")[:2000]:
        raise UrdfError("xacro files are not supported: expand it to a plain .urdf first (xacro robot.xacro > robot.urdf)")
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError as exc:
        raise UrdfError(f"{path.name} is not valid XML: {exc}") from None
    if root.tag != "robot":
        raise UrdfError(f"{path.name}: root element is <{root.tag}>, expected <robot>")
    return root


def inspect_urdf(path) -> dict:
    """Links, joints, the arm chain, end-effector candidates and warnings."""
    root = _parse(path)
    links = [l.get("name") for l in root.findall("link")]
    with_geometry = {l.get("name") for l in root.findall("link") if l.find("visual") is not None or l.find("collision") is not None}
    joints = {}
    for j in root.findall("joint"):
        name, p, c = j.get("name"), j.find("parent").get("link"), j.find("child").get("link")
        lim = j.find("limit")
        mim = j.find("mimic")
        joints[name] = dict(
            name=name, type=j.get("type"), parent=p, child=c,
            lower=float(lim.get("lower", 0)) if lim is not None else None,
            upper=float(lim.get("upper", 0)) if lim is not None else None,
            effort=float(lim.get("effort")) if lim is not None and lim.get("effort") else None,
            velocity=float(lim.get("velocity")) if lim is not None and lim.get("velocity") else None,
            mimic=mim.get("joint") if mim is not None else None,
        )
    return analyse(str(path), root.get("name"), links, joints, with_geometry)


def analyse(file: str, robot: str, links: list, joints: dict, with_geometry: set) -> dict:
    """The inspection report from a robot's links and joints, whatever file they came from (URDF or USD).

    joints: name -> {name, type, parent, child, lower, upper, effort, velocity, mimic}, SI units and radians.
    with_geometry: the links that have a shape of their own (the others are bare frames)."""
    children: dict[str, list[tuple[str, str]]] = {}
    parent_of: dict[str, tuple[str, str]] = {}
    for name, j in joints.items():
        children.setdefault(j["parent"], []).append((name, j["child"]))
        if j["child"] in parent_of:
            raise UrdfError(f"link '{j['child']}' hangs on two joints ({parent_of[j['child']][0]}, {name}): closed loops are not supported")
        parent_of[j["child"]] = (name, j["parent"])

    roots = [n for n in links if n not in parent_of]
    warnings: list[str] = []
    if len(roots) != 1:
        raise UrdfError(f"expected one root link, found {len(roots)}: {roots}")
    if any(j["type"] in ("floating", "planar") for j in joints.values()):
        raise UrdfError("floating/planar joints (free-base robots) are not supported yet: only fixed-base arms")
    for name, j in joints.items():
        if j["type"] in MOVABLE and j["type"] != "continuous" and (j["lower"] is None or j["upper"] is None):
            raise UrdfError(f"joint '{name}' has no <limit lower/upper>")
    if any(j["mimic"] for j in joints.values()):
        warnings.append(MIMIC_WARNING)

    # Walk from each leaf up to the root: the arm chain is the longest path.
    leaves = [n for n in links if n not in children]
    def chain_to_root(leaf):
        out = []
        n = leaf
        while n in parent_of:
            out.append(parent_of[n][0])
            n = parent_of[n][1]
        return list(reversed(out))
    # A bare frame on a fixed joint (a `base` or `flange` marker) that hangs lower on the arm than another leaf
    # cannot be the arm's tip, so it does not make the tip ambiguous.
    reach = {l: sum(joints[j]["type"] in MOVABLE for j in chain_to_root(l)) for l in leaves}
    if with_geometry:
        leaves = [l for l in leaves if reach[l] == max(reach.values()) or l in with_geometry
                  or joints[parent_of[l][0]]["type"] != "fixed"]
    # A gripper is a group of leaf links hanging off the same link, whose joints
    # are movable (fingers). The end effector is the link they hang off.
    finger_leaves = [l for l in leaves if parent_of.get(l) and joints[parent_of[l][0]]["type"] in MOVABLE]
    gripper_groups: dict[str, list[str]] = {}
    for l in finger_leaves:
        gripper_groups.setdefault(parent_of[l][1], []).append(l)
    # One leaf on a revolute joint is the arm's own last link (a 6-axis wrist), not a finger: fingers come in
    # twos, or slide (prismatic).
    gripper_groups = {k: g for k, g in gripper_groups.items()
                      if len(g) >= 2 or any(joints[parent_of[l][0]]["type"] == "prismatic"
                                       or FINGER_NAME.search(l) or FINGER_NAME.search(parent_of[l][0]) for l in g)}
    # Fingers mounted on a deeper wrist link: the end effector is that wrist link's chain end.
    end_effector = replace_mount = None
    candidates = []
    removable = sorted({l for g in gripper_groups.values() for l in g})
    if gripper_groups:
        # Several finger leaves usually share one wrist link; if they have different
        # parents (as in some URDFs) take the one with the most leaves.
        wrist = max(gripper_groups, key=lambda k: len(gripper_groups[k]))
        end_effector = wrist
        candidates.append(wrist)
        if wrist in parent_of and joints[parent_of[wrist][0]]["type"] == "fixed":
            # The link the fingers hang off is itself bolted on (a Panda's hand, an OnRobot body): it is the gripper's
            # own body, so replacing the gripper takes all of it and mounts on what it was bolted to.
            replace_mount, removable = parent_of[wrist][1], [wrist]
    else:
        end_effector = leaves[0] if len(leaves) == 1 else None
        candidates.extend(leaves)
        if end_effector is None:
            # A tool-frame leaf: the only leaf on a fixed joint, while every other leaf is a finger on a
            # movable joint hanging below the same link, and that link sits at the end of the arm (more
            # movable joints above it than fingers below it, so a fixed `head` on a torso does not count).
            # The gripper and that frame share one tip, so the frame is the end effector. Any other layout
            # stays ambiguous (the caller must choose).
            def movable_joints_up_to(link, stop):
                """Movable joints from `link` up to `stop` (None if `stop` is not above it)."""
                count = 0
                while link in parent_of:
                    joint, link = parent_of[link]
                    count += joints[joint]["type"] in MOVABLE
                    if link == stop:
                        return count
                return count if stop is None else None
            fixed_leaves = [l for l in leaves if joints[parent_of[l][0]]["type"] == "fixed"]
            moving_leaves = [l for l in leaves if joints[parent_of[l][0]]["type"] in MOVABLE]
            if len(fixed_leaves) == 1 and moving_leaves and len(fixed_leaves) + len(moving_leaves) == len(leaves):
                tip = parent_of[fixed_leaves[0]][1]
                fingers = [movable_joints_up_to(m, tip) for m in moving_leaves]
                if None not in fingers and movable_joints_up_to(tip, None) >= max(fingers):
                    end_effector = fixed_leaves[0]
                    candidates[:] = [end_effector]
                    # Replacing this gripper takes everything bolted to the flange, its tool frame included.
                    replace_mount = tip
                    removable = sorted(c for _, c in children[tip])
    # One moving jaw: the other jaw is part of the shape of the link it hangs off (SO-100, SO-101). When that link is
    # driven by an arm joint it cannot be removed with the gripper, so only its shape goes.
    jaw_link = next((k for k, g in gripper_groups.items() if len(g) == 1 and FINGER_NAME.search(k)
                     and k in parent_of and joints[parent_of[k][0]]["type"] in MOVABLE), None)
    if replace_mount:
        replace_mount = solid_link(replace_mount, parent_of, joints, with_geometry)
    if end_effector is None:
        warnings.append(f"{len(leaves)} leaf links: the end effector is ambiguous, confirm it")

    return dict(
        file=file, robot=robot, root_link=roots[0], links_with_geometry=sorted(with_geometry),
        links=list(links), joints=list(joints.values()),
        movable_joints=[n for n, j in joints.items() if j["type"] in MOVABLE],
        leaf_links=leaves, end_effector=end_effector, candidates=candidates,
        gripper_links=removable, replace_mount=replace_mount, jaw_link=jaw_link,
        gripper_parent=next(iter(gripper_groups), None),
        warnings=warnings,
    )


def solid_link(link: str, parent_of: dict, joints: dict, with_geometry: set) -> str:
    """`link`, or when it is a bare frame the link with a shape it is rigidly fixed to (itself when there is none)."""
    at = link
    while at not in with_geometry and at in parent_of and joints[parent_of[at][0]]["type"] == "fixed":
        at = parent_of[at][1]
    return at if at in with_geometry else link


def without_links(info: dict, roots: list) -> dict:
    """The inspection report with these links and everything below them taken off."""
    gone = set(roots)
    while True:
        below = {j["child"] for j in info["joints"] if j["parent"] in gone} - gone
        if not below:
            break
        gone |= below
    joints = [j for j in info["joints"] if j["child"] not in gone]
    dropped = [f"joint '{j['name']}'" for j in info["joints"] if j["child"] in gone]
    warnings = [w for w in info["warnings"] if not w.startswith(tuple(dropped)) and (w != MIMIC_WARNING or any(j["mimic"] for j in joints))]
    return {**info, "removed_links": sorted(gone), "links": [l for l in info["links"] if l not in gone], "joints": joints, "warnings": warnings}


def spec_from_urdf(path, key: str, display_name: str, usd_path=None) -> tuple[RobotSpec, list[str]]:
    """RobotSpec from a URDF."""
    return spec_from_info(inspect_urdf(path), key, display_name, usd_path, urdf_path=Path(path))


def spec_from_info(info: dict, key: str, display_name: str, usd_path=None, urdf_path=None) -> tuple[RobotSpec, list[str]]:
    """RobotSpec from an inspection report (see analyse)."""
    warnings = list(info["warnings"])
    joints, home = [], []
    # Base -> tip, breadth first: this is the DOF order Isaac's importer gives the
    # articulation, and the order the registry uses. URDF document order is not.
    by_parent: dict[str, list[dict]] = {}
    for j in info["joints"]:
        by_parent.setdefault(j["parent"], []).append(j)
    ordered, queue = [], [info["root_link"]]
    while queue:
        link = queue.pop(0)
        for j in by_parent.get(link, []):
            ordered.append(j)
            queue.append(j["child"])
    for j in ordered:
        if j["type"] not in MOVABLE:
            continue
        unit = "m" if j["type"] == "prismatic" else "rad"
        lo, hi = j["lower"], j["upper"]
        if j["type"] == "continuous":
            lo, hi = -math.pi, math.pi
            warnings.append(f"joint '{j['name']}' is continuous: limited to +-pi in the spec")
        effort, velocity = j["effort"], j["velocity"]
        if not effort:
            effort = DEFAULT_EFFORT
            warnings.append(f"joint '{j['name']}': no effort limit, assumed {DEFAULT_EFFORT} (drive gains are approximate)")
        if not velocity:
            velocity = DEFAULT_VELOCITY
        joints.append(JointSpec(j["name"], lo, hi, effort, velocity, unit=unit))
        home.append(min(max(0.0, lo), hi))  # 0, clipped into the joint's range
    if not joints:
        raise UrdfError("the robot has no movable joints")
    prim = "/World/" + "".join(p.capitalize() for p in key.split("_"))
    spec = RobotSpec(
        key=key,
        display_name=display_name,
        joints=tuple(joints),
        fixed_base=True,  # free-base robots are rejected in inspect_urdf
        home_position=tuple(home),
        urdf_path=urdf_path,
        usd_path=Path(usd_path) if usd_path else USD_DIR / "custom" / key / f"{key}.usd",
        mount_prim=prim,
        notes=f"Imported from an uploaded {'URDF' if urdf_path else 'USD'}.",
    )
    return spec, warnings


def camera_wrapper_urdf(out_path, link_name: str = "camera_mount", mass: float = 1e-4) -> Path:
    """A minimal device URDF: one massless-ish frame link. The attach script
    fixes it to the robot; the camera USD is then referenced onto this link."""
    out_path = Path(out_path)
    out_path.write_text(
        f'<?xml version="1.0"?>\n<robot name="camera_wrapper">\n'
        f'  <link name="{link_name}">\n'
        f'    <inertial><mass value="{mass}"/>'
        f'<inertia ixx="1e-9" iyy="1e-9" izz="1e-9" ixy="0" ixz="0" iyz="0"/></inertial>\n'
        f'  </link>\n</robot>\n'
    )
    return out_path
