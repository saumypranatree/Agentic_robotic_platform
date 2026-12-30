"""Where does a device sit on the outside of the link it is mounted on? (pure geometry, no Isaac Sim)

A mount link's frame origin is its joint, usually buried inside the arm, so a device placed at "0 0 0" is hidden
inside the body. The link's outer surface is found from the geometry itself, for any robot:

  1. The link's own geometry is an axis-aligned box in the link's frame; its centre is where the link "extends".
  2. The axis from the link origin to that centre with the largest component, and its sign, is the direction the
     link extends away from its joint: the outward direction (for a tip link, along the tool axis).
  3. The device is turned so its lens looks in that direction (`mount_pose`), when its lens direction is known.
  4. Its back is put flush against the link's face in that direction, centred on the other two axes.

Boxes are (min_xyz, max_xyz) tuples of metres in the mount link's frame.
"""
from __future__ import annotations

import math

AMBIGUOUS_M = 0.01  # a link whose geometry is centred within 1 cm of its origin has no clear outward side
MOVED_M = 0.001  # shifts under 1 mm are not worth a second import
AXES = "xyz"


def centre(box):
    lo, hi = box
    return [(lo[i] + hi[i]) / 2.0 for i in range(3)]


def size(box):
    lo, hi = box
    return [hi[i] - lo[i] for i in range(3)]


def outward_face(link_box) -> tuple[int, int] | None:
    """(axis index, sign) of the face of the link farthest from its origin, or None when it is unclear.

    A fallback from the link's shape alone: wrong for a wrist that bulges sideways (the Sawyer's). `camera_view.tool_face`
    uses the arm's joints and comes first."""
    c = centre(link_box)
    axis = max(range(3), key=lambda i: abs(c[i]))
    if abs(c[axis]) < AMBIGUOUS_M:
        return None
    return axis, (1 if c[axis] > 0 else -1)


def side_away_from(link_box, parent_box, axis: int) -> int | None:
    """Sign of the end of the link that faces away from its parent link along `axis`; None when they are level."""
    d = centre(link_box)[axis] - centre(parent_box)[axis]
    return None if abs(d) < AMBIGUOUS_M else (1 if d > 0 else -1)


SEAT_MIN_AREA = 0.5  # of the device's cross-section: a part smaller than this is a connector or a screw, not the back
SEAT_MAX_M = 0.02  # never sink a device deeper than this to get past such a part


def seated_box(device_box, part_boxes, lens):
    """device_box with its back moved up to the body: the rearmost part that covers at least half the cross-section.
    A thin connector behind the body (the Sensing cameras' coax plug) would otherwise hold the body off the face."""
    axis = max(range(3), key=lambda i: abs(lens[i]))
    across = [i for i in range(3) if i != axis]
    area = lambda b: size(b)[across[0]] * size(b)[across[1]]  # noqa: E731
    body = [b for b in part_boxes if area(b) >= SEAT_MIN_AREA * area(device_box)]
    if not body:
        return device_box
    lo, hi = list(device_box[0]), list(device_box[1])
    if lens[axis] > 0:  # looks along +axis: the back is the low end
        back = min(b[0][axis] for b in body)
        if back - lo[axis] <= SEAT_MAX_M:
            lo[axis] = back
    else:
        back = max(b[1][axis] for b in body)
        if hi[axis] - back <= SEAT_MAX_M:
            hi[axis] = back
    return tuple(lo), tuple(hi)


def place_on_outer_face(link_box, device_box, face=None, flange_centre=None) -> dict | None:
    """The shift that puts device_box flush on the outward face of link_box, or None when the link has no clear
    outward side. `face` (axis index, sign) overrides the measured one. `flange_centre`: a point on the
    flange's axis to centre the device on, instead of the middle of the link's whole shape.
    Returns {"face": "+y", "delta": [dx, dy, dz], "moved": bool}."""
    face = face or outward_face(link_box)
    if face is None:
        return None
    axis, sign = face
    link_c, dev_c, dev_s = centre(link_box), centre(device_box), size(device_box)
    target = list(flange_centre or link_c)  # centred on the two axes along the face
    edge = link_box[1][axis] if sign > 0 else link_box[0][axis]
    target[axis] = edge + sign * dev_s[axis] / 2.0
    delta = [round(target[i] - dev_c[i], 5) for i in range(3)]
    return {"face": ("+" if sign > 0 else "-") + AXES[axis], "delta": delta,
            "moved": max(abs(d) for d in delta) > MOVED_M}


def add_xyz(xyz: str, delta) -> str:
    """'0 0 0.05' plus [dx, dy, dz] as a URDF xyz string."""
    base = [float(v) for v in str(xyz).split()]
    return " ".join(f"{base[i] + delta[i]:.5f}".rstrip("0").rstrip(".") or "0" for i in range(3))


# --- orientation: back of the device on the face, lens looking away from the link -----------------------------------

LEVEL_MIN = 0.3  # below this the lens points nearly straight up/down and "upright" has no meaning


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _unit(a):
    n = math.sqrt(_dot(a, a))
    return [x / n for x in a]


def apply(rot, v):
    return [_dot(row, v) for row in rot]


def rotated_box(box, rot):
    """Axis-aligned box around `box` after rotating it about the frame origin."""
    corners = [apply(rot, [box[i][0], box[j][1], box[k][2]]) for i in (0, 1) for j in (0, 1) for k in (0, 1)]
    return tuple(min(c[i] for c in corners) for i in range(3)), tuple(max(c[i] for c in corners) for i in range(3))


def to_rpy(rot) -> list[float]:
    """URDF roll/pitch/yaw (R = Rz Ry Rx) of a rotation matrix given as rows."""
    pitch = math.asin(max(-1.0, min(1.0, -rot[2][0])))
    if abs(rot[2][0]) > 1 - 1e-9:  # gimbal lock: put it all in roll
        return [math.atan2(-rot[1][2], rot[1][1]), pitch, 0.0]
    return [math.atan2(rot[2][1], rot[2][2]), pitch, math.atan2(rot[1][0], rot[0][0])]


def lens_from_parts(body_box, lens_box) -> list[float] | None:
    """Which side of the body its lens parts sit on, as a unit axis, or None when they are not clearly on one side."""
    half, off = [s / 2 for s in size(body_box)], [a - b for a, b in zip(centre(lens_box), centre(body_box))]
    ratio = [off[i] / half[i] if half[i] > 0 else 0.0 for i in range(3)]
    axis = max(range(3), key=lambda i: abs(ratio[i]))
    if abs(ratio[axis]) < 0.5:
        return None
    return [math.copysign(1.0, ratio[axis]) if i == axis else 0.0 for i in range(3)]


def up_from_shape(body_box, lens) -> list[float]:
    """An image-up axis for a camera that does not define one: across its long side (a camera bar lies level)."""
    look = max(range(3), key=lambda i: abs(lens[i]))
    s = size(body_box)
    short = min((i for i in range(3) if i != look), key=lambda i: s[i])
    return [1.0 if i == short else 0.0 for i in range(3)]


def mount_pose(link_box, device_box, lens, up, world_up, face=None, flange_centre=None) -> dict | None:
    """Rotation and shift that bolt a device's back onto the link's outward face with its lens looking away from the
    link. Boxes and directions are in the mount link's frame, measured with the device unrotated at the link origin.

    The remaining freedom is the roll about the lens. The device is turned in quarter turns to keep the image upright
    (`world_up` is up in the link's frame, robot at its zero pose); when the lens points straight up or down there is
    no upright, so the device's long side follows the face's long side. `face` overrides the measured outward face."""
    face = face or outward_face(link_box)
    if face is None:
        return None
    axis, sign = face
    out = [float(sign) if i == axis else 0.0 for i in range(3)]
    look = _unit(lens)
    up = _unit([u - _dot(up, look) * f for u, f in zip(up, look)])  # square to the lens
    side = _cross(look, up)

    def rotation(new_up):
        new_side = _cross(out, new_up)
        return [[out[r] * look[c] + new_up[r] * up[c] + new_side[r] * side[c] for c in range(3)] for r in range(3)]

    choices = [[s if i == a else 0.0 for i in range(3)] for a in range(3) if a != axis for s in (1.0, -1.0)]
    if max(_dot(c, world_up) for c in choices) >= LEVEL_MIN:
        rot = rotation(max(choices, key=lambda c: _dot(c, world_up)))
    else:
        a, b = [i for i in range(3) if i != axis]
        wide = size(link_box)[a] >= size(link_box)[b]

        def lies_along(c):
            s = size(rotated_box(device_box, rotation(c)))
            return (s[a] >= s[b]) == wide

        rot = rotation(next((c for c in choices if lies_along(c)), choices[0]))
    placed = place_on_outer_face(link_box, rotated_box(device_box, rot), face, flange_centre)
    return {"face": placed["face"], "delta": placed["delta"], "rotation": rot, "rpy": [round(v, 6) + 0.0 for v in to_rpy(rot)]}
