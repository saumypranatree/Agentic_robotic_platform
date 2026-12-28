"""Where does a device sit on the outside of the link it is mounted on? (pure geometry, no Isaac Sim)

A mount link's frame origin is its joint, usually buried inside the arm, so a device placed at "0 0 0" is hidden
inside the body. The link's outer surface is found from the geometry itself, for any robot:

  1. The link's own geometry is an axis-aligned box in the link's frame; its centre is where the link "extends".
  2. The axis from the link origin to that centre with the largest component, and its sign, is the direction the
     link extends away from its joint: the outward direction (for a tip link, along the tool axis).
  3. The device is put flush against the link's face in that direction, centred on the other two axes.

Boxes are (min_xyz, max_xyz) tuples of metres in the mount link's frame.
"""
from __future__ import annotations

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
    """(axis index, sign) of the face of the link farthest from its origin, or None when it is unclear."""
    c = centre(link_box)
    axis = max(range(3), key=lambda i: abs(c[i]))
    if abs(c[axis]) < AMBIGUOUS_M:
        return None
    return axis, (1 if c[axis] > 0 else -1)


def place_on_outer_face(link_box, device_box) -> dict | None:
    """The shift that puts device_box flush on the outward face of link_box, or None when the link has no clear
    outward side. Returns {"face": "+y", "delta": [dx, dy, dz], "moved": bool}."""
    face = outward_face(link_box)
    if face is None:
        return None
    axis, sign = face
    link_c, dev_c, dev_s = centre(link_box), centre(device_box), size(device_box)
    target = list(link_c)  # centred on the two axes along the face
    edge = link_box[1][axis] if sign > 0 else link_box[0][axis]
    target[axis] = edge + sign * dev_s[axis] / 2.0
    delta = [round(target[i] - dev_c[i], 5) for i in range(3)]
    return {"face": ("+" if sign > 0 else "-") + AXES[axis], "delta": delta,
            "moved": max(abs(d) for d in delta) > MOVED_M}


def add_xyz(xyz: str, delta) -> str:
    """'0 0 0.05' plus [dx, dy, dz] as a URDF xyz string."""
    base = [float(v) for v in str(xyz).split()]
    return " ".join(f"{base[i] + delta[i]:.5f}".rstrip("0").rstrip(".") or "0" for i in range(3))
