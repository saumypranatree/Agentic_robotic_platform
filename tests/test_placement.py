"""Outer-face placement maths, offline.   python3 tests/test_placement.py"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "lib"))
from agentic_robotics import placement as P  # noqa: E402


def near(a, b, tol=1e-4):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def test_ur10e_wrist3():
    # measured: wrist_3 geometry in its own frame, and the 9 x 2.5 x 2.5 cm RealSense sitting at the origin
    link = ((-0.045, 0.0675, -0.0455), (0.045, 0.1165, 0.0515))
    cam = ((-0.045, -0.0125, -0.0255), (0.045, 0.0125, -0.0005))
    got = P.place_on_outer_face(link, cam)
    assert got["face"] == "+y" and got["moved"], got
    assert near(P.centre(((0, 0, 0), (0, 0, 0))), [0, 0, 0])
    new = tuple(tuple(c + d for c, d in zip(corner, got["delta"])) for corner in cam)
    assert abs(new[0][1] - 0.1165) < 1e-4, new          # the camera's inner face touches the flange face
    assert near(P.centre(new), [0.0, 0.1165 + 0.0125, 0.003], 2e-3), P.centre(new)   # centred on x and z


def test_negative_side_and_other_axes():
    link = ((-0.05, -0.05, -0.30), (0.05, 0.05, -0.02))      # extends along -z
    cam = ((-0.01, -0.01, -0.01), (0.01, 0.01, 0.01))
    got = P.place_on_outer_face(link, cam)
    assert got["face"] == "-z", got
    assert near(got["delta"], [0.0, 0.0, -0.30 - 0.01 - 0.0], 1e-4), got  # camera top touches z=-0.30 from below
    link = ((0.02, -0.04, -0.04), (0.40, 0.04, 0.04))        # extends along +x
    assert P.place_on_outer_face(link, cam)["face"] == "+x"


def test_already_in_place_is_not_moved():
    link = ((-0.05, 0.0, -0.05), (0.05, 0.10, 0.05))
    cam = ((-0.02, 0.10, -0.02), (0.02, 0.12, 0.02))
    got = P.place_on_outer_face(link, cam)
    assert got["face"] == "+y" and not got["moved"], got


def test_unclear_outward_side():
    centred = ((-0.05, -0.05, -0.05), (0.05, 0.05, 0.05))     # geometry centred on the origin
    assert P.outward_face(centred) is None
    assert P.place_on_outer_face(centred, centred) is None


def test_add_xyz():
    assert P.add_xyz("0 0 0", [0.0, 0.1165, 0.003]) == "0 0.1165 0.003"
    assert P.add_xyz("0 0 0.05", [0.01, 0, -0.05]) == "0.01 0 0"
    assert P.add_xyz("1 2 3", [0, 0, 0]) == "1 2 3"


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def test_back_on_the_face_and_lens_outward_for_every_face_and_lens():
    axes = [[s if i == a else 0.0 for i in range(3)] for a in range(3) for s in (1.0, -1.0)]
    cam = ((-0.06, -0.027, -0.015), (0.06, 0.0, 0.014))
    for out in axes:
        link = tuple(tuple(0.05 * o + e for o in out) for e in (-0.04, 0.04))
        for lens in axes:
            for up in (a for a in axes if abs(sum(x * y for x, y in zip(a, lens))) < 0.5):
                for world_up in axes:
                    got = P.mount_pose(link, cam, lens, up, world_up)
                    rot = rpy_matrix(*got["rpy"])  # what the URDF importer will apply
                    assert near(P.apply(rot, lens), out), (out, lens, got)
                    if abs(sum(x * y for x, y in zip(world_up, out))) < 0.5:
                        assert near(P.apply(rot, up), world_up), (out, lens, up, world_up, got)
                    lo, hi = P.rotated_box(cam, rot)
                    k = max(range(3), key=lambda i: abs(out[i]))
                    back, face = (lo[k], link[1][k]) if out[k] > 0 else (hi[k], link[0][k])
                    assert abs(back + got["delta"][k] - face) < 1e-4, got


def test_side_away_from_the_parent():
    wrist, before = ((-0.042, -0.042, -0.04), (0.042, 0.068, 0.024)), ((-0.05, -0.02, -0.15), (0.04, 0.08, -0.046))  # Sawyer
    assert P.outward_face(wrist) == (1, 1)  # the shape alone picks the sideways bulge
    assert P.side_away_from(wrist, before, 2) == 1
    assert P.side_away_from(before, wrist, 2) == -1 and P.side_away_from(wrist, wrist, 2) is None


def test_centred_on_the_flange_not_on_the_shape():
    link = ((0.0, -0.087, -0.03), (0.084, 0.087, 0.104))  # ARX L5 link6: a body that sticks up off the flange axis
    cam = ((-0.01, -0.05, -0.01), (0.01, 0.05, 0.01))
    assert near(P.place_on_outer_face(link, cam, (0, 1))["delta"], [0.094, 0.0, 0.037])
    assert near(P.place_on_outer_face(link, cam, (0, 1), (0.0, 0.0, 0.0))["delta"], [0.094, 0.0, 0.0])


def test_straight_down_lens_lies_along_the_long_side():
    link = ((-0.02, -0.07, 0.0), (0.02, 0.07, 0.06))
    cam = ((-0.06, -0.01, -0.01), (0.06, 0.01, 0.01))
    got = P.mount_pose(link, cam, [0, 1, 0], [0, 0, 1], [0, 0, -1])
    s = P.size(P.rotated_box(cam, got["rotation"]))
    assert s[1] > s[0], s


def test_lens_side_from_parts():
    body = ((-0.0449, -0.0125, -0.0251), (0.045, 0.0125, 0.0))  # measured on the RealSense D435i model
    lens = P.lens_from_parts(body, ((-0.0343, -0.0033, -0.0042), (0.0333, 0.0033, -0.0011)))
    assert lens == [0.0, 0.0, 1.0] and P.up_from_shape(body, lens) == [0.0, 1.0, 0.0]
    assert P.lens_from_parts(body, body) is None  # lens parts spread over the whole body: unknown, not a guess


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
    print("placement tests passed")


def test_seated_box_skips_a_connector_behind_the_body():
    from agentic_robotics.placement import seated_box

    device = ((0.0, -0.015, -0.015), (0.06, 0.015, 0.015))
    body = ((0.011, -0.015, -0.015), (0.06, 0.015, 0.015))
    plug = ((0.0, -0.01, 0.0), (0.018, 0.01, 0.012))
    assert seated_box(device, [body, plug], (1, 0, 0))[0][0] == 0.011
    assert seated_box(device, [plug], (1, 0, 0)) == device  # nothing big enough to be the back
    front_plate = ((0.05, -0.015, -0.015), (0.06, 0.015, 0.015))
    assert seated_box(device, [front_plate], (1, 0, 0)) == device  # too deep to sink


def test_one_moving_jaw_marks_the_wrist_as_carrying_the_other():
    from agentic_robotics.robot_import import analyse

    def joint(name, kind, parent, child):
        return dict(name=name, type=kind, parent=parent, child=child, lower=-1, upper=1, effort=1, velocity=1, mimic=None)

    joints = {j["name"]: j for j in [joint("pan", "revolute", "base", "wrist"), joint("roll", "revolute", "wrist", "gripper"),
                                     joint("grip", "revolute", "gripper", "moving_jaw")]}
    info = analyse("x", "x", ["base", "wrist", "gripper", "moving_jaw"], joints, {"base", "wrist", "gripper", "moving_jaw"})
    assert info["jaw_link"] == "gripper" and info["gripper_links"] == ["moving_jaw"]
