"""Outer-face placement maths, offline.   python3 tests/test_placement.py"""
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


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
    print("placement tests passed")
