"""End-effector detection on small made-up arms (no real robot), offline.   python3 tests/test_end_effector.py"""
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "lib"))
from agentic_robotics import robot_import as R  # noqa: E402


def urdf(*joints):
    """joints: (name, type, parent, child). Links are created from the names used."""
    links = []
    for _, _, p, c in joints:
        for n in (p, c):
            if n not in links:
                links.append(n)
    body = "".join(f'<link name="{n}"/>' for n in links)
    for name, kind, p, c in joints:
        limit = '<limit lower="-1" upper="1" effort="10" velocity="1"/>' if kind != "fixed" else ""
        body += f'<joint name="{name}" type="{kind}"><parent link="{p}"/><child link="{c}"/><axis xyz="0 0 1"/>{limit}</joint>'
    path = Path(tempfile.mkdtemp()) / "t.urdf"
    path.write_text(f'<robot name="t">{body}</robot>')
    return str(path)


ARM = [("j1", "revolute", "base", "l1"), ("j2", "revolute", "l1", "l2"), ("j3", "revolute", "l2", "l3")]


def test_tool_frame_beside_a_gripper():
    # arm -> fixed flange carrying a gripper (two fingers on revolute joints, different parents) and a tool frame
    d = R.inspect_urdf(urdf(*ARM, ("f", "fixed", "l3", "flange"), ("fg", "fixed", "flange", "grip"), ("ft", "fixed", "flange", "tool"),
                            ("a1", "revolute", "grip", "r1"), ("a2", "revolute", "r1", "r2"),
                            ("b1", "revolute", "grip", "m1"), ("b2", "revolute", "m1", "m2")))
    assert d["end_effector"] == "tool" and d["candidates"] == ["tool"]


def test_fixed_head_on_a_torso_stays_ambiguous():
    # a fixed `head` leaf off the base while the arm hangs below the same base: not a tool frame
    d = R.inspect_urdf(urdf(*ARM, ("hd", "fixed", "base", "head")))
    assert d["end_effector"] is None and set(d["candidates"]) == {"head", "l3"}


def test_two_fixed_leaves_stay_ambiguous():
    d = R.inspect_urdf(urdf(*ARM, ("a", "fixed", "l3", "tool_a"), ("b", "fixed", "l3", "tool_b")))
    assert d["end_effector"] is None


def test_prismatic_gripper_rule_is_unchanged():
    d = R.inspect_urdf(urdf(*ARM, ("p1", "prismatic", "l3", "fing1"), ("p2", "prismatic", "l3", "fing2")))
    assert d["end_effector"] == "l3"


def test_single_leaf_is_unchanged():
    assert R.inspect_urdf(urdf(*ARM))["end_effector"] == "l3"


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
    print("ok")
