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
    # replacing that gripper removes it and its tool frame, and mounts on the flange they were bolted to
    assert d["replace_mount"] == "flange" and d["gripper_links"] == ["grip", "tool"]


def test_fixed_head_on_a_torso_stays_ambiguous():
    # a fixed `head` leaf off the base while the arm hangs below the same base: not a tool frame
    d = R.inspect_urdf(urdf(*ARM, ("hd", "fixed", "base", "head")))
    assert d["end_effector"] is None and set(d["candidates"]) == {"head", "l3"}


def test_two_fixed_leaves_stay_ambiguous():
    d = R.inspect_urdf(urdf(*ARM, ("a", "fixed", "l3", "tool_a"), ("b", "fixed", "l3", "tool_b")))
    assert d["end_effector"] is None


def test_prismatic_gripper_rule_is_unchanged():
    d = R.inspect_urdf(urdf(*ARM, ("p1", "prismatic", "l3", "fing1"), ("p2", "prismatic", "l3", "fing2")))
    assert d["end_effector"] == "l3" and d["replace_mount"] is None and d["gripper_links"] == ["fing1", "fing2"]


def test_gripper_with_its_own_body_goes_as_a_whole():
    # a Panda-like tip: the fingers slide on a hand that is itself bolted to the arm, so the hand is gripper too
    d = R.inspect_urdf(urdf(*ARM, ("h", "fixed", "l3", "hand"), ("p1", "prismatic", "hand", "f1"), ("p2", "prismatic", "hand", "f2")))
    assert d["end_effector"] == "hand" and d["gripper_links"] == ["hand"] and d["replace_mount"] == "l3"
    left = R.without_links(d, d["gripper_links"])
    assert left["removed_links"] == ["f1", "f2", "hand"] and left["links"] == ["base", "l1", "l2", "l3"]
    assert [j["name"] for j in left["joints"]] == ["j1", "j2", "j3"]


def test_one_moving_jaw_is_a_gripper_by_name_only():
    d = R.inspect_urdf(urdf(*ARM, ("g", "revolute", "l3", "moving_jaw")))
    assert d["end_effector"] == "l3" and d["gripper_links"] == ["moving_jaw"]


def analyse(joints, shaped):
    js = {n: dict(name=n, type=k, parent=p, child=c, lower=-1, upper=1, effort=1, velocity=1, mimic=None) for n, k, p, c in joints}
    links = list(dict.fromkeys(x for _, _, p, c in joints for x in (p, c)))
    return R.analyse("t", "t", links, js, set(shaped))


def test_bare_marker_frames_do_not_hide_the_tip():
    joints = (*ARM, ("b", "fixed", "base", "base_frame"), ("t", "fixed", "l3", "tool0"))
    d = analyse(joints, ["base", "l1", "l2", "l3"])
    assert d["end_effector"] == "tool0"
    by_name = {j["name"]: j for j in d["joints"]}
    assert R.solid_link("tool0", {j["child"]: (j["name"], j["parent"]) for j in d["joints"]}, by_name, set(d["links_with_geometry"])) == "l3"
    # the same frame with a shape (a head on the base) keeps the question open
    assert analyse(joints, ["base", "l1", "l2", "l3", "base_frame"])["end_effector"] is None


def test_closed_loop_is_refused():
    try:
        analyse((*ARM, ("x", "revolute", "l1", "l3")), ["base"])
    except R.UrdfError as exc:
        assert "closed loops" in str(exc)
    else:
        raise AssertionError("a link on two joints was accepted")


def test_single_leaf_is_unchanged():
    assert R.inspect_urdf(urdf(*ARM))["end_effector"] == "l3"


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
    print("ok")
