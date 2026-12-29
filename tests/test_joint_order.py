"""Spec joints follow the sim's joint order, offline.   python3 tests/test_joint_order.py"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "lib"))
from agentic_robotics.robot_registry import JointSpec, RobotSpec  # noqa: E402


def _spec():
    names = ["j1", "g_r1", "g_l1", "g_r2"]
    joints = tuple(JointSpec(n, -1.0 - i, 1.0 + i, 10.0 + i, 1.0) for i, n in enumerate(names))
    return RobotSpec(key="t", display_name="t", joints=joints, fixed_base=True, home_position=(0.0, 0.1, 0.2, 0.3))


def test_reordered_to_the_sim_order():
    out = _spec().in_order(["j1", "g_l1", "g_r2", "g_r1"])
    assert out.joint_names == ("j1", "g_l1", "g_r2", "g_r1")
    assert out.home_position == (0.0, 0.2, 0.3, 0.1)
    assert [j.lower for j in out.joints] == [-1.0, -3.0, -4.0, -2.0]  # each joint kept its own limits


def test_same_order_is_unchanged():
    spec = _spec()
    assert spec.in_order(list(spec.joint_names)) == spec


def test_different_names_do_not_match():
    spec = _spec()
    assert spec.in_order(["j1", "g_r1", "g_l1", "other"]) is None
    assert spec.in_order(["j1", "g_r1", "g_l1"]) is None


if __name__ == "__main__":
    test_reordered_to_the_sim_order()
    test_same_order_is_unchanged()
    test_different_names_do_not_match()
    print("ok")
