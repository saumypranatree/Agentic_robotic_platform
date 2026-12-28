"""The fair test move, offline: a fake arm whose joint 1 is blocked going + (like the UR10e into its table).

    python3 tests/test_motion_check.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "lib"))
from agentic_robotics import motion_check as M  # noqa: E402

STATE = {"positions": [0.0, 0.0, 0.0, 0.02], "lower": [-6.28, -6.28, -1.0, 0.0], "upper": [6.28, 6.28, 0.2, 0.04],
         "units": ["rad", "rad", "rad", "m"], "joint_names": ["pan", "lift", "wrist", "grip"]}


def fake_arm(blocked_plus=(), blocked_minus=(), saturated=()):
    homed = []

    def move(target):
        err = []
        for i, t in enumerate(target):
            direction = "+" if t > STATE["positions"][i] else "-" if t < STATE["positions"][i] else None
            stuck = (direction == "+" and i in blocked_plus) or (direction == "-" and i in blocked_minus)
            err.append(-0.4 if stuck else 0.001)
        return {"target": target, "error": err, "max_error": max(abs(e) for e in err),
                "effort_saturated": [i in saturated for i in range(len(target))]}
    return move, lambda: homed.append(1), homed


def test_nudge_target():
    t = M.nudge_target(**{"positions": STATE["positions"], "lower": STATE["lower"], "upper": STATE["upper"],
                          "units": STATE["units"], "sign": 1.0})
    assert t == [0.3, 0.3, 0.2, 0.02], t  # wrist stopped at its 0.2 limit, the metre joint untouched
    assert M.nudge_target(STATE["positions"], STATE["lower"], STATE["upper"], STATE["units"], -1.0) == [-0.3, -0.3, -0.3, 0.02]


def test_free_arm_passes_first_try():
    move, home, homed = fake_arm()
    r = M.run(move, home, STATE)
    assert r["ok"] and r["direction"] == "+" and r["blocked"] == [] and len(r["tries"]) == 1 and homed == [1], r


def test_blocked_one_way_still_passes_and_says_which_joint():
    move, home, homed = fake_arm(blocked_plus=(1,))
    r = M.run(move, home, STATE)
    assert r["ok"] and r["direction"] == "-" and r["blocked"] == ["lift"], r
    assert [t["direction"] for t in r["tries"]] == ["+", "-"] and r["tries"][0]["worst_joint"] == "lift"
    assert homed == [1, 1]  # back home after each try


def test_blocked_both_ways_fails():
    move, home, _ = fake_arm(blocked_plus=(1,), blocked_minus=(0,))
    r = M.run(move, home, STATE)
    assert not r["ok"] and r["direction"] is None and set(r["blocked"]) == {"lift", "pan"}, r
    assert r["max_error"] >= 0.4


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
    print("motion check tests passed")
