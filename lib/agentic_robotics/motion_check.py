"""A fair test move: does each joint track a small nudge?

A drive that cannot reach a target is only at fault if the target is reachable. Arms stand next to
their table, so a nudge in one direction can simply press the arm into it (the UR10e's shoulder
lift does). So the nudge is tried both ways: if one direction tracks, the drive is fine and the
blocked joints are reported as a finding; only when both directions fail is it a failure.

Pure Python (the move is passed in), so it is tested without Isaac Sim.
"""
from __future__ import annotations

NUDGE_RAD = 0.3  # the same nudge as the dashboard's "Test move" button
TOLERANCE_RAD = 0.1


def nudge_target(positions, lower, upper, units, sign: float) -> list[float]:
    """Move every radian joint by sign * NUDGE_RAD, kept inside its limits; metre joints (grippers) stay put."""
    out = []
    for p, lo, hi, unit in zip(positions, lower, upper, units):
        out.append(min(max(p + sign * NUDGE_RAD, lo), hi) if unit == "rad" else p)
    return out


def run(move, home, state: dict, names: list[str] | None = None) -> dict:
    """move(target) -> controller.move_to result; home() returns to the start pose.

    Returns {"ok", "direction": "+"|"-"|None, "max_error", "blocked": [...joint names blocked going +/-...],
             "tries": [{"direction", "max_error", "worst_joint", "effort_saturated": [...]}]}.
    """
    names = names or state.get("joint_names") or [f"joint{i}" for i in range(len(state["positions"]))]
    tries = []
    for sign, label in ((1.0, "+"), (-1.0, "-")):
        target = nudge_target(state["positions"], state["lower"], state["upper"], state["units"], sign)
        result = move(target)
        errors = [abs(e) for e in result["error"]]
        worst = max(range(len(errors)), key=errors.__getitem__)
        tries.append({"direction": label, "max_error": result["max_error"], "worst_joint": names[worst],
                      "blocked": [n for n, e in zip(names, errors) if e > TOLERANCE_RAD],
                      "effort_saturated": [n for n, s in zip(names, result.get("effort_saturated", [])) if s]})
        home()
        if result["max_error"] <= TOLERANCE_RAD:
            other = tries[0] if len(tries) == 2 else None
            blocked = other["blocked"] if other else []
            return {"ok": True, "direction": label, "max_error": result["max_error"], "blocked": blocked, "tries": tries}
    return {"ok": False, "direction": None, "max_error": min(t["max_error"] for t in tries),
            "blocked": sorted({n for t in tries for n in t["blocked"]}), "tries": tries}
