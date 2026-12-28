"""The bridge must always answer with strict JSON, even when the simulation diverges to NaN.

    python3 tests/test_bridge_json.py
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "lib"))
from agentic_robotics.sim_bridge import json_safe  # noqa: E402


def strict(value):
    return json.loads(json.dumps(json_safe(value), allow_nan=False))


def test_non_finite_numbers_become_null():
    got = strict({"positions": [float("nan"), 1.0, float("inf"), -float("inf"), 3], "nested": {"x": (float("nan"), 2)}})
    assert got == {"positions": [None, 1.0, None, None, 3], "nested": {"x": [None, 2]}}, got


def test_everything_else_is_untouched():
    value = {"s": "NaN", "n": None, "b": True, "i": 0, "f": 0.0, "big": 1e308, "l": [[], {}], "neg": -2.5}
    assert strict(value) == value


def test_the_raw_encoder_really_does_fail_strict_parsing():
    # the bug this guards against: Python writes the bare token NaN, which JSON.parse in a browser rejects
    assert "NaN" in json.dumps({"a": float("nan")})
    try:
        json.dumps({"a": float("nan")}, allow_nan=False)
    except ValueError:
        return
    raise AssertionError("allow_nan=False should refuse NaN")


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
    print("bridge json tests passed")
