"""Pure parts of the camera view, offline.   python3 tests/test_camera_view.py"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "lib"))
from agentic_robotics import camera_view as C  # noqa: E402


def test_pick_camera():
    assert C.pick_camera([]) is None
    assert C.pick_camera(["/r/cam/depth", "/r/cam/rgb_camera", "/r/cam/left"]) == "/r/cam/rgb_camera"
    assert C.pick_camera(["/r/cam/b_cam", "/r/cam/a_cam"]) == "/r/cam/a_cam"           # no preference: first by path
    assert C.pick_camera(["/r/rgb_rig/zzz", "/r/depth/aaa"]) == "/r/depth/aaa"          # a parent's name does not count
    assert C.pick_camera(["/r/cam/left", "/r/cam/depth"]) == "/r/cam/left"             # no rgb: left beats depth

if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
    print("camera view tests passed")
