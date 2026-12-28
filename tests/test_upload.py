import io
import os
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "lib"))
from agentic_robotics import upload as U  # noqa: E402


def put(root, rel, data=b"x", uid="u1"):
    return U.save_stream(uid, rel, io.BytesIO(data), len(data), root=root)


def refused(root, rel, data=b"x", uid="u1"):
    try:
        put(root, rel, data, uid)
    except U.UploadError as e:
        return str(e)
    return None


def main():
    root = Path(tempfile.mkdtemp())
    # accepted
    assert put(root, "arm/arm.urdf", b"<robot/>")["bytes"] == 8
    assert put(root, "arm/meshes/link1.stl", b"s")["path"] == "arm/meshes/link1.stl"
    assert U.list_files("u1", root) == ["arm/arm.urdf", "arm/meshes/link1.stl"]
    assert put(root, "arm/arm.urdf", b"<robot name='b'/>")  # overwrite allowed
    # refused path tricks
    for bad in ("../evil.urdf", "a/../../evil.urdf", "/etc/x.urdf", "a//b.urdf", "./a.urdf", "a\\b.urdf", "", "a/\x00.urdf"):
        assert refused(root, bad), f"should refuse path {bad!r}"
    # refused types
    for bad in ("run.sh", "x.py", "x.exe", "noext", "x.urdf.sh", "x.so"):
        assert refused(root, bad), f"should refuse type {bad!r}"
    # ids
    for bad in ("", "../x", "a/b", "a b", "x" * 41):
        assert refused(root, "a.urdf", uid=bad), f"should refuse id {bad!r}"
    # size caps (no need to allocate: check_file looks at the declared size)
    try:
        U.check_file("big.usd", U.MAX_FILE_BYTES + 1)
        raise SystemExit("oversize file accepted")
    except U.UploadError:
        pass
    # total cap and file-count cap
    old = U.MAX_TOTAL_BYTES
    U.MAX_TOTAL_BYTES = 10
    assert refused(root, "t/a.stl", b"x" * 20, uid="u2")
    U.MAX_TOTAL_BYTES = old
    oldn = U.MAX_FILES
    U.MAX_FILES = 2
    put(root, "a.stl", uid="u3"); put(root, "b.stl", uid="u3")
    assert refused(root, "c.stl", uid="u3")
    U.MAX_FILES = oldn
    # symlinked directory and symlinked target
    outside = Path(tempfile.mkdtemp())
    os.symlink(outside, root / "u1" / "link")
    assert "symbolic" in (refused(root, "link/x.stl") or "")
    os.symlink(outside / "t.stl", root / "u1" / "arm" / "t.stl")
    assert "symbolic" in (refused(root, "arm/t.stl") or "")
    assert not list(outside.iterdir()), "wrote through a symlink"
    # truncated body leaves nothing behind
    try:
        U.save_stream("u4", "cut.stl", io.BytesIO(b"abc"), 10, root=root)
        raise SystemExit("truncated body accepted")
    except U.UploadError:
        pass
    assert not (root / "u4" / "cut.stl").exists() and not (root / "u4" / "cut.stl.part").exists()
    # permissions are open enough for the host user to delete
    assert (root / "u1" / "arm" / "arm.urdf").stat().st_mode & 0o666 == 0o666
    assert U.delete_upload("u1", root) and not (root / "u1").exists()
    print("upload tests passed")


if __name__ == "__main__":
    main()
