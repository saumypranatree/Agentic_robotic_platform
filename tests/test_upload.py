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


def test_import_path():
    """A robot or camera typed as a path inside the home folder is copied like an upload; everything else is refused."""
    import tempfile
    mount = Path(tempfile.mkdtemp())            # what the container sees as /host_home
    root = Path(tempfile.mkdtemp())
    HOME = "/home/someone"
    (mount / "bots/arm/meshes").mkdir(parents=True)
    (mount / "bots/arm/arm.urdf").write_text("<robot/>")
    (mount / "bots/arm/meshes/a.stl").write_bytes(b"x")
    (mount / "bots/arm/notes.txt").write_text("not allowed, skipped")
    (mount / "bots/cam_urdf/meshes").mkdir(parents=True)
    (mount / "bots/cam_urdf/c.urdf").write_text("<robot/>")
    (mount / "bots/cam_urdf/meshes/c.stl").write_bytes(b"x")
    (mount / "bots/cam.usd").write_bytes(b"usd")
    (mount / "bots/two_urdfs").mkdir()
    (mount / "bots/two_urdfs/a.urdf").write_text("<robot/>")
    (mount / "bots/two_urdfs/b.urdf").write_text("<robot/>")
    (mount / ".ssh").mkdir()
    (mount / ".ssh/key.stl").write_bytes(b"secret")
    (mount / "outside").mkdir()
    (mount / "outside/leak.stl").write_bytes(b"leak")
    (mount / "bots/link").symlink_to(mount / "outside")
    (mount / "bots/arm/sneaky.stl").symlink_to(mount / "outside/leak.stl")

    def imp(uid, path, kind, **kw):
        return U.import_path(uid, path, kind, **{"root": root, "home_mount": mount, "host_home": HOME, **kw})

    out = imp("p1", f"{HOME}/bots/arm", "robot")
    assert out["files"] == 2 and U.list_files("p1", root) == ["robot/arm/arm.urdf", "robot/arm/meshes/a.stl"], U.list_files("p1", root)
    assert imp("p2", f"{HOME}/bots/arm/arm.urdf", "robot")["files"] == 2  # a .urdf file means its folder
    out = imp("p1", f"{HOME}/bots/cam.usd", "camera")
    assert out["camera"] == "camera/cam.usd" and "camera/cam.usd" in U.list_files("p1", root)
    out = imp("p3", f"{HOME}/bots/cam_urdf", "camera")
    assert out["camera"] == "camera/cam_urdf/c.urdf" and out["files"] == 2, out
    assert (root / "p1/robot/arm/arm.urdf").stat().st_mode & 0o777 == 0o666

    def refused(path, kind, text, **kw):
        try:
            imp("px", path, kind, **kw)
        except U.UploadError as e:
            assert text in str(e), (path, str(e))
            return
        raise AssertionError(f"accepted {path!r}")
    refused("bots/arm", "robot", "full path")
    refused("", "robot", "full path")
    refused(f"{HOME}/../etc", "robot", "hidden folder")
    refused(f"{HOME}/bots/../.ssh", "robot", "'..'")
    refused(f"{HOME}/.ssh", "robot", "hidden folder")
    refused("/etc/passwd", "robot", "only paths inside")
    refused(f"{HOME}x/bots", "robot", "only paths inside")
    refused(f"{HOME}/bots/link", "robot", "symbolic link")
    refused(f"{HOME}/bots/missing", "robot", "nothing at")
    refused(f"{HOME}/bots/arm/meshes", "robot", "no .urdf")
    refused(f"{HOME}/bots/arm", "thing", "kind must be")
    refused(f"{HOME}/bots/arm/arm.urdf", "camera", "USD file")
    refused(f"{HOME}/bots/two_urdfs", "camera", "exactly one")
    refused(f"{HOME}/bots/arm", "robot", "no access", host_home="")
    assert "sneaky.stl" not in " ".join(U.list_files("p1", root)), "a symlinked file inside a folder must be skipped"
    # a too-big folder is refused before anything is copied
    big = mount / "big"
    big.mkdir()
    (big / "x.urdf").write_text("<robot/>")
    for i in range(U.MAX_FILES + 1):
        (big / f"m{i}.stl").write_bytes(b"x")
    refused(f"{HOME}/big", "robot", "usable files")
    assert not (root / "px").exists()
    # a camera split over several USD files: what it references in its own folder comes along, nothing else
    split = mount / "split"
    (split / "tex").mkdir(parents=True)
    for name in ("cam.usd", "parts.usd", "tex/a.png", "unrelated.usd"):
        (split / name).write_bytes(b"x")
    (mount / "outside.usd").write_bytes(b"x")
    refs = [split / "cam.usd", split / "parts.usd", split / "tex" / "a.png", mount / "outside.usd", split / ".." / "outside.usd"]
    out = U.import_path("split1", f"{HOME}/split/cam.usd", "camera", root=root, home_mount=mount, host_home=HOME, companions=lambda p: refs)
    assert out["camera"] == "camera/cam.usd"
    assert U.list_files("split1", root) == ["camera/cam.usd", "camera/parts.usd", "camera/tex/a.png"], U.list_files("split1", root)
    # a robot may be a single USD file too, with the files it references
    out = U.import_path("split2", f"{HOME}/split/cam.usd", "robot", root=root, home_mount=mount, host_home=HOME, companions=lambda p: refs)
    assert "camera" not in out
    assert U.list_files("split2", root) == ["robot/cam/cam.usd", "robot/cam/parts.usd", "robot/cam/tex/a.png"], U.list_files("split2", root)
    print("ok import_path")


if __name__ == "__main__":
    main()
    test_import_path()
