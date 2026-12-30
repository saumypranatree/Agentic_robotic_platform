"""Safe storage for files uploaded from the dashboard.

The bridge listens on the host network without authentication, so every
rule here is enforced before any byte is written: relative paths only, an
extension allowlist, size and count caps, and nothing outside uploads/<id>/.
No Isaac Sim imports, so it is unit-testable on its own.
"""
from __future__ import annotations

import os
import re
import shutil
from pathlib import Path, PurePosixPath

REPO_ROOT = Path(__file__).resolve().parents[2]
UPLOAD_ROOT = REPO_ROOT / "uploads"

ALLOWED_EXT = {
    ".urdf", ".stl", ".obj", ".dae", ".mtl", ".png", ".jpg", ".jpeg",
    ".usd", ".usda", ".usdc", ".usdz",
}
MAX_FILE_BYTES = 200 * 1024 * 1024
MAX_TOTAL_BYTES = 600 * 1024 * 1024
MAX_FILES = 600
_ID_RE = re.compile(r"^[A-Za-z0-9_-]{1,40}$")


class UploadError(ValueError):
    """The upload is refused; the message is safe to show to the user."""


def _clean_relative(rel: str) -> PurePosixPath:
    if not rel or "\x00" in rel or "\\" in rel:
        raise UploadError("empty or invalid file path")
    p = PurePosixPath(rel)
    # Check the raw text: PurePosixPath would quietly turn "a//b" or "./a" into clean paths.
    if rel.startswith("/") or any(part in ("", ".", "..") for part in rel.split("/")):
        raise UploadError(f"path must be relative with no '..': {rel!r}")
    if len(p.parts) > 12 or len(rel) > 300:
        raise UploadError("path too deep or too long")
    return p


def upload_dir(upload_id: str, root: Path = UPLOAD_ROOT) -> Path:
    if not _ID_RE.match(upload_id or ""):
        raise UploadError("upload id must be 1-40 characters of letters, digits, _ or -")
    return root / upload_id


def check_file(rel: str, size: int) -> PurePosixPath:
    p = _clean_relative(rel)
    if p.suffix.lower() not in ALLOWED_EXT:
        raise UploadError(f"file type {p.suffix or '(none)'!r} is not allowed: {rel!r}")
    if size > MAX_FILE_BYTES:
        raise UploadError(f"{rel!r} is {size / 1e6:.0f} MB; the limit is {MAX_FILE_BYTES // 1_000_000} MB per file")
    return p


def _usage(base: Path) -> tuple[int, int]:
    files = [f for f in base.rglob("*") if f.is_file()] if base.exists() else []
    return len(files), sum(f.stat().st_size for f in files)


def save_stream(upload_id: str, rel: str, stream, size: int, root: Path = UPLOAD_ROOT) -> dict:
    """Write exactly `size` bytes from `stream` to uploads/<id>/<rel>."""
    p = check_file(rel, size)
    base = upload_dir(upload_id, root)
    n_files, n_bytes = _usage(base)
    target = base.joinpath(*p.parts)
    replacing = target.is_file()
    if not replacing and n_files + 1 > MAX_FILES:
        raise UploadError(f"too many files (limit {MAX_FILES})")
    if n_bytes + size - (target.stat().st_size if replacing else 0) > MAX_TOTAL_BYTES:
        raise UploadError(f"upload is over the {MAX_TOTAL_BYTES // 1_000_000} MB total limit")

    # No symlink anywhere on the way down, and the result must stay inside base.
    cur = base
    for part in p.parts[:-1]:
        cur = cur / part
        if cur.is_symlink():
            raise UploadError("path crosses a symbolic link")
    if target.is_symlink():
        raise UploadError("target is a symbolic link")
    if not target.resolve().is_relative_to(base.resolve()):
        raise UploadError("path escapes the upload folder")

    target.parent.mkdir(parents=True, exist_ok=True)
    tmp = target.with_name(target.name + ".part")
    remaining = size
    try:
        with open(tmp, "wb") as out:
            while remaining:
                chunk = stream.read(min(1 << 20, remaining))
                if not chunk:
                    raise UploadError("connection closed before the whole file arrived")
                out.write(chunk)
                remaining -= len(chunk)
        os.replace(tmp, target)
    finally:
        if tmp.exists():
            tmp.unlink()
    # The container may run as root; keep files removable by the host user.
    for d in [target.parent, *target.parent.parents]:
        if d == base.parent:
            break
        try:
            os.chmod(d, 0o777)
        except OSError:
            pass
    os.chmod(target, 0o666)
    return {"upload": upload_id, "path": str(p), "bytes": size}


def _scan_source(folder: Path) -> list[Path]:
    """Allowed files under folder (symlinks are never followed), refusing early on a folder that is far too big."""
    found, total = [], 0
    for dirpath, dirnames, filenames in os.walk(folder, followlinks=False):
        dirnames[:] = [d for d in dirnames if not d.startswith(".") and not (Path(dirpath) / d).is_symlink()]
        for name in filenames:
            f = Path(dirpath) / name
            if f.suffix.lower() not in ALLOWED_EXT or f.is_symlink() or name.startswith("."):
                continue
            size = f.stat().st_size
            if size > MAX_FILE_BYTES:
                raise UploadError(f"{f.name!r} is {size / 1e6:.0f} MB; the limit is {MAX_FILE_BYTES // 1_000_000} MB per file")
            found.append(f)
            total += size
            if len(found) > MAX_FILES:
                raise UploadError(f"more than {MAX_FILES} usable files under {folder.name!r}: point at the robot's own folder")
            if total > MAX_TOTAL_BYTES:
                raise UploadError(f"{folder.name!r} holds more than {MAX_TOTAL_BYTES // 1_000_000} MB of usable files")
    return found


def import_path(upload_id: str, host_path: str, kind: str, root: Path = UPLOAD_ROOT,
                home_mount: Path = Path("/host_home"), host_home: str = "", companions=None) -> dict:
    """Copy a robot or camera from a path the user typed into uploads/<id>/, as if it had been uploaded.

    host_path is a path on the user's machine; only paths inside their home folder (visible to the sim at
    home_mount, read-only) are accepted, never through a symlink, never through a hidden folder such as .ssh.
    kind: "robot" (a folder, a .urdf file meaning its folder, or a USD file), "camera" (a USD file, or a folder holding a URDF).
    companions(path) -> the files a single USD references; those in its own folder are copied with it (a robot or
    camera is often split over several USD files). Without it only the named file is copied.
    Files land where the browser upload would put them: robot/<folder>/..., camera/<name> or camera/<folder>/...
    Returns {"upload_id", "camera"?: path, "files", "bytes"}.
    """
    if kind not in ("robot", "camera"):
        raise UploadError("kind must be 'robot' or 'camera'")
    text = (host_path or "").strip()
    if not text or "\x00" in text or not text.startswith("/"):
        raise UploadError("give the full path, starting with / (copy it from the file manager)")
    if not host_home or not home_mount.is_dir():
        raise UploadError("this sim has no access to your home folder (is ./docker-compose.yml up to date? restart the container)")
    home = host_home.rstrip("/")
    if text != home and not text.startswith(home + "/"):
        raise UploadError(f"only paths inside {home} can be read; got {text!r}")
    rel = Path(text[len(home):].lstrip("/"))
    if any(part in ("..", ".") or part.startswith(".") for part in rel.parts):
        raise UploadError("paths with '..' or a hidden folder (.something) are refused")
    src = home_mount / rel
    cur = home_mount
    for part in rel.parts:  # no symlink anywhere on the way: the check is on the lexical path
        cur = cur / part
        if cur.is_symlink():
            raise UploadError(f"{cur.name!r} is a symbolic link; give the real path")
    if not src.exists():
        raise UploadError(f"nothing at {text!r} (the sim sees your home folder read-only; is the path spelled exactly?)")

    if src.is_file() and src.suffix.lower() == ".urdf" and kind == "robot":
        src = src.parent
    if src.is_file():
        if kind == "robot" and src.suffix.lower() not in (".usd", ".usda", ".usdc", ".usdz"):
            raise UploadError("give the robot's folder, its .urdf file or its USD file")
        if src.suffix.lower() not in (".usd", ".usda", ".usdc", ".usdz"):
            raise UploadError("a single camera file must be a USD file; for a URDF camera give its folder")
        files, prefix = [src], "camera" if kind == "camera" else f"robot/{src.stem}"
        for f in sorted({Path(c) for c in companions(src)} if companions else ()):
            inside = f != src and f.is_relative_to(src.parent) and ".." not in f.parts
            if inside and f.is_file() and f.suffix.lower() in ALLOWED_EXT and f.resolve().is_relative_to(src.parent.resolve()):
                files.append(f)
        camera = f"camera/{src.name}" if kind == "camera" else None
    elif src.is_dir():
        files = _scan_source(src)
        if not files:
            raise UploadError(f"no URDF, mesh, image or USD files under {text!r}")
        if kind == "robot":
            if not any(f.suffix.lower() in (".urdf", ".usd", ".usda", ".usdc", ".usdz") for f in files):
                raise UploadError(f"no .urdf or USD file under {text!r}")
            prefix = f"robot/{src.name}"
        else:
            urdfs = [f for f in files if f.suffix.lower() == ".urdf"]
            usds = [f for f in files if f.suffix.lower() in (".usd", ".usda", ".usdc", ".usdz")]
            if len(urdfs) != 1 and not (not urdfs and len(usds) == 1):
                raise UploadError("a camera folder must hold exactly one .urdf (or, with no URDF, exactly one USD file)")
            prefix = f"camera/{src.name}"
        camera = None
    else:
        raise UploadError(f"{text!r} is neither a file nor a folder")

    base = upload_dir(upload_id, root)
    n_files, n_bytes = _usage(base)
    new_bytes = sum(f.stat().st_size for f in files)
    if n_files + len(files) > MAX_FILES or n_bytes + new_bytes > MAX_TOTAL_BYTES:
        raise UploadError("the upload would go over the file-count or total-size limit")
    src_root = src.parent if src.is_file() else src
    for f in files:
        dest = f"{prefix}/{f.relative_to(src_root).as_posix()}"
        with open(f, "rb") as stream:
            save_stream(upload_id, dest, stream, f.stat().st_size, root)
    if camera is None and kind == "camera":
        pick = next((f for f in files if f.suffix.lower() == ".urdf"), files[0])
        camera = f"{prefix}/{pick.relative_to(src_root).as_posix()}"
    out = {"upload_id": upload_id, "files": len(files), "bytes": new_bytes}
    if camera:
        out["camera"] = camera
    return out


def list_files(upload_id: str, root: Path = UPLOAD_ROOT) -> list[str]:
    base = upload_dir(upload_id, root)
    if not base.is_dir():
        raise UploadError(f"no upload named {upload_id!r}")
    return sorted(str(f.relative_to(base)) for f in base.rglob("*") if f.is_file())


def delete_upload(upload_id: str, root: Path = UPLOAD_ROOT) -> bool:
    base = upload_dir(upload_id, root)
    if base.is_dir():
        shutil.rmtree(base)
        return True
    return False


def open_permissions(folder: Path) -> None:
    """Let the host user read, change and delete files the container created as root."""
    import os

    for path in [folder, *folder.rglob("*")]:
        if not path.is_symlink():
            os.chmod(path, 0o777 if path.is_dir() else 0o666)
