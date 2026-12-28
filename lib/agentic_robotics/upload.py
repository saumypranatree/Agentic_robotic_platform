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
