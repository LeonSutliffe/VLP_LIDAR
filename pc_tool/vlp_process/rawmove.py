"""Moves a converted scan's raw folder (usually on the SD card) into
<output folder>/raw files/<project>/<scan>/.

The raw scan may be the only copy, so across drives it is copied to a
temporary folder first, every file is read back and checked against what
was read from the source, and only then is the original deleted. On the
same drive it is a plain rename, which can't lose anything."""

from __future__ import annotations

import hashlib
import os
import shutil

RAW_DIR = "raw files"
CHUNK = 8 * 1024 * 1024


class MoveError(Exception):
    pass


def raw_root(out_dir: str) -> str:
    return os.path.join(out_dir, RAW_DIR)


def destination(scan_dir: str, out_dir: str, project: str) -> str:
    """Free folder for this scan under raw files/<project>/ (_2, _3 if taken)."""
    base = os.path.join(raw_root(out_dir), project, os.path.basename(os.path.normpath(scan_dir)))
    dest, i = base, 2
    while os.path.exists(dest) or os.path.exists(dest + ".copying"):
        dest, i = f"{base}_{i}", i + 1
    return dest


def is_inside(path: str, folder: str) -> bool:
    try:
        return os.path.commonpath([os.path.abspath(path), os.path.abspath(folder)]) == os.path.abspath(folder)
    except ValueError:   # different drives on Windows
        return False


def _same_device(a: str, b: str) -> bool:
    while not os.path.exists(b):
        b = os.path.dirname(b)
    try:
        return os.stat(a).st_dev == os.stat(b).st_dev
    except OSError:
        return False


def _files(scan_dir: str) -> list[str]:
    out = []
    for root, _dirs, files in os.walk(scan_dir):
        for f in files:
            out.append(os.path.relpath(os.path.join(root, f), scan_dir))
    return sorted(out)


def _hash(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(CHUNK), b""):
            h.update(block)
    return h.hexdigest()


def move_scan(scan_dir: str, out_dir: str, project: str, progress=None) -> str:
    """Moves scan_dir; returns its new path. progress(fraction, text)."""
    say = progress or (lambda f, t="": None)
    scan_dir = os.path.abspath(scan_dir)
    if not os.path.isdir(scan_dir):
        raise MoveError(f"{scan_dir} is not there any more")
    dest = destination(scan_dir, out_dir, project)
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    parent = os.path.dirname(scan_dir)

    if _same_device(scan_dir, os.path.dirname(dest)):
        os.rename(scan_dir, dest)
        _remove_if_empty(parent)
        say(1.0, "moved")
        return dest

    files = _files(scan_dir)
    total = sum(os.path.getsize(os.path.join(scan_dir, f)) for f in files) or 1
    tmp = dest + ".copying"
    done = 0
    sums = {}
    try:
        for rel in files:
            src, dst = os.path.join(scan_dir, rel), os.path.join(tmp, rel)
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            h = hashlib.sha256()
            with open(src, "rb") as fi, open(dst, "wb") as fo:
                for block in iter(lambda: fi.read(CHUNK), b""):
                    h.update(block)
                    fo.write(block)
                    done += len(block)
                    say(0.75 * done / total, f"copying {rel}")
                fo.flush()
                os.fsync(fo.fileno())
            shutil.copystat(src, dst)
            sums[rel] = (h.hexdigest(), os.path.getsize(src))
        checked = 0
        for rel in files:
            dst = os.path.join(tmp, rel)
            want, size = sums[rel]
            if os.path.getsize(dst) != size or _hash(dst) != want:
                raise MoveError(f"the copy of {rel} does not match the original; original left in place")
            checked += size
            say(0.75 + 0.2 * checked / total, f"checking {rel}")
        os.rename(tmp, dest)
    except BaseException:
        shutil.rmtree(tmp, ignore_errors=True)
        raise
    # The copy is complete and checked: now the original can go.
    say(0.97, "removing original")
    for rel in files:
        os.remove(os.path.join(scan_dir, rel))
    for root, _dirs, _files_ in sorted(os.walk(scan_dir), key=lambda t: -len(t[0])):
        _remove_if_empty(root)
    _remove_if_empty(parent)
    say(1.0, "moved")
    return dest


def _remove_if_empty(d: str) -> None:
    try:
        if os.path.isdir(d) and not os.listdir(d):
            os.rmdir(d)
    except OSError:
        pass
