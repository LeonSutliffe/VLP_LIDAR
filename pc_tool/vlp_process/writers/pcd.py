"""Binary PCD writer and directory-entry durability helper.

Scans are saved as binary PCD (switched back from E57 on 2026-09-20 --
the E57 writer was far too slow; see HANDOFF.md). e57_writer.read_pcd_points
reads these files back, for the legacy .pcd -> .e57 conversion path.
"""

from __future__ import annotations

import os
import shutil

import numpy as np

NL = chr(10)


def _comment(text: str) -> str:
    """One '#' comment line (PCD allows them in the header), ASCII only."""
    text = " ".join(str(text).split())
    return "# " + text.encode("ascii", "replace").decode("ascii") + NL


def _header(field_names, n: int, comments=()) -> bytes:
    k = len(field_names)
    return "".join([
        "# .PCD v0.7 - Point Cloud Data file format", NL,
        *(_comment(c) for c in comments),
        "VERSION 0.7", NL,
        "FIELDS " + " ".join(field_names), NL,
        "SIZE " + " ".join(["4"] * k), NL,
        "TYPE " + " ".join(["F"] * k), NL,
        "COUNT " + " ".join(["1"] * k), NL,
        f"WIDTH {n}", NL,
        "HEIGHT 1", NL,
        "VIEWPOINT 0 0 0 1 0 0 0", NL,
        f"POINTS {n}", NL,
        "DATA binary", NL,
    ]).encode("ascii")


class PcdStreamWriter:
    """Binary PCD written a chunk at a time, for scans too big for memory.

    The header holds the point count, which is only known at the end, so
    the points go to a side file first; close() writes the header and
    copies the points after it (disk speed, a few seconds per GB)."""

    def __init__(self, path: str, field_names, comments=()):
        self.path = path
        self.field_names = tuple(field_names)
        self.comments = tuple(comments)   # extra '# ...' header lines, e.g. the project
        self.n = 0
        self._body_path = path + ".points"
        self._body = open(self._body_path, "wb")

    def append(self, columns) -> None:
        """columns: one 1-D array per field, all the same length."""
        rows = np.column_stack([np.asarray(c, dtype=np.float32) for c in columns])
        self._body.write(np.ascontiguousarray(rows).tobytes())
        self.n += rows.shape[0]

    def close(self) -> None:
        self._body.close()
        try:
            with open(self.path, "wb") as f, open(self._body_path, "rb") as body:
                f.write(_header(self.field_names, self.n, self.comments))
                shutil.copyfileobj(body, f, 16 * 1024 * 1024)
                f.flush()
                os.fsync(f.fileno())
        finally:
            os.remove(self._body_path)

    def abort(self) -> None:
        self._body.close()
        for p in (self._body_path, self.path):
            try:
                os.remove(p)
            except OSError:
                pass


def write_pcd(path, points, field_names, progress_cb=None):
    """Writes the first len(field_names) columns of an N-row float array as a binary PCD v0.7
    file: a small text header, then the array's raw bytes -- no per-point
    encoding work, so save time is bounded by disk write speed, not
    Python. Streams in ~8MB chunks (progress_cb gets a real 0.0-1.0
    fraction after each) rather than one giant write, and fsyncs the file
    itself; the caller still needs fsync_durable for the directory entry.
    Layout matches what e57_writer.read_pcd_points reads back (every
    field SIZE 4/TYPE F/COUNT 1)."""
    # Only the first len(field_names) columns are written. Sliced per
    # chunk below, not up front, so dropping columns never makes a full
    # extra copy of a multi-hundred-MB array in RAM.
    n = points.shape[0]
    k = len(field_names)
    header = _header(field_names, n)
    rows_per_chunk = max(1, (8 * 1024 * 1024) // (4 * k))
    with open(path, "wb") as f:
        f.write(header)
        for start in range(0, n, rows_per_chunk):
            chunk = points[start:start + rows_per_chunk, :k]
            f.write(np.ascontiguousarray(chunk, dtype=np.float32).tobytes())
            if progress_cb is not None:
                progress_cb(min(1.0, (start + rows_per_chunk) / n))
        f.flush()
        os.fsync(f.fileno())


def fsync_durable(path: str) -> None:
    """Fsync a just-written file's containing directory entry.

    A file's own fsync (already done by the caller before this) only
    guarantees its *contents* are durable -- it says nothing about the
    *directory entry* that makes the filename findable at all. That's
    separate metadata, on most filesystems (including exFAT), and needs its
    own fsync on the containing directory's own file descriptor to be
    guaranteed durable too (confirmed this gap is real, not theoretical --
    see this project's own history with this exact class of bug, in
    HANDOFF.md). Shared by every code path in this project that writes a
    file onto potentially slow/removable media: the E57 writer, the
    USB-export copy path, and the project-bundle zip writer among them.
    """
    dir_fd = os.open(os.path.dirname(path) or ".", os.O_RDONLY)
    try:
        os.fsync(dir_fd)
    finally:
        os.close(dir_fd)
