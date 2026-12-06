"""LAS 1.2, point format 0 (x, y, z, intensity). No dependencies."""

from __future__ import annotations

import struct

import numpy as np


def write_las(path: str, xyz: np.ndarray, intensity: np.ndarray, scale: float = 0.0005) -> None:
    n = xyz.shape[0]
    mins = xyz.min(axis=0) if n else np.zeros(3)
    maxs = xyz.max(axis=0) if n else np.zeros(3)
    offset = np.floor(mins)
    header_size, rec_len = 227, 20
    hdr = bytearray(header_size)
    struct.pack_into("<4sHH16sBB32s32sHHHII", hdr, 0,
                     b"LASF", 0, 0, b"\0" * 16, 1, 2,
                     b"VLP_LIDAR".ljust(32, b"\0"), b"vlp_process".ljust(32, b"\0"),
                     1, 2026, header_size, header_size, 0)
    struct.pack_into("<BHI5I", hdr, 104, 0, rec_len, n, n, 0, 0, 0, 0)
    struct.pack_into("<3d3d6d", hdr, 131, scale, scale, scale, *offset,
                     maxs[0], mins[0], maxs[1], mins[1], maxs[2], mins[2])
    rec = np.zeros(n, dtype=[("x", "<i4"), ("y", "<i4"), ("z", "<i4"), ("i", "<u2"),
                             ("flags", "u1"), ("cls", "u1"), ("angle", "i1"), ("user", "u1"), ("src", "<u2")])
    q = np.round((xyz - offset) / scale).astype(np.int64)
    rec["x"], rec["y"], rec["z"] = q[:, 0], q[:, 1], q[:, 2]
    rec["i"] = np.clip(intensity, 0, 65535).astype(np.uint16)
    rec["flags"] = 0b00001001  # return 1 of 1
    with open(path, "wb") as f:
        f.write(hdr)
        f.write(rec.tobytes())
