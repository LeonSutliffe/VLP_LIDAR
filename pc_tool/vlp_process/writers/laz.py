"""LAZ / LAS 1.4 writer via laspy (+ lazrs for compression).

Point format 6: x, y, z (0.1 mm), intensity (VLP reflectivity 0-255),
return number (dual return: 1 = first block of a pair, 2 = second),
gps_time = seconds since scan start on the head's clock, user_data = laser
ring 0-15. The scan header and processing stats ride along as a JSON VLR
(user id "VLP_LIDAR", record 1) so a file always says how it was made.
"""

from __future__ import annotations

import json

import numpy as np


def write_laz(path: str, xyz: np.ndarray, intensity: np.ndarray, ring=None, return_idx=None,
              t_s=None, dual: bool = False, info: dict | None = None, scale: float = 0.0001) -> None:
    import laspy

    hdr = laspy.LasHeader(point_format=6, version="1.4")
    n = xyz.shape[0]
    mins = xyz.min(axis=0) if n else np.zeros(3)
    hdr.offsets = np.floor(mins)
    hdr.scales = np.array([scale, scale, scale])
    hdr.generating_software = "vlp_process"
    hdr.system_identifier = "VLP_LIDAR"
    if info:
        hdr.vlrs.append(laspy.VLR(user_id="VLP_LIDAR", record_id=1, description="scan info JSON",
                                  record_data=json.dumps(info, default=str).encode("utf-8")))
    las = laspy.LasData(hdr)
    las.x, las.y, las.z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    las.intensity = np.clip(intensity, 0, 65535).astype(np.uint16)
    if return_idx is not None:
        las.return_number = (np.asarray(return_idx) + 1).astype(np.uint8)
        las.number_of_returns = np.full(n, 2 if dual else 1, dtype=np.uint8)
    else:
        las.return_number = np.ones(n, dtype=np.uint8)
        las.number_of_returns = np.ones(n, dtype=np.uint8)
    if ring is not None:
        las.user_data = np.asarray(ring, dtype=np.uint8)
    if t_s is not None:
        las.gps_time = np.asarray(t_s, dtype=np.float64)
    las.write(path)   # .laz extension -> compressed with lazrs


class LazStreamWriter:
    """Same points and fields as write_laz, written a chunk at a time.

    The scan header (and anything else known up front) goes in the usual
    VLR. Processing stats are only known at the end, so close() adds them
    as an extended VLR after the points (user id "VLP_LIDAR", record 2)."""

    def __init__(self, path: str, dual: bool = False, info: dict | None = None, scale: float = 0.0001):
        import laspy

        self._laspy = laspy
        self.path = path
        self.dual = dual
        self.scale = scale
        self.info = info
        self.n = 0
        self._writer = None

    def _open(self, xyz: np.ndarray) -> None:
        laspy = self._laspy
        hdr = laspy.LasHeader(point_format=6, version="1.4")
        # Any offset near the scan works: 0.1 mm steps in int32 reach +-214 km.
        hdr.offsets = np.floor(xyz.min(axis=0)) if xyz.shape[0] else np.zeros(3)
        hdr.scales = np.array([self.scale] * 3)
        hdr.generating_software = "vlp_process"
        proj = str((self.info or {}).get("project") or "")
        hdr.system_identifier = (f"VLP_LIDAR {proj}" if proj else "VLP_LIDAR").encode("ascii", "replace").decode()[:31]
        if self.info:
            hdr.vlrs.append(laspy.VLR(user_id="VLP_LIDAR", record_id=1, description="scan info JSON",
                                      record_data=json.dumps(self.info, default=str).encode("utf-8")))
        self._hdr = hdr
        self._writer = laspy.open(self.path, mode="w", header=hdr)

    def append(self, xyz, intensity, ring=None, return_idx=None, t_s=None) -> None:
        xyz = np.asarray(xyz)
        if self._writer is None:
            self._open(xyz)
        n = xyz.shape[0]
        if n == 0:
            return
        rec = self._laspy.ScaleAwarePointRecord.zeros(n, header=self._hdr)
        rec.x, rec.y, rec.z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        rec.intensity = np.clip(intensity, 0, 65535).astype(np.uint16)
        if return_idx is not None:
            rec.return_number = (np.asarray(return_idx) + 1).astype(np.uint8)
            rec.number_of_returns = np.full(n, 2 if self.dual else 1, dtype=np.uint8)
        else:
            rec.return_number = np.ones(n, dtype=np.uint8)
            rec.number_of_returns = np.ones(n, dtype=np.uint8)
        if ring is not None:
            rec.user_data = np.asarray(ring, dtype=np.uint8)
        if t_s is not None:
            rec.gps_time = np.asarray(t_s, dtype=np.float64)
        self._writer.write_points(rec)
        self.n += n

    def close(self, final_info: dict | None = None) -> None:
        if self._writer is None:
            self._open(np.zeros((0, 3)))
        if final_info:
            from laspy.vlrs.vlrlist import VLRList
            self._writer.write_evlrs(VLRList([self._laspy.VLR(
                user_id="VLP_LIDAR", record_id=2, description="scan info JSON, final",
                record_data=json.dumps(final_info, default=str).encode("utf-8"))]))
        self._writer.close()

    def abort(self) -> None:
        try:
            if self._writer is not None:
                self._writer.close()
        except Exception:  # noqa: BLE001 - we are throwing the file away
            pass
        try:
            import os
            os.remove(self.path)
        except OSError:
            pass
