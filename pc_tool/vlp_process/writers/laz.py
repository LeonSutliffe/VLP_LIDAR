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
