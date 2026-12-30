"""Auto-level: find the floor under the scanner and turn the cloud so the
floor is flat (Leon, 2026-12-30).

The head turns about its own z axis, so a tripod that isn't quite level
tilts the whole cloud by the same small angle. That is one rotation for the
whole scan: find the floor in a quick low-res pass, then turn every point
by the smallest rotation that makes the floor's normal point straight up.
The origin stays on the head's turning axis and heading (x) is kept, so
only the tilt changes; nothing is moved or cut.

The floor is the lowest large flat surface below the scanner that is within
MAX_TILT_DEG of level. If there isn't one (outdoors on a slope, scanner on
a table with no floor in view, tilt too big to be a tripod error), the cloud
is left as it is and the report says why.
"""

from __future__ import annotations

import math

import numpy as np

MAX_TILT_DEG = 8.0          # bigger than this is a slope or a mistake, not a tripod error
MIN_BELOW_M = 0.3           # floor candidates are at least this far below the head
INLIER_M = 0.03             # RANSAC distance to a plane
REFINE_M = 0.015            # tighter distance for the final fit
MIN_FLOOR_POINTS = 2000     # in the low-res pass
MIN_FLOOR_SHARE = 0.01      # of the points used to look for it
MAX_FIT_POINTS = 200_000


def _fit_plane(p: np.ndarray):
    """Least-squares plane: (unit normal pointing up, centroid, rms)."""
    c = p.mean(axis=0)
    _, s, vt = np.linalg.svd(p - c, full_matrices=False)
    n = vt[2]
    if n[2] < 0:
        n = -n
    return n, c, float(s[2] / math.sqrt(len(p)))


def find_floor(xyz: np.ndarray, max_tilt_deg: float = MAX_TILT_DEG, seed: int = 0) -> dict:
    """xyz: (N,3) cloud in the scan frame (z = head axis). Returns a dict with
    found=True and normal/height/tilt, or found=False and reason."""
    xyz = np.asarray(xyz, dtype=np.float64)
    below = xyz[np.isfinite(xyz).all(axis=1) & (xyz[:, 2] < -MIN_BELOW_M)]
    if len(below) < MIN_FLOOR_POINTS:
        return {"found": False, "reason": "too few points below the scanner"}
    rng = np.random.default_rng(seed)
    if len(below) > MAX_FIT_POINTS:
        below = below[rng.choice(len(below), MAX_FIT_POINTS, replace=False)]
    cos_max = math.cos(math.radians(max_tilt_deg))

    # Up to 4 near-level planes, biggest first, each found on what the
    # previous ones left over (floor, table tops, steps, a bench...).
    planes, left = [], below
    for _ in range(4):
        if len(left) < MIN_FLOOR_POINTS:
            break
        best_n, best_d, best_cnt = None, 0.0, 0
        for _ in range(300):
            a, b, c = left[rng.choice(len(left), 3, replace=False)]
            n = np.cross(b - a, c - a)
            ln = np.linalg.norm(n)
            if ln < 1e-9:
                continue
            n = n / ln
            if n[2] < 0:
                n = -n
            if n[2] < cos_max:
                continue
            d = float(n @ a)
            cnt = int((np.abs(left @ n - d) < INLIER_M).sum())
            if cnt > best_cnt:
                best_n, best_d, best_cnt = n, d, cnt
        if best_n is None or best_cnt < MIN_FLOOR_POINTS:
            break
        mask = np.abs(left @ best_n - best_d) < INLIER_M
        n, cen, _ = _fit_plane(left[mask])
        planes.append({"n": n, "c": cen, "count": int(mask.sum()), "pts": left[mask]})
        left = left[~mask]
    if not planes:
        return {"found": False, "reason": f"no flat surface within {max_tilt_deg:g}° of level below the scanner"}

    # The floor: the lowest plane that is a decent size next to the biggest.
    big = max(p["count"] for p in planes)
    floor = min((p for p in planes if p["count"] >= 0.3 * big), key=lambda p: p["c"][2])
    if floor["count"] < MIN_FLOOR_SHARE * len(below):
        return {"found": False, "reason": "flat surface below the scanner is too small to trust"}

    # Refine on the floor points close to the plane, twice.
    n, cen = floor["n"], floor["c"]
    pts = floor["pts"]
    for _ in range(2):
        near = pts[np.abs((pts - cen) @ n) < REFINE_M]
        if len(near) < 100:
            break
        n, cen, _ = _fit_plane(near)
    rms = float(np.sqrt(np.mean(((pts - cen) @ n)[np.abs((pts - cen) @ n) < REFINE_M] ** 2)))
    tilt = math.degrees(math.acos(min(1.0, float(n[2]))))
    if tilt > max_tilt_deg:
        return {"found": False, "reason": f"floor tilts {tilt:.1f}°, more than {max_tilt_deg:g}°"}
    # Which way the floor rises: downhill direction in the scan frame.
    toward = math.degrees(math.atan2(n[1], n[0])) % 360.0 if tilt > 1e-6 else 0.0
    return {"found": True, "normal": [float(v) for v in n],
            "tilt_deg": round(tilt, 3), "tilt_toward_deg": round(toward, 1),
            "floor_below_head_m": round(float(-(n @ cen)), 4),
            "floor_rms_mm": round(rms * 1000.0, 1), "floor_points": int(floor["count"])}


def rotation_to_up(normal) -> np.ndarray:
    """Smallest rotation that turns normal onto +z (keeps heading)."""
    n = np.asarray(normal, dtype=np.float64)
    n = n / np.linalg.norm(n)
    z = np.array([0.0, 0.0, 1.0])
    v = np.cross(n, z)
    s, c = np.linalg.norm(v), float(n @ z)
    if s < 1e-12:
        return np.eye(3)
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]]) / s
    ang = math.atan2(s, c)
    return np.eye(3) + math.sin(ang) * k + (1 - math.cos(ang)) * (k @ k)


def apply(xyz: np.ndarray, rot: np.ndarray | None) -> np.ndarray:
    return xyz if rot is None else xyz @ np.asarray(rot).T
