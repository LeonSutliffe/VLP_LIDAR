"""Mount calibration from a calibration scan (one turn at 2 RPM, 30 s).

A full turn of the head shows every direction twice (once on each side of
the puck's spin), so a wrong roll/pitch shows up as doubled, blurred walls.
Two stages:

1. Coarse: grid search over roll and pitch within +-SEARCH_DEG of the
   starting values (the app's rough 45-degree pitch choice), scoring each
   candidate by how many 5 cm voxels the cloud fills (a sharp cloud fills
   fewer). Works even when the start is far off, where plane finding fails.
2. Fine: the Pi's plane method (mount_calibration.py, ported unchanged):
   find the flat surface seen across the widest range of head angles and
   minimise its plane-fit RMS over roll/pitch.

x/y/z come from the app settings (known to 1-2 mm) and are not solved. The
rotation about the base axis (yaw) and z can't be seen from the geometry,
they only move the whole cloud, so they stay as given.
"""

from __future__ import annotations

import math

import numpy as np

from . import pipeline
from .transform import OPTICAL_OFFSET_M, euler_zyx_matrix

SEARCH_DEG = 25.0
COARSE_STEP_DEG = 2.5
VOXEL_M = 0.05


def _to_world(p_sensor, head_rad, mount_xyz, roll_deg, pitch_deg, yaw_deg):
    r = euler_zyx_matrix(math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg))
    q = (p_sensor + np.array([0.0, 0.0, OPTICAL_OFFSET_M])) @ r.T + mount_xyz
    c, s = np.cos(head_rad), np.sin(head_rad)
    return np.stack([q[:, 0] * c - q[:, 1] * s, q[:, 0] * s + q[:, 1] * c, q[:, 2]], axis=1)


def _voxel_count(xyz: np.ndarray, voxel: float = VOXEL_M) -> int:
    v = np.floor(xyz / voxel).astype(np.int64)
    key = (v[:, 0] * 73856093) ^ (v[:, 1] * 19349663) ^ (v[:, 2] * 83492791)
    return int(np.unique(key).size)


def compass_search(objective, x0, step, min_step=1e-4, max_rounds=200):
    x = np.array(x0, dtype=np.float64)
    best = objective(x)
    step = np.array(step, dtype=np.float64)
    for _ in range(max_rounds):
        improved = False
        for i in range(len(x)):
            for sign in (1.0, -1.0):
                cand = x.copy()
                cand[i] += sign * step[i]
                val = objective(cand)
                if val < best:
                    x, best, improved = cand, val, True
        if not improved:
            step *= 0.5
            if np.all(step < min_step):
                break
    return x, best


def _plane_rms(pts):
    if pts.shape[0] < 10:
        return float("inf")
    c = pts - pts.mean(axis=0)
    _, _, vt = np.linalg.svd(c, full_matrices=False)
    return float(np.sqrt(np.mean((c @ vt[-1]) ** 2)))


def _find_planes(points, rng, iterations=400, threshold=0.03, min_inliers=300, rounds=5, max_search=20000):
    """RANSAC, several rounds; returns list of index arrays (largest first)."""
    remaining = np.arange(points.shape[0])
    found = []
    for _ in range(rounds):
        if remaining.size < min_inliers:
            break
        pts = points[remaining]
        sidx = rng.choice(pts.shape[0], size=min(max_search, pts.shape[0]), replace=False)
        sp = pts[sidx]
        best_mask, best_n = None, 0
        for _ in range(iterations):
            a, b, c = sp[rng.choice(sp.shape[0], 3, replace=False)]
            n = np.cross(b - a, c - a)
            nn = np.linalg.norm(n)
            if nn < 1e-9:
                continue
            mask = np.abs((sp - a) @ (n / nn)) <= threshold
            k = int(mask.sum())
            if k > best_n:
                best_n, best_mask = k, mask
        if best_mask is None or best_n < min_inliers * sp.shape[0] / max(pts.shape[0], 1):
            break
        inl = sp[best_mask]
        cen = inl.mean(axis=0)
        _, _, vt = np.linalg.svd(inl - cen, full_matrices=False)
        full = np.abs((pts - cen) @ vt[-1]) <= threshold
        for _ in range(3):  # refit on all inliers
            inl = pts[full]
            cen = inl.mean(axis=0)
            _, _, vt = np.linalg.svd(inl - cen, full_matrices=False)
            full = np.abs((pts - cen) @ vt[-1]) <= threshold
        if full.sum() < min_inliers:
            break
        found.append(remaining[full])
        remaining = remaining[~full]
    return found


def solve(scan: pipeline.RawScan, start_mount: dict, max_points: int = 400_000,
          progress=None, seed: int = 0) -> dict:
    """Returns a dict with success, roll/pitch, before/after numbers, error."""
    say = progress or (lambda f, t="": None)
    say(0.02, "decoding calibration scan")
    # A calibration scan is one turn (~30 s). If one runs much longer, decode
    # only every Nth packet so memory stays bounded (~12 M points at most);
    # the solve samples max_points of them anyway.
    step = max(1, int(np.ceil(scan.n_packets * 384 / 12_000_000)))
    res = pipeline.process(scan, start_mount, keep_sensor=True, packet_step=step)
    rng = np.random.default_rng(seed)
    n = res.xyz_sensor.shape[0]
    if n < 5000:
        return {"success": False, "error": f"only {n} points in the scan"}
    if res.stats["head_turned_deg"] < 300:
        return {"success": False,
                "error": f"head turned only {res.stats['head_turned_deg']:.0f} deg; a calibration scan needs a full turn"}
    idx = rng.choice(n, size=min(max_points, n), replace=False)
    ps, hr = res.xyz_sensor[idx], np.radians(res.head_deg[idx])
    m = start_mount
    mxyz = np.array([m["mount_x"], m["mount_y"], m["mount_z"]])
    yaw = m["mount_yaw_deg"]
    r0, p0 = m["mount_roll_deg"], m["mount_pitch_deg"]

    # 1. coarse grid on voxel occupancy (sub-sample further for speed)
    cidx = rng.choice(ps.shape[0], size=min(120_000, ps.shape[0]), replace=False)
    cps, chr_ = ps[cidx], hr[cidx]
    score = lambda r, p: _voxel_count(_to_world(cps, chr_, mxyz, r, p, yaw))
    before_vox = score(r0, p0)
    offs = np.arange(-SEARCH_DEG, SEARCH_DEG + 1e-9, COARSE_STEP_DEG)
    best = (before_vox, r0, p0)
    total = offs.size ** 2
    k = 0
    for dr in offs:
        for dp in offs:
            k += 1
            v = score(r0 + dr, p0 + dp)
            if v < best[0]:
                best = (v, r0 + dr, p0 + dp)
        say(0.05 + 0.55 * k / total, "coarse search")
    # refine coarse optimum on voxel score at a finer voxel size
    fine_score = lambda x: _voxel_count(_to_world(cps, chr_, mxyz, x[0], x[1], yaw), 0.02)
    x, _ = compass_search(fine_score, [best[1], best[2]], [1.0, 1.0], min_step=0.05)
    roll, pitch = float(x[0]), float(x[1])

    # 2. fine: plane spanning the widest head-angle range
    say(0.65, "fitting planes")
    world = _to_world(ps, hr, mxyz, roll, pitch, yaw)
    planes = _find_planes(world, rng)
    if not planes:
        return {"success": False, "error": "no flat surface found; calibrate in a room with flat walls/floor"}
    span = lambda ix: float(np.ptp(np.mod(np.degrees(hr[ix]), 360.0)))
    planes = [p for p in planes if span(p) > 90.0] or planes
    plane_sets = sorted(planes, key=len, reverse=True)[:3]
    sets = []
    for ix in plane_sets:
        sub = ix if ix.size <= 20000 else rng.choice(ix, 20000, replace=False)
        sets.append((ps[sub], hr[sub]))

    def plane_obj(x):
        return sum(_plane_rms(_to_world(a, b, mxyz, x[0], x[1], yaw)) for a, b in sets) / len(sets)

    before_rms = sum(_plane_rms(_to_world(a, b, mxyz, r0, p0, yaw)) for a, b in sets) / len(sets)
    say(0.8, "refining")
    x, after_rms = compass_search(plane_obj, [roll, pitch], [0.5, 0.5], min_step=0.002)
    roll, pitch = float(x[0]), float(x[1])
    say(1.0, "done")
    return {"success": True, "error": None,
            "mount_roll_deg": roll, "mount_pitch_deg": pitch,
            "start_roll_deg": r0, "start_pitch_deg": p0,
            "plane_rms_before_mm": round(before_rms * 1000, 2),
            "plane_rms_after_mm": round(after_rms * 1000, 2),
            "voxels_before": before_vox, "voxels_after": int(best[0]),
            "planes_used": len(sets), "points_used": int(ps.shape[0])}
