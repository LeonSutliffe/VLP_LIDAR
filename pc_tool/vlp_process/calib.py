"""Mount calibration from a calibration scan (one turn at 2 RPM, 30 s).

A full turn of the head shows every direction twice (once on each side of
the puck's spin), so a wrong roll/pitch shows up as doubled, blurred walls.
Two stages:

1. Coarse: grid search over two tilt corrections within +-SEARCH_DEG of
   the starting values (the app's rough 45-degree pitch choice), scoring each
   candidate by how many 5 cm voxels the cloud fills (a sharp cloud fills
   fewer). Works even when the start is far off, where plane finding fails.
2. Fine: the Pi's plane method (mount_calibration.py, ported unchanged):
   find the flat surface seen across the widest range of head angles and
   minimise its plane-fit RMS over the same two corrections.

The two corrections are small turns about the head's own x and y axes,
applied on top of the starting mount (R = Rx(a) Ry(b) R_start), and the
answer is turned back into roll/pitch/yaw at the end. Searching roll and
pitch directly breaks down when the puck's azimuth 0 points straight up
(pitch 270, Leon's mount as of 2026-12-30): there roll and yaw turn about
the same axis, so a sideways tilt of the puck could not be found at all.
A turn about the head's z (the base axis) can't be seen from the geometry,
it only turns the whole cloud, so it isn't searched.

x/y/z come from the app settings (known to 1-2 mm) and are not solved.
"""

from __future__ import annotations

import math

import numpy as np

from . import pipeline
from .transform import OPTICAL_OFFSET_M, euler_zyx_matrix

SEARCH_DEG = 25.0
COARSE_STEP_DEG = 2.5
VOXEL_M = 0.05
HEADING_KEEP_COS = 0.2   # pitch more than ~12 deg from +-90


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])


def corrected(r_start: np.ndarray, a_deg: float, b_deg: float) -> np.ndarray:
    """The starting mount rotation tilted by a about head x, b about head y."""
    return _rx(math.radians(a_deg)) @ _ry(math.radians(b_deg)) @ r_start


def _near(a: float, ref: float) -> float:
    """a moved by whole turns to within 180 degrees of ref."""
    return a - 360.0 * round((a - ref) / 360.0)


def to_euler_deg(r: np.ndarray, near=(0.0, 0.0, 0.0)) -> tuple[float, float, float]:
    """Rotation matrix -> (roll, pitch, yaw) degrees for euler_zyx_matrix.

    Every rotation has two such triples, (r, p, y) and (r+180, 180-p, y+180);
    this returns the one closest to near (the starting values), so a mount
    that starts at pitch 270 stays near 270 rather than showing -90. Exactly
    at pitch +-90 roll and yaw are the same turn, and near[2] is kept as yaw."""
    pitch = math.asin(max(-1.0, min(1.0, -r[2, 0])))
    if math.hypot(r[2, 1], r[2, 2]) < 1e-9:
        sp = -r[2, 0]
        yaw = math.radians(near[2])
        # r[0,1] = cy sp sr - sy cr, r[1,1] = sy sp sr + cy cr
        roll = (yaw - math.atan2(-r[0, 1], r[1, 1])) / sp
    else:
        roll = math.atan2(r[2, 1], r[2, 2])
        yaw = math.atan2(r[1, 0], r[0, 0])
    a = (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))
    b = (a[0] + 180.0, 180.0 - a[1], a[2] + 180.0)
    cands = [tuple(_near(v, ref) for v, ref in zip(c, near)) for c in (a, b)]
    return min(cands, key=lambda c: sum(abs(v - ref) for v, ref in zip(c, near)))


def _to_world(p_sensor, head_rad, mount_xyz, r):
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
    rs = euler_zyx_matrix(math.radians(r0), math.radians(p0), math.radians(yaw))
    tw = lambda pts, h, x: _to_world(pts, h, mxyz, corrected(rs, x[0], x[1]))

    # 1. coarse grid on voxel occupancy (sub-sample further for speed)
    cidx = rng.choice(ps.shape[0], size=min(120_000, ps.shape[0]), replace=False)
    cps, chr_ = ps[cidx], hr[cidx]
    score = lambda a, b: _voxel_count(tw(cps, chr_, (a, b)))
    before_vox = score(0.0, 0.0)
    offs = np.arange(-SEARCH_DEG, SEARCH_DEG + 1e-9, COARSE_STEP_DEG)
    best = (before_vox, 0.0, 0.0)
    total = offs.size ** 2
    k = 0
    for da in offs:
        for db in offs:
            k += 1
            v = score(da, db)
            if v < best[0]:
                best = (v, da, db)
        say(0.05 + 0.55 * k / total, "coarse search")
    # refine coarse optimum on voxel score at a finer voxel size
    fine_score = lambda x: _voxel_count(tw(cps, chr_, x), 0.02)
    x, _ = compass_search(fine_score, [best[1], best[2]], [1.0, 1.0], min_step=0.05)

    # 2. fine: plane spanning the widest head-angle range
    say(0.65, "fitting planes")
    world = tw(ps, hr, x)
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
        return sum(_plane_rms(tw(a, b, x)) for a, b in sets) / len(sets)

    before_rms = plane_obj((0.0, 0.0))
    say(0.8, "refining")
    x, after_rms = compass_search(plane_obj, x, [0.5, 0.5], min_step=0.002)
    roll, pitch, yaw_out = to_euler_deg(corrected(rs, x[0], x[1]), (r0, p0, yaw))
    # A turn about the head's z only turns the whole cloud, and the tilts
    # above add a little of one. Away from pitch +-90 that turn is all yaw,
    # so give yaw back its starting value (x/y/z are measured in that frame).
    # Near +-90 yaw also carries the sideways tilt, so it stays as solved.
    if abs(math.cos(math.radians(pitch))) > HEADING_KEEP_COS:
        yaw_out = yaw
    say(1.0, "done")
    return {"success": True, "error": None,
            "mount_roll_deg": roll, "mount_pitch_deg": pitch, "mount_yaw_deg": yaw_out,
            "tilt_x_deg": float(x[0]), "tilt_y_deg": float(x[1]),
            "start_roll_deg": r0, "start_pitch_deg": p0, "start_yaw_deg": yaw,
            "plane_rms_before_mm": round(before_rms * 1000, 2),
            "plane_rms_after_mm": round(after_rms * 1000, 2),
            "voxels_before": before_vox, "voxels_after": int(best[0]),
            "planes_used": len(sets), "points_used": int(ps.shape[0])}
