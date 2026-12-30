"""Bump check: did the tripod move partway through a scan?

The head turns many times in one scan, and every full turn sees the whole
room. If nothing moved, the last turn lands exactly on top of the first.
So: keep a thinned copy of the first and the last full turn while the scan
is converted, then line the last turn up with the first (point-to-plane
ICP on a voxel grid, numpy only) and report how far it had to move.

Anything the two turns share cancels out (mount calibration, timing,
encoder offsets), so the check only sees real movement of the scanner, and
people walking past are mostly thrown out as outliers.

    bc = BumpCheck(proc)            # proc: pipeline.Processing
    for res in proc.chunks():
        bc.add(res)
    proc.stats["bump_check"] = bc.result()

The warning limits are first guesses and need tuning on real scans.
"""

from __future__ import annotations

import math

import numpy as np

# Warn when the last turn sits further than this from the first.
WARN_SHIFT_MM = 10.0
WARN_ROTATION_DEG = 0.1

MAX_POINTS = 150_000          # per turn kept for the check
MAX_RANGE_M = 40.0            # far points are sparse and noisy; leave them out
VOXELS_M = (0.5, 0.25, 0.12, 0.06)
ITERATIONS = 8
MIN_POINTS_PER_VOXEL = 6


def _rot(w: np.ndarray) -> np.ndarray:
    """Rotation matrix for rotation vector w (radians)."""
    a = float(np.linalg.norm(w))
    if a < 1e-12:
        return np.eye(3)
    k = w / a
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * kx + (1 - math.cos(a)) * kx @ kx


def _keys(p: np.ndarray, v: float) -> np.ndarray:
    q = np.floor(p / v).astype(np.int64) + (1 << 20)
    return (q[:, 0] << 42) | (q[:, 1] << 21) | q[:, 2]


class _Planes:
    """Local planes of the reference cloud, one per voxel."""

    def __init__(self, ref: np.ndarray, v: float):
        k = _keys(ref, v)
        order = np.argsort(k, kind="stable")
        k, p = k[order], ref[order]
        uniq, start, count = np.unique(k, return_index=True, return_counts=True)
        idx = np.repeat(np.arange(uniq.size), count)
        n = count.astype(np.float64)[:, None]
        mean = np.zeros((uniq.size, 3))
        np.add.at(mean, idx, p)
        mean /= n
        d = p - mean[idx]
        cov = np.zeros((uniq.size, 3, 3))
        np.add.at(cov, idx, d[:, :, None] * d[:, None, :])
        cov /= n[:, :, None]
        ok = count >= MIN_POINTS_PER_VOXEL
        evals, evecs = np.linalg.eigh(cov[ok])
        # Flat enough: thinnest direction much thinner than the next one.
        flat = evals[:, 0] < 0.08 * np.maximum(evals[:, 1], 1e-12)
        self.keys = uniq[ok][flat]
        self.centre = mean[ok][flat]
        self.normal = evecs[flat][:, :, 0]
        self.v = v

    def match(self, p: np.ndarray):
        k = _keys(p, self.v)
        i = np.searchsorted(self.keys, k)
        i = np.clip(i, 0, max(self.keys.size - 1, 0))
        hit = self.keys.size > 0
        found = (self.keys[i] == k) if hit else np.zeros(len(p), bool)
        return found, i


def align(ref: np.ndarray, mov: np.ndarray):
    """Rigid transform (R, t) that puts mov onto ref, plus fit details."""
    R, t = np.eye(3), np.zeros(3)
    info = {}
    for v in VOXELS_M:
        planes = _Planes(ref, v)
        if planes.keys.size < 20:
            continue
        solved = False
        for _ in range(ITERATIONS):
            p = mov @ R.T + t
            found, i = planes.match(p)
            p, i = p[found], i[found]
            n = planes.normal[i]
            r = np.einsum("ij,ij->i", n, p - planes.centre[i])
            keep = np.abs(r) < 0.5 * v
            if keep.sum() < 200:
                break
            p, n, r = p[keep], n[keep], r[keep]
            s = max(1.4826 * float(np.median(np.abs(r))), 0.003)
            w = 1.0 / np.maximum(1.0, np.abs(r) / (1.5 * s))     # Huber
            J = np.hstack([np.cross(p, n), n])
            H = (J * w[:, None]).T @ J
            g = (J * w[:, None]).T @ r
            try:
                x = -np.linalg.solve(H + 1e-9 * np.eye(6), g)
            except np.linalg.LinAlgError:
                break
            solved = True
            dR = _rot(x[:3])
            R, t = dR @ R, dR @ t + x[3:]
            if np.linalg.norm(x[3:]) < 1e-5 and np.linalg.norm(x[:3]) < 1e-6:
                break
        if not solved:
            continue
        d = np.sqrt(np.maximum(np.diag(H), 1e-12))
        ev = np.linalg.eigvalsh(H / np.outer(d, d))   # unit-free, so turns and metres compare
        info = {"voxel_m": v, "matched": int(len(r)), "fit_mm": 1000 * float(np.sqrt(np.mean(r ** 2))),
                "weak_axes": int((ev < 0.02 * ev.max()).sum())}
    return R, t, info


def _gap_mm(ref: np.ndarray, mov: np.ndarray, v: float = 0.12) -> float | None:
    """Typical distance from mov's points to ref's surfaces, before aligning."""
    planes = _Planes(ref, v)
    found, i = planes.match(mov)
    if found.sum() < 200:
        return None
    r = np.einsum("ij,ij->i", planes.normal[i[found]], mov[found] - planes.centre[i[found]])
    return 1000 * float(np.median(np.abs(r)))


class BumpCheck:
    """Collects the first and last full turn while the scan streams past."""

    def __init__(self, proc, max_points: int = MAX_POINTS, seed: int = 0):
        h = proc.head_deg_samples
        self.a0, self.a1 = float(h[0]), float(h[-1])
        self.dirn = 1.0 if self.a1 >= self.a0 else -1.0
        self.turned = abs(self.a1 - self.a0)
        self.enough = self.turned >= 720.0
        # Rough points per turn, to thin while collecting (the cap is exact later).
        est = proc.scan.n_packets / proc.packet_step * 300.0 * 360.0 / max(self.turned, 1.0)
        self.keep_p = min(1.0, 2.0 * max_points / max(est, 1.0))
        self.max_points = max_points
        self.rng = np.random.default_rng(seed)
        self.first, self.last = [], []

    def add(self, res) -> None:
        if not self.enough or res.xyz.shape[0] == 0:
            return
        near = np.einsum("ij,ij->i", res.xyz, res.xyz) < MAX_RANGE_M ** 2
        pick = near & (self.rng.random(res.xyz.shape[0]) < self.keep_p)
        if not pick.any():
            return
        fwd = self.dirn * (res.head_deg[pick] - self.a0)
        back = self.dirn * (self.a1 - res.head_deg[pick])
        xyz = res.xyz[pick]
        f, b = fwd < 360.0, back < 360.0
        if f.any():
            self.first.append(xyz[f].astype(np.float64))
        if b.any():
            self.last.append(xyz[b].astype(np.float64))

    def _cap(self, parts):
        p = np.concatenate(parts) if parts else np.zeros((0, 3))
        if len(p) > self.max_points:
            p = p[np.random.default_rng(1).choice(len(p), self.max_points, replace=False)]
        return p

    def result(self) -> dict:
        if not self.enough:
            return {"checked": False, "moved": False,
                    "note": f"scan too short to check (needs 2 full turns, has {self.turned / 360:.1f})"}
        ref, mov = self._cap(self.first), self._cap(self.last)
        if len(ref) < 2000 or len(mov) < 2000:
            return {"checked": False, "moved": False, "note": "too few points in the first or last turn"}
        gap = _gap_mm(ref, mov)
        R, t, info = align(ref, mov)
        if not info:
            return {"checked": False, "moved": False, "note": "no flat surfaces found to compare"}
        rot = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))
        # Tilt = how far the last turn's "up" leans from the first's; twist = turn about vertical.
        up = R[:, 2]
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(up[2])))))
        twist = math.degrees(math.atan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1]))
        # R @ last + t = first, so the scanner's own origin (on the head axis)
        # now sits at t in the first turn's frame: that is how far it moved.
        shift = t
        shift_mm = 1000 * float(np.linalg.norm(shift))
        moved = shift_mm > WARN_SHIFT_MM or rot > WARN_ROTATION_DEG
        out = {
            "checked": True,
            "moved": bool(moved),
            "shift_mm": round(shift_mm, 1),
            "shift_xyz_mm": [round(1000 * float(c), 1) for c in shift],
            "rotation_deg": round(rot, 3),
            "tilt_deg": round(tilt, 3),
            "twist_deg": round(twist, 3),
            "gap_before_mm": None if gap is None else round(gap, 1),
            "fit_after_mm": round(info["fit_mm"], 1),
            "points_compared": info["matched"],
            "warn_at": {"shift_mm": WARN_SHIFT_MM, "rotation_deg": WARN_ROTATION_DEG},
        }
        if info["weak_axes"]:
            out["note"] = "room shape leaves some directions poorly measured (e.g. long corridor)"
        if moved:
            out["warning"] = summary(out)
        return out


def summary(bc: dict | None) -> str:
    """One line for the GUI and CLI."""
    if not bc:
        return ""
    if not bc.get("checked"):
        return "bump check skipped: " + bc.get("note", "")
    if bc.get("moved"):
        return (f"TRIPOD MOVED during the scan: last turn is {bc['shift_mm']:.0f} mm and "
                f"{bc['rotation_deg']:.2f}° off the first (tilt {bc['tilt_deg']:.2f}°, twist {bc['twist_deg']:.2f}°)")
    return f"no movement found ({bc['shift_mm']:.1f} mm, {bc['rotation_deg']:.3f}°)"
