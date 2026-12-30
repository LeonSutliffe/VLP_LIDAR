"""pcap -> points in the world frame."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field

import numpy as np

from . import clockfit, filters, level, records, vlp16
from .mount import DEFAULT_MOUNT
from .pcapio import read_udp_records, scan_parts
from .transform import sensor_to_world

VLP_DATA_PORT = 2368
VLP_POSITION_PORT = 8308

_DEFAULT_CUT = object()


# Packets decoded at a time. A scan of any length is processed this many
# packets at once, so memory use stays flat (about 250 MB at most) whether
# the scan is 30 seconds or an hour. ~10 s of single return data, ~5 s dual.
CHUNK_PACKETS = 8000


@dataclass
class RawScan:
    """A scan on disk. load() reads only the small things (header, encoder,
    each packet's two times and where it sits in the file); the 1206-byte
    packets themselves are read from the file when they are decoded."""
    path: str = ""                      # scan.pcap (first part)
    parts: list = field(default_factory=list)   # every file of the scan, in order
    header: dict = field(default_factory=dict)
    footer: dict | None = None
    vlp_offset: np.ndarray = None       # (N,) int64, file offset of each VLP packet
    vlp_part: np.ndarray = None         # (N,) int16, which of parts it is in
    vlp_ts: np.ndarray = None           # (N,) uint32, the packet's own VLP timestamp
    vlp_mode: np.ndarray = None         # (N,) uint8, return mode byte
    arrival_us: np.ndarray = None       # (N,) pcap time
    enc_t_us: np.ndarray = None
    enc_counts: np.ndarray = None
    events: list = field(default_factory=list)

    @property
    def n_packets(self) -> int:
        return 0 if self.vlp_offset is None else int(len(self.vlp_offset))

    def read_packets(self, idx) -> np.ndarray:
        """(len(idx), 1206) uint8 for the given packet numbers."""
        idx = np.asarray(idx, dtype=np.int64)
        if idx.size == 0:
            return np.zeros((0, vlp16.PACKET_LEN), dtype=np.uint8)
        offs = self.vlp_offset[idx]
        parts = self.vlp_part[idx] if self.vlp_part is not None else np.zeros(idx.size, dtype=np.int16)
        out = np.empty((idx.size, vlp16.PACKET_LEN), dtype=np.uint8)
        cols = np.arange(vlp16.PACKET_LEN)[None, :]
        for k in np.unique(parts):
            sel = parts == k
            mm = np.memmap((self.parts or [self.path])[int(k)], dtype=np.uint8, mode="r")
            try:
                out[sel] = mm[offs[sel][:, None] + cols]
            finally:
                del mm
        return out

    @property
    def packets(self) -> np.ndarray:
        """Every packet at once. Only for small scans and tests: long scans
        go through Processing, which reads them in chunks."""
        return self.read_packets(np.arange(self.n_packets))


def load(path: str) -> RawScan:
    """path: scan.pcap (its scan_002.pcap ... parts are read after it, as one
    scan) or any single .pcap."""
    scan = RawScan(path=path, parts=scan_parts(path))
    off, part, ts, mode, arr, et, ec = [], [], [], [], [], [], []
    for k, fpath in enumerate(scan.parts):
        with open(fpath, "rb") as f:
            for rec in read_udp_records(f):
                if rec.dst_port == VLP_DATA_PORT and len(rec.payload) == vlp16.PACKET_LEN:
                    off.append(rec.offset)
                    part.append(k)
                    p = rec.payload
                    ts.append(p[1200] | p[1201] << 8 | p[1202] << 16 | p[1203] << 24)
                    mode.append(p[1204])
                    arr.append(rec.t_us)
                elif rec.dst_port == records.HEAD_PORT:
                    parsed = records.parse(rec.payload)
                    if parsed is None:
                        continue
                    rtype, body = parsed
                    if rtype == records.ENCODER:
                        et.append(rec.t_us)
                        ec.append(body[0])
                    elif rtype == records.HEADER:
                        scan.header = body
                    elif rtype == records.FOOTER:
                        scan.footer = body
                    elif rtype == records.EVENT:
                        scan.events.append((rec.t_us, *body))
    scan.vlp_offset = np.array(off, dtype=np.int64)
    scan.vlp_part = np.array(part, dtype=np.int16)
    scan.vlp_ts = np.array(ts, dtype=np.uint32)
    scan.vlp_mode = np.array(mode, dtype=np.uint8)
    scan.arrival_us = np.array(arr, dtype=np.float64)
    scan.enc_t_us = np.array(et, dtype=np.float64)
    scan.enc_counts = np.array(ec, dtype=np.int64)
    return scan


@dataclass
class Result:
    xyz: np.ndarray            # (N,3) float64, metres, scan frame
    intensity: np.ndarray      # (N,) float32, VLP reflectivity 0-255
    ring: np.ndarray           # (N,) uint8
    head_deg: np.ndarray       # (N,) float64, head angle since scan start
    stats: dict
    azimuth_deg: np.ndarray = None   # (N,) float32, puck's own spin angle
    return_idx: np.ndarray = None    # (N,) uint8, 0/1 (dual return pairs)
    t_s: np.ndarray = None           # (N,) float64, P4 seconds since first encoder sample
    xyz_sensor: np.ndarray = None    # (N,3) sensor frame, kept only when asked (calibration)


_MODE_NAMES = {vlp16.RETURN_STRONGEST: "strongest", vlp16.RETURN_LAST: "last", vlp16.RETURN_DUAL: "dual"}


class Processing:
    """One scan turned into world-frame points, a chunk at a time.

        proc = Processing(scan, mount)
        for chunk in proc.chunks():   # Result per CHUNK_PACKETS packets
            ...
        proc.stats                    # complete once the loop has finished

    The clock fit and the encoder curve use the whole scan (they are small),
    so cutting the scan into chunks changes nothing in the points.

    bottom_cut: (start, end) VLP azimuth window to drop, None for no cut,
    default = filters.default_bottom_cut(). packet_step > 1 decodes only
    every Nth packet (quick preview). level_rot: rotation from
    level.rotation_to_up() that levels the floor, None to leave as is."""

    def __init__(self, scan: RawScan, mount: dict | None = None, min_range: float = 0.4,
                 max_range: float = 120.0, bottom_cut=_DEFAULT_CUT, packet_step: int = 1,
                 keep_sensor: bool = False, chunk_packets: int | None = None,
                 level_rot=None):
        if scan.n_packets == 0:
            raise ValueError("scan has no VLP-16 data packets")
        if len(scan.enc_t_us) < 2:
            raise ValueError("scan has fewer than 2 encoder samples")
        m = dict(DEFAULT_MOUNT)
        m.update({k: v for k, v in (mount or {}).items() if k in DEFAULT_MOUNT})
        self.scan, self.mount = scan, m
        self.min_range, self.max_range = min_range, max_range
        self.bottom_cut = filters.default_bottom_cut() if bottom_cut is _DEFAULT_CUT else bottom_cut
        self.keep_sensor = keep_sensor
        # 3x3 rotation applied to every point after the head (auto-level), or None
        self.level_rot = None if level_rot is None else np.asarray(level_rot, dtype=np.float64)
        self.packet_step = max(1, int(packet_step))
        self.chunk_packets = max(1, int(chunk_packets or CHUNK_PACKETS))

        modes, counts = np.unique(scan.vlp_mode, return_counts=True)
        self.mode = int(modes[np.argmax(counts)])
        self.t_vlp = vlp16.unwrap_hour(scan.vlp_ts)
        # Arrival is after the packet's last firing; compare like with like.
        self.fit = clockfit.fit(scan.arrival_us - vlp16.packet_span_us(self.mode), self.t_vlp)

        cpr = float(scan.header.get("encoder_counts_per_rev", 16384))
        sign = float(scan.header.get("encoder_sign", 1))
        c0 = scan.header.get("start_counts", int(scan.enc_counts[0]))
        self.head_deg_samples = sign * (scan.enc_counts - c0) * 360.0 / cpr
        self.selected = np.arange(0, scan.n_packets, self.packet_step)

        turned = float(self.head_deg_samples.max() - self.head_deg_samples.min())
        self.stats = {
            "packets": scan.n_packets,
            "packet_step": self.packet_step,
            "return_mode": _MODE_NAMES.get(self.mode, hex(self.mode)),
            "points": 0,
            "points_decoded": 0,
            "points_outside_encoder_range": 0,
            "points_bottom_cut": 0,
            "bottom_cut_deg": list(self.bottom_cut) if self.bottom_cut else None,
            "clock_fit_residual_us": round(self.fit.residual_us, 2),
            "clock_drift_ppm": round(self.fit.drift * 1e6, 3),
            "head_turned_deg": round(turned, 2),
            "turns": round(turned / 360.0, 2),
            "duration_s": round(float(scan.enc_t_us[-1] - scan.enc_t_us[0]) / 1e6, 2),
            "mount": m,
            "chunks": 0,
        }

    @property
    def n_chunks(self) -> int:
        return -(-len(self.selected) // self.chunk_packets)

    def chunks(self, progress=None):
        """Yields one Result per chunk (each with the running stats).
        progress: callable(0..1, text), 1 = last chunk decoded."""
        say = progress or (lambda f, t="": None)
        scan, m, st = self.scan, self.mount, self.stats
        for k in ("points", "points_decoded", "points_outside_encoder_range", "points_bottom_cut", "chunks"):
            st[k] = 0
        t0 = scan.enc_t_us[0]
        mount_xyz = (m["mount_x"], m["mount_y"], m["mount_z"])
        mount_rpy = tuple(math.radians(m[k]) for k in ("mount_roll_deg", "mount_pitch_deg", "mount_yaw_deg"))
        n_sel = len(self.selected)
        for start in range(0, n_sel, self.chunk_packets):
            idx = self.selected[start:start + self.chunk_packets]
            pk = vlp16.parse_packets(scan.read_packets(idx))
            pts = vlp16.decode(pk, self.t_vlp[idx], min_range=self.min_range,
                               max_range=self.max_range, mode=self.mode)
            del pk
            t_p4 = self.fit.to_p4(pts.t_vlp_us)
            inside = (t_p4 >= scan.enc_t_us[0]) & (t_p4 <= scan.enc_t_us[-1])
            keep_cut = filters.bottom_cut_keep(pts.azimuth_deg, self.bottom_cut)
            keep = inside & keep_cut
            st["points_decoded"] += int(inside.size)
            st["points_outside_encoder_range"] += int((~inside).sum())
            st["points_bottom_cut"] += int((inside & ~keep_cut).sum())

            head_deg = np.interp(t_p4[keep], scan.enc_t_us, self.head_deg_samples)
            xyz = sensor_to_world(pts.xyz[keep], np.radians(head_deg), mount_xyz, mount_rpy)
            xyz = level.apply(xyz, self.level_rot)
            st["points"] += int(xyz.shape[0])
            st["chunks"] += 1
            res = Result(xyz, pts.intensity[keep], pts.ring[keep], head_deg, st,
                         azimuth_deg=pts.azimuth_deg[keep], return_idx=pts.return_idx[keep],
                         t_s=(t_p4[keep] - t0) / 1e6,
                         xyz_sensor=pts.xyz[keep] if self.keep_sensor else None)
            del pts, t_p4
            say(min(1.0, (start + len(idx)) / n_sel), "decoding")
            yield res


def concat(parts: list[Result], stats: dict) -> Result:
    """All chunks as one Result (for small jobs: preview, calibration, tests)."""
    def cat(name):
        arrs = [getattr(p, name) for p in parts]
        return None if arrs[0] is None else np.concatenate(arrs)
    if not parts:
        e = np.zeros((0, 3))
        return Result(e, np.zeros(0, np.float32), np.zeros(0, np.uint8), np.zeros(0), stats,
                      azimuth_deg=np.zeros(0, np.float32), return_idx=np.zeros(0, np.uint8), t_s=np.zeros(0))
    return Result(cat("xyz"), cat("intensity"), cat("ring"), cat("head_deg"), stats,
                  azimuth_deg=cat("azimuth_deg"), return_idx=cat("return_idx"), t_s=cat("t_s"),
                  xyz_sensor=cat("xyz_sensor"))


def process(scan: RawScan, mount: dict | None = None, min_range: float = 0.4,
            max_range: float = 120.0, only_full_speed: bool = False,
            bottom_cut=_DEFAULT_CUT, packet_step: int = 1, keep_sensor: bool = False,
            progress=None, level_rot=None) -> Result:
    """Whole scan in memory at once. Fine for previews (packet_step) and
    calibration scans; long scans should use Processing(...).chunks().
    progress: callable(0..1, text)."""
    say = progress or (lambda f, t="": None)
    say(0.05, "fitting clocks")
    proc = Processing(scan, mount, min_range=min_range, max_range=max_range,
                      bottom_cut=bottom_cut, packet_step=packet_step, keep_sensor=keep_sensor,
                      level_rot=level_rot)
    parts = list(proc.chunks(progress=lambda f, t="": say(0.15 + 0.55 * f, t)))
    say(0.7, "done")
    return concat(parts, proc.stats)


LEVEL_PASS_POINTS = 1_500_000


def find_level(scan: RawScan, mount: dict | None = None, progress=None) -> dict:
    """Quick low-res pass over the scan to find the floor (level.find_floor).
    Returns its result, plus "rotation" (3x3 list) when a floor was found."""
    step = max(1, int(np.ceil(scan.n_packets * 300 / LEVEL_PASS_POINTS)))
    res = process(scan, mount, packet_step=step, progress=progress)
    out = level.find_floor(res.xyz)
    out["pass_packet_step"] = step
    if out["found"]:
        out["rotation"] = level.rotation_to_up(out["normal"]).tolist()
    return out


def load_mount(path: str | None) -> dict:
    if not path:
        return {}
    with open(path, encoding="utf-8") as f:
        return json.load(f)
