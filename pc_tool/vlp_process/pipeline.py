"""pcap -> points in the world frame."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field

import numpy as np

from . import clockfit, filters, records, vlp16
from .mount import DEFAULT_MOUNT
from .pcapio import read_udp_records
from .transform import sensor_to_world

VLP_DATA_PORT = 2368
VLP_POSITION_PORT = 8308

_DEFAULT_CUT = object()


@dataclass
class RawScan:
    path: str = ""
    header: dict = field(default_factory=dict)
    footer: dict | None = None
    packets: np.ndarray = None          # (N,1206) uint8
    arrival_us: np.ndarray = None       # (N,) pcap time
    enc_t_us: np.ndarray = None
    enc_counts: np.ndarray = None
    events: list = field(default_factory=list)


def load(path: str) -> RawScan:
    scan = RawScan(path=path)
    pk, arr, et, ec = [], [], [], []
    with open(path, "rb") as f:
        for rec in read_udp_records(f):
            if rec.dst_port == VLP_DATA_PORT and len(rec.payload) == vlp16.PACKET_LEN:
                pk.append(rec.payload)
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
    scan.packets = np.frombuffer(b"".join(pk), dtype=np.uint8).reshape(-1, vlp16.PACKET_LEN)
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


def process(scan: RawScan, mount: dict | None = None, min_range: float = 0.4,
            max_range: float = 120.0, only_full_speed: bool = False,
            bottom_cut=_DEFAULT_CUT, packet_step: int = 1, keep_sensor: bool = False,
            progress=None) -> Result:
    """bottom_cut: (start, end) VLP azimuth window to drop, None for no cut,
    default = filters.default_bottom_cut(). packet_step > 1 decodes only
    every Nth packet (quick preview). progress: callable(0..1, text)."""
    say = progress or (lambda f, t="": None)
    if scan.packets is None or len(scan.packets) == 0:
        raise ValueError("scan has no VLP-16 data packets")
    if len(scan.enc_t_us) < 2:
        raise ValueError("scan has fewer than 2 encoder samples")
    m = dict(DEFAULT_MOUNT)
    m.update({k: v for k, v in (mount or {}).items() if k in DEFAULT_MOUNT})
    if bottom_cut is _DEFAULT_CUT:
        bottom_cut = filters.default_bottom_cut()

    say(0.05, "fitting clocks")
    pk = vlp16.parse_packets(scan.packets)
    mode = vlp16.return_mode(pk)
    t_vlp = vlp16.unwrap_hour(pk["ts"])
    # Arrival is after the packet's last firing; compare like with like.
    fit = clockfit.fit(scan.arrival_us - vlp16.packet_span_us(mode), t_vlp)

    say(0.15, "decoding")
    sel = slice(None, None, max(1, int(packet_step)))
    pts = vlp16.decode(pk[sel], t_vlp[sel], min_range=min_range, max_range=max_range)
    t_p4 = fit.to_p4(pts.t_vlp_us)

    cpr = float(scan.header.get("encoder_counts_per_rev", 16384))
    sign = float(scan.header.get("encoder_sign", 1))
    c0 = scan.header.get("start_counts", int(scan.enc_counts[0]))
    head_deg_samples = sign * (scan.enc_counts - c0) * 360.0 / cpr

    say(0.45, "deskewing")
    inside = (t_p4 >= scan.enc_t_us[0]) & (t_p4 <= scan.enc_t_us[-1])
    n_decoded = int(inside.size)
    n_outside = int((~inside).sum())
    keep_cut = filters.bottom_cut_keep(pts.azimuth_deg, bottom_cut)
    n_cut = int((inside & ~keep_cut).sum())
    keep = inside & keep_cut

    head_deg = np.interp(t_p4[keep], scan.enc_t_us, head_deg_samples)
    say(0.6, "transforming")
    xyz = sensor_to_world(pts.xyz[keep], np.radians(head_deg),
                          (m["mount_x"], m["mount_y"], m["mount_z"]),
                          tuple(math.radians(m[k]) for k in ("mount_roll_deg", "mount_pitch_deg", "mount_yaw_deg")))
    turned = float(head_deg_samples.max() - head_deg_samples.min())
    stats = {
        "packets": int(len(pk)),
        "packet_step": int(max(1, packet_step)),
        "return_mode": {vlp16.RETURN_STRONGEST: "strongest", vlp16.RETURN_LAST: "last",
                        vlp16.RETURN_DUAL: "dual"}.get(mode, hex(mode)),
        "points": int(xyz.shape[0]),
        "points_decoded": n_decoded,
        "points_outside_encoder_range": n_outside,
        "points_bottom_cut": n_cut,
        "bottom_cut_deg": list(bottom_cut) if bottom_cut else None,
        "clock_fit_residual_us": round(fit.residual_us, 2),
        "clock_drift_ppm": round(fit.drift * 1e6, 3),
        "head_turned_deg": round(turned, 2),
        "turns": round(turned / 360.0, 2),
        "duration_s": round(float(scan.enc_t_us[-1] - scan.enc_t_us[0]) / 1e6, 2),
        "mount": m,
    }
    say(0.7, "done")
    return Result(xyz, pts.intensity[keep], pts.ring[keep], head_deg, stats,
                  azimuth_deg=pts.azimuth_deg[keep], return_idx=pts.return_idx[keep],
                  t_s=(t_p4[keep] - scan.enc_t_us[0]) / 1e6,
                  xyz_sensor=pts.xyz[keep] if keep_sensor else None)


def load_mount(path: str | None) -> dict:
    if not path:
        return {}
    with open(path, encoding="utf-8") as f:
        return json.load(f)
