"""pcap -> points in the world frame."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field

import numpy as np

from . import clockfit, records, vlp16
from .pcapio import read_udp_records
from .transform import sensor_to_world

VLP_DATA_PORT = 2368
VLP_POSITION_PORT = 8308

# The old Pi system's mount defaults (vlp16_config): puck on its side.
DEFAULT_MOUNT = {"mount_x": 0.0, "mount_y": 0.0, "mount_z": 0.0,
                 "mount_roll_deg": 90.0, "mount_pitch_deg": 135.0, "mount_yaw_deg": 0.0}


@dataclass
class RawScan:
    header: dict = field(default_factory=dict)
    footer: dict | None = None
    packets: np.ndarray = None          # (N,1206) uint8
    arrival_us: np.ndarray = None       # (N,) pcap time
    enc_t_us: np.ndarray = None
    enc_counts: np.ndarray = None
    events: list = field(default_factory=list)


def load(path: str) -> RawScan:
    scan = RawScan()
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
    xyz: np.ndarray
    intensity: np.ndarray
    ring: np.ndarray
    head_deg: np.ndarray
    stats: dict


def process(scan: RawScan, mount: dict | None = None, min_range: float = 0.4,
            max_range: float = 120.0, only_full_speed: bool = False) -> Result:
    if scan.packets is None or len(scan.packets) == 0:
        raise ValueError("scan has no VLP-16 data packets")
    if len(scan.enc_t_us) < 2:
        raise ValueError("scan has fewer than 2 encoder samples")
    m = dict(DEFAULT_MOUNT)
    m.update(mount or {})

    pk = vlp16.parse_packets(scan.packets)
    mode = vlp16.return_mode(pk)
    t_vlp = vlp16.unwrap_hour(pk["ts"])
    # Arrival is after the packet's last firing; compare like with like.
    fit = clockfit.fit(scan.arrival_us - vlp16.packet_span_us(mode), t_vlp)

    pts = vlp16.decode(pk, t_vlp, min_range=min_range, max_range=max_range)
    t_p4 = fit.to_p4(pts.t_vlp_us)

    cpr = float(scan.header.get("encoder_counts_per_rev", 16384))
    sign = float(scan.header.get("encoder_sign", 1))
    c0 = scan.header.get("start_counts", int(scan.enc_counts[0]))
    head_deg_samples = sign * (scan.enc_counts - c0) * 360.0 / cpr

    inside = (t_p4 >= scan.enc_t_us[0]) & (t_p4 <= scan.enc_t_us[-1])
    head_deg = np.interp(t_p4[inside], scan.enc_t_us, head_deg_samples)
    xyz = sensor_to_world(pts.xyz[inside], np.radians(head_deg),
                          (m["mount_x"], m["mount_y"], m["mount_z"]),
                          tuple(math.radians(m[k]) for k in ("mount_roll_deg", "mount_pitch_deg", "mount_yaw_deg")))
    stats = {
        "packets": int(len(pk)),
        "return_mode": {vlp16.RETURN_STRONGEST: "strongest", vlp16.RETURN_LAST: "last",
                        vlp16.RETURN_DUAL: "dual"}.get(mode, hex(mode)),
        "points": int(xyz.shape[0]),
        "points_outside_encoder_range": int((~inside).sum()),
        "clock_fit_residual_us": round(fit.residual_us, 2),
        "clock_drift_ppm": round(fit.drift * 1e6, 3),
        "head_turned_deg": round(float(head_deg_samples.max() - head_deg_samples.min()), 2),
        "mount": m,
    }
    return Result(xyz, pts.intensity[inside], pts.ring[inside], head_deg, stats)


def load_mount(path: str | None) -> dict:
    if not path:
        return {}
    with open(path, encoding="utf-8") as f:
        return json.load(f)
