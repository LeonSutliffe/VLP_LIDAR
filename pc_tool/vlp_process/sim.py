"""Synthetic scan generator: a VLP-16 on the turning head inside a box room.

Writes a scan.pcap in exactly the firmware's format, so the whole PC
pipeline (pcap reading, clock fit, decode, deskew, transform) can be tested
without hardware. Used by the tests; also handy for trying the tool:
    python -m vlp_process.sim out/scan.pcap
"""

from __future__ import annotations

import math
import struct
import sys

import numpy as np

from . import records, vlp16
from .pcapio import PcapWriter
from .transform import OPTICAL_OFFSET_M, euler_zyx_matrix

VLP_IP = bytes([192, 168, 1, 201])
P4_IP = bytes([192, 168, 1, 100])
LOCAL_IP = bytes([127, 0, 0, 1])

ROOM_MIN = np.array([-4.0, -3.0, -1.5])
ROOM_MAX = np.array([5.0, 6.0, 2.5])


def head_angle_deg(t_s: np.ndarray, rpm: float, ramp_s: float, duration_s: float) -> np.ndarray:
    """Constant acceleration up, constant speed, constant deceleration down."""
    w = rpm * 6.0  # deg/s
    a = w / ramp_s
    t = np.asarray(t_s, dtype=np.float64)
    up = np.clip(t, 0, ramp_s)
    ang = 0.5 * a * up ** 2
    mid = np.clip(t - ramp_s, 0, duration_s)
    ang = ang + w * mid
    down = np.clip(t - ramp_s - duration_s, 0, ramp_s)
    return ang + w * down - 0.5 * a * down ** 2


def ray_box_distance(origins: np.ndarray, dirs: np.ndarray, room_min=ROOM_MIN, room_max=ROOM_MAX) -> np.ndarray:
    """Distance from origins (inside the box) along unit dirs to the box wall."""
    with np.errstate(divide="ignore", invalid="ignore"):
        t_hi = np.where(dirs > 0, (room_max - origins) / dirs, np.inf)
        t_lo = np.where(dirs < 0, (room_min - origins) / dirs, np.inf)
    return np.minimum(t_hi, t_lo).min(axis=1)


def ray_solid_box_distance(origins, dirs, bmin, bmax) -> np.ndarray:
    """Distance to a solid box seen from outside it (inf if missed)."""
    with np.errstate(divide="ignore", invalid="ignore"):
        t1 = (bmin - origins) / dirs
        t2 = (bmax - origins) / dirs
    tn = np.nanmax(np.minimum(t1, t2), axis=1)
    tf = np.nanmin(np.maximum(t1, t2), axis=1)
    return np.where((tf >= tn) & (tn > 0), tn, np.inf)


def generate(path: str, rpm: float = 2.0, duration_s: float = 6.0, ramp_s: float = 0.5,
             dual: bool = False, vlp_rpm: float = 600.0, mount=None, drift_ppm: float = 40.0,
             vlp_clock_start_us: float = 3_599_000_000.0, seed: int = 1,
             header_extra: dict | None = None, tilt_deg=(0.0, 0.0), room_min=None,
             boxes=(), bump: dict | None = None) -> dict:
    """Returns the true clock parameters, for tests. tilt_deg: (about x,
    about y) tilt of the tripod: the head's turning axis is that far off
    the room's vertical. boxes: extra solid (min, max) boxes in the room
    (a table...), in room coordinates.

    bump: knock the tripod partway through, e.g. {"at_s": 3.0, "shift_m":
    [0.02, 0, 0], "tilt_deg": 0.3} (seconds after the head starts moving;
    tilt is about the room's x axis). The room stays put, the scanner moves."""
    rng = np.random.default_rng(seed)
    mount = mount or {"mount_x": 0.03, "mount_y": 0.0, "mount_z": 0.12,
                      "mount_roll_deg": 90.0, "mount_pitch_deg": 135.0, "mount_yaw_deg": 0.0}
    r_mount = euler_zyx_matrix(*(math.radians(mount[k]) for k in ("mount_roll_deg", "mount_pitch_deg", "mount_yaw_deg")))
    t_mount = np.array([mount["mount_x"], mount["mount_y"], mount["mount_z"]])

    r_tilt = euler_zyx_matrix(math.radians(tilt_deg[0]), math.radians(tilt_deg[1]), 0.0)
    rmin = ROOM_MIN if room_min is None else np.asarray(room_min, dtype=np.float64)
    boxes = [(np.asarray(a, dtype=np.float64), np.asarray(b, dtype=np.float64)) for a, b in boxes]

    p4_offset_us = 5_000_000.0            # P4 clock when the VLP clock reads 0 (relative)
    drift = drift_ppm * 1e-6
    to_p4 = lambda v: p4_offset_us + (v - vlp_clock_start_us) * (1 + drift)

    pre_s, post_s = 0.3, 0.3
    total_s = pre_s + 2 * ramp_s + duration_s + post_s
    motion_t0_p4 = to_p4(vlp_clock_start_us) + pre_s * 1e6

    if bump:
        bump_t_p4 = motion_t0_p4 + float(bump.get("at_s", 0.0)) * 1e6
        bump_r = euler_zyx_matrix(math.radians(float(bump.get("tilt_deg", 0.0))), 0.0,
                                  math.radians(float(bump.get("twist_deg", 0.0))))
        bump_t = np.asarray(bump.get("shift_m", (0.0, 0.0, 0.0)), dtype=np.float64)

    def head_at_p4(t_p4_us):
        return head_angle_deg((np.asarray(t_p4_us) - motion_t0_p4) / 1e6, rpm, ramp_s, duration_s)

    blocks_per_packet_time = 6 if dual else 12
    packet_period_us = blocks_per_packet_time * vlp16.BLOCK_US
    n_packets = int(total_s * 1e6 / packet_period_us)
    az_rate = vlp_rpm * 6.0 / 1e6           # deg per us

    slot = np.arange(32)
    seq, ch = slot // 16, slot % 16
    t_in_block = seq * vlp16.SEQ_US + ch * vlp16.FIRING_US
    omega = np.radians(vlp16.ELEVATION_DEG[ch])
    vc = vlp16.VERT_CORRECTION_MM[ch] / 1000.0

    events = []
    with open(path, "wb") as f:
        w = PcapWriter(f)
        start_counts = 1_000_000
        header = {"format": "vlp_lidar_raw", "version": 1, "firmware": "sim", "project": "sim",
                  "scan_name": "sim", "calibration": False, "rpm": rpm, "duration_s": duration_s,
                  "direction": 0, "encoder_counts_per_rev": 16384, "encoder_sign": 1,
                  "microstep": 128, "epoch_offset_us": 0, "start_counts": start_counts}
        header.update(header_extra or {})
        events.append((int(to_p4(vlp_clock_start_us)) - 1000, 2370, records.pack_json(records.HEADER, header), LOCAL_IP))

        # Encoder samples at 100 Hz on the P4 clock.
        t_enc = np.arange(to_p4(vlp_clock_start_us), to_p4(vlp_clock_start_us) + total_s * 1e6, 10_000.0)
        t_enc = t_enc + rng.uniform(-300, 300, len(t_enc))
        counts = start_counts + np.round(head_at_p4(t_enc) / 360.0 * 16384).astype(np.int64)
        for t, c in zip(t_enc, counts):
            events.append((int(round(t)), 2370, records.pack_encoder(int(c), 1700), LOCAL_IP))

        for i in range(n_packets):
            ts_vlp = vlp_clock_start_us + i * packet_period_us
            body = bytearray()
            for b in range(12):
                fire_block = b // 2 if dual else b
                tb = ts_vlp + fire_block * vlp16.BLOCK_US
                az_block = (tb * az_rate) % 360.0
                t_fire = tb + t_in_block
                alpha = np.radians(az_block + az_rate * t_in_block)
                dirs_s = np.stack([np.cos(omega) * np.cos(alpha), -np.cos(omega) * np.sin(alpha), np.sin(omega)], axis=1)
                orig_s = np.stack([np.zeros(32), np.zeros(32), vc], axis=1)
                head = np.radians(head_at_p4(to_p4(t_fire)))
                c, s = np.cos(head), np.sin(head)

                bumped = bool(bump) and to_p4(tb) >= bump_t_p4

                def to_world(p):
                    q = (p + np.array([0.0, 0.0, OPTICAL_OFFSET_M])) @ r_mount.T + t_mount
                    h = np.stack([q[:, 0] * c - q[:, 1] * s, q[:, 0] * s + q[:, 1] * c, q[:, 2]], axis=1)
                    h = h @ r_tilt.T
                    return h @ bump_r.T + bump_t if bumped else h

                o_w = to_world(orig_s)
                d_w = to_world(orig_s + dirs_s) - o_w
                dist = ray_box_distance(o_w, d_w, rmin)
                for bmin, bmax in boxes:
                    dist = np.minimum(dist, ray_solid_box_distance(o_w, d_w, bmin, bmax))
                if dual and b % 2 == 1:
                    dist = dist + np.where(ch % 4 == 0, 0.004, 0.0)  # some second returns differ slightly
                raw = np.clip(np.round(dist / 0.002), 0, 65535).astype(np.uint16)
                refl = (ch * 10 + 5).astype(np.uint8)
                body += struct.pack("<HH", 0xEEFF, int(round(az_block * 100)) % 36000)
                for k in range(32):
                    body += struct.pack("<HB", int(raw[k]), int(refl[k]))
            ts_wire = int(ts_vlp) % 3_600_000_000
            body += struct.pack("<IBB", ts_wire, vlp16.RETURN_DUAL if dual else vlp16.RETURN_STRONGEST,
                                vlp16.PRODUCT_VLP16)
            delay = rng.exponential(40.0) + (rng.uniform(500, 3000) if rng.random() < 0.02 else 0.0)
            arrival = to_p4(ts_vlp + (packet_period_us if not dual else 6 * vlp16.BLOCK_US)) + 20.0 + delay
            events.append((int(round(arrival)), 2368, bytes(body), VLP_IP))

        events.sort(key=lambda e: e[0])
        for t, port, payload, src in events:
            w.write_udp(t, src, P4_IP if port != 2370 else LOCAL_IP, 2368 if port != 2370 else 2370, port, payload)
        w.write_udp(events[-1][0] + 1, LOCAL_IP, LOCAL_IP, 2370, 2370,
                    records.pack_json(records.FOOTER, {"result": "ok"}))
    return {"mount": mount, "drift": drift, "rpm": rpm, "duration_s": duration_s, "ramp_s": ramp_s}


if __name__ == "__main__":
    generate(sys.argv[1] if len(sys.argv) > 1 else "scan.pcap")
