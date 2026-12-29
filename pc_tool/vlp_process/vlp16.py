"""VLP-16 data packet decoding, single and dual return.

Timing and geometry from the VLP-16 user manual: 12 data blocks per packet,
each block holds two firing sequences of 16 lasers; one sequence takes
55.296 us and lasers fire 2.304 us apart. The packet timestamp is the time
of the first firing of the first block, in microseconds past the hour on
the VLP's own clock.

Output frame matches the ROS velodyne driver used by the old Pi system
(x forward, y left, z up), so the old mount offsets keep their meaning.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

PACKET_LEN = 1206
BLOCKS = 12
SEQ_US = 55.296
FIRING_US = 2.304
BLOCK_US = 2 * SEQ_US

RETURN_STRONGEST = 0x37
RETURN_LAST = 0x38
RETURN_DUAL = 0x39
PRODUCT_VLP16 = 0x22

ELEVATION_DEG = np.array([-15, 1, -13, 3, -11, 5, -9, 7, -7, 9, -5, 11, -3, 13, -1, 15], dtype=np.float64)
# Manual table 9-1: vertical offset of each laser from the sensor origin, mm.
VERT_CORRECTION_MM = np.array([11.2, -0.7, 9.7, -2.2, 8.1, -3.7, 6.6, -5.1,
                               5.1, -6.6, 3.7, -8.1, 2.2, -9.7, 0.7, -11.2], dtype=np.float64)

_BLOCK = np.dtype([("flag", "<u2"), ("az", "<u2"), ("pts", [("d", "<u2"), ("r", "u1")], 32)])
_PACKET = np.dtype([("blocks", _BLOCK, BLOCKS), ("ts", "<u4"), ("mode", "u1"), ("product", "u1")])
assert _PACKET.itemsize == PACKET_LEN


@dataclass
class Points:
    xyz: np.ndarray        # (N,3) float64, metres, sensor frame
    intensity: np.ndarray  # (N,) float32
    ring: np.ndarray       # (N,) uint8 laser id 0-15
    t_vlp_us: np.ndarray   # (N,) float64, VLP clock (unwrapped, us)
    azimuth_deg: np.ndarray = None  # (N,) float32, the puck's own spin angle 0-360
    return_idx: np.ndarray = None   # (N,) uint8, 0 = first block of a pair / single, 1 = second (dual)


def parse_packets(raw: np.ndarray) -> np.ndarray:
    """raw: (N, 1206) uint8 -> structured array."""
    return np.ascontiguousarray(raw).view(_PACKET).reshape(-1)


def return_mode(pk: np.ndarray) -> int:
    modes, counts = np.unique(pk["mode"], return_counts=True)
    return int(modes[np.argmax(counts)])


def packet_span_us(mode: int) -> float:
    """Time from a packet's first firing to its last."""
    return (BLOCKS // 2 if mode == RETURN_DUAL else BLOCKS) * BLOCK_US


def decode(pk: np.ndarray, t_packet_vlp_us: np.ndarray, min_range: float = 0.4,
           max_range: float = 120.0, drop_dual_duplicates: bool = True, mode: int | None = None) -> Points:
    """Decode packets into points. t_packet_vlp_us: unwrapped packet timestamps.
    mode: the scan's return mode (pass it when decoding a scan in chunks, so
    every chunk is read the same way); None = work it out from these packets."""
    if mode is None:
        mode = return_mode(pk)
    dual = mode == RETURN_DUAL
    n = pk.shape[0]
    az = pk["blocks"]["az"].astype(np.float64) / 100.0             # (n,12) deg
    d = pk["blocks"]["pts"]["d"].astype(np.float64) * 0.002          # (n,12,32) m
    r = pk["blocks"]["pts"]["r"].astype(np.float32)

    # Azimuth step to the next firing block (same firing pair in dual mode).
    step = 2 if dual else 1
    gap = np.empty_like(az)
    gap[:, :-step] = (az[:, step:] - az[:, :-step]) % 360.0
    gap[:, -step:] = gap[:, -2 * step:-step] if BLOCKS > 2 * step else 0.0

    slot = np.arange(32)
    seq = slot // 16
    ch = slot % 16
    t_in_block = seq * SEQ_US + ch * FIRING_US                       # (32,)
    block_idx = np.arange(BLOCKS)
    block_t = (block_idx // 2 if dual else block_idx) * BLOCK_US       # (12,)

    az_pt = (az[:, :, None] + gap[:, :, None] * (t_in_block / BLOCK_US)[None, None, :]) % 360.0
    t_pt = t_packet_vlp_us[:, None, None] + block_t[None, :, None] + t_in_block[None, None, :]

    keep = (d >= min_range) & (d <= max_range)
    if dual and drop_dual_duplicates:
        # Odd blocks repeat the even block when both returns are the same.
        dup = np.zeros_like(keep)
        dup[:, 1::2, :] = d[:, 1::2, :] == d[:, 0::2, :]
        keep &= ~dup

    chs = np.broadcast_to(ch, d.shape)[keep]
    dist = d[keep]
    alpha = np.radians(az_pt[keep])
    omega = np.radians(ELEVATION_DEG[chs])
    xy = dist * np.cos(omega)
    x = xy * np.cos(alpha)
    y = -xy * np.sin(alpha)
    z = dist * np.sin(omega) + VERT_CORRECTION_MM[chs] / 1000.0
    ret = np.broadcast_to((block_idx % 2 if dual else np.zeros(BLOCKS, dtype=np.int64))[None, :, None], d.shape)
    return Points(np.stack([x, y, z], axis=1), r[keep], chs.astype(np.uint8), t_pt[keep],
                  az_pt[keep].astype(np.float32), ret[keep].astype(np.uint8))


def unwrap_hour(ts_us: np.ndarray) -> np.ndarray:
    """VLP timestamps wrap every hour; make them monotonic."""
    ts = ts_us.astype(np.float64)
    jumps = np.diff(ts) < -1.8e9
    return ts + np.concatenate([[0.0], np.cumsum(jumps) * 3.6e9])
