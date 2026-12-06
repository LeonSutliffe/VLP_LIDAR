"""Map the VLP-16's own clock onto the P4's clock without GPS.

Each packet has two times: when the P4 received it (arrival, P4 clock, with
a small random delay) and the VLP's own timestamp (precise, but its own
clock). arrival - vlp = offset + drift * vlp + delay, delay >= 0. Fitting a
line through the smallest values in each window (the packets that weren't
delayed) recovers offset and drift.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class ClockFit:
    offset_us: float
    drift: float          # P4 microseconds per VLP microsecond, minus 1
    residual_us: float    # spread of the window minima around the fit
    windows: int

    def to_p4(self, t_vlp_us: np.ndarray) -> np.ndarray:
        return t_vlp_us + self.offset_us + self.drift * t_vlp_us


def fit(arrival_us: np.ndarray, vlp_us: np.ndarray, window_us: float = 1e6) -> ClockFit:
    arrival_us = np.asarray(arrival_us, dtype=np.float64)
    vlp_us = np.asarray(vlp_us, dtype=np.float64)
    diff = arrival_us - vlp_us
    if len(diff) == 0:
        raise ValueError("no lidar packets to fit")
    win = np.floor((vlp_us - vlp_us[0]) / window_us).astype(np.int64)
    xs, ys = [], []
    for w in np.unique(win):
        idx = np.nonzero(win == w)[0]
        j = idx[np.argmin(diff[idx])]
        xs.append(vlp_us[j])
        ys.append(diff[j])
    xs, ys = np.array(xs), np.array(ys)
    if len(xs) < 3:
        return ClockFit(float(ys.min()), 0.0, 0.0, len(xs))
    keep = np.ones(len(xs), dtype=bool)
    for _ in range(3):
        slope, icept = np.polyfit(xs[keep], ys[keep], 1)
        res = ys - (icept + slope * xs)
        mad = np.median(np.abs(res[keep] - np.median(res[keep]))) + 1.0
        new_keep = res <= np.median(res[keep]) + 4 * mad
        if np.array_equal(new_keep, keep):
            break
        keep = new_keep
    slope, icept = np.polyfit(xs[keep], ys[keep], 1)
    res = ys[keep] - (icept + slope * xs[keep])
    # Shift the line down to the lower edge, so it tracks undelayed packets.
    icept += float(res.min())
    return ClockFit(float(icept), float(slope), float(np.std(res)), int(keep.sum()))
