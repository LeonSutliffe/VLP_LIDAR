"""Point filters. Leon wants only one: the bottom cut (2026-12-06).

The base and tripod sit under the scanner. Every turn of the puck looks down
through them for part of its spin, so returns whose VLP azimuth (the puck's
own spin angle, 0-360 deg) falls inside the window below are dropped.

Not measured yet: both None = no cut. Once Leon measures the window, put
the two numbers here (start -> end, going up through increasing azimuth;
the window may wrap past 360, e.g. 330 -> 30). Put the same two numbers
in firmware/vlp_head/main/calib.js (the phone's calibration solver);
tests/test_calib_js.py checks they match.
"""

from __future__ import annotations

import numpy as np

BOTTOM_CUT_START_DEG: float | None = None
BOTTOM_CUT_END_DEG: float | None = None


def default_bottom_cut() -> tuple[float, float] | None:
    if BOTTOM_CUT_START_DEG is None or BOTTOM_CUT_END_DEG is None:
        return None
    return (BOTTOM_CUT_START_DEG, BOTTOM_CUT_END_DEG)


def in_window(azimuth_deg: np.ndarray, start: float, end: float) -> np.ndarray:
    """True where azimuth is inside [start, end], wrapping through 360."""
    a = np.mod(azimuth_deg, 360.0)
    s, e = start % 360.0, end % 360.0
    if s <= e:
        return (a >= s) & (a <= e)
    return (a >= s) | (a <= e)


def bottom_cut_keep(azimuth_deg: np.ndarray, window: tuple[float, float] | None) -> np.ndarray:
    if window is None:
        return np.ones(azimuth_deg.shape, dtype=bool)
    return ~in_window(azimuth_deg, *window)
