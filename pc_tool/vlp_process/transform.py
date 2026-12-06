"""Sensor frame -> head frame -> world, same chain and conventions as the
old Pi system (scan_aggregator/mount_calibration.py), so mount values carry
over. The head turns about z."""

from __future__ import annotations

import numpy as np


def euler_zyx_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def sensor_to_world(points: np.ndarray, head_rad: np.ndarray, mount_xyz, mount_rpy_rad) -> np.ndarray:
    r_mount = euler_zyx_matrix(*mount_rpy_rad)
    p = points @ r_mount.T + np.asarray(mount_xyz, dtype=np.float64)
    c, s = np.cos(head_rad), np.sin(head_rad)
    x = p[:, 0] * c - p[:, 1] * s
    y = p[:, 0] * s + p[:, 1] * c
    return np.stack([x, y, p[:, 2]], axis=1)
