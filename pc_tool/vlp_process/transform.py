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


# The VLP-16 measures from its optical centre, 37.7 mm above its base, on a
# 71.7 mm tall body (Velodyne drawing, as in ROS velodyne_description). Leon
# centres the puck in its mount by its physical centre, so mount_x/y/z give
# the physical centre and the optical centre sits this far along the puck's
# own +z (spin axis) from it.
VLP16_HEIGHT_M = 0.0717
VLP16_OPTICAL_CENTRE_ABOVE_BASE_M = 0.0377
OPTICAL_OFFSET_M = VLP16_OPTICAL_CENTRE_ABOVE_BASE_M - VLP16_HEIGHT_M / 2.0   # 1.85 mm


def sensor_to_world(points: np.ndarray, head_rad: np.ndarray, mount_xyz, mount_rpy_rad,
                    optical_offset_m: float = OPTICAL_OFFSET_M) -> np.ndarray:
    """points: sensor frame (from the optical centre). mount_xyz: where the
    puck's physical centre sits on the head. head_rad: per-point head angle."""
    r_mount = euler_zyx_matrix(*mount_rpy_rad)
    p = points + np.array([0.0, 0.0, optical_offset_m])
    p = p @ r_mount.T + np.asarray(mount_xyz, dtype=np.float64)
    c, s = np.cos(head_rad), np.sin(head_rad)
    x = p[:, 0] * c - p[:, 1] * s
    y = p[:, 0] * s + p[:, 1] * c
    return np.stack([x, y, p[:, 2]], axis=1)
