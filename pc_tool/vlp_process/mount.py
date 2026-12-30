"""Mount values: where the puck sits on the head, and where they come from.

Order of preference for a scan (docs/pc_tool/ARCHITECTURE.md, 3.7):
  1. the scan's own HEADER JSON "mount" object (the head copies
     /vlp_calibration.json from the SD card into every scan),
  2. a vlp_calibration.json sidecar in the scan's folder (for older scans),
  3. the values set in the app (rough pitch drop-down etc).
"""

from __future__ import annotations

import datetime as _dt
import json
import os

CALIBRATION_FILE = "vlp_calibration.json"
SOLVER_VERSION = "vlp_process-calib-2"

KEYS = ("mount_x", "mount_y", "mount_z", "mount_roll_deg", "mount_pitch_deg", "mount_yaw_deg")

# Puck on its side (spin axis level), its azimuth 0 (the front, opposite
# the cable) pointing straight up and the cable coming out the bottom.
# Leon's assumption for the new head, 2026-12-30; still to check on the real
# scanner (docs/esp32p4/BRINGUP.md). Straight down is then azimuth 180.
# The old Pi system used pitch 135.
DEFAULT_MOUNT = {"mount_x": 0.0, "mount_y": 0.0, "mount_z": 0.0,
                 "mount_roll_deg": 90.0, "mount_pitch_deg": 270.0, "mount_yaw_deg": 0.0}

# Rough pitch choices until the real mount is designed (Leon, 2026-12-06).
PITCH_CHOICES_DEG = (0, 45, 90, 135, 180, 225, 270, 315)


def clean(obj) -> dict | None:
    """Mount values from any dict that has them (numbers only), else None."""
    if not isinstance(obj, dict):
        return None
    out = {}
    for k in KEYS:
        v = obj.get(k)
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            return None
        out[k] = float(v)
    return out


def resolve(header: dict, scan_dir: str | None, fallback: dict | None = None) -> tuple[dict, str]:
    """Returns (mount values, where they came from)."""
    m = clean((header or {}).get("mount"))
    if m:
        when = header["mount"].get("calibrated_at", "?")
        return m, f"embedded in scan (calibrated {when})"
    if scan_dir:
        side = os.path.join(scan_dir, CALIBRATION_FILE)
        if os.path.isfile(side):
            try:
                with open(side, encoding="utf-8") as f:
                    obj = json.load(f)
                m = clean(obj)
                if m:
                    return m, f"{CALIBRATION_FILE} next to the scan (calibrated {obj.get('calibrated_at', '?')})"
            except (OSError, ValueError):
                pass
    m = dict(DEFAULT_MOUNT)
    m.update(clean(fallback) or {})
    return m, "app settings (no calibration in scan)"


def calibration_record(mount: dict, source_scan: str, extra: dict | None = None,
                       when: _dt.datetime | None = None) -> dict:
    """The vlp_calibration.json object. calibrated_at is local time with no
    timezone, which is what the head's parser expects."""
    when = when or _dt.datetime.now()
    rec = {k: round(float(mount[k]), 6) for k in KEYS}
    rec.update({"calibrated_at": when.strftime("%Y-%m-%dT%H:%M:%S"),
                "source_scan": source_scan, "solver_version": SOLVER_VERSION})
    rec.update(extra or {})
    return rec


def write_calibration(path: str, record: dict) -> None:
    """Writes atomically; path may be a folder (SD root, scan folder)."""
    if os.path.isdir(path):
        path = os.path.join(path, CALIBRATION_FILE)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(record, f, indent=2)
    os.replace(tmp, path)
