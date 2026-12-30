"""Remembered settings (Windows registry via QSettings)."""

from __future__ import annotations

from PySide6.QtCore import QSettings

from .. import mount as mountmod

_DEFAULTS = {
    "out_dir": "",
    "formats": "pcd,laz",
    "roll_deg": mountmod.DEFAULT_MOUNT["mount_roll_deg"],
    "pitch_deg": mountmod.DEFAULT_MOUNT["mount_pitch_deg"],
    # no control for it: set by "Use solved pitch/roll as app default"
    "yaw_deg": mountmod.DEFAULT_MOUNT["mount_yaw_deg"],
    "x_mm": 0.0, "y_mm": 0.0, "z_mm": 0.0,
    "browse_dir": "",
    "repo_dir": "",
    "idf_profile": "",
    "port": "",
    "baud": 115200,
    "scanner_addr": "4.3.2.1",
    "offer_raw_move": "yes",   # after converting, offer to move raws into <output>/raw files
    "level": 1,   # auto-level to the floor (level.py)
}


class Settings:
    def __init__(self, org: str = "VLP_LIDAR", app: str = "vlp_process"):
        self.q = QSettings(org, app)
        self.app = app

    def history_path(self) -> str:
        """converted_scans.json for this app name (tests use their own)."""
        from .. import history
        return history.default_path(self.app)

    def get(self, key: str):
        default = _DEFAULTS.get(key)
        v = self.q.value(key, default)
        if isinstance(default, float):
            try:
                return float(v)
            except (TypeError, ValueError):
                return default
        if isinstance(default, int):
            try:
                return int(v)
            except (TypeError, ValueError):
                return default
        return "" if v is None else str(v)

    def set(self, key: str, value) -> None:
        self.q.setValue(key, value)

    def app_mount(self) -> dict:
        """Mount values used when a scan carries no calibration."""
        return {"mount_x": self.get("x_mm") / 1000.0, "mount_y": self.get("y_mm") / 1000.0,
                "mount_z": self.get("z_mm") / 1000.0, "mount_roll_deg": self.get("roll_deg"),
                "mount_pitch_deg": self.get("pitch_deg"), "mount_yaw_deg": self.get("yaw_deg")}
