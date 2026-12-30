"""Which scans the app has converted before, so converting the same scan
(same project + scan name) again asks first. Kept in one small JSON file
per user, outside the scans themselves (the SD card gets wiped)."""

from __future__ import annotations

import json
import os
import time

FILE_NAME = "converted_scans.json"


def default_path(app: str = "vlp_process") -> str:
    base = os.environ.get("APPDATA") or os.path.join(os.path.expanduser("~"), ".config")
    return os.path.join(base, "VLP_LIDAR", app, FILE_NAME)


def _key(project: str, name: str) -> str:
    return f"{project}\n{name}".lower()


class History:
    def __init__(self, path: str):
        self.path = path
        self.entries: dict[str, dict] = {}
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
            for e in data.get("scans", []):
                self.entries[_key(e["project"], e["scan"])] = e
        except (OSError, ValueError, KeyError, TypeError):
            pass   # no file yet, or unreadable: start empty

    def find(self, project: str, name: str) -> dict | None:
        return self.entries.get(_key(project, name))

    def record(self, project: str, name: str, raw: str, outputs: dict) -> dict:
        e = self.find(project, name) or {"project": project, "scan": name, "times": 0}
        e.update(raw=raw, outputs=dict(outputs), converted_at=time.strftime("%Y-%m-%d %H:%M"),
                 times=int(e.get("times", 0)) + 1)
        self.entries[_key(project, name)] = e
        self.save()
        return e

    def moved(self, project: str, name: str, raw: str) -> None:
        e = self.find(project, name)
        if e is not None:
            e["raw"] = raw
            self.save()

    def clear(self) -> None:
        self.entries.clear()
        self.save()

    def save(self) -> None:
        os.makedirs(os.path.dirname(os.path.abspath(self.path)), exist_ok=True)
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump({"version": 1, "scans": sorted(self.entries.values(), key=lambda e: (e["project"], e["scan"]))},
                      f, indent=1)
        os.replace(tmp, self.path)
