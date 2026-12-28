"""Send a firmware build to the scanner over WiFi (POST /api/firmware).

No Qt here, so the Firmware tab and tests share it. The scanner checks the
file, installs it in its spare app slot and restarts; if the new firmware
fails to start it goes back to the old one by itself.
"""

from __future__ import annotations

import http.client
import json
import os
import time

APP_MAGIC = 0xE9            # ESP image header
DEFAULT_ADDR = "192.168.4.1"  # the scanner's own hotspot


def _host_port(addr: str) -> tuple[str, int]:
    addr = addr.strip()
    for p in ("http://", "https://"):
        if addr.startswith(p):
            addr = addr[len(p):]
    addr = addr.split("/", 1)[0]
    if ":" in addr:
        h, p = addr.rsplit(":", 1)
        return h, int(p)
    return addr, 80


def status(addr: str, timeout: float = 3.0) -> dict | None:
    """The scanner's /api/status, or None if it doesn't answer."""
    host, port = _host_port(addr)
    try:
        c = http.client.HTTPConnection(host, port, timeout=timeout)
        c.request("GET", "/api/status")
        r = c.getresponse()
        body = r.read()
        c.close()
        return json.loads(body) if r.status == 200 else None
    except (OSError, ValueError, http.client.HTTPException):
        return None


def check_file(path: str) -> str | None:
    """None if it looks like an app image, else why not."""
    if not os.path.isfile(path):
        return f"{path} not found (build the firmware first)"
    with open(path, "rb") as f:
        head = f.read(1)
    if not head or head[0] != APP_MAGIC:
        return f"{os.path.basename(path)} is not an ESP32 app image"
    return None


def upload(addr: str, path: str, progress=None, chunk: int = 16 * 1024) -> tuple[bool, str]:
    """Send the file. progress(sent, total) is called as it goes."""
    why = check_file(path)
    if why:
        return False, why
    total = os.path.getsize(path)
    host, port = _host_port(addr)
    try:
        c = http.client.HTTPConnection(host, port, timeout=60)
        c.putrequest("POST", "/api/firmware")
        c.putheader("Content-Type", "application/octet-stream")
        c.putheader("Content-Length", str(total))
        c.endheaders()
        sent = 0
        with open(path, "rb") as f:
            while True:
                b = f.read(chunk)
                if not b:
                    break
                c.send(b)
                sent += len(b)
                if progress:
                    progress(sent, total)
        r = c.getresponse()
        body = r.read()
        c.close()
    except (OSError, http.client.HTTPException) as e:
        return False, f"Upload to {host} failed: {e}"
    try:
        j = json.loads(body)
    except ValueError:
        return False, f"Unexpected reply from the scanner (HTTP {r.status})"
    return bool(j.get("ok")), str(j.get("message") or ("Installed" if j.get("ok") else "Update failed"))


def wait_back(addr: str, timeout: float = 90.0, poll: float = 2.0, settle: float = 3.0) -> dict | None:
    """After an install: wait for the restart, then for the scanner to answer
    again. Returns its status, or None if it didn't come back in time."""
    time.sleep(settle)
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        s = status(addr, timeout=2.0)
        if s is not None:
            return s
        time.sleep(poll)
    return None
