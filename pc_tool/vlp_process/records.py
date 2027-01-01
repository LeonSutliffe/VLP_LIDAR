"""Scanner records on UDP port 2370 (see docs/esp32p4/RAW_FORMAT.md)."""

from __future__ import annotations

import json
import struct

HEAD_PORT = 2370
MAGIC = b"VLPH"
VERSION = 1

ENCODER = 1
EVENT = 2
HEADER = 3
FOOTER = 4
BATTERY = 5
MOTOR = 6       # brushless motor feedback (current, rpm, angle, fault, mode, setpoint)

EV_MOTOR_START = 1
EV_SPEED_REACHED = 2
EV_STOP_REQUESTED = 3
EV_MOTOR_STOPPED = 4
EV_USER_STOP = 5
EV_WARNING = 10
EV_FAULT = 11


def pack(rtype: int, body: bytes) -> bytes:
    return MAGIC + struct.pack("<BBH", VERSION, rtype, len(body)) + body


def pack_encoder(counts: int, rtt_us: int = 0, flags: int = 0) -> bytes:
    return pack(ENCODER, struct.pack("<qIB", counts, rtt_us, flags))


def pack_json(rtype: int, obj: dict) -> bytes:
    return pack(rtype, json.dumps(obj).encode("utf-8"))


def pack_event(code: int, text: str = "") -> bytes:
    return pack(EVENT, struct.pack("<H", code) + text.encode("utf-8"))


def parse(payload: bytes):
    """Returns (type, decoded body) or None if not a scanner record."""
    if len(payload) < 8 or payload[:4] != MAGIC:
        return None
    _ver, rtype, length = struct.unpack("<BBH", payload[4:8])
    body = payload[8:8 + length]
    if rtype == ENCODER:
        counts, rtt, flags = struct.unpack("<qIB", body[:13])
        return rtype, (counts, rtt, flags)
    if rtype in (HEADER, FOOTER):
        return rtype, json.loads(body.decode("utf-8"))
    if rtype == EVENT:
        code = struct.unpack("<H", body[:2])[0]
        return rtype, (code, body[2:].decode("utf-8", "replace"))
    if rtype == BATTERY:
        return rtype, struct.unpack("<I", body[:4])[0]
    if rtype == MOTOR and len(body) >= 10:
        current, speed10, angle, fault, mode, set10 = struct.unpack("<hhHBBh", body[:10])
        return rtype, {"current_raw": current, "rpm": speed10 / 10.0, "angle_deg": angle * 360.0 / 65536,
                       "fault": fault, "mode": mode, "setpoint_rpm": set10 / 10.0}
    return rtype, body
