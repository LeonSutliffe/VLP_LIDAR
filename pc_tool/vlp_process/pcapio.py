"""Minimal libpcap reader/writer for VLP_LIDAR scans (see docs/esp32p4/RAW_FORMAT.md).

Only what the scanner writes: classic pcap, microsecond timestamps, Ethernet
link type, IPv4 + UDP. The reader stops quietly at a truncated last record
(power lost mid-scan).
"""

from __future__ import annotations

import os
import re
import struct
from dataclasses import dataclass
from typing import BinaryIO, Iterator

PCAP_MAGIC = 0xA1B2C3D4
LINKTYPE_ETHERNET = 1
ETH_HDR = 14
IP_HDR = 20
UDP_HDR = 8
FRAME_HDR = ETH_HDR + IP_HDR + UDP_HDR


@dataclass
class UdpRecord:
    t_us: int          # pcap timestamp in microseconds
    src_ip: bytes      # 4 bytes
    src_port: int
    dst_port: int
    payload: bytes
    offset: int = -1   # where the payload starts in the file


_PART_RE = re.compile(r"^scan_(\d{3,})\.pcap$", re.IGNORECASE)


def scan_parts(path: str) -> list[str]:
    """Every file of one scan, in order. Past ~4 GB (the FAT32 file limit) the
    scanner continues a scan in scan_002.pcap, scan_003.pcap, ... next to
    scan.pcap; each part is a complete pcap. Any other .pcap is one file."""
    if os.path.basename(path).lower() != "scan.pcap":
        return [path]
    d = os.path.dirname(path) or "."
    parts = []
    for name in os.listdir(d):
        m = _PART_RE.match(name)
        if m and int(m.group(1)) >= 2:
            parts.append((int(m.group(1)), os.path.join(d, name)))
    return [path] + [p for _, p in sorted(parts)]


def read_udp_records(f: BinaryIO) -> Iterator[UdpRecord]:
    gh = f.read(24)
    if len(gh) < 24:
        raise ValueError("not a pcap file (too short)")
    magic = struct.unpack("<I", gh[:4])[0]
    if magic == PCAP_MAGIC:
        endian = "<"
    elif magic == 0xD4C3B2A1:
        endian = ">"
    else:
        raise ValueError(f"not a microsecond pcap file (magic 0x{magic:08X})")
    linktype = struct.unpack(endian + "I", gh[20:24])[0]
    if linktype != LINKTYPE_ETHERNET:
        raise ValueError(f"unsupported pcap link type {linktype}")
    rec_hdr = struct.Struct(endian + "IIII")
    pos = 24
    while True:
        h = f.read(16)
        if len(h) < 16:
            return
        ts_sec, ts_usec, incl_len, _orig = rec_hdr.unpack(h)
        frame = f.read(incl_len)
        if len(frame) < incl_len:
            return  # truncated tail
        frame_pos = pos + 16
        pos = frame_pos + incl_len
        if incl_len < FRAME_HDR or frame[12:14] != b"\x08\x00" or frame[23] != 17:
            continue  # not IPv4/UDP
        ihl = (frame[14] & 0x0F) * 4
        udp = ETH_HDR + ihl
        src_port, dst_port, ulen = struct.unpack(">HHH", frame[udp:udp + 6])
        payload = frame[udp + UDP_HDR: udp + max(ulen, UDP_HDR)]
        yield UdpRecord(ts_sec * 1_000_000 + ts_usec, frame[26:30], src_port, dst_port, payload,
                        frame_pos + udp + UDP_HDR)


def _ip_checksum(hdr: bytes) -> int:
    s = sum(struct.unpack(">10H", hdr))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return (~s) & 0xFFFF


class PcapWriter:
    """Writes the same framing the firmware writes (used by tests and the simulator)."""

    def __init__(self, f: BinaryIO):
        self.f = f
        f.write(struct.pack("<IHHiIII", PCAP_MAGIC, 2, 4, 0, 0, 65535, LINKTYPE_ETHERNET))

    def write_udp(self, t_us: int, src_ip: bytes, dst_ip: bytes, src_port: int, dst_port: int, payload: bytes):
        ip = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, IP_HDR + UDP_HDR + len(payload), 0, 0x4000,
                                   64, 17, 0, src_ip, dst_ip))
        struct.pack_into(">H", ip, 10, _ip_checksum(bytes(ip)))
        udp = struct.pack(">HHHH", src_port, dst_port, UDP_HDR + len(payload), 0)
        eth = b"\xff" * 6 + b"\x02\x00\x00\x00\x00\x01" + b"\x08\x00"
        frame = eth + bytes(ip) + udp + payload
        self.f.write(struct.pack("<IIII", t_us // 1_000_000, t_us % 1_000_000, len(frame), len(frame)))
        self.f.write(frame)
