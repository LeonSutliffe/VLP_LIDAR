"""Reads frames.pcap (from test_frames.c) with the PC tool's reader."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..", "pc_tool"))
from vlp_process import pipeline  # noqa: E402

scan = pipeline.load("frames.pcap")
assert scan.header == {"format": "vlp_lidar_raw", "start_counts": 100}, scan.header
assert list(scan.enc_counts) == [100, 4196, 8292], scan.enc_counts
assert list(scan.enc_t_us) == [1010000, 1020000, 1030000]
assert scan.packets.shape == (1, 1206) and scan.arrival_us[0] == 1015000
print("PC tool reads firmware frames correctly")
