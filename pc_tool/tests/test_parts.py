"""Scans past ~4 GB continue in scan_002.pcap, ...; they must read as one scan."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from vlp_process import convert, pipeline, sim  # noqa: E402
from vlp_process.pcapio import PcapWriter, read_udp_records, scan_parts  # noqa: E402


def _split(src, d, cuts):
    """Rewrite src as scan.pcap + scan_002.pcap ... cut at the given record numbers."""
    with open(src, "rb") as f:
        recs = list(read_udp_records(f))
    bounds = [0, *cuts, len(recs)]
    for k in range(len(bounds) - 1):
        name = "scan.pcap" if k == 0 else f"scan_{k + 1:03d}.pcap"
        with open(os.path.join(d, name), "wb") as f:
            w = PcapWriter(f)
            for r in recs[bounds[k]:bounds[k + 1]]:
                w.write_udp(r.t_us, r.src_ip, b"\x7f\x00\x00\x01", r.src_port, r.dst_port, r.payload)
    return len(recs)


def test_split_scan_reads_as_one(tmp_path):
    whole_p = str(tmp_path / "whole.pcap")
    truth = sim.generate(whole_p, duration_s=2.0, dual=True)
    d = tmp_path / "proj" / "s1"
    d.mkdir(parents=True)
    n = _split(whole_p, str(d), [1000, 2500])
    first = str(d / "scan.pcap")
    # Part 10 sorts after part 3 by number, not by name; unrelated pcaps are ignored.
    assert [os.path.basename(p) for p in scan_parts(first)] == ["scan.pcap", "scan_002.pcap", "scan_003.pcap"]
    assert n > 2500

    whole, split = pipeline.load(whole_p), pipeline.load(first)
    assert split.n_packets == whole.n_packets and split.footer == whole.footer and split.header == whole.header
    np.testing.assert_array_equal(split.enc_counts, whole.enc_counts)
    np.testing.assert_array_equal(split.read_packets(np.arange(split.n_packets)), whole.packets)
    assert set(split.vlp_part.tolist()) == {0, 1, 2}

    a = pipeline.concat(list(pipeline.Processing(whole, truth["mount"], chunk_packets=97).chunks()), {})
    b = pipeline.concat(list(pipeline.Processing(split, truth["mount"], chunk_packets=97).chunks()), {})
    np.testing.assert_array_equal(a.xyz, b.xyz)

    # A folder or a later part both find the scan once, by its first file.
    assert convert.find_scans(str(tmp_path / "proj")) == [first]
    assert convert.find_scans(str(d / "scan_003.pcap")) == [first]


def test_part_numbers_sort_numerically(tmp_path):
    for name in ("scan.pcap", "scan_010.pcap", "scan_002.pcap", "scan_003.pcap", "other.pcap", "scan_001.pcap"):
        (tmp_path / name).write_bytes(b"")
    names = [os.path.basename(p) for p in scan_parts(str(tmp_path / "scan.pcap"))]
    assert names == ["scan.pcap", "scan_002.pcap", "scan_003.pcap", "scan_010.pcap"]
