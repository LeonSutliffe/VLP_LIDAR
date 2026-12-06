"""Command line: vlp-process scan.pcap [-f pcd,e57,las] [-o out_dir]."""

from __future__ import annotations

import argparse
import json
import os
import sys
import time

import numpy as np

from . import __version__, pipeline
from .writers.e57 import write_e57
from .writers.las import write_las
from .writers.pcd import write_pcd


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="vlp-process", description=__doc__)
    ap.add_argument("scan", help="scan.pcap, or a scan folder containing it")
    ap.add_argument("-f", "--formats", default="pcd", help="comma list of pcd,e57,las (default pcd)")
    ap.add_argument("-o", "--out", help="output folder (default: next to the scan)")
    ap.add_argument("--mount", help="JSON file with mount_x/y/z (m) and mount_roll/pitch/yaw_deg")
    ap.add_argument("--min-range", type=float, default=0.4)
    ap.add_argument("--max-range", type=float, default=120.0)
    ap.add_argument("--version", action="version", version=__version__)
    a = ap.parse_args(argv)

    path = a.scan
    if os.path.isdir(path):
        path = os.path.join(path, "scan.pcap")
    out_dir = a.out or os.path.dirname(os.path.abspath(path))
    os.makedirs(out_dir, exist_ok=True)
    base = os.path.join(out_dir, os.path.basename(os.path.dirname(os.path.abspath(path))) or "scan")

    t0 = time.time()
    scan = pipeline.load(path)
    res = pipeline.process(scan, pipeline.load_mount(a.mount), a.min_range, a.max_range)
    pts = np.column_stack([res.xyz, res.intensity]).astype(np.float32)
    meta = {"description": "VLP_LIDAR scan", "station_name": scan.header.get("scan_name", "scan"),
            "extra_string_fields": {"vlpLidarScanHeaderJson": json.dumps(scan.header),
                                    "vlpLidarProcessStatsJson": json.dumps(res.stats)}}
    for fmt in [s.strip().lower() for s in a.formats.split(",") if s.strip()]:
        if fmt == "pcd":
            write_pcd(base + ".pcd", pts, ("x", "y", "z", "intensity"))
        elif fmt == "e57":
            write_e57(base + ".e57", pts, metadata=meta)
        elif fmt == "las":
            write_las(base + ".las", res.xyz, res.intensity)
        else:
            print(f"unknown format {fmt!r}", file=sys.stderr)
            return 2
        print(f"wrote {base}.{fmt}")
    print(json.dumps(res.stats, indent=2))
    if scan.footer is None:
        print("note: scan has no footer (power lost or still recording?)", file=sys.stderr)
    print(f"{res.stats['points']} points in {time.time() - t0:.1f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
