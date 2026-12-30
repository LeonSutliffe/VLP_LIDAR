"""Command line: vlp-process <scan.pcap | scan folder | parent folder> [-f pcd,e57,laz] [-o out_dir].

The GUI (vlp-process-gui) is the normal way in; this is for tests and batch runs.
"""

from __future__ import annotations

import argparse
import json
import os
import sys

from . import __version__, bumpcheck, convert, pipeline


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="vlp-process", description=__doc__)
    ap.add_argument("scan", help="scan.pcap, a scan folder, or a folder of scans")
    ap.add_argument("-f", "--formats", default="pcd", help="comma list of pcd,e57,laz,las (default pcd)")
    ap.add_argument("-o", "--out", help="output folder (default: next to each scan, named after its folder)")
    ap.add_argument("--mount", help="JSON file with mount_x/y/z (m) and mount_roll/pitch/yaw_deg, used "
                                     "when a scan carries no calibration")
    ap.add_argument("--no-level", action="store_true", help="don't find the floor and level the cloud "
                                                            "(default: level it when a floor is found)")
    ap.add_argument("--overwrite", action="store_true", help="overwrite outputs (default: add _2, _3 ...)")
    ap.add_argument("--version", action="version", version=__version__)
    a = ap.parse_args(argv)

    fmts = [s.strip().lower() for s in a.formats.split(",") if s.strip()]
    bad = [f for f in fmts if f not in convert.FORMATS + ("las",)]
    if bad:
        print(f"unknown format(s): {', '.join(bad)}", file=sys.stderr)
        return 2
    scans = convert.find_scans(a.scan)
    if not scans:
        print(f"no scan.pcap found under {a.scan}", file=sys.stderr)
        return 2
    app_mount = pipeline.load_mount(a.mount)
    rc = 0
    for pcap in scans:
        d = os.path.dirname(os.path.abspath(pcap))
        if a.out:
            base = os.path.join(a.out, convert.output_base(pcap))
        else:
            base = os.path.join(d, os.path.basename(d) or "scan")
        targets = {}
        for f in fmts:
            p = f"{base}.{f}"
            targets[f] = p if a.overwrite else convert.next_free(p)
        try:
            rep = convert.convert(pcap, targets, app_mount, level=not a.no_level)
        except Exception as e:  # noqa: BLE001
            print(f"FAILED {pcap}: {e}", file=sys.stderr)
            rc = 1
            continue
        if rep["kind"] == "calibration":
            print(json.dumps(rep["calibration"], indent=2))
        else:
            for p in rep["outputs"].values():
                print(f"wrote {p}")
            st = rep["stats"]
            print(f"{st['points']} points, {st['turns']} turns, mount from {rep['mount_source']}, {rep['seconds']} s")
            print(convert.level_summary(rep.get("level")))
            if not st.get("bump_check", {}).get("moved"):
                print(bumpcheck.summary(st.get("bump_check")))
        if "warning" in rep:
            print("note: " + rep["warning"], file=sys.stderr)
    return rc


if __name__ == "__main__":
    sys.exit(main())
