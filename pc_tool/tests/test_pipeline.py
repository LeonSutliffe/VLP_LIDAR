import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from vlp_process import pipeline, sim  # noqa: E402
from vlp_process.cli import main  # noqa: E402


def wall_distance(xyz):
    lo = np.abs(xyz - sim.ROOM_MIN)
    hi = np.abs(xyz - sim.ROOM_MAX)
    return np.minimum(lo, hi).min(axis=1)


@pytest.mark.parametrize("dual", [False, True])
def test_points_land_on_walls(tmp_path, dual):
    p = str(tmp_path / "scan.pcap")
    truth = sim.generate(p, duration_s=4.0, dual=dual)
    scan = pipeline.load(p)
    res = pipeline.process(scan, truth["mount"])
    assert res.stats["return_mode"] == ("dual" if dual else "strongest")
    assert res.stats["points"] > 100_000
    err = wall_distance(res.xyz)
    # 2 mm range quantisation + encoder quantisation (0.022 deg) over ~6 m.
    assert np.percentile(err, 99) < 0.01, np.percentile(err, [50, 99, 99.9])
    assert abs(res.stats["clock_drift_ppm"] - 40.0) < 2.0


def test_wrong_mount_is_visibly_wrong(tmp_path):
    p = str(tmp_path / "scan.pcap")
    truth = sim.generate(p, duration_s=2.0)
    bad = dict(truth["mount"], mount_pitch_deg=truth["mount"]["mount_pitch_deg"] + 2.0)
    res = pipeline.process(pipeline.load(p), bad)
    assert np.percentile(wall_distance(res.xyz), 90) > 0.03


def test_truncated_file_still_reads(tmp_path):
    p = str(tmp_path / "scan.pcap")
    truth = sim.generate(p, duration_s=2.0)
    size = os.path.getsize(p)
    with open(p, "r+b") as f:
        f.truncate(size - 700)
    res = pipeline.process(pipeline.load(p), truth["mount"])
    assert res.stats["points"] > 10_000


def test_cli_writes_all_formats(tmp_path):
    d = tmp_path / "scan1"
    d.mkdir()
    sim.generate(str(d / "scan.pcap"), duration_s=1.0)
    assert main([str(d), "-f", "pcd,e57,las"]) == 0
    for ext in ("pcd", "e57", "las"):
        assert (d / f"scan1.{ext}").stat().st_size > 1000
