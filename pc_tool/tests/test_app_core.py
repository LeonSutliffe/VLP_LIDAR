"""Bottom cut, mount sources, calibration solve, LAZ output, file naming."""

import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from vlp_process import calib, convert, filters, pipeline, sim  # noqa: E402
from vlp_process import mount as mountmod  # noqa: E402

TRUE = {"mount_x": 0.03, "mount_y": 0.0, "mount_z": 0.12,
        "mount_roll_deg": 92.0, "mount_pitch_deg": 118.0, "mount_yaw_deg": 0.0}


def test_bottom_cut_window_wraps():
    a = np.array([0, 10, 170, 180, 190, 350, 359.5])
    assert filters.in_window(a, 170, 190).tolist() == [False, False, True, True, True, False, False]
    assert filters.in_window(a, 350, 10).tolist() == [True, True, False, False, False, True, True]
    assert filters.bottom_cut_keep(a, None).all()


def test_bottom_cut_drops_points(tmp_path):
    p = str(tmp_path / "scan.pcap")
    sim.generate(p, duration_s=1.0)
    scan = pipeline.load(p)
    full = pipeline.process(scan, None, bottom_cut=None)
    cut = pipeline.process(scan, None, bottom_cut=(170.0, 190.0))
    assert cut.stats["points_bottom_cut"] > 0
    assert cut.stats["points"] == full.stats["points"] - cut.stats["points_bottom_cut"]
    assert not filters.in_window(cut.azimuth_deg, 170.0, 190.0).any()


def test_mount_source_order(tmp_path):
    d = tmp_path / "s"
    d.mkdir()
    app = dict(mountmod.DEFAULT_MOUNT, mount_pitch_deg=45.0)
    m, src = mountmod.resolve({}, str(d), app)
    assert m["mount_pitch_deg"] == 45.0 and src.startswith("app")
    rec = mountmod.calibration_record(dict(app, mount_pitch_deg=120.5), "cal")
    mountmod.write_calibration(str(d), rec)
    m, src = mountmod.resolve({}, str(d), app)
    assert m["mount_pitch_deg"] == 120.5 and "next to the scan" in src
    hdr = {"mount": dict(rec, mount_pitch_deg=118.25)}
    m, src = mountmod.resolve(hdr, str(d), app)
    assert m["mount_pitch_deg"] == 118.25 and src.startswith("embedded")
    # calibrated_at must be what the head parses: YYYY-MM-DDTHH:MM:SS, no zone
    assert len(rec["calibrated_at"]) == 19 and rec["calibrated_at"][10] == "T"
    # a broken embedded object falls through
    m, src = mountmod.resolve({"mount": {"mount_x": "bad"}}, str(d), app)
    assert "next to the scan" in src


def test_calibration_solves_roll_pitch_from_rough_start(tmp_path):
    p = str(tmp_path / "scan.pcap")
    sim.generate(p, rpm=6.0, duration_s=10.0, mount=TRUE, header_extra={"calibration": True})
    start = dict(TRUE, mount_roll_deg=90.0, mount_pitch_deg=135.0)   # 45-degree drop-down guess
    r = calib.solve(pipeline.load(p), start)
    assert r["success"], r
    assert abs(r["mount_roll_deg"] - 92.0) < 0.1, r
    assert abs(r["mount_pitch_deg"] - 118.0) < 0.1, r


def test_convert_calibration_and_embedded_mount(tmp_path):
    sd = tmp_path / "sd" / "home"
    (sd / "cal").mkdir(parents=True)
    sim.generate(str(sd / "cal" / "scan.pcap"), rpm=6.0, duration_s=10.0, mount=TRUE,
                 header_extra={"calibration": True, "project": "home", "scan_name": "cal"})
    app = dict(TRUE, mount_roll_deg=90.0, mount_pitch_deg=135.0)
    rep = convert.convert(str(sd / "cal" / "scan.pcap"), {}, app)
    assert rep["kind"] == "calibration" and rep["calibration"]["success"]
    rec = rep["calibration_record"]
    assert (sd / "cal" / convert.CAL_RESULT_FILE).exists()

    # the head copies the SD file into the next scan's header
    (sd / "s1").mkdir()
    sim.generate(str(sd / "s1" / "scan.pcap"), duration_s=2.0, mount=TRUE,
                 header_extra={"project": "home", "scan_name": "s1", "mount": rec})
    pcap = str(sd / "s1" / "scan.pcap")
    out = tmp_path / "out"
    base = os.path.join(str(out), convert.output_base(pcap))
    assert os.path.basename(base) == "home_s1"
    rep = convert.convert(pcap, {"laz": base + ".laz", "pcd": base + ".pcd"}, app)
    assert rep["mount_source"].startswith("embedded")
    import laspy
    las = laspy.read(base + ".laz")
    assert len(las.points) == rep["stats"]["points"]
    xyz = np.column_stack([las.x, las.y, las.z])
    lo, hi = np.abs(xyz - sim.ROOM_MIN), np.abs(xyz - sim.ROOM_MAX)
    err = np.minimum(lo, hi).min(axis=1)
    assert np.percentile(err, 99) < 0.012, np.percentile(err, [50, 99])
    vlr = [v for v in las.header.vlrs if v.user_id == "VLP_LIDAR"][0]
    assert json.loads(vlr.record_data)["header"]["scan_name"] == "s1"


def test_find_scans_and_next_free(tmp_path):
    for n in ("a", "b"):
        (tmp_path / "proj" / n).mkdir(parents=True)
        (tmp_path / "proj" / n / "scan.pcap").write_bytes(b"")
    found = convert.find_scans(str(tmp_path))
    assert [os.path.basename(os.path.dirname(f)) for f in found] == ["a", "b"]
    f = tmp_path / "x.pcd"
    assert convert.next_free(str(f)) == str(f)
    f.write_text("1")
    assert convert.next_free(str(f)).endswith("x_2.pcd")


def test_scan_note(tmp_path):
    p = str(tmp_path / "scan.pcap")
    sim.generate(p, duration_s=1.0, header_extra={"note": "kitchen,\n door open"})
    assert convert.scan_note(p) == "kitchen, door open"
    q = str(tmp_path / "b" / "scan.pcap")
    os.makedirs(os.path.dirname(q))
    sim.generate(q, duration_s=1.0)
    assert convert.scan_note(q) == ""
    with open(os.path.join(os.path.dirname(q), "scan.json"), "w") as f:
        json.dump({"note": "from footer"}, f)
    assert convert.scan_note(q) == "from footer"
