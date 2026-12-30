"""Auto-level: a scan from a tilted tripod comes out with a flat floor."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from vlp_process import convert, level, pipeline, sim  # noqa: E402

MOUNT = {"mount_x": 0.03, "mount_y": 0.0, "mount_z": 0.12,
         "mount_roll_deg": 90.0, "mount_pitch_deg": 270.0, "mount_yaw_deg": 0.0}


def _floor_normal(xyz, floor_z_guess=-1.5):
    """Normal of the floor points in a cloud (fit on points near the guess)."""
    inside = (np.abs(xyz[:, 0] - 0.5) < 4.0) & (np.abs(xyz[:, 1] - 1.5) < 4.0)   # away from the walls
    inside &= ~((xyz[:, 0] > 0.7) & (xyz[:, 0] < 2.8) & (np.abs(xyz[:, 1]) < 1.3))   # and the table
    p = xyz[inside & (np.abs(xyz[:, 2] - floor_z_guess) < 0.15)]
    c = p.mean(axis=0)
    n = np.linalg.svd(p - c, full_matrices=False)[2][2]
    return n if n[2] > 0 else -n, p


def test_rotation_to_up():
    for n in ([0, 0, 1], [0.05, -0.03, 1], [0.1, 0.1, 0.98]):
        n = np.array(n, float) / np.linalg.norm(n)
        r = level.rotation_to_up(n)
        np.testing.assert_allclose(r @ n, [0, 0, 1], atol=1e-12)
        np.testing.assert_allclose(r @ r.T, np.eye(3), atol=1e-12)


def test_tilted_tripod_is_levelled(tmp_path):
    p = str(tmp_path / "scan.pcap")
    # 3.5° tilt, plus a table top below the head that must not be taken for the floor
    sim.generate(p, rpm=6.0, duration_s=4.0, mount=MOUNT, tilt_deg=(2.0, -3.0),
                 boxes=[((1.0, -1.0, -1.5), (2.5, 1.0, -0.75))])
    scan = pipeline.load(p)
    lv = pipeline.find_level(scan, MOUNT)
    assert lv["found"], lv
    true_tilt = math.degrees(math.acos(math.cos(math.radians(2)) * math.cos(math.radians(3))))
    assert abs(lv["tilt_deg"] - true_tilt) < 0.1, (lv["tilt_deg"], true_tilt)
    assert abs(lv["floor_below_head_m"] - 1.5) < 0.03

    raw = pipeline.process(scan, MOUNT)
    flat = pipeline.process(scan, MOUNT, level_rot=lv["rotation"])
    n_flat, fp = _floor_normal(flat.xyz)
    assert math.degrees(math.acos(n_flat[2])) < 0.05
    assert np.abs(fp[:, 2] + 1.5).max() < 0.03          # whole floor at one height
    np.testing.assert_allclose(np.linalg.norm(flat.xyz, axis=1), np.linalg.norm(raw.xyz, axis=1), atol=1e-9)


def test_no_floor_leaves_cloud(tmp_path):
    p = str(tmp_path / "scan.pcap")
    sim.generate(p, duration_s=1.0, mount=MOUNT, tilt_deg=(15.0, 0.0))   # too steep for a tripod error
    scan = pipeline.load(p)
    lv = pipeline.find_level(scan, MOUNT)
    assert not lv["found"] and "rotation" not in lv


def test_convert_levels_by_default(tmp_path):
    d = tmp_path / "scan1"
    d.mkdir()
    pcap = str(d / "scan.pcap")
    sim.generate(pcap, rpm=6.0, duration_s=2.0, mount=MOUNT, tilt_deg=(0.0, 2.5),
                 header_extra={"mount": MOUNT})
    rep = convert.convert(pcap, {"pcd": str(tmp_path / "a.pcd")})
    assert rep["level"]["found"] and abs(rep["level"]["tilt_deg"] - 2.5) < 0.1
    assert rep["stats"]["level"]["found"]
    assert "levelled 2." in convert.level_summary(rep["level"])
    rep2 = convert.convert(pcap, {"pcd": str(tmp_path / "b.pcd")}, level=False)
    assert "level" not in rep2 and convert.level_summary(None).startswith("not levelled")
