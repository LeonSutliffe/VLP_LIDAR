"""Long scans are processed a chunk at a time; chunking must not change the points."""
import os
import struct
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from vlp_process import convert, pipeline, sim  # noqa: E402


def _points(scan, mount, chunk):
    proc = pipeline.Processing(scan, mount, chunk_packets=chunk)
    return pipeline.concat(list(proc.chunks()), proc.stats)


def test_chunked_equals_whole(tmp_path):
    p = str(tmp_path / "scan.pcap")
    truth = sim.generate(p, duration_s=2.0, dual=True)
    scan = pipeline.load(p)
    whole = _points(scan, truth["mount"], 10**9)
    chunked = _points(scan, truth["mount"], 37)
    assert chunked.stats["chunks"] > 10 and whole.stats["chunks"] == 1
    for name in ("xyz", "intensity", "ring", "head_deg", "t_s", "return_idx", "azimuth_deg"):
        np.testing.assert_array_equal(getattr(chunked, name), getattr(whole, name))
    for k in ("points", "points_decoded", "points_outside_encoder_range", "points_bottom_cut"):
        assert chunked.stats[k] == whole.stats[k]


def test_packets_read_from_file_match(tmp_path):
    p = str(tmp_path / "scan.pcap")
    sim.generate(p, duration_s=0.5)
    scan = pipeline.load(p)
    pk = scan.read_packets([0, 5, scan.n_packets - 1])
    assert pk.shape == (3, 1206)
    ts = [struct.unpack_from("<I", bytes(row), 1200)[0] for row in pk]
    assert ts == [int(scan.vlp_ts[i]) for i in (0, 5, scan.n_packets - 1)]


def _read_pcd(path):
    with open(path, "rb") as f:
        data = f.read()
    head, body = data.split(b"DATA binary\n", 1)
    n = int([ln for ln in head.decode().splitlines() if ln.startswith("POINTS")][0].split()[1])
    return np.frombuffer(body, dtype=np.float32).reshape(n, 4)


def test_streamed_outputs_match_points(tmp_path, monkeypatch):
    import laspy

    d = tmp_path / "scan1"
    d.mkdir()
    pcap = str(d / "scan.pcap")
    sim.generate(pcap, duration_s=1.5, dual=True)

    monkeypatch.setattr(pipeline, "CHUNK_PACKETS", 50)
    targets = {f: str(tmp_path / f"out.{f}") for f in ("pcd", "e57", "laz")}
    rep = convert.convert(pcap, targets, app_mount=None, level=False)
    # the sim's mount is not embedded, so convert used defaults; compare like with like
    ref = _points(pipeline.load(pcap), rep["stats"]["mount"], 10**9)
    assert rep["stats"]["chunks"] > 5
    assert rep["stats"]["points"] == ref.xyz.shape[0]
    assert not [f for f in os.listdir(tmp_path) if ".part" in f or f.endswith(".points")]

    pcd = _read_pcd(targets["pcd"])
    np.testing.assert_allclose(pcd[:, :3], ref.xyz.astype(np.float32))
    np.testing.assert_array_equal(pcd[:, 3], ref.intensity)

    las = laspy.read(targets["laz"])
    assert len(las.x) == ref.xyz.shape[0]
    assert np.abs(np.asarray(las.x) - ref.xyz[:, 0]).max() < 1e-4
    assert set(np.unique(las.return_number)) <= {1, 2}
    final = [v for v in las.evlrs if v.user_id == "VLP_LIDAR" and v.record_id == 2]
    assert final and b'"points"' in final[0].record_data

    with open(targets["e57"], "rb") as f:
        raw = f.read()
    assert raw[:8] == b"ASTM-E57"
    assert struct.unpack_from("<Q", raw, 16)[0] == len(raw)   # filePhysicalLength patched in
    try:
        import pye57   # reference reader, dev only (checks every page CRC)
    except ImportError:
        return
    e = pye57.E57(targets["e57"])
    assert e.get_header(0).point_count == ref.xyz.shape[0]
    np.testing.assert_allclose(e.read_scan_raw(0)["cartesianX"], ref.xyz[:, 0].astype(np.float32))
