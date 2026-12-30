"""Raw scan move (copy, check, then delete), history file, names and metadata."""

import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import pytest  # noqa: E402

from vlp_process import convert, history, rawmove, sim  # noqa: E402


def _scan(root, project="home", name="0007_home_x"):
    d = root / project / name
    d.mkdir(parents=True)
    (d / "scan.pcap").write_bytes(os.urandom(3 * 1024 * 1024 + 17))
    (d / "scan.json").write_text('{"ok": true}')
    return d


def test_move_across_drives_copies_checks_then_deletes(tmp_path, monkeypatch):
    d = _scan(tmp_path / "sd")
    data = (d / "scan.pcap").read_bytes()
    monkeypatch.setattr(rawmove, "_same_device", lambda a, b: False)   # force the copy path
    new = rawmove.move_scan(str(d), str(tmp_path / "out"), "home")
    assert new == str(tmp_path / "out" / "raw files" / "home" / "0007_home_x")
    assert open(os.path.join(new, "scan.pcap"), "rb").read() == data
    assert not d.exists() and not (tmp_path / "sd" / "home").exists()
    # same name again goes to _2, never over the first
    d2 = _scan(tmp_path / "sd")
    new2 = rawmove.move_scan(str(d2), str(tmp_path / "out"), "home")
    assert new2.endswith("0007_home_x_2")


def test_bad_copy_leaves_original(tmp_path, monkeypatch):
    d = _scan(tmp_path / "sd")
    monkeypatch.setattr(rawmove, "_same_device", lambda a, b: False)
    monkeypatch.setattr(rawmove, "_hash", lambda p: "not-the-same")
    with pytest.raises(rawmove.MoveError):
        rawmove.move_scan(str(d), str(tmp_path / "out"), "home")
    assert (d / "scan.pcap").is_file() and (d / "scan.json").is_file()
    assert os.listdir(tmp_path / "out" / "raw files" / "home") == []   # temp copy cleaned up


def test_history_round_trip(tmp_path):
    p = str(tmp_path / "h" / history.FILE_NAME)
    h = history.History(p)
    assert h.find("home", "s1") is None
    h.record("home", "s1", "E:/home/s1", {"pcd": "C:/out/home_s1.pcd"})
    h.record("Home", "S1", "E:/home/s1", {"pcd": "C:/out/home_s1.pcd"})
    h2 = history.History(p)
    assert h2.find("home", "s1")["times"] == 2
    assert h2.find("other", "s1") is None
    h2.moved("home", "s1", "C:/out/raw files/home/s1")
    assert history.History(p).find("home", "s1")["raw"] == "C:/out/raw files/home/s1"


def test_output_names_always_have_project(tmp_path):
    for name, want in (("0007_home_kitchen", "0007_home_kitchen"), ("0007_kitchen", "home_0007_kitchen"),
                       ("home_s1", "home_s1"), ("s1", "home_s1"), ("0007_homeowner", "home_0007_homeowner")):
        assert convert.output_base("x/scan.pcap", {"project": "home", "scan_name": name}) == want
    # the head keeps only 12 characters of a long project in the name
    assert convert.output_base("x/scan.pcap", {"project": "warehouse_north", "scan_name": "0003_warehouse_no_a"}) \
        == "0003_warehouse_no_a"


def test_project_in_converted_metadata(tmp_path):
    d = tmp_path / "home" / "0007_home_a"
    d.mkdir(parents=True)
    pcap = str(d / "scan.pcap")
    sim.generate(pcap, duration_s=0.5, header_extra={"project": "home", "scan_name": "0007_home_a"})
    out = tmp_path / "out"
    targets = {"pcd": str(out / "a.pcd"), "laz": str(out / "a.laz")}
    convert.convert(pcap, targets)
    head = open(targets["pcd"], "rb").read(400).decode("ascii", "replace")
    assert "# project home" in head and "# scan 0007_home_a" in head
    from vlp_process.writers.e57 import read_pcd_points
    pts, fields = read_pcd_points(targets["pcd"])
    assert fields == ("x", "y", "z", "intensity") and len(pts) > 0
    import laspy
    with laspy.open(targets["laz"]) as f:
        h = f.header
        assert h.system_identifier.strip("\0").strip() == "VLP_LIDAR home"
        info = json.loads(h.vlrs[0].record_data)
        assert info["project"] == "home" and info["scan_name"] == "0007_home_a"
