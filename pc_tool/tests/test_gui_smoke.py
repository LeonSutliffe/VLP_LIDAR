"""The window opens, takes scans into the queue and converts them (offscreen)."""

import os
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["VLP_NO_GL"] = "1"   # no OpenGL on CI machines

QtWidgets = pytest.importorskip("PySide6.QtWidgets")

from vlp_process import sim  # noqa: E402


def test_window_converts_queue(tmp_path, monkeypatch):
    monkeypatch.setenv("APPDATA", str(tmp_path / "appdata"))
    from vlp_process.gui.app import MainWindow
    from vlp_process.gui.settings import Settings

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    d = tmp_path / "sd" / "home" / "s1"
    d.mkdir(parents=True)
    sim.generate(str(d / "scan.pcap"), duration_s=1.0, header_extra={"project": "home", "scan_name": "s1",
                                                                      "note": "kitchen, door open"})
    s = Settings("VLP_TEST", "vlp_process_pytest")
    s.q.clear()
    s.set("out_dir", str(tmp_path / "out"))
    s.set("formats", "pcd,laz")
    w = MainWindow(s)
    asked = []
    w.convert.ask_move = lambda todo, root: asked.append(len(todo)) or False
    w.convert.add_paths([str(tmp_path / "sd")])
    assert w.convert.table.rowCount() == 1
    from vlp_process.gui.convert_tab import C_NOTE, C_STATUS
    assert w.convert.table.item(0, C_NOTE).text() == "kitchen, door open"
    w.convert.start_or_cancel()
    end = time.time() + 120
    while time.time() < end and (w.convert.proc is not None or w.convert.items[0]["state"] == "waiting"):
        app.processEvents()
        time.sleep(0.02)
    assert w.convert.items[0]["state"] == "done", w.convert.table.item(0, C_STATUS).text()
    assert sorted(os.listdir(tmp_path / "out")) == ["home_s1.laz", "home_s1.pcd"]
    assert asked == [1]                     # offered to move the raw scan; said no
    assert os.path.isfile(d / "scan.pcap")
    w.close()
    s.q.clear()


def _run(app, tab, end_s=120):
    end = time.time() + end_s
    while time.time() < end and (tab.proc is not None or any(i["state"] in ("waiting", "running") for i in tab.items)):
        app.processEvents()
        time.sleep(0.02)


def test_converted_before_and_raw_move(tmp_path, monkeypatch):
    """Second convert of the same project + scan asks first; raws move into
    <output>/raw files/<project>/<scan>/ after converting."""
    monkeypatch.setenv("APPDATA", str(tmp_path / "appdata"))
    from vlp_process.gui.app import MainWindow
    from vlp_process.gui.convert_tab import C_STATUS
    from vlp_process.gui.settings import Settings

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    d = tmp_path / "sd" / "home" / "0007_home_kitchen"
    d.mkdir(parents=True)
    sim.generate(str(d / "scan.pcap"), duration_s=1.0, header_extra={"project": "home", "scan_name": "0007_home_kitchen"})
    out = tmp_path / "out"
    s = Settings("VLP_TEST", "vlp_process_pytest2")
    s.q.clear()
    s.set("out_dir", str(out))
    s.set("formats", "pcd")
    w = MainWindow(s)
    tab = w.convert
    tab.ask_move = lambda todo, root: False
    tab.add_paths([str(tmp_path / "sd")])
    tab.start_or_cancel()
    _run(app, tab)
    assert tab.items[0]["state"] == "done", tab.table.item(0, C_STATUS).text()
    assert sorted(os.listdir(out)) == ["0007_home_kitchen.pcd"]    # project already in the name: not doubled
    assert tab.history.find("home", "0007_home_kitchen")["times"] == 1

    # Again: the queue row says so, and Convert asks. Skip -> nothing runs.
    tab.clear_finished()
    tab.add_paths([str(d)])
    assert "converted before" in tab.table.item(0, C_STATUS).text()
    asked = []
    tab.ask_again = lambda lines: asked.append(lines) or "skip"
    tab.start_or_cancel()
    assert len(asked) == 1 and "0007_home_kitchen" in asked[0][0]
    assert tab.items[0]["state"] == "skipped" and tab.proc is None

    # Convert again, then say yes to moving the raw scan.
    tab.items[0]["state"] = "waiting"
    tab.ask_again = lambda lines: "again"
    moves = []
    tab.ask_move = lambda todo, root: moves.append(root) or True
    real_move = tab.move_raws
    tab.move_raws = lambda todo, o, wait=False: real_move(todo, o, wait=True)
    tab.exists_policy = None
    monkeypatch.setattr("vlp_process.gui.convert_tab.ExistsDialog.exec", lambda self: self._pick("overwrite"))
    tab.start_or_cancel()
    _run(app, tab)
    assert tab.items[0]["state"] == "done"
    assert moves == [str(out / "raw files")]
    new = out / "raw files" / "home" / "0007_home_kitchen"
    assert (new / "scan.pcap").is_file()
    assert not d.exists() and not (tmp_path / "sd" / "home").exists()   # emptied project folder goes too
    assert tab.items[0]["pcap"] == str(new / "scan.pcap")
    e = tab.history.find("home", "0007_home_kitchen")
    assert e["times"] == 2 and e["raw"] == str(new)
    w.close()
    s.q.clear()
