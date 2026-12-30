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


def test_window_converts_queue(tmp_path):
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
    w.close()
    s.q.clear()
