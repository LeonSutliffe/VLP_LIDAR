"""Bump check: a still scan passes, a knocked tripod is caught and measured."""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from vlp_process import bumpcheck, convert, pipeline, sim  # noqa: E402

# 20 RPM for 7 s = 2.5 turns: enough for a first and a last full turn, quick to make.
FAST = dict(rpm=20.0, duration_s=7.0)


def _check(path, mount):
    proc = pipeline.Processing(pipeline.load(path), mount)
    bc = bumpcheck.BumpCheck(proc)
    for res in proc.chunks():
        bc.add(res)
    return bc.result()


@pytest.fixture(scope="module")
def scans(tmp_path_factory):
    d = tmp_path_factory.mktemp("bump")
    out = {}
    for name, bump in [("still", None),
                       ("knocked", {"at_s": 4.0, "shift_m": [0.015, -0.005, 0.0], "tilt_deg": 0.2}),
                       ("twisted", {"at_s": 4.0, "twist_deg": 0.3})]:
        p = d / name / "scan.pcap"
        p.parent.mkdir()
        out[name] = (str(p), sim.generate(str(p), bump=bump, **FAST)["mount"])
    return out


def test_still_scan_passes(scans):
    r = _check(*scans["still"])
    assert r["checked"] and not r["moved"], r
    assert r["shift_mm"] < 3.0 and r["rotation_deg"] < 0.03, r


def test_knock_is_caught_and_measured(scans):
    r = _check(*scans["knocked"])
    assert r["checked"] and r["moved"], r
    assert np.allclose(r["shift_xyz_mm"], [15.0, -5.0, 0.0], atol=2.0), r
    assert abs(r["tilt_deg"] - 0.2) < 0.03, r
    assert "TRIPOD MOVED" in bumpcheck.summary(r)


def test_twist_on_the_spot_is_caught(scans):
    r = _check(*scans["twisted"])
    assert r["moved"], r
    assert abs(abs(r["twist_deg"]) - 0.3) < 0.03 and r["tilt_deg"] < 0.03, r


def test_short_scan_is_skipped(tmp_path):
    p = str(tmp_path / "scan.pcap")
    truth = sim.generate(p, duration_s=1.0)
    r = _check(p, truth["mount"])
    assert not r["checked"] and not r["moved"]
    assert "too short" in bumpcheck.summary(r)


def test_convert_report_carries_the_warning(scans, tmp_path):
    p, mount = scans["knocked"]
    rep = convert.convert(p, {"pcd": str(tmp_path / "k.pcd")}, app_mount=mount)
    assert rep["stats"]["bump_check"]["moved"]
    assert "TRIPOD MOVED" in rep["bump_warning"] and "TRIPOD MOVED" in rep["warning"]
    assert "footer" not in rep["warning"]


def test_gui_tooltip_text(scans):
    pytest.importorskip("PySide6.QtWidgets")
    from vlp_process.gui.convert_tab import _bump_tooltip
    t = _bump_tooltip(_check(*scans["knocked"]))
    assert "moved x +15" in t and "doubled walls" in t
