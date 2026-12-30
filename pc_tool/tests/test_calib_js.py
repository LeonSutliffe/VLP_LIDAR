"""The phone's calibration solver (firmware/vlp_head/main/calib.js) against
the PC solver, on the same simulated calibration scan.

The scan goes through the firmware's own download code
(main/calstream.h, built here with gcc) so the whole phone path is covered:
pcap on the SD card -> thinned download -> JavaScript solver. Needs gcc and
Node.js; skipped without them.
"""

import json
import os
import shutil
import subprocess
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from vlp_process import calib, filters, mount, pipeline, sim, transform  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.normpath(os.path.join(HERE, "..", "..", "firmware", "vlp_head"))
CALIB_JS = os.path.join(FW, "main", "calib.js")

TRUE = {"mount_x": 0.03, "mount_y": 0.0, "mount_z": 0.12,
        "mount_roll_deg": 92.0, "mount_pitch_deg": 118.0, "mount_yaw_deg": 0.0}
ROUGH = dict(TRUE, mount_roll_deg=90.0, mount_pitch_deg=135.0)

RUN_JS = r"""
const fs = require('fs');
const c = require(process.argv[1]);
const b = fs.readFileSync(process.argv[2]);
const ab = b.buffer.slice(b.byteOffset, b.byteOffset + b.length);
const cmd = process.argv[3];
if (cmd === 'consts') {
  console.log(JSON.stringify({KEYS: c.KEYS, DEFAULT_MOUNT: c.DEFAULT_MOUNT, OPTICAL_OFFSET_M: c.OPTICAL_OFFSET_M,
                              BOTTOM_CUT_START_DEG: c.BOTTOM_CUT_START_DEG, BOTTOM_CUT_END_DEG: c.BOTTOM_CUT_END_DEG}));
} else if (cmd === 'parse') {
  const st = c.parseStream(ab);
  console.log(JSON.stringify({packets: st.offsets.length, end: st.end, header: st.header}));
} else {
  console.log(JSON.stringify(c.solve(ab, {})));
}
"""

needs_tools = pytest.mark.skipif(not (shutil.which("gcc") and shutil.which("node")), reason="needs gcc and node")


@pytest.fixture(scope="module")
def dump_tool(tmp_path_factory):
    out = str(tmp_path_factory.mktemp("bin") / "calstream_dump")
    subprocess.run(["gcc", "-O2", "-Wall", "-Werror", "-I", os.path.join(FW, "main"),
                    os.path.join(FW, "test_host", "calstream_dump.c"), "-o", out], check=True)
    return out


def _stream(tool, pcap, out, step):
    subprocess.run([tool, pcap, out, str(step)], check=True)
    return out


def _js(path, cmd="solve"):
    r = subprocess.run(["node", "-e", RUN_JS, CALIB_JS, path, cmd], check=True, capture_output=True, text=True)
    return json.loads(r.stdout)


@needs_tools
def test_phone_solver_matches_pc_solver(tmp_path, dump_tool):
    p = str(tmp_path / "scan.pcap")
    sim.generate(p, rpm=6.0, duration_s=10.0, mount=TRUE,
                 header_extra={"calibration": True, "mount": dict(ROUGH, calibrated_at="2026-12-01T10:00:00")})
    pc = calib.solve(pipeline.load(p), ROUGH)
    assert pc["success"], pc
    # ~7500 packets in this short scan; the head picks the step for ~1200.
    js = _js(_stream(dump_tool, p, str(tmp_path / "cal.bin"), 7))
    assert js["success"], js
    assert not js["start_from_default"]
    assert js["start_roll_deg"] == 90.0 and js["start_pitch_deg"] == 135.0
    assert abs(js["mount_roll_deg"] - TRUE["mount_roll_deg"]) < 0.1, js
    assert abs(js["mount_pitch_deg"] - TRUE["mount_pitch_deg"]) < 0.1, js
    assert abs(js["mount_roll_deg"] - pc["mount_roll_deg"]) < 0.1
    assert abs(js["mount_pitch_deg"] - pc["mount_pitch_deg"]) < 0.1
    assert js["plane_rms_after_mm"] < 5 and js["plane_rms_before_mm"] > 50
    assert not js["at_search_edge"]
    assert js["download"]["dropped"] == 0 and js["download"]["kept"] == js["packets"] > 900


@needs_tools
def test_phone_solver_dual_return_without_earlier_calibration(tmp_path, dump_tool):
    """First calibration ever: no mount in the header, so the phone tries the
    45-degree pitch choices before the search (the PC app's drop-down)."""
    p = str(tmp_path / "scan.pcap")
    sim.generate(p, rpm=6.0, duration_s=10.0, dual=True, mount=TRUE, header_extra={"calibration": True})
    js = _js(_stream(dump_tool, p, str(tmp_path / "cal.bin"), 14))
    assert js["success"], js
    assert js["start_from_default"] and js["pitch_guess_deg"] == 135
    assert abs(js["mount_roll_deg"] - TRUE["mount_roll_deg"]) < 0.2, js
    assert abs(js["mount_pitch_deg"] - TRUE["mount_pitch_deg"]) < 0.2, js


@needs_tools
def test_cut_short_download_still_parses(tmp_path, dump_tool):
    p = str(tmp_path / "scan.pcap")
    sim.generate(p, rpm=6.0, duration_s=3.0, mount=TRUE, header_extra={"calibration": True})
    full = _stream(dump_tool, p, str(tmp_path / "cal.bin"), 5)
    whole = _js(full, "parse")
    assert whole["end"]["kept"] == whole["packets"] and whole["header"]["calibration"] is True
    cut = str(tmp_path / "cut.bin")
    with open(full, "rb") as f, open(cut, "wb") as g:
        data = f.read()
        g.write(data[: len(data) // 2 + 17])
    part = _js(cut, "parse")
    assert part["end"] is None and 0 < part["packets"] < whole["packets"]


@needs_tools
def test_phone_constants_match_pc_app(tmp_path):
    # any file will do for the constants call
    f = tmp_path / "x.bin"
    f.write_bytes(b"")
    c = _js(str(f), "consts")
    assert tuple(c["KEYS"]) == mount.KEYS
    assert c["DEFAULT_MOUNT"] == mount.DEFAULT_MOUNT
    assert abs(c["OPTICAL_OFFSET_M"] - transform.OPTICAL_OFFSET_M) < 1e-12
    # the bottom cut must be the same on the phone and the PC
    assert c["BOTTOM_CUT_START_DEG"] == filters.BOTTOM_CUT_START_DEG
    assert c["BOTTOM_CUT_END_DEG"] == filters.BOTTOM_CUT_END_DEG


def _rot_err_deg(m1, m2):
    import numpy as np
    r = lambda m: transform.euler_zyx_matrix(*np.radians([m["mount_roll_deg"], m["mount_pitch_deg"], m["mount_yaw_deg"]]))
    c = (np.trace(r(m1).T @ r(m2)) - 1) / 2
    return float(np.degrees(np.arccos(min(1.0, c))))


def _front_up_tilted():
    """Azimuth 0 straight up (pitch 270, Leon 2026-12-30) with the puck's
    spin axis tipped 2 deg sideways: roll and yaw turn about the same axis
    here, so the old roll/pitch search could not find this tilt at all."""
    import numpy as np
    from vlp_process.calib import _rx, _ry, to_euler_deg
    r = _rx(np.radians(2.0)) @ _ry(np.radians(1.0)) @ transform.euler_zyx_matrix(*np.radians([90.0, 270.0, 0.0]))
    roll, pitch, yaw = to_euler_deg(r, (90.0, 270.0, 0.0))
    return dict(TRUE, mount_roll_deg=roll, mount_pitch_deg=pitch, mount_yaw_deg=yaw)


@needs_tools
def test_phone_solver_front_up_first_calibration(tmp_path, dump_tool):
    truth = _front_up_tilted()
    p = str(tmp_path / "scan.pcap")
    sim.generate(p, rpm=6.0, duration_s=10.0, mount=truth, header_extra={"calibration": True})
    js = _js(_stream(dump_tool, p, str(tmp_path / "cal.bin"), 7))
    assert js["success"], js
    assert js["start_from_default"] and js["pitch_guess_deg"] == 270 and js["pitch_guess_is_default"]
    assert abs(js["mount_pitch_deg"] - truth["mount_pitch_deg"]) < 0.1, js
    assert _rot_err_deg(js, truth) < 0.1, js
    assert not js["at_search_edge"] and js["plane_rms_after_mm"] < 10


def test_pc_solver_front_up(tmp_path):
    truth = _front_up_tilted()
    p = str(tmp_path / "scan.pcap")
    sim.generate(p, rpm=6.0, duration_s=10.0, mount=truth, header_extra={"calibration": True})
    r = calib.solve(pipeline.load(p), dict(TRUE, **{k: mount.DEFAULT_MOUNT[k] for k in
                                                   ("mount_roll_deg", "mount_pitch_deg", "mount_yaw_deg")}))
    assert r["success"], r
    assert _rot_err_deg(r, truth) < 0.1, r
