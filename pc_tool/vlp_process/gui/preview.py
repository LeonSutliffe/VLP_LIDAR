"""Low-res 3D preview pane (pyqtgraph OpenGL), with a fallback if OpenGL
isn't available, and a 'try a bottom-cut window' helper for measuring it."""

from __future__ import annotations

import os

import numpy as np
from PySide6.QtCore import QObject, QThread, Signal
from PySide6.QtWidgets import (QCheckBox, QDoubleSpinBox, QHBoxLayout, QLabel, QPlainTextEdit,
                               QVBoxLayout, QWidget)

from .. import filters


def intensity_colours(intensity: np.ndarray) -> np.ndarray:
    """0-255 reflectivity -> RGBA, dark blue -> cyan -> yellow -> white."""
    t = np.clip(intensity / 120.0, 0, 1).astype(np.float32)   # most surfaces sit below ~120
    stops = np.array([[0.05, 0.05, 0.35], [0.0, 0.65, 0.85], [0.95, 0.9, 0.2], [1.0, 1.0, 1.0]], dtype=np.float32)
    x = t * (len(stops) - 1)
    i = np.minimum(x.astype(int), len(stops) - 2)
    f = (x - i)[:, None]
    rgb = stops[i] * (1 - f) + stops[i + 1] * f
    return np.column_stack([rgb, np.ones(len(t), dtype=np.float32)])


class _Loader(QObject):
    done = Signal(int, object, object, object, object)   # request id, xyz, intensity, azimuth, info
    failed = Signal(int, str)

    def run(self, req: int, pcap: str, app_mount: dict, level: bool = False):
        try:
            from .. import level as levelmod
            from .. import mount as mountmod
            from .. import pipeline
            scan = pipeline.load(pcap)
            m, source = mountmod.resolve(scan.header, os.path.dirname(os.path.abspath(pcap)), app_mount)
            step = max(1, int(np.ceil(scan.n_packets * 300 / 600_000)))
            res = pipeline.process(scan, m, packet_step=step, bottom_cut=None)
            info = dict(res.stats, mount_source=source, header=scan.header, footer=scan.footer)
            if level and not scan.header.get("calibration"):
                lv = levelmod.find_floor(res.xyz)
                if lv["found"]:
                    res.xyz = levelmod.apply(res.xyz, levelmod.rotation_to_up(lv["normal"]))
                info["level"] = lv
            self.done.emit(req, res.xyz.astype(np.float32), res.intensity, res.azimuth_deg, info)
        except Exception as e:  # noqa: BLE001
            self.failed.emit(req, f"{type(e).__name__}: {e}")


class PreviewPane(QWidget):
    _request = Signal(int, str, object, bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        self.title = QLabel("Preview: select a scan")
        self.title.setStyleSheet("font-weight: bold")
        lay.addWidget(self.title)
        self.view = None
        self.scatter = None
        if not os.environ.get("VLP_NO_GL"):
            try:
                import pyqtgraph.opengl as gl
                self.view = gl.GLViewWidget()
                self.view.setBackgroundColor((20, 20, 24))
                self.view.setCameraPosition(distance=12, elevation=25, azimuth=-60)
                self.scatter = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=1.5, pxMode=True)
                self.view.addItem(self.scatter)
                self.view.addItem(gl.GLAxisItem())
                lay.addWidget(self.view, 1)
            except Exception as e:  # noqa: BLE001 - no OpenGL: info only
                self.view = None
                lay.addWidget(QLabel(f"3D view unavailable ({e}); info only."))
        if self.view is None:
            lay.addStretch(1)

        cut = QHBoxLayout()
        self.cut_on = QCheckBox("Show bottom-cut window")
        self.cut_start = QDoubleSpinBox()
        self.cut_end = QDoubleSpinBox()
        for sb in (self.cut_start, self.cut_end):
            sb.setRange(0, 360)
            sb.setDecimals(1)
            sb.setSuffix("°")
            sb.setWrapping(True)
        default = filters.default_bottom_cut() or (160.0, 200.0)
        self.cut_start.setValue(default[0])
        self.cut_end.setValue(default[1])
        cut.addWidget(self.cut_on)
        cut.addWidget(QLabel("puck azimuth"))
        cut.addWidget(self.cut_start)
        cut.addWidget(QLabel("to"))
        cut.addWidget(self.cut_end)
        cut.addStretch(1)
        lay.addLayout(cut)
        hint = QLabel("Red = points the cut would remove. Find the values that cover only the base and "
                      "tripod, then they get hard-coded." if filters.default_bottom_cut() is None else
                      f"Hard-coded cut: {filters.default_bottom_cut()[0]}° to {filters.default_bottom_cut()[1]}°.")
        hint.setWordWrap(True)
        hint.setStyleSheet("color: gray")
        lay.addWidget(hint)
        for w in (self.cut_on, self.cut_start, self.cut_end):
            (w.toggled if w is self.cut_on else w.valueChanged).connect(self._recolour)

        self.info = QPlainTextEdit()
        self.info.setReadOnly(True)
        self.info.setMaximumHeight(170)
        lay.addWidget(self.info)

        self._req = 0
        self._data = None
        self._thread = QThread(self)
        self._loader = _Loader()
        self._loader.moveToThread(self._thread)
        self._request.connect(self._loader.run)
        self._loader.done.connect(self._on_done)
        self._loader.failed.connect(self._on_failed)
        self._thread.start()

    def shutdown(self):
        self._thread.quit()
        self._thread.wait(3000)

    def show_scan(self, pcap: str, app_mount: dict, level: bool = False):
        self._req += 1
        self.title.setText(f"Preview: loading {pcap} ...")
        self._request.emit(self._req, pcap, app_mount, bool(level))

    def _on_failed(self, req, err):
        if req == self._req:
            self.title.setText("Preview failed")
            self.info.setPlainText(err)

    def _on_done(self, req, xyz, intensity, azimuth, info):
        if req != self._req:
            return
        self._data = (xyz, intensity, azimuth)
        h = info.get("header") or {}
        foot = info.get("footer") or {}
        self.title.setText(f"Preview: {h.get('project', '?')} / {h.get('scan_name', '?')}  "
                           f"({len(xyz):,} of the scan's points)")
        lines = [
            f"Kind: {'CALIBRATION scan' if h.get('calibration') else 'scan'}",
            f"RPM {h.get('rpm', '?')}, duration {h.get('duration_s', '?')} s, turned {info['head_turned_deg']}° "
            f"({info['turns']} turns) in {info['duration_s']} s",
            f"Return mode: {info['return_mode']}, packets: {info['packets']:,}",
            f"Clock fit: residual {info['clock_fit_residual_us']} µs, drift {info['clock_drift_ppm']} ppm",
            f"Mount: roll {info['mount']['mount_roll_deg']:.2f}°, pitch {info['mount']['mount_pitch_deg']:.2f}°, "
            f"yaw {info['mount']['mount_yaw_deg']:.2f}° "
            f"from {info['mount_source']}",
            f"Head check: {foot.get('result', 'no footer (power lost mid-scan?)')}"
            + (f" ({'; '.join(map(str, foot.get('reasons', [])))})" if foot.get("reasons") else ""),
            f"Firmware: {h.get('firmware', '?')}",
        ]
        if "level" in info:
            from ..convert import level_summary
            lines.insert(5, "Auto-level: " + level_summary(info["level"]))
        self.info.setPlainText("\n".join(lines))
        self._recolour()

    def _recolour(self):
        if self._data is None or self.scatter is None:
            return
        xyz, intensity, azimuth = self._data
        col = intensity_colours(intensity)
        if self.cut_on.isChecked() and azimuth is not None:
            m = filters.in_window(azimuth, self.cut_start.value(), self.cut_end.value())
            col[m] = (1.0, 0.1, 0.1, 1.0)
        self.scatter.setData(pos=xyz, color=col)

