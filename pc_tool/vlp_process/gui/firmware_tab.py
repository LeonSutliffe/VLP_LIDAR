"""Firmware tab: pull the latest code, build + flash the ESP32-P4 head over
USB with the installed ESP-IDF (or send the build over WiFi), and watch its
serial log."""

from __future__ import annotations

import glob
import os
import sys

from PySide6.QtCore import QObject, QProcess, QThread, QTimer, Signal

from .. import ota
from PySide6.QtGui import QFont, QTextCursor
from PySide6.QtWidgets import (QComboBox, QFileDialog, QGridLayout, QHBoxLayout, QLabel, QLineEdit,
                               QMessageBox, QPlainTextEdit, QPushButton, QVBoxLayout, QWidget)

# USB vendor ids that are likely the P4 board: Espressif native USB, WCH
# (CH340/CH343) and Silicon Labs (CP210x) USB-serial chips.
LIKELY_VIDS = {0x303A: "Espressif", 0x1A86: "WCH", 0x10C4: "CP210x"}


def detect_repo() -> str:
    """The checkout this app runs from (pc_tool/vlp_process/gui -> repo root)."""
    here = os.path.abspath(__file__)
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(here))))
    return root if os.path.isdir(os.path.join(root, ".git")) else ""


def detect_idf_profile() -> str:
    """ESP-IDF's PowerShell profile from the EIM installer (newest version)."""
    hits = sorted(glob.glob(r"C:\Espressif\tools\Microsoft.v*.PowerShell_profile.ps1"))
    if hits:
        return hits[-1]
    for p in (os.path.expanduser("~/esp/esp-idf/export.sh"),):
        if os.path.isfile(p):
            return p
    return ""


def list_ports() -> list[tuple[str, str, bool]]:
    """(device, description, looks like the P4)."""
    try:
        from serial.tools import list_ports as lp
    except ImportError:
        return []
    out = []
    for p in lp.comports():
        likely = p.vid in LIKELY_VIDS if p.vid is not None else False
        desc = p.description or ""
        if likely:
            desc += f"  [{LIKELY_VIDS[p.vid]}]"
        out.append((p.device, desc, likely))
    out.sort(key=lambda t: (not t[2], t[0]))
    return out


class _Monitor(QObject):
    line = Signal(str)
    stopped = Signal(str)

    def __init__(self):
        super().__init__()
        self._run = False

    def run(self, port: str, baud: int):
        try:
            import serial
            s = serial.Serial(port, baud, timeout=0.2)
        except Exception as e:  # noqa: BLE001
            self.stopped.emit(f"monitor: could not open {port}: {e}")
            return
        self._run = True
        buf = b""
        try:
            while self._run:
                data = s.read(4096)
                if not data:
                    continue
                buf += data
                while b"\n" in buf:
                    ln, buf = buf.split(b"\n", 1)
                    self.line.emit(ln.decode("utf-8", "replace").rstrip("\r"))
        except Exception as e:  # noqa: BLE001
            self.stopped.emit(f"monitor: {e}")
            return
        finally:
            s.close()
        self.stopped.emit("monitor stopped")

    def stop(self):
        self._run = False


class _WifiUpdate(QThread):
    """Uploads a .bin to the scanner, then waits for it to come back."""
    line = Signal(str)
    finished_ok = Signal(bool)

    def __init__(self, addr: str, path: str, parent=None):
        super().__init__(parent)
        self.addr, self.path = addr, path

    def run(self):
        before = ota.status(self.addr)
        if before is None:
            self.line.emit(f"Scanner not answering at {self.addr}. Join its WiFi (or check the address) and try again.")
            self.finished_ok.emit(False)
            return
        if before.get("update_blocked"):
            self.line.emit(f"Scanner says: {before['update_blocked']}")
            self.finished_ok.emit(False)
            return
        self.line.emit(f"Scanner is running {before.get('build', '?')}. Sending {self.path} ...")
        last = [-1]

        def prog(sent, total):
            pct = sent * 100 // total
            if pct // 10 != last[0]:
                last[0] = pct // 10
                self.line.emit(f"  {pct}% ({sent // 1024} of {total // 1024} KB)")

        ok, msg = ota.upload(self.addr, self.path, prog)
        self.line.emit(("Scanner: " if ok else "Failed: ") + msg)
        if not ok:
            self.finished_ok.emit(False)
            return
        self.line.emit("Waiting for the scanner to restart (up to 90 s)...")
        after = ota.wait_back(self.addr)
        if after is None:
            self.line.emit("It has not come back yet. Check the button light; the PC may need to rejoin its WiFi.")
            self.finished_ok.emit(False)
            return
        if after.get("build") != before.get("build"):
            self.line.emit(f"Done: the scanner now runs {after.get('build')}.")
            self.finished_ok.emit(True)
        else:
            self.line.emit(after.get("update_note") or f"The scanner is still on {after.get('build')}.")
            self.finished_ok.emit(False)


class FirmwareTab(QWidget):
    _start_monitor = Signal(str, int)
    restart_requested = Signal()

    def __init__(self, settings, parent=None):
        super().__init__(parent)
        self.settings = settings
        self.proc: QProcess | None = None
        self._steps: list = []
        self._head_before = ""

        lay = QVBoxLayout(self)
        g = QGridLayout()
        self.repo = QLineEdit(settings.get("repo_dir") or detect_repo())
        self.profile = QLineEdit(settings.get("idf_profile") or detect_idf_profile())
        g.addWidget(QLabel("VLP_LIDAR checkout"), 0, 0)
        g.addWidget(self.repo, 0, 1)
        b = QPushButton("Browse...")
        b.clicked.connect(lambda: self._browse_dir(self.repo, "repo_dir"))
        g.addWidget(b, 0, 2)
        g.addWidget(QLabel("ESP-IDF environment"), 1, 0)
        g.addWidget(self.profile, 1, 1)
        b = QPushButton("Browse...")
        b.clicked.connect(self._browse_profile)
        g.addWidget(b, 1, 2)
        self.repo.editingFinished.connect(lambda: settings.set("repo_dir", self.repo.text().strip()))
        self.profile.editingFinished.connect(lambda: settings.set("idf_profile", self.profile.text().strip()))
        g.addWidget(QLabel("Head USB port"), 2, 0)
        pr = QHBoxLayout()
        self.port = QComboBox()
        self.port.setMinimumWidth(320)
        pr.addWidget(self.port)
        b = QPushButton("Refresh")
        b.clicked.connect(self.refresh_ports)
        pr.addWidget(b)
        pr.addStretch(1)
        g.addLayout(pr, 2, 1, 1, 2)
        g.addWidget(QLabel("Scanner WiFi address"), 3, 0)
        self.addr = QLineEdit(settings.get("scanner_addr") or ota.DEFAULT_ADDR)
        self.addr.setToolTip("192.168.4.1 on the scanner's own hotspot, or its home WiFi address")
        self.addr.editingFinished.connect(lambda: settings.set("scanner_addr", self.addr.text().strip()))
        g.addWidget(self.addr, 3, 1)
        lay.addLayout(g)

        self.status = QLabel("")
        lay.addWidget(self.status)

        row = QHBoxLayout()
        self.b_pull = QPushButton("Pull latest")
        self.b_pull.clicked.connect(self.pull)
        self.b_build = QPushButton("Build only")
        self.b_build.clicked.connect(lambda: self.build(flash=False))
        self.b_flash = QPushButton("Build + flash")
        self.b_flash.setStyleSheet("font-weight: bold")
        self.b_flash.clicked.connect(lambda: self.build(flash=True))
        self.b_wifi = QPushButton("Build + update over WiFi")
        self.b_wifi.setToolTip("No USB cable: builds, then sends build/vlp_head.bin to the scanner over WiFi")
        self.b_wifi.clicked.connect(lambda: self.build(flash=False, wifi=True))
        self.b_bin = QPushButton("Send .bin over WiFi...")
        self.b_bin.clicked.connect(self.send_bin)
        self._wifi: _WifiUpdate | None = None
        self.b_mon = QPushButton("Monitor")
        self.b_mon.setCheckable(True)
        self.b_mon.toggled.connect(self.toggle_monitor)
        self.b_stop = QPushButton("Stop")
        self.b_stop.clicked.connect(self.stop)
        b_clear = QPushButton("Clear log")
        for w in (self.b_pull, self.b_build, self.b_flash, self.b_wifi, self.b_bin, self.b_mon, self.b_stop, b_clear):
            row.addWidget(w)
        row.addStretch(1)
        lay.addLayout(row)

        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(20000)
        self.log.setFont(QFont("Consolas", 9))
        b_clear.clicked.connect(self.log.clear)
        lay.addWidget(self.log, 1)

        self._mon_thread = QThread(self)
        self._mon = _Monitor()
        self._mon.moveToThread(self._mon_thread)
        self._start_monitor.connect(self._mon.run)
        self._mon.line.connect(self._append)
        self._mon.stopped.connect(self._mon_stopped)
        self._mon_thread.start()

        self.refresh_ports()
        self._update_status()

    # ---------------------------------------------------------- small helpers
    def _append(self, text: str):
        self.log.appendPlainText(text)
        self.log.moveCursor(QTextCursor.End)

    def _browse_dir(self, edit, key):
        d = QFileDialog.getExistingDirectory(self, "Folder", edit.text())
        if d:
            edit.setText(d)
            self.settings.set(key, d)
            self._update_status()

    def _browse_profile(self):
        f, _ = QFileDialog.getOpenFileName(self, "ESP-IDF PowerShell profile or export script",
                                           os.path.dirname(self.profile.text()) or r"C:\Espressif\tools",
                                           "Scripts (*.ps1 *.sh *.bat)")
        if f:
            self.profile.setText(f)
            self.settings.set("idf_profile", f)

    def refresh_ports(self):
        cur = self.port.currentData() or self.settings.get("port")
        self.port.clear()
        for dev, desc, _likely in list_ports():
            self.port.addItem(f"{dev}  {desc}", dev)
        if self.port.count() == 0:
            self.port.addItem("(no serial ports found)", "")
        i = self.port.findData(cur)
        if i >= 0:
            self.port.setCurrentIndex(i)

    def _busy(self, on: bool):
        for w in (self.b_pull, self.b_build, self.b_flash, self.b_wifi, self.b_bin):
            w.setEnabled(not on)

    def _update_status(self):
        repo = self.repo.text().strip()
        if not repo or not os.path.isdir(os.path.join(repo, ".git")):
            self.status.setText("Set the VLP_LIDAR checkout folder (the one with .git in it).")
            return
        p = QProcess(self)
        p.start("git", ["-C", repo, "log", "-1", "--format=%h  %cd  %s", "--date=format:%Y-%m-%d %H:%M"])
        p.waitForFinished(5000)
        out = bytes(p.readAllStandardOutput()).decode(errors="replace").strip()
        self.status.setText(f"Checkout is at: {out}" if out else "git not found on PATH (install Git for Windows).")

    # ---------------------------------------------------------- process runner
    def _run_steps(self, steps):
        """steps: list of (program, args, cwd, on_done(ok, output) or None)."""
        self._steps = list(steps)
        self._busy(True)
        self._run_next()

    def _run_next(self, *_):
        if not self._steps:
            self.proc = None
            self._busy(False)
            self._update_status()
            return
        prog, args, cwd, cb = self._steps.pop(0)
        self._cur_cb = cb
        self._cur_out = []
        self.proc = QProcess(self)
        if cwd:
            self.proc.setWorkingDirectory(cwd)
        self.proc.setProcessChannelMode(QProcess.MergedChannels)
        self.proc.readyReadStandardOutput.connect(self._read)
        self.proc.finished.connect(self._done)
        self.proc.errorOccurred.connect(self._error)
        self._append(f"> {prog} {' '.join(args)}")
        self.proc.start(prog, args)

    def _read(self):
        text = bytes(self.proc.readAllStandardOutput()).decode("utf-8", "replace")
        self._cur_out.append(text)
        for ln in text.replace("\r\n", "\n").split("\n"):
            if ln.strip():
                self._append(ln)

    def _error(self, err):
        if err == QProcess.FailedToStart:
            self._append(f"could not start {self.proc.program()} (is it installed and on PATH?)")
            self._steps = []
            self.proc = None
            self._busy(False)

    def _done(self, code, _status):
        ok = code == 0
        cb = self._cur_cb
        out = "".join(self._cur_out)
        self._append(f"(exit code {code})\n")
        if cb:
            if cb(ok, out) is False:
                self._steps = []
        elif not ok:
            self._steps = []
        self._run_next()

    def stop(self):
        self._steps = []
        if self.proc is not None:
            self.proc.kill()
            self._append("stopped")

    # ---------------------------------------------------------- pull
    def pull(self):
        repo = self.repo.text().strip()
        if not os.path.isdir(os.path.join(repo, ".git")):
            QMessageBox.warning(self, "Pull", "Set the VLP_LIDAR checkout folder first.")
            return

        def after_status(ok, out):
            if not ok:
                return False
            changed = [ln for ln in out.splitlines() if ln.strip()]
            if changed:
                self._append("Not pulling: these files have local edits (commit, stash or undo them first):")
                for ln in changed:
                    self._append("   " + ln)
                return False
            return True

        def after_head(ok, out):
            self._head_before = out.strip().splitlines()[-1] if ok and out.strip() else ""
            return ok

        def after_pull(ok, out):
            if ok and self._head_before:
                p = QProcess(self)
                p.start("git", ["-C", repo, "diff", "--name-only", self._head_before, "HEAD", "--", "pc_tool"])
                p.waitForFinished(5000)
                if bytes(p.readAllStandardOutput()).strip():
                    if QMessageBox.question(self, "Pull", "The PC app itself was updated. Restart it now?") \
                            == QMessageBox.Yes:
                        self.restart_requested.emit()
            return ok

        self._run_steps([
            ("git", ["-C", repo, "status", "--porcelain", "--untracked-files=no"], None, after_status),
            ("git", ["-C", repo, "rev-parse", "HEAD"], None, after_head),
            ("git", ["-C", repo, "pull", "--ff-only"], None, after_pull),
        ])

    # ---------------------------------------------------------- build / flash
    def build(self, flash: bool, wifi: bool = False):
        repo = self.repo.text().strip()
        proj = os.path.join(repo, "firmware", "vlp_head")
        if not os.path.isfile(os.path.join(proj, "CMakeLists.txt")):
            QMessageBox.warning(self, "Build", f"No firmware project at {proj}.")
            return
        port = self.port.currentData() or ""
        if flash and not port:
            QMessageBox.warning(self, "Flash", "Pick the head's USB port (plug it in, then Refresh).")
            return
        if port:
            self.settings.set("port", port)
        if self.b_mon.isChecked():
            self.b_mon.setChecked(False)   # free the port before flashing
        prof = self.profile.text().strip()
        idf_args = ["-C", proj] + (["-p", port] if flash else []) + (["build", "flash"] if flash else ["build"])
        if prof.lower().endswith(".ps1"):
            cmd = f". '{prof}'; idf.py " + " ".join(f"'{a}'" for a in idf_args) + "; exit $LASTEXITCODE"
            step = ("powershell", ["-NoProfile", "-ExecutionPolicy", "Bypass", "-Command", cmd], proj, None)
        elif prof.lower().endswith(".sh"):
            cmd = f". '{prof}' >/dev/null && idf.py " + " ".join(f"'{a}'" for a in idf_args)
            step = ("bash", ["-c", cmd], proj, None)
        elif prof.lower().endswith(".bat"):
            step = ("cmd", ["/c", f'call "{prof}" && idf.py ' + " ".join(idf_args)], proj, None)
        else:
            step = ("idf.py", idf_args, proj, None)   # already on PATH
        self._append("Building" + (" and flashing" if flash else "") + " (first build takes a few minutes)...")
        if wifi:
            binp = os.path.join(proj, "build", "vlp_head.bin")

            def after_build(ok, _out):
                if ok:   # once this build step has finished tidying up
                    QTimer.singleShot(0, lambda: self.wifi_update(binp))
                return ok
            step = step[:3] + (after_build,)
        self._run_steps([step])

    # ---------------------------------------------------------- WiFi update
    def send_bin(self):
        start = os.path.join(self.repo.text().strip(), "firmware", "vlp_head", "build")
        f, _ = QFileDialog.getOpenFileName(self, "Firmware to send", start, "Firmware (*.bin)")
        if f:
            self.wifi_update(f)

    def wifi_update(self, path: str):
        why = ota.check_file(path)
        if why:
            self._append(why)
            return
        addr = self.addr.text().strip() or ota.DEFAULT_ADDR
        self.settings.set("scanner_addr", addr)
        if QMessageBox.question(self, "Update over WiFi",
                                f"Send {os.path.basename(path)} to the scanner at {addr} and restart it?\n\n"
                                "Settings are kept. If the new firmware fails to start, the scanner goes "
                                "back to the old one by itself.") != QMessageBox.Yes:
            return
        self._wifi = _WifiUpdate(addr, path, self)
        self._wifi.line.connect(self._append)
        self._wifi.finished.connect(lambda: self._busy(self.proc is not None))
        self._busy(True)
        self._wifi.start()

    # ---------------------------------------------------------- monitor
    def toggle_monitor(self, on: bool):
        if on:
            port = self.port.currentData() or ""
            if not port or self.proc is not None:
                self.b_mon.setChecked(False)
                if not port:
                    QMessageBox.warning(self, "Monitor", "Pick the head's USB port first.")
                return
            self._append(f"--- monitor {port} @ {self.settings.get('baud')} ---")
            self._start_monitor.emit(port, int(self.settings.get("baud")))
        else:
            self._mon.stop()

    def _mon_stopped(self, text):
        self._append(f"--- {text} ---")
        if self.b_mon.isChecked():
            self.b_mon.blockSignals(True)
            self.b_mon.setChecked(False)
            self.b_mon.blockSignals(False)

    def shutdown(self):
        self._mon.stop()
        if self._wifi is not None:
            self._wifi.wait(5000)
        if self.proc is not None:
            self.proc.kill()
        self._mon_thread.quit()
        self._mon_thread.wait(2000)
