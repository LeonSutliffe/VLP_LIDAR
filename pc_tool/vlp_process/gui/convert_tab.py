"""Convert tab: Files | Queue | Preview, output bar along the bottom."""

from __future__ import annotations

import json
import os
import sys

from PySide6.QtCore import QDir, QModelIndex, QObject, QProcess, QProcessEnvironment, Qt, QThread, QUrl, Signal
from PySide6.QtGui import QAction, QBrush, QColor, QDesktopServices
from PySide6.QtWidgets import (QAbstractItemView, QCheckBox, QComboBox, QDialog, QDialogButtonBox,
                               QDoubleSpinBox, QFileDialog, QFileSystemModel, QHBoxLayout, QHeaderView,
                               QLabel, QLineEdit, QMenu, QMessageBox, QProgressBar, QProgressDialog, QPushButton,
                               QSplitter, QTableWidget, QTableWidgetItem, QTreeView, QVBoxLayout, QWidget)

from .. import convert, history, rawmove
from .. import mount as mountmod
from .preview import PreviewPane

COLS = ["Scan", "Project", "Note", "Kind", "Turns", "Mount from", "Status", "Output"]
C_SCAN, C_PROJ, C_NOTE, C_KIND, C_TURNS, C_MOUNT, C_STATUS, C_OUT = range(len(COLS))


# ------------------------------------------------------------------ file pane

class ScanAwareFsModel(QFileSystemModel):
    """Folders that hold a scan.pcap are shown bold green with '(scan)' and the
    scan's note, if it has one."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._cache: dict[str, bool] = {}
        self._notes: dict[str, str] = {}

    def note(self, path: str) -> str:
        v = self._notes.get(path)
        if v is None:
            v = convert.scan_note(os.path.join(path, "scan.pcap"))
            self._notes[path] = v
        return v

    def is_scan_dir(self, path: str) -> bool:
        v = self._cache.get(path)
        if v is None:
            v = os.path.isfile(os.path.join(path, "scan.pcap"))
            self._cache[path] = v
        return v

    def data(self, index, role=Qt.DisplayRole):
        if index.column() == 0 and role in (Qt.DisplayRole, Qt.ForegroundRole) and self.isDir(index):
            path = self.filePath(index)
            if path and self.is_scan_dir(path):
                if role == Qt.ForegroundRole:
                    return QBrush(QColor(40, 150, 60))
                note = self.note(path)
                return super().data(index, role) + "   (scan)" + (f"  {note}" if note else "")
        return super().data(index, role)

    def refresh_marks(self):
        self._cache.clear()
        self._notes.clear()


class FilesPane(QWidget):
    add_paths = Signal(list)
    preview_path = Signal(str)

    def __init__(self, settings, parent=None):
        super().__init__(parent)
        self.settings = settings
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(QLabel("<b>Files</b> (SD card or any folder)"))
        self.model = ScanAwareFsModel(self)
        self.model.setRootPath("")
        self.model.setFilter(QDir.AllDirs | QDir.NoDotAndDotDot | QDir.Drives | QDir.Files)
        self.model.setNameFilters(["*.pcap"])
        self.model.setNameFilterDisables(False)
        self.tree = QTreeView()
        self.tree.setModel(self.model)
        for c in (1, 2, 3):
            self.tree.hideColumn(c)
        self.tree.setHeaderHidden(True)
        self.tree.setSelectionMode(QAbstractItemView.ExtendedSelection)
        self.tree.setDragEnabled(True)
        self.tree.doubleClicked.connect(self._double)
        self.tree.selectionModel().currentChanged.connect(self._current)
        lay.addWidget(self.tree, 1)
        row = QHBoxLayout()
        b_add = QPushButton("Add to queue  →")
        b_add.clicked.connect(self._add_selected)
        b_ref = QPushButton("Refresh")
        b_ref.clicked.connect(self.model.refresh_marks)
        row.addWidget(b_add, 1)
        row.addWidget(b_ref)
        lay.addLayout(row)
        start = settings.get("browse_dir")
        if start and os.path.isdir(start):
            idx = self.model.index(start)
            self.tree.setCurrentIndex(idx)
            self.tree.scrollTo(idx)
            self.tree.expand(idx)

    def _selected_paths(self):
        rows = {self.model.filePath(i) for i in self.tree.selectionModel().selectedRows(0)}
        return sorted(p for p in rows if p)

    def _add_selected(self):
        paths = self._selected_paths()
        if paths:
            self.settings.set("browse_dir", paths[0] if os.path.isdir(paths[0]) else os.path.dirname(paths[0]))
            self.add_paths.emit(paths)

    def _double(self, index: QModelIndex):
        p = self.model.filePath(index)
        if p.lower().endswith(".pcap") or self.model.is_scan_dir(p):
            self.add_paths.emit([p])

    def _current(self, cur: QModelIndex, _prev):
        p = self.model.filePath(cur)
        if p.lower().endswith(".pcap"):
            self.preview_path.emit(p)
        elif p and self.model.is_scan_dir(p):
            self.preview_path.emit(os.path.join(p, "scan.pcap"))


# ------------------------------------------------------------------ queue

class QueueTable(QTableWidget):
    dropped = Signal(list)

    def __init__(self, parent=None):
        super().__init__(0, len(COLS), parent)
        self.setHorizontalHeaderLabels(COLS)
        self.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.setSelectionMode(QAbstractItemView.ExtendedSelection)
        self.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.setAcceptDrops(True)
        self.viewport().setAcceptDrops(True)
        self.setDragDropMode(QAbstractItemView.DropOnly)
        h = self.horizontalHeader()
        h.setSectionResizeMode(QHeaderView.ResizeToContents)
        h.setSectionResizeMode(C_STATUS, QHeaderView.Interactive)
        h.setSectionResizeMode(C_NOTE, QHeaderView.Interactive)
        h.setSectionResizeMode(C_OUT, QHeaderView.Stretch)
        self.setColumnWidth(C_STATUS, 360)
        self.setColumnWidth(C_NOTE, 180)   # full note in the tooltip
        self.setWordWrap(False)
        self.verticalHeader().setVisible(False)

    def _paths(self, e):
        md = e.mimeData()
        return [u.toLocalFile() for u in md.urls() if u.isLocalFile()] if md.hasUrls() else []

    def dragEnterEvent(self, e):
        if self._paths(e):
            e.acceptProposedAction()
        else:
            super().dragEnterEvent(e)

    def dragMoveEvent(self, e):
        if self._paths(e):
            e.acceptProposedAction()
        else:
            super().dragMoveEvent(e)

    def dropEvent(self, e):
        paths = self._paths(e)
        if paths:
            e.acceptProposedAction()
            self.dropped.emit(paths)
        else:
            super().dropEvent(e)


class ExistsDialog(QDialog):
    """Output already exists: overwrite / save as _2 / skip, with 'for all'."""

    def __init__(self, paths, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Output already exists")
        self.choice = "skip"
        lay = QVBoxLayout(self)
        lay.addWidget(QLabel("These files already exist:\n\n" + "\n".join(paths)))
        self.all = QCheckBox("Do this for all remaining scans in this run")
        lay.addWidget(self.all)
        bb = QDialogButtonBox()
        for label, key in (("Overwrite", "overwrite"), ("Save as new copy (_2)", "rename"), ("Skip this scan", "skip")):
            b = bb.addButton(label, QDialogButtonBox.AcceptRole)
            b.clicked.connect(lambda _=False, k=key: self._pick(k))
        lay.addWidget(bb)

    def _pick(self, key):
        self.choice = key
        self.accept()


class AgainDialog(QDialog):
    """Some queued scans were converted before: convert again / skip / cancel."""

    def __init__(self, lines, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Converted before")
        self.choice = "cancel"
        lay = QVBoxLayout(self)
        n = len(lines)
        lay.addWidget(QLabel(("This scan has" if n == 1 else f"These {n} scans have") +
                             " already been converted (same project and scan name). Are you sure?\n\n"
                             + "\n".join(lines)))
        bb = QDialogButtonBox()
        for label, key in (("Convert again", "again"), ("Skip " + ("it" if n == 1 else "them"), "skip"),
                           ("Cancel", "cancel")):
            b = bb.addButton(label, QDialogButtonBox.AcceptRole)
            b.clicked.connect(lambda _=False, k=key: self._pick(k))
        lay.addWidget(bb)

    def _pick(self, key):
        self.choice = key
        self.accept()


class _MoveJob(QObject):
    """Moves raw scan folders in a background thread (copy + check can take
    minutes for big scans on an SD card)."""
    progress = Signal(int, float, str)    # item index in the job, fraction, text
    moved = Signal(int, str)              # item index, new scan folder
    failed = Signal(int, str)
    finished = Signal()

    def __init__(self, jobs, out_dir):
        super().__init__()
        self.jobs = jobs                  # [(scan_dir, project)]
        self.out_dir = out_dir
        self.stop = False

    def run(self):
        for i, (scan_dir, project) in enumerate(self.jobs):
            if self.stop:
                break
            try:
                new = rawmove.move_scan(scan_dir, self.out_dir, project,
                                        progress=lambda f, t="", i=i: self.progress.emit(i, f, t))
                self.moved.emit(i, new)
            except Exception as e:  # noqa: BLE001 - shown to the user, original untouched
                self.failed.emit(i, f"{type(e).__name__}: {e}")
        self.finished.emit()


# ------------------------------------------------------------------ the tab

class ConvertTab(QWidget):
    def __init__(self, settings, parent=None):
        super().__init__(parent)
        self.settings = settings
        self.items: list[dict] = []      # one per queue row
        self.proc: QProcess | None = None
        self.running = -1
        self.exists_policy = None        # 'overwrite' | 'rename' | 'skip' once "for all" is ticked
        self._buf = b""
        self.history = history.History(settings.history_path())
        self.run_done: list[dict] = []    # scans converted in the current run (for the raw-file move)
        self._move_thread = None

        outer = QVBoxLayout(self)
        split = QSplitter(Qt.Horizontal)
        self.files = FilesPane(settings)
        self.files.add_paths.connect(self.add_paths)
        self.files.preview_path.connect(self.preview_pcap)
        split.addWidget(self.files)

        mid = QWidget()
        ml = QVBoxLayout(mid)
        ml.setContentsMargins(0, 0, 0, 0)
        ml.addWidget(QLabel("<b>Queue</b> (drop scan folders, .pcap files or whole folders here)"))
        self.table = QueueTable()
        self.table.dropped.connect(self.add_paths)
        self.table.itemSelectionChanged.connect(self._row_selected)
        self.table.setContextMenuPolicy(Qt.CustomContextMenu)
        self.table.customContextMenuRequested.connect(self._menu)
        ml.addWidget(self.table, 1)
        qb = QHBoxLayout()
        for label, fn in (("Remove", self.remove_selected), ("Clear finished", self.clear_finished),
                          ("Reset selected", self.reset_selected)):
            b = QPushButton(label)
            b.clicked.connect(fn)
            qb.addWidget(b)
        qb.addStretch(1)
        ml.addLayout(qb)
        split.addWidget(mid)

        self.preview = PreviewPane()
        split.addWidget(self.preview)
        split.setSizes([260, 620, 520])
        outer.addWidget(split, 1)

        # mount row
        mr = QHBoxLayout()
        mr.addWidget(QLabel("<b>Mount</b> (used when a scan has no calibration):"))
        self.pitch = QComboBox()
        for p in mountmod.PITCH_CHOICES_DEG:
            self.pitch.addItem(f"{p}°", float(p))
        cur = settings.get("pitch_deg")
        i = self.pitch.findData(float(cur))
        if i < 0:   # a solved / typed value: keep it selectable
            self.pitch.addItem(f"{cur:.2f}°", float(cur))
            i = self.pitch.count() - 1
        self.pitch.setCurrentIndex(i)
        self.pitch.currentIndexChanged.connect(lambda _: settings.set("pitch_deg", self.pitch.currentData()))
        mr.addWidget(QLabel("pitch"))
        mr.addWidget(self.pitch)
        self.roll = self._spin(-180, 360, settings.get("roll_deg"), "°", 2, "roll_deg")
        mr.addWidget(QLabel("roll"))
        mr.addWidget(self.roll)
        for key, label in (("x_mm", "x"), ("y_mm", "y"), ("z_mm", "z")):
            mr.addWidget(QLabel(label))
            mr.addWidget(self._spin(-500, 500, settings.get(key), " mm", 1, key))
        mr.addStretch(1)
        outer.addLayout(mr)

        # output row
        orow = QHBoxLayout()
        orow.addWidget(QLabel("<b>Output</b>"))
        fmts = set(settings.get("formats").split(","))
        self.fmt_boxes = {}
        for f in convert.FORMATS:
            cb = QCheckBox(f.upper())
            cb.setChecked(f in fmts)
            cb.toggled.connect(self._save_formats)
            self.fmt_boxes[f] = cb
            orow.addWidget(cb)
        self.level_box = QCheckBox("Level to floor")
        self.level_box.setToolTip("Find the floor under the scanner and turn the cloud so it is flat, "
                                  "for a tripod that wasn't quite level (up to 8°). Heading and origin stay.")
        self.level_box.setChecked(bool(settings.get("level")))
        self.level_box.toggled.connect(self._level_toggled)
        orow.addWidget(self.level_box)
        orow.addWidget(QLabel("  to"))
        self.out_dir = QLineEdit(settings.get("out_dir"))
        self.out_dir.setPlaceholderText("pick an output folder")
        self.out_dir.editingFinished.connect(lambda: settings.set("out_dir", self.out_dir.text().strip()))
        orow.addWidget(self.out_dir, 1)
        b = QPushButton("Browse...")
        b.clicked.connect(self._pick_out)
        orow.addWidget(b)
        b = QPushButton("Open")
        b.clicked.connect(lambda: self._open_folder(self.out_dir.text().strip()))
        orow.addWidget(b)
        self.go = QPushButton("Convert")
        self.go.setStyleSheet("font-weight: bold; padding: 6px 18px")
        self.go.clicked.connect(self.start_or_cancel)
        orow.addWidget(self.go)
        outer.addLayout(orow)

    # -------------------------------------------------------------- helpers
    def _spin(self, lo, hi, val, suffix, dec, key):
        sb = QDoubleSpinBox()
        sb.setRange(lo, hi)
        sb.setDecimals(dec)
        sb.setSuffix(suffix)
        sb.setValue(float(val))
        sb.valueChanged.connect(lambda v: self.settings.set(key, float(v)))
        return sb

    def _level_toggled(self, on):
        self.settings.set("level", 1 if on else 0)
        self._row_selected()

    def _save_formats(self):
        self.settings.set("formats", ",".join(f for f, cb in self.fmt_boxes.items() if cb.isChecked()))

    def _pick_out(self):
        d = QFileDialog.getExistingDirectory(self, "Output folder", self.out_dir.text() or os.path.expanduser("~"))
        if d:
            self.out_dir.setText(d)
            self.settings.set("out_dir", d)

    def _open_folder(self, path):
        if path and os.path.isdir(path):
            QDesktopServices.openUrl(QUrl.fromLocalFile(path))

    def _set(self, row, col, text, colour=None):
        it = self.table.item(row, col)
        if it is None:
            it = QTableWidgetItem()
            self.table.setItem(row, col, it)
        it.setText(str(text))
        it.setToolTip(str(text))
        if colour:
            it.setForeground(QBrush(QColor(colour)))

    # -------------------------------------------------------------- queue ops
    def add_paths(self, paths):
        known = {it["pcap"] for it in self.items}
        added = 0
        for p in paths:
            for pcap in convert.find_scans(p):
                if pcap in known:
                    continue
                known.add(pcap)
                hdr = convert.read_header(pcap)
                proj, name = convert.scan_names(pcap, hdr)
                emb = mountmod.clean(hdr.get("mount"))
                side = os.path.isfile(os.path.join(os.path.dirname(pcap), mountmod.CALIBRATION_FILE))
                item = {"pcap": pcap, "header": hdr, "state": "waiting", "report": None,
                        "calibration": bool(hdr.get("calibration"))}
                self.items.append(item)
                r = self.table.rowCount()
                self.table.insertRow(r)
                self._set(r, C_SCAN, name)
                self._set(r, C_PROJ, proj)
                self._set(r, C_NOTE, convert.scan_note(pcap, hdr))
                self._set(r, C_KIND, "calibration" if item["calibration"] else "scan",
                          "#7a3db8" if item["calibration"] else None)
                rpm, dur = hdr.get("rpm"), hdr.get("duration_s")
                self._set(r, C_TURNS, f"~{rpm * dur / 60:.1f}" if rpm and dur else "?")
                self._set(r, C_MOUNT, "scan (embedded)" if emb else ("scan folder" if side else "app settings"),
                          None if (emb or side) else "#b36b00")
                item["project"], item["name"] = proj, name
                before = self.history.find(proj, name)
                if before and not item["calibration"]:
                    self._set(r, C_STATUS, f"waiting (converted before, {before.get('converted_at', '?')})", "#b36b00")
                else:
                    self._set(r, C_STATUS, "waiting")
                self._set(r, C_OUT, "")
                added += 1
        if added and self.table.currentRow() < 0:
            self.table.selectRow(self.table.rowCount() - added)

    def remove_selected(self):
        rows = sorted({i.row() for i in self.table.selectedIndexes()}, reverse=True)
        for r in rows:
            if r == self.running:
                continue
            self.table.removeRow(r)
            del self.items[r]
            if self.running > r:
                self.running -= 1

    def clear_finished(self):
        for r in range(len(self.items) - 1, -1, -1):
            if self.items[r]["state"] in ("done", "skipped") and r != self.running:
                self.table.removeRow(r)
                del self.items[r]
                if self.running > r:
                    self.running -= 1

    def reset_selected(self):
        for r in sorted({i.row() for i in self.table.selectedIndexes()}):
            if r != self.running:
                self.items[r]["state"] = "waiting"
                self.table.setCellWidget(r, C_STATUS, None)
                self._set(r, C_STATUS, "waiting", "#000000")

    def _row_selected(self):
        r = self.table.currentRow()
        if 0 <= r < len(self.items):
            self.preview_pcap(self.items[r]["pcap"])

    def preview_pcap(self, pcap):
        self.preview.show_scan(pcap, self.settings.app_mount(), self.level_box.isChecked())

    def _menu(self, pos):
        r = self.table.rowAt(pos.y())
        if r < 0:
            return
        it = self.items[r]
        m = QMenu(self)
        m.addAction("Preview", lambda: self.preview_pcap(it["pcap"]))
        m.addAction("Open scan folder", lambda: self._open_folder(os.path.dirname(it["pcap"])))
        rec = (it.get("report") or {}).get("calibration_record")
        if rec:
            m.addSeparator()
            m.addAction("Write calibration to SD card...", lambda: self.write_cal_to_sd(it))
            m.addAction("Stamp calibration onto scans in the queue without one", lambda: self.stamp_cal(it))
            m.addAction("Use solved pitch/roll as app default", lambda: self.use_as_default(rec))
        m.exec(self.table.viewport().mapToGlobal(pos))

    # -------------------------------------------------------------- calibration actions
    def write_cal_to_sd(self, it):
        rec = it["report"]["calibration_record"]
        drive = os.path.splitdrive(os.path.abspath(it["pcap"]))[0]
        start = (drive + os.sep) if drive else os.path.dirname(it["pcap"])
        d = QFileDialog.getExistingDirectory(self, "SD card root (the head reads vlp_calibration.json from here)", start)
        if not d:
            return
        try:
            mountmod.write_calibration(d, rec)
        except OSError as e:
            QMessageBox.warning(self, "Calibration", f"Could not write: {e}")
            return
        QMessageBox.information(self, "Calibration", f"Wrote {os.path.join(d, mountmod.CALIBRATION_FILE)}.\n\n"
                                "Put the card back in the head: every scan from now on carries this calibration.")

    def stamp_cal(self, it):
        rec = it["report"]["calibration_record"]
        targets = [x for x in self.items if not x["calibration"] and not mountmod.clean(x["header"].get("mount"))
                   and not os.path.isfile(os.path.join(os.path.dirname(x["pcap"]), mountmod.CALIBRATION_FILE))]
        if not targets:
            QMessageBox.information(self, "Calibration", "Every scan in the queue already has a calibration.")
            return
        names = "\n".join(convert.output_base(x["pcap"], x["header"]) for x in targets)
        if QMessageBox.question(self, "Stamp calibration",
                                f"Write {mountmod.CALIBRATION_FILE} into these {len(targets)} scan folders?\n\n{names}") \
                != QMessageBox.Yes:
            return
        for x in targets:
            try:
                mountmod.write_calibration(os.path.dirname(x["pcap"]), rec)
                r = self.items.index(x)
                self._set(r, C_MOUNT, "scan folder", "#000000")
            except OSError as e:
                QMessageBox.warning(self, "Calibration", f"{x['pcap']}: {e}")

    def use_as_default(self, rec):
        p = float(rec["mount_pitch_deg"])
        self.pitch.addItem(f"{p:.2f}°", p)
        self.pitch.setCurrentIndex(self.pitch.count() - 1)
        self.roll.setValue(float(rec["mount_roll_deg"]))
        self.settings.set("yaw_deg", float(rec.get("mount_yaw_deg", 0.0)))

    # -------------------------------------------------------------- running
    def _formats(self):
        return [f for f, cb in self.fmt_boxes.items() if cb.isChecked()]

    def start_or_cancel(self):
        if self.proc is not None:
            self.proc.kill()
            return
        if not any(it["state"] == "waiting" for it in self.items):
            QMessageBox.information(self, "Convert", "Nothing waiting in the queue.")
            return
        needs_output = any(it["state"] == "waiting" and not it["calibration"] for it in self.items)
        if needs_output:
            if not self._formats():
                QMessageBox.warning(self, "Convert", "Tick at least one output format.")
                return
            out = self.out_dir.text().strip()
            if not out:
                self._pick_out()
                out = self.out_dir.text().strip()
                if not out:
                    return
            os.makedirs(out, exist_ok=True)
        if not self._check_converted_before():
            return
        self.exists_policy = None
        self.run_done = []
        self.go.setText("Cancel")
        self._next()

    def _check_converted_before(self) -> bool:
        """Asks before converting a scan (same project + name) that was
        converted before. False = the user cancelled the run."""
        again = []
        for it in self.items:
            if it["state"] == "waiting" and not it["calibration"]:
                e = self.history.find(it["project"], it["name"])
                if e:
                    again.append((it, e))
        if not again:
            return True
        lines = [f"{it['project']} / {it['name']}   converted {e.get('converted_at', '?')}"
                 + (f" ({e['times']} times)" if e.get("times", 1) > 1 else "")
                 + (f"  to {os.path.dirname(next(iter(e['outputs'].values())))}" if e.get("outputs") else "")
                 for it, e in again]
        choice = self.ask_again(lines)
        if choice == "cancel":
            return False
        if choice == "skip":
            for it, _e in again:
                it["state"] = "skipped"
                self._set(self.items.index(it), C_STATUS, "skipped (converted before)", "#777777")
            return any(it["state"] == "waiting" for it in self.items)
        return True

    def ask_again(self, lines) -> str:
        """'again' | 'skip' | 'cancel' (a method so tests can answer it)."""
        dlg = AgainDialog(lines, self)
        dlg.exec()
        return dlg.choice

    def _targets(self, it) -> dict | None:
        """Output paths for a scan, after asking about existing files.
        None = skip this scan."""
        out = self.out_dir.text().strip()
        base = os.path.join(out, convert.output_base(it["pcap"], it["header"]))
        targets = {f: f"{base}.{f}" for f in self._formats()}
        existing = [p for p in targets.values() if os.path.exists(p)]
        if not existing:
            return targets
        policy = self.exists_policy
        if policy is None:
            dlg = ExistsDialog(existing, self)
            dlg.exec()
            policy = dlg.choice
            if dlg.all.isChecked():
                self.exists_policy = policy
        if policy == "skip":
            return None
        if policy == "rename":
            return {f: convert.next_free(p) for f, p in targets.items()}
        return targets

    def _next(self):
        self.running = -1
        for r, it in enumerate(self.items):
            if it["state"] == "waiting":
                self.running = r
                break
        if self.running < 0:
            self.go.setText("Convert")
            self.proc = None
            bumped, self._bumped = getattr(self, "_bumped", []), []
            if bumped:
                QMessageBox.warning(self, "Tripod moved",
                                    "The scanner moved partway through:\n\n" + "\n".join(bumped)
                                    + "\n\nThese clouds mix two positions (doubled walls). Hover the status for details.")
            self._offer_raw_move()
            return
        r, it = self.running, self.items[self.running]
        targets = {} if it["calibration"] else self._targets(it)
        if targets is None:
            it["state"] = "skipped"
            self._set(r, C_STATUS, "skipped (output exists)", "#777777")
            self._next()
            return
        it["state"] = "running"
        bar = QProgressBar()
        bar.setRange(0, 1000)
        bar.setFormat("starting")
        bar.setTextVisible(True)
        self.table.setCellWidget(r, C_STATUS, bar)
        job = {"pcap": it["pcap"], "targets": targets, "mount": self.settings.app_mount(),
               "level": self.level_box.isChecked()}
        self.proc = QProcess(self)
        self.proc.setProcessChannelMode(QProcess.SeparateChannels)
        env = QProcessEnvironment.systemEnvironment()
        pkg_parent = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        env.insert("PYTHONPATH", pkg_parent + os.pathsep + env.value("PYTHONPATH", ""))
        env.insert("PYTHONUNBUFFERED", "1")
        self.proc.setProcessEnvironment(env)
        self.proc.readyReadStandardOutput.connect(self._read)
        self.proc.finished.connect(self._finished)
        self._buf = b""
        self._last_msg = None
        self.proc.start(sys.executable, ["-m", "vlp_process.worker", json.dumps(job)])

    def _read(self):
        self._buf += bytes(self.proc.readAllStandardOutput())
        while b"\n" in self._buf:
            line, self._buf = self._buf.split(b"\n", 1)
            try:
                msg = json.loads(line)
            except ValueError:
                continue
            self._last_msg = msg if msg.get("type") != "progress" else self._last_msg
            if msg.get("type") == "progress":
                bar = self.table.cellWidget(self.running, C_STATUS)
                if isinstance(bar, QProgressBar):
                    bar.setValue(int(msg["f"] * 1000))
                    bar.setFormat(f"{int(msg['f'] * 100)}%  {msg.get('text', '')}")

    def _finished(self, code, _status):
        self._read()
        r, it = self.running, self.items[self.running]
        self.table.setCellWidget(r, C_STATUS, None)
        msg = self._last_msg or {}
        if msg.get("type") == "done":
            rep = msg["report"]
            it["report"] = rep
            it["state"] = "done"
            if rep.get("kind") == "calibration":
                c = rep["calibration"]
                if c.get("success"):
                    self._set(r, C_STATUS, f"solved: roll {c['mount_roll_deg']:.2f}°, pitch {c['mount_pitch_deg']:.2f}°, "
                              f"yaw {c['mount_yaw_deg']:.2f}° "
                              f"(walls {c['plane_rms_before_mm']:.0f} → {c['plane_rms_after_mm']:.1f} mm)", "#2a8a3a")
                    self._set(r, C_OUT, "right-click: write to SD card / stamp scans")
                else:
                    it["state"] = "failed"
                    self._set(r, C_STATUS, "calibration failed: " + c.get("error", "?"), "#c0392b")
            else:
                st = rep["stats"]
                bc = st.get("bump_check") or {}
                lv = rep.get("level")
                text = (f"done: {st['points']:,} points, {st['turns']} turns, {rep['seconds']} s"
                        + (", " + convert.level_summary(lv) if lv is not None else ""))
                if rep.get("footer") is None:
                    text += "  (no footer)"
                if bc.get("moved"):
                    text = (f"⚠ tripod moved: {bc['shift_mm']:.0f} mm, {bc['rotation_deg']:.2f}° between first "
                            f"and last turn  |  " + text)
                colour = "#d35400" if bc.get("moved") else ("#2a8a3a" if lv is None or lv.get("found") else "#b07000")
                self._set(r, C_STATUS, text, colour)
                self.table.item(r, C_STATUS).setToolTip(_bump_tooltip(bc))
                if bc.get("moved"):
                    self._bumped = getattr(self, "_bumped", []) + [
                        f"{os.path.basename(os.path.dirname(it['pcap']))}: {bc['shift_mm']:.0f} mm, {bc['rotation_deg']:.2f}°"]
                self._set(r, C_TURNS, st["turns"])
                self._set(r, C_OUT, "  ".join(os.path.basename(p) for p in rep["outputs"].values()))
                try:
                    self.history.record(it["project"], it["name"], os.path.dirname(it["pcap"]), rep["outputs"])
                except OSError:
                    pass   # history is a nice-to-have
                self.run_done.append(it)
        elif msg.get("type") == "error":
            it["state"] = "failed"
            self._set(r, C_STATUS, "failed: " + msg["error"], "#c0392b")
            self.table.item(r, C_STATUS).setToolTip(msg.get("trace", msg["error"]))
        else:
            it["state"] = "waiting" if code != 0 else "failed"
            err = bytes(self.proc.readAllStandardError()).decode(errors="replace")[-800:]
            self._set(r, C_STATUS, "cancelled" if not err else "crashed: " + err.strip().splitlines()[-1],
                      "#c0392b")
            if not err:   # cancelled by the user: stop the run
                it["state"] = "waiting"
                self.proc = None
                self.running = -1
                self.go.setText("Convert")
                return
        self.proc = None
        self._next()

    # -------------------------------------------------------------- raw files
    def _offer_raw_move(self):
        out = self.out_dir.text().strip()
        if not out or self.settings.get("offer_raw_move") != "yes":
            return
        root = rawmove.raw_root(out)
        todo = [it for it in self.run_done if it in self.items and not rawmove.is_inside(it["pcap"], root)
                and os.path.isfile(it["pcap"])]
        self.run_done = []
        if not todo:
            return
        if self.ask_move(todo, root):
            self.move_raws(todo, out)

    def ask_move(self, todo, root) -> bool:
        """Yes/no for moving these raw scans (a method so tests can answer it)."""
        names = "\n".join(f"{it['project']} / {it['name']}" for it in todo[:15])
        if len(todo) > 15:
            names += f"\n... and {len(todo) - 15} more"
        box = QMessageBox(self)
        box.setWindowTitle("Move raw scans")
        box.setIcon(QMessageBox.Question)
        box.setText(f"Converted. Move the {'raw scan' if len(todo) == 1 else f'{len(todo)} raw scans'} into the "
                    f"project's output folder?\n\n{os.path.join(root, '<project>', '<scan>')}\n\n{names}")
        box.setInformativeText("From another drive (the SD card) each scan is copied, the copy is checked, "
                               "and only then is the original deleted.")
        yes = box.addButton("Move raw scans", QMessageBox.AcceptRole)
        box.addButton("Leave them where they are", QMessageBox.RejectRole)
        box.exec()
        return box.clickedButton() is yes

    def move_raws(self, todo, out, wait=False):
        """Moves the raw scan folders of these queue items (background thread).
        wait=True blocks until done and shows no message (tests). Returns the
        list of errors when wait=True."""
        self._mv_todo = todo
        self._mv_errors = []
        self._mv_quiet = wait
        self._mv_dlg = QProgressDialog("Moving raw scans...", "Stop after this scan", 0, 1000, self)
        self._mv_dlg.setWindowTitle("Move raw scans")
        self._mv_dlg.setMinimumDuration(300)
        self._mv_dlg.setWindowModality(Qt.WindowModal)
        job = _MoveJob([(os.path.dirname(it["pcap"]), it["project"]) for it in todo], out)
        th = QThread(self)
        job.moveToThread(th)
        # Bound methods of this (main-thread) widget: Qt queues the calls
        # back onto the GUI thread.
        job.progress.connect(self._mv_progress)
        job.moved.connect(self._mv_moved)
        job.failed.connect(self._mv_failed)
        job.finished.connect(self._mv_finished)
        self._mv_dlg.canceled.connect(lambda: setattr(job, "stop", True))
        th.started.connect(job.run)
        self._move_thread = (th, job)
        th.start()
        if wait:
            from PySide6.QtWidgets import QApplication
            while self._move_thread is not None:
                QApplication.processEvents()
                th.wait(20)
            return self._mv_errors
        return None

    def _mv_progress(self, i, f, text):
        n = len(self._mv_todo)
        self._mv_dlg.setValue(int(1000 * (i + f) / n))
        self._mv_dlg.setLabelText(f"{self._mv_todo[i]['name']} ({i + 1}/{n}): {text}")

    def _mv_moved(self, i, new):
        it = self._mv_todo[i]
        it["pcap"] = os.path.join(new, os.path.basename(it["pcap"]))
        if it in self.items:
            r = self.items.index(it)
            self._set(r, C_STATUS, self.table.item(r, C_STATUS).text() + "  [raw moved]", "#2a8a3a")
        try:
            self.history.moved(it["project"], it["name"], new)
        except OSError:
            pass

    def _mv_failed(self, i, err):
        self._mv_errors.append(f"{self._mv_todo[i]['name']}: {err}")

    def _mv_finished(self):
        th, _job = self._move_thread
        th.quit()
        th.wait(2000)
        self._move_thread = None
        self._mv_dlg.reset()
        self.files.model.refresh_marks()
        if self._mv_errors and not self._mv_quiet:
            QMessageBox.warning(self, "Move raw scans", "Not moved (the originals are untouched):\n\n"
                                + "\n".join(self._mv_errors))

    def shutdown(self):
        if self._move_thread is not None:   # let a copy finish its current file safely
            th, job = self._move_thread
            job.stop = True
            th.quit()
            th.wait(600000)
        if self.proc is not None:
            self.proc.kill()
            self.proc.waitForFinished(2000)
        self.preview.shutdown()


def _bump_tooltip(bc: dict) -> str:
    """Details of the tripod bump check for the status cell's tooltip."""
    from .. import bumpcheck
    if not bc:
        return ""
    lines = ["Bump check (first turn vs last turn)", bumpcheck.summary(bc)]
    if bc.get("checked"):
        x, y, z = bc["shift_xyz_mm"]
        lines += [f"moved x {x:+.1f}  y {y:+.1f}  z {z:+.1f} mm",
                  f"tilt {bc['tilt_deg']:.3f}°, twist {bc['twist_deg']:.3f}°",
                  f"fit after lining up: {bc['fit_after_mm']:.1f} mm on {bc['points_compared']:,} points",
                  f"warns above {bc['warn_at']['shift_mm']:.0f} mm or {bc['warn_at']['rotation_deg']:.2f}°"]
        if bc.get("moved"):
            lines.append("The cloud mixes two scanner positions: expect doubled walls. Rescan if it matters.")
    if bc.get("note") and bc.get("checked"):
        lines.append(bc["note"])
    return "\n".join(lines)
