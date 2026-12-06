# vlp_process: PC processing app, architecture outline (draft 3)

Status: **draft for discussion, 2026-12-06.** Draft 3 folds in Leon's batch 1
answers (section 8). A first working command-line version already exists in
`pc_tool/vlp_process` (pcap → PCD/E57/LAS, tested on simulated scans; see
section 4); this outline is the plan for growing it into a desktop app.
Questions still open are in section 7.
Companion to `docs/esp32p4/ARCHITECTURE.md` (the scanner head firmware).

## 1. Job

The head records **raw** data only. This app is a **converter**: raw scans go
in at one end, point clouds come out the other, in the spirit of Resolume
Alley (browse files, drop them on a queue, pick an output format, convert,
preview). It does not manage projects, align scans or edit clouds; Leon does
that in his own editing/alignment program.

```
scan folder(s) -> queue -> decode -> time fit -> deskew -> mount + head transform -> bottom cut -> PCD / E57 / LAS
(scan.pcap,                VLP-16    VLP clock    per-firing                                                (any mix)
 scan.json)                          to P4 clock  head angle
```

Not in scope (decided): registration between scans, per-laser `db.xml`
calibration, project management, filters other than the bottom cut,
trimming multi-turn scans.

## 2. Inputs (from the head firmware)

One scan = one folder: `<project>/<scan name>/scan.pcap` + `scan.json`.

| pcap UDP port | Content | Rate |
|---|---|---|
| 2368 | VLP-16 data packets, 1206 B, as received | ~754/s single, ~1508/s dual |
| 8308 | VLP-16 position packets (VLP clock status) | ~1/s |
| 2370 | Head records: header JSON, encoder samples, events, footer JSON | encoder ~100 Hz |

Every pcap record carries the P4 arrival time (`esp_timer`, µs). The
port-2370 format is pinned in **`docs/esp32p4/RAW_FORMAT.md`** (version 1),
and `firmware/vlp_head/test_host` checks the C writer against the Python
reader, so the two can't drift apart. Nothing in this outline needs a
format change yet; any change goes through that spec and the firmware thread.

A 60 s scan is ~55 MB (single) or ~110 MB (dual) and gives roughly 18 M
(single) or 35 M (dual) raw returns, including empty ones. Everything below
is vectorised numpy so a scan takes seconds, not minutes.

## 3. Pipeline, stage by stage

### 3.1 Read
Plain pcap reader (no Wireshark/dpkt dependency needed; pcap is a 24-byte
header plus 16-byte record headers). `numpy.frombuffer` over the whole
file, split by UDP port. Truncated last record (power cut) is tolerated;
the missing footer is reported, not fatal.

### 3.2 Decode VLP-16
- 12 blocks x 32 returns per packet, azimuth per block, 2-byte distance
  (2 mm units), 1-byte reflectivity, laser elevation table (-15..+15°).
- Firing time per return from the VLP-16 manual: 55.296 µs per firing
  sequence, 2.304 µs per laser; **dual return** = pairs of blocks with the
  same azimuth (last + strongest), handled from the return-mode byte.
- Azimuth interpolated within a block for the second firing sequence.
- Per return we keep: range, azimuth, laser id (ring), reflectivity,
  return type, VLP time.
- Nominal VLP-16 laser table; no per-laser calibration file (decided).

### 3.3 Time fit (no GPS)
- VLP timestamp = µs past the top of the hour from its free-running clock;
  unwrap the hour rollover first.
- Fit `t_p4 = a + b * t_vlp` with a **lower-envelope** line fit: packets
  that arrived late (stack/scheduling delay) sit above the line and are
  ignored. Robust: iterate least squares on the lowest-residual subset.
- Report the fit residual and drift (ppm) in the scan report. If it looks
  wrong (residual > a few hundred µs), fall back to arrival stamps and warn.

### 3.4 Head angle per firing (deskew)
- Encoder samples (P4 time, cumulative counts, 16384 counts/turn) →
  monotone interpolation of angle(t) (PCHIP; linear as a cross-check).
- Each firing's P4 time → its own head angle. Spin-up and spin-down are
  handled for free because the angle comes from the encoder, not from an
  assumed constant speed; points from the ramps are kept by default.
- Angle 0 = encoder reading at scan start (no homing).
- Encoder gaps (missed RS485 replies) are bridged by interpolation and
  reported; a gap longer than a threshold marks those firings as untrusted.

### 3.5 Geometry
Per point:

```
p_vlp   = point in VLP frame (from range, laser elevation, azimuth)
p_head  = R_mount(roll, pitch, yaw) * p_vlp + t_mount(x, y, z)   # puck on the head, may be off-axis
p_scan  = Rz(head_angle) * p_head                                 # head turning about the base axis
```

The origin is the base rotation axis at the mount reference point, Z up
along the turning axis. Mount values start from rough defaults and the
calibration scan solves roll, pitch and x/y (3.7). The puck's
nominal orientation on the head is part of `R_mount`; the code defaults to
the Pi values (roll 90°, pitch 135°, yaw 0°) (see 3.7).

### 3.6 Filters

Only these, in order:

1. Drop empty returns (range 0) and the existing min/max range limits
   (0.4 m / 120 m, the VLP's own limits; not user settings).
2. **Bottom cut**: the base and tripod sit under the scanner. Every VLP
   rotation points down through them for part of its spin, so points whose
   **VLP azimuth** (the puck's own spin angle) falls inside a fixed window
   are dropped. The window is two constants in one place
   (`BOTTOM_CUT_START_DEG`, `BOTTOM_CUT_END_DEG` in `filters.py`), disabled
   until Leon measures them, then hard-coded (B4). The scan preview shows
   the window so it's easy to measure.

**No trimming.** Leon spins several turns on purpose for a denser cloud and
to stay above the stepper's low-speed judder, so every turn is kept. Points
from spin-up and spin-down are kept too, since each firing gets its true
encoder angle. Dual-return scans: see B3.

### 3.7 Mount-offset calibration

- The puck sits as on the Pi version: the stepper's turn makes it sweep a
  full sphere. The CAD for the new head isn't done, so the code's defaults
  (Pi values: roll 90°, pitch 135°, yaw 0°, x/y/z 0) are only a **starting
  guess**; the calibration scan finds the real values.
- A scan flagged `calibration` in `scan.json` (one turn at 2 RPM, 30 s) is
  recognised in the queue and solved instead of exported. Each direction is
  seen twice per turn, so the same walls/floor appear in both halves; the
  solver finds the mount values that make the halves agree. Reuses
  `mount_calibration.py` from the Pi (`find_best_plane`, `plane_fit_rms`,
  `compass_search`).
- **Solved:** roll and pitch (the Pi solved only these), plus **x/y offset**
  (new: an off-axis puck shows up as doubled walls 2·offset apart, so it is
  visible). The solver starts from the defaults and searches a wide range
  (±20° or more), so a rough guess is enough.
- **Not solvable, and harmless:** z (shifts the whole cloud up/down) and a
  rotation about the base axis (turns the whole cloud). Both stay at their
  default and get absorbed when scans are aligned in Leon's own program.
- Results go to the app's calibration history
  (`%APPDATA%\vlp_process\calibration.json`): solved values, residual
  before/after, source scan, date. A scan uses the newest calibration made
  **before** it was recorded (B5). Staleness (25 scans or 2 days) shows as a
  warning in the queue, not enforced.

### 3.8 Export

- **PCD** binary (existing, ported from the Pi), **E57** (existing, ported),
  **LAS 1.4** (existing, hand-written). Any combination per run.
- Fields: x, y, z, intensity; plus ring, return type, time, head angle where
  the format has room.
- Coordinates: origin on the base rotation axis, Z up along it, X = the
  direction the head faced at scan start, metres (B6).
- Colour: intensity only. Cameras are planned later; the pipeline keeps the
  head angle and P4 time per point so camera images can be mapped on later,
  and LAS/E57 already have RGB fields for that day.

### 3.9 Scan report
Each processed scan gets `report.json` (+ a short text summary printed):
packets, gaps, return mode, clock fit residual/drift, angle covered, speed
steadiness, encoder gaps, points kept per filter, calibration used and its
age, export file sizes, processing time. A quick top-down PNG preview is
cheap to add.

## 4. Code: what exists and what gets added

Built on the existing package (no parallel package). **Exists now** (commit
4a3b5ce, 5 passing pytest tests on simulated box-room scans):

| Module | Does |
|---|---|
| `pcapio.py` | pcap reader, split by port, tolerates a truncated tail |
| `records.py` | port-2370 records (header, encoder, events, footer, battery) |
| `vlp16.py` | decode single + dual return, per-firing times |
| `clockfit.py` | lower-envelope fit of VLP clock to P4 clock |
| `transform.py` | mount (roll/pitch/yaw + x/y/z), then head rotation about z |
| `pipeline.py` | load → fit → deskew (linear) → transform, min/max range |
| `writers/` | PCD, E57, LAS |
| `sim.py` | simulated scans in the exact firmware format |
| `cli.py` | `vlp-process <scan> -f pcd,e57,las --mount mount.json` |

**To add:**

| Module | Does |
|---|---|
| `filters.py` | bottom cut (3.6) |
| `mount_calib.py`, `calib_store.py` | calibration solve and history (3.7) |
| `preview.py` | fast low-res cloud for the preview pane (5.3) |
| `report.py` | per-scan summary shown in the GUI and saved as `report.json` (3.9) |
| `jobs.py` | queue + worker process, progress, cancel (5.2) |
| `gui/` | PySide6 window (5) |

The CLI stays (handy for tests and batch runs); the GUI calls the same
`pipeline` functions. Tests stay on `sim.py`, extended with mount offsets,
speed wobble, clock drift, encoder dropouts and several turns, and a
calibration round trip (simulate with known mount values, solve, compare).

## 5. GUI (the main way to use it)

One window, three panes plus an output bar, Alley-style:

```
┌──────────────┬─────────────────────────────────┬────────────────────────┐
│ Files        │ Queue                           │ Preview                │
│ (drives and  │ scan      turns  dur  status    │  low-res 3D cloud,     │
│  folders;    │ 101500    3.0    90s  ██████ ok │  intensity coloured,   │
│  scan        │ 102230    2.0    60s  ███░░░ 47%│  orbit / zoom          │
│  folders     │ calib_01  1.0    30s  calib ok  │                        │
│  marked)     │ 103010    -      -    failed    │  scan info: duration,  │
│              │                                 │  turns, return mode,   │
│              │                                 │  head check result,    │
│              │                                 │  calibration used      │
├──────────────┴─────────────────────────────────┴────────────────────────┤
│ Output: [x] PCD [ ] E57 [x] LAS   to: ( ) scan folder (•) [folder...]  [Convert] │
└─────────────────────────────────────────────────────────────────────────┘
```

### 5.1 Files and queue
- Left pane browses the PC's drives and folders (the SD card is just another
  drive). Folders holding a `scan.pcap` show as scans, with name, date and
  the head's pass/warn/fail result.
- Add to the queue by double-click, multi-select + Add, or drag and drop of
  scan folders, `scan.pcap` files, or any parent folder (all scans inside
  are added). Drag and drop from Windows Explorer works too.
- Nothing is copied or imported; the app reads scans where they are.

### 5.2 Processing
- **Convert** runs the queue one scan at a time in a separate worker
  process, so the window never freezes and a crash on one bad file marks
  that scan failed and moves on. Progress per scan, cancel, re-run.
- Calibration scans are recognised and solved (3.7); the result shows in
  their row and is used by later scans.
- Output settings and last-used folders are remembered between sessions.

### 5.3 Preview
- Selecting a scan (in the file pane or the queue) shows a quick low-res
  preview: decode about 1 in 20 packets, ~0.5–1 M points, a few seconds.
- 3D view with orbit/zoom, intensity colours; option to show the bottom-cut
  window.
- Output files can be previewed the same way.

### 5.4 Toolkit
**PySide6** (Qt) + **pyqtgraph**'s OpenGL view for the preview. Both install
on Python 3.15 (PySide6 6.12.1 is abi3 for cp310+; pyqtgraph is pure Python;
checked 2026-12-06), so Open3D isn't needed and the default Python works.
PyInstaller can later wrap it as a single `.exe` (B7).

## 6. Build order from here

1. `filters.py` bottom cut + `preview.py` (needed to measure the cut).
2. GUI skeleton: file pane, queue, output bar, worker process; driven by
   simulated scans.
3. Preview pane.
4. Real data: first P4 scan (or a short VLP capture), compared with a Pi
   scan of the same room.
5. Mount calibration solve (roll, pitch, x/y) + history; staleness warning.
6. Report pane, settings memory, `.exe` packaging.

## 7. Questions, batch 2

- B1. Output location default: inside each scan's folder, or one chosen output folder?
- B2. If the output file already exists: overwrite, or add `_2`, `_3`?
- B3. Dual-return scans: keep both returns (densest), or strongest only?
- B4. Bottom cut: confirm it's the slice of the VLP's own spin that looks down at the base.
- B5. Calibration: OK for the app to keep a calibration history and pick the newest one made before each scan? Also allow typing mount values by hand?
- B6. Coordinates: OK with origin on the rotation axis, Z up, X = where the head faced at start? Which editing/alignment program will open the files?
- B7. Run it from a desktop shortcut (Python installed), or a single `.exe`?

## 8. Answers, batch 1 (Leon, 2026-12-06)

1. GUI, always. 2. SD card pulled and copied to the PC by hand; the app
browses the file system to pick scans or folders. 3. Projects live wherever
Leon saves them; the app works like Resolume Alley, scans in one end, clouds
out the other. 4. Leon uses his own editing and alignment program; a quick
low-res built-in preview is enough. 5. No registration. 6. No per-laser
calibration. 7. Only a bottom cut from one angle to another, value to be
measured and then hard-coded; no other filters. 8. Intensity only for now;
cameras likely later. 9. Several turns on purpose for density and to avoid
low-speed stepper judder; never trim. 10. Puck sits as on the previous
version, sweeping a full sphere as the stepper turns. The pitch may differ
(CAD not done); the mount calibration scan solves roll, pitch and x/y, so a
rough starting value is enough.
