# vlp_process: PC processing app, architecture outline (draft 4)

Status: **being built, 2026-12-06.** First GUI version (Convert + Firmware
tabs, calibration, LAZ, bottom-cut helper) is in `pc_tool/vlp_process`; see
`pc_tool/README.md` for use. Draft 4 folds in Leon's batch 1 and 2 answers
(section 8). A first working command-line version already exists in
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
scan folder(s) -> queue -> decode -> time fit -> deskew -> mount + head transform -> bottom cut -> PCD / E57 / LAZ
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
header plus 16-byte record headers), split by UDP port. Truncated last
record (power cut) is tolerated; the missing footer is reported, not fatal.

**Long scans (2026-12-29):** scans run for minutes (several turns, e.g.
5 min at 4 RPM, dual return = ~110 M points), so nothing holds the whole
scan in memory. The read pass keeps only small things: header, encoder
samples, and per VLP packet its arrival time, own timestamp, return mode
and file offset. The clock fit and encoder curve use all of those (they
are tiny). Packets are then read from the file `CHUNK_PACKETS` (8000) at
a time, decoded, deskewed and streamed into every output writer at once
(`pipeline.Processing.chunks()`, `convert.write_outputs`). PCD writes its
points to a side file and puts the header (point count) in front at the
end; E57 writes page 0 as zeros and patches its header and CRC at the end
(the XML already goes last); LAZ uses laspy's chunked writer and adds the
final stats as an extended VLR (record 2). Measured on a synthetic 5 min
dual-return scan: 113 M points, PCD + E57 + LAZ together in 60 s with
650 MB peak memory. Chunking gives bit-identical points (tests/test_chunks.py).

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
calibration scan solves roll and pitch (3.7). The puck's
nominal orientation on the head is part of `R_mount`; the code defaults to
roll 90°, pitch 270°, yaw 0°: puck on its side, azimuth 0 (its front)
straight up, cable out the bottom (Leon, 2026-12-30, still to check on the
scanner; the Pi used pitch 135°) (see 3.7).

### 3.6 Filters

Only these, in order:

1. Drop empty returns (range 0) and the existing min/max range limits
   (0.4 m / 120 m, the VLP's own limits; not user settings).
2. **Bottom cut**: the base and tripod sit under the scanner. Every VLP
   rotation points down through them for part of its spin, so points whose
   **VLP azimuth** (the puck's own spin angle) falls inside a fixed window
   are dropped. The window is two constants in one place
   (`BOTTOM_CUT_START_DEG`, `BOTTOM_CUT_END_DEG` in `filters.py`), disabled
   until Leon measures them, then hard-coded. The scan preview shows
   the window so it's easy to measure.

**No trimming.** Leon spins several turns on purpose for a denser cloud and
to stay above the stepper's low-speed judder, so every turn is kept. Points
from spin-up and spin-down are kept too, since each firing gets its true
encoder angle. Dual-return scans keep both returns.

### 3.7 Mount values and calibration

**Starting values.** The CAD isn't done, so the GUI has a **mount pitch
drop-down in 45° steps** (0, 45, 90, 135, 180, 225, 270, 315°; default 270°,
front straight up) plus roll (default 90°). These are the rough values used when a
scan carries no calibration, and the starting guess for the solver.

**Search parameters.** The solver doesn't search roll and pitch directly:
it searches two small tilts about the head's own x and y axes on top of
the start (`R = Rx(a) Ry(b) R_start`) and turns the answer back into
roll/pitch/yaw. At pitch 270° roll and yaw are the same turn (gimbal lock),
so a roll/pitch search could not find a sideways tilt of the puck. Away
from ±90° yaw is put back to its start value; near it, yaw carries the
sideways tilt, so the numbers can look odd (e.g. roll 0°, yaw 90°) while
the rotation is right: judge by the flat-surface spread.

**Offsets.** x/y on the head are known to 1–2 mm, so they are fixed values,
not solved. Along the puck's own spin axis, the puck is centred in its mount
by its **physical** centre, but its **optical** centre (the origin of its
measurements) sits 37.7 mm above its base on a 71.7 mm tall body, i.e.
~1.85 mm off the physical centre (values from Velodyne's VLP-16 drawing, as
used in the ROS `velodyne_description` model). That correction is a
constant in `transform.py`, applied automatically.

**Calibration scan.** A scan flagged `calibration` (one turn at 2 RPM, 30 s)
is recognised in the queue and solved instead of exported: each direction is
seen twice per turn, so the same walls/floor appear in both halves, and the
solver finds the **roll and pitch** that make them agree (port of the Pi's
`mount_calibration.py`: `find_best_plane`, `plane_fit_rms`,
`compass_search`). It searches ±25° around the drop-down value, so a 45°
step is close enough. The rotation about the base axis and z can't be seen
from geometry; they only move the whole cloud, so they stay fixed.

**Calibration travels inside the scan file** (Leon, B5), so old and new
scans batch-process correctly with no history to look up:

1. After solving, the app writes the result to the calibration scan's own
   folder (`calibration_result.json`) and offers to write
   **`vlp_calibration.json` to the SD card's root**.
2. The head reads `/vlp_calibration.json` at the start of every scan and
   copies it into the scan's HEADER JSON as a `mount` object (needs a small
   firmware change, agreed with the firmware thread; RAW_FORMAT version
   stays 1 since the field is optional).
3. When processing, the app takes mount values in this order: the scan's
   own embedded `mount` → a `vlp_calibration.json` sidecar in the scan's
   folder (for scans recorded before step 2 existed; the app can stamp
   these in bulk) → the GUI drop-down values. The values used are written
   into each output file's metadata (PCD comment / E57 / LAZ VLR) and the
   report.

Staleness (25 scans or 2 days) keeps working on the head as now
(`scans_since_calibration`, reset when a new `vlp_calibration.json` appears),
and the queue shows a warning for scans recorded with stale calibration.

### 3.8 Export

- **PCD** binary (existing), **E57** (existing), **LAZ** (compressed LAS
  1.4 via `laspy` + `lazrs`, both install on Python 3.15). Leon's own
  software opens PCD, E57 and LAZ; plain LAS stays available from the CLI.
- Fields: x, y, z, intensity; plus ring, return type, time, head angle where
  the format has room. Dual-return scans keep **both** returns.
- Coordinates: origin on the base rotation axis, Z up along it, X = the
  direction the head faced at scan start, metres.
- Colour: intensity only. Cameras are planned later; the pipeline keeps the
  head angle and P4 time per point so camera images can be mapped on later,
  and LAZ/E57 already have RGB fields for that day.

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
| `mount_calib.py` | calibration solve, read/write `vlp_calibration.json`, bulk stamp old scans (3.7) |
| `writers/laz.py` | LAZ via laspy + lazrs (3.8) |
| `preview.py` | fast low-res cloud for the preview pane (5.3) |
| `report.py` | per-scan summary shown in the GUI and saved as `report.json` (3.9) |
| `jobs.py` | queue + worker process, progress, cancel (5.2) |
| `gui/` | PySide6 window (5) |
| `firmware_tools.py` | git pull, ESP-IDF build/flash, esptool, serial monitor (5.5) |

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
│ Output: [x] PCD [ ] E57 [x] LAZ   to: [D:\Clouds ...]   Mount pitch [135° v]  [Convert] │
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
- Output goes to **one folder the user picks** (remembered), named
  `<project>_<scan>.<ext>`.
- If an output file already exists, the app **asks**: overwrite, save as
  `_2`, or skip, with a **"do this for all"** tick box for the rest of the run.
- Calibration scans are recognised and solved (3.7); the result shows in
  their row with a "Write to SD card" button.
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
Started from a **desktop shortcut** (a `.bat`/`pythonw` launcher) for
fast iteration; a PyInstaller `.exe` can come later.

### 5.5 Update and flash panel (Leon, 2026-12-06)

A **Firmware** tab in the same window, so one app updates everything:

```
┌ Firmware ──────────────────────────────────────────────────────────────┐
│ Repo: C:\...\VLP_LIDAR   main @ 301ea5c   [Pull latest]                   │
│ Head firmware source: (•) build from this checkout  ( ) latest release     │
│ Port: [COM7  USB-Serial  v] [Refresh]        [Build + flash]  [Monitor]    │
│ ┌ log ────────────────────────────────────────────────────────────────┐ │
│ │ idf.py -p COM7 build flash ...                                       │ │
│ └──────────────────────────────────────────────────────────────────────┘ │
└──────────────────────────────────────────────────────────────────────────┘
```

- **Pull latest**: runs `git pull` in the VLP_LIDAR checkout (path set
  once, remembered). Refuses if there are local edits, and shows them. The PC
  app lives in the same repo, so a pull updates the app too; it offers a
  restart when `pc_tool/` changed.
- **Build + flash, from this checkout** (default, best for iteration): runs
  ESP-IDF's own build in a background process with the IDF 5.5.6
  environment (`C:\Espressif\tools\Microsoft.v5.5.6.PowerShell_profile.ps1`,
  which uses IDF's Python 3.13 venv, so the app's Python 3.15 doesn't
  matter): `idf.py -C firmware/vlp_head -p COMx build flash`. The first
  build takes a few minutes, later ones seconds. Output streams into the log.
- **Latest release** (later, optional): a GitHub Actions job builds the
  firmware on every push to main and attaches a merged `.bin` to a "latest"
  release on the public repo. The app downloads it and flashes with
  `esptool` (pip, no ESP-IDF needed). Useful on a PC without ESP-IDF.
- **Port picker**: lists COM ports via `pyserial`, marks the ones that look
  like the P4-NANO's USB, remembers the last one.
- **Monitor**: a simple serial log view (115200), so boot messages and
  errors are visible without a separate terminal. Closes the port before
  flashing.
- Paths to the IDF profile and the repo are in the app's settings with
  auto-detect, so nothing is hard-coded to one PC.

## 6. Build order from here

1. `filters.py` bottom cut + `preview.py` (needed to measure the cut).
2. GUI skeleton: file pane, queue, output bar, worker process; driven by
   simulated scans.
3. Preview pane.
4. Real data: first P4 scan (or a short VLP capture), compared with a Pi
   scan of the same room.
5. Calibration solve (roll, pitch) + `vlp_calibration.json` on SD +
   firmware embeds it in the header; bulk stamp for old scans.
6. LAZ writer, report pane, settings memory, desktop shortcut.
7. Firmware tab: pull, build + flash via ESP-IDF, port picker, monitor;
   later the CI release + esptool route.

## 7. Open questions

None blocking. Waiting on Leon: the real mount pitch (once the puck mount
is designed) and the bottom-cut angles (once measured).

## 8. Answers

### Batch 1 (Leon, 2026-12-06)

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
(CAD not done); the mount calibration scan solves roll and pitch, so a
rough starting value is enough.

### Batch 2 (Leon, 2026-12-06)

Pitch: CAD not done; offer rough 45° steps in a drop-down for now, real
value later. x/y offsets within 1–2 mm; the puck is centred on its physical,
not optical, centre along its spin axis. B1: one output folder he picks.
B2: ask, with a "do for all" option. B3: keep both returns. B4: yes, the cut
is on the puck's own spin. B5: embed the calibration in the scan file so old
and new scans batch-process. B6: his own software, opens PCD, E57 or LAZ.
B7: desktop shortcut for now for faster iteration.
