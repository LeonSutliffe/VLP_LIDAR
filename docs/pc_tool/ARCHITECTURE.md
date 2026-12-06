# vlp_process: PC processing app, architecture outline (draft 1)

Status: **draft for discussion, 2026-12-06.** Nothing is built yet. Items
marked **(Q)** wait on an answer from Leon; the questions are at the bottom.
Companion to `docs/esp32p4/ARCHITECTURE.md` (the scanner head firmware).

## 1. Job

The head records **raw** data only. This app turns a recorded scan into a
point cloud on Leon's Windows PC (Leon_ProArt):

```
SD card  ->  import  ->  decode  ->  time fit  ->  deskew  ->  calibrate  ->  filter  ->  export
(scan.pcap,             VLP-16    VLP clock to   per-firing   mount offset  range, self,  PCD / E57 / LAS
 scan.json)             packets   P4 clock       head angle   + db.xml      outliers ...
```

Plus three jobs that work across scans: **mount-offset calibration** (from a
calibration scan), **calibration staleness** (25 scans or 2 days), and,
if wanted, **registration** of several scans into one model **(Q5)**.

## 2. Inputs (from the head firmware)

One scan = one folder: `<project>/<scan name>/scan.pcap` + `scan.json`.

| pcap UDP port | Content | Rate |
|---|---|---|
| 2368 | VLP-16 data packets, 1206 B, as received | ~754/s single, ~1508/s dual |
| 8308 | VLP-16 position packets (VLP clock status) | ~1/s |
| 2370 | Head records: header JSON, encoder samples, events, footer JSON | encoder ~100 Hz |

Every pcap record carries the P4 arrival time (`esp_timer`, µs). The
port-2370 payload format is defined once, in a small shared spec
(`docs/esp32p4/head_records.md`, to write alongside the firmware) so the C
writer and the Python reader can't drift apart. A version number in the
header record lets the reader refuse files it doesn't understand.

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
- Optional per-laser corrections from a calibration XML (`db.xml` /
  VeloView `VLP-16.xml`): vertical angle, rotational correction, distance
  offset, vertical/horizontal offset. Default = the nominal table **(Q6)**.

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
along the turning axis. Mount `x, y, z` come from CAD; `roll, pitch` (and
anything else the geometry can see) come from calibration (3.7). The puck's
nominal orientation on the head (spin axis horizontal or tilted) is part of
`R_mount` **(Q10)**.

### 3.6 Filters (each one optional, settings saved per project) **(Q7)**
1. Drop empty returns (range 0) and min/max range.
2. **Self-hit mask**: points from the scanner body/tripod (a box or
   cylinder around the origin, plus a "below the tripod" cone).
3. Dual return: keep strongest, last, or both; drop the duplicate when both
   returns are the same point.
4. Overlap handling: a full turn sees every direction twice (front and back
   of the VLP's spin), and duration may give several turns **(Q9)**.
5. Mixed-pixel / edge points (range jumps between neighbouring firings).
6. Statistical outlier removal.
7. Voxel downsample (e.g. 5 mm) for smaller exports.

### 3.7 Mount-offset calibration
- Input: a scan flagged `calibration` in `scan.json` (one turn at 2 RPM,
  30 s, fixed settings set on the head).
- Method: because each direction is seen twice, the same wall/floor shows up
  in both halves of the turn. Solve the mount angles (and refine x/y/z if
  CAD is off) that make the two halves agree: plane-based first (reuse
  `mount_calibration.py`: `find_best_plane`, `plane_fit_rms`,
  `compass_search`), then a point-to-plane ICP-style check between halves.
- Known limit carried over from the Pi work: a rotation that equals turning
  the whole scan about the base axis can't be seen from geometry, so that
  term is fixed at 0 (it only rotates the whole scan).
- Output: `calibration/<date>_<scan>.json` with the solved values, residual
  before/after, and the scan it came from.
- Which calibration applies to a scan: the newest calibration recorded
  **before** that scan (by time, falling back to scan number). Staleness
  rule (25 scans or 2 days) is reported in the scan report, not enforced.

### 3.8 Export
- **PCD** binary: reuse `pcd_writer.py` (fast).
- **E57**: reuse `e57_writer.py` (pure numpy, already handles large scans);
  `pye57` as a reader for tests.
- **LAS 1.4** via `laspy` (point format 6 or 7 with RGB, intensity, return
  number, GPS time = P4 time, scanner channel; scale 0.1 mm).
- Fields: x, y, z, intensity, plus optional ring, return type, time, head
  angle (PCD/LAS keep them; E57 keeps what the standard allows).
- Colour **(Q8)**: intensity always; optional colour ramp by intensity or
  height baked into RGB for viewers that don't colour by scalar.

### 3.9 Scan report
Each processed scan gets `report.json` (+ a short text summary printed):
packets, gaps, return mode, clock fit residual/drift, angle covered, speed
steadiness, encoder gaps, points kept per filter, calibration used and its
age, export file sizes, processing time. A quick top-down PNG preview is
cheap to add.

## 4. Code layout

```
pc_tool/vlp_process/
  pyproject.toml          deps: numpy, scipy, laspy; optional: open3d, pye57
  src/vlp_process/
    io/pcap.py            pcap reader, split by port
    io/head_records.py    port-2370 parser (header, encoder, events, footer)
    vlp16/decode.py       packets -> returns (single + dual), firing times
    vlp16/calib_xml.py    db.xml / VLP-16.xml per-laser table
    timing/clock_fit.py   VLP clock -> P4 clock, hour unwrap
    axis/angle.py         encoder samples -> angle(t), gap report
    geometry.py           mount + head transform
    filters.py            the filter chain in 3.6
    calibration/mount.py  ported from scan_aggregator/mount_calibration.py
    calibration/store.py  calibration history + staleness (from calibration_tracker.py)
    export/pcd.py         from scan_aggregator/pcd_writer.py
    export/e57.py         from scan_aggregator/e57_writer.py
    export/las.py         laspy
    project.py            project/scan folders, settings, import from SD
    report.py
    cli.py                `vlp-process ...` entry point
    gui/                  later, see (Q1)
  tests/
    synth.py              synthetic scan generator: fake room -> pcap
    test_*.py             decode, clock fit, deskew, calibration round trip
```

The synthetic generator is the main test tool: it builds a known room,
"scans" it with a chosen mount offset, clock drift and speed wobble, writes
a pcap in the head's exact format, and the tests check the pipeline gets
the room back. That lets the PC tool be built and tested **before** the
firmware exists, and later doubles as the spec the firmware must match.

## 5. Command line (first cut)

```
vlp-process import  E:\                      # copy new scans off the SD card into the project folder
vlp-process process <project> [<scan>...]    # raw -> point cloud with project settings
          --format pcd,e57,las  --return strongest|last|both
vlp-process calibrate <project> <scan>       # solve mount offsets from a calibration scan
vlp-process report  <project> <scan>
vlp-process view    <file or scan>           # optional, needs open3d
```

## 6. Windows / Python

- Leon_ProArt's default Python is 3.15. **Open3D has no 3.15 wheel yet**
  (0.20.0 ships cp310–cp314, checked 2026-12-06); numpy, scipy and laspy
  are fine on 3.15. Plan: the tool runs in its own venv on **Python 3.13**
  (already installed for ESP-IDF), created by a one-line setup script, so
  the optional viewer/registration parts work.
- Installed with `pip install -e pc_tool/vlp_process` in that venv; a
  desktop shortcut / `.bat` later if there's a GUI.

## 7. Build order

1. Synthetic scan generator + pcap/head-record reader (format agreed with the firmware).
2. VLP-16 decode (single, dual) checked against a real VLP capture
   (VeloView sample or a 10 s capture from Leon's puck via the Pi or PC).
3. Clock fit + angle(t) + geometry → PCD from a synthetic scan.
4. Filters, LAS, E57, report.
5. Mount-offset calibration on synthetic, then real calibration scans.
6. Import from SD, project settings.
7. GUI / viewer / registration, depending on the answers below.

## 8. Open questions, batch 1

See the thread "Outline the PC processing app"; answers get folded in here.

1. GUI or command line?
2. How scans get from the SD card to the PC.
3. Where projects live on the PC and whether raw pcaps are kept forever.
4. Viewer: own viewer or CloudCompare?
5. Registration of several scans: needed? automatic or in CloudCompare?
6. Per-laser calibration file for the VLP-16: do you have one?
7. Which filters matter.
8. Colour: intensity only?
9. More than one turn: keep everything or trim?
10. How the puck sits on the head.
