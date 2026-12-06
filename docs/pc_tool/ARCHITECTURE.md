# vlp_process: PC processing app, architecture outline (draft 2)

Status: **draft for discussion, 2026-12-06.** A first working command-line
version already exists in `pc_tool/vlp_process` (pcap → PCD/E57/LAS, tested on
simulated scans; see section 4). This outline is the plan for growing it. Items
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
nominal orientation on the head is part of `R_mount`; the code defaults to
the Pi values (roll 90°, pitch 135°, yaw 0°) **(Q10)**.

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

## 4. Code: what exists and what gets added

Built on the existing package (no parallel package). **Exists now** (commit
4a3b5ce, 5 passing pytest tests on simulated box-room scans):

| Module | Does |
|---|---|
| `pcapio.py` | pcap reader, split by port, tolerates a truncated tail |
| `records.py` | port-2370 records (header, encoder, events, footer, battery) |
| `vlp16.py` | decode single + dual return, per-firing times (nominal laser table) |
| `clockfit.py` | lower-envelope fit of VLP clock to P4 clock |
| `transform.py` | mount (roll/pitch/yaw + x/y/z) then head rotation about z, same conventions as the Pi |
| `pipeline.py` | load → fit → deskew (linear angle interpolation) → transform, min/max range |
| `writers/` | PCD, E57 (ported from the Pi), LAS (hand-written) |
| `sim.py` | simulated scans in the exact firmware format |
| `cli.py` | `vlp-process <scan> -f pcd,e57,las --mount mount.json` |

Mount defaults are the old Pi values (roll 90°, pitch 135°, yaw 0°).

**To add** (each one small and separately testable):

| New module | From section |
|---|---|
| `filters.py` filter chain (self-hit mask, dual-return choice, overlap trim, edge points, outliers, voxel) | 3.6 |
| `calib_xml.py` per-laser table from `db.xml` / `VLP-16.xml` into `vlp16.py` | 3.2 |
| `mount_calib.py` (port of the Pi's `mount_calibration.py`) + `calib_store.py` history and staleness | 3.7 |
| `report.py` scan report + top-down PNG preview | 3.9 |
| `project.py` + `import` command: SD → project folder, project settings | 5 |
| Angle(t): PCHIP option beside linear, encoder-gap report | 3.4 |
| Clock fit: hour-rollover unwrap check, residual/drift in the report, fallback | 3.3 |
| `gui/`, viewer, registration | depends on Q1, Q4, Q5 |

Tests stay on `sim.py`: extend it with a mount offset, speed wobble, clock
drift, encoder dropouts and a hour rollover, and check each new step gets
the room back.

## 5. Command line (planned growth)

Today: `vlp-process <scan> [-f pcd,e57,las] [-o out] [--mount mount.json]`.
Planned subcommands, keeping today's form working as the default:

```
vlp-process import  E:\                      # copy new scans off the SD card into the project folder
vlp-process process <project> [<scan>...]    # raw -> point cloud with project settings
vlp-process calibrate <project> <scan>       # solve mount offsets from a calibration scan
vlp-process report  <project> <scan>
vlp-process view    <file or scan>           # optional, needs open3d
```

## 6. Windows / Python

- The core needs only numpy (scipy optional) and runs on any Python 3.10+.
- Open3D (viewer, outlier removal, registration) has **no Python 3.15
  wheel yet** (0.20.0 ships cp310–cp314, checked 2026-12-06), so install
  with `py -3.13 -m pip install -e pc_tool` as the README already says,
  ideally in its own venv so it doesn't touch the ESP-IDF one.

## 7. Build order from here

1. Run the existing tool on a real capture (first P4 scan, or a short VLP
   capture) and compare with a Pi scan of the same room.
2. Filters + scan report.
3. Mount-offset calibration on simulated, then real calibration scans.
4. Per-laser calibration file, if one exists (Q6).
5. Import from SD + project folders (Q2, Q3).
6. GUI / viewer / registration depending on Q1, Q4, Q5.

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
10. How the puck sits on the head: confirm the Pi mount values (roll 90°, pitch 135°) still describe it, and the direction of turn.
