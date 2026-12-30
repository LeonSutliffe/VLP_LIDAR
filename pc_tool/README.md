<img src="../branding/vlp_icon.svg" alt="" width="72" align="right">

# vlp_process (PC app)

Turns raw scans from the ESP32-P4 scanner (`scan.pcap`, format in
[`docs/esp32p4/RAW_FORMAT.md`](../docs/esp32p4/RAW_FORMAT.md)) into point
clouds, and updates/flashes the scanner head. Design:
[`docs/pc_tool/ARCHITECTURE.md`](../docs/pc_tool/ARCHITECTURE.md).

## Install on Windows (once)

```powershell
cd <your VLP_LIDAR checkout>\pc_tool
powershell -ExecutionPolicy Bypass -File install_windows.ps1
```

This makes a private Python environment in `pc_tool\.venv` (the default
Python, 3.15, is fine) and a **"VLP_LIDAR processor"** shortcut on the
desktop. The app is installed in editable mode, so after **Pull latest** in
the Firmware tab the app is up to date too (it offers a restart).

## Convert tab: scans in, clouds out

1. **Files** (left): browse to the SD card or wherever you copied scans.
   Scan folders show green with "(scan)".
2. Add scans to the **Queue**: double-click, select + "Add to queue", or drag
   folders from here or from Explorer. A parent folder adds every scan in it.
   Dropping folders on the desktop shortcut works too.
3. Tick **PCD / E57 / LAZ**, pick the output folder, press **Convert**.
   Files are named after the scan, which always includes the project
   (`0007_home_kitchen.laz`; older scans without it become
   `home_0007_kitchen.laz`). The project and scan name are also inside every
   file: `# project` / `# scan` lines in the PCD header, the LAZ system
   identifier and scan-info record, and the E57 description. If a file
   already exists you're asked: overwrite, save as `_2`, or skip, with "do
   this for all".
   The app remembers every scan it has converted (project + scan name, in
   `%APPDATA%\VLP_LIDAR\vlp_process\converted_scans.json`). Queueing one
   again marks it "converted before", and Convert asks: convert again, skip
   them, or cancel.
   After a run, it offers to move the raw scans into
   `<output folder>\raw files\<project>\<scan>\`. From another drive (the
   SD card) each scan is copied, every file is read back and checked, and
   only then is the original deleted; on the same drive it is a rename.
4. Click a scan to see a quick low-res **preview** and its info (turns,
   return mode, clock fit, which mount values it will use, the head's check).

Every turn of a multi-turn scan is kept, spin-up and spin-down included.
Dual-return scans keep both returns.

### Mount values and calibration

- The **Mount** row holds the values used when a scan carries no
  calibration: pitch (drop-down in 45° steps until the real mount is
  designed), roll, and the puck's x/y/z offset on the head.
- A **calibration scan** (flagged on the phone page) is solved instead of
  converted: the app finds roll and pitch, starting from the Mount row
  (it searches ±25°). Right-click the row to:
  - **Write calibration to SD card**: puts `vlp_calibration.json` on the
    card's root. The head copies it into every scan from then on, so those
    scans always process with the right values, old or new.
  - **Stamp calibration onto scans in the queue without one**: writes the
    same file into older scan folders.
  - **Use solved pitch/roll as app default**.
- The "Mount from" column says where each scan's values come from:
  embedded in the scan, a file in the scan folder, or the app settings.

### Level to floor

**Level to floor** (next to the formats, on by default) fixes a tripod that
wasn't quite level. Before converting, a quick low-res pass finds the floor:
the lowest large flat surface below the scanner within 8° of level (so a
table top under the scanner isn't mistaken for it). The whole cloud is then
turned by that tilt so the floor comes out flat. The origin stays on the
head's turning axis and the heading is kept; nothing is moved or cut. The
status column says how much it tilted ("levelled 1.84°"), or why it left the
cloud alone (no floor in view, or a slope steeper than 8°). The tilt also
goes in `process_report.json` and the LAZ/E57 metadata. The preview is
levelled the same way when it's ticked. CLI: `--no-level` to turn it off.

### Bump check (did the tripod move?)

Every full turn of the head sees the whole room, so while a scan converts
the app keeps a thinned copy of the first and the last full turn and lines
the last one up with the first. If the scanner was knocked partway
through, the status turns orange ("⚠ tripod moved: 15 mm, 0.20°"), a
pop-up lists those scans when the batch ends, and hovering the status
shows the shift in x/y/z, tilt and twist. The numbers are also in
`process_report.json` and the LAZ/E57 scan info under `bump_check`.
It needs at least 2 full turns. It warns above 10 mm or 0.1°
(`WARN_SHIFT_MM` / `WARN_ROTATION_DEG` in `bumpcheck.py`); these are first
guesses, to be tuned on real scans.

### Bottom cut

Under the preview, tick **Show bottom-cut window** and adjust the two
puck-azimuth angles: points the cut would remove turn red. Once you've found
the values that cover just the base/tripod, they get hard-coded in
`vlp_process/filters.py` (`BOTTOM_CUT_START_DEG`, `BOTTOM_CUT_END_DEG`).
Until then nothing is cut.

## Firmware tab

- **Pull latest**: `git pull --ff-only` on the checkout (refuses if you have
  local edits and lists them). Needs Git for Windows on PATH.
- **Build + flash**: builds `firmware/vlp_head` with your ESP-IDF
  (auto-detects `C:\Espressif\tools\Microsoft.v*.PowerShell_profile.ps1`)
  and flashes the chosen COM port. First build takes a few minutes.
- **Monitor**: shows the head's serial log (closes before flashing).

## Command line

Still there for batch runs and tests:

```powershell
vlp-process E:\home -f pcd,laz -o D:\Clouds        # every scan under E:\home
vlp-process E:\home\20261206_101500 -f e57          # one scan, output next to it
vlp-process scan.pcap --mount mount.json            # mount values when the scan has none
```

## Tests

`python -m pytest tests` (simulated box-room scans in the exact firmware
format: decode, clock fit, deskew, bottom cut, mount sources, calibration
solve from a 45° guess, LAZ/PCD/E57 output, and the window converting a
queue offscreen). `python -m vlp_process.sim scan.pcap` writes a simulated
scan to try the app with.
