# VLP_LIDAR on ESP32-P4-NANO: architecture outline (draft 5)

Status: **draft for discussion, updated 2026-12-06** with Leon's answers to
question batches 1–3. Nothing here is built yet. Items marked **(Q)** wait on an
answer; open questions are at the bottom.

## 1. The big idea

The Raspberry Pi + ROS2 stack drives the motor, receives the lidar and
builds the point cloud live, all at once. The new design splits that in two:

| Where | Job |
|---|---|
| **Scanner (ESP32-P4-NANO)** | Spin the head one full turn, receive raw VLP-16 packets, read the motor encoder, stamp everything with one clock, write it **raw** to microSD. One button, one status indicator, phone page over WiFi. No point-cloud maths. |
| **PC tool (`vlp_process`, Python, Windows)** | Read the raw file afterwards, decode packets, give every point its own angle (deskew), apply calibration and mount offsets, write **PCD, E57 or LAS** (user's choice). |

Data rates (VLP-16, 1206-byte packets):

| VLP return mode | Packets/s | Raw rate | 60 s scan |
|---|---|---|---|
| Single (strongest or last) | ~754 | ~0.9 MB/s | ~55 MB |
| Dual | ~1508 | ~1.8 MB/s | ~110 MB |

Both are easy for the P4's SDIO microSD. Both modes are supported; the mode
is set on the VLP through its HTTP API from the phone page (same calls as
`vlp16_config/sensor_client.py` today) and recorded in the scan header.

## 2. What the scan is now

Decided 2026-12-05:

- **Continuous rotation, always a full 360°.** No sweep range, no back-and-
  forth, no edge margin, no step-and-stare.
- **No homing.** Start from wherever the head is, as long as the MKS reports
  no stall. Angle 0 of a scan = the encoder reading at start.
- The PC tool works in "angle since scan start", so a missing home is fine.
- A full turn means the VLP sees every direction twice (front and back of
  its spin). That overlap is exactly what mount calibration needs, so the
  mount calibration can run on any normal scan.

Scan sequence:

1. **Pre-checks** (if one fails, indicator shows the fault and the phone
   says why): VLP packets arriving, SD card present with room for the scan,
   MKS answering, enabled and not stalled, calibration staleness (warn only,
   25 scans or 2 days).
2. Open the file, write the header (settings, return mode, firmware version,
   mount offsets, calibration ids, start encoder count).
3. Start rotation at the RPM set on the phone (MKS speed mode, 0xF6) with a gentle ramp.
   Logging starts **before** motion, so the ramp is recorded too.
4. Keep turning until the scan duration set on the phone has passed,
   then ramp down. RPM x duration may be several turns; that is fine. The
   phone warns if the settings give less than one full turn.
5. Write the footer, close and `fsync`.
6. **Completeness check on the device**: lidar packet gaps, angle covered
   vs 360°, RS485 errors, SD stalls, speed steadiness. Result goes to the
   indicator (pass / warn), the phone, and `scan.json`.

## 3. Hardware

```
 ┌───────────────────────── scanner ─────────────────────────────┐
 │ drill battery ─ 12 V regulator ─┬ VLP-16 (via interface box)                       │
 │                                 ├ MKS 42D ─ thin NEMA17         │
 │                                 └ 12→5 V buck ─ ESP32-P4-NANO   │
 │                                                                │
 │ ESP32-P4-NANO                                                  │
 │   RJ45 10/100 ───────────────── VLP-16 Ethernet (direct)       │
 │   UART1 TX/RX + RTS ── MAX3483 (DE/RE) ── RS485 A/B ── MKS 42D │
 │   GPIO ── scan button (to GND, internal pull-up)               │
 │   GPIO ── button LED (common +, R/G/B active low)              │
 │   microSD (SDIO 3.0) ── raw scans                              │
 │   ESP32-C6 (on board) ── WiFi: hotspot + home network          │
 └────────────────────────────────────────────────────────────────┘
```

- **MKS SERVO42D**, address 1, 115200 baud, closed-loop mode as today.
- **MAX3483** is a 3.3 V part, so it wires straight to the P4. Its DE and
  /RE pins tie together to one GPIO driven as the UART's RTS, and ESP-IDF's
  `UART_MODE_RS485_HALF_DUPLEX` switches direction in hardware, with no
  software timing.
- Everything (battery, VLP, P4, MKS) rides on the turning part; the motor
  shaft is fixed to the base. No slip ring, no cables to the base.
- Optional, cheap: a resistor divider from the battery to a P4 ADC pin so
  the phone and pre-check can show battery level and refuse to start a
  scan on a nearly flat pack.
- **No GPS/PPS wiring, no IMU, no display.** See section 4 for why GPS isn't
  needed.

### Lessons carried over

- **RS485 receive on an ESP32 failed once before** (ESP32-S2 era, HANDOFF
  "Architecture pivot"). Bring-up step 1 is a UART loopback, then the
  MAX3483, then MKS `read version`, before anything else.
- **Never block forever on the motor link** (the FTDI hang of 2026-11-11).
  Every RS485 exchange has a hard timeout, the header-resync loop from
  `mks_driver.py` is kept, and errors are counted, never waited on.
- Use the MKS **heartbeat protect** (0x98) so the motor stops by itself if
  the P4 crashes mid-scan.

## 4. Time and angles without GPS

The Pi didn't use GPS either: it stamped packets when they arrived
(`gps_time: false` in `vlp16.yaml`). The P4 does better without extra
parts:

- Every UDP packet is stamped on arrival with `esp_timer` (microseconds,
  same clock as everything else). The cable is direct, so arrival jitter is
  small.
- Every packet also carries the VLP's **own** microsecond timestamp from its
  free-running internal clock. That clock is very smooth but not tied to
  the P4.
- The PC tool fits a straight line from VLP time to P4 time over the whole
  scan, using the earliest arrivals (the packets that weren't delayed). That
  gives every laser firing a P4 time far more precise than arrival stamps
  alone, and needs no GPS wiring.
- Motor angle: the MKS cumulative encoder (0x31, 16384 counts per turn,
  no wrap problem with continuous rotation) is read at about **100 Hz**,
  each read stamped at the midpoint of request and reply.
- Each firing's angle is interpolated from those samples. At constant speed
  this is very accurate.

GPS/PPS stays possible later (keep the VLP's wires) if SLAM or real time
of day ever matters.

## 5. Firmware (ESP-IDF, C)

```
firmware/vlp_head/
  main/               app_main: boot, start tasks, task watchdog
  components/
    mks/              MKS 42D protocol (port of mks_protocol.py and the
                      parts of mks_driver.py we use): speed mode, stop,
                      read cumulative encoder, read stall, release stall,
                      enable, heartbeat; timeouts + resync
    axis/             states: IDLE, PRECHECK, SPINUP, SCANNING, SPINDOWN,
                      DONE, FAULT; 100 Hz encoder poller
    vlp/              Ethernet up; UDP 2368 (data) + 8308 (position);
                      stamp, push to ring; packet rate + gap stats;
                      reads the VLP's return mode for the scan header
    rawlog/           PSRAM rings -> SD writer (64 KB aligned writes),
                      pcap format, crash-safe footer, scan.json
    ui_button_led/    button: press = start a scan, hold = release stall;
                      LED blink patterns (was: WS2812 ring; replaced
                      by the lit button, 2026-12-06)
    webui/            HTTP over WiFi: the small phone page + a JSON API
    netcfg/           WiFi: own hotspot + join home WiFi (AP+STA)
    settings/         settings in NVS; calibration counters
```

### Tasks and cores

| Task | Core | Priority | Notes |
|---|---|---|---|
| `vlp` receive | 1 | highest | only copies + stamps, never blocks |
| `axis` | 1 | high | 100 Hz loop, RS485 with timeouts |
| `rawlog` | 0 | medium | drains rings, writes to SD |
| `webui`, `netcfg`, `ui_button_led`, `settings` | 0 | low | anything slow lives here |

Ring buffers sit in the 32 MB PSRAM: 16 MB for lidar is about 9 s of
headroom at dual return if the SD card stalls.

### Raw file format: pcap

Lidar packets go in exactly as received (ports 2368 / 8308). The scanner's
own data goes in as small UDP packets on a private port (2370) with a typed
payload: encoder samples, events (start, spin-up done, 360° reached,
faults), and the header/footer JSON. Every record carries the P4 timestamp.
VeloView and Wireshark open it directly; the PC tool needs only a pcap
reader plus a parser for port 2370.

One scan = one folder on the SD card:
`<project>/<scan name>/scan.pcap` + `scan.json` (summary written at close).
Date and time come from the phone when it connects (or NTP on home WiFi);
until then the P4 uses a running scan number.

### No phone needed to scan

Settings (project name, scan name, RPM, duration) are saved in NVS the
moment they are set. After that the phone is optional: pressing the
onboard button starts the next scan with the saved settings. If no scan
name was entered, the scan is named by date/time or a running number.
Losing WiFi mid-scan changes nothing; the scan runs until its time is up.

### Phone page (kept deliberately small)

Served by the P4, one self-contained HTML file. It does only this
(Leon, 2026-12-06):

- set the **project name** (scan folders go under it)
- **name** the next scan (default: date + time)
- **calibrate** the system = run a **mount-offset calibration scan**
  (fixed: one turn at 2 RPM = 30 s, flagged `calibration` in scan.json). When
  it finishes, the phone page downloads a thinned copy (about 1 in 20
  packets, ~1.5 MB), works out roll and pitch itself (`main/calib.js`, a port
  of the PC solver, in a Web Worker) and shows the result; **Accept** saves
  `vlp_calibration.json` on the SD card through the head, which resets the
  staleness count. No SD card swap. If the page is closed or the solve
  fails, the scan is still on the card and the PC tool solves it as before
  (2026-12-27, Leon).
- enter **RPM** and **scan duration**
- **release stall** (MKS 0x3D)
- **start / stop** a scan

- **Settings menu**: one extra button, **encoder calibration** (MKS
  0x80). It first shows a warning popup: *disconnect the base before
  running this, the motor must turn freely*. Only runs after the user
  confirms.

Plus one status line so the buttons make sense (ready / scanning / fault +
reason). No scan list, no downloads, no settings pages: scans save straight
to SD. Return mode (single/dual) is set on the VLP's own web page for now.
Firmware updates go over WiFi (phone page Settings → Firmware update, or the
PC app's Firmware tab), see BRINGUP.md "WiFi firmware updates". The flash has
two 4 MB app slots; a new build boots on trial and the bootloader goes back to
the old one if it crashes or never gets WiFi up within 20 s. Updates are
refused while scanning, and until the hotspot password has been changed from
the default (which is public in this repo).

## 6. PC tool (`pc_tool/vlp_process`, Python)

Reuses code that already works in this repo:

- `scan_aggregator/pcd_writer.py`, `e57_writer.py` as the writers; LAS
  added (via `laspy`).
- `mount_calibration.py` and `scripts/calibration/*`: mount calibration now
  runs on recorded scans.
- `calibration_tracker.py`: staleness rule, fed by `scan.json` files.
- VLP-16 decoding: new and small (firing timing from the VLP-16 manual,
  single and dual return), optional per-laser `db.xml` calibration.

Pipeline: read pcap → split lidar / scanner records → fit VLP clock to P4
clock → build angle(t) from encoder samples → decode each firing and its
time → interpolate angle → transform (head angle + mount x/y/z +
roll/pitch/yaw) → filter → write PCD / E57 / LAS.

Runs on Windows (Leon_ProArt). Command line first, simple GUI later.

## 7. Repo layout

```
firmware/vlp_head/     ESP-IDF project (new)
pc_tool/vlp_process/   offline processor (new, reuses Python above)
web/head_ui/           phone page served by the P4 (new)
docs/esp32p4/          this outline, wiring, bring-up checklist
ros2_ws/, web/, scripts/pi/   Pi system, kept for reference
```

## 8. Build order (each step testable on the bench)

1. Install ESP-IDF on Leon_ProArt; P4 blink; Ethernet up; print VLP
   packet rate.
2. UART loopback, then MAX3483 echo, then MKS `read version` and
   cumulative encoder.
3. SD sustained-write test at 2 MB/s with stalls logged.
4. Log VLP + encoder to pcap; open it in Wireshark / VeloView.
5. Axis states: pre-check, spin-up, 360°, spin-down, heartbeat, stall.
6. PC tool: pcap → PCD with clock fit + deskew; compare with a Pi scan of
   the same room.
7. Button + indicator, phone page, completeness check, E57/LAS.

## 9. Answers so far (batch 1, 2026-12-05)

MKS 42D, addr 1, 115200 · MAX3483 with DE/RE · MKS encoder is enough ·
generic thin NEMA17, closed loop · VLP direct to P4, single and dual return
· no GPS wiring · no IMU, terrestrial only · no display; one button + one
status indicator · 12 V in for VLP and MKS, 5 V buck for the P4 · WiFi
hotspot and home network · ESP-IDF (not installed yet) · save straight to
SD · pcap OK · PCD, E57 and LAS all optional outputs · continuous 360°,
no homing, no angle choice.

Batch 2 (2026-12-06): everything rides on the turning part, motor shaft
fixed to the base · indicator undecided, maybe a WS2812 ring · button =
press to start, nothing else · RPM and duration set on the phone · install
ESP-IDF on Leon_ProArt: yes (v5.5.x, in progress) · phone page trimmed to
project name, scan name, calibrate, RPM, duration, release stall,
start/stop.

Batch 3 (2026-12-06): keep turning until the duration is up ·
"calibrate" = mount-offset calibration; encoder calibration is a separate
settings-menu button with a "disconnect the base" warning · 12 V from a
drill battery through a 12 V regulator · phone not needed once settings
are saved; the onboard button starts the next scan.

2026-12-06: calibration scan is one turn at **2 RPM (30 s)** (smoother on
the stepper); code goes straight onto main.

2026-12-06 (later): the indicator is the **start button's own LED**
(common positive, active-low GPIOs, blink patterns per state) instead of a
WS2812 ring. **Holding the button 1.5 s releases a stall**; a short press
still starts a scan. See WIRING.md.

2026-12-07: **Advanced settings** on the phone page (Settings → Advanced:
motor driver): working current (max 3000 mA), holding current %, microstep,
microstep interpolation, work mode (SR_OPEN / SR_CLOSE / SR_vFOC),
overcurrent protection (all saved in the MKS driver itself), plus the
scanner's own acceleration and spin direction (saved on the P4). Only while
idle; only changed values are written.

## Code as built (first version, 2026-12-06)

The firmware is one ESP-IDF component (`firmware/vlp_head/main/`) rather than
the split listed in section 5: `mks.c`, `vlp_rx.c`, `rawlog.c`, `scan.c`,
`io.c` (button, indicator, battery), `webui.c` + `index.html`, `settings.c`.
Pins: `WIRING.md`. File format: `RAW_FORMAT.md`. First power-up:
`BRINGUP.md`. PC tool: `pc_tool/` (tested on simulated scans).

## 10. Open questions

None blocking. Still to decide later: the status indicator hardware
(maybe a WS2812 ring), and whether to add battery voltage sensing.
