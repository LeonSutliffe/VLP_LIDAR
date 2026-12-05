# TPL on ESP32-P4-NANO: architecture outline (draft 1)

Status: **draft for discussion, 2026-12-05.** Nothing here is built yet.
Items marked **(Q)** wait on an answer from Leon; the full question list
is at the bottom.

## 1. The big idea

The Raspberry Pi + ROS2 stack does three jobs at once: drive the motor,
receive the lidar, and turn both into a point cloud live. The new design
splits that in two:

| Where | Job |
|---|---|
| **Scanner head (ESP32-P4-NANO)** | Run the motor, receive raw VLP-16 packets, read the angle, IMU and time, and write all of it **raw** to the microSD card with one shared clock. Show status, take commands from a phone. No point-cloud maths. |
| **PC tool (`tpl_process`, Python, Windows)** | Read the raw file afterwards, decode packets, give every point its own angle (deskew), apply calibration and mount offsets, write PCD / E57 / LAS. Later: SLAM. |

Why this works on a microcontroller: a VLP-16 in single-return mode sends
about 754 packets/s of 1206 bytes, so roughly **0.9 MB/s**. A 60 s sweep is
about 55 MB raw, which is about a tenth of today's PCD. Writing 1 MB/s to an
SD card over SDIO is easy for the P4; turning it into points live is not
needed.

Bonus: the old drift problem (angle samples stamped late, staircase
between polls) goes away by design, because every lidar packet and every
angle sample is stamped by the same clock on the same chip, and the
interpolation happens offline with all the data in hand.

## 2. Hardware blocks

```
             base (fixed)                         head (rotates)
 ┌─────────────────────────────┐      ┌──────────────────────────────────────────┐
 │ PSU ──► power to head (Q)   │      │  ESP32-P4-NANO                           │
 │ pancake stepper + MKS 42D/57D│◄RS485┤  UART1 ─ RS485 transceiver               │
 │  (closed loop, own encoder) │      │  RJ45 (10/100) ─────── VLP-16 Ethernet    │
 └─────────────────────────────┘      │  GPIO PPS + UART2 TX ─ (MAX3232?) ─ VLP GPS│
                                      │  SPI ─ IMU (Q)                           │
                                      │  SPI or MIPI-DSI ─ status display (Q)    │
                                      │  microSD (SDIO 3.0) ─ raw logs           │
                                      │  ESP32-C6 (on board) ─ WiFi to phone     │
                                      │  optional: MT6701 on the output (Q)      │
                                      └──────────────────────────────────────────┘
```

Board facts used here (Waveshare ESP32-P4-NANO): dual-core RISC-V 400 MHz,
32 MB PSRAM, 16 MB flash, 10/100 Ethernet RJ45, microSD on SDIO 3.0,
ESP32-C6 for WiFi 6 / BLE, MIPI-DSI and CSI connectors, about 28 GPIO on two
headers, 5 V in over USB-C or optional PoE.

Where the motor and driver sit (base or head) depends on the mechanics
**(Q5)**. The firmware does not care, as long as RS485 reaches the P4.

### Lessons carried over from the old hardware

- **RS485 receive on an ESP32 failed once before** (the ESP32-S2 era, see
  HANDOFF "Architecture pivot": a pure GPIO loopback still received
  nothing, so it was that board). Bring-up step 1 on the P4 is a UART
  loopback, then an RS485 echo, before any MKS code runs.
- **Never block forever on the motor link.** The FTDI hang of 2026-11-11 was
  a write stuck in the kernel. On the P4 every RS485 write and read gets a
  hard timeout, the header resync loop from `mks_driver.py` is kept, and a
  failed exchange is counted and reported, never waited on.
- Use the MKS **heartbeat protect** (0x98) so the motor stops on its own if
  the P4 crashes mid-sweep.

## 3. Time: one clock for everything

The P4's `esp_timer` (64-bit microseconds since boot) is the master clock.

1. **Motor angle**: each RS485 encoder read is stamped at the midpoint of
   request and reply. Target 100 Hz polling at 115200 baud (a read is
   about 10 bytes each way, about 1.7 ms on the wire), so far denser than
   today's 25 Hz.
2. **Lidar**: each UDP packet is stamped on arrival. Better still, see 3.
3. **PPS + NMEA into the VLP-16**: the P4 makes a 1 Hz pulse on a GPIO
   from a hardware timer and sends `$GPRMC` at 9600 baud right after it.
   The VLP then stamps every packet with microseconds-past-the-hour **in
   the P4's clock**, which is exact to the microsecond, unlike arrival
   time. Sources say the VLP GPS serial input is RS-232 level, so a small
   MAX3232 board may be needed; the PPS voltage needs checking in the
   interface-box manual. Keep the VLP's GPS/PPS wires.
4. **IMU**: sampled on its data-ready interrupt, stamped in the ISR.
5. Wall-clock date comes from the phone when it connects (or a real GPS
   later), only for file names and the NMEA date.

The PC tool reads the VLP position packets (port 8308) to confirm "PPS
locked" for the whole scan, and falls back to arrival stamps if not.

## 4. Firmware (ESP-IDF, C)

ESP-IDF rather than Arduino or MicroPython, because Ethernet, SDIO, the
C6 WiFi link (esp_hosted) and hard timers are all first-class there **(Q12)**.

```
firmware/tpl_head/
  main/               app_main: boot, start tasks, watchdog
  components/
    mks/              MKS SERVO42/57D protocol (port of mks_protocol.py +
                      the parts of mks_driver.py actually used), timeouts,
                      resync, heartbeat
    axis/             state machine: IDLE, HOMING, MOVING, SWEEPING,
                      STEP_STARE, STOPPING, FAULT; angle poller
    vlp_rx/           Ethernet up, UDP 2368 (data) + 8308 (position),
                      stamp, push to ring buffer; packet-rate + gap stats
    timesync/         PPS timer output + NMEA RMC writer
    imu/              SPI driver for the chosen IMU (Q)
    rawlog/           ring buffers in PSRAM -> SD writer (big aligned
                      writes), file open/close, crash-safe footer
    webui/            HTTP + WebSocket server on WiFi: phone page,
                      status stream, start/stop, settings, file download,
                      firmware update (OTA)
    display/          status screen (Q)
    settings/         settings + presets in NVS (JSON), calibration
                      counters (stale after 25 scans or 2 days)
```

### Tasks and cores

| Task | Core | Priority | Notes |
|---|---|---|---|
| `vlp_rx` | 1 | highest | must never drop a packet; only copies + stamps |
| `axis` (MKS poll + state machine) | 1 | high | 100 Hz loop, RS485 with timeouts |
| `timesync` | ISR + small task | high | PPS from gptimer, NMEA after edge |
| `imu` | 1 | high | ISR on data-ready, FIFO reads |
| `rawlog` | 0 | medium | drains rings, writes 64 KB blocks to SD |
| `webui`, `display`, `settings` | 0 | low | anything slow lives here |

Ring buffers sit in the 32 MB PSRAM: 8 MB for lidar is about 9 s of
headroom if the SD card stalls (cards do, for hundreds of ms).

### Scan flow

1. **Pre-checks** (refuse to start, with a reason on the phone and the
   display): VLP packets arriving, PPS locked in the VLP position packet,
   SD free space above the scan's estimated size, motor enabled and
   answering, calibration not stale (warn only).
2. Move to start angle, open the file, write the header (settings,
   firmware version, mount offsets, calibration ids).
3. Sweep (or step-and-stare), logging everything.
4. Stop, write the footer, close and `fsync`.
5. **Completeness check on the device** (an open item today): lidar gaps,
   angle coverage vs. requested range, RS485 errors, SD stalls, PPS lost.
   Shown as pass / warn on the phone and stored in the footer.

Both existing modes stay: continuous sweep (default, Leon's settings
5–195°, 60 s, 2 RPM, 5° edge margin) and step-and-stare.

### Raw file format (proposal)

**Recommendation: write a standard `.pcap` file.** Lidar packets go in
exactly as received (ports 2368 / 8308), and the head's own data goes in
as small UDP packets on a private port (say 2370) with a typed payload:
angle samples, IMU samples, events (sweep start/end, faults), and the
header/footer JSON. Every pcap record carries the P4 timestamp.

Why: VeloView and Wireshark open the scan with no custom tools, which
makes debugging easy, and the PC tool only needs a pcap reader plus a
parser for one private port. The alternative is a custom binary
container (slightly smaller, but nothing else can read it).

One scan = one folder: `YYYYMMDD_HHMMSS_<project>/scan.pcap` plus a small
`scan.json` summary written at close.

### Phone control

The P4 serves one self-contained web page (like today's GUI, rebuilt
small) over WiFi: live status (state, angle, packet rate, PPS lock, SD
free, temperature), start/stop/home/jog, sweep settings and presets, scan
list with download, firmware update. WiFi mode is **(Q10)**.

## 5. PC tool (`pc_tool/tpl_process`, Python)

Reuses code that already works in this repo:

- `scan_aggregator/pcd_writer.py`, `e57_writer.py`: output writers.
- `mount_calibration.py` + `scripts/calibration/*`: mount-angle
  calibration now runs on recorded data, no live ROS needed.
- `calibration_tracker.py`: staleness rule (25 scans or 2 days), now fed
  by scan.json files.
- VLP-16 packet decoding: new, small (per-firing timing from the VLP-16
  manual), with optional per-laser `db.xml` calibration (open item).

Pipeline: read pcap → split lidar / head records → build angle(t) from
encoder samples (or MT6701 if fitted) → decode each firing, compute its
exact time → interpolate the angle at that time → build the transform
(axis angle + mount_x/y/z + mount roll/pitch/yaw) → filter → write file.

Later, SLAM: export lidar + IMU in the form an offline package like
FAST-LIO or GLIM expects, using the shared timestamps.

## 6. Repo layout plan

```
firmware/tpl_head/     ESP-IDF project (new)
pc_tool/tpl_process/   offline processor (new, reuses Python above)
web/head_ui/           phone page served by the P4 (new)
docs/esp32p4/          this outline, wiring, bring-up checklist
ros2_ws/, web/, scripts/pi/   Pi system, left untouched as reference
```

## 7. Build order (each step testable on the bench)

1. P4 blink, Ethernet up, receive VLP packets, print packet rate.
2. UART loopback, then RS485 echo, then MKS `read version` and
   `read encoder`.
3. SD write speed test (sustained 2 MB/s with stalls logged).
4. Log VLP + angle to pcap; open it in Wireshark / VeloView.
5. PPS + NMEA into the VLP, confirm "PPS locked" in position packets.
6. Axis state machine: home, move, sweep, stop, heartbeat.
7. PC tool: pcap → PCD with deskew; compare with a Pi scan of the same room.
8. Phone web page, display, settings, completeness check.
9. IMU, OTA, then SLAM export.

## 8. Questions for Leon (batch 1)

Hardware
1. Which MKS board exactly: SERVO42D or 57D, RS485 version? Same 115200 baud and address 1 as now?
2. Which RS485 transceiver will sit on the P4: an auto-direction module, or one with a DE/RE pin?
3. Angle source: is the MKS's own encoder enough (direct drive, so motor angle = head angle), or do you want an MT6701 on the output too?
4. Pancake stepper: which model / step angle, and will the MKS still be closed-loop on it?
5. Mechanics: does the motor sit in the base and the whole head (P4 + VLP) turn? Does it ever need more than one turn (slip ring), or is 5–195° with a cable loop fine?
6. VLP-16: plugged straight into the P4's RJ45 through the interface box? Single return, 600 RPM, still 192.168.1.201?
7. OK to drive the VLP's GPS input (PPS + NMEA) from the P4? Do you have a MAX3232 or similar for the RS-232 level?
8. IMU: which one do you have or want (e.g. ICM-42688, BMI088, BNO085)?
9. Display: the 10.1" MIPI screen, a small SPI screen (e.g. 1.9" ST7789), or none? Any physical buttons (start/stop, e-stop)?
10. Power: what comes up from the base (voltage), and does the VLP (9–18 V) share it?

Software and workflow
11. Phone: should the P4 make its own WiFi hotspot in the field, join your home WiFi, or both?
12. Toolchain: ESP-IDF in C (recommended) OK? Is ESP-IDF or VS Code + the Espressif extension already on Leon_ProArt?
13. Getting scans off: pull the SD card, download over WiFi, or both?
14. Raw format: OK with pcap (opens in VeloView/Wireshark) as recommended?
15. Output from the PC tool: PCD only, or also E57 / LAS?
16. Keep step-and-stare mode, or continuous sweep only?
