# VLP_LIDAR bring-up checklist (ESP32-P4-NANO)

Do these in order; each step only needs what the step before proved.

## 0. Build and flash

Open the **IDF_v5.5.6_Powershell** shortcut, then:

```powershell
cd <your clone>\VLP_LIDAR\firmware\vlp_head
idf.py set-target esp32p4      # first time only
idf.py build
idf.py -p COM5 flash monitor   # your COM port; Ctrl+] leaves the monitor
```

The first lines of the log show the **chip revision**. If the build refuses
to boot with a revision error, run `idf.py menuconfig` → Component config →
Hardware Settings → Chip revision, and pick the revision the log printed.

Pins and options live in `idf.py menuconfig` → **VLP_LIDAR**.

### WiFi firmware updates

The partition table has two app slots (`partitions.csv`). Boards flashed
before WiFi updates existed have the old single-slot table, so they need
**one** USB flash of this firmware (`idf.py -p COMx flash`, or the PC app's
**Build + flash**). That rewrites the bootloader, partition table and app;
saved settings (NVS at 0x9000) stay where they were, so nothing is lost. No
need to delete `sdkconfig`: the fall-back option switches itself on.

After that, no cable:

1. Optional but wise: phone page → Settings → change the **hotspot
   password** (the default `vlplidar1` is public in this repo), restart,
   rejoin with the new one.
2. Either the PC app's Firmware tab → **Build + update over WiFi** (scanner
   address 4.3.2.1 on its hotspot, or its home WiFi address), or phone
   page → Settings → Firmware update → pick `build/vlp_head.bin`.
3. The scanner checks the file (must be a `vlp_head` build for this chip,
   with a valid checksum), writes the spare slot, restarts on it. If the new
   firmware crashes or can't start WiFi within 20 s, the next restart goes
   back to the old one and the page says so. The status line shows the
   running build (git commit) next to the version.

Refused while a scan or encoder calibration runs; the button and phone can't
start a scan during an update.

## 1. Board alone (nothing wired)

Expect in the log: `settings: ok`, `SD card` (ok if a FAT32 card is in),
`Ethernet / VLP-16: ok`, `motor driver` (warns "MKS not answering" — fine
for now), `WiFi / phone page: ok`.

- **WiFi**: join the `VLP_LIDAR` hotspot (password `vlplidar1`) and open
  http://4.3.2.1 (most phones open it by themselves as a WiFi sign-in page). If WiFi fails to start, the on-board ESP32-C6 may need
  its esp_hosted slave firmware updated to match; scanning still works via
  the button meanwhile.
- **SD card** must be **FAT32** (cards over 32 GB come as exFAT; reformat).

## 2. RS485 to the MKS

1. Wire the MAX3483 per `WIRING.md`. Power the MKS from 12 V.
2. Reboot: the log should say `MKS answering, microstep 128`.
3. If not: swap A/B; check DE/RE are tied together to GPIO6; check the MKS
   is in a bus (serial) work mode, address 1, 115200 baud, MB_RTU off.
   (The first ESP32 attempt failed exactly here, on a faulty board, so a
   loopback test with TX wired to RX is the fallback check.)

## 3. VLP-16

Plug the VLP into the RJ45. The phone page should show ~754 lidar packets/s
(single return) or ~1508 (dual).

To switch between single (strongest) and dual return: phone page → Settings →
**Lidar return mode**. The head sends the VLP-16's own web commands
(`POST /cgi/setting returns=Strongest|Dual`, then `/cgi/save`) to the address
its data packets come from (192.168.1.201 by default, menuconfig
`VLP_PUCK_IP` before any packet arrives), checks the mode byte in the next
packets, then saves it in the puck. Refused while scanning. The "Puck is on"
line always shows what the packets say, so a mode changed elsewhere (e.g.
VeloView) still shows correctly. Not yet tried on the real puck: if it fails,
the phone shows the HTTP code; try the same with curl from a PC on
192.168.1.x.

### Resting between scans

Phone page → Settings → **Between scans** has two switches, both on by
default:

- **Rest the lidar**: after 60 s with no scan (menuconfig
  `VLP_PUCK_REST_AFTER_S`) the head sends `rpm=0` to `/cgi/setting`. Per the
  VLP-16 manual that stops the motor and turns the lasers off. It is never
  saved in the puck (no `/cgi/save`), so a power cycle of the puck always
  brings it back spinning. Any start (phone, button, calibration) sends the
  puck's own rpm back (read from `/cgi/settings.json` before resting, default
  600) and waits, up to 30 s, until `/cgi/status.json` shows the motor within
  5 % and data flows; only then is the file opened. The return mode switch
  wakes it first too. If the head restarts while the puck rests, it finds
  rpm 0 at boot and wakes it. While resting, the head asks `/cgi/status.json`
  every 10 s; no answer shows as "No contact with the VLP-16".
- **Release the motor**: when idle, the head sends the MKS "enable off"
  command (0xF3 00) so the head turns by hand and the motor stops humming.
  Every start, and the encoder calibration, switch it back on and wait
  0.3 s before reading the start position. A stall flag raised while it was
  off is cleared at that point. Not after a stall fault: the motor stays on
  until the stall is released.

Not yet tried on the real puck or motor. Things to check: how long the puck
takes to spin up, that `status.json` shows `motor.rpm` as expected, and that
the MKS does not jump back to where it was when it is switched on again
after the head was turned by hand (if it does, turn "Release the motor" off).

## 4. First scan

Phone page → set RPM and duration → **Save** → **Start scan** (or press the
button). The SD card gets `<project>/<name>/scan.pcap` and `scan.json`.

On the PC: `vlp-process <folder> -f pcd` (see `pc_tool/README.md`), open the
PCD and compare with an old Pi scan of the same room.

## 5. Calibration

Phone page → **Calibrate** runs one turn at 2 RPM (30 s), saved as
`calibration_<date>`. Process it on the PC to work out the mount offsets.

## 6. To test: puck orientation (azimuth 0 straight up)

**Assumed, not checked yet** (Leon, 2026-12-30): the puck lies on its side
with its cable coming out the bottom, so its azimuth 0° (the front) points
straight up and azimuth 180° straight down. The PC app and the phone
solver now default to **roll 90°, pitch 270°, yaw 0°** for that (was pitch
135°, the old Pi mount). Straight down at azimuth 180° is also where the
bottom cut will be centred once its width is measured (still off).

How to tell whether it's right:

1. **Before the first phone calibration**, take `vlp_calibration.json` off
   the SD card (or start with a fresh card), so the phone starts from the
   defaults and tries all eight 45° pitch choices.
2. Run **Calibrate** in a room with flat walls, floor and ceiling.
3. On the result card:
   - **No warning about pitch**, pitch near 270° and a small flat-surface
     spread (a few mm): the assumption holds. Accept.
   - **"the puck looks turned to about pitch N°"**: another 45° choice fitted
     better, so 0° isn't straight up. N = 90 means the front points down,
     0 or 180 means sideways. Note N; the solved values are still usable if
     the spread is small.
4. Cross-check on the PC: process an ordinary scan with no calibration in
   it and pitch 270° in the app's drop-down. The floor should be at the
   bottom and the ceiling at the top; upside down means pitch 90°.

The PC app remembers its pitch drop-down: if it still shows 135° from
earlier, set it to 270°.
