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

## 1. Board alone (nothing wired)

Expect in the log: `settings: ok`, `SD card` (ok if a FAT32 card is in),
`Ethernet / VLP-16: ok`, `motor driver` (warns "MKS not answering" — fine
for now), `WiFi / phone page: ok`.

- **WiFi**: join the `VLP_LIDAR` hotspot (password `vlplidar1`) and open
  http://192.168.4.1. If WiFi fails to start, the on-board ESP32-C6 may need
  its esp_hosted slave firmware updated to match; scanning still works via
  the button meanwhile.
- **SD card** must be **FAT32** (cards over 32 GB come as exFAT; reformat).

## 2. RS485 to the MKS

1. Wire the MAX3483 per `WIRING.md`. Power the MKS from 12 V.
2. Reboot: the log should say `MKS answering, microstep 128`.
3. If not: swap A/B; check DE/RE are tied together to GPIO32; check the MKS
   is in a bus (serial) work mode, address 1, 115200 baud, MB_RTU off.
   (The first ESP32 attempt failed exactly here, on a faulty board, so a
   loopback test with TX wired to RX is the fallback check.)

## 3. VLP-16

Plug the VLP into the RJ45. The phone page should show ~754 lidar packets/s
(single return) or ~1508 (dual).

## 4. First scan

Phone page → set RPM and duration → **Save** → **Start scan** (or press the
button). The SD card gets `<project>/<name>/scan.pcap` and `scan.json`.

On the PC: `vlp-process <folder> -f pcd` (see `pc_tool/README.md`), open the
PCD and compare with an old Pi scan of the same room.

## 5. Calibration

Phone page → **Calibrate** runs one turn at 2 RPM (30 s), saved as
`calibration_<date>`. Process it on the PC to work out the mount offsets.
