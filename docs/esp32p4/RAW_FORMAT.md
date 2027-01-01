# VLP_LIDAR raw scan format (version 1)

One scan = one folder on the SD card:

```
/sdcard/<project>/<scan name>/scan.pcap
/sdcard/<project>/<scan name>/scan_002.pcap  only past ~4 GB, then scan_003.pcap ...
/sdcard/<project>/<scan name>/scan.json     summary, written when the scan closes
```

Every scan name starts with the scan number (4+ digits), so scans sort in
the order they were taken even when the head had no clock, followed by the
project name (first 12 characters, so the folder name stays under
the card's 47-character limit), so a scan copied off the card still says
which project it belongs to: `0007_home_20261230_001234` (clock set),
`0007_home_kitchen` (typed name), `0007_home_calibration_20261230_001234`,
or plain `0007_home` (no clock, no name). Scans from firmware before
2026-12-30 have no project in the name (`0007_20261230_001234`); the PC app
takes the project from the HEADER or the parent folder for those.
The number counts up across power cycles, failed or stopped scans,
calibration scans and firmware updates. It is one past the larger of the
counter saved in NVS and the highest number already on the card, and it is
saved when the scan starts, so a power cut can't reuse it. The same number
is in the HEADER and in scan.json as `scan_number`.

FAT32 files stop at 4 GiB, so near 4 GB (4,000,000,000 bytes) the scanner
closes scan.pcap and carries on in `scan_002.pcap`, then `scan_003.pcap` and so
on. Each part is a complete pcap with its own global header; records run on
without a gap. The header record is only in scan.pcap and the footer only in
the last part. Readers join the parts in number order (the PC app does this
when given scan.pcap). Single return reaches 4 GB after about 70 minutes,
dual after about 35, so with the 10-minute scan limit (a 10-minute dual scan
is about 1.2 GB) this is only a safety net. scan.json's `files` says how many
parts were written.

## scan.pcap

A standard libpcap file (magic `a1b2c3d4`, microsecond timestamps,
link type 1 = Ethernet), so Wireshark and VeloView open it directly.

**Every record's pcap timestamp is the P4's clock** (`esp_timer`, microseconds
since boot) plus `epoch_offset_us` from the header record. When the phone has
not yet set the time, `epoch_offset_us` is 0 and timestamps start near 1970.
The PC tool only ever uses differences, so either is fine.

Every record is a fake Ethernet + IPv4 + UDP frame around a payload:

| UDP destination port | Source IP | What |
|---|---|---|
| 2368 | VLP-16 | VLP data packet (1206 bytes), as received; timestamp = arrival |
| 8308 | VLP-16 | VLP position packet (512 bytes), as received |
| 2370 | 127.0.0.1 | scanner record, below |

### Scanner records (port 2370)

Little-endian. Every record starts with an 8-byte head:

| Offset | Type | Field |
|---|---|---|
| 0 | char[4] | magic `VLPH` |
| 4 | u8 | format version (1) |
| 5 | u8 | record type |
| 6 | u16 | body length in bytes |

Body by type:

| Type | Name | Body | pcap timestamp means |
|---|---|---|---|
| 1 | ENCODER | i64 running head-angle count (`encoder_counts_per_rev` per head turn, never wraps), u32 read time µs, u8 flags | MT6835: start of the SPI read (when the chip latches the angle). Motor encoders: midpoint of the RS485 request and reply |
| 2 | EVENT | u16 code, UTF-8 text | when it happened |
| 3 | HEADER | UTF-8 JSON | scan opened |
| 4 | FOOTER | UTF-8 JSON | scan closed |
| 5 | BATTERY | u32 millivolts | when read |
| 6 | MOTOR | brushless motor feedback: i16 current (raw, DDSM115-type only, else 0), i16 speed (0.1 rpm), u16 motor angle (65536 per turn), u8 fault bits, u8 control mode (0xFF unknown), i16 speed setpoint sent (0.1 rpm) | midpoint of the RS485 request and reply (the read that carried the angle) |

Where the ENCODER count comes from is the HEADER's `encoder`:

| `encoder` | Counts per head turn | Flags |
|---|---|---|
| `mt6835` | 2,097,152 (21 bits) | MT6835 status: bit 0 overspeed, bit 1 weak magnet, bit 2 low supply |
| `mks` | 16,384 (stepper driver's encoder; also every scan from before 2026-12-31, which has no `encoder` key) | 0 |
| `motor` | 65,536 (brushless motor's own angle, rough: only until the MT6835 is fitted) | 0 |

The firmware applies the MT6835's direction setting before logging, so
`encoder_sign` is always 1. MOTOR records come at about 20 Hz with the
MT6835 (every 5th encoder read), or with every encoder read when the
motor's own angle is the encoder. Readers that don't know type 6 skip it.

Event codes: 1 motor start, 2 target speed reached (informational), 3 stop
requested, 4 motor stopped, 5 user stop, 10 warning, 11 fault.

### HEADER JSON (fields)

```json
{
  "format": "vlp_lidar_raw", "version": 1,
  "firmware": "0.1.0",
  "project": "home", "scan_name": "0007_home_20261206_101500", "scan_number": 7,
  "note": "kitchen, door open",
  "calibration": false,
  "rpm": 4, "duration_s": 60, "direction": 0,
  "motor": "brushless", "encoder": "mt6835",
  "encoder_counts_per_rev": 2097152, "encoder_sign": 1,
  "encoder_self_calibrated": 1, "motor_temp_c": 31,
  "epoch_offset_us": 1765015500000000,
  "start_counts": 123456,
  "scans_since_calibration": 3,
  "mount": { "mount_roll_deg": 90.0, "mount_pitch_deg": 270.0, "...": "..." }
}
```

`motor` is `brushless` or `stepper`. `microstep` is only there for the
stepper, `motor_temp_c` only for the brushless motor, and
`encoder_self_calibrated` only for the MT6835.

`note` is optional: free text (up to 127 bytes of UTF-8) typed on the phone
page for the next scan. The head clears it once a scan has used it, so it is
never carried onto a later scan; a calibration scan leaves it out and keeps
it for the next real scan. The FOOTER (and so `scan.json`) repeats it.

`mount` is optional. At the start of every scan the head reads
`/sdcard/vlp_calibration.json` (written by the PC app, or by the head itself
when a calibration is accepted on the phone page) and copies the JSON
object into the header unchanged. If the file is missing or unreadable the
key is left out and the scan goes ahead. Fields the PC app writes:
`mount_roll_deg`, `mount_pitch_deg`, `mount_yaw_deg`, `mount_x`, `mount_y`,
`mount_z`, `calibrated_at` (ISO time), `source_scan`, `solver_version`.
A phone calibration writes the same fields plus `solved_on: "phone"` and the
solver's quality numbers (`plane_rms_before_mm`, `plane_rms_after_mm`,
`start_roll_deg`, `start_pitch_deg`, `points_used`, `planes_used`). x/y/z
and yaw are carried over from the scan's own `mount` (zeros if it had none).

When `calibrated_at` differs from the value the head last saw, the head
resets its "scans since calibration" count (staleness: 25 scans or 2 days).
Taking a calibration scan does not reset it by itself; the new file does.

### FOOTER JSON

Totals and the completeness check: lidar packet count, gaps, degrees turned,
RS485 errors, SD stalls, battery at end, and a `result` of `ok`, `warn` or
`fail` with reasons. Encoder-related warnings: "rough head angle (motor's own
encoder, no MT6835)", "head encoder not self-calibrated", "encoder magnet
weak at times" (`encoder_weak_samples`). With the brushless motor it also has
`motor_temp_c_end` and `motor_errors`.

With the MT6835 fitted, `encoder_check` compares it with the motor's own
encoder (a check only; the point cloud uses the MT6835 alone):
`motor_turn_deg`, `encoder_turn_deg`, `max_gap_deg` and `ratio` (motor turn
/ encoder turn, should be about 1.0; far off means the motor's angle scale
is not what its protocol says). Each problem is flagged once as an
EVENT warning and a footer reason, and the scan carries on: the two drift
more than 5° apart, the gap jumps more than 2° within 50 ms, or one stands
still for 1 s while the other turns more than 1°. The same object is written to `scan.json`.

## Calibration download (phone page)

`GET /api/calibration/data` streams a thinned copy of the last calibration
scan since boot, so the phone can solve roll and pitch
(`firmware/vlp_head/main/calstream.h` writes it, `main/calib.js` reads it).
Little-endian:

- 8 bytes: `VLPC`, u8 version (1), 3 zero bytes
- then records: u8 type, u8 0, u16 body length, body
  - type 1: the scan's HEADER JSON, as recorded
  - type 2: f64 encoder count at the packet's arrival (interpolated
    between the encoder samples either side), then the 1206-byte VLP data
    packet. Only every `step`th data packet is sent; packets outside the
    encoder samples' time span are left out, as on the PC.
  - type 3 (last): u32 packets sent, u32 packets seen, u32 step, u32 dropped

The head picks `step` so about 1200 packets go out (~1.5 MB);
`?max_packets=N` changes that. A stream without the type 3 record was cut
short. Using the arrival time instead of each firing's own time shifts every
head angle by the same few hundredths of a degree, which is a turn about the
base axis and does not change roll or pitch.

`POST /api/calibration` with the accepted values writes
`/sdcard/vlp_calibration.json` (new file, then swapped in) and reloads it.

## Truncated files

If power is lost mid-scan the file has no footer and may end in a partial
record. The PC tool reads up to the last whole record and carries on.
