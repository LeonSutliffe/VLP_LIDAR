# VLP_LIDAR raw scan format (version 1)

One scan = one folder on the SD card:

```
/sdcard/<project>/<scan name>/scan.pcap
/sdcard/<project>/<scan name>/scan.json     summary, written when the scan closes
```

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
| 1 | ENCODER | i64 cumulative encoder counts (16384 per motor turn), u32 read round-trip µs, u8 flags | midpoint of the RS485 request and reply |
| 2 | EVENT | u16 code, UTF-8 text | when it happened |
| 3 | HEADER | UTF-8 JSON | scan opened |
| 4 | FOOTER | UTF-8 JSON | scan closed |
| 5 | BATTERY | u32 millivolts | when read |

Event codes: 1 motor start, 2 target speed reached (informational), 3 stop
requested, 4 motor stopped, 5 user stop, 10 warning, 11 fault.

### HEADER JSON (fields)

```json
{
  "format": "vlp_lidar_raw", "version": 1,
  "firmware": "0.1.0",
  "project": "home", "scan_name": "20261206_101500",
  "calibration": false,
  "rpm": 2.0, "duration_s": 60, "direction": 0,
  "encoder_counts_per_rev": 16384, "encoder_sign": 1,
  "microstep": 128,
  "epoch_offset_us": 1765015500000000,
  "start_counts": 123456,
  "scans_since_calibration": 3
}
```

### FOOTER JSON

Totals and the completeness check: lidar packet count, gaps, degrees turned,
RS485 errors, SD stalls, battery at end, and a `result` of `ok`, `warn` or
`fail` with reasons. The same object is written to `scan.json`.

## Truncated files

If power is lost mid-scan the file has no footer and may end in a partial
record. The PC tool reads up to the last whole record and carries on.
