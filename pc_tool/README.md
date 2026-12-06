# vlp_process (PC tool)

Turns a raw scan from the ESP32-P4 scanner (`scan.pcap`, format in
[`docs/esp32p4/RAW_FORMAT.md`](../docs/esp32p4/RAW_FORMAT.md)) into a point
cloud. Runs on Windows, macOS or Linux with Python 3.10+ and numpy.

## Install (once)

```powershell
cd VLP_LIDAR\pc_tool
py -3.13 -m pip install -e .
```

## Use

```powershell
vlp-process E:\home\20261206_101500                 # PCD next to the scan
vlp-process E:\home\20261206_101500 -f pcd,e57,las  # all three
vlp-process scan.pcap --mount mount.json -o out     # own mount values
```

`mount.json` holds the puck's mounting on the head (metres and degrees):

```json
{"mount_x": 0.0, "mount_y": 0.0, "mount_z": 0.0,
 "mount_roll_deg": 90.0, "mount_pitch_deg": 135.0, "mount_yaw_deg": 0.0}
```

Without it the old Pi system's defaults are used (shown above).

## What it does

1. Reads the pcap: VLP-16 packets (port 2368) and the scanner's own records
   (port 2370: encoder samples, header, footer, events).
2. Fits the VLP-16's internal clock to the P4's clock (no GPS needed).
3. Decodes every laser firing (single or dual return) and works out its
   exact time.
4. Interpolates the head angle at that time from the 100 Hz encoder samples
   (deskew).
5. Applies the mount and head rotation and writes PCD / E57 / LAS.

## Tests

`python -m pytest tests` builds simulated scans of a box-shaped room in the
exact firmware format and checks that the points land on the walls (99 % within
1 cm), for single and dual return, a truncated file, and all three outputs.
`python -m vlp_process.sim scan.pcap` writes a simulated scan you can try.
