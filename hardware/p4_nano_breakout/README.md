# ESP32-P4-NANO proto shield (no parts)

A blank 50 x 50 mm board the same shape as the Waveshare ESP32-P4-NANO: two
2x13 header footprints exactly where the Nano's P1 and P2 headers are (they
sit 44.50 mm apart centre to centre, off the 2.54 mm grid), a 15 x 18
protoboard grid on 2.54 mm between them, and the Nano's four 2.7 mm mounting
holes. Row 1 of the grid lines up with the header rows, so the grid is on
pitch with the headers top to bottom.

- `gerbers/vlp_p4nano_breakout_full_gerbers.zip`: whole board, 270 proto holes.
- `gerbers/vlp_p4nano_breakout_notched_gerbers.zip`: cut out over the Nano's
  Ethernet jack and USB-A socket (13.6 / 14.5 mm tall, taller than the 8.3 mm
  header pins), 190 proto holes. Use this one if the shield sits on top of the
  Nano's header pins at less than about 15 mm.

Both: 2 layers, 1.6 mm, all holes 1.0 mm plated (pads 1.7 mm headers,
1.6 mm grid; square pad = pin 1), mounting holes 2.7 mm unplated, silkscreen
on top only (P1/P2, grid rows and columns, USB-C end). Top side = the side
facing away from the Nano when the shield sits on top of its component side.

Geometry is from Waveshare's drawing ESP32-P4-NANO-20260331 (DXF/PDF); every
header hole was checked against the DXF. It is NOT for the ESP32-P4-WIFI6-DB
board, which is a different 70 x 21 mm shape.

Rebuild: `python3 make_gerbers.py` (needs matplotlib and shapely).
