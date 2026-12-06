# VLP_LIDAR branding

- `vlp_logo.svg`: wordmark. Hand-drawn letters, no font. The P is solid and
  the letters break up into a random point cloud toward the left, fading
  blue to green. Works on light and dark backgrounds.
- `vlp_icon.svg` / `vlp_icon.ico`: app icon, the V alone on a dark tile.
  Used for the PC app window/taskbar and the desktop shortcut.
- `vlp_logo.dxf` / `vlp_icon_v.dxf`: single-colour outlines for CAD, in mm,
  letters 100 mm tall (scale as needed). Points are true circles, the solid
  part is closed polylines, overlaps merged. `python make_dxf.py --height 30
  --min-dot 0.8` regenerates at another size and enlarges the tiniest points.
- `export/`: PNG renders (logo 512/1000/2000 px wide, icon 16 to 512 px).

Colours: green `#22C55E`, blue `#3B82F6`, tile `#0F172A`.

To regenerate: `python make_logo.py` (SVGs), then `node make_png.js`
(PNGs, needs Playwright) and `python make_ico.py` (.ico, and copies the icon
into `pc_tool/vlp_process/gui/`).
