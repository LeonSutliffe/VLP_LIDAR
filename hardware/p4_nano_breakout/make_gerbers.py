#!/usr/bin/env python3
"""Gerbers for a blank breakout / proto shield for the Waveshare ESP32-P4-NANO.

No parts: two 2x13 header footprints exactly where the Nano's headers are
(off the 2.54 mm grid left to right), a 2.54 mm protoboard grid between them,
the Nano's four 2.7 mm mounting holes and its 50 x 50 mm outline.

Nano geometry (component side up, USB-C at the top, P1 on the left), taken
from Waveshare's drawing ESP32-P4-NANO-20260331 (DXF/PDF), origin at the
lower-left board corner:
  outline 50 x 50 mm, corner radius ~2 mm
  mounting holes d2.7 at (2.45, 2.46) (47.55, 2.46) (2.45, 47.56) (47.55, 47.56)
  header columns x = 1.48, 4.02 (P1) and 45.98, 48.52 (P2)
  header rows    y = 43.435 (pin 1/2, USB-C end) down to 12.955, pitch 2.54
  pin 1 of both headers is the left column at the top.

Writes two variants:
  full/    whole 50 x 50 mm board, as asked
  notched/ same, with a notch over the Ethernet jack and USB-A socket, which
           stand 13.6 and 14.5 mm tall on the Nano, above its 8.3 mm pins.

Usage: python3 make_gerbers.py [outdir]   (needs matplotlib + shapely for text)
"""
import math
import os
import sys
import zipfile

from matplotlib.font_manager import FontProperties
from matplotlib.textpath import TextPath
from shapely.geometry import Polygon, Point, box
from shapely.ops import unary_union

W = H = 50.0
CORNER_R = 2.0
MOUNT = [(2.45, 2.46), (47.55, 2.46), (2.45, 47.56), (47.55, 47.56)]
MOUNT_D = 2.70
HDR_X = {"P1": (1.48, 4.02), "P2": (45.98, 48.52)}
HDR_Y = [43.435 - 2.54 * i for i in range(13)]          # row 1 at the top
HDR_DRILL, HDR_PAD = 1.00, 1.70
PROTO_DRILL, PROTO_PAD = 1.00, 1.60
PITCH = 2.54
PROTO_COLS = [25.0 + PITCH * (i - 7) for i in range(15)]   # 7.22 .. 42.78
PROTO_ROWS = [12.955 + PITCH * k for k in range(-4, 14)]   # 2.795 .. 45.975
MASK_EXP = 0.05
NOTCH = (5.6, 31.0, 21.0)   # x0, x1, top y of the cut-out (from y = 0 up)
NOTCH_R = 1.0
SILK_W = 0.15
EDGE_CLEAR = 0.5            # min copper to board edge


def rounded_rect(x0, y0, x1, y1, r):
    return box(x0 + r, y0 + r, x1 - r, y1 - r).buffer(r, quad_segs=16)


def board_outline(notched):
    b = rounded_rect(0, 0, W, H, CORNER_R)
    if notched:
        x0, x1, top = NOTCH
        # cut with rounded inner corners (a router bit leaves a radius anyway)
        cut = box(x0 + NOTCH_R, -5, x1 - NOTCH_R, top - NOTCH_R).buffer(NOTCH_R, quad_segs=16)
        b = b.difference(cut)
    return b


# ---------------------------------------------------------------- gerber out
def fmt(v):
    return str(int(round(v * 1e6)))


class Gerber:
    def __init__(self, name, func):
        self.lines = ["G04 VLP_LIDAR P4-NANO breakout*", "%TF.GenerationSoftware,VLP_LIDAR,make_gerbers.py,1*%",
                      f"%TF.FileFunction,{func}*%", "%FSLAX46Y46*%", "%MOMM*%", "%LPD*%"]
        self.name = name
        self.apert = {}

    def ap(self, kind, *dims):
        key = (kind, dims)
        if key not in self.apert:
            n = 10 + len(self.apert)
            self.apert[key] = n
            self.lines.append(f"%ADD{n}{kind},{'X'.join(f'{d:.4f}' for d in dims)}*%")
        return self.apert[key]

    def flash(self, ap, x, y):
        self.lines += [f"D{ap}*", f"X{fmt(x)}Y{fmt(y)}D03*"]

    def path(self, ap, pts, close=False):
        self.lines.append(f"D{ap}*")
        pts = list(pts) + ([pts[0]] if close else [])
        self.lines.append(f"X{fmt(pts[0][0])}Y{fmt(pts[0][1])}D02*")
        self.lines += [f"X{fmt(x)}Y{fmt(y)}D01*" for x, y in pts[1:]]

    def region(self, pts, clear=False):
        if clear:
            self.lines.append("%LPC*%")
        self.lines += ["G36*", f"X{fmt(pts[0][0])}Y{fmt(pts[0][1])}D02*"]
        self.lines += [f"X{fmt(x)}Y{fmt(y)}D01*" for x, y in pts[1:]]
        self.lines += [f"X{fmt(pts[0][0])}Y{fmt(pts[0][1])}D01*", "G37*"]
        if clear:
            self.lines.append("%LPD*%")

    def polygon(self, poly):
        self.region(list(poly.exterior.coords)[:-1])
        for hole in poly.interiors:
            self.region(list(hole.coords)[:-1], clear=True)

    def save(self, d):
        with open(os.path.join(d, self.name), "w") as f:
            f.write("\n".join(self.lines + ["M02*"]) + "\n")


# ---------------------------------------------------------------- text
FONT = FontProperties(family="DejaVu Sans", weight="bold")


def text_polys(s, x, y, h, anchor="c", rot=0):
    tp = TextPath((0, 0), s, size=1.0, prop=FONT)
    polys = []
    for p in tp.to_polygons(closed_only=True):
        if len(p) >= 3:
            polys.append(Polygon(p).buffer(0))
    if not polys:
        return []
    # even-odd fill: XOR the contours
    g = polys[0]
    for p in polys[1:]:
        g = g.symmetric_difference(p)
    minx, miny, maxx, maxy = g.bounds
    capital = TextPath((0, 0), "H", size=1.0, prop=FONT).get_extents().height
    k = h / capital
    ox = {"c": (minx + maxx) / 2, "l": minx, "r": maxx}[anchor]
    from shapely import affinity
    g = affinity.translate(g, -ox, -(0.0))
    g = affinity.scale(g, k, k, origin=(0, 0))
    g = affinity.rotate(g, rot, origin=(0, 0))
    g = affinity.translate(g, x, y - (h / 2 if rot == 0 else 0))
    return list(g.geoms) if hasattr(g, "geoms") else [g]


# ---------------------------------------------------------------- build
def build(notched, outdir):
    os.makedirs(outdir, exist_ok=True)
    outline = board_outline(notched)
    inner = outline.buffer(-EDGE_CLEAR)

    hdr = []    # (x, y, square)
    for name, (xa, xb) in HDR_X.items():
        for i, y in enumerate(HDR_Y):
            hdr.append((xa, y, i == 0))
            hdr.append((xb, y, False))
    proto = []
    for x in PROTO_COLS:
        for y in PROTO_ROWS:
            if not inner.contains(Point(x, y).buffer(PROTO_PAD / 2)):
                continue
            if any(math.hypot(x - mx, y - my) < MOUNT_D / 2 + PROTO_PAD / 2 + 0.6 for mx, my in MOUNT):
                continue
            proto.append((x, y))

    cu = {}
    for side in ("F", "B"):
        g = Gerber(f"vlp_p4nano_breakout-{side}_Cu.gbr", f"Copper,L{1 if side == 'F' else 2},{'Top' if side == 'F' else 'Bot'}")
        rnd, sq, pr = g.ap("C", HDR_PAD), g.ap("R", HDR_PAD, HDR_PAD), g.ap("C", PROTO_PAD)
        for x, y, s in hdr:
            g.flash(sq if s else rnd, x, y)
        for x, y in proto:
            g.flash(pr, x, y)
        cu[side] = g
        m = Gerber(f"vlp_p4nano_breakout-{side}_Mask.gbr", f"Soldermask,{'Top' if side == 'F' else 'Bot'}")
        e = 2 * MASK_EXP
        rnd, sq, pr, mh = m.ap("C", HDR_PAD + e), m.ap("R", HDR_PAD + e, HDR_PAD + e), m.ap("C", PROTO_PAD + e), m.ap("C", MOUNT_D + 0.3)
        for x, y, s in hdr:
            m.flash(sq if s else rnd, x, y)
        for x, y in proto:
            m.flash(pr, x, y)
        for x, y in MOUNT:
            m.flash(mh, x, y)
        g.save(outdir)
        m.save(outdir)

    # silkscreen (top only)
    s = Gerber("vlp_p4nano_breakout-F_Silkscreen.gbr", "Legend,Top")
    ln = s.ap("C", SILK_W)
    for name, (xa, xb) in HDR_X.items():
        x0, x1 = xa - 1.27, xb + 1.27
        y0, y1 = HDR_Y[-1] - 1.27, HDR_Y[0] + 1.27
        s.path(ln, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], close=True)
    polys = []
    polys += text_polys("P1", 2.75, HDR_Y[-1] - 2.6, 1.1)
    polys += text_polys("P2", 47.25, HDR_Y[-1] - 2.6, 1.1)
    # USB-C marker at the top edge, between the proto columns
    polys += text_polys("USB-C END  -  VLP P4-NANO PROTO", 25.0, 48.4, 1.0)
    # row numbers: down the left of the grid; column letters along the bottom
    letters = "ABCDEFGHJKLMNOP"
    left_x = PROTO_COLS[0] - 1.75
    rows_top_down = sorted({y for _, y in proto}, reverse=True)
    for n, y in enumerate(rows_top_down, 1):
        if n % 2 == 1 and (PROTO_COLS[0], y) in proto:
            polys += text_polys(str(n), left_x, y, 0.75)
    for c, x in zip(letters, PROTO_COLS):
        ys = [y for xx, y in proto if xx == x]
        polys += text_polys(c, x, min(ys) - 1.4, 0.75)
    silk_area = outline.buffer(-0.15)
    for p in polys:
        # keep silk on the board and off the pads
        keep = p.intersection(silk_area)
        for x, y, _ in hdr:
            keep = keep.difference(Point(x, y).buffer(HDR_PAD / 2 + 0.15))
        for x, y in proto:
            keep = keep.difference(Point(x, y).buffer(PROTO_PAD / 2 + 0.15))
        for q in (keep.geoms if hasattr(keep, "geoms") else [keep]):
            if not q.is_empty:
                s.polygon(q)
    s.save(outdir)

    # edge cuts
    e = Gerber("vlp_p4nano_breakout-Edge_Cuts.gbr", "Profile,NP")
    ln = e.ap("C", 0.05)
    e.path(ln, list(outline.exterior.coords))
    e.save(outdir)

    # drills (Excellon, metric)
    def drill(name, plated, tools):
        out = ["M48", "; VLP_LIDAR P4-NANO breakout", f"; #@! TF.FileFunction,{'Plated' if plated else 'NonPlated'},1,2,{'PTH' if plated else 'NPTH'}", "FMAT,2", "METRIC,TZ", "G90"]
        for i, (d, _) in enumerate(tools, 1):
            out.append(f"T{i}C{d:.3f}")
        out += ["%"]
        for i, (_, pts) in enumerate(tools, 1):
            out.append(f"T{i}")
            out += [f"X{x:.3f}Y{y:.3f}" for x, y in pts]
        out += ["T0", "M30"]
        with open(os.path.join(outdir, name), "w") as f:
            f.write("\n".join(out) + "\n")
    drill("vlp_p4nano_breakout-PTH.drl", True, [(HDR_DRILL, [(x, y) for x, y, _ in hdr] + proto)])
    drill("vlp_p4nano_breakout-NPTH.drl", False, [(MOUNT_D, MOUNT)])

    zp = os.path.join(os.path.dirname(outdir.rstrip("/")), f"vlp_p4nano_breakout_{'notched' if notched else 'full'}_gerbers.zip")
    with zipfile.ZipFile(zp, "w", zipfile.ZIP_DEFLATED) as z:
        for f in sorted(os.listdir(outdir)):
            z.write(os.path.join(outdir, f), f)
    return zp, len(hdr), len(proto), outline


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "gerbers")
    for notched in (False, True):
        zp, nh, npr, _ = build(notched, os.path.join(out, "notched" if notched else "full"))
        print(f"{zp}: {nh} header holes, {npr} proto holes")
