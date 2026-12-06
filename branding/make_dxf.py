"""Single-colour DXF of the logo and icon V for CAD (emboss, engrave, cut).

Everything is closed outlines on one layer, all black: the solid part as
polylines, every separate point as a true CIRCLE. Overlapping shapes are
merged, so each outline can be extruded as-is. Units are mm; by default the
letters are 100 mm tall (1 drawing unit = 1 mm), scale in CAD as needed.

    pip install shapely ezdxf
    python make_dxf.py                 # 100 mm tall
    python make_dxf.py --height 30     # 30 mm tall

Note: the smallest points are about 0.9 % of the letter height across
(0.9 mm at 100 mm tall). At small sizes they may be below what a printer or
cutter can make; use --min-dot to enlarge the tiny ones (keeps the look).
"""
import argparse
import math
import os

import ezdxf
from shapely.geometry import Point, Polygon, box
from shapely.ops import unary_union

import make_logo as ml

HERE = os.path.dirname(os.path.abspath(__file__))
RES = 32  # segments per quarter circle for the P's curves


def glyph_shape(ch):
    if ch == "V":
        return Polygon(ml.V_PTS)
    if ch == "L":
        return Polygon(ml.L_PTS)
    # P: same geometry as make_logo._p_inside
    right = box(50, -100, 200, 200)
    outer = box(0, 0, 50, 62).union(Point(50, 31).buffer(31, RES).intersection(right))
    inner = box(24, 22, 50, 40).union(Point(50, 31).buffer(9, RES).intersection(right))
    return outer.difference(inner).union(box(0, 0, 24, 100))


def build(settings, scale, min_dot):
    gl, total, edge, dots = ml.layout(**settings)
    letters = unary_union([
        Polygon([(x + gx, y) for x, y in glyph_shape(ch).exterior.coords],
                [[(x + gx, y) for x, y in h.coords] for h in glyph_shape(ch).interiors])
        for _, _, gx, ch in gl])
    clip = Polygon(edge + [(total + 10, 105), (total + 10, -5)])
    solid = letters.intersection(clip)
    dots = [(x, y, max(r, min_dot / scale / 2)) for x, y, r in dots]
    # dots touching the solid part (or each other) merge into it; the rest stay circles
    touching, free = [], []
    for d in dots:
        (touching if solid.distance(Point(d[0], d[1])) <= d[2] else free).append(d)
    merged = unary_union([solid] + [Point(x, y).buffer(r, RES) for x, y, r in touching])
    # free dots that overlap each other also merge
    circles, blobs = [], []
    for i, (x, y, r) in enumerate(free):
        if any(math.hypot(x - qx, y - qy) < r + qr for j, (qx, qy, qr) in enumerate(free) if j != i):
            blobs.append(Point(x, y).buffer(r, RES))
        else:
            circles.append((x, y, r))
    merged = unary_union([merged] + blobs)
    return merged, circles


def write(name, settings, height, min_dot):
    scale = height / 100.0
    merged, circles = build(settings, scale, min_dot)
    doc = ezdxf.new("R2010", units=4)  # mm
    doc.layers.add("LOGO", color=7)
    msp = doc.modelspace()
    flip = lambda pts: [(x * scale, (100 - y) * scale) for x, y in pts]  # SVG y-down -> CAD y-up
    polys = merged.geoms if hasattr(merged, "geoms") else [merged]
    for p in polys:
        for ring in [p.exterior, *p.interiors]:
            msp.add_lwpolyline(flip(list(ring.coords)[:-1]), close=True, dxfattribs={"layer": "LOGO"})
    for x, y, r in circles:
        msp.add_circle(flip([(x, y)])[0], r * scale, dxfattribs={"layer": "LOGO"})
    path = os.path.join(HERE, name)
    doc.saveas(path)
    print(f"wrote {name}: {len(polys)} outlines + {len(circles)} circles, {height:g} mm tall")


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--height", type=float, default=100.0, help="letter height in mm (default 100)")
    a.add_argument("--min-dot", type=float, default=0.0, help="smallest point diameter in mm (default: as drawn)")
    args = a.parse_args()
    write("vlp_logo.dxf", ml.LOGO, args.height, args.min_dot)
    write("vlp_icon_v.dxf", ml.ICON, args.height, args.min_dot)
