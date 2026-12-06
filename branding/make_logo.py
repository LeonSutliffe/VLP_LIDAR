"""Draws the VLP_LIDAR logo and app icon as SVG.

Hand-drawn geometric letters (no font). The P is solid; to the left the
letters break up into a random point cloud whose points get smaller and
sparser toward the left edge, fading from blue to green. Every point sits
fully inside a letter. Seeds are fixed, so re-running gives the same art.

    python make_logo.py          # writes vlp_logo.svg and vlp_icon.svg here
    python make_png.py           # then PNG exports + vlp_icon.ico (needs playwright + pillow)
"""
import os
import random

HERE = os.path.dirname(os.path.abspath(__file__))
GREEN, BLUE, NAVY = "#22C55E", "#3B82F6", "#0F172A"


# --- glyphs: 100 units tall. each is (path(ox, oy, k) -> d, inside(x, y), width)
def _poly_path(pts, ox, oy, k):
    return "M" + " L".join(f"{ox + x * k:.2f},{oy + y * k:.2f}" for x, y in pts) + " Z"


def _in_poly(pts, x, y):
    c = False
    for i in range(len(pts)):
        (x1, y1), (x2, y2) = pts[i], pts[(i + 1) % len(pts)]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            c = not c
    return c


V_PTS = [(0, 0), (26, 0), (52, 72), (78, 0), (104, 0), (67, 100), (37, 100)]
L_PTS = [(0, 0), (24, 0), (24, 76), (74, 76), (74, 100), (0, 100)]


def _p_inside(x, y):
    outer = 0 <= y <= 62 and 0 <= x and (x <= 50 or (x - 50) ** 2 + (y - 31) ** 2 <= 31 ** 2)
    stem = 0 <= x <= 24 and 0 <= y <= 100
    inner = 24 < x and 22 < y < 40 and (x <= 50 or (x - 50) ** 2 + (y - 31) ** 2 < 9 ** 2)
    return (outer and not inner) or stem


def _p_path(ox, oy, k):
    f = lambda x, y: f"{ox + x * k:.2f},{oy + y * k:.2f}"
    return (f"M{f(0, 0)} L{f(50, 0)} A{31 * k:.2f},{31 * k:.2f} 0 0 1 {f(50, 62)} L{f(24, 62)} "
            f"L{f(24, 100)} L{f(0, 100)} Z M{f(24, 22)} L{f(24, 40)} L{f(50, 40)} "
            f"A{9 * k:.2f},{9 * k:.2f} 0 0 0 {f(50, 22)} Z")


GLYPHS = {
    "V": (lambda ox, oy, k: _poly_path(V_PTS, ox, oy, k), lambda x, y: _in_poly(V_PTS, x, y), 104),
    "L": (lambda ox, oy, k: _poly_path(L_PTS, ox, oy, k), lambda x, y: _in_poly(L_PTS, x, y), 74),
    "P": (_p_path, _p_inside, 84),
}


def layout(word, solid_from, seed, gap=18, rmax=2.9, rmin=0.7, tries=40000, keep0=0.25):
    """Pure geometry in glyph units (y down). Returns (glyphs, total_width, edge, dots):
    glyphs = [(path_fn, inside_fn, x_offset, char)], edge = ragged left edge of the
    solid part [(x, y)], dots = [(x, y, r)]."""
    random.seed(seed)
    gl, x = [], 0
    for ch in word:
        p, ins, w = GLYPHS[ch]
        gl.append((p, ins, x, ch))
        x += w + gap
    total = x - gap
    xb = solid_from
    edge, y = [], -5
    while y <= 105:  # ragged left edge of the solid part
        edge.append((xb + random.uniform(-4, 4), y))
        y += 7

    def inside(px, py):
        return any(ins(px - gx, py) for _, ins, gx, _ in gl)

    dots = []
    for _ in range(tries):
        px, py = random.uniform(0, xb + 6), random.uniform(0, 100)
        u = max(0.0, min(1.0, px / xb))
        if random.random() > keep0 + (1 - keep0) * u ** 1.3:
            continue
        r = (rmin + (rmax - rmin) * u ** 1.2) * random.uniform(0.7, 1.15)
        if not all(inside(*q) for q in ((px, py), (px - r, py), (px + r, py), (px, py - r), (px, py + r))):
            continue
        gapmin = 2.6 * (1 - u) ** 1.5 + 0.2
        if any((px - qx) ** 2 + (py - qy) ** 2 < (r + qr + gapmin) ** 2 for qx, qy, qr in dots):
            continue
        dots.append((px, py, r))
    return gl, total, edge, dots


def dissolve(word, ox, oy, k, gid, solid_from, seed, **kw):
    """SVG elements for `word`; solid_from: x (glyph units) where the solid part starts."""
    gl, total, edge, dots = layout(word, solid_from, seed, **kw)
    clip = " ".join(f"{ox + ex * k:.2f},{oy + ey * k:.2f}" for ex, ey in edge)
    clip += f" {ox + total * k + 10:.2f},{oy + 105 * k:.2f} {ox + total * k + 10:.2f},{oy - 5 * k:.2f}"
    out = [
        f'<defs><linearGradient id="{gid}" gradientUnits="userSpaceOnUse" x1="{ox}" y1="0" '
        f'x2="{ox + total * k:.1f}" y2="0"><stop offset="0" stop-color="{GREEN}"/>'
        f'<stop offset="0.5" stop-color="#2DB3A0"/><stop offset="1" stop-color="{BLUE}"/>'
        f'</linearGradient><clipPath id="{gid}c"><polygon points="{clip}"/></clipPath></defs>',
        f'<g fill="url(#{gid})">',
        f'<g clip-path="url(#{gid}c)">'
        + "".join(f'<path fill-rule="evenodd" d="{p(ox + gx * k, oy, k)}"/>' for p, _, gx, _ in gl)
        + "</g>",
    ]
    out += [f'<circle cx="{ox + px * k:.2f}" cy="{oy + py * k:.2f}" r="{r * k:.2f}"/>' for px, py, r in dots]
    out.append("</g>")
    return out, total * k


# settings shared with make_dxf.py
LOGO = dict(word="VLP", solid_from=211, seed=23)
ICON = dict(word="V", solid_from=52, seed=7, rmax=4.0, rmin=0.9)


def svg(vb, body):
    return (f'<svg viewBox="{" ".join(str(v) for v in vb)}" xmlns="http://www.w3.org/2000/svg">\n'
            + "\n".join(body) + "\n</svg>\n")


def main():
    # wordmark: V and L are point cloud, P solid (P starts at 104+18+74+18 = 214)
    body, w = dissolve(ox=10, oy=10, k=1.0, gid="vlp", **LOGO)
    with open(os.path.join(HERE, "vlp_logo.svg"), "w") as f:
        f.write(svg((0, 0, round(w + 20), 120), body))
    # icon: the V alone on a dark tile, solid right half
    body, _ = dissolve(ox=22, oy=26, k=1.12, gid="vlpi", **ICON)
    with open(os.path.join(HERE, "vlp_icon.svg"), "w") as f:
        f.write(svg((0, 0, 160, 160), [f'<rect width="160" height="160" rx="36" fill="{NAVY}"/>'] + body))
    print("wrote vlp_logo.svg, vlp_icon.svg")


if __name__ == "__main__":
    main()
