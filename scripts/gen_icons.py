#!/usr/bin/env python3
"""
Deterministically generate stock Gen5W Launcher_WP3-styled 99x99 RGBA tile icons
(icon.png, icon_night.png, icon_disabled.png, icon_disabled_night.png) into <out_dir>.
Matches the palette and 99x99 / 58x58 glyph geometry from hmgapi-mod-sdk bin/mkicon.sh.
"""

import math
import os
import sys
from PIL import Image, ImageDraw


def hex_rgb(s):
    s = s.lstrip("#")
    return tuple(int(s[i:i + 2], 16) for i in (0, 2, 4))


def build_around_view_mask(size=99, ss=4):
    """Draw a 4x supersampled top-down 360 around-view + car glyph and downsample to 99x99 L."""
    w = size * ss
    cx = w / 2.0
    cy = w / 2.0
    mask = Image.new("L", (w, w), 0)
    d = ImageDraw.Draw(mask)

    # Outer 360 ring segments (4 arcs leaving subtle sensor gaps + brighter rear wedge)
    r_outer = 29.0 * ss
    ring_w = int(round(4.0 * ss))
    bbox_outer = (cx - r_outer, cy - r_outer, cx + r_outer, cy + r_outer)
    for start, end in ((-38, 38), (52, 128), (142, 218), (232, 308)):
        d.arc(bbox_outer, start=start, end=end, fill=235, width=ring_w)

    # Rear camera detection fan at the bottom (facing aft)
    fan_r1 = 15.5 * ss
    fan_r2 = 27.5 * ss
    pts = []
    for deg in range(58, 123, 4):
        rad = math.radians(deg)
        pts.append((cx + fan_r2 * math.cos(rad), cy + fan_r2 * math.sin(rad)))
    for deg in range(122, 57, -4):
        rad = math.radians(deg)
        pts.append((cx + fan_r1 * math.cos(rad), cy + fan_r1 * math.sin(rad)))
    d.polygon(pts, fill=215)

    # Stylized top-down car silhouette centered in ring
    car_w = 13.5 * ss
    car_h = 24.0 * ss
    car_box = (cx - car_w * 0.5, cy - car_h * 0.5, cx + car_w * 0.5, cy + car_h * 0.5)
    d.rounded_rectangle(car_box, radius=int(round(4.0 * ss)), fill=255)

    # Windshield & cabin cutout so the car silhouette reads immediately at 99px
    cab_w = 9.0 * ss
    cab_top = cy - 6.0 * ss
    cab_bot = cy + 6.5 * ss
    d.rounded_rectangle(
        (cx - cab_w * 0.5, cab_top, cx + cab_w * 0.5, cab_bot),
        radius=int(round(2.2 * ss)),
        fill=0,
    )
    # Cabin roof center island
    roof_w = 6.2 * ss
    d.rounded_rectangle(
        (cx - roof_w * 0.5, cy - 2.0 * ss, cx + roof_w * 0.5, cy + 4.5 * ss),
        radius=int(round(1.5 * ss)),
        fill=255,
    )

    return mask.resize((size, size), Image.Resampling.LANCZOS)


def apply_bilinear_tile(mask, tl, tr, bl, br):
    w, h = mask.size
    bbox = mask.point(lambda p: 255 if p >= 128 else 0).getbbox() or (0, 0, w, h)
    x0, y0, x1_ex, y1_ex = bbox
    bw = max(1, x1_ex - x0 - 1)
    bh = max(1, y1_ex - y0 - 1)

    out = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    px = out.load()
    mpx = mask.load()
    for y in range(h):
        ty = min(1.0, max(0.0, (y - y0) / float(bh)))
        for x in range(w):
            a = mpx[x, y]
            if a == 0:
                continue
            tx = min(1.0, max(0.0, (x - x0) / float(bw)))
            r = int(round(
                tl[0] * (1 - tx) * (1 - ty)
                + tr[0] * tx * (1 - ty)
                + bl[0] * (1 - tx) * ty
                + br[0] * tx * ty
            ))
            g = int(round(
                tl[1] * (1 - tx) * (1 - ty)
                + tr[1] * tx * (1 - ty)
                + bl[1] * (1 - tx) * ty
                + br[1] * tx * ty
            ))
            b = int(round(
                tl[2] * (1 - tx) * (1 - ty)
                + tr[2] * tx * (1 - ty)
                + bl[2] * (1 - tx) * ty
                + br[2] * tx * ty
            ))
            px[x, y] = (r, g, b, a)
    return out


def apply_flat_tile(mask, rgb, opacity):
    w, h = mask.size
    out = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    px = out.load()
    mpx = mask.load()
    for y in range(h):
        for x in range(w):
            a = int(round(mpx[x, y] * opacity))
            if a > 0:
                px[x, y] = (rgb[0], rgb[1], rgb[2], a)
    return out


def main():
    if len(sys.argv) != 2:
        sys.exit("usage: gen_icons.py <out_dir>")
    out_dir = sys.argv[1]
    os.makedirs(out_dir, exist_ok=True)
    mask = build_around_view_mask(99, ss=4)

    icons = {
        "icon.png": apply_bilinear_tile(
            mask,
            hex_rgb("#23e4c5"),
            hex_rgb("#32b6ba"),
            hex_rgb("#758cd7"),
            hex_rgb("#8763cc"),
        ),
        "icon_night.png": apply_bilinear_tile(
            mask,
            hex_rgb("#2ab8aa"),
            hex_rgb("#2d9aa3"),
            hex_rgb("#4c61b4"),
            hex_rgb("#4d3fae"),
        ),
        "icon_disabled.png": apply_flat_tile(mask, hex_rgb("#62797f"), 0.2),
        "icon_disabled_night.png": apply_flat_tile(mask, hex_rgb("#62797f"), 0.4),
    }
    for name, img in icons.items():
        img.save(os.path.join(out_dir, name), format="PNG", optimize=True)
    print(f"Generated 4 Gen5W launcher icons in {out_dir}")


if __name__ == "__main__":
    main()
