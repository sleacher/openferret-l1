#!/usr/bin/env python3
"""Render 4 high-resolution CAD Phong views of the 5 OpenFerret-L1 enclosure STLs
using scripts/stl_rasterizer (C++17) + Pillow LANCZOS downsampling and clean non-crossing callouts.
"""

from __future__ import annotations
import math
import os
import subprocess
import tempfile
from PIL import Image, ImageDraw, ImageFont

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(SCRIPT_DIR)
STL_DIR = os.path.join(ROOT_DIR, "mechanical/stl")
OUT_DIR = os.path.join(ROOT_DIR, "mechanical/renders")
RASTERIZER = os.path.join(SCRIPT_DIR, "stl_rasterizer")

PARTS = {
    "01": (os.path.join(STL_DIR, "01_front_optical_bezel.stl"), (76, 88, 106), "01 Front Bezel (ASA)"),
    "02": (os.path.join(STL_DIR, "02_optical_bench_chassis.stl"), (86, 124, 166), "02 Optical Bench (PETG-CF)"),
    "03": (os.path.join(STL_DIR, "03_rear_shell_cover.stl"), (92, 106, 124), "03 Rear Cover (PETG)"),
    "04": (os.path.join(STL_DIR, "04_ergonomic_battery_grip.stl"), (54, 102, 118), "04 Battery Grip (21700)"),
    "05": (os.path.join(STL_DIR, "05_smartphone_clamp_mount.stl"), (226, 108, 40), "05 Phone Clamp (ABS)"),
}


def load_font(size: int, bold: bool = False):
    candidates = [
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
    ]
    for p in candidates:
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def project_pt(p, eye, target, up, fov_deg, w, h):
    def sub(a, b):
        return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
    def dot(a, b):
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
    def cross(a, b):
        return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
    def norm(v):
        l = math.sqrt(dot(v, v)) or 1.0
        return (v[0] / l, v[1] / l, v[2] / l)

    fwd = norm(sub(target, eye))
    right = norm(cross(fwd, up))
    cu = cross(right, fwd)
    d = sub(p, eye)
    xc, yc, zc = dot(d, right), dot(d, cu), dot(d, fwd)
    f = 1.0 / math.tan(math.radians(fov_deg) * 0.5)
    aspect = w / h
    sx = (xc * (f / aspect) / zc * 0.5 + 0.5) * w
    sy = (0.5 - yc * f / zc * 0.5) * h
    return sx, sy


def draw_callout(draw: ImageDraw.ImageDraw, target_xy, text_xy, text: str, font, side: str = "auto", dot_col="#DC2626"):
    """side='left_col' -> box right-aligned near lx or left-aligned so leader goes rightward to target;
       side='right_col' -> box on right side so leader goes leftward to target."""
    tx, ty = target_xy
    lx, ly = text_xy
    tw, th = draw.textbbox((0, 0), text, font=font)[2:]
    pad_x, pad_y = 9, 5
    box_w = tw + 2 * pad_x

    if side == "auto":
        side = "left_col" if lx < tx else "right_col"

    if side == "left_col":
        # Box sits to the left; if lx near left margin, treat lx as left edge
        bx0, bx1 = lx, lx + box_w
        attach_x = bx1
        elbow = (bx1 + 14, ly)
    else:
        # Box sits on right side; treat lx as right edge
        bx0, bx1 = lx - box_w, lx
        attach_x = bx0
        elbow = (bx0 - 14, ly)

    by0, by1 = ly - th / 2 - pad_y, ly + th / 2 + pad_y
    draw.line([target_xy, elbow, (attach_x, ly)], fill="#1E293B", width=2)
    draw.ellipse([tx - 4.5, ty - 4.5, tx + 4.5, ty + 4.5], fill=dot_col, outline="#FFFFFF", width=1)
    draw.rounded_rectangle([bx0, by0, bx1, by1], radius=5, fill="#FFFFFFF2", outline="#334155", width=1)
    draw.text((bx0 + pad_x, by0 + pad_y - 1), text, fill="#0F172A", font=font)


def render_view(out_png: str, title: str, subtitle: str, eye, target, up, fov_deg: float,
                part_offsets: dict, callouts: list, clip_y_max: float | None = None,
                show_legend: bool = True):
    W, H = 1280, 860
    SS = 2
    with tempfile.NamedTemporaryFile(suffix=".ppm", delete=False) as tf:
        ppm_path = tf.name

    try:
        cmd = [
            RASTERIZER,
            "--out", ppm_path,
            "--width", str(W * SS),
            "--height", str(H * SS),
            "--fov", str(fov_deg),
            "--eye", *map(str, eye),
            "--target", *map(str, target),
            "--up", *map(str, up),
        ]
        if clip_y_max is not None:
            cmd += ["--clip-y-max", str(clip_y_max)]
        for key in ("01", "02", "03", "04", "05"):
            if key not in part_offsets:
                continue
            stl_p, rgb, _ = PARTS[key]
            ox, oy, oz = part_offsets[key]
            cmd += ["--part", stl_p, str(rgb[0]), str(rgb[1]), str(rgb[2]), str(ox), str(oy), str(oz)]

        subprocess.run(cmd, check=True)
        img = Image.open(ppm_path).convert("RGBA")
        img = img.resize((W, H), Image.Resampling.LANCZOS)
    finally:
        if os.path.exists(ppm_path):
            os.remove(ppm_path)

    draw = ImageDraw.Draw(img, "RGBA")
    f_title = load_font(22, bold=True)
    f_sub = load_font(13, bold=False)
    f_lbl = load_font(12, bold=True)
    f_leg = load_font(12, bold=False)

    # Top title banner
    draw.rectangle([0, 0, W, 62], fill="#0F172AE8")
    draw.text((22, 10), title, fill="#F8FAFC", font=f_title)
    draw.text((22, 38), subtitle, fill="#93C5FD", font=f_sub)

    # Callout markers
    for pt3d, text_xy, label, side in callouts:
        px, py = project_pt(pt3d, eye, target, up, fov_deg, W, H)
        draw_callout(draw, (px, py), text_xy, label, f_lbl, side=side)

    # Bottom Legend Strip centered & unclipped
    if show_legend:
        draw.rectangle([0, H - 38, W, H], fill="#0F172AE8")
        lx = 26
        for key in ("01", "02", "03", "04", "05"):
            _, rgb, desc = PARTS[key]
            draw.rectangle([lx, H - 26, lx + 14, H - 12], fill=rgb + (255,), outline="#CBD5E1", width=1)
            draw.text((lx + 20, H - 26), desc, fill="#E2E8F0", font=f_leg)
            bbox = draw.textbbox((0, 0), desc, font=f_leg)
            lx += (bbox[2] - bbox[0]) + 46

    os.makedirs(os.path.dirname(out_png), exist_ok=True)
    img.convert("RGB").save(out_png, "PNG")
    print(f"Saved {out_png} ({W}x{H})")


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    zero = {k: (0.0, 0.0, 0.0) for k in ("01", "02", "03", "04", "05")}

    # 1. Front Isometric Assembly (pulled back so full Y=[-142..+86] fits inside Y=62..822)
    # Note: eye.x > 0, eye.z < 0 -> world +X projects LEFT, world -X projects RIGHT!
    render_view(
        os.path.join(OUT_DIR, "enclosure_front_iso.png"),
        "OpenFerret-L1 Enclosure — Front Isometric Assembly",
        "All 5 Watertight Parts Assembled  |  104 mm Stereo Baseline  |  144 x 44 x 34 mm Optical Head",
        eye=(210.0, 42.0, -375.0),
        target=(0.0, -28.0, 16.0),
        up=(0.0, 1.0, 0.0),
        fov_deg=41.0,
        part_offsets=zero,
        callouts=[
            # Left column (for world +X & top/bottom)
            ((0.0, 62.0, 16.0), (48, 125), "Cold-Shoe Smartphone Clamp", "left_col"),
            ((52.0, 0.0, 0.0), (48, 255), "Right OV9281 + 850nm BPF (X=+52)", "left_col"),
            ((29.0, 0.0, 0.0), (48, 340), "VL53L8CX dToF + 850nm LEDs (X=+29)", "left_col"),
            ((0.0, -92.0, 16.0), (48, 660), "Fluted 21700 Battery Grip (36x118 mm)", "left_col"),
            # Right column (for world -X & center)
            ((0.0, 0.0, 0.0), (1232, 195), "MS-A075V ToF + RGB Window (X=0)", "right_col"),
            ((-29.0, 0.0, 0.0), (1232, 310), "DOE Laser Clamp Ø12.4 mm (X=-29)", "right_col"),
            ((-52.0, 0.0, 0.0), (1232, 415), "Left OV9281 (104 mm Stereo, X=-52)", "right_col"),
        ],
    )

    # 2. Rear Isometric Assembly
    # eye.x < 0, eye.z > 0 -> world -X projects LEFT, world +X projects RIGHT!
    render_view(
        os.path.join(OUT_DIR, "enclosure_rear_iso.png"),
        "OpenFerret-L1 Enclosure — Rear Isometric View",
        "Rear WS2812B 5-LED Proximity Distance Bar, Dual Cooling Louvers & 1/4\"-20 Tripod/Grip Interface",
        eye=(-210.0, 42.0, 385.0),
        target=(0.0, -28.0, 16.0),
        up=(0.0, 1.0, 0.0),
        fov_deg=41.0,
        part_offsets=zero,
        callouts=[
            ((-68.0, 16.5, 34.0), (48, 215), "4x M2x25 mm Tie-Rod Fasteners", "left_col"),
            ((-45.0, 0.0, 34.0), (48, 315), "Convection Cooling Louvers (X=±42/±48)", "left_col"),
            ((0.0, -24.0, 16.0), (48, 560), "1/4\"-20 Brass Lug -> Grip Flange", "left_col"),
            ((0.0, 56.0, 17.0), (1232, 135), "Top Cold-Shoe Rail + Clamp", "right_col"),
            ((0.0, 6.0, 34.0), (1232, 245), "5x WS2812B Distance Bar Slot (44x6 mm)", "right_col"),
        ],
    )

    # 3. Exploded View (world -Z = right-front, +Z = left-rear, pulled back for complete Y range)
    exploded = {
        "01": (0.0, 0.0, -72.0),
        "02": (0.0, 0.0, 0.0),
        "03": (0.0, 0.0, 72.0),
        "04": (0.0, -45.0, 0.0),
        "05": (0.0, 38.0, 0.0),
    }
    render_view(
        os.path.join(OUT_DIR, "enclosure_exploded.png"),
        "OpenFerret-L1 Enclosure — 5-Part Exploded Assembly Diagram",
        "Serviceable Modular Stack along Optical Z-Axis & Vertical Mounting Y-Axis",
        eye=(295.0, 55.0, -355.0),
        target=(0.0, -25.0, 16.0),
        up=(0.0, 1.0, 0.0),
        fov_deg=42.0,
        part_offsets=exploded,
        callouts=[
            ((58.0, 6.0, 104.0), (48, 210), "03 Rear Shell Cover (22.9 cm^3)", "left_col"),
            ((0.0, 14.0, 22.0), (48, 330), "02 Optical Bench Chassis (64.7 cm^3)", "left_col"),
            ((0.0, -105.0, 16.0), (48, 670), "04 21700 Battery Grip (60.3 cm^3)", "left_col"),
            ((0.0, 92.0, 17.0), (1232, 140), "05 Phone Clamp (8.5 cm^3)", "right_col"),
            ((0.0, 12.0, -68.0), (1232, 430), "01 Front Bezel (1176 tris, 30.5 cm^3)", "right_col"),
        ],
    )

    # 4. Horizontal Plane Cross-Section (Y <= 0.0)
    render_view(
        os.path.join(OUT_DIR, "enclosure_cross_section.png"),
        "OpenFerret-L1 Enclosure — Horizontal Mid-Plane Section Cut (Y <= 0 mm)",
        "Two-Tier Optical Bench Bulkhead (Z=22 mm), 5 Sensor Bays (>=2.9 mm Wall Clearances) & Rear Main PCB Chamber",
        eye=(68.0, 155.0, -155.0),
        target=(0.0, -5.0, 17.0),
        up=(0.0, 1.0, 0.0),
        fov_deg=32.0,
        part_offsets={"01": (0.0, 0.0, -2.5), "02": (0.0, 0.0, 0.0), "03": (0.0, 0.0, 2.5)},
        clip_y_max=0.0,
        callouts=[
            # Left side (world +X)
            ((52.0, 0.0, 13.0), (48, 200), "R-OV9281 Bay (Gap >=2.9 mm)", "left_col"),
            ((0.0, 0.0, 13.0), (48, 610), "MS-A075V Bay (36.6x36.6 mm)", "left_col"),
            ((29.0, 0.0, 13.0), (48, 725), "Opt Sub-PCB Pocket (14.6x32.8 mm)", "left_col"),
            # Right side (world -X and rear +Z)
            ((0.0, 0.0, 25.0), (1232, 185), "Rear Main PCB Cavity (130.6x37.4 mm)", "right_col"),
            ((-52.0, 0.0, 13.0), (1232, 300), "L-OV9281 Bay (25.6x26 mm, Z=4..22)", "right_col"),
            ((-29.0, 0.0, 13.0), (1232, 680), "Laser Bore Ø12.4 mm (Gap 4.0 mm)", "right_col"),
        ],
    )


if __name__ == "__main__":
    main()
