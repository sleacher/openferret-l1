#!/usr/bin/env python3
"""Generate 4 publication-grade engineering plots (SVG + 2x DPI PNG) for OpenFerret-L1 datasheet.
All SVG text is XML-escaped via html.escape() and rasterized via Playwright Chromium.
"""

from __future__ import annotations
import html
import math
import os
from typing import List, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(SCRIPT_DIR)
FIG_DIR = os.path.join(ROOT_DIR, "datasheet/figures")


def esc(s: str) -> str:
    return html.escape(str(s), quote=True)


def svg_header(w: int, h: int, bg: str = "#FFFFFF") -> List[str]:
    return [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}" font-family="DejaVu Sans, Arial, sans-serif">',
        f'<rect width="{w}" height="{h}" fill="{bg}"/>',
        f'<rect x="1" y="1" width="{w - 2}" height="{h - 2}" fill="none" stroke="#CBD5E1" stroke-width="1.2" rx="6"/>',
    ]


def plot_1_stereo_depth_error(svg_path: str) -> None:
    W, H = 960, 540
    L, R, T, B = 84, 920, 74, 466
    pw, ph = R - L, B - T
    xmin, xmax = 150.0, 1000.0
    ymin, ymax = 0.0, 2.5

    def sx(z: float) -> float:
        return L + (z - xmin) / (xmax - xmin) * pw

    def sy(err: float) -> float:
        return B - max(0.0, min(ymax, err) - ymin) / (ymax - ymin) * ph

    p = svg_header(W, H)
    p.append(f'<text x="32" y="34" font-size="18" font-weight="bold" fill="#0F172A">{esc("OpenFerret-L1 Depth Noise vs. Working Distance (B = 104 mm vs. 56 mm Reference)")}</text>')
    p.append(f'<text x="32" y="54" font-size="11.5" fill="#475569">{esc("Analytical Stereo Triangulation Sigma_Z = Z^2 * sigma_d / (f * B), f = 700 px, sigma_d = 0.08 px + MS-A075V Inverse-Variance Fusion")}</text>')

    # Optimal accuracy band 200..450 mm
    p.append(f'<rect x="{sx(200):.1f}" y="{T}" width="{sx(450) - sx(200):.1f}" height="{ph}" fill="#DCFCE7" fill-opacity="0.65"/>')
    p.append(f'<text x="{(sx(200) + sx(450)) / 2:.1f}" y="{T + 18}" font-size="11" font-weight="bold" text-anchor="middle" fill="#166534">{esc("Optimal Scan Window (200-450 mm, <=0.22 mm RMS)")}</text>')

    # Grid lines
    for zv in range(200, 1001, 100):
        xx = sx(zv)
        p.append(f'<line x1="{xx:.1f}" y1="{T}" x2="{xx:.1f}" y2="{B}" stroke="#E2E8F0" stroke-width="1"/>')
        p.append(f'<text x="{xx:.1f}" y="{B + 20}" font-size="11" text-anchor="middle" fill="#334155">{zv}</text>')
    p.append(f'<text x="{sx(150):.1f}" y="{B + 20}" font-size="11" text-anchor="middle" fill="#334155">150</text>')

    for k in range(6):
        ev = k * 0.5
        yy = sy(ev)
        p.append(f'<line x1="{L}" y1="{yy:.1f}" x2="{R}" y2="{yy:.1f}" stroke="#E2E8F0" stroke-width="1"/>')
        p.append(f'<text x="{L - 10}" y="{yy + 4:.1f}" font-size="11" text-anchor="end" fill="#334155">{ev:.1f}</text>')

    # Axes box
    p.append(f'<rect x="{L}" y="{T}" width="{pw}" height="{ph}" fill="none" stroke="#334155" stroke-width="1.5"/>')
    p.append(f'<text x="{(L + R) / 2:.1f}" y="{H - 22}" font-size="12.5" font-weight="bold" text-anchor="middle" fill="#0F172A">{esc("Target Working Distance Z (mm)")}</text>')
    p.append(f'<text x="24" y="{(T + B) / 2:.1f}" font-size="12.5" font-weight="bold" text-anchor="middle" transform="rotate(-90 24 {(T + B) / 2:.1f})" fill="#0F172A">{esc("RMS Depth Error sigma_Z (mm)")}</text>')

    zs = [150.0 + i * 10.0 for i in range(86)]
    pts_s104, pts_s56, pts_itof, pts_fused = [], [], [], []
    for z in zs:
        e104 = (z * z * 0.08) / (700.0 * 104.0)
        e56 = (z * z * 0.08) / (700.0 * 56.0)
        eitof = 1.05 + 0.0011 * z
        efused = 1.0 / math.sqrt(1.0 / (e104 * e104) + 1.0 / (eitof * eitof))
        pts_s104.append(f"{sx(z):.1f},{sy(e104):.1f}")
        pts_s56.append(f"{sx(z):.1f},{sy(e56):.1f}")
        pts_itof.append(f"{sx(z):.1f},{sy(eitof):.1f}")
        pts_fused.append(f"{sx(z):.1f},{sy(efused):.1f}")

    p.append(f'<polyline points="{" ".join(pts_s56)}" fill="none" stroke="#94A3B8" stroke-width="2.2" stroke-dasharray="6,4"/>')
    p.append(f'<polyline points="{" ".join(pts_itof)}" fill="none" stroke="#D97706" stroke-width="2.4" stroke-dasharray="4,3"/>')
    p.append(f'<polyline points="{" ".join(pts_s104)}" fill="none" stroke="#2563EB" stroke-width="2.8"/>')
    p.append(f'<polyline points="{" ".join(pts_fused)}" fill="none" stroke="#059669" stroke-width="2.8"/>')

    # Operating Callouts
    z300_err = (300.0 * 300.0 * 0.08) / (700.0 * 104.0)
    p.append(f'<circle cx="{sx(300):.1f}" cy="{sy(z300_err):.1f}" r="5" fill="#059669" stroke="#FFFFFF" stroke-width="1.5"/>')
    p.append(f'<rect x="{sx(245):.1f}" y="{sy(0.45):.1f}" width="175" height="24" rx="4" fill="#FFFFFF" stroke="#059669" stroke-width="1.2"/>')
    p.append(f'<text x="{sx(245) + 8:.1f}" y="{sy(0.45) + 16:.1f}" font-size="11" font-weight="bold" fill="#065F46">{esc("Z=300 mm: 0.10 mm RMS")}</text>')

    # Legend box top-left inside plot
    lx, ly = L + 18, T + 34
    p.append(f'<rect x="{lx}" y="{ly}" width="315" height="96" rx="5" fill="#FFFFFFEE" stroke="#CBD5E1" stroke-width="1"/>')
    leg = [
        ("#059669", "none", "Fused Stereo + iToF (OpenFerret-L1)"),
        ("#2563EB", "none", "OV9281 Stereo Only (B = 104 mm)"),
        ("#D97706", "4,3", "MS-A075V iToF Depth Only (~1.4-2.2 mm)"),
        ("#94A3B8", "6,4", "Reference Compact Scanner (B = 56 mm)"),
    ]
    for idx, (col, dash, lbl) in enumerate(leg):
        yy = ly + 18 + idx * 20
        d_attr = f' stroke-dasharray="{dash}"' if dash != "none" else ""
        p.append(f'<line x1="{lx + 12}" y1="{yy}" x2="{lx + 42}" y2="{yy}" stroke="{col}" stroke-width="2.6"{d_attr}/>')
        p.append(f'<text x="{lx + 50}" y="{yy + 4}" font-size="11" fill="#1E293B">{esc(lbl)}</text>')

    p.append('</svg>')
    with open(svg_path, "w") as f:
        f.write("\n".join(p))


def plot_2_power_budget(svg_path: str) -> None:
    W, H = 960, 540
    L, R, T, B = 84, 650, 82, 462
    pw, ph = R - L, B - T
    ymax = 8.5

    def sy(w_val: float) -> float:
        return B - (w_val / ymax) * ph

    p = svg_header(W, H)
    p.append(f'<text x="32" y="34" font-size="18" font-weight="bold" fill="#0F172A">{esc("OpenFerret-L1 Power Budget & USB-C / 21700 Battery Envelope")}</text>')
    p.append(f'<text x="32" y="54" font-size="11.5" fill="#475569">{esc("Subsystem Rail Breakdown across Operating Modes vs. 7.5 W USB-C 5V/1.5A Limit & 18.0 Wh 21700 Aux Pack")}</text>')

    for wv in range(0, 9):
        yy = sy(wv)
        p.append(f'<line x1="{L}" y1="{yy:.1f}" x2="{R}" y2="{yy:.1f}" stroke="#E2E8F0" stroke-width="1"/>')
        p.append(f'<text x="{L - 10}" y="{yy + 4:.1f}" font-size="11" text-anchor="end" fill="#334155">{wv:.1f} W</text>')

    p.append(f'<rect x="{L}" y="{T}" width="{pw}" height="{ph}" fill="none" stroke="#334155" stroke-width="1.5"/>')

    modes = [
        ("Safe Idle", [("RP2040+Hub", 0.45, "#2563EB"), ("Idle Rails", 0.25, "#0D9488"), ("LEDs/Stat", 0.15, "#64748B")]),
        ("Stereo Only", [("RP2040+Hub", 0.80, "#2563EB"), ("Dual OV9281", 0.95, "#7C3AED"), ("dToF+Bar", 0.40, "#0D9488")]),
        ("Hybrid Scan (Typ)", [("RP2040+Hub", 1.02, "#2563EB"), ("Dual OV9281", 0.95, "#7C3AED"), ("MS-A075V", 1.55, "#0D9488"), ("Laser+IR", 0.83, "#EA580C")]),
        ("Hybrid Peak", [("RP2040+Hub", 1.15, "#2563EB"), ("Dual OV9281", 1.05, "#7C3AED"), ("MS-A075V", 1.93, "#0D9488"), ("Laser+IR", 1.32, "#EA580C")]),
    ]

    bar_w = 88
    step = pw / len(modes)
    for idx, (mname, segs) in enumerate(modes):
        cx = L + (idx + 0.5) * step
        bx0 = cx - bar_w / 2
        y_acc = 0.0
        for sname, watts, col in segs:
            y0 = sy(y_acc + watts)
            y1 = sy(y_acc)
            p.append(f'<rect x="{bx0:.1f}" y="{y0:.1f}" width="{bar_w}" height="{y1 - y0:.1f}" fill="{col}" stroke="#FFFFFF" stroke-width="1"/>')
            if y1 - y0 > 18:
                p.append(f'<text x="{cx:.1f}" y="{(y0 + y1) / 2 + 4:.1f}" font-size="10" font-weight="bold" text-anchor="middle" fill="#FFFFFF">{watts:.2f} W</text>')
            y_acc += watts
        p.append(f'<text x="{cx:.1f}" y="{sy(y_acc) - 8:.1f}" font-size="12" font-weight="bold" text-anchor="middle" fill="#0F172A">{y_acc:.2f} W</text>')
        p.append(f'<text x="{cx:.1f}" y="{B + 22}" font-size="11.5" font-weight="bold" text-anchor="middle" fill="#1E293B">{esc(mname)}</text>')

    # 7.5 W USB-C 5V/1.5A ceiling
    y_lim = sy(7.5)
    p.append(f'<line x1="{L}" y1="{y_lim:.1f}" x2="{R}" y2="{y_lim:.1f}" stroke="#DC2626" stroke-width="2.2" stroke-dasharray="7,4"/>')
    p.append(f'<text x="{L + 10}" y="{y_lim - 7:.1f}" font-size="11" font-weight="bold" fill="#B91C1C">{esc("USB-C 5.0 V / 1.5 A Limit (7.50 W) -> 27% Continuous Margin")}</text>')

    # Right summary card + Legend
    cx0 = 678
    p.append(f'<rect x="{cx0}" y="{T}" width="252" height="172" rx="6" fill="#F8FAFC" stroke="#CBD5E1" stroke-width="1.2"/>')
    p.append(f'<text x="{cx0 + 14}" y="{T + 24}" font-size="12.5" font-weight="bold" fill="#0F172A">{esc("Subsystem Power Rails")}</text>')
    items = [
        ("#EA580C", "850nm DOE Laser + IR Markers"),
        ("#0D9488", "MS-A075V iToF+RGB & dToF"),
        ("#7C3AED", "Dual OV9281 Shutter Stereo"),
        ("#2563EB", "RP2040 + USB2514B + Regs"),
        ("#64748B", "WS2812B LED Bar & Idle"),
    ]
    for i, (col, lbl) in enumerate(items):
        yy = T + 44 + i * 24
        p.append(f'<rect x="{cx0 + 14}" y="{yy - 10}" width="14" height="14" rx="2" fill="{col}"/>')
        p.append(f'<text x="{cx0 + 36}" y="{yy + 1}" font-size="11" fill="#1E293B">{esc(lbl)}</text>')

    p.append(f'<rect x="{cx0}" y="{T + 190}" width="252" height="190" rx="6" fill="#EFF6FF" stroke="#93C5FD" stroke-width="1.2"/>')
    p.append(f'<text x="{cx0 + 14}" y="{T + 214}" font-size="12.5" font-weight="bold" fill="#1E3A8A">{esc("21700 Grip Endurance")}</text>')
    lines = [
        "Cell: 5000 mAh / 18.0 Wh Li-Ion",
        "Boost Eff (U2/OR-ing): 86% typ",
        "Usable Energy: 15.5 Wh",
        "Typ Scan (4.35 W): 3.5 hrs",
        "Stereo Only (2.15 W): 7.2 hrs",
        "Ports: 4x AP2161 500mA Limit",
    ]
    for i, ln in enumerate(lines):
        p.append(f'<text x="{cx0 + 14}" y="{T + 240 + i * 22}" font-size="11" fill="#1E293B">{esc(ln)}</text>')

    p.append('</svg>')
    with open(svg_path, "w") as f:
        f.write("\n".join(p))


def plot_3_laser_safety_thermal(svg_path: str) -> None:
    W, H = 1040, 540
    p = svg_header(W, H)
    p.append(f'<text x="32" y="34" font-size="18" font-weight="bold" fill="#0F172A">{esc("IEC 60825-1 Class 1 Safety Envelope & Closed-Loop Thermal / Current Protection")}</text>')
    p.append(f'<text x="32" y="54" font-size="11.5" fill="#475569">{esc("Left: 850 nm DOE Irradiance vs. VL53L8CX Proximity Cutoff (120/140 mm)  |  Right: 55 C / 48 C NTC Thermal Hysteresis & 254 mA CC Clamp")}</text>')

    # Panel A (Left): X=76..480, Y=88..466
    L1, R1, T1, B1 = 76, 480, 88, 466
    pw1, ph1 = R1 - L1, B1 - T1

    def ax(d: float) -> float:
        return L1 + (d - 40.0) / (500.0 - 40.0) * pw1

    def ay(mw: float) -> float:
        return B1 - (mw / 1.4) * ph1

    # Shaded hazard/hyst/safe bands
    p.append(f'<rect x="{L1}" y="{T1}" width="{ax(120) - L1:.1f}" height="{ph1}" fill="#FEE2E2" fill-opacity="0.7"/>')
    p.append(f'<rect x="{ax(120):.1f}" y="{T1}" width="{ax(140) - ax(120):.1f}" height="{ph1}" fill="#FEF3C7" fill-opacity="0.8"/>')
    p.append(f'<rect x="{ax(140):.1f}" y="{T1}" width="{R1 - ax(140):.1f}" height="{ph1}" fill="#DCFCE7" fill-opacity="0.5"/>')

    for dv in (100, 200, 300, 400, 500):
        xx = ax(dv)
        p.append(f'<line x1="{xx:.1f}" y1="{T1}" x2="{xx:.1f}" y2="{B1}" stroke="#E2E8F0" stroke-width="1"/>')
        p.append(f'<text x="{xx:.1f}" y="{B1 + 18}" font-size="10.5" text-anchor="middle" fill="#334155">{dv}</text>')
    for kv in range(0, 8):
        mv = kv * 0.2
        yy = ay(mv)
        p.append(f'<line x1="{L1}" y1="{yy:.1f}" x2="{R1}" y2="{yy:.1f}" stroke="#E2E8F0" stroke-width="1"/>')
        p.append(f'<text x="{L1 - 8}" y="{yy + 4:.1f}" font-size="10.5" text-anchor="end" fill="#334155">{mv:.1f}</text>')

    p.append(f'<rect x="{L1}" y="{T1}" width="{pw1}" height="{ph1}" fill="none" stroke="#334155" stroke-width="1.4"/>')
    p.append(f'<text x="{(L1 + R1) / 2:.1f}" y="{H - 22}" font-size="11.5" font-weight="bold" text-anchor="middle" fill="#0F172A">{esc("Distance from 850 nm DOE Aperture (mm)")}</text>')
    p.append(f'<text x="24" y="{(T1 + B1) / 2:.1f}" font-size="11.5" font-weight="bold" text-anchor="middle" transform="rotate(-90 24 {(T1 + B1) / 2:.1f})" fill="#0F172A">{esc("7 mm Aperture Power (mW)")}</text>')

    # Class 1 AEL 850nm line (~0.78 mW)
    y_ael = ay(0.78)
    p.append(f'<line x1="{L1}" y1="{y_ael:.1f}" x2="{R1}" y2="{y_ael:.1f}" stroke="#DC2626" stroke-width="2" stroke-dasharray="6,4"/>')
    p.append(f'<text x="{R1 - 8}" y="{y_ael - 6:.1f}" font-size="10.5" font-weight="bold" text-anchor="end" fill="#B91C1C">{esc("IEC 60825-1 Class 1 AEL (0.78 mW)")}</text>')

    # Uninterlocked vs Interlocked 7mm power
    un_pts, int_pts = [], []
    for d in range(40, 501, 5):
        # 50 mW spread over ~0.35 sterad -> 7mm aperture collects ~ (38.5 / (0.35*d^2)) * 50 mW * 1.15 hotspot
        mw = min(1.35, (38.5 / (0.28 * d * d)) * 60.0)
        un_pts.append(f"{ax(d):.1f},{ay(mw):.1f}")
        eff = 0.0 if d < 120 else mw
        int_pts.append(f"{ax(d):.1f},{ay(eff):.1f}")
    p.append(f'<polyline points="{" ".join(un_pts)}" fill="none" stroke="#94A3B8" stroke-width="2" stroke-dasharray="4,3"/>')
    p.append(f'<polyline points="{" ".join(int_pts)}" fill="none" stroke="#059669" stroke-width="2.8"/>')
    p.append(f'<text x="{L1 + 8}" y="{ay(0.34):.1f}" font-size="9.5" font-weight="bold" fill="#991B1B">{esc("TRIP <120mm")}</text>')
    p.append(f'<text x="{L1 + 8}" y="{ay(0.34) + 13:.1f}" font-size="9" fill="#991B1B">{esc("(0 mW)")}</text>')
    p.append(f'<text x="{ax(320):.1f}" y="{T1 + 22}" font-size="10.5" font-weight="bold" text-anchor="middle" fill="#166534">{esc("Interlocked Class 1 Safe Zone >=140mm")}</text>')

    # Panel B (Right): X=586..1004, Y=88..466
    L2, R2, T2, B2 = 586, 1004, 88, 466
    pw2, ph2 = R2 - L2, B2 - T2

    def tx(t_min: float) -> float:
        return L2 + (t_min / 12.0) * pw2

    def ty_c(deg: float) -> float:
        return B2 - (deg - 20.0) / (65.0 - 20.0) * ph2

    for tm in range(0, 13, 2):
        xx = tx(tm)
        p.append(f'<line x1="{xx:.1f}" y1="{T2}" x2="{xx:.1f}" y2="{B2}" stroke="#E2E8F0" stroke-width="1"/>')
        p.append(f'<text x="{xx:.1f}" y="{B2 + 18}" font-size="10.5" text-anchor="middle" fill="#334155">{tm}</text>')
    for dg in (25, 35, 45, 55, 65):
        yy = ty_c(dg)
        p.append(f'<line x1="{L2}" y1="{yy:.1f}" x2="{R2}" y2="{yy:.1f}" stroke="#E2E8F0" stroke-width="1"/>')
        p.append(f'<text x="{L2 - 8}" y="{yy + 4:.1f}" font-size="10.5" text-anchor="end" fill="#334155">{dg}</text>')

    # Thermal hysteresis band 48..55 C
    p.append(f'<rect x="{L2}" y="{ty_c(55):.1f}" width="{pw2}" height="{ty_c(48) - ty_c(55):.1f}" fill="#FEF3C7" fill-opacity="0.7"/>')
    p.append(f'<line x1="{L2}" y1="{ty_c(55):.1f}" x2="{R2}" y2="{ty_c(55):.1f}" stroke="#DC2626" stroke-width="1.8" stroke-dasharray="6,3"/>')
    p.append(f'<line x1="{L2}" y1="{ty_c(48):.1f}" x2="{R2}" y2="{ty_c(48):.1f}" stroke="#D97706" stroke-width="1.8" stroke-dasharray="4,3"/>')
    p.append(f'<rect x="{L2}" y="{T2}" width="{pw2}" height="{ph2}" fill="none" stroke="#334155" stroke-width="1.4"/>')

    # Temperature profile curve: steady heating under blocked airflow -> trips 55C at t=6.0m -> cools to 48C at t=9.0m -> re-arms!
    t_curve = [(0, 26), (1.5, 34), (3.0, 42), (4.5, 49), (6.0, 55.0), (6.8, 52.5), (7.8, 50.0), (9.0, 48.0), (10.5, 51.5), (12.0, 54.0)]
    t_poly = " ".join(f"{tx(tm):.1f},{ty_c(dg):.1f}" for tm, dg in t_curve)
    p.append(f'<polyline points="{t_poly}" fill="none" stroke="#2563EB" stroke-width="2.8"/>')

    # Current indicator step curve along bottom (scaled on axis: 0 mA -> 22C, 180 mA -> 32C)
    i_curve = [(0, 32), (6.0, 32), (6.02, 22), (9.0, 22), (9.02, 32), (12.0, 32)]
    i_poly = " ".join(f"{tx(tm):.1f},{ty_c(dg):.1f}" for tm, dg in i_curve)
    p.append(f'<polyline points="{i_poly}" fill="none" stroke="#EA580C" stroke-width="2.2"/>')

    p.append(f'<text x="{(L2 + R2) / 2:.1f}" y="{H - 22}" font-size="11.5" font-weight="bold" text-anchor="middle" fill="#0F172A">{esc("Stress Test Time (Minutes, Stalled Airflow)")}</text>')
    p.append(f'<text x="{L2 - 42}" y="{(T2 + B2) / 2:.1f}" font-size="11.5" font-weight="bold" text-anchor="middle" transform="rotate(-90 {L2 - 42} {(T2 + B2) / 2:.1f})" fill="#0F172A">{esc("Laser Barrel NTC Temp (C)")}</text>')
    p.append(f'<text x="{L2 + 10}" y="{ty_c(55) - 6:.1f}" font-size="10.5" font-weight="bold" fill="#B91C1C">{esc("Thermal Trip >= 55.0 C (PWM -> 0 mA)")}</text>')
    p.append(f'<text x="{R2 - 8}" y="{ty_c(48) + 14:.1f}" font-size="10" font-weight="bold" text-anchor="end" fill="#B45309">{esc("Hysteresis Clear <= 48.0 C")}</text>')
    p.append(f'<text x="{L2 + 10}" y="{ty_c(21.2):.1f}" font-size="9.5" font-weight="bold" fill="#C2410C">{esc("Q1 Cutout (180->0 mA)")}</text>')
    p.append(f'<text x="{R2 - 8}" y="{ty_c(21.2):.1f}" font-size="9.5" font-weight="bold" text-anchor="end" fill="#C2410C">{esc("CC 254 mA / SW 265 mA")}</text>')

    p.append('</svg>')
    with open(svg_path, "w") as f:
        f.write("\n".join(p))


def plot_4_imu_trigger_timing(svg_path: str) -> None:
    W, H = 1000, 540
    L, R, T, B = 235, 960, 82, 466
    pw = R - L
    tmax = 40.0  # ms

    def tx(ms: float) -> float:
        return L + (ms / tmax) * pw

    p = svg_header(W, H)
    p.append(f'<text x="32" y="34" font-size="18" font-weight="bold" fill="#0F172A">{esc("Real-Time Hardware Sync, Trigger & Safety Interlock Timing Diagram")}</text>')
    p.append(f'<text x="32" y="54" font-size="11.5" fill="#475569">{esc("RP2040 Dual-Core Determinism: 1 kHz Core-1 IMU + 30 Hz FSYNC + 15 Hz dToF Check + 25 kHz SN74LVC1G08 Hardware Gate (<1.2 ms Trip)")}</text>')

    for ms in range(0, 41, 5):
        xx = tx(ms)
        p.append(f'<line x1="{xx:.1f}" y1="{T}" x2="{xx:.1f}" y2="{B}" stroke="#E2E8F0" stroke-width="1"/>')
        p.append(f'<text x="{xx:.1f}" y="{B + 20}" font-size="11" text-anchor="middle" fill="#334155">{ms} ms</text>')

    p.append(f'<text x="{(L + R) / 2:.1f}" y="{H - 18}" font-size="12" font-weight="bold" text-anchor="middle" fill="#0F172A">{esc("Elapsed Capture Time (ms)")}</text>')

    channels = [
        ("ICM-42688-P SPI0 (1 kHz)", "#2563EB"),
        ("GPIO7 FSYNC (30 Hz)", "#7C3AED"),
        ("OV9281 Global Shutter", "#0D9488"),
        ("VL53L8CX I2C Poll (15 Hz)", "#D97706"),
        ("GPIO12 LASER_SAFETY_OK", "#16A34A"),
        ("U9 LASER_GATED_PWM", "#DC2626"),
    ]
    row_h = (B - T) / len(channels)

    # Fault vertical marker at t=28.0 ms (object <120 mm triggers immediate shutdown)
    p.append(f'<rect x="{tx(28.0):.1f}" y="{T}" width="{tx(40.0) - tx(28.0):.1f}" height="{B - T}" fill="#FEE2E2" fill-opacity="0.45"/>')

    for i, (cname, col) in enumerate(channels):
        y_base = T + (i + 0.78) * row_h
        y_hi = T + (i + 0.25) * row_h
        p.append(f'<line x1="{L}" y1="{y_base:.1f}" x2="{R}" y2="{y_base:.1f}" stroke="#F1F5F9" stroke-width="1"/>')
        p.append(f'<text x="{L - 12}" y="{(y_base + y_hi) / 2 + 4:.1f}" font-size="11" font-weight="bold" text-anchor="end" fill="#0F172A">{esc(cname)}</text>')

        if i == 0:  # 1 kHz SPI burst ticks
            for m in range(40):
                x0 = tx(m)
                p.append(f'<rect x="{x0:.1f}" y="{y_hi:.1f}" width="3.5" height="{y_base - y_hi:.1f}" fill="{col}"/>')
        elif i == 1:  # 30 Hz FSYNC at 2.0 ms and 35.3 ms
            pts = [(0, y_base), (2.0, y_base), (2.0, y_hi), (2.8, y_hi), (2.8, y_base),
                   (35.3, y_base), (35.3, y_hi), (36.1, y_hi), (36.1, y_base), (40.0, y_base)]
            p.append(f'<polyline points="{" ".join(f"{tx(x):.1f},{y:.1f}" for x, y in pts)}" fill="none" stroke="{col}" stroke-width="2.2"/>')
        elif i == 2:  # OV9281 4ms global exposure windows triggered after FSYNC
            for t0 in (2.2, 35.5):
                p.append(f'<rect x="{tx(t0):.1f}" y="{y_hi:.1f}" width="{tx(t0 + 4.0) - tx(t0):.1f}" height="{y_base - y_hi:.1f}" fill="{col}" fill-opacity="0.35" stroke="{col}" stroke-width="1.8"/>')
                p.append(f'<text x="{(tx(t0) + tx(t0 + 4.0)) / 2:.1f}" y="{(y_base + y_hi) / 2 + 4:.1f}" font-size="9.5" font-weight="bold" text-anchor="middle" fill="#0F766E">4 ms</text>')
        elif i == 3:  # VL53L8CX polls around t=10 ms and t=26.8..28.0 ms (tripping at 28.0 ms)
            for t0, lbl in ((8.0, "Poll OK (310mm)"), (26.8, "Trip (<120mm)")):
                w_p = tx(t0 + 1.2) - tx(t0)
                c_box = "#DC2626" if "Trip" in lbl else col
                p.append(f'<rect x="{tx(t0):.1f}" y="{y_hi:.1f}" width="{w_p:.1f}" height="{y_base - y_hi:.1f}" fill="{c_box}" fill-opacity="0.35" stroke="{c_box}" stroke-width="1.8"/>')
                p.append(f'<text x="{tx(t0) + w_p + 5:.1f}" y="{(y_base + y_hi) / 2 + 4:.1f}" font-size="10" font-weight="bold" fill="{c_box}">{esc(lbl)}</text>')
        elif i == 4:  # LASER_SAFETY_OK high until t=28.0 ms
            pts = [(0, y_hi), (28.0, y_hi), (28.0, y_base), (40.0, y_base)]
            p.append(f'<polyline points="{" ".join(f"{tx(x):.1f},{y:.1f}" for x, y in pts)}" fill="none" stroke="{col}" stroke-width="2.5"/>')
            p.append(f'<text x="{tx(14.0):.1f}" y="{y_hi - 5:.1f}" font-size="10" font-weight="bold" text-anchor="middle" fill="#15803D">ARMED (3.3 V)</text>')
            p.append(f'<text x="{tx(34.0):.1f}" y="{y_hi - 5:.1f}" font-size="10" font-weight="bold" text-anchor="middle" fill="#B91C1C">SAFE CUTOFF (0 V)</text>')
        elif i == 5:  # 25 kHz gated laser PWM envelope active up to t=28.0 ms, hard 0 V afterwards
            p.append(f'<rect x="{tx(0):.1f}" y="{y_hi:.1f}" width="{tx(28.0) - tx(0):.1f}" height="{y_base - y_hi:.1f}" fill="{col}" fill-opacity="0.22" stroke="{col}" stroke-width="1.6"/>')
            for pk in range(1, 56):
                xx = tx(pk * 0.5)
                p.append(f'<line x1="{xx:.1f}" y1="{y_hi:.1f}" x2="{xx:.1f}" y2="{y_base:.1f}" stroke="{col}" stroke-width="0.9"/>')
            p.append(f'<line x1="{tx(28.0):.1f}" y1="{y_base:.1f}" x2="{tx(40.0):.1f}" y2="{y_base:.1f}" stroke="{col}" stroke-width="2.5"/>')
            p.append(f'<text x="{R - 8}" y="{y_hi + 16:.1f}" font-size="9.5" font-weight="bold" text-anchor="end" fill="#991B1B">{esc("HW AND Cut (<8 ns gate / <1.2 ms sys)")}</text>')

    p.append(f'<rect x="{L}" y="{T}" width="{pw}" height="{B - T}" fill="none" stroke="#334155" stroke-width="1.4"/>')
    p.append(f'<line x1="{tx(28.0):.1f}" y1="{T}" x2="{tx(28.0):.1f}" y2="{B}" stroke="#DC2626" stroke-width="1.6" stroke-dasharray="5,3"/>')
    p.append('</svg>')
    with open(svg_path, "w") as f:
        f.write("\n".join(p))


def rasterize_plots(svg_paths: List[str]) -> None:
    from playwright.sync_api import sync_playwright

    with sync_playwright() as pw:
        browser = pw.chromium.launch(headless=True, args=["--no-sandbox", "--disable-gpu"])
        page = browser.new_page(device_scale_factor=2)
        for sp in svg_paths:
            png = os.path.splitext(sp)[0] + ".png"
            page.goto(f"file://{os.path.abspath(sp)}")
            page.locator("svg").first.screenshot(path=png)
            print(f"Generated {png}")
        browser.close()


def main() -> None:
    os.makedirs(FIG_DIR, exist_ok=True)
    jobs = [
        ("stereo_depth_error_vs_range.svg", plot_1_stereo_depth_error),
        ("power_budget_breakdown.svg", plot_2_power_budget),
        ("laser_thermal_and_iec60825.svg", plot_3_laser_safety_thermal),
        ("imu_trigger_timing_diagram.svg", plot_4_imu_trigger_timing),
    ]
    svgs = []
    for name, fn in jobs:
        sp = os.path.join(FIG_DIR, name)
        fn(sp)
        svgs.append(sp)
    rasterize_plots(svgs)


if __name__ == "__main__":
    main()
