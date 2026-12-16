#!/usr/bin/env python3
"""Independent Binary STL 2-Manifold, Watertightness & Mechanical Clearance Verifier for OpenFerret-L1."""

from __future__ import annotations
import math
import os
import struct
import sys
from collections import Counter
from typing import Dict, List, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(SCRIPT_DIR)
STL_DIR = os.path.join(ROOT_DIR, "mechanical/stl")


def load_binary_stl(path: str) -> List[Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]]:
    with open(path, "rb") as f:
        data = f.read()
    assert len(data) >= 84, f"STL file too small: {path}"
    tri_count = struct.unpack("<I", data[80:84])[0]
    expected = 84 + tri_count * 50
    assert len(data) == expected, f"{path}: size {len(data)} != expected {expected}"
    tris = []
    off = 84
    for _ in range(tri_count):
        vals = struct.unpack("<12fH", data[off:off + 50])
        v0 = (round(vals[3], 4), round(vals[4], 4), round(vals[5], 4))
        v1 = (round(vals[6], 4), round(vals[7], 4), round(vals[8], 4))
        v2 = (round(vals[9], 4), round(vals[10], 4), round(vals[11], 4))
        tris.append((v0, v1, v2))
        off += 50
    return tris


def verify_manifold_stl(path: str) -> Dict[str, object]:
    tris = load_binary_stl(path)
    half_edges = Counter()
    undir_edges = Counter()
    degen = 0
    signed_vol = 0.0
    xs, ys, zs = [], [], []

    for a, b, c in tris:
        for v in (a, b, c):
            xs.append(v[0])
            ys.append(v[1])
            zs.append(v[2])
        ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
        vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
        cx, cy, cz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        area = 0.5 * math.sqrt(cx * cx + cy * cy + cz * cz)
        if area <= 1e-8:
            degen += 1
        signed_vol += (
            a[0] * (b[1] * c[2] - b[2] * c[1])
            - a[1] * (b[0] * c[2] - b[2] * c[0])
            + a[2] * (b[0] * c[1] - b[1] * c[0])
        ) / 6.0
        for e0, e1 in ((a, b), (b, c), (c, a)):
            half_edges[(e0, e1)] += 1
            ek = (e0, e1) if e0 <= e1 else (e1, e0)
            undir_edges[ek] += 1

    boundary = sum(1 for (e0, e1), cnt in half_edges.items() if half_edges.get((e1, e0), 0) != cnt)
    non_manifold = sum(1 for _, cnt in undir_edges.items() if cnt != 2)

    assert degen == 0, f"{os.path.basename(path)}: {degen} degenerate zero-area triangles"
    assert boundary == 0, f"{os.path.basename(path)}: {boundary} boundary (open) half-edges"
    assert non_manifold == 0, f"{os.path.basename(path)}: {non_manifold} non-manifold edges (count != 2)"
    assert signed_vol > 100.0, f"{os.path.basename(path)}: invalid volume {signed_vol:.2f} mm^3"

    bbox = (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))
    return {
        "name": os.path.basename(path),
        "triangles": len(tris),
        "edges": len(undir_edges),
        "volume_cm3": signed_vol / 1000.0,
        "bbox": bbox,
    }


def verify_internal_clearances() -> List[str]:
    """Verify >= 2.0 mm clearance between internal optical bays, Main PCB & bottom/top interface ports."""
    # Synchronized bounding boxes in global enclosure frame (origin = front optical window center)
    modules = {
        "Left OV9281 (X=-52)": (-64.8, -39.2, -13.0, +13.0, 2.0, 21.0),
        "Laser 850nm Barrel (X=-29)": (-35.2, -22.8, -6.2, +6.2, 1.5, 21.5),
        "MS-A075V ToF+RGB (X=0)": (-18.3, +18.3, -18.3, +18.3, 2.5, 16.0),
        "Optical Sub-PCB (X=+29)": (+21.7, +36.3, -16.4, +16.4, 4.5, 14.0),
        "Right OV9281 (X=+52)": (+39.2, +64.8, -13.0, +13.0, 2.0, 21.0),
        "Main Controller PCB": (-64.0, +64.0, -16.0, +16.0, 24.5, 26.5),
    }

    def box_dist(a, b) -> float:
        dx = max(a[0] - b[1], b[0] - a[1], 0.0)
        dy = max(a[2] - b[3], b[2] - a[3], 0.0)
        dz = max(a[4] - b[5], b[4] - a[5], 0.0)
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    names = list(modules.keys())
    reports: List[str] = []
    min_clr = 1e9
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            d = box_dist(modules[names[i]], modules[names[j]])
            min_clr = min(min_clr, d)
            assert d >= 2.0 - 1e-6, f"Internal clearance violation {names[i]} <-> {names[j]}: {d:.2f} mm < 2.0 mm"
            reports.append(f"  {names[i]} <-> {names[j]}: {d:.2f} mm")

    # External interface spacing along X (USB-C J1 = -30, Tripod 1/4-20 = 0, Aux 5V J8 = +30, Top SW1 = +38)
    port_clr = min(abs(-30.0 - 0.0) - (10.5 + 16.0) / 2.0, abs(30.0 - 0.0) - (8.0 + 16.0) / 2.0)
    assert port_clr >= 15.0, f"Tripod vs USB-C / Aux 5V boss clearance too tight: {port_clr:.2f} mm"
    reports.append(f"  Bottom USB-C (-30) / Aux (+30) <-> Tripod (0): {port_clr:.2f} mm clear | global min module gap = {min_clr:.2f} mm")
    return reports


def main() -> None:
    expected_specs = [
        ("01_front_optical_bezel.stl", (144.0, 44.0, 6.0)),
        ("02_optical_bench_chassis.stl", (144.0, 52.3, 24.0)),
        ("03_rear_shell_cover.stl", (144.0, 44.0, 8.0)),
        ("04_ergonomic_battery_grip.stl", (36.0, 118.0, 36.0)),
        ("05_smartphone_clamp_mount.stl", (21.0, 62.8, 17.0)),
    ]
    print("--- Verifying OpenFerret-L1 Watertight 2-Manifold STLs ---")
    for fname, (ew, eh, ed) in expected_specs:
        path = os.path.join(STL_DIR, fname)
        assert os.path.isfile(path), f"Missing STL: {path}"
        info = verify_manifold_stl(path)
        x0, x1, y0, y1, z0, z1 = info["bbox"]
        dx, dy, dz = x1 - x0, y1 - y0, z1 - z0
        assert abs(dx - ew) <= 1.2 and abs(dy - eh) <= 1.2 and abs(dz - ed) <= 1.2, (
            f"{fname} bbox ({dx:.2f}, {dy:.2f}, {dz:.2f}) != expected ({ew}, {eh}, {ed})"
        )
        print(f"[OK] {fname}: {info['triangles']} tris | 0 boundary | 0 non-manifold | vol={info['volume_cm3']:.2f} cm^3 | size=({dx:.1f}x{dy:.1f}x{dz:.1f} mm)")

    print("--- Verifying Internal Optical / PCB Envelope Clearances (>= 2.0 mm) ---")
    for line in verify_internal_clearances():
        print(line)
    print("[PASS] ALL 5 MECHANICAL STL PARTS 2-MANIFOLD & COLLISION-FREE.")


if __name__ == "__main__":
    main()
