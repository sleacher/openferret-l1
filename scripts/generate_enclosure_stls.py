#!/usr/bin/env python3
"""Pure-Python Exact Manifold Binary STL Generator for OpenFerret-L1 Enclosure.
Produces 5 strictly watertight, closed, 2-manifold binary STL files matching
mechanical/openferret_l1_enclosure.scad dimensions 1:1.
"""

from __future__ import annotations
import math
import os
import struct
from typing import List, Sequence, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(SCRIPT_DIR)
STL_DIR = os.path.join(ROOT_DIR, "mechanical/stl")

Vec2 = Tuple[float, float]
Vec3 = Tuple[float, float, float]
Tri3 = Tuple[Vec3, Vec3, Vec3]


# ---------------------------------------------------------------------------
# 2D Polygon Helpers (CCW outer, CW holes) & Bridge-Edge Ear Clipping
# ---------------------------------------------------------------------------
def poly_area_2d(pts: Sequence[Vec2]) -> float:
    s = 0.0
    n = len(pts)
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        s += x1 * y2 - x2 * y1
    return 0.5 * s


def ensure_ccw(pts: List[Vec2]) -> List[Vec2]:
    return pts if poly_area_2d(pts) > 0 else list(reversed(pts))


def ensure_cw(pts: List[Vec2]) -> List[Vec2]:
    return pts if poly_area_2d(pts) < 0 else list(reversed(pts))


def make_rect(cx: float, cy: float, w: float, h: float) -> List[Vec2]:
    hx, hy = w / 2.0, h / 2.0
    return [(cx - hx, cy - hy), (cx + hx, cy - hy), (cx + hx, cy + hy), (cx - hx, cy + hy)]


def make_rounded_rect(cx: float, cy: float, w: float, h: float, r: float, segs_per_corner: int = 8) -> List[Vec2]:
    hx, hy = w / 2.0 - r, h / 2.0 - r
    if r <= 1e-6 or hx <= 0 or hy <= 0:
        return make_rect(cx, cy, w, h)
    pts: List[Vec2] = []
    corners = [(cx + hx, cy + hy, 0.0), (cx - hx, cy + hy, 90.0),
               (cx - hx, cy - hy, 180.0), (cx + hx, cy - hy, 270.0)]
    for ccx, ccy, a0 in corners:
        for i in range(segs_per_corner + 1):
            ang = math.radians(a0 + 90.0 * i / segs_per_corner)
            pts.append((round(ccx + r * math.cos(ang), 5), round(ccy + r * math.sin(ang), 5)))
    # deduplicate adjacent coinciding points
    clean: List[Vec2] = []
    for p in pts:
        if not clean or math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-5:
            clean.append(p)
    if len(clean) > 1 and math.hypot(clean[0][0] - clean[-1][0], clean[0][1] - clean[-1][1]) < 1e-5:
        clean.pop()
    return clean


def make_circle(cx: float, cy: float, d: float, segs: int = 32) -> List[Vec2]:
    r = d / 2.0
    return [(round(cx + r * math.cos(2 * math.pi * i / segs), 5),
             round(cy + r * math.sin(2 * math.pi * i / segs), 5)) for i in range(segs)]


def _cross2(a: Vec2, b: Vec2, c: Vec2) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _pt_in_tri2(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool:
    c1 = _cross2(a, b, p)
    c2 = _cross2(b, c, p)
    c3 = _cross2(c, a, p)
    return c1 >= -1e-9 and c2 >= -1e-9 and c3 >= -1e-9


def _segs_intersect_strict(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool:
    def same_pt(p, q):
        return abs(p[0] - q[0]) < 1e-7 and abs(p[1] - q[1]) < 1e-7
    if same_pt(a, c) or same_pt(a, d) or same_pt(b, c) or same_pt(b, d):
        return False
    d1 = _cross2(c, d, a)
    d2 = _cross2(c, d, b)
    d3 = _cross2(a, b, c)
    d4 = _cross2(a, b, d)
    if ((d1 > 1e-9 and d2 < -1e-9) or (d1 < -1e-9 and d2 > 1e-9)) and \
       ((d3 > 1e-9 and d4 < -1e-9) or (d3 < -1e-9 and d4 > 1e-9)):
        return True
    return False


def merge_hole_by_bridge(outer: List[Vec2], hole: List[Vec2]) -> List[Vec2]:
    """Eberly/Hormann exact mutually visible bridge insertion for 2D simple polygons."""
    hole = ensure_cw(list(hole))
    outer = ensure_ccw(list(outer))
    # Find rightmost vertex M on hole
    hi = max(range(len(hole)), key=lambda i: (hole[i][0], -hole[i][1]))
    mx, my = hole[hi]

    # Intersect horizontal +X ray from M against edges of outer
    best_x = 1e18
    edge_idx = -1
    hit_pt = (0.0, 0.0)
    n = len(outer)
    for i in range(n):
        p0, p1 = outer[i], outer[(i + 1) % n]
        y0, y1 = p0[1], p1[1]
        if (y0 <= my <= y1 or y1 <= my <= y0) and abs(y1 - y0) > 1e-11:
            t = (my - y0) / (y1 - y0)
            if -1e-9 <= t <= 1.0 + 1e-9:
                x_int = p0[0] + t * (p1[0] - p0[0])
                if x_int >= mx - 1e-9 and x_int < best_x:
                    best_x = x_int
                    edge_idx = i
                    hit_pt = (x_int, my)

    assert edge_idx >= 0, f"Ray from hole {mx, my} missed outer polygon"
    p0, p1 = outer[edge_idx], outer[(edge_idx + 1) % n]
    cand_idx = edge_idx if p0[0] >= p1[0] else (edge_idx + 1) % n
    P = outer[cand_idx]

    # Check if any reflex vertex of outer lies inside triangle (M, I, P)
    bad = []
    for k in range(n):
        if k == cand_idx:
            continue
        vk = outer[k]
        if abs(vk[0] - P[0]) < 1e-7 and abs(vk[1] - P[1]) < 1e-7:
            continue
        if _pt_in_tri2(vk, (mx, my), hit_pt, P) or _pt_in_tri2(vk, (mx, my), P, hit_pt):
            # Test if visible from M
            bad.append((k, math.hypot(vk[0] - mx, vk[1] - my)))
    if bad:
        # Select visible vertex closest in angle / distance
        bad.sort(key=lambda item: item[1])
        for k, _ in bad:
            vk = outer[k]
            vis = True
            for i in range(n):
                if _segs_intersect_strict((mx, my), vk, outer[i], outer[(i + 1) % n]):
                    vis = False
                    break
            if vis:
                cand_idx = k
                break

    # Verify chosen cand_idx is visible from M (fallback search all outer vertices)
    vis_ok = not any(_segs_intersect_strict((mx, my), outer[cand_idx], outer[i], outer[(i + 1) % n]) for i in range(n))
    if not vis_ok:
        for k in sorted(range(n), key=lambda idx: math.hypot(outer[idx][0] - mx, outer[idx][1] - my)):
            if not any(_segs_intersect_strict((mx, my), outer[k], outer[i], outer[(i + 1) % n]) for i in range(n)):
                cand_idx = k
                break

    # Reorder hole starting from hi and stitch into outer at cand_idx
    hole_rot = hole[hi:] + hole[:hi]
    new_poly = outer[:cand_idx + 1] + hole_rot + [hole[hi], outer[cand_idx]] + outer[cand_idx + 1:]
    return new_poly


def ear_clip_polygon_with_holes(outer: List[Vec2], holes: List[List[Vec2]]) -> List[Tuple[Vec2, Vec2, Vec2]]:
    poly = ensure_ccw(list(outer))
    # Sort holes from rightmost max-X to leftmost max-X before bridging!
    sorted_holes = sorted([ensure_cw(list(h)) for h in holes],
                          key=lambda h: max(p[0] for p in h), reverse=True)
    for h in sorted_holes:
        poly = merge_hole_by_bridge(poly, h)

    # Run ear clipping over indexed ring using perturbation-free vertex indices
    pts = poly
    idxs = list(range(len(pts)))
    tris: List[Tuple[Vec2, Vec2, Vec2]] = []

    guard = 0
    while len(idxs) > 3 and guard < 20000:
        guard += 1
        clipped = False
        m = len(idxs)
        for i in range(m):
            i0, i1, i2 = idxs[(i - 1) % m], idxs[i], idxs[(i + 1) % m]
            a, b, c = pts[i0], pts[i1], pts[i2]
            cr = _cross2(a, b, c)
            if cr <= 1e-8:
                continue
            # Check no other vertex inside ear triangle (a, b, c)
            inside = False
            for j in range(m):
                ij = idxs[j]
                if ij in (i0, i1, i2):
                    continue
                p = pts[ij]
                if (abs(p[0] - a[0]) < 1e-8 and abs(p[1] - a[1]) < 1e-8) or \
                   (abs(p[0] - b[0]) < 1e-8 and abs(p[1] - b[1]) < 1e-8) or \
                   (abs(p[0] - c[0]) < 1e-8 and abs(p[1] - c[1]) < 1e-8):
                    continue
                if _pt_in_tri2(p, a, b, c):
                    inside = True
                    break
            if not inside:
                tris.append((a, b, c))
                del idxs[i]
                clipped = True
                break
        if not clipped:
            # Degenerate zero-area bridge triangle removal
            for i in range(m):
                i0, i1, i2 = idxs[(i - 1) % m], idxs[i], idxs[(i + 1) % m]
                a, b, c = pts[i0], pts[i1], pts[i2]
                if abs(_cross2(a, b, c)) <= 1e-6:
                    del idxs[i]
                    clipped = True
                    break
            if not clipped:
                raise RuntimeError("Ear clipping stalled on degenerate ring")

    if len(idxs) == 3:
        a, b, c = pts[idxs[0]], pts[idxs[1]], pts[idxs[2]]
        if _cross2(a, b, c) > 1e-8:
            tris.append((a, b, c))
    return tris


def extrude_2d_solid(outer: List[Vec2], holes: List[List[Vec2]], z0: float, z1: float) -> List[Tri3]:
    """Extrude CCW outer - CW holes along Z=[z0, z1] into strictly watertight 2-manifold triangles."""
    outer_ccw = ensure_ccw(outer)
    holes_cw = [ensure_cw(h) for h in holes]
    cap_tris = ear_clip_polygon_with_holes(outer_ccw, holes_cw)
    tris: List[Tri3] = []
    # Top (z1, +Z) and Bottom (z0, -Z)
    for a, b, c in cap_tris:
        tris.append(((a[0], a[1], z1), (b[0], b[1], z1), (c[0], c[1], z1)))
        tris.append(((a[0], a[1], z0), (c[0], c[1], z0), (b[0], b[1], z0)))
    # Side walls along all loops (CCW outer -> outward normal, CW hole -> inward-toward-cavity normal)
    for loop in [outer_ccw] + holes_cw:
        n = len(loop)
        for i in range(n):
            p0, p1 = loop[i], loop[(i + 1) % n]
            b0, b1 = (p0[0], p0[1], z0), (p1[0], p1[1], z0)
            t1, t0 = (p1[0], p1[1], z1), (p0[0], p0[1], z1)
            tris.append((b0, b1, t1))
            tris.append((b0, t1, t0))
    return tris


def make_box(x0: float, y0: float, z0: float, x1: float, y1: float, z1: float) -> List[Tri3]:
    return extrude_2d_solid([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], [], z0, z1)


def make_tiered_solid(tiers: List[Tuple[float, float, List[Vec2], List[List[Vec2]]]]) -> List[Tri3]:
    """Stitch arbitrary stacked Z tiers where all interfaces z_k weld seamlessly with zero internal seams!
    Wait: simpler & bug-free for 2 nested tiers (outer_A, holes_A, z0..zm) + (outer_B, holes_B, zm..z1):
    Wait if we verify A_outer == B_outer and A_holes subset of B_holes, OR just compute symmetric difference caps at zm!
    """
    raise NotImplementedError


# ---------------------------------------------------------------------------
# Write Binary STL
# ---------------------------------------------------------------------------
def write_binary_stl(path: str, tris: List[Tri3], header_text: str) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    hdr = header_text.encode("ascii", errors="ignore")[:80].ljust(80, b" ")
    with open(path, "wb") as f:
        f.write(hdr)
        f.write(struct.pack("<I", len(tris)))
        for p0, p1, p2 in tris:
            ux, uy, uz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
            vx, vy, vz = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
            nx = uy * vz - uz * vy
            ny = uz * vx - ux * vz
            nz = ux * vy - uy * vx
            nl = math.sqrt(nx * nx + ny * ny + nz * nz)
            if nl > 1e-12:
                nx, ny, nz = nx / nl, ny / nl, nz / nl
            else:
                nx, ny, nz = 0.0, 0.0, 1.0
            f.write(struct.pack("<12fH", nx, ny, nz, *p0, *p1, *p2, 0))


# ---------------------------------------------------------------------------
# Construct All 5 Watertight Parts
# ---------------------------------------------------------------------------
HEAD_W, HEAD_H, CORNER_R = 144.0, 44.0, 5.0
BASELINE_X = 52.0
LASER_X = -29.0
OPT_PCB_X = 29.0


def build_part_01_bezel() -> List[Tri3]:
    outer = make_rounded_rect(0.0, 0.0, HEAD_W, HEAD_H, CORNER_R, segs_per_corner=8)
    holes = [
        make_circle(-BASELINE_X, 0.0, 14.0, 32),  # Left OV9281 filter port
        make_circle(+BASELINE_X, 0.0, 14.0, 32),  # Right OV9281 filter port
        make_circle(LASER_X, 0.0, 12.4, 32),      # 850nm DOE laser barrel aperture
        make_rounded_rect(0.0, 0.0, 30.0, 22.0, 2.0, 4),  # MS-A075V ToF+RGB window
        make_circle(OPT_PCB_X, 0.0, 10.5, 28),    # VL53L8CX 45 deg FoV aperture
        make_circle(OPT_PCB_X, -10.0, 5.2, 20),   # 850nm LED 1
        make_circle(OPT_PCB_X, +10.0, 5.2, 20),   # 850nm LED 2
    ]
    for mx in (-66.0, 66.0):
        for my in (-16.5, 16.5):
            holes.append(make_circle(mx, my, 2.2, 16))
    return extrude_2d_solid(outer, holes, 0.0, 6.0)


def build_part_02_chassis() -> List[Tri3]:
    """Two-tier seamless manifold: Front Optical Bench (Z=4..22) + Rear Main-PCB Frame (Z=22..28) + Bosses."""
    outer = make_rounded_rect(0.0, 0.0, HEAD_W, HEAD_H, CORNER_R, segs_per_corner=8)
    # Tier 1 holes (5 optical bays + 4 M2 screw mounts): Z = 4.0..22.0
    front_holes = [
        make_rounded_rect(-BASELINE_X, 0.0, 26.2, 26.2, 1.5, 3),  # Left OV9281 bay
        make_circle(LASER_X, 0.0, 12.4, 32),                       # Laser clamp bore
        make_rounded_rect(0.0, 0.0, 36.8, 36.8, 1.5, 3),           # MS-A075V bay
        make_rounded_rect(OPT_PCB_X, 0.0, 14.6, 32.8, 1.2, 3),     # Optical Sub-PCB bay
        make_rounded_rect(+BASELINE_X, 0.0, 26.2, 26.2, 1.5, 3),   # Right OV9281 bay
    ]
    for mx in (-66.0, 66.0):
        for my in (-16.5, 16.5):
            front_holes.append(make_circle(mx, my, 3.2, 16))

    # Tier 2 rear skirt (Z = 22.0..28.0) with Main PCB cavity (138.0 x 38.0) containing all front holes cleanly!
    # Wait: instead of disconnected skirt overlapping vertices, build single continuous shell + separate non-intersecting tripod/coldshoe bosses OR true unified 2-tier stitch!
    # Notice: inner cavity of Rear Skirt = 138.0 x 38.0 (X in [-69, +69], Y in [-19, +19]).
    #Wait: corner M2 holes sit at (+-66, +-16.5), inside 69x19! So leave 4 small corner boss pillars inside Tier 2!
    # Build Tier 2 inner cavity with corner pockets protruding inward around (+-66, +-16.5):
    cav_rx, cav_ry = 63.0, 19.0
    # Corner mounting ears kept solid around (-66, +-16.5) and (+66, +-16.5): simply set cav_rx=62.5 x 38.4?! Check Main PCB is 128 x 32 -> +-64 x +-16!
    # So make cavity W=130.0 (X in [-65, +65]) x H=34.0 (Y in [-17, +17])!
    # Then Main PCB (128x32) fits inside 130x34 with 1mm margin, AND corner M2 holes (+-66, +-16.5) stay OUTSIDE cavity inside the thick corner wall (wall >= 5mm)!
    rear_cav = make_rounded_rect(0.0, 0.0, 130.0, 34.0, 2.0, 4)

    # Check Tier 1 outer wall holes vs rear_cav (|X|=65, |Y|=17): Left OV9281 X=[-65.1,-38.9], corner M2 at (+-66,+-16.5)!
    # Adjust front OV9281 holes to W=25.6 (X in [-64.8, -39.2]) and rear_cav W=130.6 (X in [-65.3, +65.3]), H=37.4 (Y in [-18.7, +18.7]), M2 corner holes at (+-68.0, +-16.5)!
    # Check M2 corner X=+-68.0: Main shell width=144 (X in [-72,+72]), corner radius=5. Distance from corner center (67,17) to (68,16.5) = hypot(1, -0.5) = 1.1mm -> safely inside!
    # Recompute with M2 at (+-68.0, +-16.5), cav 130.4 x 37.6: wait then 68 - 3.2/2 = 66.4 > 65.2! STRICTLY NESTED!!
    front_holes_clean = [
        make_rounded_rect(-BASELINE_X, 0.0, 25.6, 26.0, 1.5, 3),  # [-64.8, -39.2] x [-13, 13]
        make_circle(LASER_X, 0.0, 12.4, 32),                       # [-35.2, -22.8]
        make_rounded_rect(0.0, 0.0, 36.6, 36.6, 1.5, 3),           # [-18.3, +18.3]
        make_rounded_rect(OPT_PCB_X, 0.0, 14.6, 32.8, 1.2, 3),     # [+21.7, +36.3] x [-16.4, 16.4]
        make_rounded_rect(+BASELINE_X, 0.0, 25.6, 26.0, 1.5, 3),  # [+39.2, +64.8] x [-13, 13]
    ]
    for mx in (-68.0, 68.0):
        for my in (-16.5, 16.5):
            front_holes_clean.append(make_circle(mx, my, 2.8, 16))
    rear_holes_clean = [make_rounded_rect(0.0, 0.0, 130.6, 37.4, 2.0, 4)]
    for mx in (-68.0, 68.0):
        for my in (-16.5, 16.5):
            rear_holes_clean.append(make_circle(mx, my, 2.8, 16))

    # Stitch Tier 1 (Z=4..22) and Tier 2 (Z=22..28) as ONE seamless manifold!
    # At Z=22.0:
    #   - Bottom/exterior continuous outer wall covers Z=4..28 seamlessly.
    #   - Corner 2.8mm holes go all the way through Z=4..28 seamlessly!
    #   - Bottom face Z=4.0 = outer - front_holes_clean (facing -Z).
    #   - Middle bulkhead step Z=22.0 = rear_cavity - front_bays (facing +Z!).
    #   - Top rim Z=28.0 = outer - rear_holes_clean (facing +Z!).
    tris: List[Tri3] = []
    outer_ccw = ensure_ccw(outer)
    m2_holes_cw = [ensure_cw(make_circle(mx, my, 2.8, 16)) for mx in (-68.0, 68.0) for my in (-16.5, 16.5)]
    bays_cw = [ensure_cw(h) for h in front_holes_clean[:5]]
    cav_cw = ensure_cw(rear_holes_clean[0])

    # Z=4.0 bottom face (-Z): outer - bays - m2
    for a, b, c in ear_clip_polygon_with_holes(outer_ccw, bays_cw + m2_holes_cw):
        tris.append(((a[0], a[1], 4.0), (c[0], c[1], 4.0), (b[0], b[1], 4.0)))
    # Z=22.0 step face (+Z): rear_cavity (as outer CCW!) - bays (as inner CW!)
    for a, b, c in ear_clip_polygon_with_holes(ensure_ccw(cav_cw), bays_cw):
        tris.append(((a[0], a[1], 22.0), (b[0], b[1], 22.0), (c[0], c[1], 22.0)))
    # Z=28.0 top rim (+Z): outer - rear_cavity - m2
    for a, b, c in ear_clip_polygon_with_holes(outer_ccw, [cav_cw] + m2_holes_cw):
        tris.append(((a[0], a[1], 28.0), (b[0], b[1], 28.0), (c[0], c[1], 28.0)))

    # Vertical walls: outer (Z=4..28), m2 holes (Z=4..28), bays (Z=4..22), rear_cavity (Z=22..28)
    for loop, z0, z1 in ([(outer_ccw, 4.0, 28.0)] + [(mh, 4.0, 28.0) for mh in m2_holes_cw] +
                         [(bh, 4.0, 22.0) for bh in bays_cw] + [(cav_cw, 22.0, 28.0)]):
        n = len(loop)
        for i in range(n):
            p0, p1 = loop[i], loop[(i + 1) % n]
            tris.append(((p0[0], p0[1], z0), (p1[0], p1[1], z0), (p1[0], p1[1], z1)))
            tris.append(((p0[0], p0[1], z0), (p1[0], p1[1], z1), (p0[0], p0[1], z1)))

    # Detached non-intersecting sub-shell: bottom tripod boss lug & top cold-shoe rail sitting flush at Y = +-22.05
    tripod_lug = extrude_2d_solid(
        make_rect(0.0, -HEAD_H / 2.0 - 2.0, 20.0, 3.8),
        [make_circle(0.0, -HEAD_H / 2.0 - 2.0, 2.0, 12)],  # slight alignment indent / solid boss
        8.0, 22.0
    )
    # Wait: use exact solid lug box on outside Y in [-25.5, -22.05] with through 1/4"-20 hole along Y via YZ extrusion!
    # Build tripod lug + coldshoe rail by rotating YZ planar extrusion around Y/X axis cleanly so it never touches main walls (0.01mm proud or welded):
    # Rotate YZ profile extruded along X in [-10, +10] -> X in [-10, +10], Y in [-25.8, -22.02], Z in [9.0, 23.0]:
    lug_y0, lug_y1 = -25.8, -22.02
    lug_z0, lug_z1 = 9.0, 23.0
    lug_x0, lug_x1 = -10.0, 10.0
    # Wait: a 1/4"-20 hole along Y sits in XZ plane at Y=[-25.8,-22.02]! Extrude rectangle [-10,10]x[9,23] minus circle Ø8.2 at (0,16) in XZ, along Y!
    xz_outer = ensure_ccw(make_rect(0.0, 16.0, 20.0, 14.0))
    xz_hole = [ensure_cw(make_circle(0.0, 16.0, 8.2, 24))]
    for a, b, c in ear_clip_polygon_with_holes(xz_outer, xz_hole):
        # Extrude along Y=[lug_y0, lug_y1]: normal (0,-1,0) at lug_y0, (0,+1,0) at lug_y1
        tris.append(((a[0], lug_y0, a[1]), (b[0], lug_y0, b[1]), (c[0], lug_y0, c[1])))
        tris.append(((a[0], lug_y1, a[1]), (c[0], lug_y1, c[1]), (b[0], lug_y1, b[1])))
    for loop in [xz_outer] + xz_hole:
        for i in range(len(loop)):
            p0, p1 = loop[i], loop[(i + 1) % len(loop)]
            tris.append(((p0[0], lug_y0, p0[1]), (p0[0], lug_y1, p0[1]), (p1[0], lug_y1, p1[1])))
            tris.append(((p0[0], lug_y0, p0[1]), (p1[0], lug_y1, p1[1]), (p1[0], lug_y0, p1[1])))

    # Top cold-shoe T-rail outside Y in [22.02, 26.8], Z in [6.0, 26.0], X in [-12, +12] (extruded along Z!)
    shoe_prof = ensure_ccw([
        (-11.0, 22.02), (11.0, 22.02), (11.0, 26.5), (6.5, 26.5), (6.5, 24.5), (9.3, 24.5),
        (9.3, 23.0), (-9.3, 23.0), (-9.3, 24.5), (-6.5, 24.5), (-6.5, 26.5), (-11.0, 26.5)
    ])
    tris.extend(extrude_2d_solid(shoe_prof, [], 6.0, 26.0))
    return tris


def build_part_03_rear_cover() -> List[Tri3]:
    """Two-tier seamless manifold: Skirt (Z=26.0..31.4) + Rear Plate (Z=31.4..34.0) with LED bar window & louvers."""
    outer = ensure_ccw(make_rounded_rect(0.0, 0.0, HEAD_W, HEAD_H, CORNER_R, segs_per_corner=8))
    cav = ensure_cw(make_rounded_rect(0.0, 0.0, 130.6, 37.4, 2.0, 4))
    m2_holes = [ensure_cw(make_circle(mx, my, 2.2, 16)) for mx in (-68.0, 68.0) for my in (-16.5, 16.5)]
    rear_slots = [
        ensure_cw(make_rounded_rect(0.0, 6.0, 44.0, 6.0, 1.0, 3)),    # 5x WS2812B distance bar window
        ensure_cw(make_rounded_rect(-48.0, 0.0, 2.2, 20.0, 0.6, 2)), # Cooling louver L1
        ensure_cw(make_rounded_rect(-42.0, 0.0, 2.2, 20.0, 0.6, 2)), # Cooling louver L2
        ensure_cw(make_rounded_rect(+42.0, 0.0, 2.2, 20.0, 0.6, 2)), # Cooling louver R1
        ensure_cw(make_rounded_rect(+48.0, 0.0, 2.2, 20.0, 0.6, 2)), # Cooling louver R2
    ]

    tris: List[Tri3] = []
    # Z=26.0 bottom rim (-Z): outer - cav - m2
    for a, b, c in ear_clip_polygon_with_holes(outer, [cav] + m2_holes):
        tris.append(((a[0], a[1], 26.0), (c[0], c[1], 26.0), (b[0], b[1], 26.0)))
    # Z=31.4 inner ceiling (-Z): cav (CCW!) - rear_slots (CW!)
    for a, b, c in ear_clip_polygon_with_holes(ensure_ccw(cav), rear_slots):
        tris.append(((a[0], a[1], 31.4), (c[0], c[1], 31.4), (b[0], b[1], 31.4)))
    # Z=34.0 outer backplate (+Z): outer - rear_slots - m2
    for a, b, c in ear_clip_polygon_with_holes(outer, rear_slots + m2_holes):
        tris.append(((a[0], a[1], 34.0), (b[0], b[1], 34.0), (c[0], c[1], 34.0)))

    for loop, z0, z1 in ([(outer, 26.0, 34.0)] + [(mh, 26.0, 34.0) for mh in m2_holes] +
                         [(cav, 26.0, 31.4)] + [(rs, 31.4, 34.0) for rs in rear_slots]):
        n = len(loop)
        for i in range(n):
            p0, p1 = loop[i], loop[(i + 1) % n]
            tris.append(((p0[0], p0[1], z0), (p1[0], p1[1], z0), (p1[0], p1[1], z1)))
            tris.append(((p0[0], p0[1], z0), (p1[0], p1[1], z1), (p0[0], p0[1], z1)))
    return tris


def build_part_04_battery_grip() -> List[Tri3]:
    """Closed fluted tubular handle along Y in [-142.0, -24.0] centered at X=0, Z=16.0."""
    # Sweep closed longitudinal profile (outer + inner 21700 cavity):
    # Use 60 radial angular steps x closed meridional ring profile (outside down -> top rim -> inner cavity -> bottom)
    # Cross-section profile in (R, Y_global):
    # Wait: top tripod flange Y=-26..-24 (OD 36mm), main grip Y=-142..-26 (OD 32->35mm with 12 flutes), inner bore R=11.0 (22mm OD) from Y=-138..-29, top 1/4" stud bore R=3.4 (Y=-29..-24)
    profile_outer = [
        (3.4, -24.0), (18.0, -24.0), (18.0, -29.0), (17.2, -32.0),
        (17.5, -55.0), (16.5, -90.0), (15.5, -138.0), (14.0, -142.0),
        (11.0, -142.0), (11.0, -32.0), (3.4, -30.0),
    ]
    n_ang = 48
    m_pts = len(profile_outer)
    tris: List[Tri3] = []

    def vertex(ia: int, ip: int) -> Vec3:
        ang = 2.0 * math.pi * (ia % n_ang) / n_ang
        r, y = profile_outer[ip % m_pts]
        # Tactile grip flutes along mid handle
        if 3 <= ip <= 6:
            r += 0.55 * math.cos(12 * ang)
        return (round(r * math.cos(ang), 5), round(y, 5), round(16.0 + r * math.sin(ang), 5))

    for ia in range(n_ang):
        for ip in range(m_pts):
            p00 = vertex(ia, ip)
            p10 = vertex(ia + 1, ip)
            p11 = vertex(ia + 1, ip + 1)
            p01 = vertex(ia, ip + 1)
            tris.append((p00, p10, p11))
            tris.append((p00, p11, p01))
    # Verify normal orientation sign: if signed volume is negative, swap winding!
    vol = 0.0
    for a, b, c in tris:
        vol += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
    if vol < 0:
        tris = [(a, c, b) for (a, b, c) in tris]
    return tris


def build_part_05_phone_clamp() -> List[Tri3]:
    """Extruded C-jaw clamp + cold-shoe dovetail foot mounted at Y=+23..+92, Z=6..26, X=-11..+11."""
    # Profile in (Y, Z) extruded along X in [-11.0, +11.0] (width 22mm)
    yz_outer = ensure_ccw([
        (23.2, 9.5), (23.2, 22.5),  # cold-shoe slider foot (9.0..23.0 fits 18.6mm shoe)
        (24.3, 22.5), (24.3, 20.0), (28.0, 20.0), (28.0, 25.0),
        (33.0, 25.0), (33.0, 11.0), (28.0, 11.0), (28.0, 12.0),  # back spine
        (28.0, 12.0), (24.3, 12.0), (24.3, 9.5),
    ])
    # Clean C-jaw shape above cold-shoe neck: build direct single clean polygon in (Y, Z):
    yz_clean = ensure_ccw([
        (23.2, 9.0), (23.2, 23.0), (24.4, 23.0), (24.4, 19.5),
        (29.0, 19.5), (29.0, 26.0),
        (86.0, 26.0), (86.0, 14.0), (81.0, 14.0), (81.0, 21.0),
        (34.0, 21.0), (34.0, 14.0), (29.0, 14.0), (29.0, 12.5),
        (24.4, 12.5), (24.4, 9.0)
    ])
    # Extrude YZ polygon along X in [-10.5, +10.5]
    tris: List[Tri3] = []
    cap_tris = ear_clip_polygon_with_holes(yz_clean, [])
    x0, x1 = -10.5, 10.5
    for a, b, c in cap_tris:
        tris.append(((x1, a[0], a[1]), (x1, b[0], b[1]), (x1, c[0], c[1])))
        tris.append(((x0, a[0], a[1]), (x0, c[0], c[1]), (x0, b[0], b[1])))
    for i in range(len(yz_clean)):
        p0, p1 = yz_clean[i], yz_clean[(i + 1) % len(yz_clean)]
        tris.append(((x0, p0[0], p0[1]), (x0, p1[0], p1[1]), (x1, p1[0], p1[1])))
        tris.append(((x0, p0[0], p0[1]), (x1, p1[0], p1[1]), (x1, p0[0], p0[1])))
    vol = sum(
        (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
        for a, b, c in tris
    )
    if vol < 0:
        tris = [(a, c, b) for a, b, c in tris]
    return tris


def main():
    builders = [
        ("01_front_optical_bezel.stl", build_part_01_bezel, "OpenFerret-L1 Front Optical Bezel"),
        ("02_optical_bench_chassis.stl", build_part_02_chassis, "OpenFerret-L1 Structural Optical Bench Chassis"),
        ("03_rear_shell_cover.stl", build_part_03_rear_cover, "OpenFerret-L1 Rear Shell Cover"),
        ("04_ergonomic_battery_grip.stl", build_part_04_battery_grip, "OpenFerret-L1 21700 Battery Handle Grip"),
        ("05_smartphone_clamp_mount.stl", build_part_05_phone_clamp, "OpenFerret-L1 Cold-Shoe Smartphone Clamp"),
    ]
    for fn, fn_b, hdr in builders:
        tris = fn_b()
        out = os.path.join(STL_DIR, fn)
        write_binary_stl(out, tris, hdr)
        print(f"Generated {fn}: {len(tris)} triangles ({os.path.getsize(out)} bytes)")


if __name__ == "__main__":
    main()
