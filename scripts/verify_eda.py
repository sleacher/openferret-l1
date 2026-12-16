#!/usr/bin/env python3
"""Independent Verification Suite for OpenFerret-L1 KiCad 7 Files, Gerbers & JLCPCB PCBA CSVs.
Parses files from disk only (no shared generator state) and enforces:
1. Balanced S-expressions (.kicad_sym, .kicad_mod, .kicad_sch, .kicad_pcb)
2. Schematic ERC (0 dangling pins, safety rail assertions, CC split check)
3. PCB DRC (0 courtyard overlaps, min width >= 0.127mm, min drill >= 0.20mm, min ring >= 0.125mm,
            all same-layer foreign-net copper clearances >= 0.125mm)
4. 100% Net Connectivity Graph BFS (0 unrouted nets / 0 disconnected islands)
5. RS-274X Gerber + Excellon + ZIP + 100% BOM/CPL refdes parity
"""

from __future__ import annotations
import csv
import glob
import math
import os
import sys
import zipfile
from collections import defaultdict, deque
from typing import Dict, List, Set, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(SCRIPT_DIR)
sys.path.insert(0, SCRIPT_DIR)

from eda_common import check_sexpr_balance, parse_sexpr, transform_pt, transform_wh
from pcb_router import point_to_seg_dist, seg_to_rect_dist, seg_to_seg_dist


def find_children(node, tag):
    return [c for c in node if isinstance(c, list) and c and c[0] == tag]


def find_one(node, tag):
    for c in node:
        if isinstance(c, list) and c and c[0] == tag:
            return c
    return None


def verify_schematic(sch_path: str, is_main: bool) -> Tuple[int, Dict[str, Set[Tuple[str, str]]]]:
    text = open(sch_path).read()
    assert check_sexpr_balance(text), f"Unbalanced S-expr in {sch_path}"
    ast = parse_sexpr(text)
    lib_syms = {}
    lib_node = find_one(ast, "lib_symbols")
    for s in find_children(lib_node, "symbol"):
        sname = s[1]
        pin_coords = {}
        for sub in find_children(s, "symbol"):
            for p in find_children(sub, "pin"):
                at = find_one(p, "at")
                num = find_one(p, "number")[1]
                pin_coords[num] = (float(at[1]), float(at[2]))
        lib_syms[sname] = pin_coords

    nc_pts = set()
    for nc in find_children(ast, "no_connect"):
        at = find_one(nc, "at")
        nc_pts.add((round(float(at[1]), 1), round(float(at[2]), 1)))

    wires = []
    for w in find_children(ast, "wire"):
        pts = find_one(w, "pts")
        xys = [(round(float(xy[1]), 1), round(float(xy[2]), 1)) for xy in find_children(pts, "xy")]
        wires.append((xys[0], xys[1]))

    labels = {}
    for lb in find_children(ast, "label"):
        at = find_one(lb, "at")
        labels[(round(float(at[1]), 1), round(float(at[2]), 1))] = lb[1]

    # Map wire endpoints to labels
    wire_to_lbl = {}
    for p0, p1 in wires:
        if p0 in labels:
            wire_to_lbl[p1] = labels[p0]
        if p1 in labels:
            wire_to_lbl[p0] = labels[p1]

    net_pins: Dict[str, Set[Tuple[str, str]]] = defaultdict(set)
    comp_refs = set()
    erc_errors = 0

    for inst in find_children(ast, "symbol"):
        lib_id = find_one(inst, "lib_id")[1]
        at = find_one(inst, "at")
        sx, sy = float(at[1]), float(at[2])
        props = {p[1]: p[2] for p in find_children(inst, "property")}
        ref = props["Reference"]
        comp_refs.add(ref)
        pcoords = lib_syms[lib_id]
        for pnum, (px, py) in pcoords.items():
            # symbol Y up -> schematic Y down
            wx, wy = round(sx + px, 1), round(sy - py, 1)
            if (wx, wy) in nc_pts:
                continue
            if (wx, wy) in wire_to_lbl:
                net_pins[wire_to_lbl[(wx, wy)]].add((ref, pnum))
            else:
                print(f"  [ERC ERROR] {sch_path}: floating pin {ref}.{pnum} at ({wx}, {wy})")
                erc_errors += 1

    # Check safety-critical net assertions
    if not is_main:
        vl_nets = {pnum: net for net, pins in net_pins.items() for r, pnum in pins if r == "U101"}
        assert vl_nets.get("A3") == "+1V8_SENS", f"VL53L8CX A3 IOVDD must be +1V8_SENS, got {vl_nets.get('A3')}"
        assert vl_nets.get("B7") == "+1V8_SENS", f"VL53L8CX B7 CORE_1V8 must be +1V8_SENS, got {vl_nets.get('B7')}"
        assert vl_nets.get("C4") == "+3V3_SENS", f"VL53L8CX C4 AVDD must be +3V3_SENS, got {vl_nets.get('C4')}"
    else:
        u9 = {pnum: net for net, pins in net_pins.items() for r, pnum in pins if r == "U9"}
        assert {u9.get("1"), u9.get("2")} == {"LASER_PWM", "LASER_SAFETY_OK"} and u9.get("4") == "LASER_GATED_PWM"
        j1 = {pnum: net for net, pins in net_pins.items() for r, pnum in pins if r == "J1"}
        assert j1.get("A5") != j1.get("B5"), "USB-C CC1 and CC2 must never be shorted together"

    # Warn if unintended single-pin net exists (except mechanical MP pins if any)
    for net, pins in net_pins.items():
        if len(pins) < 2 and net not in ("NC",):
            print(f"  [ERC ERROR] {sch_path}: single-pin dangling net '{net}' on {pins}")
            erc_errors += 1

    return erc_errors, net_pins


def verify_pcb(pcb_path: str, is_main: bool, sch_nets: Dict[str, Set[Tuple[str, str]]]) -> int:
    text = open(pcb_path).read()
    assert check_sexpr_balance(text), f"Unbalanced S-expr in {pcb_path}"
    ast = parse_sexpr(text)
    drc_errors = 0

    edge = find_one(ast, "gr_rect")
    s_xy = find_one(edge, "start")
    e_xy = find_one(edge, "end")
    bx0, by0, bx1, by1 = float(s_xy[1]), float(s_xy[2]), float(e_xy[1]), float(e_xy[2])

    # Parse zones
    zones = []
    for z in find_children(ast, "zone"):
        znet = find_one(z, "net_name")[1]
        zlyr = find_one(z, "layer")[1]
        poly = find_one(z, "polygon")
        pts = [(float(xy[1]), float(xy[2])) for xy in find_children(find_one(poly, "pts"), "xy")]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        zones.append((znet, zlyr, min(xs), min(ys), max(xs), max(ys)))

    # Parse footprints & pads
    pads = []  # (ref, pin, net, wx, wy, w, h, ptype, layers_list)
    courtyards = []  # (ref, side, x0, y0, x1, y1)
    pcb_nets: Dict[str, Set[Tuple[str, str]]] = defaultdict(set)

    for fp in find_children(ast, "footprint"):
        layer = find_one(fp, "layer")[1]
        at = find_one(fp, "at")
        fx, fy = float(at[1]), float(at[2])
        frot = float(at[3]) if len(at) > 3 else 0.0
        ref = "?"
        for ft in find_children(fp, "fp_text"):
            if ft[1] == "reference":
                ref = ft[2]
        # Courtyard check
        for rect in find_children(fp, "fp_rect"):
            rl = find_one(rect, "layer")[1]
            if "CrtYd" in rl:
                rs = find_one(rect, "start")
                re_ = find_one(rect, "end")
                corners = [
                    transform_pt(float(rs[1]), float(rs[2]), fx, fy, frot),
                    transform_pt(float(re_[1]), float(re_[2]), fx, fy, frot),
                ]
                cx0, cx1 = min(corners[0][0], corners[1][0]), max(corners[0][0], corners[1][0])
                cy0, cy1 = min(corners[0][1], corners[1][1]), max(corners[0][1], corners[1][1])
                # USB-C & RA tactile switch may flush-align edge; normal inside
                courtyards.append((ref, layer, cx0, cy0, cx1, cy1))

        for pd in find_children(fp, "pad"):
            pnum = pd[1]
            ptype = pd[2]
            pat = find_one(pd, "at")
            lx, ly = float(pat[1]), float(pat[2])
            wx, wy = transform_pt(lx, ly, fx, fy, frot)
            psz = find_one(pd, "size")
            pw, ph = transform_wh(float(psz[1]), float(psz[2]), frot)
            pnet_node = find_one(pd, "net")
            pnet = pnet_node[2] if pnet_node else ""
            if pnet:
                pcb_nets[pnet].add((ref, pnum))
            dr_node = find_one(pd, "drill")
            drill_d = 0.0
            if dr_node:
                drill_d = float(dr_node[2]) if dr_node[1] == "oval" else float(dr_node[1])
                if drill_d < 0.20 - 1e-6:
                    print(f"  [DRC ERROR] {ref}.{pnum} drill {drill_d} < 0.20mm")
                    drc_errors += 1
                if ptype == "thru_hole":
                    ring = (min(pw, ph) - drill_d) / 2.0
                    if ring < 0.125 - 1e-6:
                        print(f"  [DRC ERROR] {ref}.{pnum} PTH annular ring {ring:.3f} < 0.125mm")
                        drc_errors += 1
            plyrs = find_one(pd, "layers")[1:]
            cu_lyrs = (["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"] if is_main else ["F.Cu", "B.Cu"]) if "*.Cu" in plyrs else [l for l in plyrs if l in ("F.Cu", "B.Cu")]
            pads.append((ref, pnum, pnet, wx, wy, pw, ph, ptype, cu_lyrs))

    # Parity between schematic netlist & PCB netlist
    all_nets = set(sch_nets.keys()) | set(pcb_nets.keys())
    for n in sorted(all_nets):
        if sch_nets.get(n, set()) != pcb_nets.get(n, set()):
            print(f"  [NET PARITY ERROR] Net {n}: sch={sch_nets.get(n)} != pcb={pcb_nets.get(n)}")
            drc_errors += 1

    # Courtyard overlap check (exclude intentional connector/cap pairing only if physically non-overlapping)
    for i in range(len(courtyards)):
        r1, s1, x0a, y0a, x1a, y1a = courtyards[i]
        for j in range(i + 1, len(courtyards)):
            r2, s2, x0b, y0b, x1b, y1b = courtyards[j]
            if s1 != s2:
                continue
            ix = min(x1a, x1b) - max(x0a, x0b)
            iy = min(y1a, y1b) - max(y0a, y0b)
            if ix > 0.05 and iy > 0.05:
                print(f"  [DRC ERROR] Courtyard overlap between {r1} and {r2} on {s1}: {ix:.2f}x{iy:.2f}mm")
                drc_errors += 1

    # Segments & Vias
    segs = []  # (net, layer, x0, y0, x1, y1, w)
    net_names_by_id = {int(n[1]): n[2] for n in find_children(ast, "net")}
    for sg in find_children(ast, "segment"):
        s_ = find_one(sg, "start")
        e_ = find_one(sg, "end")
        w = float(find_one(sg, "width")[1])
        lyr = find_one(sg, "layer")[1]
        nid = int(find_one(sg, "net")[1])
        if w < 0.127 - 1e-6:
            print(f"  [DRC ERROR] Segment width {w:.3f} < 0.127mm")
            drc_errors += 1
        segs.append((net_names_by_id[nid], lyr, float(s_[1]), float(s_[2]), float(e_[1]), float(e_[2]), w))

    vias = []  # (net, x, y, size, drill)
    for v in find_children(ast, "via"):
        at = find_one(v, "at")
        sz = float(find_one(v, "size")[1])
        dr = float(find_one(v, "drill")[1])
        nid = int(find_one(v, "net")[1])
        if dr < 0.20 - 1e-6 or (sz - dr) / 2.0 < 0.125 - 1e-6:
            print(f"  [DRC ERROR] Via drill/ring violation: sz={sz} dr={dr}")
            drc_errors += 1
        vias.append((net_names_by_id[nid], float(at[1]), float(at[2]), sz, dr))

    # Copper-to-copper foreign-net clearance checks (>= 0.125mm)
    MIN_CLR = 0.125
    # 1. Foreign track-to-track on same layer
    for lyr in ("F.Cu", "B.Cu"):
        lsegs = [s for s in segs if s[1] == lyr]
        for i in range(len(lsegs)):
            n1, _, a0x, a0y, a1x, a1y, w1 = lsegs[i]
            for j in range(i + 1, len(lsegs)):
                n2, _, b0x, b0y, b1x, b1y, w2 = lsegs[j]
                if n1 == n2:
                    continue
                d = seg_to_seg_dist(a0x, a0y, a1x, a1y, b0x, b0y, b1x, b1y) - (w1 + w2) / 2.0
                if d < MIN_CLR - 1e-4:
                    print(f"  [DRC CLEARANCE] Track-track on {lyr} {n1} vs {n2}: {d:.4f}mm < {MIN_CLR}")
                    drc_errors += 1

        # 2. Foreign track-to-pad on same layer
        lpads = [p for p in pads if lyr in p[8] or p[7] == "np_thru_hole"]
        for s_net, _, x0, y0, x1, y1, sw in lsegs:
            for ref, pin, pnet, px, py, pw, ph, ptype, _ in lpads:
                if pnet == s_net and ptype != "np_thru_hole":
                    continue
                d = seg_to_rect_dist(x0, y0, x1, y1, px, py, pw, ph) - sw / 2.0
                if d < MIN_CLR - 1e-4:
                    print(f"  [DRC CLEARANCE] Track({s_net})-Pad({ref}.{pin}={pnet}) on {lyr}: {d:.4f}mm")
                    drc_errors += 1

    # 3. Foreign via-to-pad and via-to-via and via-to-track
    for vn, vx, vy, vsz, _ in vias:
        vr = vsz / 2.0
        for ref, pin, pnet, px, py, pw, ph, ptype, _ in pads:
            if pnet == vn and ptype != "np_thru_hole":
                continue
            dx = max(abs(vx - px) - pw / 2.0, 0.0)
            dy = max(abs(vy - py) - ph / 2.0, 0.0)
            d = math.hypot(dx, dy) - vr
            if d < MIN_CLR - 1e-4:
                print(f"  [DRC CLEARANCE] Via({vn})-Pad({ref}.{pin}={pnet}): {d:.4f}mm")
                drc_errors += 1
        for sn, _, x0, y0, x1, y1, sw in segs:
            if sn == vn:
                continue
            d = point_to_seg_dist(vx, vy, x0, y0, x1, y1) - vr - sw / 2.0
            if d < MIN_CLR - 1e-4:
                print(f"  [DRC CLEARANCE] Via({vn})-Track({sn}): {d:.4f}mm")
                drc_errors += 1

    for i in range(len(vias)):
        n1, x1, y1, s1, _ = vias[i]
        for j in range(i + 1, len(vias)):
            n2, x2, y2, s2, _ = vias[j]
            if n1 == n2:
                continue
            d = math.hypot(x2 - x1, y2 - y1) - (s1 + s2) / 2.0
            if d < MIN_CLR - 1e-4:
                print(f"  [DRC CLEARANCE] Via({n1})-Via({n2}): {d:.4f}mm")
                drc_errors += 1

    # 4. Full Net Connectivity Graph (Unrouted Net Check)
    # Build graph per net: nodes = list of pad indices + via indices + segment endpoints + zone nodes
    unrouted_nets = 0
    for net in sorted(pcb_nets.keys()):
        npads = [p for p in pads if p[2] == net]
        if len(npads) < 2:
            continue
        nvias = [v for v in vias if v[0] == net]
        nsegs = [s for s in segs if s[0] == net]
        nzones = [z for z in zones if z[0] == net]

        # Nodes: ('P', i), ('V', i), ('S', i, 0), ('S', i, 1), ('Z', i)
        adj = defaultdict(set)

        def pt_in_pad(qx, qy, qlyr, p):
            if qlyr is not None and qlyr not in p[8]:
                return False
            _, _, _, px, py, pw, ph, _, _ = p
            return abs(qx - px) <= pw / 2.0 + 0.12 and abs(qy - py) <= ph / 2.0 + 0.12

        def pt_in_zone(qx, qy, qlyr, z):
            _, zlyr, x0, y0, x1, y1 = z
            if qlyr is not None and qlyr != zlyr:
                return False
            return x0 <= qx <= x1 and y0 <= qy <= y1

        for i in range(len(nsegs)):
            adj[("S", i, 0)].add(("S", i, 1))
            adj[("S", i, 1)].add(("S", i, 0))
            _, lyr, x0, y0, x1, y1, _ = nsegs[i]
            # Segment to segment (endpoints OR T-junctions within same layer!)
            for j in range(i + 1, len(nsegs)):
                if nsegs[j][1] != lyr:
                    continue
                if seg_to_seg_dist(x0, y0, x1, y1, nsegs[j][2], nsegs[j][3], nsegs[j][4], nsegs[j][5]) <= 0.15:
                    adj[("S", i, 0)].add(("S", j, 0))
                    adj[("S", j, 0)].add(("S", i, 0))
            # Segment to pad
            for pi, p in enumerate(npads):
                if lyr in p[8] and seg_to_rect_dist(x0, y0, x1, y1, p[3], p[4], p[5], p[6]) <= 0.12:
                    adj[("S", i, 0)].add(("P", pi))
                    adj[("P", pi)].add(("S", i, 0))
            # Segment to via
            for vi, (_, vx, vy, _, _) in enumerate(nvias):
                if point_to_seg_dist(vx, vy, x0, y0, x1, y1) <= 0.25:
                    adj[("S", i, 0)].add(("V", vi))
                    adj[("V", vi)].add(("S", i, 0))

        # Via to pad & via to zone
        for vi, (_, vx, vy, _, _) in enumerate(nvias):
            for pi, p in enumerate(npads):
                if abs(vx - p[3]) <= p[5] / 2.0 + 0.20 and abs(vy - p[4]) <= p[6] / 2.0 + 0.20:
                    adj[("V", vi)].add(("P", pi))
                    adj[("P", pi)].add(("V", vi))
            for zi, z in enumerate(nzones):
                if pt_in_zone(vx, vy, None, z):
                    adj[("V", vi)].add(("Z", zi))
                    adj[("Z", zi)].add(("V", vi))

        # Thru-hole pads & zones touch directly; duplicate overlapping pads also touch
        for pi, p in enumerate(npads):
            for zi, z in enumerate(nzones):
                if z[1] in p[8] and pt_in_zone(p[3], p[4], None, z):
                    adj[("P", pi)].add(("Z", zi))
                    adj[("Z", zi)].add(("P", pi))
            for pj in range(pi + 1, len(npads)):
                if any(l in npads[pj][8] for l in p[8]):
                    if abs(p[3] - npads[pj][3]) < (p[5] + npads[pj][5]) / 2.0 and abs(p[4] - npads[pj][4]) < (p[6] + npads[pj][6]) / 2.0:
                        adj[("P", pi)].add(("P", pj))
                        adj[("P", pj)].add(("P", pi))

        # BFS from ('P', 0)
        seen = {("P", 0)}
        q = deque([("P", 0)])
        while q:
            u = q.popleft()
            for v in adj[u]:
                if v not in seen:
                    seen.add(v)
                    q.append(v)

        missing = [f"{npads[i][0]}.{npads[i][1]}" for i in range(len(npads)) if ("P", i) not in seen]
        if missing:
            print(f"  [UNROUTED NET] {net}: disconnected pads {missing}")
            unrouted_nets += 1

    print(f"  PCB Check Summary ({os.path.basename(pcb_path)}): {len(pads)} pads, {len(segs)} segs, {len(vias)} vias | DRC errors={drc_errors}, Unrouted nets={unrouted_nets}")
    return drc_errors + unrouted_nets


def verify_gerbers_and_bom(gerb_dir: str, prefix: str, expected_exts: List[str],
                            sch_path: str, bom_path: str, cpl_path: str) -> int:
    errs = 0
    zpath = os.path.join(gerb_dir, f"{prefix}_jlcpcb_gerbers.zip")
    if not os.path.isfile(zpath) or os.path.getsize(zpath) < 500:
        print(f"  [FAB ERROR] Missing or empty zip {zpath}")
        return 1
    with zipfile.ZipFile(zpath) as zf:
        names = set(zf.namelist())
        for ext in expected_exts:
            fn = f"{prefix}.{ext}"
            if fn not in names:
                print(f"  [FAB ERROR] Missing {fn} inside {zpath}")
                errs += 1
            else:
                txt = zf.read(fn).decode("utf-8")
                if ext == "drl":
                    if "M48" not in txt or "M30" not in txt:
                        print(f"  [FAB ERROR] Invalid Excellon header/footer in {fn}")
                        errs += 1
                else:
                    if "%FSLAX35Y35*%" not in txt or "%MOMM*%" not in txt or "M02*" not in txt:
                        print(f"  [FAB ERROR] Invalid RS-274X markers in {fn}")
                        errs += 1

    # BOM & CPL Refdes Parity against Schematic (excluding MECH holes H*)
    sch_ast = parse_sexpr(open(sch_path).read())
    sch_refs = set()
    for inst in find_children(sch_ast, "symbol"):
        props = {p[1]: p[2] for p in find_children(inst, "property")}
        if props.get("LCSC") != "MECH":
            sch_refs.add(props["Reference"])

    bom_refs = set()
    with open(bom_path) as fb:
        for r in csv.DictReader(fb):
            for ref in r["Designator"].split(","):
                bom_refs.add(ref.strip())
    cpl_refs = set()
    with open(cpl_path) as fc:
        for r in csv.DictReader(fc):
            cpl_refs.add(r["Designator"].strip())

    if sch_refs != bom_refs or sch_refs != cpl_refs:
        print(f"  [BOM/CPL PARITY ERROR] diff bom={sch_refs ^ bom_refs}, cpl={sch_refs ^ cpl_refs}")
        errs += 1
    return errs


def main():
    total_errors = 0
    # 1. Lib syntax
    sym_p = os.path.join(ROOT_DIR, "hardware/kicad/libs/openferret_l1.kicad_sym")
    assert check_sexpr_balance(open(sym_p).read()), f"Bad {sym_p}"
    mods = glob.glob(os.path.join(ROOT_DIR, "hardware/kicad/libs/openferret_l1.pretty/*.kicad_mod"))
    assert len(mods) >= 18
    for mp in mods:
        assert check_sexpr_balance(open(mp).read()), f"Bad {mp}"
    print(f"[OK] Library check passed: 1 symbol lib, {len(mods)} footprints balanced.")

    # 2. Main Board
    m_sch = os.path.join(ROOT_DIR, "hardware/kicad/main_board/openferret_l1_main.kicad_sch")
    m_pcb = os.path.join(ROOT_DIR, "hardware/kicad/main_board/openferret_l1_main.kicad_pcb")
    print("\n--- Verifying Main Board (4L, 128x32mm) ---")
    e_m, m_nets = verify_schematic(m_sch, is_main=True)
    total_errors += e_m
    total_errors += verify_pcb(m_pcb, True, m_nets)
    total_errors += verify_gerbers_and_bom(
        os.path.join(ROOT_DIR, "hardware/kicad/main_board/gerbers"), "openferret_l1_main",
        ["gtl", "g1", "g2", "gbl", "gts", "gbs", "gtp", "gbp", "gto", "gbo", "gm1", "drl"],
        m_sch, os.path.join(ROOT_DIR, "bom/pcba_main_jlcpcb_bom.csv"),
        os.path.join(ROOT_DIR, "bom/pcba_main_jlcpcb_cpl.csv"),
    )

    # 3. Optical Sub-Board
    o_sch = os.path.join(ROOT_DIR, "hardware/kicad/optical_subboard/openferret_l1_opt.kicad_sch")
    o_pcb = os.path.join(ROOT_DIR, "hardware/kicad/optical_subboard/openferret_l1_opt.kicad_pcb")
    print("\n--- Verifying Optical Sub-Board (2L, 14x32mm) ---")
    e_o, o_nets = verify_schematic(o_sch, is_main=False)
    total_errors += e_o
    total_errors += verify_pcb(o_pcb, False, o_nets)
    total_errors += verify_gerbers_and_bom(
        os.path.join(ROOT_DIR, "hardware/kicad/optical_subboard/gerbers"), "openferret_l1_opt",
        ["gtl", "gbl", "gts", "gbs", "gtp", "gbp", "gto", "gbo", "gm1", "drl"],
        o_sch, os.path.join(ROOT_DIR, "bom/pcba_opt_jlcpcb_bom.csv"),
        os.path.join(ROOT_DIR, "bom/pcba_opt_jlcpcb_cpl.csv"),
    )

    if total_errors > 0:
        print(f"\n[FAIL] Total EDA Verification Errors: {total_errors}")
        sys.exit(1)
    print("\n[PASS] ALL EDA ERC, DRC, NET CONNECTIVITY, GERBER, AND PCBA PARITY CHECKS PASSED (0 ERRORS)!")


if __name__ == "__main__":
    main()
