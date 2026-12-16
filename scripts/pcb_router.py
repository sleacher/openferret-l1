#!/usr/bin/env python3
"""Multi-Layer PCB Escape & High-Speed C++ A* Octilinear Router (via ctypes libpcbrouter.so)."""

from __future__ import annotations
import ctypes
import math
import os
import subprocess
from dataclasses import dataclass
from typing import Dict, List, Optional, Set, Tuple

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
_CPP_SRC = os.path.join(_SCRIPT_DIR, "pcb_router_core.cpp")
_SO_PATH = os.path.join(_SCRIPT_DIR, "libpcbrouter.so")

DEFAULT_VIA_SIZE = 0.46
DEFAULT_VIA_DRILL = 0.20


def _load_core_lib():
    if not os.path.isfile(_SO_PATH) or os.path.getmtime(_CPP_SRC) > os.path.getmtime(_SO_PATH):
        subprocess.run(
            ["g++", "-O3", "-shared", "-fPIC", "-std=c++17", _CPP_SRC, "-o", _SO_PATH],
            check=True,
        )
    lib = ctypes.CDLL(_SO_PATH)

    c_d = ctypes.c_double
    c_dp = ctypes.POINTER(ctypes.c_double)
    c_u8p = ctypes.POINTER(ctypes.c_uint8)
    c_u16p = ctypes.POINTER(ctypes.c_uint16)
    c_i32 = ctypes.c_int32
    c_i32p = ctypes.POINTER(ctypes.c_int32)

    lib.rasterize_blocked.argtypes = [
        c_i32, c_i32, c_d, c_d, c_d, c_d, c_d,
        c_i32, c_dp, c_dp, c_dp, c_dp, c_u8p, c_u8p, c_u8p, c_u8p, c_u8p, c_u8p, c_dp, c_dp,
        c_i32, c_dp, c_dp, c_dp, c_dp, c_dp, c_u8p,
        c_i32, c_dp, c_dp, c_dp,
        c_u8p, c_u8p, c_u8p,
    ]
    lib.rasterize_blocked.restype = None

    lib.astar_search.argtypes = [
        c_i32, c_i32, c_i32, c_u8p, c_i32, c_i32,
        c_u8p, c_u8p, c_u8p, c_u16p,
        c_i32, c_i32, c_i32, c_i32, c_i32, c_i32, c_d, c_d,
        c_i32p, c_i32,
    ]
    lib.astar_search.restype = c_i32

    lib.check_seg_clear.argtypes = [
        c_d, c_d, c_d, c_i32, c_d, c_d, c_d, c_d, c_d, c_d,
        c_i32, c_dp, c_dp, c_dp, c_dp, c_u8p, c_u8p, c_u8p,
        c_i32, c_dp, c_dp, c_dp, c_dp, c_dp, c_u8p,
        c_i32, c_dp, c_dp, c_dp,
    ]
    lib.check_seg_clear.restype = c_i32

    lib.rasterize_soft_tracks.argtypes = [
        c_i32, c_i32, c_d, c_d, c_d, c_d,
        c_i32, c_dp, c_dp, c_dp, c_dp, c_dp, c_u8p,
        c_i32, c_dp, c_dp, c_dp,
        c_u16p, c_u16p, c_u16p,
    ]
    lib.rasterize_soft_tracks.restype = None

    lib.astar_soft_search.argtypes = [
        c_i32, c_i32, c_i32, c_u8p, c_i32, c_i32,
        c_u8p, c_u8p, c_u8p, c_u16p, c_u16p, c_u16p, c_u16p,
        c_i32, c_i32, c_i32, c_i32, c_i32, c_i32, c_d, c_d,
        c_i32p, c_i32,
    ]
    lib.astar_soft_search.restype = c_i32
    return lib


_CORE = _load_core_lib()


@dataclass
class PadGeom:
    ref: str
    pin: str
    net: str
    x: float
    y: float
    w: float
    h: float
    shape: str
    ptype: str  # smd, thru_hole, np_thru_hole
    layers: str


@dataclass
class TrackSeg:
    net: str
    layer: str
    x0: float
    y0: float
    x1: float
    y1: float
    width: float


@dataclass
class ViaObj:
    net: str
    x: float
    y: float
    size: float = DEFAULT_VIA_SIZE
    drill: float = DEFAULT_VIA_DRILL


def point_to_seg_dist(px: float, py: float, x0: float, y0: float, x1: float, y1: float) -> float:
    dx, dy = x1 - x0, y1 - y0
    l2 = dx * dx + dy * dy
    if l2 <= 1e-12:
        return math.hypot(px - x0, py - y0)
    t = max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / l2))
    return math.hypot(px - (x0 + t * dx), py - (y0 + t * dy))


def seg_to_rect_dist(x0: float, y0: float, x1: float, y1: float, cx: float, cy: float, w: float, h: float) -> float:
    hw, hh = w / 2.0, h / 2.0
    rx0, rx1 = cx - hw, cx + hw
    ry0, ry1 = cy - hh, cy + hh

    def pt_box(qx: float, qy: float) -> float:
        return math.hypot(max(rx0 - qx, 0.0, qx - rx1), max(ry0 - qy, 0.0, qy - ry1))

    dx, dy = x1 - x0, y1 - y0
    p = [-dx, dx, -dy, dy]
    q = [x0 - rx0, rx1 - x0, y0 - ry0, ry1 - y0]
    u1, u2 = 0.0, 1.0
    hit = True
    for pi, qi in zip(p, q):
        if abs(pi) < 1e-12:
            if qi < 0:
                hit = False
                break
        else:
            t = qi / pi
            if pi < 0:
                if t > u2:
                    hit = False
                    break
                if t > u1:
                    u1 = t
            else:
                if t < u1:
                    hit = False
                    break
                if t < u2:
                    u2 = t
    if hit and u1 <= u2:
        return 0.0

    best = min(pt_box(x0, y0), pt_box(x1, y1))
    if abs(dx) > 1e-9:
        for bx in (rx0, rx1):
            t = (bx - x0) / dx
            if 0.0 < t < 1.0:
                best = min(best, pt_box(x0 + t * dx, y0 + t * dy))
    if abs(dy) > 1e-9:
        for by in (ry0, ry1):
            t = (by - y0) / dy
            if 0.0 < t < 1.0:
                best = min(best, pt_box(x0 + t * dx, y0 + t * dy))
    return best


def seg_to_seg_dist(a0x: float, a0y: float, a1x: float, a1y: float,
                    b0x: float, b0y: float, b1x: float, b1y: float) -> float:
    if not (max(a0x, a1x) < min(b0x, b1x) or max(b0x, b1x) < min(a0x, a1x) or
            max(a0y, a1y) < min(b0y, b1y) or max(b0y, b1y) < min(a0y, a1y)):
        d1 = (b1x - b0x) * (a0y - b0y) - (b1y - b0y) * (a0x - b0x)
        d2 = (b1x - b0x) * (a1y - b0y) - (b1y - b0y) * (a1x - b0x)
        d3 = (a1x - a0x) * (b0y - a0y) - (a1y - a0y) * (b0x - a0x)
        d4 = (a1x - a0x) * (b1y - a0y) - (a1y - a0y) * (b1x - a0x)
        if ((d1 > 0 and d2 < 0) or (d1 < 0 and d2 > 0)) and ((d3 > 0 and d4 < 0) or (d3 < 0 and d4 > 0)):
            return 0.0
    return min(
        point_to_seg_dist(a0x, a0y, b0x, b0y, b1x, b1y),
        point_to_seg_dist(a1x, a1y, b0x, b0y, b1x, b1y),
        point_to_seg_dist(b0x, b0y, a0x, a0y, a1x, a1y),
        point_to_seg_dist(b1x, b1y, a0x, a0y, a1x, a1y),
    )


class GridRouter:
    """Fast C++-accelerated 2-layer octilinear router with negotiated-congestion support."""

    def __init__(self, bw: float, bh: float, step: float = 0.10, edge_margin: float = 0.35,
                 comp_centers: Optional[Dict[str, Tuple[float, float]]] = None):
        self.bw = bw
        self.bh = bh
        self.step = step
        self.nx = int(round(bw / step)) + 1
        self.ny = int(round(bh / step)) + 1
        self.edge_margin = edge_margin
        self.comp_centers: Dict[str, Tuple[float, float]] = comp_centers or {}
        self.pads: List[PadGeom] = []
        self.tracks: List[TrackSeg] = []
        self.vias: List[ViaObj] = []

        self._layer_stride = self.nx * self.ny
        self._total_nodes = 2 * self._layer_stride
        self._blk0 = (ctypes.c_uint8 * self._layer_stride)()
        self._blk1 = (ctypes.c_uint8 * self._layer_stride)()
        self._via_blk = (ctypes.c_uint8 * self._layer_stride)()
        self._is_target = (ctypes.c_uint8 * self._total_nodes)()
        self._congestion = (ctypes.c_uint16 * self._layer_stride)()
        self._zero_cong = (ctypes.c_uint16 * self._layer_stride)()
        self._soft0 = (ctypes.c_uint16 * self._layer_stride)()
        self._soft1 = (ctypes.c_uint16 * self._layer_stride)()
        self._soft_via = (ctypes.c_uint16 * self._layer_stride)()
        self._max_path_len = 16384
        self._out_path = (ctypes.c_int32 * self._max_path_len)()

        self._pad_cache_len = -1
        self._fine_ic_boxes = None

    def reset_congestion(self) -> None:
        ctypes.memset(self._congestion, 0, self._layer_stride * 2)

    def bump_congestion(self, wx: float, wy: float, radius_mm: float = 2.8, amount: int = 12) -> None:
        cx, cy = self.to_grid(wx, wy)
        rad = int(round(radius_mm / self.step))
        r2 = rad * rad
        nx, ny = self.nx, self.ny
        cong = self._congestion
        for dy in range(-rad, rad + 1):
            gy = cy + dy
            if gy < 1 or gy >= ny - 1:
                continue
            base = gy * nx
            for dx in range(-rad, rad + 1):
                if dx * dx + dy * dy > r2:
                    continue
                gx = cx + dx
                if 1 <= gx < nx - 1:
                    val = cong[base + gx] + amount
                    cong[base + gx] = val if val < 450 else 450

    def to_grid(self, x: float, y: float) -> Tuple[int, int]:
        return (max(2, min(self.nx - 3, int(round(x / self.step)))),
                max(2, min(self.ny - 3, int(round(y / self.step)))))

    def to_world(self, ix: int, iy: int) -> Tuple[float, float]:
        return round(ix * self.step, 4), round(iy * self.step, 4)

    def _pad_layers_mask(self, pad: PadGeom) -> int:
        if "*.Cu" in pad.layers:
            return 3
        m = 0
        if "F.Cu" in pad.layers:
            m |= 1
        if "B.Cu" in pad.layers:
            m |= 2
        return m

    def _pad_layers(self, pad: PadGeom) -> List[int]:
        if "*.Cu" in pad.layers:
            return [0, 1]
        res = []
        if "F.Cu" in pad.layers:
            res.append(0)
        if "B.Cu" in pad.layers:
            res.append(1)
        return res

    def _find_pad(self, x: float, y: float, lyr_name: str, net: str) -> Optional[PadGeom]:
        for p in self.pads:
            if p.net == net and abs(p.x - x) < 0.06 and abs(p.y - y) < 0.06:
                if lyr_name in p.layers or "*.Cu" in p.layers:
                    return p
        for p in self.pads:
            if p.net == net and abs(p.x - x) < 0.06 and abs(p.y - y) < 0.06:
                return p
        return None

    def _pad_outward_dir(self, p: Optional[PadGeom], tx: float, ty: float) -> Tuple[float, float]:
        if p is None:
            return (0.0, 0.0)
        cx, cy = self.comp_centers.get(p.ref, (tx, ty))
        dx, dy = p.x - cx, p.y - cy
        if p.w > p.h * 1.25:
            return (1.0 if dx >= 0 else -1.0, 0.0)
        if p.h > p.w * 1.25:
            return (0.0, 1.0 if dy >= 0 else -1.0)
        if math.hypot(dx, dy) > 0.2:
            if abs(dx) >= abs(dy):
                return (1.0 if dx >= 0 else -1.0, 0.0)
            return (0.0, 1.0 if dy >= 0 else -1.0)
        return (0.0, 0.0)

    def _ensure_pad_cbufs(self) -> None:
        n = len(self.pads)
        if n == self._pad_cache_len:
            return
        self._pad_cache_len = n
        self._p_x = (ctypes.c_double * n)(*(p.x for p in self.pads))
        self._p_y = (ctypes.c_double * n)(*(p.y for p in self.pads))
        self._p_w = (ctypes.c_double * n)(*(p.w for p in self.pads))
        self._p_h = (ctypes.c_double * n)(*(p.h for p in self.pads))
        self._p_is_smd = (ctypes.c_uint8 * n)(*(1 if p.ptype == "smd" else 0 for p in self.pads))
        self._p_is_npth = (ctypes.c_uint8 * n)(*(1 if p.ptype == "np_thru_hole" else 0 for p in self.pads))
        self._p_lmask = (ctypes.c_uint8 * n)(*(self._pad_layers_mask(p) for p in self.pads))
        self._p_is_foreign = (ctypes.c_uint8 * n)()

        fine = [0] * n
        skip_halo = [0] * n
        uxs = [0.0] * n
        uys = [0.0] * n
        for i, p in enumerate(self.pads):
            ux, uy = self._pad_outward_dir(p, p.x, p.y)
            uxs[i], uys[i] = ux, uy
            if p.ref == "J1":
                skip_halo[i] = 1
            if p.ptype == "smd" and p.net:
                for j, op in enumerate(self.pads):
                    if i == j or op.net == p.net or op.ptype == "np_thru_hole":
                        continue
                    if math.hypot(op.x - p.x, op.y - p.y) < 0.85:
                        fine[i] = 1
                        break
        self._p_is_fine = (ctypes.c_uint8 * n)(*fine)
        self._p_skip_halo = (ctypes.c_uint8 * n)(*skip_halo)
        self._p_ux = (ctypes.c_double * n)(*uxs)
        self._p_uy = (ctypes.c_double * n)(*uys)

    def _prepare_net_cbufs(self, active_net: str,
                           tracks_override: Optional[List[TrackSeg]] = None,
                           vias_override: Optional[List[ViaObj]] = None):
        self._ensure_pad_cbufs()
        n = len(self.pads)
        f_arr = self._p_is_foreign
        for i, p in enumerate(self.pads):
            f_arr[i] = 1 if (p.net != active_net or p.ptype == "np_thru_hole") else 0

        src_tracks = self.tracks if tracks_override is None else tracks_override
        f_tracks = [t for t in src_tracks if t.net != active_net]
        nt = len(f_tracks)
        t_x0 = (ctypes.c_double * max(1, nt))(*(t.x0 for t in f_tracks)) if nt else (ctypes.c_double * 1)()
        t_y0 = (ctypes.c_double * max(1, nt))(*(t.y0 for t in f_tracks)) if nt else (ctypes.c_double * 1)()
        t_x1 = (ctypes.c_double * max(1, nt))(*(t.x1 for t in f_tracks)) if nt else (ctypes.c_double * 1)()
        t_y1 = (ctypes.c_double * max(1, nt))(*(t.y1 for t in f_tracks)) if nt else (ctypes.c_double * 1)()
        t_w = (ctypes.c_double * max(1, nt))(*(t.width for t in f_tracks)) if nt else (ctypes.c_double * 1)()
        t_lyr = (ctypes.c_uint8 * max(1, nt))(*(0 if t.layer == "F.Cu" else 1 for t in f_tracks)) if nt else (ctypes.c_uint8 * 1)()

        src_vias = self.vias if vias_override is None else vias_override
        f_vias = [v for v in src_vias if v.net != active_net]
        nv = len(f_vias)
        v_x = (ctypes.c_double * max(1, nv))(*(v.x for v in f_vias)) if nv else (ctypes.c_double * 1)()
        v_y = (ctypes.c_double * max(1, nv))(*(v.y for v in f_vias)) if nv else (ctypes.c_double * 1)()
        v_sz = (ctypes.c_double * max(1, nv))(*(v.size for v in f_vias)) if nv else (ctypes.c_double * 1)()
        return (n, nt, t_x0, t_y0, t_x1, t_y1, t_w, t_lyr, nv, v_x, v_y, v_sz)

    def _build_blocked_map_c(self, active_net: str, trace_w: float, clearance: float, net_bufs) -> None:
        n, nt, t_x0, t_y0, t_x1, t_y1, t_w, t_lyr, nv, v_x, v_y, v_sz = net_bufs
        _CORE.rasterize_blocked(
            self.nx, self.ny, self.step, self.edge_margin,
            trace_w, clearance, DEFAULT_VIA_SIZE,
            n, self._p_x, self._p_y, self._p_w, self._p_h,
            self._p_is_foreign, self._p_is_smd, self._p_is_npth,
            self._p_lmask, self._p_is_fine, self._p_skip_halo, self._p_ux, self._p_uy,
            nt, t_x0, t_y0, t_x1, t_y1, t_w, t_lyr,
            nv, v_x, v_y, v_sz,
            self._blk0, self._blk1, self._via_blk,
        )
        # Prevent QFN/TQFN/LGA/TSSOP traces from walking backward INSIDE IC bodies on F.Cu
        if self._fine_ic_boxes is None:
            from collections import defaultdict
            by_ref = defaultdict(list)
            for i, p in enumerate(self.pads):
                if self._p_is_fine[i] and "F.Cu" in p.layers:
                    by_ref[p.ref].append(p)
            self._fine_ic_boxes = []
            for ref, plist in by_ref.items():
                if len(plist) < 8 or ref == "J1":
                    continue
                cx, cy = self.comp_centers.get(ref, (0.0, 0.0))
                xs = [abs(p.x - cx) - p.w / 2.0 for p in plist if abs(p.x - cx) > 0.5]
                ys = [abs(p.y - cy) - p.h / 2.0 for p in plist if abs(p.y - cy) > 0.5]
                if xs and ys:
                    rx = min(xs) - 0.10
                    ry = min(ys) - 0.10
                    if rx > 0.4 and ry > 0.4:
                        ix0 = max(0, int(math.floor((cx - rx) / self.step)))
                        ix1 = min(self.nx - 1, int(math.ceil((cx + rx) / self.step)))
                        iy0 = max(0, int(math.floor((cy - ry) / self.step)))
                        iy1 = min(self.ny - 1, int(math.ceil((cy + ry) / self.step)))
                        self._fine_ic_boxes.append((ix0, ix1, iy0, iy1))
        for ix0, ix1, iy0, iy1 in self._fine_ic_boxes:
            for iy in range(iy0, iy1 + 1):
                base = iy * self.nx
                for ix in range(ix0, ix1 + 1):
                    self._blk0[base + ix] = 1
                    self._via_blk[base + ix] = 1

    def _seg_is_clear_c(self, lyr: int, x0: float, y0: float, x1: float, y1: float,
                        trace_w: float, min_clr: float, net_bufs) -> bool:
        n, nt, t_x0, t_y0, t_x1, t_y1, t_w, t_lyr, nv, v_x, v_y, v_sz = net_bufs
        return bool(_CORE.check_seg_clear(
            self.bw, self.bh, self.edge_margin,
            lyr, x0, y0, x1, y1, trace_w, min_clr,
            n, self._p_x, self._p_y, self._p_w, self._p_h,
            self._p_is_foreign, self._p_is_npth, self._p_lmask,
            nt, t_x0, t_y0, t_x1, t_y1, t_w, t_lyr,
            nv, v_x, v_y, v_sz,
        ))

    def _seg_is_clear(self, net: str, lyr: int, x0: float, y0: float, x1: float, y1: float,
                      trace_w: float, min_clr: float) -> bool:
        bufs = self._prepare_net_cbufs(net)
        return self._seg_is_clear_c(lyr, x0, y0, x1, y1, trace_w, min_clr, bufs)

    def place_plane_via(
        self, net: str, px: float, py: float, trace_w: float = 0.20,
        clearance: float = 0.135, pad_layers: str = "F.Cu",
        radii: Tuple[float, ...] = (0.75, 1.00, 1.30, 1.65, 2.10, 2.65),
        keepout_pts: Optional[List[Tuple[float, float, str]]] = None,
        bounds_rect: Optional[Tuple[float, float, float, float]] = None,
    ) -> Optional[ViaObj]:
        lyr = 0 if "F.Cu" in pad_layers else 1
        lname = "F.Cu" if lyr == 0 else "B.Cu"
        pad_obj = self._find_pad(px, py, pad_layers, net)
        ux, uy = self._pad_outward_dir(pad_obj, px, py)

        if abs(ux) + abs(uy) > 0.1:
            base_ang = round(math.degrees(math.atan2(uy, ux)))
            angles = [base_ang]
            for delta in (30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180):
                angles.append(base_ang + delta)
        else:
            angles = list(range(0, 360, 30))

        min_clr = max(0.132, clearance)
        vr = DEFAULT_VIA_SIZE * 0.5
        bufs = self._prepare_net_cbufs(net)
        for r in radii:
            for ang_deg in angles:
                rad = math.radians(ang_deg)
                vx = round(px + r * math.cos(rad), 3)
                vy = round(py + r * math.sin(rad), 3)
                if not (self.edge_margin + 0.30 <= vx <= self.bw - self.edge_margin - 0.30 and
                        self.edge_margin + 0.30 <= vy <= self.bh - self.edge_margin - 0.30):
                    continue
                if bounds_rect is not None:
                    if not (bounds_rect[0] <= vx <= bounds_rect[2] and bounds_rect[1] <= vy <= bounds_rect[3]):
                        continue
                ok = True
                if keepout_pts:
                    for kx, ky, knet in keepout_pts:
                        if knet != net and math.hypot(vx - kx, vy - ky) < 0.60:
                            ok = False
                            break
                    if not ok:
                        continue
                for p in self.pads:
                    if p.net == net and abs(p.x - px) < 0.05 and abs(p.y - py) < 0.05:
                        dxp = max(abs(vx - p.x) - p.w / 2.0, 0.0)
                        dyp = max(abs(vy - p.y) - p.h / 2.0, 0.0)
                        if dxp * dxp + dyp * dyp < 0.02:
                            ok = False
                            break
                        continue
                    if p.net != net or p.ptype == "np_thru_hole":
                        dxp = max(abs(vx - p.x) - p.w / 2.0, 0.0)
                        dyp = max(abs(vy - p.y) - p.h / 2.0, 0.0)
                        if math.hypot(dxp, dyp) < min_clr + vr:
                            ok = False
                            break
                if not ok:
                    continue
                for v in self.vias:
                    if math.hypot(vx - v.x, vy - v.y) < (min_clr + v.size / 2.0 + vr if v.net != net else 0.44):
                        ok = False
                        break
                if not ok:
                    continue
                for t in self.tracks:
                    if t.net != net and point_to_seg_dist(vx, vy, t.x0, t.y0, t.x1, t.y1) < min_clr + vr + t.width / 2.0:
                        ok = False
                        break
                if not ok:
                    continue
                if not self._seg_is_clear_c(lyr, px, py, vx, vy, trace_w, min_clr, bufs):
                    continue
                via = ViaObj(net, vx, vy, size=DEFAULT_VIA_SIZE, drill=DEFAULT_VIA_DRILL)
                self.vias.append(via)
                self.tracks.append(TrackSeg(net, lname, px, py, vx, vy, trace_w))
                return via
        return None

    def _is_open_component(
        self, lyr: int, gx: int, gy: int, min_cells: int = 1500,
        known_dead: Optional[Set[Tuple[int, int, int]]] = None,
    ) -> bool:
        if known_dead is not None and (lyr, gx, gy) in known_dead:
            return False
        from collections import deque
        nx, ny = self.nx, self.ny
        blk0, blk1, vblk = self._blk0, self._blk1, self._via_blk
        q = deque([(lyr, gx, gy)])
        vis = {(lyr, gx, gy)}
        while q:
            cl, cx, cy = q.popleft()
            if len(vis) >= min_cells:
                return True
            bc = blk0 if cl == 0 else blk1
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nx_, ny_ = cx + dx, cy + dy
                if 1 <= nx_ < nx - 1 and 1 <= ny_ < ny - 1:
                    if dx != 0 and dy != 0 and (bc[cy * nx + nx_] or bc[ny_ * nx + cx]):
                        continue
                    idx = ny_ * nx + nx_
                    if not bc[idx] and (cl, nx_, ny_) not in vis:
                        vis.add((cl, nx_, ny_))
                        q.append((cl, nx_, ny_))
            c_idx = cy * nx + cx
            if not vblk[c_idx]:
                ol = 1 - cl
                bo = blk1 if ol == 1 else blk0
                if not bo[c_idx] and (ol, cx, cy) not in vis:
                    vis.add((ol, cx, cy))
                    q.append((ol, cx, cy))
        if known_dead is not None:
            known_dead.update(vis)
        return False

    def _escape_terminal(
        self, net: str, tx: float, ty: float, lyr_name: str,
        trace_w: float, min_clr: float, bufs,
        vias_list: Optional[List[ViaObj]] = None,
        tracks_list: Optional[List[TrackSeg]] = None,
    ) -> Optional[Tuple[int, int, int, float, float, List[TrackSeg]]]:
        nx, ny = self.nx, self.ny
        known_dead: Set[Tuple[int, int, int]] = set()
        cand_lyrs = [0, 1] if "*.Cu" in lyr_name else ([0] if "F.Cu" in lyr_name else [1])
        primary_lyr = cand_lyrs[0]
        lname_pri = "F.Cu" if primary_lyr == 0 else "B.Cu"
        pad_obj = self._find_pad(tx, ty, lyr_name, net)

        ux, uy = self._pad_outward_dir(pad_obj, tx, ty)
        has_fine_neighbor = False
        if pad_obj is not None and pad_obj.ptype == "smd":
            pmask = self._pad_layers_mask(pad_obj)
            for op in self.pads:
                if op is pad_obj or op.net == net:
                    continue
                if (pmask & self._pad_layers_mask(op)) == 0:
                    continue
                if math.hypot(op.x - tx, op.y - ty) < 0.85:
                    has_fine_neighbor = True
                    break

        blk = (self._blk0, self._blk1)
        chk_vias = self.vias if vias_list is None else vias_list
        chk_tracks = self.tracks if tracks_list is None else tracks_list
        candidate_dirs: List[Tuple[float, float]] = []
        if abs(ux) + abs(uy) > 0.1:
            candidate_dirs.append((ux, uy))
            if pad_obj is not None and pad_obj.ref == "J1":
                candidate_dirs.append((-ux, -uy))
            elif pad_obj is not None and pad_obj.ptype == "smd":
                cx_p, cy_p = self.comp_centers.get(pad_obj.ref, (tx, ty))
                alt_x = (1.0 if pad_obj.x > cx_p + 0.3 else (-1.0 if pad_obj.x < cx_p - 0.3 else 0.0), 0.0)
                alt_y = (0.0, 1.0 if pad_obj.y > cy_p + 0.3 else (-1.0 if pad_obj.y < cy_p - 0.3 else 0.0))
                for alt in (alt_x, alt_y):
                    if abs(alt[0]) + abs(alt[1]) > 0.1 and alt not in candidate_dirs:
                        candidate_dirs.append(alt)

        best_fallback = None
        best_fb_dist = 1e9

        # 1. Outward radial escape straight past fine-pad row (require >=1500 open cells)
        if pad_obj is not None and pad_obj.ptype == "smd" and candidate_dirs:
            half_len = max(pad_obj.w, pad_obj.h) / 2.0
            ext_distances = [round(half_len + d, 3) for d in (1.60, 2.00, 1.25, 0.90, 0.65, 2.45)]
            for dx_u, dy_u in candidate_dirs:
                for d_ext in ext_distances:
                    tip_x = round(tx + dx_u * d_ext, 4)
                    tip_y = round(ty + dy_u * d_ext, 4)
                    if not self._seg_is_clear_c(primary_lyr, tx, ty, tip_x, tip_y, trace_w, min_clr, bufs):
                        continue
                    gx0, gy0 = self.to_grid(tip_x, tip_y)
                    best_n = None
                    best_d = 1e9
                    for rad in range(0, 6):
                        for dy in range(-rad, rad + 1):
                            for dx in range(-rad, rad + 1):
                                if max(abs(dx), abs(dy)) != rad:
                                    continue
                                nx_, ny_ = gx0 + dx, gy0 + dy
                                if 1 <= nx_ < nx - 1 and 1 <= ny_ < ny - 1 and not blk[primary_lyr][ny_ * nx + nx_]:
                                    wx, wy = self.to_world(nx_, ny_)
                                    d = math.hypot(wx - tip_x, wy - tip_y)
                                    if d < best_d and self._seg_is_clear_c(primary_lyr, tip_x, tip_y, wx, wy, trace_w, min_clr, bufs):
                                        best_d = d
                                        best_n = (nx_, ny_, wx, wy)
                        if best_n is not None and rad >= 1:
                            break
                    if best_n is not None:
                        gx, gy, wx, wy = best_n
                        segs = [TrackSeg(net, lname_pri, tx, ty, tip_x, tip_y, trace_w)]
                        if math.hypot(wx - tip_x, wy - tip_y) > 1e-4:
                            segs.append(TrackSeg(net, lname_pri, tip_x, tip_y, wx, wy, trace_w))
                        if self._is_open_component(primary_lyr, gx, gy, 1500, known_dead):
                            return (primary_lyr, gx, gy, wx, wy, segs)
                        if best_fallback is None:
                            best_fallback = (primary_lyr, gx, gy, wx, wy, segs)

        # 2. Direct grid attachment for passives / thru-holes / fanout tips / sparser pads
        if not has_fine_neighbor or (pad_obj is None) or (pad_obj.ptype != "smd"):
            gx, gy = self.to_grid(tx, ty)
            for lyr in cand_lyrs:
                lname = "F.Cu" if lyr == 0 else "B.Cu"
                best_n = None
                best_d = 1e9
                for rad in range(0, 10):
                    for dy in range(-rad, rad + 1):
                        for dx in range(-rad, rad + 1):
                            if max(abs(dx), abs(dy)) != rad:
                                continue
                            nx_, ny_ = gx + dx, gy + dy
                            if 1 <= nx_ < nx - 1 and 1 <= ny_ < ny - 1 and not blk[lyr][ny_ * nx + nx_]:
                                wx, wy = self.to_world(nx_, ny_)
                                d = math.hypot(wx - tx, wy - ty)
                                if d < best_d and (d < 1e-4 or self._seg_is_clear_c(lyr, tx, ty, wx, wy, trace_w, min_clr, bufs)):
                                    if self._is_open_component(lyr, nx_, ny_, 1500, known_dead):
                                        best_d = d
                                        best_n = (nx_, ny_, wx, wy)
                                    elif d < best_fb_dist:
                                        segs_fb = []
                                        if d > 1e-4:
                                            segs_fb.append(TrackSeg(net, lname, tx, ty, wx, wy, trace_w))
                                        best_fb_dist = d
                                        best_fallback = (lyr, nx_, ny_, wx, wy, segs_fb)
                    if best_n is not None and rad >= 1:
                        break
                if best_n is not None:
                    gx_hit, gy_hit, wx, wy = best_n
                    segs = []
                    if math.hypot(wx - tx, wy - ty) > 1e-4:
                        segs.append(TrackSeg(net, lname, tx, ty, wx, wy, trace_w))
                    return (lyr, gx_hit, gy_hit, wx, wy, segs)

        # 3. Direct staggered via drop right past pin or fanout tip -> opposite layer
        vr = DEFAULT_VIA_SIZE * 0.5
        def _try_via_at(vx: float, vy: float, src_lyr: int) -> Optional[Tuple[int, int, int, float, float, List[TrackSeg]]]:
            src_lname = "F.Cu" if src_lyr == 0 else "B.Cu"
            other_lyr = 1 - src_lyr
            other_lname = "B.Cu" if other_lyr == 1 else "F.Cu"
            if not (self.edge_margin + 0.30 <= vx <= self.bw - self.edge_margin - 0.30 and
                    self.edge_margin + 0.30 <= vy <= self.bh - self.edge_margin - 0.30):
                return None
            if math.hypot(vx - tx, vy - ty) > 1e-4 and not self._seg_is_clear_c(src_lyr, tx, ty, vx, vy, trace_w, min_clr, bufs):
                return None
            for p in self.pads:
                if p.net != net or p.ptype == "np_thru_hole":
                    if math.hypot(max(abs(vx - p.x) - p.w / 2.0, 0.0), max(abs(vy - p.y) - p.h / 2.0, 0.0)) < min_clr + vr:
                        return None
            for v in chk_vias:
                if v.net != net and math.hypot(vx - v.x, vy - v.y) < min_clr + v.size / 2.0 + vr:
                    return None
            for t in chk_tracks:
                if t.net != net and point_to_seg_dist(vx, vy, t.x0, t.y0, t.x1, t.y1) < min_clr + vr + t.width / 2.0:
                    return None
            gx0, gy0 = self.to_grid(vx, vy)
            for rad in range(0, 6):
                for dy in range(-rad, rad + 1):
                    for dx in range(-rad, rad + 1):
                        nx_, ny_ = gx0 + dx, gy0 + dy
                        if 1 <= nx_ < nx - 1 and 1 <= ny_ < ny - 1 and not blk[other_lyr][ny_ * nx + nx_]:
                            wx, wy = self.to_world(nx_, ny_)
                            d_ow = math.hypot(wx - vx, wy - vy)
                            if (d_ow < 1e-4 or self._seg_is_clear_c(other_lyr, vx, vy, wx, wy, trace_w, min_clr, bufs)):
                                if self._is_open_component(other_lyr, nx_, ny_, 1500, known_dead):
                                    self.vias.append(ViaObj(net, vx, vy, size=DEFAULT_VIA_SIZE, drill=DEFAULT_VIA_DRILL))
                                    segs = []
                                    if math.hypot(vx - tx, vy - ty) > 1e-4:
                                        segs.append(TrackSeg(net, src_lname, tx, ty, vx, vy, trace_w))
                                    if d_ow > 1e-4:
                                        segs.append(TrackSeg(net, other_lname, vx, vy, wx, wy, trace_w))
                                    return (other_lyr, nx_, ny_, wx, wy, segs)
            return None

        if pad_obj is not None and pad_obj.ptype == "smd" and candidate_dirs:
            half_len = max(pad_obj.w, pad_obj.h) / 2.0
            for dx_u, dy_u in candidate_dirs:
                for d_ext in (half_len + 0.52, half_len + 0.85, half_len + 1.25, half_len + 1.65, half_len + 2.15):
                    vx = round(tx + dx_u * d_ext, 3)
                    vy = round(ty + dy_u * d_ext, 3)
                    res = _try_via_at(vx, vy, primary_lyr)
                    if res is not None:
                        return res
        elif pad_obj is None and len(cand_lyrs) == 1:
            # Fanout tips trapped on primary_lyr: try dropping via at r in (0.0, 0.35, 0.55)
            res = _try_via_at(round(tx, 3), round(ty, 3), primary_lyr)
            if res is not None:
                return res
            for r in (0.35, 0.55):
                for ang in range(0, 360, 45):
                    rad = math.radians(ang)
                    vx = round(tx + r * math.cos(rad), 3)
                    vy = round(ty + r * math.sin(rad), 3)
                    res = _try_via_at(vx, vy, primary_lyr)
                    if res is not None:
                        return res

        return best_fallback

    def route_net_mst(
        self,
        net: str,
        terminals: List[Tuple[float, float, str]],
        trace_w: float = 0.135,
        clearance: float = 0.135,
        prefer_layer: int = 0,
        seed_anchors: Optional[List[Tuple[float, float, str]]] = None,
    ) -> bool:
        if not seed_anchors and len(terminals) < 2:
            return True
        if seed_anchors and len(terminals) < 1:
            return True

        orig_t = len(self.tracks)
        orig_v = len(self.vias)
        min_clr = max(0.132, clearance)
        net_bufs = self._prepare_net_cbufs(net)
        self._build_blocked_map_c(net, trace_w, clearance, net_bufs)
        nx, ny = self.nx, self.ny
        layer_stride = self._layer_stride
        blk = (self._blk0, self._blk1)

        anchor_nodes: List[Tuple[int, int, int, float, float, float, float, str]] = []
        if seed_anchors:
            for ax, ay, alyr in seed_anchors:
                esc = self._escape_terminal(net, ax, ay, alyr, trace_w, min_clr, net_bufs)
                if esc is not None:
                    lyr, gx, gy, wx, wy, esc_segs = esc
                    self.tracks.extend(esc_segs)
                    anchor_nodes.append((lyr, gx, gy, wx, wy, ax, ay, alyr))
            if not anchor_nodes:
                del self.tracks[orig_t:]
                del self.vias[orig_v:]
                return False

        term_nodes: List[Tuple[int, int, int, float, float, float, float, str]] = []
        for tx, ty, lyr_name in terminals:
            esc = self._escape_terminal(net, tx, ty, lyr_name, trace_w, min_clr, net_bufs)
            if esc is None:
                del self.tracks[orig_t:]
                del self.vias[orig_v:]
                return False
            lyr, gx, gy, wx, wy, esc_segs = esc
            self.tracks.extend(esc_segs)
            term_nodes.append((lyr, gx, gy, wx, wy, tx, ty, lyr_name))

        def _node_cells(node: Tuple[int, int, int, float, float, float, float, str]) -> List[int]:
            l, gx, gy, wx, wy, tx, ty, lyr_name = node
            cells = [l * layer_stride + gy * nx + gx]
            if "*.Cu" in lyr_name and math.hypot(wx - tx, wy - ty) < 0.08:
                ol = 1 - l
                if not blk[ol][gy * nx + gx]:
                    cells.append(ol * layer_stride + gy * nx + gx)
            return cells

        for nd in anchor_nodes:
            for k in _node_cells(nd):
                blk[k // layer_stride][k % layer_stride] = 0
        for nd in term_nodes:
            for k in _node_cells(nd):
                blk[k // layer_stride][k % layer_stride] = 0

        # Euclidean Prim MST (multi-source when seed_anchors provided, else rooted at term_nodes[0])
        n_terms = len(term_nodes)
        route_order: List[int] = []
        if anchor_nodes:
            visited_pts = [(an[3], an[4]) for an in anchor_nodes]
            used = [False] * n_terms
            for _ in range(n_terms):
                best_j, best_d = -1, 1e12
                for j in range(n_terms):
                    if used[j]:
                        continue
                    txw, tyw = term_nodes[j][3], term_nodes[j][4]
                    d = min(math.hypot(vx - txw, vy - tyw) for vx, vy in visited_pts)
                    if d < best_d:
                        best_d = d
                        best_j = j
                used[best_j] = True
                route_order.append(best_j)
                visited_pts.append((term_nodes[best_j][3], term_nodes[best_j][4]))
            net_cells: Set[int] = set()
            for an in anchor_nodes:
                net_cells.update(_node_cells(an))
        else:
            visited = [False] * n_terms
            visited[0] = True
            for _ in range(n_terms - 1):
                best_j, best_d = -1, 1e12
                for i in range(n_terms):
                    if not visited[i]:
                        continue
                    for j in range(n_terms):
                        if visited[j]:
                            continue
                        d = math.hypot(term_nodes[i][3] - term_nodes[j][3], term_nodes[i][4] - term_nodes[j][4])
                        if d < best_d:
                            best_d = d
                            best_j = j
                visited[best_j] = True
                route_order.append(best_j)
            net_cells = set(_node_cells(term_nodes[0]))

        is_target = self._is_target
        ctypes.memset(is_target, 0, self._total_nodes)
        for tk in net_cells:
            is_target[tk] = 1

        for j in route_order:
            j_cells = _node_cells(term_nodes[j])
            if any(c in net_cells for c in j_cells):
                for c in j_cells:
                    net_cells.add(c)
                    is_target[c] = 1
                continue

            plen = 0
            for sk in j_cells:
                rem_s = sk % layer_stride
                sx, sy = rem_s % nx, rem_s // nx

                tx_g, ty_g = sx, sy
                best_td = 1e12
                for tk in net_cells:
                    rem = tk % layer_stride
                    ux, uy = rem % nx, rem // nx
                    d = abs(ux - sx) + abs(uy - sy)
                    if d < best_td:
                        best_td = d
                        tx_g, ty_g = ux, uy

                margin_cells = int(round(20.0 / self.step))
                w_x0 = max(1, min(sx, tx_g) - margin_cells)
                w_x1 = min(nx - 2, max(sx, tx_g) + margin_cells)
                w_y0 = max(1, min(sy, ty_g) - margin_cells)
                w_y1 = min(ny - 2, max(sy, ty_g) + margin_cells)

                plen = _CORE.astar_search(
                    nx, ny, sk, is_target, tx_g, ty_g,
                    self._blk0, self._blk1, self._via_blk, self._congestion,
                    prefer_layer, w_x0, w_x1, w_y0, w_y1, 80000, 1.25, 4.0,
                    self._out_path, self._max_path_len,
                )
                if plen <= 0:
                    plen = _CORE.astar_search(
                        nx, ny, sk, is_target, tx_g, ty_g,
                        self._blk0, self._blk1, self._via_blk, self._congestion,
                        prefer_layer, 1, nx - 2, 1, ny - 2, 350000, 1.40, 4.0,
                        self._out_path, self._max_path_len,
                    )
                if plen <= 0:
                    plen = _CORE.astar_search(
                        nx, ny, sk, is_target, tx_g, ty_g,
                        self._blk0, self._blk1, self._via_blk, self._zero_cong,
                        prefer_layer, 1, nx - 2, 1, ny - 2, 600000, 2.6, 4.0,
                        self._out_path, self._max_path_len,
                    )
                if plen > 0:
                    break

            if plen <= 0:
                del self.tracks[orig_t:]
                del self.vias[orig_v:]
                return False

            path: List[Tuple[int, int, int]] = []
            for pi in range(plen):
                cur = self._out_path[pi]
                net_cells.add(cur)
                is_target[cur] = 1
                l = cur // layer_stride
                rem = cur % layer_stride
                path.append((l, rem % nx, rem // nx))
            for c in j_cells:
                net_cells.add(c)
                is_target[c] = 1

            runs: List[Tuple[int, List[Tuple[int, int]]]] = []
            for l, gx, gy in path:
                if not runs or runs[-1][0] != l:
                    runs.append((l, [(gx, gy)]))
                else:
                    runs[-1][1].append((gx, gy))

            for r_idx, (lyr, pts) in enumerate(runs):
                if r_idx > 0:
                    vx, vy = self.to_world(pts[0][0], pts[0][1])
                    if not any(abs(v.x - vx) < 1e-4 and abs(v.y - vy) < 1e-4 for v in self.vias):
                        self.vias.append(ViaObj(net, vx, vy, size=DEFAULT_VIA_SIZE, drill=DEFAULT_VIA_DRILL))
                if len(pts) < 2:
                    continue
                simp = [pts[0]]
                for k in range(1, len(pts) - 1):
                    dx1, dy1 = pts[k][0] - simp[-1][0], pts[k][1] - simp[-1][1]
                    dx2, dy2 = pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1]
                    if dx1 * dy2 != dy1 * dx2:
                        simp.append(pts[k])
                simp.append(pts[-1])

                lname = "F.Cu" if lyr == 0 else "B.Cu"
                cand_segs = []
                simp_ok = True
                for k in range(len(simp) - 1):
                    x0, y0 = self.to_world(simp[k][0], simp[k][1])
                    x1, y1 = self.to_world(simp[k + 1][0], simp[k + 1][1])
                    if abs(x1 - x0) > 1e-5 or abs(y1 - y0) > 1e-5:
                        if not self._seg_is_clear_c(lyr, x0, y0, x1, y1, trace_w, 0.129, net_bufs):
                            simp_ok = False
                            break
                        cand_segs.append(TrackSeg(net, lname, x0, y0, x1, y1, trace_w))
                if simp_ok:
                    self.tracks.extend(cand_segs)
                else:
                    for k in range(len(pts) - 1):
                        x0, y0 = self.to_world(pts[k][0], pts[k][1])
                        x1, y1 = self.to_world(pts[k + 1][0], pts[k + 1][1])
                        if abs(x1 - x0) > 1e-5 or abs(y1 - y0) > 1e-5:
                            self.tracks.append(TrackSeg(net, lname, x0, y0, x1, y1, trace_w))

        return True

    def remove_net_copper(self, net: str, fixed_t: int, fixed_v: int) -> None:
        if fixed_t < len(self.tracks):
            self.tracks = self.tracks[:fixed_t] + [t for t in self.tracks[fixed_t:] if t.net != net]
        if fixed_v < len(self.vias):
            self.vias = self.vias[:fixed_v] + [v for v in self.vias[fixed_v:] if v.net != net]

    def find_blocking_nets(
        self,
        net: str,
        terminals: List[Tuple[float, float, str]],
        trace_w: float,
        clearance: float,
        fixed_t: int,
        fixed_v: int,
        prefer_layer: int = 0,
        seed_anchors: Optional[List[Tuple[float, float, str]]] = None,
    ) -> Tuple[Set[str], bool]:
        if not seed_anchors and len(terminals) < 2:
            return set(), False
        if seed_anchors and len(terminals) < 1:
            return set(), False

        soft_tracks = [t for t in self.tracks[fixed_t:] if t.net != net]
        soft_vias = [v for v in self.vias[fixed_v:] if v.net != net]
        hard_tracks = self.tracks[:fixed_t]
        hard_vias = self.vias[:fixed_v]
        orig_t = len(self.tracks)
        orig_v = len(self.vias)

        try:
            min_clr = max(0.132, clearance)
            hard_bufs = self._prepare_net_cbufs(net, tracks_override=hard_tracks, vias_override=hard_vias)
            self._build_blocked_map_c(net, trace_w, clearance, hard_bufs)

            nst = len(soft_tracks)
            st_x0 = (ctypes.c_double * max(1, nst))(*(t.x0 for t in soft_tracks)) if nst else (ctypes.c_double * 1)()
            st_y0 = (ctypes.c_double * max(1, nst))(*(t.y0 for t in soft_tracks)) if nst else (ctypes.c_double * 1)()
            st_x1 = (ctypes.c_double * max(1, nst))(*(t.x1 for t in soft_tracks)) if nst else (ctypes.c_double * 1)()
            st_y1 = (ctypes.c_double * max(1, nst))(*(t.y1 for t in soft_tracks)) if nst else (ctypes.c_double * 1)()
            st_w = (ctypes.c_double * max(1, nst))(*(t.width for t in soft_tracks)) if nst else (ctypes.c_double * 1)()
            st_lyr = (ctypes.c_uint8 * max(1, nst))(*(0 if t.layer == "F.Cu" else 1 for t in soft_tracks)) if nst else (ctypes.c_uint8 * 1)()

            nsv = len(soft_vias)
            sv_x = (ctypes.c_double * max(1, nsv))(*(v.x for v in soft_vias)) if nsv else (ctypes.c_double * 1)()
            sv_y = (ctypes.c_double * max(1, nsv))(*(v.y for v in soft_vias)) if nsv else (ctypes.c_double * 1)()
            sv_sz = (ctypes.c_double * max(1, nsv))(*(v.size for v in soft_vias)) if nsv else (ctypes.c_double * 1)()

            _CORE.rasterize_soft_tracks(
                self.nx, self.ny, self.step, trace_w, clearance, DEFAULT_VIA_SIZE,
                nst, st_x0, st_y0, st_x1, st_y1, st_w, st_lyr,
                nsv, sv_x, sv_y, sv_sz,
                self._soft0, self._soft1, self._soft_via,
            )

            nx, ny = self.nx, self.ny
            layer_stride = self._layer_stride
            blk = (self._blk0, self._blk1)

            anchor_nodes: List[Tuple[int, int, int, float, float, float, float, str]] = []
            all_esc_segs: List[TrackSeg] = []
            if seed_anchors:
                for ax, ay, alyr in seed_anchors:
                    esc = self._escape_terminal(
                        net, ax, ay, alyr, trace_w, min_clr, hard_bufs,
                        vias_list=hard_vias, tracks_list=hard_tracks,
                    )
                    if esc is not None:
                        lyr, gx, gy, wx, wy, esc_segs = esc
                        all_esc_segs.extend(esc_segs)
                        anchor_nodes.append((lyr, gx, gy, wx, wy, ax, ay, alyr))
                if not anchor_nodes:
                    return set(), False

            term_nodes: List[Tuple[int, int, int, float, float, float, float, str]] = []
            for tx, ty, lyr_name in terminals:
                esc = self._escape_terminal(
                    net, tx, ty, lyr_name, trace_w, min_clr, hard_bufs,
                    vias_list=hard_vias, tracks_list=hard_tracks,
                )
                if esc is None:
                    return set(), False
                lyr, gx, gy, wx, wy, esc_segs = esc
                all_esc_segs.extend(esc_segs)
                term_nodes.append((lyr, gx, gy, wx, wy, tx, ty, lyr_name))

            def _node_cells(node: Tuple[int, int, int, float, float, float, float, str]) -> List[int]:
                l, gx, gy, wx, wy, tx, ty, lyr_name = node
                cells = [l * layer_stride + gy * nx + gx]
                if "*.Cu" in lyr_name and math.hypot(wx - tx, wy - ty) < 0.08:
                    ol = 1 - l
                    if not blk[ol][gy * nx + gx]:
                        cells.append(ol * layer_stride + gy * nx + gx)
                return cells

            for nd in anchor_nodes:
                for k in _node_cells(nd):
                    blk[k // layer_stride][k % layer_stride] = 0
            for nd in term_nodes:
                for k in _node_cells(nd):
                    blk[k // layer_stride][k % layer_stride] = 0

            n_terms = len(term_nodes)
            route_order: List[int] = []
            if anchor_nodes:
                visited_pts = [(an[3], an[4]) for an in anchor_nodes]
                used = [False] * n_terms
                for _ in range(n_terms):
                    best_j, best_d = -1, 1e12
                    for j in range(n_terms):
                        if used[j]:
                            continue
                        txw, tyw = term_nodes[j][3], term_nodes[j][4]
                        d = min(math.hypot(vx - txw, vy - tyw) for vx, vy in visited_pts)
                        if d < best_d:
                            best_d = d
                            best_j = j
                    used[best_j] = True
                    route_order.append(best_j)
                    visited_pts.append((term_nodes[best_j][3], term_nodes[best_j][4]))
                net_cells: Set[int] = set()
                for an in anchor_nodes:
                    net_cells.update(_node_cells(an))
            else:
                visited = [False] * n_terms
                visited[0] = True
                for _ in range(n_terms - 1):
                    best_j, best_d = -1, 1e12
                    for i in range(n_terms):
                        if not visited[i]:
                            continue
                        for j in range(n_terms):
                            if visited[j]:
                                continue
                            d = math.hypot(term_nodes[i][3] - term_nodes[j][3], term_nodes[i][4] - term_nodes[j][4])
                            if d < best_d:
                                best_d = d
                                best_j = j
                    visited[best_j] = True
                    route_order.append(best_j)
                net_cells = set(_node_cells(term_nodes[0]))

            is_target = self._is_target
            ctypes.memset(is_target, 0, self._total_nodes)
            for tk in net_cells:
                is_target[tk] = 1

            cand_segs: List[TrackSeg] = list(all_esc_segs)
            cand_vias: List[Tuple[float, float]] = [(v.x, v.y) for v in self.vias[orig_v:]]

            for j in route_order:
                j_cells = _node_cells(term_nodes[j])
                if any(c in net_cells for c in j_cells):
                    for c in j_cells:
                        net_cells.add(c)
                        is_target[c] = 1
                    continue

                plen = 0
                for sk in j_cells:
                    rem_s = sk % layer_stride
                    sx, sy = rem_s % nx, rem_s // nx

                    tx_g, ty_g = sx, sy
                    best_td = 1e12
                    for tk in net_cells:
                        rem = tk % layer_stride
                        ux, uy = rem % nx, rem // nx
                        d = abs(ux - sx) + abs(uy - sy)
                        if d < best_td:
                            best_td = d
                            tx_g, ty_g = ux, uy

                    margin_cells = int(round(20.0 / self.step))
                    w_x0 = max(1, min(sx, tx_g) - margin_cells)
                    w_x1 = min(nx - 2, max(sx, tx_g) + margin_cells)
                    w_y0 = max(1, min(sy, ty_g) - margin_cells)
                    w_y1 = min(ny - 2, max(sy, ty_g) + margin_cells)

                    plen = _CORE.astar_soft_search(
                        nx, ny, sk, is_target, tx_g, ty_g,
                        self._blk0, self._blk1, self._via_blk,
                        self._soft0, self._soft1, self._soft_via,
                        self._congestion, prefer_layer, w_x0, w_x1, w_y0, w_y1,
                        300000, 1.25, 4.0, self._out_path, self._max_path_len,
                    )
                    if plen <= 0:
                        plen = _CORE.astar_soft_search(
                            nx, ny, sk, is_target, tx_g, ty_g,
                            self._blk0, self._blk1, self._via_blk,
                            self._soft0, self._soft1, self._soft_via,
                            self._congestion, prefer_layer, 1, nx - 2, 1, ny - 2,
                            1200000, 1.35, 4.0, self._out_path, self._max_path_len,
                        )
                    if plen <= 0:
                        plen = _CORE.astar_soft_search(
                            nx, ny, sk, is_target, tx_g, ty_g,
                            self._blk0, self._blk1, self._via_blk,
                            self._soft0, self._soft1, self._soft_via,
                            self._congestion, prefer_layer, 1, nx - 2, 1, ny - 2,
                            800000, 2.8, 4.0, self._out_path, self._max_path_len,
                        )
                    if plen > 0:
                        break

                if plen <= 0:
                    return set(), False

                path: List[Tuple[int, int, int]] = []
                for pi in range(plen):
                    cur = self._out_path[pi]
                    net_cells.add(cur)
                    is_target[cur] = 1
                    l = cur // layer_stride
                    rem = cur % layer_stride
                    path.append((l, rem % nx, rem // nx))
                for c in j_cells:
                    net_cells.add(c)
                    is_target[c] = 1

                runs: List[Tuple[int, List[Tuple[int, int]]]] = []
                for l, gx, gy in path:
                    if not runs or runs[-1][0] != l:
                        runs.append((l, [(gx, gy)]))
                    else:
                        runs[-1][1].append((gx, gy))

                for r_idx, (lyr, pts) in enumerate(runs):
                    if r_idx > 0:
                        vx, vy = self.to_world(pts[0][0], pts[0][1])
                        cand_vias.append((vx, vy))
                    if len(pts) < 2:
                        continue
                    simp = [pts[0]]
                    for k in range(1, len(pts) - 1):
                        dx1, dy1 = pts[k][0] - simp[-1][0], pts[k][1] - simp[-1][1]
                        dx2, dy2 = pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1]
                        if dx1 * dy2 != dy1 * dx2:
                            simp.append(pts[k])
                    simp.append(pts[-1])

                    lname = "F.Cu" if lyr == 0 else "B.Cu"
                    simp_segs = []
                    simp_ok = True
                    for k in range(len(simp) - 1):
                        x0, y0 = self.to_world(simp[k][0], simp[k][1])
                        x1, y1 = self.to_world(simp[k + 1][0], simp[k + 1][1])
                        if abs(x1 - x0) > 1e-5 or abs(y1 - y0) > 1e-5:
                            if not self._seg_is_clear_c(lyr, x0, y0, x1, y1, trace_w, 0.129, hard_bufs):
                                simp_ok = False
                                break
                            simp_segs.append(TrackSeg(net, lname, x0, y0, x1, y1, trace_w))
                    if simp_ok:
                        cand_segs.extend(simp_segs)
                    else:
                        for k in range(len(pts) - 1):
                            x0, y0 = self.to_world(pts[k][0], pts[k][1])
                            x1, y1 = self.to_world(pts[k + 1][0], pts[k + 1][1])
                            if abs(x1 - x0) > 1e-5 or abs(y1 - y0) > 1e-5:
                                cand_segs.append(TrackSeg(net, lname, x0, y0, x1, y1, trace_w))

            blockers: Set[str] = set()
            bump_pts: List[Tuple[float, float]] = []
            st_boxes = {
                "F.Cu": [(min(st.x0, st.x1), max(st.x0, st.x1), min(st.y0, st.y1), max(st.y0, st.y1), st)
                         for st in soft_tracks if st.layer == "F.Cu"],
                "B.Cu": [(min(st.x0, st.x1), max(st.x0, st.x1), min(st.y0, st.y1), max(st.y0, st.y1), st)
                         for st in soft_tracks if st.layer == "B.Cu"],
            }
            all_st_boxes = st_boxes["F.Cu"] + st_boxes["B.Cu"]

            for cs in cand_segs:
                cx0, cx1 = (cs.x0, cs.x1) if cs.x0 <= cs.x1 else (cs.x1, cs.x0)
                cy0, cy1 = (cs.y0, cs.y1) if cs.y0 <= cs.y1 else (cs.y1, cs.y0)
                base_thr = trace_w * 0.5 + clearance + 0.05
                for sx0, sx1, sy0, sy1, st in st_boxes.get(cs.layer, ()):
                    thr = base_thr + st.width * 0.5
                    if sx1 < cx0 - thr or sx0 > cx1 + thr or sy1 < cy0 - thr or sy0 > cy1 + thr:
                        continue
                    if seg_to_seg_dist(cs.x0, cs.y0, cs.x1, cs.y1, st.x0, st.y0, st.x1, st.y1) < thr:
                        blockers.add(st.net)
                        bump_pts.append(((cs.x0 + cs.x1) * 0.5, (cs.y0 + cs.y1) * 0.5))
                for sv in soft_vias:
                    thr = base_thr + sv.size * 0.5
                    if sv.x < cx0 - thr or sv.x > cx1 + thr or sv.y < cy0 - thr or sv.y > cy1 + thr:
                        continue
                    if point_to_seg_dist(sv.x, sv.y, cs.x0, cs.y0, cs.x1, cs.y1) < thr:
                        blockers.add(sv.net)
                        bump_pts.append((sv.x, sv.y))
            for vx, vy in cand_vias:
                vbase = DEFAULT_VIA_SIZE * 0.5 + clearance + 0.05
                for sx0, sx1, sy0, sy1, st in all_st_boxes:
                    thr = vbase + st.width * 0.5
                    if sx1 < vx - thr or sx0 > vx + thr or sy1 < vy - thr or sy0 > vy + thr:
                        continue
                    if point_to_seg_dist(vx, vy, st.x0, st.y0, st.x1, st.y1) < thr:
                        blockers.add(st.net)
                        bump_pts.append((vx, vy))
                for sv in soft_vias:
                    thr = vbase + sv.size * 0.5
                    if abs(sv.x - vx) < thr and abs(sv.y - vy) < thr and math.hypot(sv.x - vx, sv.y - vy) < thr:
                        blockers.add(sv.net)
                        bump_pts.append((vx, vy))

            # Deduplicate congestion bumps cleanly
            bumped = set()
            for bx, by in bump_pts:
                bk = (round(bx, 1), round(by, 1))
                if bk not in bumped:
                    bumped.add(bk)
                    self.bump_congestion(bx, by, radius_mm=0.9, amount=20)
            return blockers, True
        finally:
            del self.tracks[orig_t:]
            del self.vias[orig_v:]

