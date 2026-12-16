#!/usr/bin/env python3
"""OpenFerret-L1 Host Capture SDK & Real-Time Stereo/iToF Depth Fusion Engine.
Byte-exact binary framing synchronized with firmware/src/protocol.h.
Core protocol, triangulation math, fusion, PLY export, and --self-test run with Python stdlib only.
"""

from __future__ import annotations
import argparse
import dataclasses
import math
import os
import struct
import sys
import tempfile
import time
from typing import Iterable, List, Optional, Sequence, Tuple

FRAME_MAGIC = 0x4F46
PROTO_VERSION = 1
MAX_PAYLOAD_BYTES = 256
HEADER_STRUCT = struct.Struct("<HBBHH")
HEARTBEAT_STRUCT = struct.Struct("<BBBBI")
IMU_STRUCT = struct.Struct("<I6hh")
TOF_STRUCT = struct.Struct("<IHBB64H64B")
TELEM_STRUCT = struct.Struct("<IBBHhhHHBB")
CRC_STRUCT = struct.Struct("<H")

MSG_HEARTBEAT = 0x01
MSG_SET_LASER = 0x02
MSG_IMU_SAMPLE = 0x10
MSG_TOF_FRAME = 0x11
MSG_SAFETY_TELEM = 0x12
MSG_SCAN_EVENT = 0x13
MSG_ACK = 0x80


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else ((crc << 1) & 0xFFFF)
    return crc


def pack_frame(msg_type: int, seq: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD_BYTES:
        raise ValueError(f"Payload length {len(payload)} exceeds MAX_PAYLOAD_BYTES ({MAX_PAYLOAD_BYTES})")
    hdr = HEADER_STRUCT.pack(FRAME_MAGIC, PROTO_VERSION, msg_type & 0xFF, seq & 0xFFFF, len(payload))
    body = hdr + payload
    crc = crc16_ccitt(body)
    return body + CRC_STRUCT.pack(crc)


def unpack_frame(raw: bytes) -> Tuple[int, int, bytes]:
    min_len = HEADER_STRUCT.size + CRC_STRUCT.size
    if len(raw) < min_len:
        raise ValueError(f"Frame too short: {len(raw)} bytes")
    magic, ver, msg_type, seq, plen = HEADER_STRUCT.unpack_from(raw, 0)
    if magic != FRAME_MAGIC:
        raise ValueError(f"Bad frame magic: 0x{magic:04X}")
    if ver != PROTO_VERSION:
        raise ValueError(f"Unsupported protocol version: {ver}")
    if plen > MAX_PAYLOAD_BYTES or len(raw) != HEADER_STRUCT.size + plen + CRC_STRUCT.size:
        raise ValueError(f"Length mismatch: plen={plen}, total={len(raw)}")
    payload = raw[HEADER_STRUCT.size : HEADER_STRUCT.size + plen]
    rx_crc = CRC_STRUCT.unpack_from(raw, HEADER_STRUCT.size + plen)[0]
    calc_crc = crc16_ccitt(raw[: HEADER_STRUCT.size + plen])
    if rx_crc != calc_crc:
        raise ValueError(f"CRC mismatch: rx=0x{rx_crc:04X}, calc=0x{calc_crc:04X}")
    return msg_type, seq, payload


class StreamFrameParser:
    """Resynchronizing byte-stream decoder for USB CDC OpenFerret-L1 binary frames."""

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, chunk: bytes) -> List[Tuple[int, int, bytes]]:
        self._buf.extend(chunk)
        frames: List[Tuple[int, int, bytes]] = []
        magic_le = bytes((FRAME_MAGIC & 0xFF, (FRAME_MAGIC >> 8) & 0xFF))
        while True:
            idx = self._buf.find(magic_le)
            if idx < 0:
                # Keep trailing 0x46 byte if buffer ends with partial magic prefix
                self._buf = self._buf[-1:] if self._buf.endswith(magic_le[:1]) else bytearray()
                break
            if idx > 0:
                del self._buf[:idx]
            if len(self._buf) < HEADER_STRUCT.size:
                break
            _, ver, _, _, plen = HEADER_STRUCT.unpack_from(self._buf, 0)
            if ver != PROTO_VERSION or plen > MAX_PAYLOAD_BYTES:
                del self._buf[:1]
                continue
            total = HEADER_STRUCT.size + plen + CRC_STRUCT.size
            if len(self._buf) < total:
                break
            raw = bytes(self._buf[:total])
            try:
                frames.append(unpack_frame(raw))
                del self._buf[:total]
            except ValueError:
                del self._buf[:1]
        return frames


@dataclasses.dataclass
class SafetyTelemetry:
    t_ms: int
    interlock_state: int
    fault_mask: int
    min_tof_mm: int
    laser_temp_cdeg: int
    pcb_temp_cdeg: int
    laser_current_ma: int
    vbus_mv: int
    applied_pwm_pct: int
    scan_btn_pressed: int

    @classmethod
    def from_bytes(cls, b: bytes) -> "SafetyTelemetry":
        return cls(*TELEM_STRUCT.unpack(b))


def pack_heartbeat(enable_laser: bool, laser_pwm_pct: int, ir_led_pwm_pct: int,
                   clear_latch: bool = False, host_ts_ms: Optional[int] = None) -> bytes:
    ts = int(time.monotonic() * 1000) & 0xFFFFFFFF if host_ts_ms is None else (host_ts_ms & 0xFFFFFFFF)
    return HEARTBEAT_STRUCT.pack(
        1 if enable_laser else 0,
        max(0, min(100, int(laser_pwm_pct))),
        max(0, min(100, int(ir_led_pwm_pct))),
        0x01 if clear_latch else 0x00,
        ts,
    )


def triangulate_stereo_point(u_px: float, v_px: float, disparity_px: float,
                             baseline_mm: float = 104.0, focal_px: float = 700.0,
                             cx_px: float = 640.0, cy_px: float = 400.0) -> Tuple[float, float, float]:
    """Triangulates (X, Y, Z) in mm from 104 mm OV9281 stereo baseline: Z = f * B / d."""
    if disparity_px <= 0.0:
        raise ValueError(f"Disparity must be positive, got {disparity_px}")
    z_mm = (focal_px * baseline_mm) / disparity_px
    x_mm = ((u_px - cx_px) * z_mm) / focal_px
    y_mm = ((v_px - cy_px) * z_mm) / focal_px
    return x_mm, y_mm, z_mm


def stereo_depth_sigma_mm(z_mm: float, sigma_disp_px: float = 0.08,
                          baseline_mm: float = 104.0, focal_px: float = 700.0) -> float:
    return (z_mm * z_mm * sigma_disp_px) / (focal_px * baseline_mm)


def fuse_stereo_and_itof(z_stereo_mm: Optional[float], sigma_stereo_mm: float,
                         z_itof_mm: Optional[float], sigma_itof_mm: float) -> Tuple[float, float]:
    """Inverse-variance depth fusion of passive/DOE stereo (104 mm) & MS-A075V iToF."""
    if z_stereo_mm is None and z_itof_mm is None:
        raise ValueError("At least one valid depth source required")
    if z_stereo_mm is None:
        return float(z_itof_mm), sigma_itof_mm
    if z_itof_mm is None:
        return float(z_stereo_mm), sigma_stereo_mm
    w_s = 1.0 / (sigma_stereo_mm * sigma_stereo_mm)
    w_t = 1.0 / (sigma_itof_mm * sigma_itof_mm)
    w_sum = w_s + w_t
    return (w_s * z_stereo_mm + w_t * z_itof_mm) / w_sum, math.sqrt(1.0 / w_sum)


def export_ply(path: str, points_xyzrgb: Sequence[Tuple[float, float, float, int, int, int]]) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="ascii") as f:
        f.write("ply\n")
        f.write("format ascii 1.0\n")
        f.write(f"element vertex {len(points_xyzrgb)}\n")
        f.write("property float x\nproperty float y\nproperty float z\n")
        f.write("property uchar red\nproperty uchar green\nproperty uchar blue\n")
        f.write("end_header\n")
        for x, y, z, r, g, b in points_xyzrgb:
            f.write(f"{x:.3f} {y:.3f} {z:.3f} {int(r) & 255} {int(g) & 255} {int(b) & 255}\n")


def run_self_test() -> int:
    # 1. Standard CRC-16/CCITT-FALSE check vector
    assert crc16_ccitt(b"123456789") == 0x29B1, "CRC-16 vector mismatch"

    # 2. Pack / unpack / stream parse across all packet types including random garbage prefix
    hb_pl = pack_heartbeat(True, 85, 50, clear_latch=False, host_ts_ms=98765)
    f_hb = pack_frame(MSG_HEARTBEAT, 11, hb_pl)
    assert unpack_frame(f_hb) == (MSG_HEARTBEAT, 11, hb_pl)

    telem_raw = TELEM_STRUCT.pack(10200, 1, 0, 310, 3250, 3400, 182, 5040, 85, 0)
    f_telem = pack_frame(MSG_SAFETY_TELEM, 12, telem_raw)
    tof_raw = TOF_STRUCT.pack(50000, 295, 64, 0, *([295] * 64), *([5] * 64))
    f_tof = pack_frame(MSG_TOF_FRAME, 13, tof_raw)
    imu_raw = IMU_STRUCT.pack(50100, 10, -20, 4096, 1, -2, 3, 2850)
    f_imu = pack_frame(MSG_IMU_SAMPLE, 14, imu_raw)

    parser = StreamFrameParser()
    wire = b"\xFF\x00\x46\x12" + f_hb + b"\x99" + f_telem + f_tof[:25] + f_tof[25:] + f_imu
    parsed = parser.feed(wire)
    assert len(parsed) == 4, f"Expected 4 frames parsed, got {len(parsed)}"
    st = SafetyTelemetry.from_bytes(parsed[1][2])
    assert st.interlock_state == 1 and st.min_tof_mm == 310 and st.laser_current_ma == 182

    # 3. Corrupted CRC check
    corrupt = bytearray(f_hb)
    corrupt[-1] ^= 0x55
    try:
        unpack_frame(bytes(corrupt))
        raise AssertionError("Corrupted frame unexpectedly passed")
    except ValueError:
        pass

    # 4. Stereo Z = f * B / d triangulation + inverse-variance iToF fusion
    # B=104mm, f=700px, true Z=300mm -> d = 700*104/300 = 242.6667 px
    disp = (700.0 * 104.0) / 300.0
    x, y, z = triangulate_stereo_point(640.0 + 35.0, 400.0 - 20.0, disp)
    assert abs(z - 300.0) < 1e-6 and abs(x - 15.0) < 1e-4 and abs(y - (-20.0 * 300.0 / 700.0)) < 1e-4
    sig_s = stereo_depth_sigma_mm(300.0)  # ~0.099 mm at 300 mm!
    z_fused, sig_fused = fuse_stereo_and_itof(z + 0.08, sig_s, 300.6, 2.5)
    assert sig_fused < sig_s and abs(z_fused - 300.08) < 0.02

    # 5. PLY export verification
    pts: List[Tuple[float, float, float, int, int, int]] = []
    for k in range(8):
        px, py, pz = triangulate_stereo_point(600.0 + k * 10.0, 400.0, disp)
        pts.append((px, py, pz, 40 + k * 20, 180, 220))
    with tempfile.TemporaryDirectory() as td:
        ply_path = os.path.join(td, "test_cloud.ply")
        export_ply(ply_path, pts)
        lines = open(ply_path, encoding="ascii").read().strip().splitlines()
        assert lines[0] == "ply" and "element vertex 8" in lines
        assert len(lines) == 10 + 8

    print(
        f"[PASS] OpenFerret-L1 Host SDK self-test: CRC=0x{crc16_ccitt(b'123456789'):04X}, "
        f"4/4 binary frames, Z_stereo={z:.2f}mm (sigma={sig_s:.3f}mm -> fused sigma={sig_fused:.3f}mm), "
        f"PLY export OK."
    )
    return 0


def run_live_capture(port: str, baud: int, out_ply: str, laser_pwm: int, ir_pwm: int, seconds: float) -> int:
    try:
        import serial  # type: ignore
    except ImportError:
        print("pyserial not installed; install firmware/host_sdk/requirements.txt for live serial capture.", file=sys.stderr)
        return 2

    parser = StreamFrameParser()
    seq = 0
    cloud: List[Tuple[float, float, float, int, int, int]] = []
    t_end = time.monotonic() + seconds
    with serial.Serial(port, baud, timeout=0.05) as ser:
        while time.monotonic() < t_end:
            hb = pack_frame(MSG_HEARTBEAT, seq, pack_heartbeat(True, laser_pwm, ir_pwm))
            seq = (seq + 1) & 0xFFFF
            ser.write(hb)
            data = ser.read(512)
            for mtype, _, pl in parser.feed(data):
                if mtype == MSG_TOF_FRAME and len(pl) == TOF_STRUCT.size:
                    vals = TOF_STRUCT.unpack(pl)
                    for idx in range(64):
                        r, c = divmod(idx, 8)
                        d_mm = vals[4 + idx]
                        st = vals[68 + idx]
                        if st in (5, 9) and d_mm > 120:
                            cloud.append(((c - 3.5) * 20.0, (3.5 - r) * 20.0, float(d_mm), 64, 210, 140))
    export_ply(out_ply, cloud)
    print(f"Saved {len(cloud)} fused preview points to {out_ply}")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="OpenFerret-L1 Host Capture SDK")
    ap.add_argument("--self-test", action="store_true", help="Run offline stdlib protocol, math & PLY verification")
    ap.add_argument("--port", default="/dev/ttyACM0", help="RP2040 USB CDC serial port")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--out", default="scan_preview.ply")
    ap.add_argument("--laser-pwm", type=int, default=80)
    ap.add_argument("--ir-pwm", type=int, default=40)
    ap.add_argument("--seconds", type=float, default=5.0)
    args = ap.parse_args()
    if args.self_test:
        return run_self_test()
    return run_live_capture(args.port, args.baud, args.out, args.laser_pwm, args.ir_pwm, args.seconds)


if __name__ == "__main__":
    sys.exit(main())
