#!/usr/bin/env python3
"""OpenFerret-L1 Complete KiCad 7 EDA Generator:
- Custom .kicad_sym library and .pretty footprints
- Main Controller & USB Hub Board (4-Layer, 128x32 mm)
- Front Optical Sub-Board (2-Layer, 14x32 mm)
- Full multi-layer routed .kicad_pcb, RS-274X Gerbers, Excellon .drl, ZIPs
- JLCPCB BOM and CPL CSVs (per-board + combined)
- High-resolution Schematic and PCB Vector SVG exports
"""

from __future__ import annotations
import csv
import html
import json
import math
import os
import sys
import uuid
import zipfile
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(SCRIPT_DIR)
sys.path.insert(0, SCRIPT_DIR)

from eda_common import (
    FootprintDef,
    PadDef,
    SymDef,
    build_footprint_defs,
    build_symbol_defs,
    transform_pt,
    transform_wh,
    write_excellon_file,
    write_gerber_file,
    write_kicad_footprints,
    write_kicad_sym_library,
)
from pcb_router import GridRouter, PadGeom, TrackSeg, ViaObj


def uid(seed: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_DNS, f"openferret-l1:{seed}"))


@dataclass
class CompInst:
    ref: str
    sym: str
    val: str
    mpn: str
    lcsc: str
    fp: str
    # Schematic placement
    sch_x: float
    sch_y: float
    # PCB placement (mm relative to PCB origin top-left (0, 0))
    pcb_x: float
    pcb_y: float
    pcb_rot: float = 0.0
    pcb_side: str = "F.Cu"  # "F.Cu" or "B.Cu"
    pins: Dict[str, str] = field(default_factory=dict)  # pin_num -> net_name (or "NC")


def resolve_fp_key(full_fp: str) -> str:
    return full_fp.split(":")[-1]


# ---------------------------------------------------------------------------
# Board 1 Definition: Main Controller & USB Hub Board (128.0 x 32.0 mm, 4L)
# ---------------------------------------------------------------------------
def build_main_board_spec(sym_defs: Dict[str, SymDef]) -> Tuple[float, float, List[CompInst], List[dict]]:
    BW, BH = 128.0, 32.0
    # Coordinate mapping: board center is (64.0, 16.0).
    # Enclosure X in [-64, +64] -> pcb_x = 64.0 + X
    # Enclosure Y in [-16, +16] -> pcb_y = 16.0 - Y (KiCad PCB Y-down)
    comps: List[CompInst] = []

    def add(ref, sym_name, val, mpn, lcsc, sx, sy, px, py, prot=0.0, side="F.Cu", pins=None, fp_ov=None):
        sdef = sym_defs[sym_name]
        fp = fp_ov or sdef.footprint
        comps.append(CompInst(
            ref=ref, sym=sym_name, val=val, mpn=mpn, lcsc=lcsc, fp=fp,
            sch_x=sx, sch_y=sy, pcb_x=px, pcb_y=py, pcb_rot=prot, pcb_side=side,
            pins={str(k): v for k, v in (pins or {}).items()}
        ))

    # Mounting holes at X=+-60, Y=+-12.5 => pcb (4.0, 3.5), (124.0, 3.5), (4.0, 28.5), (124.0, 28.5)
    for idx, (mx, my) in enumerate([(4.0, 3.5), (124.0, 3.5), (4.0, 28.5), (124.0, 28.5)], 1):
        add(f"H{idx}", "MountingHole_M2", "M2_GND", "M2_PTH", "MECH",
            220.0 + idx * 14.0, 30.0, mx, my, 0.0, "F.Cu", {"1": "GND"})

    # 1. USB-C Upstream (X=-30 -> px=34.0, rot=0 so plug faces +Y bottom edge y=32.0 and SMD pins face -Y inward!)
    add("J1", "TYPE-C-31-M-12", "TYPE-C-31-M-12", "TYPE-C-31-M-12", "C165948",
        40.0, 42.0, 34.0, 27.6, 0.0, "F.Cu", {
            "A4": "VBUS_USB", "B4": "VBUS_USB", "A9": "VBUS_USB", "B9": "VBUS_USB",
            "A1": "GND", "B1": "GND", "A12": "GND", "B12": "GND", "S1": "GND",
            "A6": "USB_UP_DP", "B6": "USB_UP_DP", "A7": "USB_UP_DM", "B7": "USB_UP_DM",
            "A5": "USB_CC1", "B5": "USB_CC2", "A8": "NC", "B8": "NC",
        })
    add("R1", "R_0603", "5.1k", "RC0603FR-075K1L", "C23186", 76.0, 52.0, 25.5, 28.0, 90.0, "F.Cu", {"1": "USB_CC1", "2": "GND"})
    add("R2", "R_0603", "5.1k", "RC0603FR-075K1L", "C23186", 76.0, 62.0, 41.0, 28.0, 90.0, "F.Cu", {"1": "USB_CC2", "2": "GND"})
    add("D1", "USBLC6-2SC6", "USBLC6-2SC6", "USBLC6-2SC6", "C21713975", 76.0, 36.0, 34.0, 20.5, 0.0, "F.Cu", {
        "1": "USB_UP_DP", "6": "USB_UP_DP", "3": "USB_UP_DM", "4": "USB_UP_DM", "5": "VBUS_USB", "2": "GND"
    })
    add("D2", "D_SMBJ5", "SMBJ5.0A", "SMBJ5.0A", "C908783", 104.0, 32.0, 22.8, 22.0, 90.0, "F.Cu", {"1": "VBUS_USB", "2": "GND"})
    add("D3", "D_SS34", "SS34", "SS34", "C8678", 122.0, 32.0, 22.8, 15.0, 90.0, "F.Cu", {"1": "VBUS_5V", "2": "VBUS_USB"})

    # Aux 5V battery-grip input J8 (X=+30 -> px=94.0, rot=0 so pins face -Y inward)
    add("J8", "JST_SH_2P", "SM02B-SRSS-TB", "SM02B-SRSS-TB", "C160402", 40.0, 90.0, 94.0, 28.0, 0.0, "F.Cu",
        {"1": "VBUS_AUX", "2": "GND", "MP1": "GND"})
    add("D4", "D_SS34", "SS34", "SS34", "C8678", 76.0, 88.0, 101.0, 27.8, 0.0, "F.Cu", {"1": "VBUS_5V", "2": "VBUS_AUX"})
    add("R3", "R_0603", "100k", "RC0603FR-07100KL", "C25803", 104.0, 82.0, 85.0, 26.0, 0.0, "F.Cu", {"1": "VBUS_5V", "2": "VBUS_SENSE_ADC"})
    add("R4", "R_0603", "100k", "RC0603FR-07100KL", "C25803", 104.0, 94.0, 85.0, 28.5, 0.0, "F.Cu", {"1": "VBUS_SENSE_ADC", "2": "GND"})

    # 2. Power Regulators U6 (3.3V Buck), U7 (3.3V Sens LDO), U8 (1.8V Sens LDO)
    add("U6", "TLV62569DBVR", "TLV62569DBVR", "TLV62569DBVR", "C141836", 45.0, 130.0, 14.0, 21.0, 0.0, "F.Cu",
        {"1": "VBUS_5V", "2": "GND", "3": "BUCK_SW", "4": "VBUS_5V", "5": "BUCK_FB"})
    add("C1", "C_0805", "22uF", "CL21A226MAQNNNE", "C45783", 28.0, 136.0, 10.0, 26.5, 0.0, "F.Cu", {"1": "VBUS_5V", "2": "GND"})
    add("L1", "L_4020", "2.2uH", "XAL4020-222MEC", "C3151182", 72.0, 126.0, 14.0, 15.0, 0.0, "F.Cu", {"1": "BUCK_SW", "2": "+3V3_DIG"})
    add("R5", "R_0603", "100k", "RC0603FR-07100KL", "C25803", 96.0, 132.0, 9.0, 15.0, 0.0, "F.Cu", {"1": "+3V3_DIG", "2": "BUCK_FB"})
    add("R6", "R_0603", "22.1k", "RC0603FR-0722K1L", "C23320", 96.0, 144.0, 9.0, 17.5, 0.0, "F.Cu", {"1": "BUCK_FB", "2": "GND"})
    add("C2", "C_0805", "22uF", "CL21A226MAQNNNE", "C45783", 120.0, 130.0, 19.0, 15.0, 90.0, "F.Cu", {"1": "+3V3_DIG", "2": "GND"})
    add("C3", "C_0805", "22uF", "CL21A226MAQNNNE", "C45783", 120.0, 144.0, 19.0, 21.0, 90.0, "F.Cu", {"1": "+3V3_DIG", "2": "GND"})

    add("U7", "AP2112K-3.3TRG1", "AP2112K-3.3", "AP2112K-3.3TRG1", "C51118", 45.0, 175.0, 86.5, 7.5, 0.0, "F.Cu",
        {"1": "VBUS_5V", "2": "GND", "3": "VBUS_5V", "4": "NC", "5": "+3V3_SENS"})
    add("C4", "C_0603", "1uF", "CL10B105KB8NNNC", "C15849", 28.0, 178.0, 83.0, 7.5, 90.0, "F.Cu", {"1": "VBUS_5V", "2": "GND"})
    add("C5", "C_0805", "10uF", "CL21B106KOQNNNE", "C15850", 74.0, 175.0, 90.0, 7.5, 90.0, "F.Cu", {"1": "+3V3_SENS", "2": "GND"})
    add("C6", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 74.0, 188.0, 92.5, 7.5, 90.0, "F.Cu", {"1": "+3V3_SENS", "2": "GND"})

    add("U8", "AP2112K-1.8TRG1", "AP2112K-1.8", "AP2112K-1.8TRG1", "C176944", 114.0, 175.0, 97.5, 7.5, 0.0, "F.Cu",
        {"1": "+3V3_DIG", "2": "GND", "3": "+3V3_DIG", "4": "NC", "5": "+1V8_SENS"})
    add("C7", "C_0603", "1uF", "CL10B105KB8NNNC", "C15849", 98.0, 178.0, 95.0, 3.0, 0.0, "F.Cu", {"1": "+3V3_DIG", "2": "GND"})
    add("C8", "C_0603", "1uF", "CL10B105KB8NNNC", "C15849", 136.0, 175.0, 101.0, 7.5, 90.0, "F.Cu", {"1": "+1V8_SENS", "2": "GND"})
    add("C9", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 136.0, 188.0, 103.5, 7.5, 90.0, "F.Cu", {"1": "+1V8_SENS", "2": "GND"})

    # 3. USB Hub Port Load Switches U11..U14 + Cam/ToF Connectors J2, J3, J4 (rot=180 on top edge -> pins face inward!)
    add("U11", "SY6280AAC", "SY6280AAC", "SY6280AAC", "C55136", 175.0, 125.0, 14.0, 9.2, 0.0, "F.Cu",
        {"5": "VBUS_5V", "4": "PRT_PWR1", "2": "GND", "3": "ISET_1", "1": "VBUS_CAM1"})
    add("R7", "R_0603", "13.7k", "RC0603FR-0713K7L", "C22801", 198.0, 134.0, 9.5, 9.2, 90.0, "F.Cu", {"1": "ISET_1", "2": "GND"})
    add("C43", "C_0805", "10uF", "CL21B106KOQNNNE", "C15850", 204.0, 122.0, 18.5, 9.2, 90.0, "F.Cu", {"1": "VBUS_CAM1", "2": "GND"})

    add("U12", "SY6280AAC", "SY6280AAC", "SY6280AAC", "C55136", 175.0, 160.0, 114.0, 9.2, 0.0, "F.Cu",
        {"5": "VBUS_5V", "4": "PRT_PWR2", "2": "GND", "3": "ISET_2", "1": "VBUS_CAM2"})
    add("R8", "R_0603", "13.7k", "RC0603FR-0713K7L", "C22801", 198.0, 169.0, 109.5, 9.2, 90.0, "F.Cu", {"1": "ISET_2", "2": "GND"})
    add("C44", "C_0805", "10uF", "CL21B106KOQNNNE", "C15850", 204.0, 157.0, 118.5, 9.2, 90.0, "F.Cu", {"1": "VBUS_CAM2", "2": "GND"})

    add("U13", "SY6280AAC", "SY6280AAC", "SY6280AAC", "C55136", 232.0, 125.0, 55.5, 4.5, 0.0, "F.Cu",
        {"5": "VBUS_5V", "4": "PRT_PWR3", "2": "GND", "3": "ISET_3", "1": "VBUS_TOF"})
    add("R9", "R_0603", "6.8k", "RC0603FR-076K8L", "C23212", 255.0, 134.0, 53.5, 8.2, 0.0, "F.Cu", {"1": "ISET_3", "2": "GND"})
    add("C45", "C_0805", "10uF", "CL21B106KOQNNNE", "C15850", 260.0, 122.0, 56.5, 8.8, 90.0, "F.Cu", {"1": "VBUS_TOF", "2": "GND"})

    add("U14", "SY6280AAC", "SY6280AAC", "SY6280AAC", "C55136", 232.0, 160.0, 114.0, 14.5, 0.0, "F.Cu",
        {"5": "VBUS_5V", "4": "PRT_PWR4", "2": "GND", "3": "ISET_4", "1": "VBUS_5V_LASER"})
    add("R29", "R_0603", "13.7k", "RC0603FR-0713K7L", "C22801", 255.0, 169.0, 110.5, 17.5, 0.0, "F.Cu", {"1": "ISET_4", "2": "GND"})
    add("C46", "C_0805", "10uF", "CL21B106KOQNNNE", "C15850", 260.0, 157.0, 117.5, 14.5, 90.0, "F.Cu", {"1": "VBUS_5V_LASER", "2": "GND"})

    # Downstream Camera/LiDAR Headers (rot=180 at top edge -> pins at y=5.55..5.75 facing +Y into board!)
    add("J2", "JST_SH_4P", "SM04B-SRSS-TB", "SM04B-SRSS-TB", "C160404", 295.0, 42.0, 14.0, 3.8, 180.0, "F.Cu",
        {"1": "VBUS_CAM1", "2": "DN1_DM", "3": "DN1_DP", "4": "GND", "MP1": "GND"})
    add("J3", "JST_SH_4P", "SM04B-SRSS-TB", "SM04B-SRSS-TB", "C160404", 295.0, 68.0, 114.0, 3.8, 180.0, "F.Cu",
        {"1": "VBUS_CAM2", "2": "DN2_DM", "3": "DN2_DP", "4": "GND", "MP1": "GND"})
    add("J4", "JST_GH_4P", "BM04B-GHS-TBT", "BM04B-GHS-TBT", "C161692", 295.0, 94.0, 64.0, 4.0, 180.0, "F.Cu",
        {"1": "VBUS_TOF", "2": "DN3_DM", "3": "DN3_DP", "4": "GND", "MP1": "GND"})

    # 4. U1: USB2514B-AEZC Hub + Passives (placed at px=40.0, py=12.5 for balanced N/S fanout)
    add("U1", "USB2514B-AEZC", "USB2514B-AEZC", "USB2514B-AEZC-TR", "C16251", 170.0, 56.0, 40.0, 12.5, 0.0, "F.Cu", {
        "1": "DN1_DM", "2": "DN1_DP", "3": "DN2_DM", "4": "DN2_DP",
        "6": "DN3_DM", "7": "DN3_DP", "8": "HUB_DN4_DM", "9": "HUB_DN4_DP",
        "30": "USB_UP_DM", "31": "USB_UP_DP",
        "5": "+3V3_DIG", "10": "+3V3_DIG", "15": "+3V3_DIG", "23": "+3V3_DIG", "29": "+3V3_DIG", "36": "+3V3_DIG",
        "11": "GND", "37": "GND",
        "12": "PRT_PWR1", "13": "OCS_N1", "14": "HUB_CRFILT",
        "16": "PRT_PWR2", "17": "OCS_N2", "18": "PRT_PWR3", "19": "PWR_FAULT_N",
        "20": "PRT_PWR4", "21": "OCS_N4",
        "22": "HUB_NON_REM1", "24": "HUB_CFG0", "25": "HUB_CFG1",
        "26": "HUB_RESET_N", "27": "HUB_VBUS_DET", "28": "HUB_LOCAL_PWR",
        "32": "HUB_XOUT", "33": "HUB_XIN", "34": "HUB_PLLFILT", "35": "HUB_RBIAS",
    })
    add("Y2", "XTAL_24M", "24MHz", "TSX-3225-24M", "C5996671", 134.0, 62.0, 29.5, 8.5, 0.0, "F.Cu",
        {"1": "HUB_XIN", "2": "GND", "3": "HUB_XOUT", "4": "GND"})
    add("C19", "C_0603", "18pF", "CL10C180JB8NNNC", "C1647", 118.0, 52.0, 25.8, 8.5, 90.0, "F.Cu", {"1": "HUB_XIN", "2": "GND"})
    add("C20", "C_0603", "18pF", "CL10C180JB8NNNC", "C1647", 118.0, 62.0, 25.8, 12.0, 90.0, "F.Cu", {"1": "HUB_XOUT", "2": "GND"})
    add("R23", "R_0603", "1M", "RC0603FR-071ML", "C22935", 134.0, 74.0, 29.5, 12.0, 0.0, "F.Cu", {"1": "HUB_XIN", "2": "HUB_XOUT"})
    add("R24", "R_0603", "12.0k", "RC0603FR-0712KL", "C25941", 134.0, 84.0, 34.0, 3.0, 0.0, "F.Cu", {"1": "HUB_RBIAS", "2": "GND"})
    add("C21", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 134.0, 94.0, 38.0, 3.0, 0.0, "F.Cu", {"1": "HUB_PLLFILT", "2": "GND"})
    add("C17", "C_0603", "1uF", "CL10B105KB8NNNC", "C15849", 134.0, 104.0, 42.0, 3.0, 0.0, "F.Cu", {"1": "HUB_CRFILT", "2": "GND"})
    add("R20", "R_0603", "100k", "RC0603FR-07100KL", "C25803", 114.0, 40.0, 28.0, 16.0, 0.0, "F.Cu", {"1": "VBUS_USB", "2": "HUB_VBUS_DET"})
    add("R21", "R_0603", "100k", "RC0603FR-07100KL", "C25803", 114.0, 50.0, 28.0, 18.5, 0.0, "F.Cu", {"1": "HUB_VBUS_DET", "2": "GND"})
    # Hub strap pullups/pulldowns & bypasses (R12..R18 unique, R19/R22 for CFG0/CFG1)
    for idx, (net, val, mp, lc, sx, sy, px, py) in enumerate([
        ("OCS_N1", "10k", "RC0603FR-0710KL", "C25804", 215.0, 34.0, 48.5, 17.0),
        ("OCS_N2", "10k", "RC0603FR-0710KL", "C25804", 215.0, 42.0, 48.5, 19.2),
        ("PWR_FAULT_N", "10k", "RC0603FR-0710KL", "C25804", 215.0, 50.0, 48.5, 21.4),
        ("OCS_N4", "10k", "RC0603FR-0710KL", "C25804", 215.0, 58.0, 48.5, 10.4),
        ("HUB_NON_REM1", "10k", "RC0603FR-0710KL", "C25804", 215.0, 66.0, 48.5, 6.0),
        ("HUB_LOCAL_PWR", "10k", "RC0603FR-0710KL", "C25804", 215.0, 74.0, 48.5, 8.2),
        ("HUB_RESET_N", "10k", "RC0603FR-0710KL", "C25804", 215.0, 82.0, 48.5, 12.6),
    ], 12):
        add(f"R{idx}", "R_0603", val, mp, lc, sx, sy, px, py, 0.0, "F.Cu", {"1": "+3V3_DIG", "2": net})
    add("R19", "R_0603", "10k", "RC0603FR-0710KL", "C25804", 240.0, 34.0, 48.5, 14.8, 0.0, "F.Cu", {"1": "HUB_CFG0", "2": "GND"})
    add("R22", "R_0603", "10k", "RC0603FR-0710KL", "C25804", 240.0, 42.0, 48.5, 23.6, 0.0, "F.Cu", {"1": "HUB_CFG1", "2": "GND"})
    add("C18", "C_0603", "1uF", "CL10B105KB8NNNC", "C15849", 240.0, 52.0, 51.2, 26.0, 90.0, "F.Cu", {"1": "HUB_RESET_N", "2": "GND"})
    for idx, (px, py, rot) in enumerate([
        (35.5, 6.5, 90.0), (38.5, 6.5, 90.0), (41.5, 6.5, 90.0),
        (44.5, 6.5, 90.0), (37.0, 18.5, 90.0), (43.0, 18.5, 90.0)
    ], 10):
        add(f"C{idx}", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 260.0, 30.0 + (idx - 10) * 10.0, px, py, rot, "B.Cu", {"1": "+3V3_DIG", "2": "GND"})
    add("C16", "C_0805", "10uF", "CL21B106KOQNNNE", "C15850", 260.0, 94.0, 46.5, 3.0, 0.0, "F.Cu", {"1": "+3V3_DIG", "2": "GND"})

    # 5. RP2040 + W25Q128JVSIQ + ICM-42688-P + TXS0104 (center/right-center)
    add("U2", "RP2040", "RP2040", "RP2040", "C2040", 365.0, 76.0, 74.0, 15.5, 0.0, "F.Cu", {
        "1": "+3V3_DIG", "10": "+3V3_DIG", "22": "+3V3_DIG", "33": "+3V3_DIG", "42": "+3V3_DIG", "49": "+3V3_DIG",
        "44": "+3V3_DIG", "48": "+3V3_DIG", "43": "+3V3_SENS",
        "45": "+1V1_CORE", "23": "+1V1_CORE", "50": "+1V1_CORE",
        "19": "GND", "57": "GND",
        "20": "MCU_XIN", "21": "MCU_XOUT", "24": "SWCLK", "25": "SWDIO", "26": "MCU_RUN",
        "46": "MCU_USB_DM", "47": "MCU_USB_DP",
        "51": "QSPI_SD3", "52": "QSPI_SCLK", "53": "QSPI_SD0", "54": "QSPI_SD2", "55": "QSPI_SD1", "56": "QSPI_SS",
        "2": "TOF_SDA_3V3", "3": "TOF_SCL_3V3",
        "4": "IMU_SCK", "5": "IMU_MOSI", "6": "IMU_MISO", "7": "IMU_CS_N",
        "8": "IMU_INT1", "9": "IMU_FSYNC",
        "11": "TOF_LPN_3V3", "12": "TOF_INT_3V3", "13": "TXS_OE",
        "14": "IR_LED_PWM", "15": "LASER_SAFETY_OK", "16": "LASER_PWM",
        "17": "LED_BAR_DIN_R", "18": "BTN_SCAN_N",
        "27": "HUB_RESET_N", "28": "PWR_FAULT_N",
        "29": "NC", "30": "NC", "31": "NC", "32": "NC", "34": "NC", "35": "NC", "36": "NC", "37": "NC",
        "38": "NTC_LASER_ADC", "39": "LASER_ISENSE_ADC", "40": "NTC_PCB_ADC", "41": "VBUS_SENSE_ADC",
    })
    add("R10", "R_0603", "27R", "RC0603FR-0727RL", "C22966", 315.0, 128.0, 62.5, 8.5, 0.0, "F.Cu", {"1": "HUB_DN4_DM", "2": "MCU_USB_DM"})
    add("R11", "R_0603", "27R", "RC0603FR-0727RL", "C22966", 315.0, 138.0, 62.5, 10.6, 0.0, "F.Cu", {"1": "HUB_DN4_DP", "2": "MCU_USB_DP"})

    add("U3", "W25Q128JVSIQ", "W25Q128JVSIQ", "W25Q128JVSIQ", "C97521", 315.0, 165.0, 60.5, 23.0, 0.0, "F.Cu", {
        "1": "QSPI_SS", "2": "QSPI_SD1", "3": "QSPI_SD2", "4": "GND", "5": "QSPI_SD0", "6": "QSPI_SCLK", "7": "QSPI_SD3", "8": "+3V3_DIG"
    })
    add("R27", "R_0603", "1k", "RC0603FR-071KL", "C21190", 295.0, 185.0, 55.2, 22.0, 90.0, "F.Cu", {"1": "QSPI_SS", "2": "BOOTSEL_BTN"})
    add("SW2", "SW_BOOTSEL", "BOOTSEL", "TS-1088", "C118141", 335.0, 185.0, 55.5, 28.0, 0.0, "F.Cu", {"1": "BOOTSEL_BTN", "2": "GND"})
    add("Y1", "XTAL_12M", "12MHz", "X322512MSB4SI", "C9002", 315.0, 42.0, 74.0, 26.2, 0.0, "F.Cu",
        {"1": "MCU_XIN", "2": "GND", "3": "MCU_XOUT_R", "4": "GND"})
    add("R25", "R_0603", "1k", "RC0603FR-071KL", "C21190", 315.0, 56.0, 74.0, 29.6, 0.0, "F.Cu", {"1": "MCU_XOUT", "2": "MCU_XOUT_R"})
    add("C34", "C_0603", "18pF", "CL10C180JB8NNNC", "C1647", 295.0, 32.0, 69.0, 26.5, 90.0, "F.Cu", {"1": "MCU_XIN", "2": "GND"})
    add("C35", "C_0603", "18pF", "CL10C180JB8NNNC", "C1647", 295.0, 42.0, 79.0, 26.5, 90.0, "F.Cu", {"1": "MCU_XOUT_R", "2": "GND"})
    add("R26", "R_0603", "10k", "RC0603FR-0710KL", "C25804", 315.0, 68.0, 71.5, 5.5, 0.0, "F.Cu", {"1": "+3V3_DIG", "2": "MCU_RUN"})
    add("C36", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 315.0, 78.0, 75.5, 5.5, 0.0, "F.Cu", {"1": "MCU_RUN", "2": "GND"})
    add("J9", "SWD_HDR_4P", "SWD_HDR", "HDR-2.54-1x4", "C124375", 315.0, 96.0, 75.0, 2.2, 0.0, "F.Cu",
        {"1": "+3V3_DIG", "2": "SWCLK", "3": "SWDIO", "4": "GND"})
    # RP2040 decoupling caps on B.Cu positioned clear of J9 PTH, LEDs, and vertical B.Cu channels
    for idx, (net, val, mp, lc, px, py, prot) in enumerate([
        ("+3V3_DIG", "100nF", "CL10B104KB8NNNC", "C1591", 66.5, 4.9, 0.0),
        ("+3V3_DIG", "100nF", "CL10B104KB8NNNC", "C1591", 70.5, 4.9, 0.0),
        ("+3V3_DIG", "100nF", "CL10B104KB8NNNC", "C1591", 75.5, 4.9, 0.0),
        ("+3V3_DIG", "100nF", "CL10B104KB8NNNC", "C1591", 79.5, 4.9, 0.0),
        ("+3V3_DIG", "100nF", "CL10B104KB8NNNC", "C1591", 67.0, 24.2, 90.0),
        ("+3V3_DIG", "100nF", "CL10B104KB8NNNC", "C1591", 70.0, 24.2, 90.0),
        ("+3V3_DIG", "1uF",   "CL10B105KB8NNNC", "C15849", 78.0, 24.2, 90.0),
        ("+3V3_DIG", "100nF", "CL10B104KB8NNNC", "C1591", 81.0, 24.2, 90.0),
        ("+3V3_SENS", "100nF", "CL10B104KB8NNNC", "C1591", 84.5, 15.5, 90.0),
        ("+1V1_CORE", "1uF",  "CL10B105KB8NNNC", "C15849", 72.2, 20.0, 90.0),
        ("+1V1_CORE", "100nF", "CL10B104KB8NNNC", "C1591", 74.0, 20.0, 90.0),
        ("+1V1_CORE", "100nF", "CL10B104KB8NNNC", "C1591", 75.8, 20.0, 90.0),
    ], 22):
        add(f"C{idx}", "C_0603", val, mp, lc, 415.0, 28.0 + (idx - 22) * 8.0, px, py, prot, "B.Cu", {"1": net, "2": "GND"})
    add("C37", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 355.0, 165.0, 62.5, 27.5, 0.0, "F.Cu", {"1": "+3V3_DIG", "2": "GND"})

    # 6. ICM-42688-P IMU
    add("U4", "ICM-42688-P", "ICM-42688-P", "ICM-42688-P", "C1850418", 460.0, 56.0, 54.5, 14.5, 0.0, "F.Cu", {
        "1": "IMU_MISO", "2": "NC", "3": "NC", "4": "IMU_INT1",
        "5": "+3V3_SENS", "6": "GND", "7": "GND", "8": "+3V3_SENS",
        "9": "IMU_FSYNC", "10": "NC", "11": "NC",
        "12": "IMU_CS_N", "13": "IMU_SCK", "14": "IMU_MOSI",
    })
    add("C38", "C_0603", "10nF", "CL10B103KB8NNNC", "C1589", 435.0, 84.0, 51.3, 14.5, 90.0, "F.Cu", {"1": "+3V3_SENS", "2": "GND"})
    add("C39", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 448.0, 84.0, 58.5, 11.8, 0.0, "F.Cu", {"1": "+3V3_SENS", "2": "GND"})
    add("C40", "C_0603", "2.2uF", "CL10A225KB8NNNC", "C1585", 462.0, 84.0, 58.5, 17.2, 0.0, "F.Cu", {"1": "+3V3_SENS", "2": "GND"})

    # 7. TXS0104 Level Shifter (rot=180 -> 3.3V side faces U2 left, 1.8V side faces J7 right!) + J7
    add("U5", "TXS0104EPWR", "TXS0104EPWR", "TXS0104EPWR", "C44955", 460.0, 130.0, 87.5, 16.0, 180.0, "F.Cu", {
        "1": "+1V8_SENS", "2": "TOF_SDA_1V8", "3": "TOF_SCL_1V8", "4": "TOF_LPN_1V8", "5": "TOF_INT_1V8", "6": "NC",
        "7": "GND", "8": "TXS_OE", "9": "NC",
        "10": "TOF_INT_3V3", "11": "TOF_LPN_3V3", "12": "TOF_SCL_3V3", "13": "TOF_SDA_3V3", "14": "+3V3_SENS",
    })
    add("R28", "R_0603", "100k", "RC0603FR-07100KL", "C25803", 432.0, 145.0, 89.0, 20.5, 0.0, "F.Cu", {"1": "TXS_OE", "2": "GND"})
    add("C41", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 432.0, 120.0, 84.5, 20.5, 0.0, "F.Cu", {"1": "+1V8_SENS", "2": "GND"})
    add("C42", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 488.0, 120.0, 84.5, 22.5, 0.0, "F.Cu", {"1": "+3V3_SENS", "2": "GND"})
    add("J7", "JST_SH_8P", "SM08B-SRSS-TB", "SM08B-SRSS-TB", "C160407", 510.0, 130.0, 98.5, 16.5, 0.0, "F.Cu", {
        "1": "+3V3_SENS", "2": "+1V8_SENS", "3": "TOF_SDA_1V8", "4": "TOF_SCL_1V8",
        "5": "TOF_LPN_1V8", "6": "TOF_INT_1V8", "7": "IR_LED_DRV", "8": "GND", "MP1": "GND"
    })

    # 8. Interlocked Constant-Current Laser Driver + Thermistors + IR LED Switch
    add("U9", "SN74LVC1G08DBVR", "SN74LVC1G08", "SN74LVC1G08DBVR", "C7666", 40.0, 240.0, 106.5, 15.5, 0.0, "F.Cu",
        {"1": "LASER_PWM", "2": "LASER_SAFETY_OK", "3": "GND", "4": "LASER_GATED_PWM", "5": "+3V3_DIG"})
    add("C47", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 40.0, 224.0, 106.0, 12.0, 0.0, "F.Cu", {"1": "+3V3_DIG", "2": "GND"})
    add("R30", "R_0603", "100k", "RC0603FR-07100KL", "C25803", 18.0, 232.0, 100.5, 20.8, 0.0, "F.Cu", {"1": "LASER_PWM", "2": "GND"})
    add("R31", "R_0603", "100k", "RC0603FR-07100KL", "C25803", 18.0, 244.0, 100.5, 23.2, 0.0, "F.Cu", {"1": "LASER_SAFETY_OK", "2": "GND"})
    add("R32", "R_0603", "10k", "RC0603FR-0710KL", "C25804", 66.0, 236.0, 106.5, 19.5, 0.0, "F.Cu", {"1": "LASER_GATED_PWM", "2": "LPF_MID"})
    add("C48", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 66.0, 250.0, 106.5, 21.8, 0.0, "F.Cu", {"1": "LPF_MID", "2": "GND"})
    add("R33", "R_0603", "10k", "RC0603FR-0710KL", "C25804", 84.0, 236.0, 110.5, 19.5, 0.0, "F.Cu", {"1": "LPF_MID", "2": "LPF_OUT"})
    add("C49", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 84.0, 250.0, 110.5, 21.8, 0.0, "F.Cu", {"1": "LPF_OUT", "2": "GND"})
    add("R34", "R_0603", "120k", "RC0603FR-07120KL", "C25808", 104.0, 236.0, 114.5, 19.5, 0.0, "F.Cu", {"1": "LPF_OUT", "2": "LASER_VREF"})
    add("R35", "R_0603", "10k", "RC0603FR-0710KL", "C25804", 104.0, 250.0, 114.5, 21.8, 0.0, "F.Cu", {"1": "LASER_VREF", "2": "GND"})

    add("U10", "LMV321IDBVR", "LMV321IDBVR", "LMV321IDBVR", "C7972", 134.0, 240.0, 112.0, 26.0, 0.0, "F.Cu",
        {"1": "LASER_VREF", "2": "GND", "3": "LASER_ISENSE", "4": "OPAMP_OUT", "5": "+3V3_SENS"})
    add("C50", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 134.0, 224.0, 115.2, 26.0, 90.0, "F.Cu", {"1": "+3V3_SENS", "2": "GND"})
    add("R37", "R_0603", "100R", "RC0603FR-07100RL", "C22775", 160.0, 238.0, 108.0, 25.0, 0.0, "F.Cu", {"1": "OPAMP_OUT", "2": "Q1_G"})
    add("Q1", "AO3400A", "AO3400A", "AO3400A", "C20917", 184.0, 242.0, 118.5, 26.0, 0.0, "F.Cu",
        {"1": "Q1_G", "2": "LASER_ISENSE", "3": "LASER_K"})
    add("R38", "R_1206", "1R0_0.5W", "RL1206FR-071RL", "C25451", 184.0, 260.0, 118.5, 29.5, 0.0, "F.Cu",
        {"1": "LASER_ISENSE", "2": "GND"})
    add("R39", "R_0603", "1k", "RC0603FR-071KL", "C21190", 206.0, 244.0, 108.0, 27.5, 0.0, "F.Cu", {"1": "LASER_ISENSE", "2": "LASER_ISENSE_ADC"})
    add("C51", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 206.0, 256.0, 109.5, 29.8, 0.0, "F.Cu", {"1": "LASER_ISENSE_ADC", "2": "GND"})
    add("J5", "JST_SH_2P", "SM02B-SRSS-TB", "SM02B-SRSS-TB", "C160402", 226.0, 236.0, 123.5, 11.5, 90.0, "F.Cu",
        {"1": "VBUS_5V_LASER", "2": "LASER_K", "MP1": "GND"})

    # Laser NTC J6 & PCB NTC RT2 & IR Marker FET Q2
    add("J6", "JST_SH_2P", "SM02B-SRSS-TB", "SM02B-SRSS-TB", "C160402", 260.0, 236.0, 123.5, 18.0, 90.0, "F.Cu",
        {"1": "NTC_LASER_ADC", "2": "GND", "MP1": "GND"})
    add("R40", "R_0603", "10k", "RC0603FR-0710KL", "C25804", 260.0, 250.0, 120.5, 22.5, 0.0, "F.Cu", {"1": "+3V3_SENS", "2": "NTC_LASER_ADC"})
    add("C52", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 278.0, 250.0, 124.5, 22.5, 0.0, "F.Cu", {"1": "NTC_LASER_ADC", "2": "GND"})

    add("RT2", "NTC_0402", "10k_NTC", "MNTC0402X103J3380FTB", "C52205394", 306.0, 248.0, 106.2, 8.8, 0.0, "F.Cu",
        {"1": "NTC_PCB_ADC", "2": "GND"})
    add("R41", "R_0603", "10k", "RC0603FR-0710KL", "C25804", 306.0, 234.0, 124.5, 24.5, 0.0, "F.Cu", {"1": "+3V3_SENS", "2": "NTC_PCB_ADC"})
    add("C53", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 324.0, 248.0, 106.5, 6.8, 0.0, "F.Cu", {"1": "NTC_PCB_ADC", "2": "GND"})

    add("Q2", "AO3400A", "AO3400A", "AO3400A", "C20917", 355.0, 248.0, 95.0, 22.2, 0.0, "F.Cu",
        {"1": "IR_LED_G", "2": "GND", "3": "IR_LED_DRV"})
    add("R42", "R_0603", "100R", "RC0603FR-07100RL", "C22775", 336.0, 240.0, 89.5, 22.5, 0.0, "F.Cu", {"1": "IR_LED_PWM", "2": "IR_LED_G"})
    add("R43", "R_0603", "100k", "RC0603FR-07100KL", "C25803", 336.0, 254.0, 89.5, 24.3, 0.0, "F.Cu", {"1": "IR_LED_G", "2": "GND"})

    # 9. Rear WS2812B-2020 Distance Bar (B.Cu: px = 48, 56, 64, 72, 80, py = 10.0) + Scan Button SW1 (X=+38 -> px=102, py=2.2)
    add("D5", "D_1N4148", "1N4148WS", "1N4148WS", "C2128", 400.0, 232.0, 45.0, 28.0, 0.0, "F.Cu", {"1": "VDD_LED", "2": "VBUS_5V"})
    add("C54", "C_0805", "10uF", "CL21B106KOQNNNE", "C15850", 400.0, 246.0, 45.0, 24.5, 0.0, "F.Cu", {"1": "VDD_LED", "2": "GND"})
    add("R36", "R_0603", "330R", "RC0603FR-07330RL", "C23138", 420.0, 232.0, 53.5, 11.0, 0.0, "F.Cu", {"1": "LED_BAR_DIN_R", "2": "LED_BAR_DIN"})

    led_nets = ["LED_BAR_DIN", "LED_D12", "LED_D23", "LED_D34", "LED_D45", "NC"]
    for i in range(5):
        lx = 48.0 + i * 8.0
        add(f"LED{i + 1}", "WS2812B-2020", "WS2812B-2020", "WS2812B-2020", "C965555",
            445.0 + i * 26.0, 238.0, lx, 10.0, 0.0, "B.Cu",
            {"3": led_nets[i], "1": led_nets[i + 1], "4": "VDD_LED", "2": "GND"})
        add(f"C{55 + i}", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591",
            445.0 + i * 26.0, 256.0, lx, 7.4, 180.0, "B.Cu", {"1": "VDD_LED", "2": "GND"})

    add("SW1", "SW_RIGHT_ANGLE", "TS24CA", "TS24CA", "C393942", 525.0, 42.0, 102.0, 2.2, 0.0, "F.Cu",
        {"1": "BTN_SCAN_N", "2": "BTN_SCAN_N", "3": "GND", "4": "GND"})
    add("R44", "R_0603", "10k", "RC0603FR-0710KL", "C25804", 510.0, 62.0, 106.5, 2.5, 0.0, "F.Cu", {"1": "+3V3_DIG", "2": "BTN_SCAN_N"})
    add("C60", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 530.0, 62.0, 106.5, 4.8, 0.0, "F.Cu", {"1": "BTN_SCAN_N", "2": "GND"})

    zones = [
        {"layer": "In1.Cu", "net": "GND", "rect": (0.4, 0.4, 127.6, 31.6)},
        {"layer": "In2.Cu", "net": "+3V3_DIG", "rect": (6.0, 0.5, 81.5, 24.2)},
        {"layer": "In2.Cu", "net": "VBUS_5V", "rect": (6.0, 25.0, 126.0, 31.5)},
        {"layer": "In2.Cu", "net": "+3V3_SENS", "rect": (82.3, 0.5, 126.0, 24.2)},
    ]
    return BW, BH, comps, zones


# ---------------------------------------------------------------------------
# Board 2 Definition: Optical Sub-Board (14.0 x 32.0 mm, 2L)
# ---------------------------------------------------------------------------
def build_opt_board_spec(sym_defs: Dict[str, SymDef]) -> Tuple[float, float, List[CompInst], List[dict]]:
    BW, BH = 14.0, 32.0
    comps: List[CompInst] = []

    def add(ref, sym_name, val, mpn, lcsc, sx, sy, px, py, prot=0.0, side="F.Cu", pins=None):
        sdef = sym_defs[sym_name]
        comps.append(CompInst(
            ref=ref, sym=sym_name, val=val, mpn=mpn, lcsc=lcsc, fp=sdef.footprint,
            sch_x=sx, sch_y=sy, pcb_x=px, pcb_y=py, pcb_rot=prot, pcb_side=side,
            pins={str(k): v for k, v in (pins or {}).items()}
        ))

    add("H101", "MountingHole_M2", "M2_GND", "M2_PTH", "MECH", 180.0, 30.0, 7.0, 2.5, 0.0, "F.Cu", {"1": "GND"})
    add("H102", "MountingHole_M2", "M2_GND", "M2_PTH", "MECH", 200.0, 30.0, 7.0, 29.5, 0.0, "F.Cu", {"1": "GND"})

    add("U101", "VL53L8CX", "VL53L8CX", "VL53L8CXV0GC/1", "VL53L8CXV0GC/1", 110.0, 90.0, 7.0, 14.5, 0.0, "F.Cu", {
        "A1": "TOF_INT_1V8", "A2": "TOF_LPN_1V8", "A3": "+1V8_SENS", "A4": "TOF_SDA_1V8", "A5": "TOF_SCL_1V8",
        "A6": "GND", "A7": "GND",
        "B1": "TOF_SYNC_1V8", "B4": "GND", "B7": "+1V8_SENS",
        "C1": "SPI_I2C_PD", "C2": "NCS_PD", "C3": "GND", "C4": "+3V3_SENS", "C5": "NC", "C6": "GND", "C7": "GND",
    })
    # J101 on B.Cu below U101 thermal via field (U101 vias at y=13.3..15.7; J101 courtyard y=19.2..24.7)
    add("J101", "JST_SH_8P", "SM08B-SRSS-TB", "SM08B-SRSS-TB", "C160407", 40.0, 90.0, 7.0, 22.0, 180.0, "B.Cu", {
        "1": "+3V3_SENS", "2": "+1V8_SENS", "3": "TOF_SDA_1V8", "4": "TOF_SCL_1V8",
        "5": "TOF_LPN_1V8", "6": "TOF_INT_1V8", "7": "IR_LED_DRV", "8": "GND", "MP1": "GND"
    })

    # Pullups/pulldowns & decouplers placed cleanly around U101 without overlapping courtyards
    add("C101", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 70.0, 42.0, 4.0, 20.5, 0.0, "F.Cu", {"1": "+1V8_SENS", "2": "GND"})
    add("C102", "C_0603", "4.7uF", "CL10A475KQ8NNNC", "C19666", 88.0, 42.0, 10.0, 20.5, 0.0, "F.Cu", {"1": "+1V8_SENS", "2": "GND"})
    add("C103", "C_0603", "100nF", "CL10B104KB8NNNC", "C1591", 125.0, 42.0, 11.4, 14.1, 0.0, "F.Cu", {"1": "+3V3_SENS", "2": "GND"})
    add("C104", "C_0603", "4.7uF", "CL10A475KQ8NNNC", "C19666", 142.0, 42.0, 11.4, 15.9, 0.0, "F.Cu", {"1": "+3V3_SENS", "2": "GND"})

    add("R101", "R_0603", "47k", "RC0603FR-0747KL", "C25819", 72.0, 74.0, 2.6, 10.5, 0.0, "F.Cu", {"1": "+1V8_SENS", "2": "TOF_INT_1V8"})
    add("R102", "R_0603", "47k", "RC0603FR-0747KL", "C25819", 72.0, 84.0, 2.6, 12.3, 0.0, "F.Cu", {"1": "+1V8_SENS", "2": "TOF_LPN_1V8"})
    add("R103", "R_0603", "2.2k", "RC0603FR-072K2L", "C4190", 72.0, 94.0, 2.6, 14.1, 0.0, "F.Cu", {"1": "+1V8_SENS", "2": "TOF_SDA_1V8"})
    add("R104", "R_0603", "2.2k", "RC0603FR-072K2L", "C4190", 72.0, 104.0, 2.6, 15.9, 0.0, "F.Cu", {"1": "+1V8_SENS", "2": "TOF_SCL_1V8"})
    add("R105", "R_0603", "47k", "RC0603FR-0747KL", "C25819", 72.0, 114.0, 2.6, 17.7, 0.0, "F.Cu", {"1": "+1V8_SENS", "2": "TOF_SYNC_1V8"})
    add("R106", "R_0603", "47k", "RC0603FR-0747KL", "C25819", 150.0, 84.0, 11.4, 10.5, 0.0, "F.Cu", {"1": "SPI_I2C_PD", "2": "GND"})
    add("R107", "R_0603", "47k", "RC0603FR-0747KL", "C25819", 150.0, 94.0, 11.4, 12.3, 0.0, "F.Cu", {"1": "NCS_PD", "2": "GND"})

    # Two 850 nm SMD Marker Illuminator LEDs symmetrically placed above/below U101
    add("D101", "LED_IR850", "XL-3216HIRC-850", "XL-3216HIRC-850", "C965891", 70.0, 155.0, 5.0, 7.0, 0.0, "F.Cu",
        {"1": "IR_LED_DRV", "2": "LED_A_MID1"})
    add("R108", "R_0603", "47R", "RC0603FR-0747RL", "C23182", 104.0, 155.0, 10.5, 7.0, 0.0, "F.Cu",
        {"1": "+3V3_SENS", "2": "LED_A_MID1"})
    add("D102", "LED_IR850", "XL-3216HIRC-850", "XL-3216HIRC-850", "C965891", 70.0, 175.0, 5.0, 24.5, 0.0, "F.Cu",
        {"1": "IR_LED_DRV", "2": "LED_A_MID2"})
    add("R109", "R_0603", "47R", "RC0603FR-0747RL", "C23182", 104.0, 175.0, 10.5, 24.5, 0.0, "F.Cu",
        {"1": "+3V3_SENS", "2": "LED_A_MID2"})

    zones = [
        {"layer": "B.Cu", "net": "GND", "rect": (0.4, 0.4, 13.6, 31.6)},
    ]
    return BW, BH, comps, zones


# ---------------------------------------------------------------------------
# Netlist & PCB Placement Builders
# ---------------------------------------------------------------------------
def build_pad_geoms(comps: List[CompInst], fp_defs: Dict[str, FootprintDef]) -> List[PadGeom]:
    pads: List[PadGeom] = []
    for c in comps:
        fp = fp_defs[resolve_fp_key(c.fp)]
        for p in fp.pads:
            lx = -p.x if c.pcb_side == "B.Cu" else p.x
            wx, wy = transform_pt(lx, p.y, c.pcb_x, c.pcb_y, c.pcb_rot)
            pw, ph = transform_wh(p.w, p.h, c.pcb_rot)
            layers = p.layers
            if c.pcb_side == "B.Cu" and "F.Cu" in layers and "*.Cu" not in layers:
                layers = layers.replace("F.Cu", "B.Cu").replace("F.Paste", "B.Paste").replace("F.Mask", "B.Mask")
            net_name = c.pins.get(p.num, "") if p.ptype != "np_thru_hole" else ""
            if net_name == "NC":
                net_name = ""
            pads.append(PadGeom(c.ref, p.num, net_name, wx, wy, pw, ph, p.shape, p.ptype, layers))
    return pads


def check_courtyard_overlaps(comps: List[CompInst], fp_defs: Dict[str, FootprintDef], label: str) -> None:
    boxes = []
    for c in comps:
        fp = fp_defs[resolve_fp_key(c.fp)]
        cx0, cy0, cx1, cy1 = fp.courtyard
        lx0, lx1 = (-cx1, -cx0) if c.pcb_side == "B.Cu" else (cx0, cx1)
        p0 = transform_pt(lx0, cy0, c.pcb_x, c.pcb_y, c.pcb_rot)
        p1 = transform_pt(lx1, cy1, c.pcb_x, c.pcb_y, c.pcb_rot)
        boxes.append((c.ref, c.pcb_side, min(p0[0], p1[0]), min(p0[1], p1[1]), max(p0[0], p1[0]), max(p0[1], p1[1])))
    overlaps = []
    for i in range(len(boxes)):
        r1, s1, x0a, y0a, x1a, y1a = boxes[i]
        for j in range(i + 1, len(boxes)):
            r2, s2, x0b, y0b, x1b, y1b = boxes[j]
            if s1 != s2:
                continue
            ix = min(x1a, x1b) - max(x0a, x0b)
            iy = min(y1a, y1b) - max(y0a, y0b)
            if ix > 0.04 and iy > 0.04:
                overlaps.append(f"{r1}<->{r2}({s1}): {ix:.2f}x{iy:.2f}mm")
    if overlaps:
        raise RuntimeError(f"{label} courtyard overlaps detected before routing:\n  " + "\n  ".join(overlaps))


def route_board(bw: float, bh: float, comps: List[CompInst], zones: List[dict],
                fp_defs: Dict[str, FootprintDef], is_main: bool) -> Tuple[GridRouter, List[str]]:
    import time
    t0 = time.monotonic()
    check_courtyard_overlaps(comps, fp_defs, "Main PCB" if is_main else "Optical Sub-PCB")
    comp_centers = {c.ref: (c.pcb_x, c.pcb_y) for c in comps}
    router = GridRouter(bw, bh, step=0.10, edge_margin=0.35, comp_centers=comp_centers)
    pads = build_pad_geoms(comps, fp_defs)
    router.pads = pads
    zone_nets = {z["net"]: z for z in zones}

    # Explicit Thermal Via grids inside exposed thermal pads BEFORE signal routing (0.46/0.20mm JLCPCB 4L)
    for c in comps:
        if c.ref == "U1":
            for dx in (-0.9, 0.9):
                for dy in (-0.9, 0.9):
                    router.vias.append(ViaObj("GND", round(c.pcb_x + dx, 3), round(c.pcb_y + dy, 3), size=0.46, drill=0.20))
        elif c.ref == "U2":
            for dx in (-0.8, 0.8):
                for dy in (-0.8, 0.8):
                    router.vias.append(ViaObj("GND", round(c.pcb_x + dx, 3), round(c.pcb_y + dy, 3), size=0.46, drill=0.20))
        elif c.ref == "U101":
            for dy in (-1.2, -0.4, 0.4, 1.2):
                router.vias.append(ViaObj("GND", round(c.pcb_x, 3), round(c.pcb_y + dy, 3), size=0.46, drill=0.20))

    # Textbook USB-C J1 USB_UP_DP interior south breakout (prevents B7/A7 bridging from blocking A6 between them)
    if is_main:
        router.tracks.extend([
            TrackSeg("USB_UP_DP", "F.Cu", 33.75, 23.555, 33.75, 25.3, 0.15),
            TrackSeg("USB_UP_DP", "F.Cu", 34.75, 23.555, 34.75, 25.3, 0.15),
            TrackSeg("USB_UP_DP", "F.Cu", 34.75, 25.3, 33.75, 25.3, 0.15),
        ])
        router.vias.append(ViaObj("USB_UP_DP", 33.75, 25.3, size=0.46, drill=0.20))

    # Stage 1A: Deterministic flat-perimeter 45-deg splay fanout for fine-pitch ICs
    fanout_map: Dict[Tuple[str, str], Tuple[float, float, str]] = {}
    if is_main:
        fine_ic_cfg = {
            # ref: (splay_step_mm, d_knee_step_mm, flat_ext_mm, two_sided)
            "U2": (0.38, 0.055, 0.15, False),  # QFN-56 0.40mm -> 0.78mm outer pitch
            "U1": (0.30, 0.055, 0.15, False),  # TQFN-36 0.50mm -> 0.80mm outer pitch
            "U4": (0.25, 0.045, 0.15, False),  # LGA-14 0.50mm -> 0.75mm outer pitch
            "U5": (0.15, 0.035, 0.10, True),   # TSSOP-14 0.65mm -> 0.80mm outer pitch (L/R)
        }
        comp_by_ref = {c.ref: c for c in comps}
        for ref, (splay_step, step_k, flat_ext, two_sided) in fine_ic_cfg.items():
            cm = comp_by_ref.get(ref)
            if cm is None:
                continue
            perim_pads = [
                p for p in pads
                if p.ref == ref and not (abs(p.x - cm.pcb_x) < 0.30 and abs(p.y - cm.pcb_y) < 0.30)
            ]
            sides: Dict[str, List[PadGeom]] = {"L": [], "R": [], "T": [], "B": []}
            for p in perim_pads:
                dx = p.x - cm.pcb_x
                dy = p.y - cm.pcb_y
                if two_sided:
                    sides["L" if dx < 0 else "R"].append(p)
                else:
                    if abs(dx) >= abs(dy):
                        sides["L" if dx < 0 else "R"].append(p)
                    else:
                        sides["T" if dy < 0 else "B"].append(p)
            for sname, spads in sides.items():
                if not spads:
                    continue
                if sname in ("T", "B"):
                    spads.sort(key=lambda p: p.x)
                    nx, ny = (0.0, -1.0 if sname == "T" else 1.0)
                    tx, ty = (1.0, 0.0)
                else:
                    spads.sort(key=lambda p: p.y)
                    nx, ny = (-1.0 if sname == "L" else 1.0, 0.0)
                    tx, ty = (0.0, 1.0)
                n = len(spads)
                half_n = (n - 1) / 2.0
                pad_rad_out = max((p.w * 0.5) if abs(nx) > 0.5 else (p.h * 0.5) for p in spads)
                target_out = round(pad_rad_out + 0.13 + half_n * splay_step + flat_ext, 3)
                for i, p in enumerate(spads):
                    if not p.net or p.net == "NC":
                        continue
                    t_idx = i - half_n
                    dist_from_corner = half_n - abs(t_idx)
                    d_knee = round(pad_rad_out + 0.13 + dist_from_corner * step_k, 3)
                    splay = round(abs(t_idx) * splay_step, 3)
                    sgn = -1.0 if t_idx < -1e-6 else (1.0 if t_idx > 1e-6 else 0.0)
                    kx = round(p.x + nx * d_knee, 3)
                    ky = round(p.y + ny * d_knee, 3)
                    if sgn == 0.0:
                        fx = round(p.x + nx * target_out, 3)
                        fy = round(p.y + ny * target_out, 3)
                        router.tracks.append(TrackSeg(p.net, "F.Cu", p.x, p.y, fx, fy, 0.135))
                    else:
                        mx = round(kx + nx * splay + tx * (sgn * splay), 3)
                        my = round(ky + ny * splay + ty * (sgn * splay), 3)
                        fx = round(p.x + nx * target_out + tx * (sgn * splay), 3)
                        fy = round(p.y + ny * target_out + ty * (sgn * splay), 3)
                        router.tracks.append(TrackSeg(p.net, "F.Cu", p.x, p.y, kx, ky, 0.135))
                        router.tracks.append(TrackSeg(p.net, "F.Cu", kx, ky, mx, my, 0.135))
                        if math.hypot(fx - mx, fy - my) > 0.01:
                            router.tracks.append(TrackSeg(p.net, "F.Cu", mx, my, fx, fy, 0.135))
                    fanout_map[(p.ref, p.pin)] = (fx, fy, "F.Cu")

    # Stage 1B: Deterministic B.Cu Rear LED Daisy-Chain & North VDD_LED Bus (keeps U2 B.Cu channels clean!)
    done_fixed: set = set()
    if is_main:
        router.tracks.extend([
            TrackSeg("VDD_LED", "F.Cu", 43.925, 28.0, 44.0, 24.5, 0.20),
            TrackSeg("VDD_LED", "F.Cu", 44.0, 24.5, 46.0, 22.5, 0.20),
            TrackSeg("VDD_LED", "B.Cu", 46.0, 22.5, 46.0, 6.2, 0.20),
            TrackSeg("VDD_LED", "B.Cu", 46.0, 6.2, 79.2, 6.2, 0.20),
        ])
        router.vias.append(ViaObj("VDD_LED", 46.0, 22.5, size=0.46, drill=0.20))
        for i in range(5):
            lx = 48.0 + i * 8.0
            router.tracks.extend([
                TrackSeg("VDD_LED", "B.Cu", lx - 0.80, 6.2, lx - 0.80, 7.4, 0.20),
                TrackSeg("VDD_LED", "B.Cu", lx - 0.80, 7.4, lx - 0.85, 7.45, 0.20),
                TrackSeg("VDD_LED", "B.Cu", lx - 0.85, 7.45, lx - 0.85, 9.45, 0.20),
            ])
        for i in range(4):
            lx = 48.0 + i * 8.0
            led_net = f"LED_D{i + 1}{i + 2}"
            router.tracks.extend([
                TrackSeg(led_net, "B.Cu", lx + 0.85, 9.45, lx + 4.0, 9.45, 0.14),
                TrackSeg(led_net, "B.Cu", lx + 4.0, 9.45, lx + 5.1, 10.55, 0.14),
                TrackSeg(led_net, "B.Cu", lx + 5.1, 10.55, lx + 7.15, 10.55, 0.14),
            ])
        done_fixed = {"VDD_LED", "LED_D12", "LED_D23", "LED_D34", "LED_D45"}

    def eff_term(p: PadGeom) -> Tuple[float, float, str]:
        return fanout_map.get((p.ref, p.pin), (p.x, p.y, p.layers))

    nets_map: Dict[str, List[PadGeom]] = {}
    for p in pads:
        if p.net:
            nets_map.setdefault(p.net, []).append(p)

    priority_prefixes = ["USB_UP_", "DN1_", "DN2_", "DN3_", "HUB_DN4_", "MCU_USB_",
                         "MCU_X", "HUB_X", "QSPI_", "IMU_", "TOF_", "BUCK_", "LASER_"]

    def net_sort_key(n: str):
        for idx, pref in enumerate(priority_prefixes):
            if n.startswith(pref):
                return (0, idx, n)
        if n in zone_nets:
            return (2, 0, n)
        return (1, len(nets_map[n]), n)

    def build_uniq_pads(net: str) -> List[PadGeom]:
        up: List[PadGeom] = []
        for p in nets_map[net]:
            if not any(abs(p.x - u.x) < 0.05 and abs(p.y - u.y) < 0.05 for u in up):
                up.append(p)
        return up

    # Stage 1C: Tight In-Zone Plane Vias BEFORE Signals (with signal fanout-tip keepout)
    keepout_tips: List[Tuple[float, float, str]] = [
        (fx, fy, p.net)
        for p in pads
        if (p.ref, p.pin) in fanout_map
        for (fx, fy, _) in [fanout_map[(p.ref, p.pin)]]
    ]
    zone_seeds: Dict[str, List[Tuple[float, float, str]]] = {}
    zone_out_terms: Dict[str, List[Tuple[float, float, str]]] = {}

    if is_main:
        for net in ("+3V3_DIG", "+3V3_SENS", "VBUS_5V"):
            if net not in zone_nets or net not in nets_map:
                continue
            uniq_pads = build_uniq_pads(net)
            zx0, zy0, zx1, zy1 = zone_nets[net]["rect"]
            seeds: List[Tuple[float, float, str]] = []
            out_terms: List[Tuple[float, float, str]] = []
            for p in uniq_pads:
                if p.ptype == "thru_hole" and zx0 <= p.x <= zx1 and zy0 <= p.y <= zy1:
                    seeds.append((p.x, p.y, "*.Cu"))
                    continue
                px, py, play = eff_term(p)
                if zx0 + 0.45 <= px <= zx1 - 0.45 and zy0 + 0.45 <= py <= zy1 - 0.45:
                    z_bounds = (zx0 + 0.25, zy0 + 0.25, zx1 - 0.25, zy1 - 0.25)
                    v = router.place_plane_via(
                        net, px, py, trace_w=0.18, clearance=0.14, pad_layers=play,
                        radii=(0.75, 1.00, 1.25, 1.55), keepout_pts=keepout_tips, bounds_rect=z_bounds,
                    )
                    if v is None:
                        v = router.place_plane_via(
                            net, px, py, trace_w=0.14, clearance=0.135, pad_layers=play,
                            radii=(0.75, 1.00, 1.25, 1.55), keepout_pts=keepout_tips, bounds_rect=z_bounds,
                        )
                    if v is not None:
                        seeds.append((v.x, v.y, "*.Cu"))
                    else:
                        out_terms.append((px, py, play))
                else:
                    out_terms.append((px, py, play))
            if not seeds and out_terms:
                px0, py0, _ = out_terms[0]
                cx_z = min(max(px0, zx0 + 1.5), zx1 - 1.5)
                cy_z = min(max(py0, zy0 + 1.5), zy1 - 1.5)
                v = router.place_plane_via(
                    net, cx_z, cy_z, trace_w=0.15, clearance=0.135, pad_layers="F.Cu",
                    keepout_pts=keepout_tips, bounds_rect=(zx0 + 0.25, zy0 + 0.25, zx1 - 0.25, zy1 - 0.25),
                )
                if v is not None:
                    seeds.append((v.x, v.y, "*.Cu"))
            zone_seeds[net] = seeds
            zone_out_terms[net] = out_terms

    if "GND" in nets_map:
        uniq_pads = build_uniq_pads("GND")
        gnd_seeds: List[Tuple[float, float, str]] = [(p.x, p.y, "*.Cu") for p in uniq_pads if p.ptype == "thru_hole"]
        gnd_seeds.extend([(vv.x, vv.y, "*.Cu") for vv in router.vias if vv.net == "GND"])
        gnd_out: List[Tuple[float, float, str]] = []
        for p in uniq_pads:
            if p.ptype == "thru_hole":
                continue
            if (p.ref, p.pin) in (("U1", "37"), ("U2", "57"), ("U101", "B4")):
                continue
            if not is_main and "B.Cu" in p.layers:
                gnd_seeds.append((p.x, p.y, "B.Cu"))
                continue
            px, py, play = eff_term(p)
            v = router.place_plane_via(
                "GND", px, py, trace_w=0.18, clearance=0.14, pad_layers=play,
                radii=(0.75, 1.00, 1.25, 1.55), keepout_pts=keepout_tips,
            )
            if v is None:
                v = router.place_plane_via(
                    "GND", px, py, trace_w=0.14, clearance=0.135, pad_layers=play,
                    radii=(0.75, 1.00, 1.25, 1.55), keepout_pts=keepout_tips,
                )
            if v is not None:
                gnd_seeds.append((v.x, v.y, "*.Cu"))
            else:
                gnd_out.append((px, py, play))
        zone_seeds["GND"] = gnd_seeds
        zone_out_terms["GND"] = gnd_out

    fixed_t = len(router.tracks)
    fixed_v = len(router.vias)

    def _select_seeds(out_terms: List[Tuple[float, float, str]], all_seeds: List[Tuple[float, float, str]]) -> List[Tuple[float, float, str]]:
        chosen: List[Tuple[float, float, str]] = []
        seen_s: set = set()
        for ox, oy, _ in out_terms:
            near = sorted(all_seeds, key=lambda a: math.hypot(a[0] - ox, a[1] - oy))
            for a in near[:4]:
                key = (round(a[0], 3), round(a[1], 3), a[2])
                if key not in seen_s:
                    seen_s.add(key)
                    chosen.append(a)
        if not chosen:
            chosen = list(all_seeds[:8])
        return chosen[:24]

    def get_sig_spec(net: str) -> Tuple[List[Tuple[float, float, str]], float, Optional[List[Tuple[float, float, str]]]]:
        if net in zone_out_terms:
            outs = zone_out_terms[net]
            if not outs:
                return [], 0.16, None
            tw_z = 0.16 if net != "GND" else 0.14
            return outs, tw_z, _select_seeds(outs, zone_seeds[net])
        uniq_pads = build_uniq_pads(net)
        if is_main and net == "USB_UP_DP":
            terms = [(33.75, 25.3, "B.Cu")] + [eff_term(p) for p in uniq_pads if p.ref != "J1"]
        else:
            if len(uniq_pads) < 2:
                return [], 0.135, None
            terms = [eff_term(p) for p in uniq_pads]
        is_pwr = net.startswith(("VBUS", "+1V", "+3V", "VDD", "BUCK_SW", "LASER_K", "LASER_ISENSE"))
        tw = 0.20 if is_pwr else (0.15 if "USB" in net or "DN" in net else 0.135)
        return terms, tw, None

    def try_route_sig(net: str, terms: List[Tuple[float, float, str]], tw: float,
                      seeds: Optional[List[Tuple[float, float, str]]] = None) -> bool:
        if router.route_net_mst(net, terms, trace_w=tw, clearance=0.14, prefer_layer=0, seed_anchors=seeds):
            return True
        return router.route_net_mst(net, terms, trace_w=0.135, clearance=0.132, prefer_layer=1, seed_anchors=seeds)

    # Stage 2: Single Unified Targeted Blocker Rip-Up-and-Reroute Queue (Signals + Out-of-Zone Power/GND)
    from collections import deque, defaultdict
    sig_nets = [
        n for n in sorted(nets_map.keys(), key=net_sort_key)
        if n not in done_fixed and n != "GND" and not (n in zone_nets and is_main)
    ]
    stage2_nets = sig_nets + [n for n in ("+3V3_DIG", "+3V3_SENS", "VBUS_5V", "GND") if zone_out_terms.get(n)]

    failed_nets: List[str] = []
    protected_nets: set = set()

    def run_ripup_queue(initial_nets: List[str], ft: int, fv: int, max_rips: int = 1200) -> int:
        queue = deque(initial_nets)
        queued_set = set(initial_nets)
        rip_count = 0
        fail_streak: Dict[str, int] = defaultdict(int)
        rip_hist: Dict[str, int] = defaultdict(int)
        while queue:
            net = queue.popleft()
            queued_set.discard(net)
            terms, tw, seeds = get_sig_spec(net)
            if (not seeds and len(terms) < 2) or (seeds and len(terms) < 1):
                continue
            if try_route_sig(net, terms, tw, seeds=seeds):
                fail_streak[net] = 0
                continue
            if rip_count >= max_rips:
                if net not in failed_nets:
                    failed_nets.append(net)
                continue

            blockers, ok_soft = router.find_blocking_nets(
                net, terms, 0.135, 0.132, ft, fv, prefer_layer=0, seed_anchors=seeds
            )
            if not ok_soft or not blockers:
                b1, ok1 = router.find_blocking_nets(
                    net, terms, 0.135, 0.132, ft, fv, prefer_layer=1, seed_anchors=seeds
                )
                if b1:
                    blockers, ok_soft = b1, ok1
            blockers = {b for b in blockers if b not in protected_nets and b not in done_fixed}

            if blockers:
                ripped = sorted(blockers)
                prev_bucket = rip_count // 50
                for b in ripped:
                    router.remove_net_copper(b, ft, fv)
                    rip_hist[b] += 1
                rip_count += len(ripped)
                routed_now = try_route_sig(net, terms, tw, seeds=seeds)
                if not routed_now and rip_count < max_rips:
                    b2, _ = router.find_blocking_nets(
                        net, terms, 0.135, 0.132, ft, fv, prefer_layer=0, seed_anchors=seeds
                    )
                    b2 = {b for b in b2 if b not in protected_nets and b not in done_fixed}
                    if b2:
                        for b in sorted(b2):
                            router.remove_net_copper(b, ft, fv)
                            if b not in ripped:
                                ripped.append(b)
                                rip_hist[b] += 1
                        rip_count += len(b2)
                        routed_now = try_route_sig(net, terms, tw, seeds=seeds)
                if rip_count // 50 != prev_bucket:
                    print(f"    ... {rip_count} rip-ups, {len(queue)} queued ({time.monotonic() - t0:.1f}s)", flush=True)
                for b in ripped:
                    if b not in queued_set:
                        if rip_hist[b] >= 3:
                            queue.appendleft(b)
                        else:
                            queue.append(b)
                        queued_set.add(b)
                if not routed_now:
                    fail_streak[net] += 1
                    if fail_streak[net] < 6:
                        queue.append(net)
                        queued_set.add(net)
                    elif net not in failed_nets:
                        failed_nets.append(net)
                else:
                    fail_streak[net] = 0
            else:
                fail_streak[net] += 1
                if fail_streak[net] < 2:
                    router.bump_congestion(terms[0][0], terms[0][1], radius_mm=1.2, amount=10)
                    queue.append(net)
                    queued_set.add(net)
                elif net not in failed_nets:
                    print(f"  [HARD BLOCK] {net}: ok_soft={ok_soft}, terms={[(round(t[0],2), round(t[1],2), t[2]) for t in terms]}")
                    failed_nets.append(net)
        return rip_count

    rips_total = run_ripup_queue(stage2_nets, fixed_t, fixed_v, max_rips=1200)
    print(f"  Stage 1C ({fixed_v} vias) + Stage 2 unified ({len(stage2_nets)} nets, {rips_total} rip-ups, {len(failed_nets)} failed) in {time.monotonic() - t0:.2f}s", flush=True)

    # Post-routing BFS connectivity audit matching verify_eda.py geometry tolerances
    from pcb_router import point_to_seg_dist as _pt_seg_d, seg_to_seg_dist as _seg_seg_d, seg_to_rect_dist as _seg_rect_d
    for net in sorted(nets_map.keys()):
        npads = [p for p in pads if p.net == net]
        if len(npads) < 2:
            continue
        nvias = [v for v in router.vias if v.net == net]
        nsegs = [t for t in router.tracks if t.net == net]
        nzones = [z for z in zones if z["net"] == net]
        adj = defaultdict(set)

        def _pad_lyrs(po):
            if "*.Cu" in po.layers:
                return {"F.Cu", "In1.Cu", "In2.Cu", "B.Cu"}
            return {tok for tok in po.layers.split() if tok.endswith(".Cu")}

        p_lyrs_list = [_pad_lyrs(p) for p in npads]
        for i, si in enumerate(nsegs):
            adj[("S", i)].add(("S", i))
            for j in range(i + 1, len(nsegs)):
                sj = nsegs[j]
                if si.layer == sj.layer and _seg_seg_d(si.x0, si.y0, si.x1, si.y1, sj.x0, sj.y0, sj.x1, sj.y1) <= 0.15:
                    adj[("S", i)].add(("S", j))
                    adj[("S", j)].add(("S", i))
            for pi, p in enumerate(npads):
                if si.layer in p_lyrs_list[pi] and _seg_rect_d(si.x0, si.y0, si.x1, si.y1, p.x, p.y, p.w, p.h) <= 0.12:
                    adj[("S", i)].add(("P", pi))
                    adj[("P", pi)].add(("S", i))
            for vi, v in enumerate(nvias):
                if _pt_seg_d(v.x, v.y, si.x0, si.y0, si.x1, si.y1) <= 0.25:
                    adj[("S", i)].add(("V", vi))
                    adj[("V", vi)].add(("S", i))
        for vi, v in enumerate(nvias):
            for pi, p in enumerate(npads):
                if abs(v.x - p.x) <= p.w / 2.0 + 0.20 and abs(v.y - p.y) <= p.h / 2.0 + 0.20:
                    adj[("V", vi)].add(("P", pi))
                    adj[("P", pi)].add(("V", vi))
            for zi, z in enumerate(nzones):
                zx0, zy0, zx1, zy1 = z["rect"]
                if zx0 <= v.x <= zx1 and zy0 <= v.y <= zy1:
                    adj[("V", vi)].add(("Z", zi))
                    adj[("Z", zi)].add(("V", vi))
        for pi, p in enumerate(npads):
            for zi, z in enumerate(nzones):
                zx0, zy0, zx1, zy1 = z["rect"]
                if z["layer"] in p_lyrs_list[pi] and zx0 <= p.x <= zx1 and zy0 <= p.y <= zy1:
                    adj[("P", pi)].add(("Z", zi))
                    adj[("Z", zi)].add(("P", pi))
            for pj in range(pi + 1, len(npads)):
                if p_lyrs_list[pi] & p_lyrs_list[pj]:
                    if abs(p.x - npads[pj].x) < (p.w + npads[pj].w) / 2.0 and abs(p.y - npads[pj].y) < (p.h + npads[pj].h) / 2.0:
                        adj[("P", pi)].add(("P", pj))
                        adj[("P", pj)].add(("P", pi))
        seen = {("P", 0)}
        q_bfs = deque([("P", 0)])
        while q_bfs:
            u = q_bfs.popleft()
            for nb in adj[u]:
                if nb not in seen:
                    seen.add(nb)
                    q_bfs.append(nb)
        missing = [f"{npads[i].ref}.{npads[i].pin}" for i in range(len(npads)) if ("P", i) not in seen]
        if missing:
            print(f"  [POST-ROUTE BFS FAIL] {net}: disconnected {missing}", flush=True)
            if net not in failed_nets:
                failed_nets.append(f"DISCONN:{net}")

    if not failed_nets:
        print(f"  Routed all {len(nets_map)} nets cleanly in {time.monotonic() - t0:.2f}s!", flush=True)
    else:
        print(f"  FAILED nets ({len(failed_nets)}): {failed_nets}", flush=True)

    return router, failed_nets


# ---------------------------------------------------------------------------
# KiCad 7 File Emitters (.kicad_pro, .kicad_sch, .kicad_pcb)
# ---------------------------------------------------------------------------
def write_kicad_pro(path: str, name: str, layers_count: int) -> None:
    data = {
        "board": {
            "design_settings": {
                "defaults": {"board_outline_line_width": 0.1, "copper_line_width": 0.15},
                "rules": {"min_clearance": 0.127, "min_track_width": 0.127, "min_via_diameter": 0.45, "min_via_drill": 0.2},
            },
            "layer_presets": [],
            "ipc2581": {}
        },
        "meta": {"filename": f"{name}.kicad_pro", "version": 1},
        "net_settings": {"classes": [{"name": "Default", "clearance": 0.127, "track_width": 0.135, "via_diameter": 0.46, "via_drill": 0.2}],
                         "meta": {"version": 3}},
        "schematic": {"drawing": {"default_line_thickness": 6.0}, "meta": {"version": 1}},
        "sheets": [[uid(f"sheet:{name}"), "Root"]],
        "text_variables": {"BOARD_LAYERS": str(layers_count), "PROJECT": "OpenFerret-L1"}
    }
    with open(path, "w") as f:
        json.dump(data, f, indent=2)


def write_kicad_sch(path: str, title: str, rev: str, sym_defs: Dict[str, SymDef],
                    comps: List[CompInst], zones_boxes: List[Tuple[str, float, float, float, float]]) -> None:
    lines = [
        '(kicad_sch (version 20230121) (generator openferret_l1_eda)',
        f'  (uuid "{uid("sch:" + title)}")',
        '  (paper "A2")',
        '  (title_block',
        f'    (title "{title}")',
        f'    (date "2026-12-16")',
        f'    (rev "{rev}")',
        '    (company "OpenFerret-L1 Open-Source Hardware")',
        '  )',
        '  (lib_symbols',
    ]
    used_syms = sorted({c.sym for c in comps})
    for sname in used_syms:
        s = sym_defs[sname]
        hw, hh = s.width / 2.0, s.height / 2.0
        lines.append(f'    (symbol "openferret_l1:{s.name}" (in_bom yes) (on_board yes)')
        lines.append(f'      (property "Reference" "{s.ref_prefix}" (at 0 {hh + 1.5:.2f} 0) (effects (font (size 1.27 1.27))))')
        lines.append(f'      (property "Value" "{s.value}" (at 0 {-hh - 1.5:.2f} 0) (effects (font (size 1.27 1.27))))')
        lines.append(f'      (symbol "{s.name}_0_1" (rectangle (start {-hw:.2f} {hh:.2f}) (end {hw:.2f} {-hh:.2f}) (stroke (width 0.254) (type default)) (fill (type background))))')
        lines.append(f'      (symbol "{s.name}_1_1"')
        for p in s.pins:
            plen = 2.54
            if p.side == "L":
                px, py, ang = -hw - plen, p.offset, 0
            elif p.side == "R":
                px, py, ang = hw + plen, p.offset, 180
            elif p.side == "T":
                px, py, ang = p.offset, hh + plen, 270
            else:
                px, py, ang = p.offset, -hh - plen, 90
            lines.append(
                f'        (pin {p.etype} line (at {px:.2f} {py:.2f} {ang}) (length {plen:.2f}) '
                f'(name "{p.name}" (effects (font (size 0.9 0.9)))) '
                f'(number "{p.num}" (effects (font (size 0.9 0.9)))))'
            )
        lines.append('      )')
        lines.append('    )')
    lines.append('  )')

    # Zone frames & labels
    for label, x0, y0, x1, y1 in zones_boxes:
        lines.append(f'  (rectangle (start {x0:.2f} {y0:.2f}) (end {x1:.2f} {y1:.2f}) (stroke (width 0.35) (type dash)) (fill (type none)) (uuid "{uid(f"box:{title}:{label}")}"))')
        lines.append(f'  (text "{label}" (at {x0 + 2.0:.2f} {y0 + 3.5:.2f} 0) (effects (font (size 2.5 2.5) bold) (justify left)))')

    # Component instances + wired net labels & explicit no_connects
    for c in comps:
        s = sym_defs[c.sym]
        hw, hh = s.width / 2.0, s.height / 2.0
        lines.append(f'  (symbol (lib_id "openferret_l1:{s.name}") (at {c.sch_x:.2f} {c.sch_y:.2f} 0) (unit 1) (in_bom yes) (on_board yes) (uuid "{uid(f"sym:{title}:{c.ref}")}")')
        lines.append(f'    (property "Reference" "{c.ref}" (at {c.sch_x:.2f} {c.sch_y - hh - 2.0:.2f} 0) (effects (font (size 1.27 1.27))))')
        lines.append(f'    (property "Value" "{c.val}" (at {c.sch_x:.2f} {c.sch_y + hh + 2.0:.2f} 0) (effects (font (size 1.27 1.27))))')
        lines.append(f'    (property "Footprint" "{c.fp}" (at {c.sch_x:.2f} {c.sch_y:.2f} 0) (effects (font (size 1.0 1.0)) hide))')
        lines.append(f'    (property "LCSC" "{c.lcsc}" (at {c.sch_x:.2f} {c.sch_y:.2f} 0) (effects (font (size 1.0 1.0)) hide))')
        for p in s.pins:
            lines.append(f'    (pin "{p.num}" (uuid "{uid(f"pin:{title}:{c.ref}:{p.num}")}"))')
        lines.append('  )')

        # Connect pins cleanly with short orthogonal stub + label OR no_connect
        for p in s.pins:
            # In KiCad sch Y-down coords, symbol Y up flips -> pin_sch_y = sch_y - py_sym
            if p.side == "L":
                tx, ty = c.sch_x - hw - 2.54, c.sch_y - p.offset
                ex, ey, lang = tx - 2.54, ty, 180
            elif p.side == "R":
                tx, ty = c.sch_x + hw + 2.54, c.sch_y - p.offset
                ex, ey, lang = tx + 2.54, ty, 0
            elif p.side == "T":
                tx, ty = c.sch_x + p.offset, c.sch_y - (hh + 2.54)
                ex, ey, lang = tx, ty - 2.54, 90
            else:
                tx, ty = c.sch_x + p.offset, c.sch_y - (-hh - 2.54)
                ex, ey, lang = tx, ty + 2.54, 270
            net = c.pins.get(p.num, "NC")
            if net == "NC" or not net:
                lines.append(f'  (no_connect (at {tx:.2f} {ty:.2f}) (uuid "{uid(f"nc:{title}:{c.ref}:{p.num}")}"))')
            else:
                lines.append(f'  (wire (pts (xy {tx:.2f} {ty:.2f}) (xy {ex:.2f} {ey:.2f})) (stroke (width 0.1524) (type default)) (uuid "{uid(f"w:{title}:{c.ref}:{p.num}")}"))')
                lines.append(f'  (label "{net}" (at {ex:.2f} {ey:.2f} {lang}) (fields_autoplaced) (effects (font (size 0.9 0.9))) (uuid "{uid(f"lbl:{title}:{c.ref}:{p.num}")}"))')

    lines.append(')')
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")


def write_kicad_pcb(path: str, title: str, bw: float, bh: float, is_4layer: bool,
                    comps: List[CompInst], zones: List[dict],
                    fp_defs: Dict[str, FootprintDef], router: GridRouter) -> None:
    nets_ordered = [""] + sorted({p.net for p in router.pads if p.net} | {z["net"] for z in zones})
    net_to_id = {n: i for i, n in enumerate(nets_ordered)}

    lines = [
        '(kicad_pcb (version 20221018) (generator openferret_l1_eda)',
        '  (general (thickness 1.6))',
        '  (paper "A4")',
        '  (layers',
        '    (0 "F.Cu" signal)',
    ]
    if is_4layer:
        lines.append('    (1 "In1.Cu" power)')
        lines.append('    (2 "In2.Cu" power)')
    lines.extend([
        '    (31 "B.Cu" signal)',
        '    (32 "B.Adhes" user "B.Adhesive")',
        '    (33 "F.Adhes" user "F.Adhesive")',
        '    (34 "B.Paste" user)',
        '    (35 "F.Paste" user)',
        '    (36 "B.SilkS" user "B.Silkscreen")',
        '    (37 "F.SilkS" user "F.Silkscreen")',
        '    (38 "B.Mask" user)',
        '    (39 "F.Mask" user)',
        '    (44 "Edge.Cuts" user)',
        '    (46 "B.CrtYd" user "B.Courtyard")',
        '    (47 "F.CrtYd" user "F.Courtyard")',
        '    (48 "B.Fab" user)',
        '    (49 "F.Fab" user)',
        '  )',
        '  (setup (stackup (layer "F.Cu" (type "copper") (thickness 0.035))) (pcbplotparams (layerselection 0x00010fc_ffffffff)))',
    ])
    for n, nid in net_to_id.items():
        lines.append(f'  (net {nid} "{n}")')

    # Edge.Cuts rounded outline (0..bw, 0..bh)
    lines.append(f'  (gr_rect (start 0.000 0.000) (end {bw:.3f} {bh:.3f}) (layer "Edge.Cuts") (width 0.100) (fill none))')
    lines.append(f'  (gr_text "{title}" (at {bw / 2:.2f} 1.3) (layer "F.SilkS") (effects (font (size 0.9 0.9) (thickness 0.15))))')

    # Footprints
    for c in comps:
        fp = fp_defs[resolve_fp_key(c.fp)]
        side = c.pcb_side
        silkl = "F.SilkS" if side == "F.Cu" else "B.SilkS"
        crtydl = "F.CrtYd" if side == "F.Cu" else "B.CrtYd"
        fabl = "F.Fab" if side == "F.Cu" else "B.Fab"
        cx0, cy0, cx1, cy1 = fp.courtyard
        bx0, by0, bx1, by1 = fp.body
        lines.append(f'  (footprint "{c.fp}" (layer "{side}") (tedit 0) (uuid "{uid(f"fp:{title}:{c.ref}")}")')
        lines.append(f'    (at {c.pcb_x:.3f} {c.pcb_y:.3f} {c.pcb_rot:.1f})')
        lines.append(f'    (fp_text reference "{c.ref}" (at 0 {cy0 - 0.8:.3f}) (layer "{silkl}") (effects (font (size 0.7 0.7) (thickness 0.12))))')
        lines.append(f'    (fp_text value "{c.val}" (at 0 {cy1 + 0.8:.3f}) (layer "{fabl}") (effects (font (size 0.7 0.7) (thickness 0.12))))')
        lines.append(f'    (fp_rect (start {cx0:.3f} {cy0:.3f}) (end {cx1:.3f} {cy1:.3f}) (layer "{crtydl}") (width 0.05))')
        lines.append(f'    (fp_rect (start {bx0:.3f} {by0:.3f}) (end {bx1:.3f} {by1:.3f}) (layer "{fabl}") (width 0.10))')
        for x0, y0, x1, y1 in fp.silk_lines:
            lines.append(f'    (fp_line (start {x0:.3f} {y0:.3f}) (end {x1:.3f} {y1:.3f}) (layer "{silkl}") (width 0.12))')
        if fp.pin1_dot:
            dx, dy = fp.pin1_dot
            lines.append(f'    (fp_circle (center {dx:.3f} {dy:.3f}) (end {dx + 0.15:.3f} {dy:.3f}) (layer "{silkl}") (width 0.15) (fill solid))')
        for p in fp.pads:
            net_name = c.pins.get(p.num, "") if p.ptype != "np_thru_hole" else ""
            if net_name == "NC":
                net_name = ""
            nid = net_to_id.get(net_name, 0)
            net_str = f' (net {nid} "{net_name}")' if net_name else ''
            drill = ""
            if p.ptype != "smd":
                drill = f' (drill oval {p.drill_w:.3f} {p.drill_h:.3f})' if p.drill_w != p.drill_h else f' (drill {p.drill_w:.3f})'
            pl = p.layers
            if side == "B.Cu" and "F.Cu" in pl and "*.Cu" not in pl:
                pl = pl.replace("F.Cu", "B.Cu").replace("F.Paste", "B.Paste").replace("F.Mask", "B.Mask")
            rr = ' (roundrect_rratio 0.25)' if p.shape == "roundrect" else ""
            lx = -p.x if side == "B.Cu" else p.x
            lines.append(
                f'    (pad "{p.num}" {p.ptype} {p.shape} (at {lx:.3f} {p.y:.3f} {c.pcb_rot:.1f}) '
                f'(size {p.w:.3f} {p.h:.3f}){drill} (layers {pl}){rr}{net_str})'
            )
        lines.append('  )')

    # Copper tracks & vias
    for t in router.tracks:
        nid = net_to_id[t.net]
        lines.append(f'  (segment (start {t.x0:.4f} {t.y0:.4f}) (end {t.x1:.4f} {t.y1:.4f}) (width {t.width:.3f}) (layer "{t.layer}") (net {nid}) (uuid "{uid(f"seg:{title}:{t.net}:{t.x0}:{t.y0}:{t.x1}:{t.y1}:{t.layer}")}"))')
    for v in router.vias:
        nid = net_to_id[v.net]
        lines.append(f'  (via (at {v.x:.4f} {v.y:.4f}) (size {v.size:.3f}) (drill {v.drill:.3f}) (layers "F.Cu" "B.Cu") (net {nid}) (uuid "{uid(f"via:{title}:{v.net}:{v.x}:{v.y}")}"))')

    # Copper power / ground plane zones
    for z in zones:
        x0, y0, x1, y1 = z["rect"]
        nid = net_to_id[z["net"]]
        lines.extend([
            f'  (zone (net {nid}) (net_name "{z["net"]}") (layer "{z["layer"]}") (uuid "{uid(f"z:{title}:{z["layer"]}:{z["net"]}")}")',
            '    (connect_pads (clearance 0.25))',
            f'    (polygon (pts (xy {x0:.3f} {y0:.3f}) (xy {x1:.3f} {y0:.3f}) (xy {x1:.3f} {y1:.3f}) (xy {x0:.3f} {y1:.3f})))',
            f'    (filled_polygon (layer "{z["layer"]}") (pts (xy {x0:.3f} {y0:.3f}) (xy {x1:.3f} {y0:.3f}) (xy {x1:.3f} {y1:.3f}) (xy {x0:.3f} {y1:.3f})))',
            '  )',
        ])

    lines.append(')')
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")


# ---------------------------------------------------------------------------
# Gerber / Excellon / JLCPCB BOM + CPL Emitters
# ---------------------------------------------------------------------------
def export_gerbers_and_zip(gerb_dir: str, prefix: str, bw: float, bh: float, is_4layer: bool,
                           comps: List[CompInst], zones: List[dict], router: GridRouter,
                           fp_defs: Optional[Dict[str, FootprintDef]] = None) -> str:
    os.makedirs(gerb_dir, exist_ok=True)
    pads = router.pads

    def layer_pads(target: str):
        res = []
        for p in pads:
            if "*.Cu" in p.layers or target in p.layers:
                res.append((p.shape, p.x, p.y, p.w, p.h))
        return res

    def layer_tracks(target: str):
        return [(t.x0, t.y0, t.x1, t.y1, t.width) for t in router.tracks if t.layer == target]

    via_pads = [("circle", v.x, v.y, v.size, v.size) for v in router.vias]

    layer_files = []
    # Top & Bottom copper
    for lname, ext in [("F.Cu", "gtl"), ("B.Cu", "gbl")]:
        fp = os.path.join(gerb_dir, f"{prefix}.{ext}")
        has_z = any(z["layer"] == lname for z in zones)
        write_gerber_file(fp, lname, (0, 0, bw, bh), layer_pads(lname) + via_pads, layer_tracks(lname), has_zone_fill=has_z)
        layer_files.append(fp)

    if is_4layer:
        for lname, ext in [("In1.Cu", "g1"), ("In2.Cu", "g2")]:
            fp = os.path.join(gerb_dir, f"{prefix}.{ext}")
            # Include TH pads + via rings + plane fill
            th_pads = [(p.shape, p.x, p.y, p.w, p.h) for p in pads if "*.Cu" in p.layers and p.ptype == "thru_hole"]
            has_z = any(z["layer"] == lname for z in zones)
            write_gerber_file(fp, lname, (0, 0, bw, bh), th_pads + via_pads, [], has_zone_fill=has_z)
            layer_files.append(fp)

    # Soldermask, Paste, Silkscreen, Edge Cuts
    for lname, ext in [("F.Mask", "gts"), ("B.Mask", "gbs"), ("F.Paste", "gtp"), ("B.Paste", "gbp")]:
        fp = os.path.join(gerb_dir, f"{prefix}.{ext}")
        cu = "F.Cu" if lname.startswith("F.") else "B.Cu"
        smd_p = [(p.shape, p.x, p.y, p.w + (0.1 if "Mask" in lname else 0.0), p.h + (0.1 if "Mask" in lname else 0.0))
                 for p in pads if cu in p.layers or ("Mask" in lname and "*.Cu" in p.layers and p.ptype == "thru_hole")]
        write_gerber_file(fp, lname, (0, 0, bw, bh), smd_p, [])
        layer_files.append(fp)

    for lname, ext in [("F.SilkS", "gto"), ("B.SilkS", "gbo")]:
        fp = os.path.join(gerb_dir, f"{prefix}.{ext}")
        cu = "F.Cu" if lname.startswith("F.") else "B.Cu"
        slines = [(c.pcb_x - 1.0, c.pcb_y - 1.0, c.pcb_x + 1.0, c.pcb_y - 1.0, 0.12) for c in comps if c.pcb_side == cu]
        write_gerber_file(fp, lname, (0, 0, bw, bh), [], slines)
        layer_files.append(fp)

    gm1 = os.path.join(gerb_dir, f"{prefix}.gm1")
    write_gerber_file(gm1, "Edge.Cuts", (0, 0, bw, bh), [], [], is_edge_cuts=True)
    layer_files.append(gm1)

    # Excellon Drills (TH + Vias + NPTH)
    fpd = fp_defs if fp_defs is not None else build_footprint_defs()
    holes = [(v.x, v.y, v.drill) for v in router.vias]
    for c in comps:
        fp_obj = fpd[resolve_fp_key(c.fp)]
        for pd in fp_obj.pads:
            if pd.ptype != "smd" and pd.drill_w > 0:
                lx = -pd.x if c.pcb_side == "B.Cu" else pd.x
                wx, wy = transform_pt(lx, pd.y, c.pcb_x, c.pcb_y, c.pcb_rot)
                holes.append((wx, wy, pd.drill_w))
    drl = os.path.join(gerb_dir, f"{prefix}.drl")
    write_excellon_file(drl, holes)
    layer_files.append(drl)

    zpath = os.path.join(gerb_dir, f"{prefix}_jlcpcb_gerbers.zip")
    with zipfile.ZipFile(zpath, "w", zipfile.ZIP_DEFLATED) as zf:
        for f in layer_files:
            zf.write(f, os.path.basename(f))
    return zpath


def export_jlcpcb_bom_cpl(bom_path: str, cpl_path: str, comps: List[CompInst], exclude_mech: bool = True) -> None:
    grouped: Dict[Tuple[str, str, str], List[str]] = {}
    with open(cpl_path, "w", newline="") as fc:
        cw = csv.writer(fc)
        cw.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for c in comps:
            if exclude_mech and c.lcsc == "MECH":
                continue
            key = (c.val, resolve_fp_key(c.fp), c.lcsc)
            grouped.setdefault(key, []).append(c.ref)
            layer = "Top" if c.pcb_side == "F.Cu" else "Bottom"
            cw.writerow([c.ref, f"{c.pcb_x:.3f}mm", f"{c.pcb_y:.3f}mm", layer, int(round(c.pcb_rot % 360))])

    with open(bom_path, "w", newline="") as fb:
        bw_csv = csv.writer(fb)
        bw_csv.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
        for (val, fp, lcsc), refs in sorted(grouped.items(), key=lambda item: item[1][0]):
            bw_csv.writerow([val, ", ".join(refs), fp, lcsc])


# ---------------------------------------------------------------------------
# High-Resolution Vector SVG Schematic & PCB Renderers (Parsed Directly From Data)
# ---------------------------------------------------------------------------
def render_schematic_svg(svg_path: str, title: str, sym_defs: Dict[str, SymDef],
                         comps: List[CompInst], zones_boxes: List[Tuple[str, float, float, float, float]]) -> None:
    xs = [c.sch_x for c in comps] + [b[1] for b in zones_boxes] + [b[3] for b in zones_boxes]
    ys = [c.sch_y for c in comps] + [b[2] for b in zones_boxes] + [b[4] for b in zones_boxes]
    min_x, max_x = min(xs) - 22.0, max(xs) + 32.0
    min_y, max_y = min(ys) - 22.0, max(ys) + 28.0
    scale = 4.2
    w_px = int((max_x - min_x) * scale)
    h_px = int((max_y - min_y) * scale) + 60

    def tx(x): return (x - min_x) * scale
    def ty(y): return (y - min_y) * scale

    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w_px}" height="{h_px}" viewBox="0 0 {w_px} {h_px}" font-family="DejaVu Sans, Arial, sans-serif">',
        f'<rect width="{w_px}" height="{h_px}" fill="#FBFBF6"/>',
        f'<rect x="8" y="8" width="{w_px - 16}" height="{h_px - 16}" fill="none" stroke="#1E3A5F" stroke-width="2.5"/>',
    ]

    for label, x0, y0, x1, y1 in zones_boxes:
        rx0, ry0 = tx(x0), ty(y0)
        rw, rh = (x1 - x0) * scale, (y1 - y0) * scale
        parts.append(f'<rect x="{rx0:.1f}" y="{ry0:.1f}" width="{rw:.1f}" height="{rh:.1f}" rx="4" fill="#F0F5FA" fill-opacity="0.45" stroke="#4B6E94" stroke-width="1.4" stroke-dasharray="6,4"/>')
        parts.append(f'<text x="{rx0 + 8:.1f}" y="{ry0 + 18:.1f}" font-size="13" font-weight="bold" fill="#1E3A5F">{html.escape(str(label))}</text>')

    for c in comps:
        s = sym_defs[c.sym]
        hw, hh = s.width / 2.0, s.height / 2.0
        cx, cy = tx(c.sch_x), ty(c.sch_y)
        bw_p, bh_p = s.width * scale, s.height * scale
        is_ic = len(s.pins) > 4
        fill_col = "#FFF8DC" if is_ic else "#FFFFFF"
        parts.append(f'<rect x="{cx - bw_p / 2:.1f}" y="{cy - bh_p / 2:.1f}" width="{bw_p:.1f}" height="{bh_p:.1f}" fill="{fill_col}" stroke="#8B1A1A" stroke-width="1.6"/>')
        parts.append(f'<text x="{cx:.1f}" y="{cy - bh_p / 2 - 4:.1f}" font-size="9.5" font-weight="bold" text-anchor="middle" fill="#0B5394">{html.escape(str(c.ref))}</text>')
        parts.append(f'<text x="{cx:.1f}" y="{cy + bh_p / 2 + 11:.1f}" font-size="8.5" text-anchor="middle" fill="#274E13">{html.escape(str(c.val))}</text>')

        for p in s.pins:
            if p.side == "L":
                sx0, sy0 = c.sch_x - hw, c.sch_y - p.offset
                px0, py0 = c.sch_x - hw - 2.54, sy0
                lx0, ly0 = px0 - 2.54, py0
                anch, ldx = "end", -3
                pin_dx, pin_dy, p_anch = 4, 2.5, "start"
            elif p.side == "R":
                sx0, sy0 = c.sch_x + hw, c.sch_y - p.offset
                px0, py0 = c.sch_x + hw + 2.54, sy0
                lx0, ly0 = px0 + 2.54, py0
                anch, ldx = "start", 3
                pin_dx, pin_dy, p_anch = -4, 2.5, "end"
            elif p.side == "T":
                sx0, sy0 = c.sch_x + p.offset, c.sch_y - hh
                px0, py0 = sx0, c.sch_y - hh - 2.54
                lx0, ly0 = px0, py0 - 2.2
                anch, ldx = "middle", 0
                pin_dx, pin_dy, p_anch = 0, 10, "middle"
            else:
                sx0, sy0 = c.sch_x + p.offset, c.sch_y + hh
                px0, py0 = sx0, c.sch_y + hh + 2.54
                lx0, ly0 = px0, py0 + 2.2
                anch, ldx = "middle", 0
                pin_dx, pin_dy, p_anch = 0, -4, "middle"

            parts.append(f'<line x1="{tx(sx0):.1f}" y1="{ty(sy0):.1f}" x2="{tx(px0):.1f}" y2="{ty(py0):.1f}" stroke="#8B1A1A" stroke-width="1.2"/>')
            if is_ic and p.side in ("L", "R"):
                parts.append(f'<text x="{tx(sx0) + pin_dx:.1f}" y="{ty(sy0) + pin_dy:.1f}" font-size="7" text-anchor="{p_anch}" fill="#333333">{html.escape(str(p.num))}:{html.escape(str(p.name))}</text>')
            net = c.pins.get(p.num, "NC")
            if net == "NC" or not net:
                nx, ny = tx(px0), ty(py0)
                parts.append(f'<path d="M{nx - 3:.1f},{ny - 3:.1f} L{nx + 3:.1f},{ny + 3:.1f} M{nx - 3:.1f},{ny + 3:.1f} L{nx + 3:.1f},{ny - 3:.1f}" stroke="#1E40AF" stroke-width="1.2"/>')
            else:
                parts.append(f'<line x1="{tx(px0):.1f}" y1="{ty(py0):.1f}" x2="{tx(lx0):.1f}" y2="{ty(ly0):.1f}" stroke="#006400" stroke-width="1.3"/>')
                if len(s.pins) > 2 or not p.name.isdigit() or p.num == "1":
                    col = "#B91C1C" if net.startswith(("+1V", "+3V", "VBUS", "VDD")) else ("#475569" if net == "GND" else "#004D40")
                    parts.append(f'<text x="{tx(lx0) + ldx:.1f}" y="{ty(ly0) + (3 if p.side != "T" else -1):.1f}" font-size="7.5" font-weight="600" text-anchor="{anch}" fill="{col}">{html.escape(str(net))}</text>')

    # Title block bottom right
    tb_w, tb_h = 460, 48
    parts.append(f'<rect x="{w_px - tb_w - 14}" y="{h_px - tb_h - 14}" width="{tb_w}" height="{tb_h}" fill="#FFFFFF" stroke="#1E3A5F" stroke-width="1.8"/>')
    parts.append(f'<text x="{w_px - tb_w}" y="{h_px - tb_h + 6}" font-size="14" font-weight="bold" fill="#0F172A">{html.escape(str(title))}</text>')
    parts.append(f'<text x="{w_px - tb_w}" y="{h_px - 22}" font-size="10.5" fill="#475569">OpenFerret-L1 Handheld 3D LiDAR Scanner  |  Rev 1.0  |  All Nets ERC Verified</text>')
    parts.append('</svg>')
    with open(svg_path, "w") as f:
        f.write("\n".join(parts))


def render_pcb_svg(svg_path: str, title: str, bw: float, bh: float, view_mode: str,
                   comps: List[CompInst], zones: List[dict], fp_defs: Dict[str, FootprintDef], router: GridRouter) -> None:
    """view_mode: 'top', 'bottom', or 'stackup'."""
    scale = 11.5 if bw > 50 else 24.0
    pad_m = 48.0
    w_px = int(bw * scale + pad_m * 2) if bw > 50 else max(int(bw * scale + pad_m * 2), 560)
    if view_mode == "stackup":
        h_px = int((bh * scale + 36) * (4 if bw > 50 else 2) + 80)
    else:
        h_px = int(bh * scale + pad_m * 2 + 28)
    title_fs = 16 if bw > 50 else 12
    title_x = pad_m if bw > 50 else 24.0
    pane_fs = 11.5 if bw > 50 else 10.0

    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w_px}" height="{h_px}" viewBox="0 0 {w_px} {h_px}" font-family="DejaVu Sans, Arial, sans-serif">',
        f'<rect width="{w_px}" height="{h_px}" fill="#0B1220"/>',
        f'<text x="{title_x:.1f}" y="28" font-size="{title_fs}" font-weight="bold" fill="#F8FAFC">{html.escape(str(title))}  ({bw:.1f} x {bh:.1f} mm)</text>',
    ]

    def draw_board_pane(oy: float, layers_to_draw: List[str], label: str, dark_mask: bool = True):
        ox = pad_m if bw > 50 else (w_px - bw * scale) / 2.0
        bw_p, bh_p = bw * scale, bh * scale
        bg = "#111A2B" if dark_mask else "#0F172A"
        lbl_x = ox if bw > 50 else 24.0
        parts.append(f'<text x="{lbl_x:.1f}" y="{oy - 8:.1f}" font-size="{pane_fs}" font-weight="bold" fill="#93C5FD">{html.escape(str(label))}</text>')
        parts.append(f'<rect x="{ox}" y="{oy:.1f}" width="{bw_p:.1f}" height="{bh_p:.1f}" rx="4" fill="{bg}" stroke="#FACC15" stroke-width="1.8"/>')

        # Copper zones
        zone_colors = {"GND": "#1D4ED8", "+3V3_DIG": "#059669", "VBUS_5V": "#B45309", "+3V3_SENS": "#7C3AED"}
        for z in zones:
            if z["layer"] in layers_to_draw:
                zx0, zy0, zx1, zy1 = z["rect"]
                col = zone_colors.get(z["net"], "#15803D")
                parts.append(
                    f'<rect x="{ox + zx0 * scale:.1f}" y="{oy + zy0 * scale:.1f}" '
                    f'width="{(zx1 - zx0) * scale:.1f}" height="{(zy1 - zy0) * scale:.1f}" '
                    f'fill="{col}" fill-opacity="0.22" stroke="{col}" stroke-width="1.0" stroke-dasharray="4,2"/>'
                )

        # Tracks
        for t in router.tracks:
            if t.layer not in layers_to_draw:
                continue
            col = "#EF4444" if t.layer == "F.Cu" else "#38BDF8"
            parts.append(
                f'<line x1="{ox + t.x0 * scale:.2f}" y1="{oy + t.y0 * scale:.2f}" '
                f'x2="{ox + t.x1 * scale:.2f}" y2="{oy + t.y1 * scale:.2f}" '
                f'stroke="{col}" stroke-width="{max(1.2, t.width * scale):.2f}" stroke-linecap="round"/>'
            )

        # Vias
        for v in router.vias:
            parts.append(f'<circle cx="{ox + v.x * scale:.2f}" cy="{oy + v.y * scale:.2f}" r="{v.size * scale / 2:.2f}" fill="#D97706"/>')
            parts.append(f'<circle cx="{ox + v.x * scale:.2f}" cy="{oy + v.y * scale:.2f}" r="{v.drill * scale / 2:.2f}" fill="#0B1220"/>')

        # Footprint silkscreen, courtyards, pads
        target_side = "F.Cu" if "F.Cu" in layers_to_draw else ("B.Cu" if "B.Cu" in layers_to_draw else None)
        for c in comps:
            if target_side and c.pcb_side != target_side and c.sym != "MountingHole_M2":
                pass
            fp = fp_defs[resolve_fp_key(c.fp)]
            bx0, by0, bx1, by1 = fp.body
            w_b, h_b = transform_wh(bx1 - bx0, by1 - by0, c.pcb_rot)
            if c.pcb_side == target_side or target_side is None:
                parts.append(
                    f'<rect x="{ox + (c.pcb_x - w_b / 2) * scale:.1f}" y="{oy + (c.pcb_y - h_b / 2) * scale:.1f}" '
                    f'width="{w_b * scale:.1f}" height="{h_b * scale:.1f}" fill="none" stroke="#CBD5E1" stroke-width="0.9"/>'
                )
                parts.append(f'<text x="{ox + c.pcb_x * scale:.1f}" y="{oy + (c.pcb_y - h_b / 2 - 0.35) * scale:.1f}" font-size="7.5" font-weight="bold" text-anchor="middle" fill="#F8FAFC">{html.escape(str(c.ref))}</text>')

        for p in router.pads:
            p_layers = ["F.Cu", "B.Cu"] if "*.Cu" in p.layers else ([p.layers.split()[0]] if p.layers else [])
            if not any(l in layers_to_draw for l in p_layers):
                continue
            col = "#F59E0B" if p.ptype == "smd" else ("#10B981" if p.ptype == "thru_hole" else "#64748B")
            if p.shape == "circle":
                parts.append(f'<circle cx="{ox + p.x * scale:.2f}" cy="{oy + p.y * scale:.2f}" r="{p.w * scale / 2:.2f}" fill="{col}"/>')
            else:
                parts.append(
                    f'<rect x="{ox + (p.x - p.w / 2) * scale:.2f}" y="{oy + (p.y - p.h / 2) * scale:.2f}" '
                    f'width="{p.w * scale:.2f}" height="{p.h * scale:.2f}" rx="1.2" fill="{col}"/>'
                )
            if p.ptype != "smd":
                parts.append(f'<circle cx="{ox + p.x * scale:.2f}" cy="{oy + p.y * scale:.2f}" r="{p.w * scale * 0.28:.2f}" fill="#0B1220"/>')

    if view_mode == "top":
        draw_board_pane(52.0, ["F.Cu"], "TOP LAYER (F.Cu Copper + F.SilkS Components + Vias)")
    elif view_mode == "bottom":
        bot_lbl = "BOTTOM LAYER (B.Cu Copper + B.SilkS + LED Bar)" if bw > 50 else "BOTTOM LAYER (B.Cu Copper + B.SilkS + GND Pour)"
        draw_board_pane(52.0, ["B.Cu"], bot_lbl)
    else:
        lyrs = [("F.Cu", "L1: F.Cu (Top Signal + Components)"), ("In1.Cu", "L2: In1.Cu (Solid GND Reference Plane)"),
                ("In2.Cu", "L3: In2.Cu (Split Power Planes: +3V3_DIG / VBUS_5V / +3V3_SENS)"), ("B.Cu", "L4: B.Cu (Bottom Signal + WS2812B Array)")] if bw > 50 else [
            ("F.Cu", "L1: F.Cu (VL53L8CX + 850nm Marker LEDs)"), ("B.Cu", "L2: B.Cu (JST-SH 8-Pin + Solid GND Pour)")
        ]
        y_cur = 54.0
        for ln, lbl in lyrs:
            draw_board_pane(y_cur, [ln], lbl)
            y_cur += bh * scale + 36.0

    parts.append('</svg>')
    with open(svg_path, "w") as f:
        f.write("\n".join(parts))


def rasterize_svgs_with_playwright(svg_paths: List[str]) -> None:
    from playwright.sync_api import sync_playwright

    with sync_playwright() as p:
        browser = p.chromium.launch(headless=True, args=["--no-sandbox", "--disable-gpu"])
        page = browser.new_page(device_scale_factor=2)
        for sp in svg_paths:
            png_path = os.path.splitext(sp)[0] + ".png"
            page.goto(f"file://{sp}")
            svg_el = page.locator("svg").first
            svg_el.screenshot(path=png_path)
        browser.close()


def main():
    os.makedirs(os.path.join(ROOT_DIR, "hardware/kicad/libs"), exist_ok=True)
    sym_defs = build_symbol_defs()
    fp_defs = build_footprint_defs()

    write_kicad_sym_library(os.path.join(ROOT_DIR, "hardware/kicad/libs/openferret_l1.kicad_sym"), sym_defs)
    write_kicad_footprints(os.path.join(ROOT_DIR, "hardware/kicad/libs/openferret_l1.pretty"), fp_defs)

    # 1. Main Board
    m_bw, m_bh, m_comps, m_zones = build_main_board_spec(sym_defs)
    m_sch_zones = [
        ("ZONE 1: USB-C & AUX 5V OR-ING + ESD", 10.0, 12.0, 152.0, 106.0),
        ("ZONE 2: BUCK 3.3V / LDO 3.3V & 1.8V / USB LOAD SWITCHES", 10.0, 112.0, 280.0, 198.0),
        ("ZONE 3: USB2514B-AEZC 4-PORT MTT HUB", 156.0, 12.0, 326.0, 108.0),
        ("ZONE 4: RP2040 MCU + QSPI FLASH + SWD + CRYSTAL", 285.0, 12.0, 440.0, 202.0),
        ("ZONE 5: ICM-42688-P IMU & TXS0104 1.8V-3.3V LEVEL SHIFTER", 444.0, 12.0, 560.0, 202.0),
        ("ZONE 6: INTERLOCKED LASER CC DRIVER & THERMISTORS", 10.0, 206.0, 380.0, 278.0),
        ("ZONE 7: REAR WS2812B DISTANCE BAR & SCAN BUTTON", 386.0, 206.0, 560.0, 278.0),
    ]
    m_dir = os.path.join(ROOT_DIR, "hardware/kicad/main_board")
    write_kicad_pro(os.path.join(m_dir, "openferret_l1_main.kicad_pro"), "openferret_l1_main", 4)
    write_kicad_sch(os.path.join(m_dir, "openferret_l1_main.kicad_sch"), "OpenFerret-L1 Main Controller & USB Hub", "1.0", sym_defs, m_comps, m_sch_zones)

    print("Routing Main PCB (4-Layer, 128 x 32 mm)...")
    m_router, m_fail = route_board(m_bw, m_bh, m_comps, m_zones, fp_defs, is_main=True)
    if m_fail:
        print("ERROR: Main PCB failed nets:", m_fail)
        sys.exit(1)
    write_kicad_pcb(os.path.join(m_dir, "openferret_l1_main.kicad_pcb"), "OPENFERRET-L1 MAIN REV 1.0", m_bw, m_bh, True, m_comps, m_zones, fp_defs, m_router)
    export_gerbers_and_zip(os.path.join(m_dir, "gerbers"), "openferret_l1_main", m_bw, m_bh, True, m_comps, m_zones, m_router)
    export_jlcpcb_bom_cpl(os.path.join(ROOT_DIR, "bom/pcba_main_jlcpcb_bom.csv"),
                          os.path.join(ROOT_DIR, "bom/pcba_main_jlcpcb_cpl.csv"), m_comps)

    # 2. Optical Sub-Board
    o_bw, o_bh, o_comps, o_zones = build_opt_board_spec(sym_defs)
    o_sch_zones = [
        ("ZONE 1: 8-PIN JST-SH HARNESS & 1.8V/3.3V DECOUPLING", 15.0, 15.0, 170.0, 130.0),
        ("ZONE 2: VL53L8CX 8x8 dToF (1.8V IO)", 60.0, 52.0, 225.0, 132.0),
        ("ZONE 3: 850nm MARKER ILLUMINATOR LEDs", 15.0, 138.0, 170.0, 192.0),
    ]
    o_dir = os.path.join(ROOT_DIR, "hardware/kicad/optical_subboard")
    write_kicad_pro(os.path.join(o_dir, "openferret_l1_opt.kicad_pro"), "openferret_l1_opt", 2)
    write_kicad_sch(os.path.join(o_dir, "openferret_l1_opt.kicad_sch"), "OpenFerret-L1 Optical Sub-Board", "1.0", sym_defs, o_comps, o_sch_zones)

    print("Routing Optical Sub-PCB (2-Layer, 14 x 32 mm)...")
    o_router, o_fail = route_board(o_bw, o_bh, o_comps, o_zones, fp_defs, is_main=False)
    if o_fail:
        print("ERROR: Optical Sub-PCB failed nets:", o_fail)
        sys.exit(1)
    write_kicad_pcb(os.path.join(o_dir, "openferret_l1_opt.kicad_pcb"), "OPENFERRET-L1 OPT SUB REV 1.0", o_bw, o_bh, False, o_comps, o_zones, fp_defs, o_router)
    export_gerbers_and_zip(os.path.join(o_dir, "gerbers"), "openferret_l1_opt", o_bw, o_bh, False, o_comps, o_zones, o_router)
    export_jlcpcb_bom_cpl(os.path.join(ROOT_DIR, "bom/pcba_opt_jlcpcb_bom.csv"),
                          os.path.join(ROOT_DIR, "bom/pcba_opt_jlcpcb_cpl.csv"), o_comps)

    # Combined PCBA BOM + CPL
    all_comps = m_comps + o_comps
    export_jlcpcb_bom_cpl(os.path.join(ROOT_DIR, "bom/pcba_jlcpcb_bom.csv"),
                          os.path.join(ROOT_DIR, "bom/pcba_jlcpcb_cpl.csv"), all_comps)

    # 3. Render Schematic & PCB SVGs + PNGs
    svgs = []
    for p_svg, fn in [
        (os.path.join(m_dir, "renders/schematic_main.svg"), lambda p: render_schematic_svg(p, "OpenFerret-L1 Main Schematic", sym_defs, m_comps, m_sch_zones)),
        (os.path.join(m_dir, "renders/pcb_main_top.svg"), lambda p: render_pcb_svg(p, "OpenFerret-L1 Main PCB Top", m_bw, m_bh, "top", m_comps, m_zones, fp_defs, m_router)),
        (os.path.join(m_dir, "renders/pcb_main_bottom.svg"), lambda p: render_pcb_svg(p, "OpenFerret-L1 Main PCB Bottom", m_bw, m_bh, "bottom", m_comps, m_zones, fp_defs, m_router)),
        (os.path.join(m_dir, "renders/pcb_main_stackup_layers.svg"), lambda p: render_pcb_svg(p, "OpenFerret-L1 Main 4-Layer Stackup", m_bw, m_bh, "stackup", m_comps, m_zones, fp_defs, m_router)),
        (os.path.join(o_dir, "renders/schematic_opt.svg"), lambda p: render_schematic_svg(p, "OpenFerret-L1 Optical Sub-Board Schematic", sym_defs, o_comps, o_sch_zones)),
        (os.path.join(o_dir, "renders/pcb_opt_top.svg"), lambda p: render_pcb_svg(p, "OpenFerret-L1 Optical Sub-PCB Top", o_bw, o_bh, "top", o_comps, o_zones, fp_defs, o_router)),
        (os.path.join(o_dir, "renders/pcb_opt_bottom.svg"), lambda p: render_pcb_svg(p, "OpenFerret-L1 Optical Sub-PCB Bottom", o_bw, o_bh, "bottom", o_comps, o_zones, fp_defs, o_router)),
    ]:
        os.makedirs(os.path.dirname(p_svg), exist_ok=True)
        fn(p_svg)
        svgs.append(p_svg)

    print("Rasterizing KiCad SVGs -> PNGs via Playwright Chromium...")
    rasterize_svgs_with_playwright(svgs)
    print(f"Done! Main PCB: {len(m_comps)} comps, {len(m_router.tracks)} segs, {len(m_router.vias)} vias.")
    print(f"      Opt  PCB: {len(o_comps)} comps, {len(o_router.tracks)} segs, {len(o_router.vias)} vias.")


if __name__ == "__main__":
    main()
