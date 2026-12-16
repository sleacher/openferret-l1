#!/usr/bin/env python3
"""Shared KiCad 7 library definitions, S-expression parser, Gerber/Excellon writers,
and SVG renderers for OpenFerret-L1."""

from __future__ import annotations
import math
import os
import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


# ---------------------------------------------------------------------------
# Symbol Definitions (KiCad 7 .kicad_sym)
# ---------------------------------------------------------------------------
@dataclass
class SymPin:
    num: str
    name: str
    etype: str  # power_in, power_out, input, output, bidirectional, passive, no_connect
    side: str   # L, R, T, B
    offset: float  # coordinate along axis


@dataclass
class SymDef:
    name: str
    ref_prefix: str
    value: str
    mpn: str
    lcsc: str
    footprint: str
    width: float
    height: float
    pins: List[SymPin] = field(default_factory=list)
    description: str = ""


def _make_ic_pins(left, right, top=None, bottom=None, step=2.54):
    pins: List[SymPin] = []
    top = top or []
    bottom = bottom or []
    nl, nr = len(left), len(right)
    nt, nb = len(top), len(bottom)
    h_span = max(max(nl, nr) + 1, 4) * step
    w_span = max(max(nt, nb) + 2, 6) * step
    # snap to 2.54mm grid
    half_h = math.ceil((h_span / 2.0) / step) * step
    half_w = math.ceil((w_span / 2.0) / step) * step
    for i, (num, name, et) in enumerate(left):
        y = half_h - (i + 1) * step
        pins.append(SymPin(str(num), name, et, "L", y))
    for i, (num, name, et) in enumerate(right):
        y = half_h - (i + 1) * step
        pins.append(SymPin(str(num), name, et, "R", y))
    for i, (num, name, et) in enumerate(top):
        x = -half_w + (i + 1) * step
        pins.append(SymPin(str(num), name, et, "T", x))
    for i, (num, name, et) in enumerate(bottom):
        x = -half_w + (i + 1) * step
        pins.append(SymPin(str(num), name, et, "B", x))
    return half_w * 2.0, half_h * 2.0, pins


def build_symbol_defs() -> Dict[str, SymDef]:
    defs: Dict[str, SymDef] = {}

    def add_ic(name, prefix, val, mpn, lcsc, fp, left, right, top=None, bottom=None, desc=""):
        w, h, pins = _make_ic_pins(left, right, top, bottom)
        defs[name] = SymDef(name, prefix, val, mpn, lcsc, fp, w, h, pins, desc)

    # U1: USB2514B-AEZC (37 pins: 1..36 + 37 EP)
    add_ic(
        "USB2514B-AEZC", "U", "USB2514B-AEZC", "USB2514B-AEZC-TR", "C16251",
        "openferret_l1:TQFN-36-EP_6x6_P0.5",
        left=[
            (30, "USBDM_UP", "bidirectional"), (31, "USBDP_UP", "bidirectional"),
            (27, "VBUS_DET", "input"), (26, "RESET_N", "input"),
            (33, "XTALIN", "input"), (32, "XTALOUT", "output"),
            (22, "SDA/NON_REM1", "bidirectional"), (24, "SCL/CFG_SEL0", "input"),
            (25, "CFG_SEL1", "input"), (28, "LOCAL_PWR/NON_REM0", "input"),
            (35, "RBIAS", "passive"), (34, "PLLFILT", "passive"),
            (14, "CRFILT", "passive"), (11, "TEST", "input"),
        ],
        right=[
            (1, "USBDM_DN1", "bidirectional"), (2, "USBDP_DN1", "bidirectional"),
            (3, "USBDM_DN2", "bidirectional"), (4, "USBDP_DN2", "bidirectional"),
            (6, "USBDM_DN3", "bidirectional"), (7, "USBDP_DN3", "bidirectional"),
            (8, "USBDM_DN4", "bidirectional"), (9, "USBDP_DN4", "bidirectional"),
            (12, "PRTPWR1", "output"), (13, "OCS_N1", "input"),
            (16, "PRTPWR2", "output"), (17, "OCS_N2", "input"),
            (18, "PRTPWR3", "output"), (19, "OCS_N3", "input"),
            (20, "PRTPWR4", "output"), (21, "OCS_N4", "input"),
        ],
        top=[
            (5, "VDDA33_1", "power_in"), (10, "VDDA33_2", "power_in"),
            (29, "VDDA33_3", "power_in"), (36, "VDDA33_4", "power_in"),
            (15, "VDD33_1", "power_in"), (23, "VDD33_2", "power_in"),
        ],
        bottom=[(37, "EP_GND", "power_in")],
        desc="4-Port High-Speed USB 2.0 Multi-TT Hub"
    )

    # U2: RP2040 (57 pins: 1..56 + 57 EP)
    add_ic(
        "RP2040", "U", "RP2040", "RP2040", "C2040",
        "openferret_l1:QFN-56-EP_7x7_P0.4",
        left=[
            (20, "XIN", "input"), (21, "XOUT", "output"),
            (26, "RUN", "input"), (19, "TESTEN", "input"),
            (24, "SWCLK", "input"), (25, "SWDIO", "bidirectional"),
            (46, "USB_DM", "bidirectional"), (47, "USB_DP", "bidirectional"),
            (56, "QSPI_SS", "bidirectional"), (52, "QSPI_SCLK", "output"),
            (53, "QSPI_SD0", "bidirectional"), (55, "QSPI_SD1", "bidirectional"),
            (54, "QSPI_SD2", "bidirectional"), (51, "QSPI_SD3", "bidirectional"),
        ],
        right=[
            (2, "GPIO0", "bidirectional"), (3, "GPIO1", "bidirectional"),
            (4, "GPIO2", "bidirectional"), (5, "GPIO3", "bidirectional"),
            (6, "GPIO4", "bidirectional"), (7, "GPIO5", "bidirectional"),
            (8, "GPIO6", "bidirectional"), (9, "GPIO7", "bidirectional"),
            (11, "GPIO8", "bidirectional"), (12, "GPIO9", "bidirectional"),
            (13, "GPIO10", "bidirectional"), (14, "GPIO11", "bidirectional"),
            (15, "GPIO12", "bidirectional"), (16, "GPIO13", "bidirectional"),
            (17, "GPIO14", "bidirectional"), (18, "GPIO15", "bidirectional"),
            (27, "GPIO16", "bidirectional"), (28, "GPIO17", "bidirectional"),
            (29, "GPIO18", "bidirectional"), (30, "GPIO19", "bidirectional"),
            (31, "GPIO20", "bidirectional"), (32, "GPIO21", "bidirectional"),
            (34, "GPIO22", "bidirectional"), (35, "GPIO23", "bidirectional"),
            (36, "GPIO24", "bidirectional"), (37, "GPIO25", "bidirectional"),
            (38, "GPIO26_ADC0", "bidirectional"), (39, "GPIO27_ADC1", "bidirectional"),
            (40, "GPIO28_ADC2", "bidirectional"), (41, "GPIO29_ADC3", "bidirectional"),
        ],
        top=[
            (1, "IOVDD_1", "power_in"), (10, "IOVDD_2", "power_in"),
            (22, "IOVDD_3", "power_in"), (33, "IOVDD_4", "power_in"),
            (42, "IOVDD_5", "power_in"), (49, "IOVDD_6", "power_in"),
            (48, "USB_VDD", "power_in"), (43, "ADC_AVDD", "power_in"),
            (44, "VREG_VIN", "power_in"), (45, "VREG_VOUT", "power_out"),
            (23, "DVDD_1", "power_in"), (50, "DVDD_2", "power_in"),
        ],
        bottom=[(57, "GND", "power_in")],
        desc="Dual-Core Cortex-M0+ Microcontroller"
    )

    # U3: W25Q128JVSIQ
    add_ic(
        "W25Q128JVSIQ", "U", "W25Q128JVSIQ", "W25Q128JVSIQ", "C97521",
        "openferret_l1:SOIC-8_3.9x4.9_P1.27",
        left=[(1, "/CS", "input"), (6, "CLK", "input"), (5, "DI_IO0", "bidirectional"), (2, "DO_IO1", "bidirectional")],
        right=[(3, "/WP_IO2", "bidirectional"), (7, "/HOLD_IO3", "bidirectional")],
        top=[(8, "VCC", "power_in")],
        bottom=[(4, "GND", "power_in")],
        desc="128Mbit Quad-SPI NOR Flash"
    )

    # U4: ICM-42688-P
    add_ic(
        "ICM-42688-P", "U", "ICM-42688-P", "ICM-42688-P", "C1850418",
        "openferret_l1:LGA-14_2.5x3.0_P0.5",
        left=[(12, "AP_CS", "input"), (13, "AP_SCLK", "input"), (14, "AP_SDI", "input"), (1, "AP_SDO", "output"),
              (4, "INT1", "output"), (9, "INT2_FSYNC", "bidirectional")],
        right=[(2, "RESV_2", "no_connect"), (3, "RESV_3", "no_connect"), (7, "RESV_GND", "passive"),
               (10, "RESV_10", "no_connect"), (11, "RESV_11", "no_connect")],
        top=[(8, "VDD", "power_in"), (5, "VDDIO", "power_in")],
        bottom=[(6, "GND", "power_in")],
        desc="6-Axis Low-Noise IMU with FSYNC"
    )

    # U5: TXS0104EPWR
    add_ic(
        "TXS0104EPWR", "U", "TXS0104EPWR", "TXS0104EPWR", "C44955",
        "openferret_l1:TSSOP-14_4.4x5.0_P0.65",
        left=[(2, "A1", "bidirectional"), (3, "A2", "bidirectional"), (4, "A3", "bidirectional"), (5, "A4", "bidirectional"),
              (8, "OE", "input"), (6, "NC1", "no_connect")],
        right=[(13, "B1", "bidirectional"), (12, "B2", "bidirectional"), (11, "B3", "bidirectional"), (10, "B4", "bidirectional"),
               (9, "NC2", "no_connect")],
        top=[(1, "VCCA_1V8", "power_in"), (14, "VCCB_3V3", "power_in")],
        bottom=[(7, "GND", "power_in")],
        desc="4-Bit Bidirectional 1.8V-3.3V Level Shifter"
    )

    # U6: TLV62569DBVR
    add_ic(
        "TLV62569DBVR", "U", "TLV62569DBVR", "TLV62569DBVR", "C141836",
        "openferret_l1:SOT-23-5",
        left=[(4, "VIN", "power_in"), (1, "EN", "input")],
        right=[(3, "SW", "power_out"), (5, "FB", "input")],
        bottom=[(2, "GND", "power_in")],
        desc="2A High-Efficiency Synchronous Buck Converter"
    )

    # U7 / U8: AP2112K LDOs
    for suffix, rail, lcsc in [("3.3", "AP2112K-3.3TRG1", "C51118"), ("1.8", "AP2112K-1.8TRG1", "C176944")]:
        add_ic(
            rail, "U", rail, rail, lcsc,
            "openferret_l1:SOT-23-5",
            left=[(1, "VIN", "power_in"), (3, "EN", "input")],
            right=[(5, "VOUT", "power_out"), (4, "NC", "no_connect")],
            bottom=[(2, "GND", "power_in")],
            desc=f"600mA Low-Noise {suffix}V LDO"
        )

    # U11..U14: SY6280AAC
    add_ic(
        "SY6280AAC", "U", "SY6280AAC", "SY6280AAC", "C55136",
        "openferret_l1:SOT-23-5",
        left=[(5, "IN", "power_in"), (4, "EN", "input")],
        right=[(1, "OUT", "power_out"), (3, "ISET", "passive")],
        bottom=[(2, "GND", "power_in")],
        desc="Current-Limited USB Power Distribution Switch"
    )

    # U9: SN74LVC1G08DBVR
    add_ic(
        "SN74LVC1G08DBVR", "U", "SN74LVC1G08", "SN74LVC1G08DBVR", "C7666",
        "openferret_l1:SOT-23-5",
        left=[(1, "A", "input"), (2, "B", "input")],
        right=[(4, "Y", "output")],
        top=[(5, "VCC", "power_in")],
        bottom=[(3, "GND", "power_in")],
        desc="Single 2-Input Positive AND Gate"
    )

    # U10: LMV321IDBVR
    add_ic(
        "LMV321IDBVR", "U", "LMV321IDBVR", "LMV321IDBVR", "C7972",
        "openferret_l1:SOT-23-5",
        left=[(1, "IN+", "input"), (3, "IN-", "input")],
        right=[(4, "OUT", "output")],
        top=[(5, "VCC+", "power_in")],
        bottom=[(2, "GND", "power_in")],
        desc="Low-Voltage Rail-to-Rail Op-Amp"
    )

    # U101: VL53L8CXV0GC/1 (Optical LGA-16 + B4 thermal pad)
    add_ic(
        "VL53L8CX", "U", "VL53L8CX", "VL53L8CXV0GC/1", "VL53L8CXV0GC/1",
        "openferret_l1:ST_VL53L8CX_LGA16",
        left=[("A4", "SDA", "bidirectional"), ("A5", "SCL", "input"), ("A2", "LPn", "input"),
              ("A1", "GPIO1_INT", "output"), ("B1", "GPIO2_SYNC", "bidirectional")],
        right=[("C1", "SPI_I2C_N", "input"), ("C2", "NCS", "input"), ("C5", "MISO", "no_connect")],
        top=[("C4", "AVDD_3V3", "power_in"), ("B7", "CORE_1V8", "power_in"), ("A3", "IOVDD_1V8", "power_in")],
        bottom=[("C3", "GND1", "power_in"), ("C7", "GND2", "power_in"), ("B4", "THERMALPAD", "power_in"),
                ("A6", "RSVD1", "power_in"), ("A7", "RSVD2", "power_in"), ("C6", "RSVD3", "power_in")],
        desc="8x8 Multizone 940nm dToF Ranging Sensor"
    )

    # Q1, Q2: AO3400A (1=G, 2=S, 3=D)
    add_ic(
        "AO3400A", "Q", "AO3400A", "AO3400A", "C20917",
        "openferret_l1:SOT-23",
        left=[(1, "G", "input")],
        right=[(3, "D", "passive")],
        bottom=[(2, "S", "passive")],
        desc="N-Channel Logic-Level MOSFET 30V 5.8A"
    )

    # D1: USBLC6-2SC6
    add_ic(
        "USBLC6-2SC6", "D", "USBLC6-2SC6", "USBLC6-2SC6", "C21713975",
        "openferret_l1:SOT-23-6",
        left=[(1, "IO1_A", "bidirectional"), (3, "IO2_A", "bidirectional")],
        right=[(6, "IO1_B", "bidirectional"), (4, "IO2_B", "bidirectional")],
        top=[(5, "VBUS", "passive")],
        bottom=[(2, "GND", "power_in")],
        desc="Low-Capacitance USB 2.0 ESD Protection"
    )

    # LED1..LED5: WS2812B-2020 (1=DO, 2=GND, 3=DI, 4=VDD)
    add_ic(
        "WS2812B-2020", "LED", "WS2812B-2020", "WS2812B-2020", "C965555",
        "openferret_l1:LED_WS2812B-2020",
        left=[(3, "DI", "input")],
        right=[(1, "DO", "output")],
        top=[(4, "VDD", "power_in")],
        bottom=[(2, "GND", "power_in")],
        desc="2020 Addressable RGB Status LED"
    )

    # Passive 2-pin symbols
    for name, prefix, val, mpn, lcsc, fp, pnames in [
        ("R_0603", "R", "10k", "RC0603FR-0710KL", "C25804", "openferret_l1:R_0603", ("1", "2")),
        ("R_0402", "R", "10k", "RC0402FR-0710KL", "C25744", "openferret_l1:R_0402", ("1", "2")),
        ("R_1206", "R", "1R0", "RL1206FR-071RL", "C25451", "openferret_l1:R_1206", ("1", "2")),
        ("NTC_0402", "RT", "10k_NTC", "MNTC0402X103J3380FTB", "C52205394", "openferret_l1:R_0402", ("1", "2")),
        ("C_0603", "C", "100nF", "CL10B104KB8NNNC", "C1591", "openferret_l1:C_0603", ("1", "2")),
        ("C_0805", "C", "22uF", "CL21A226MAQNNNE", "C45783", "openferret_l1:C_0805", ("1", "2")),
        ("L_4020", "L", "2.2uH", "XAL4020-222MEC", "C3151182", "openferret_l1:L_Coilcraft_XAL4020", ("1", "2")),
        ("D_SS34", "D", "SS34", "SS34", "C8678", "openferret_l1:D_SMA", ("K", "A")),
        ("D_1N4148", "D", "1N4148WS", "1N4148WS", "C2128", "openferret_l1:D_SOD-323", ("K", "A")),
        ("D_SMBJ5", "D", "SMBJ5.0A", "SMBJ5.0A", "C908783", "openferret_l1:D_SMB", ("K", "A")),
        ("LED_IR850", "D", "XL-3216HIRC-850", "XL-3216HIRC-850", "C965891", "openferret_l1:LED_1206", ("K", "A")),
    ]:
        defs[name] = SymDef(
            name, prefix, val, mpn, lcsc, fp, 5.08, 2.54,
            [SymPin("1", pnames[0], "passive", "L", 0.0), SymPin("2", pnames[1], "passive", "R", 0.0)],
            description=val
        )

    # 4-pin Crystals Y1 (12 MHz) and Y2 (24 MHz): 1=X1, 2=GND, 3=X2, 4=GND
    for yname, freq, lcsc in [("XTAL_12M", "12MHz", "C9002"), ("XTAL_24M", "24MHz", "C5996671")]:
        add_ic(
            yname, "Y", freq, yname, lcsc, "openferret_l1:Crystal_SMD_3225-4Pin",
            left=[(1, "XIN", "passive"), (2, "GND1", "power_in")],
            right=[(3, "XOUT", "passive"), (4, "GND2", "power_in")],
            desc=f"{freq} SMD Crystal"
        )

    # Tactile Switches (1=A1, 2=A2, 3=B1, 4=B2 where 1-2 & 3-4 internal)
    add_ic(
        "SW_RIGHT_ANGLE", "SW", "TS24CA", "TS24CA", "C393942",
        "openferret_l1:SW_SPST_RA_TS24CA",
        left=[(1, "A", "passive"), (2, "A_SH", "passive")],
        right=[(3, "B", "passive"), (4, "B_SH", "passive")],
        desc="Right-Angle Edge Tactile Switch"
    )
    add_ic(
        "SW_BOOTSEL", "SW", "PTS820", "TS-1088", "C118141",
        "openferret_l1:SW_SPST_SMD_2P",
        left=[(1, "A", "passive")], right=[(2, "B", "passive")],
        desc="SMD Tactile Switch"
    )

    # USB-C HRO TYPE-C-31-M-12 (16 pins + Shield S1)
    add_ic(
        "TYPE-C-31-M-12", "J", "TYPE-C-31-M-12", "TYPE-C-31-M-12", "C165948",
        "openferret_l1:USB_C_Receptacle_HRO_TYPE-C-31-M-12",
        left=[
            ("A4", "VBUS_A4", "power_out"), ("B4", "VBUS_B4", "power_out"),
            ("A9", "VBUS_A9", "power_out"), ("B9", "VBUS_B9", "power_out"),
            ("A1", "GND_A1", "power_in"), ("B1", "GND_B1", "power_in"),
            ("A12", "GND_A12", "power_in"), ("B12", "GND_B12", "power_in"),
            ("S1", "SHIELD", "passive"),
        ],
        right=[
            ("A6", "DP1", "bidirectional"), ("B6", "DP2", "bidirectional"),
            ("A7", "DN1", "bidirectional"), ("B7", "DN2", "bidirectional"),
            ("A5", "CC1", "passive"), ("B5", "CC2", "passive"),
            ("A8", "SBU1", "no_connect"), ("B8", "SBU2", "no_connect"),
        ],
        desc="USB 2.0 Type-C 16-Pin Receptacle"
    )

    # Headers
    add_ic("JST_SH_2P", "J", "SM02B-SRSS-TB", "SM02B-SRSS-TB", "C160402", "openferret_l1:JST_SH_SM02B-SRSS-TB",
           left=[(1, "Pin_1", "passive"), (2, "Pin_2", "passive")], right=[("MP1", "MP", "passive")], desc="2-Pin JST-SH")
    add_ic("JST_SH_4P", "J", "SM04B-SRSS-TB", "SM04B-SRSS-TB", "C160404", "openferret_l1:JST_SH_SM04B-SRSS-TB",
           left=[(1, "VBUS", "passive"), (2, "DM", "bidirectional"), (3, "DP", "bidirectional"), (4, "GND", "passive")],
           right=[("MP1", "MP", "passive")], desc="4-Pin JST-SH USB")
    add_ic("JST_GH_4P", "J", "BM04B-GHS-TBT", "BM04B-GHS-TBT", "C161692", "openferret_l1:JST_GH_BM04B-GHS-TBT",
           left=[(1, "VBUS", "passive"), (2, "DM", "bidirectional"), (3, "DP", "bidirectional"), (4, "GND", "passive")],
           right=[("MP1", "MP", "passive")], desc="4-Pin JST-GH USB")
    add_ic("JST_SH_8P", "J", "SM08B-SRSS-TB", "SM08B-SRSS-TB", "C160407", "openferret_l1:JST_SH_SM08B-SRSS-TB",
           left=[(i, f"Pin_{i}", "passive") for i in range(1, 9)],
           right=[("MP1", "MP", "passive")], desc="8-Pin JST-SH Sub-Board")
    add_ic("SWD_HDR_4P", "J", "SWD_HDR_1x04", "HDR-2.54-1x4", "C124375", "openferret_l1:PinHeader_1x04_P2.54mm",
           left=[(1, "3V3", "passive"), (2, "SWCLK", "passive"), (3, "SWDIO", "bidirectional"), (4, "GND", "passive")],
           right=[], desc="4-Pin SWD Debug Header")
    add_ic("MountingHole_M2", "H", "M2_NPTH_GND", "M2_PTH", "MECH", "openferret_l1:MountingHole_2.2mm_M2_Pad",
           left=[(1, "GND", "passive")], right=[], desc="M2 Grounded Mounting Hole")

    return defs


# ---------------------------------------------------------------------------
# Footprint Definitions (.kicad_mod)
# ---------------------------------------------------------------------------
@dataclass
class PadDef:
    num: str
    ptype: str  # "smd", "thru_hole", "np_thru_hole"
    shape: str  # "rect", "roundrect", "circle", "oval"
    x: float
    y: float
    w: float
    h: float
    drill_w: float = 0.0
    drill_h: float = 0.0
    layers: str = "F.Cu F.Paste F.Mask"


@dataclass
class FootprintDef:
    name: str
    courtyard: Tuple[float, float, float, float]  # xmin, ymin, xmax, ymax in local coords
    body: Tuple[float, float, float, float]
    pads: List[PadDef]
    silk_lines: List[Tuple[float, float, float, float]] = field(default_factory=list)
    pin1_dot: Optional[Tuple[float, float]] = None


def build_footprint_defs() -> Dict[str, FootprintDef]:
    fps: Dict[str, FootprintDef] = {}

    def rect_silk(w, h, m=0.15):
        hx, hy = w / 2.0 + m, h / 2.0 + m
        return [(-hx, -hy, hx, -hy), (hx, -hy, hx, hy), (hx, hy, -hx, hy), (-hx, hy, -hx, -hy)]

    # 2-pin SMD helper (R, C, D)
    def add_2pin(name, span, pw, ph, bw, bh, polarized=False):
        pads = [PadDef("1", "smd", "roundrect", -span / 2, 0.0, pw, ph),
                PadDef("2", "smd", "roundrect", span / 2, 0.0, pw, ph)]
        cx = span / 2 + pw / 2 + 0.25
        cy = max(ph, bh) / 2 + 0.25
        silk = [(-span / 2 - pw / 2 - 0.15, -cy + 0.05, span / 2 + pw / 2 + 0.15, -cy + 0.05),
                (-span / 2 - pw / 2 - 0.15, cy - 0.05, span / 2 + pw / 2 + 0.15, cy - 0.05)]
        dot = (-span / 2 - pw / 2 - 0.35, 0.0) if polarized else None
        fps[name] = FootprintDef(name, (-cx, -cy, cx, cy), (-bw / 2, -bh / 2, bw / 2, bh / 2), pads, silk, dot)

    add_2pin("R_0402", 1.00, 0.50, 0.60, 1.0, 0.5)
    add_2pin("R_0603", 1.60, 0.80, 0.90, 1.6, 0.8)
    add_2pin("C_0603", 1.60, 0.80, 0.90, 1.6, 0.8)
    add_2pin("C_0805", 2.00, 1.00, 1.30, 2.0, 1.25)
    add_2pin("R_1206", 3.10, 1.15, 1.75, 3.2, 1.6)
    add_2pin("LED_1206", 3.10, 1.15, 1.75, 3.2, 1.6, polarized=True)
    add_2pin("D_SOD-323", 2.15, 0.70, 0.70, 1.7, 1.25, polarized=True)
    add_2pin("D_SMA", 4.00, 1.60, 2.00, 4.3, 2.6, polarized=True)
    add_2pin("D_SMB", 4.30, 1.60, 2.30, 4.5, 3.6, polarized=True)
    add_2pin("L_Coilcraft_XAL4020", 3.10, 1.50, 3.40, 4.0, 4.0)

    # SW_SPST_SMD_2P (BOOTSEL)
    fps["SW_SPST_SMD_2P"] = FootprintDef(
        "SW_SPST_SMD_2P", (-2.6, -1.8, 2.6, 1.8), (-2.1, -1.6, 2.1, 1.6),
        [PadDef("1", "smd", "roundrect", -2.0, 0.0, 1.0, 1.6),
         PadDef("2", "smd", "roundrect", 2.0, 0.0, 1.0, 1.6)],
        rect_silk(4.2, 3.2)
    )

    # SW_SPST_RA_TS24CA (Right-angle edge switch)
    fps["SW_SPST_RA_TS24CA"] = FootprintDef(
        "SW_SPST_RA_TS24CA", (-2.8, -2.5, 2.8, 2.5), (-2.35, -1.8, 2.35, 1.8),
        [PadDef("1", "smd", "roundrect", -1.9, -0.7, 0.9, 0.8),
         PadDef("2", "smd", "roundrect", -1.9, 0.8, 0.9, 0.8),
         PadDef("3", "smd", "roundrect", 1.9, -0.7, 0.9, 0.8),
         PadDef("4", "smd", "roundrect", 1.9, 0.8, 0.9, 0.8)],
        rect_silk(4.7, 3.6)
    )

    # Crystal_SMD_3225-4Pin (1=BL, 2=BR, 3=TR, 4=TL in Y-down PCB)
    fps["Crystal_SMD_3225-4Pin"] = FootprintDef(
        "Crystal_SMD_3225-4Pin", (-2.1, -1.7, 2.1, 1.7), (-1.6, -1.25, 1.6, 1.25),
        [PadDef("1", "smd", "roundrect", -1.10, 0.85, 1.25, 1.00),
         PadDef("2", "smd", "roundrect", 1.10, 0.85, 1.25, 1.00),
         PadDef("3", "smd", "roundrect", 1.10, -0.85, 1.25, 1.00),
         PadDef("4", "smd", "roundrect", -1.10, -0.85, 1.25, 1.00)],
        rect_silk(3.2, 2.5), (-1.9, 1.2)
    )

    # SOT-23 (AO3400A: 1=BL, 2=BR, 3=Top)
    fps["SOT-23"] = FootprintDef(
        "SOT-23", (-1.8, -1.8, 1.8, 1.8), (-1.45, -0.65, 1.45, 0.65),
        [PadDef("1", "smd", "roundrect", -0.95, 1.05, 0.60, 0.90),
         PadDef("2", "smd", "roundrect", 0.95, 1.05, 0.60, 0.90),
         PadDef("3", "smd", "roundrect", 0.00, -1.05, 0.60, 0.90)],
        rect_silk(2.9, 1.3), (-1.5, 1.0)
    )

    # SOT-23-5 (1=TL, 2=ML, 3=BL, 4=BR, 5=TR in Y-down? Standard TI DBV top view:
    # 1=BL(-0.95,+1.1), 2=BM(0,+1.1), 3=BR(+0.95,+1.1), 4=TR(+0.95,-1.1), 5=TL(-0.95,-1.1))
    fps["SOT-23-5"] = FootprintDef(
        "SOT-23-5", (-1.85, -1.9, 1.85, 1.9), (-1.45, -0.8, 1.45, 0.8),
        [PadDef("1", "smd", "roundrect", -0.95, 1.15, 0.60, 0.90),
         PadDef("2", "smd", "roundrect", 0.00, 1.15, 0.60, 0.90),
         PadDef("3", "smd", "roundrect", 0.95, 1.15, 0.60, 0.90),
         PadDef("4", "smd", "roundrect", 0.95, -1.15, 0.60, 0.90),
         PadDef("5", "smd", "roundrect", -0.95, -1.15, 0.60, 0.90)],
        rect_silk(2.9, 1.6), (-1.55, 1.15)
    )

    # SOT-23-6 (USBLC6-2SC6: 1..3 bottom L->R, 4..6 top R->L)
    fps["SOT-23-6"] = FootprintDef(
        "SOT-23-6", (-1.85, -1.9, 1.85, 1.9), (-1.45, -0.8, 1.45, 0.8),
        [PadDef("1", "smd", "roundrect", -0.95, 1.15, 0.60, 0.90),
         PadDef("2", "smd", "roundrect", 0.00, 1.15, 0.60, 0.90),
         PadDef("3", "smd", "roundrect", 0.95, 1.15, 0.60, 0.90),
         PadDef("4", "smd", "roundrect", 0.95, -1.15, 0.60, 0.90),
         PadDef("5", "smd", "roundrect", 0.00, -1.15, 0.60, 0.90),
         PadDef("6", "smd", "roundrect", -0.95, -1.15, 0.60, 0.90)],
        rect_silk(2.9, 1.6), (-1.55, 1.15)
    )

    # LED_WS2812B-2020 (2.2 x 2.0 mm, pins at corners: 1=DO TL, 2=GND BL, 3=DI BR, 4=VDD TR)
    fps["LED_WS2812B-2020"] = FootprintDef(
        "LED_WS2812B-2020", (-1.55, -1.35, 1.55, 1.35), (-1.1, -1.0, 1.1, 1.0),
        [PadDef("1", "smd", "roundrect", -0.85, -0.55, 0.70, 0.70),
         PadDef("2", "smd", "roundrect", -0.85, 0.55, 0.70, 0.70),
         PadDef("3", "smd", "roundrect", 0.85, 0.55, 0.70, 0.70),
         PadDef("4", "smd", "roundrect", 0.85, -0.55, 0.70, 0.70)],
        rect_silk(2.2, 2.0), (-1.35, -0.55)
    )

    # SOIC-8_3.9x4.9_P1.27
    soic_pads = []
    for i in range(4):
        y = -1.905 + i * 1.27
        soic_pads.append(PadDef(str(i + 1), "smd", "roundrect", -2.65, y, 1.45, 0.65))
        soic_pads.append(PadDef(str(8 - i), "smd", "roundrect", 2.65, y, 1.45, 0.65))
    fps["SOIC-8_3.9x4.9_P1.27"] = FootprintDef(
        "SOIC-8_3.9x4.9_P1.27", (-3.7, -2.8, 3.7, 2.8), (-1.95, -2.45, 1.95, 2.45),
        soic_pads, rect_silk(3.9, 4.9), (-2.4, -2.5)
    )

    # TSSOP-14_4.4x5.0_P0.65 (TXS0104EPWR)
    ts_pads = []
    for i in range(7):
        y = -1.95 + i * 0.65
        ts_pads.append(PadDef(str(i + 1), "smd", "roundrect", -2.95, y, 1.35, 0.40))
        ts_pads.append(PadDef(str(14 - i), "smd", "roundrect", 2.95, y, 1.35, 0.40))
    fps["TSSOP-14_4.4x5.0_P0.65"] = FootprintDef(
        "TSSOP-14_4.4x5.0_P0.65", (-3.9, -2.8, 3.9, 2.8), (-2.2, -2.5, 2.2, 2.5),
        ts_pads, rect_silk(4.4, 5.0), (-2.4, -2.5)
    )

    # LGA-14_2.5x3.0_P0.5 (ICM-42688-P exact verified top view:
    # 14,13,12 across top; 1..4 down left; 5,6,7 across bottom; 8..11 up right)
    imu_pads = [
        PadDef("1", "smd", "roundrect", -1.20, -0.75, 0.55, 0.30),
        PadDef("2", "smd", "roundrect", -1.20, -0.25, 0.55, 0.30),
        PadDef("3", "smd", "roundrect", -1.20, 0.25, 0.55, 0.30),
        PadDef("4", "smd", "roundrect", -1.20, 0.75, 0.55, 0.30),
        PadDef("5", "smd", "roundrect", -0.50, 1.25, 0.30, 0.55),
        PadDef("6", "smd", "roundrect", 0.00, 1.25, 0.30, 0.55),
        PadDef("7", "smd", "roundrect", 0.50, 1.25, 0.30, 0.55),
        PadDef("8", "smd", "roundrect", 1.20, 0.75, 0.55, 0.30),
        PadDef("9", "smd", "roundrect", 1.20, 0.25, 0.55, 0.30),
        PadDef("10", "smd", "roundrect", 1.20, -0.25, 0.55, 0.30),
        PadDef("11", "smd", "roundrect", 1.20, -0.75, 0.55, 0.30),
        PadDef("12", "smd", "roundrect", 0.50, -1.25, 0.30, 0.55),
        PadDef("13", "smd", "roundrect", 0.00, -1.25, 0.30, 0.55),
        PadDef("14", "smd", "roundrect", -0.50, -1.25, 0.30, 0.55),
    ]
    fps["LGA-14_2.5x3.0_P0.5"] = FootprintDef(
        "LGA-14_2.5x3.0_P0.5", (-1.8, -1.8, 1.8, 1.8), (-1.25, -1.5, 1.25, 1.5),
        imu_pads, rect_silk(2.7, 3.2), (-1.45, -1.1)
    )

    # TQFN-36-EP_6x6_P0.5 (USB2514B-AEZC)
    u1_pads = []
    for i in range(9):
        off = -2.0 + i * 0.5
        u1_pads.append(PadDef(str(i + 1), "smd", "roundrect", -2.95, off, 0.80, 0.28))
        u1_pads.append(PadDef(str(10 + i), "smd", "roundrect", off, 2.95, 0.28, 0.80))
        u1_pads.append(PadDef(str(19 + i), "smd", "roundrect", 2.95, -off, 0.80, 0.28))
        u1_pads.append(PadDef(str(28 + i), "smd", "roundrect", -off, -2.95, 0.28, 0.80))
    u1_pads.append(PadDef("37", "smd", "rect", 0.0, 0.0, 3.60, 3.60))
    fps["TQFN-36-EP_6x6_P0.5"] = FootprintDef(
        "TQFN-36-EP_6x6_P0.5", (-3.7, -3.7, 3.7, 3.7), (-3.0, -3.0, 3.0, 3.0),
        u1_pads, rect_silk(6.0, 6.0), (-3.25, -2.5)
    )

    # QFN-56-EP_7x7_P0.4 (RP2040)
    u2_pads = []
    for i in range(14):
        off = -2.60 + i * 0.40
        u2_pads.append(PadDef(str(i + 1), "smd", "roundrect", -3.45, off, 0.75, 0.22))
        u2_pads.append(PadDef(str(15 + i), "smd", "roundrect", off, 3.45, 0.22, 0.75))
        u2_pads.append(PadDef(str(29 + i), "smd", "roundrect", 3.45, -off, 0.75, 0.22))
        u2_pads.append(PadDef(str(43 + i), "smd", "roundrect", -off, -3.45, 0.22, 0.75))
    u2_pads.append(PadDef("57", "smd", "rect", 0.0, 0.0, 3.20, 3.20))
    fps["QFN-56-EP_7x7_P0.4"] = FootprintDef(
        "QFN-56-EP_7x7_P0.4", (-4.15, -4.15, 4.15, 4.15), (-3.5, -3.5, 3.5, 3.5),
        u2_pads, rect_silk(7.0, 7.0), (-3.75, -3.0)
    )

    # ST_VL53L8CX_LGA16 (6.4 x 3.0 mm body: oriented 3.0mm X width x 6.4mm Y length)
    # 7 rows along Y (-2.4 .. +2.4 pitch 0.80), 3 columns along X (A=-1.00, B=0.00, C=+1.00)
    vl_pads = []
    for idx in range(7):
        y = -2.40 + idx * 0.80
        vl_pads.append(PadDef(f"A{idx + 1}", "smd", "roundrect", -1.00, y, 0.55, 0.45))
        vl_pads.append(PadDef(f"C{idx + 1}", "smd", "roundrect", 1.00, y, 0.55, 0.45))
    vl_pads.append(PadDef("B1", "smd", "roundrect", 0.00, -2.40, 0.55, 0.45))
    vl_pads.append(PadDef("B7", "smd", "roundrect", 0.00, 2.40, 0.55, 0.45))
    vl_pads.append(PadDef("B4", "smd", "rect", 0.00, 0.00, 0.85, 3.20))
    fps["ST_VL53L8CX_LGA16"] = FootprintDef(
        "ST_VL53L8CX_LGA16", (-1.85, -3.55, 1.85, 3.55), (-1.50, -3.20, 1.50, 3.20),
        vl_pads, rect_silk(3.0, 6.4), (-1.65, -2.85)
    )

    # HRO TYPE-C-31-M-12 (exact KiCad dimensions!)
    usbc_pads = [
        PadDef("S1", "thru_hole", "oval", 4.32, 1.05, 1.00, 1.60, 0.60, 1.20, "*.Cu *.Mask"),
        PadDef("S1", "thru_hole", "oval", -4.32, 1.05, 1.00, 1.60, 0.60, 1.20, "*.Cu *.Mask"),
        PadDef("S1", "thru_hole", "oval", -4.32, -3.13, 1.00, 2.10, 0.60, 1.70, "*.Cu *.Mask"),
        PadDef("S1", "thru_hole", "oval", 4.32, -3.13, 1.00, 2.10, 0.60, 1.70, "*.Cu *.Mask"),
        PadDef("", "np_thru_hole", "circle", 2.89, -2.60, 0.65, 0.65, 0.65, 0.65, "*.Cu *.Mask"),
        PadDef("", "np_thru_hole", "circle", -2.89, -2.60, 0.65, 0.65, 0.65, 0.65, "*.Cu *.Mask"),
        PadDef("A6", "smd", "rect", -0.25, -4.045, 0.30, 1.45),
        PadDef("A7", "smd", "rect", 0.25, -4.045, 0.30, 1.45),
        PadDef("B7", "smd", "rect", -0.75, -4.045, 0.30, 1.45),
        PadDef("B6", "smd", "rect", 0.75, -4.045, 0.30, 1.45),
        PadDef("A5", "smd", "rect", -1.25, -4.045, 0.30, 1.45),
        PadDef("A8", "smd", "rect", 1.25, -4.045, 0.30, 1.45),
        PadDef("B8", "smd", "rect", -1.75, -4.045, 0.30, 1.45),
        PadDef("B5", "smd", "rect", 1.75, -4.045, 0.30, 1.45),
        PadDef("A4", "smd", "rect", -2.45, -4.045, 0.60, 1.45),
        PadDef("B9", "smd", "rect", -2.45, -4.045, 0.60, 1.45),
        PadDef("B4", "smd", "rect", 2.45, -4.045, 0.60, 1.45),
        PadDef("A9", "smd", "rect", 2.45, -4.045, 0.60, 1.45),
        PadDef("A1", "smd", "rect", -3.25, -4.045, 0.60, 1.45),
        PadDef("B12", "smd", "rect", -3.25, -4.045, 0.60, 1.45),
        PadDef("A12", "smd", "rect", 3.25, -4.045, 0.60, 1.45),
        PadDef("B1", "smd", "rect", 3.25, -4.045, 0.60, 1.45),
    ]
    fps["USB_C_Receptacle_HRO_TYPE-C-31-M-12"] = FootprintDef(
        "USB_C_Receptacle_HRO_TYPE-C-31-M-12", (-5.2, -5.2, 5.2, 4.1), (-4.47, -3.65, 4.47, 3.65),
        usbc_pads, rect_silk(8.94, 7.3), (-3.8, -4.2)
    )

    # JST SH / GH connectors (vertical/side-entry SMD)
    def add_jst(name, npins, pitch=1.00):
        span = (npins - 1) * pitch
        half_w = span / 2 + 1.5
        pads = []
        for i in range(npins):
            x = -span / 2 + i * pitch
            pads.append(PadDef(str(i + 1), "smd", "roundrect", x, -1.75, 0.60, 1.55))
        pads.append(PadDef("MP1", "smd", "roundrect", -(span / 2 + 1.3), 1.40, 1.20, 1.80))
        pads.append(PadDef("MP1", "smd", "roundrect", (span / 2 + 1.3), 1.40, 1.20, 1.80))
        fps[name] = FootprintDef(
            name, (-half_w - 0.8, -2.8, half_w + 0.8, 2.7), (-half_w, -2.15, half_w, 2.15),
            pads, rect_silk(half_w * 2, 4.3), (-span / 2, -2.5)
        )

    add_jst("JST_SH_SM02B-SRSS-TB", 2, 1.00)
    add_jst("JST_SH_SM04B-SRSS-TB", 4, 1.00)
    add_jst("JST_SH_SM08B-SRSS-TB", 8, 1.00)
    add_jst("JST_GH_BM04B-GHS-TBT", 4, 1.25)

    # 1x4 2.54mm SWD Header
    swd_pads = [PadDef(str(i + 1), "thru_hole", "circle" if i > 0 else "rect", -3.81 + i * 2.54, 0.0, 1.70, 1.70, 1.00, 1.00, "*.Cu *.Mask")
                for i in range(4)]
    fps["PinHeader_1x04_P2.54mm"] = FootprintDef(
        "PinHeader_1x04_P2.54mm", (-5.4, -1.6, 5.4, 1.6), (-5.08, -1.27, 5.08, 1.27),
        swd_pads, rect_silk(10.16, 2.54), (-3.81, -1.1)
    )

    # M2.0 Mounting Hole with Grounded Annular Pad
    fps["MountingHole_2.2mm_M2_Pad"] = FootprintDef(
        "MountingHole_2.2mm_M2_Pad", (-2.4, -2.4, 2.4, 2.4), (-2.0, -2.0, 2.0, 2.0),
        [PadDef("1", "thru_hole", "circle", 0.0, 0.0, 4.0, 4.0, 2.2, 2.2, "*.Cu *.Mask")],
        []
    )
    return fps


def transform_pt(lx: float, ly: float, cx: float, cy: float, rot_deg: float) -> Tuple[float, float]:
    rad = math.radians(rot_deg)
    # KiCad rotation in PCB is CCW visually, but note KiCad stores angle CCW in Y-down?
    # Convention: rot=+90 moves local +X toward local +Y if CCW? Wait: standard 2D rotation x' = x*cos - y*sin, y' = x*sin + y*cos (in KiCad Y-down, negative sin flips sign depending on KiCad version; in KiCad 7: x_world = x_pcb + x_loc*cos(a) + y_loc*sin(a), y_world = y_pcb - x_loc*sin(a) + y_loc*cos(a) because KiCad uses CCW math angle in Y-down!)
    ca, sa = math.cos(rad), math.sin(rad)
    wx = cx + lx * ca + ly * sa
    wy = cy - lx * sa + ly * ca
    return round(wx, 4), round(wy, 4)


def transform_wh(w: float, h: float, rot_deg: float) -> Tuple[float, float]:
    r = int(round(rot_deg)) % 180
    if r == 90:
        return h, w
    return w, h


# ---------------------------------------------------------------------------
# S-Expression Balanced Checker & Parser
# ---------------------------------------------------------------------------
def check_sexpr_balance(text: str) -> bool:
    depth = 0
    in_str = False
    esc = False
    for ch in text:
        if esc:
            esc = False
            continue
        if ch == "\\" and in_str:
            esc = True
            continue
        if ch == '"':
            in_str = not in_str
            continue
        if not in_str:
            if ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth < 0:
                    return False
    return depth == 0 and not in_str


def parse_sexpr(text: str):
    tokens = re.findall(r'"(?:\\.|[^"\\])*"|\(|\)|[^\s()]+', text)
    stack = [[]]
    for tok in tokens:
        if tok == "(":
            lst = []
            stack[-1].append(lst)
            stack.append(lst)
        elif tok == ")":
            if len(stack) == 1:
                raise ValueError("Unbalanced )")
            stack.pop()
        else:
            if tok.startswith('"') and tok.endswith('"'):
                tok = tok[1:-1].replace('\\"', '"')
            stack[-1].append(tok)
    if len(stack) != 1:
        raise ValueError("Unbalanced (")
    return stack[0][0] if stack[0] else []


# ---------------------------------------------------------------------------
# KiCad 7 File Emitters (.kicad_sym & .kicad_mod)
# ---------------------------------------------------------------------------
def write_kicad_sym_library(path: str, sym_defs: Dict[str, SymDef]) -> None:
    lines = ['(kicad_symbol_lib (version 20220914) (generator openferret_l1_eda)']
    for s in sym_defs.values():
        hw, hh = s.width / 2.0, s.height / 2.0
        lines.append(f'  (symbol "{s.name}" (in_bom yes) (on_board yes)')
        lines.append(f'    (property "Reference" "{s.ref_prefix}" (at 0 {hh + 1.5:.2f} 0) (effects (font (size 1.27 1.27))))')
        lines.append(f'    (property "Value" "{s.value}" (at 0 {-hh - 1.5:.2f} 0) (effects (font (size 1.27 1.27))))')
        lines.append(f'    (property "Footprint" "{s.footprint}" (at 0 {-hh - 3.5:.2f} 0) (effects (font (size 1.0 1.0)) hide))')
        lines.append(f'    (property "LCSC" "{s.lcsc}" (at 0 0 0) (effects (font (size 1.0 1.0)) hide))')
        lines.append(f'    (symbol "{s.name}_0_1"')
        lines.append(f'      (rectangle (start {-hw:.2f} {hh:.2f}) (end {hw:.2f} {-hh:.2f}) (stroke (width 0.254) (type default)) (fill (type background)))')
        lines.append('    )')
        lines.append(f'    (symbol "{s.name}_1_1"')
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
                f'      (pin {p.etype} line (at {px:.2f} {py:.2f} {ang}) (length {plen:.2f}) '
                f'(name "{p.name}" (effects (font (size 1.0 1.0)))) '
                f'(number "{p.num}" (effects (font (size 1.0 1.0)))))'
            )
        lines.append('    )')
        lines.append('  )')
    lines.append(')')
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")


def write_kicad_footprints(pretty_dir: str, fp_defs: Dict[str, FootprintDef]) -> None:
    os.makedirs(pretty_dir, exist_ok=True)
    for fp in fp_defs.values():
        cx0, cy0, cx1, cy1 = fp.courtyard
        bx0, by0, bx1, by1 = fp.body
        lines = [
            f'(footprint "{fp.name}" (version 20221018) (generator openferret_l1_eda)',
            '  (layer "F.Cu")',
            '  (attr smd)',
            f'  (fp_text reference "REF**" (at 0 {cy0 - 0.8:.3f}) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))',
            f'  (fp_text value "{fp.name}" (at 0 {cy1 + 0.8:.3f}) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.15))))',
            f'  (fp_rect (start {cx0:.3f} {cy0:.3f}) (end {cx1:.3f} {cy1:.3f}) (layer "F.CrtYd") (width 0.05))',
            f'  (fp_rect (start {bx0:.3f} {by0:.3f}) (end {bx1:.3f} {by1:.3f}) (layer "F.Fab") (width 0.10))',
        ]
        for x0, y0, x1, y1 in fp.silk_lines:
            lines.append(f'  (fp_line (start {x0:.3f} {y0:.3f}) (end {x1:.3f} {y1:.3f}) (layer "F.SilkS") (width 0.12))')
        if fp.pin1_dot:
            dx, dy = fp.pin1_dot
            lines.append(f'  (fp_circle (center {dx:.3f} {dy:.3f}) (end {dx + 0.15:.3f} {dy:.3f}) (layer "F.SilkS") (width 0.15) (fill solid))')
        for p in fp.pads:
            drill = ""
            if p.ptype != "smd":
                if p.drill_w != p.drill_h:
                    drill = f' (drill oval {p.drill_w:.3f} {p.drill_h:.3f})'
                else:
                    drill = f' (drill {p.drill_w:.3f})'
            rr = ' (roundrect_rratio 0.25)' if p.shape == "roundrect" else ""
            lines.append(
                f'  (pad "{p.num}" {p.ptype} {p.shape} (at {p.x:.3f} {p.y:.3f}) '
                f'(size {p.w:.3f} {p.h:.3f}){drill} (layers {p.layers}){rr})'
            )
        lines.append(')')
        with open(os.path.join(pretty_dir, f"{fp.name}.kicad_mod"), "w") as f:
            f.write("\n".join(lines) + "\n")


# ---------------------------------------------------------------------------
# RS-274X Gerber & Excellon Drill Writers
# ---------------------------------------------------------------------------
def _mm_to_gerber(v_mm: float) -> str:
    return str(int(round(v_mm * 100000)))


def write_gerber_file(
    path: str,
    layer_name: str,
    board_rect: Tuple[float, float, float, float],
    pads: List[Tuple[str, float, float, float, float]],  # (shape, x, y, w, h)
    tracks: List[Tuple[float, float, float, float, float]],  # (x0, y0, x1, y1, width)
    is_edge_cuts: bool = False,
    has_zone_fill: bool = False,
) -> None:
    lines = [
        f"G04 OpenFerret-L1 Gerber Layer: {layer_name}*",
        "%FSLAX35Y35*%",
        "%MOMM*%",
        "%LPD*%",
    ]
    apertures: Dict[Tuple[str, float, float], int] = {}
    ap_code = 10

    def get_ap(shape: str, w: float, h: float) -> int:
        nonlocal ap_code
        key = (shape, round(w, 3), round(h, 3))
        if key not in apertures:
            apertures[key] = ap_code
            ap_code += 1
        return apertures[key]

    pad_cmds: List[str] = []
    if has_zone_fill:
        x0, y0, x1, y1 = board_rect
        m = 0.40
        pad_cmds.extend([
            "G36*",
            f"X{_mm_to_gerber(x0 + m)}Y{_mm_to_gerber(-(y0 + m))}D02*",
            f"X{_mm_to_gerber(x1 - m)}Y{_mm_to_gerber(-(y0 + m))}D01*",
            f"X{_mm_to_gerber(x1 - m)}Y{_mm_to_gerber(-(y1 - m))}D01*",
            f"X{_mm_to_gerber(x0 + m)}Y{_mm_to_gerber(-(y1 - m))}D01*",
            f"X{_mm_to_gerber(x0 + m)}Y{_mm_to_gerber(-(y0 + m))}D01*",
            "G37*",
        ])

    for shape, x, y, w, h in pads:
        sh = "C" if (shape == "circle" or abs(w - h) < 0.01 and shape == "oval") else "R"
        if shape == "oval":
            sh = "O"
        code = get_ap(sh, w, h)
        pad_cmds.append(f"D{code}*")
        pad_cmds.append(f"X{_mm_to_gerber(x)}Y{_mm_to_gerber(-y)}D03*")

    for x0, y0, x1, y1, w in tracks:
        code = get_ap("C", w, w)
        pad_cmds.append(f"D{code}*")
        pad_cmds.append(f"X{_mm_to_gerber(x0)}Y{_mm_to_gerber(-y0)}D02*")
        pad_cmds.append(f"X{_mm_to_gerber(x1)}Y{_mm_to_gerber(-y1)}D01*")

    if is_edge_cuts:
        x0, y0, x1, y1 = board_rect
        code = get_ap("C", 0.10, 0.10)
        pad_cmds.extend([
            f"D{code}*",
            f"X{_mm_to_gerber(x0)}Y{_mm_to_gerber(-y0)}D02*",
            f"X{_mm_to_gerber(x1)}Y{_mm_to_gerber(-y0)}D01*",
            f"X{_mm_to_gerber(x1)}Y{_mm_to_gerber(-y1)}D01*",
            f"X{_mm_to_gerber(x0)}Y{_mm_to_gerber(-y1)}D01*",
            f"X{_mm_to_gerber(x0)}Y{_mm_to_gerber(-y0)}D01*",
        ])

    for (sh, w, h), code in sorted(apertures.items(), key=lambda kv: kv[1]):
        if sh == "C":
            lines.append(f"%ADD{code}C,{w:.4f}*%")
        else:
            lines.append(f"%ADD{code}{sh},{w:.4f}X{h:.4f}*%")

    lines.extend(pad_cmds)
    lines.append("M02*")
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")


def write_excellon_file(path: str, holes: List[Tuple[float, float, float]]) -> None:
    tools: Dict[float, int] = {}
    t_idx = 1
    for _, _, d in sorted(holes, key=lambda item: item[2]):
        dr = round(d, 3)
        if dr not in tools:
            tools[dr] = t_idx
            t_idx += 1
    lines = ["M48", "; OpenFerret-L1 Excellon Drill File", "FMAT,2", "METRIC,TZ"]
    for dr, code in sorted(tools.items(), key=lambda kv: kv[1]):
        lines.append(f"T{code}C{dr:.3f}")
    lines.append("%")
    lines.append("G90")
    lines.append("G05")
    for dr, code in sorted(tools.items(), key=lambda kv: kv[1]):
        lines.append(f"T{code}")
        for x, y, d in holes:
            if round(d, 3) == dr:
                lines.append(f"X{x:.3f}Y{-y:.3f}")
    lines.append("T0")
    lines.append("M30")
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")
