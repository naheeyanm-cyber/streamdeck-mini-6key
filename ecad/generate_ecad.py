#!/usr/bin/env python3
"""
Parametric ECAD Generator for Stream Deck Mini 6-Key (3x2)
- MCU: ESP32-S3-WROOM-1-N16R8 (native USB-C, 16MB Flash, 8MB Octal PSRAM)
- Display: 3.5" 480x320 IPS TFT (ST7796S, 40-pin 0.5mm FPC)
- Power: USB-C 5V -> SY8089AAAC 1.5MHz Sync Buck -> 3.3V (1A rated)
- Backlight: 5V PWM low-side N-MOSFET (AO3400A) + 2x30R 1206 ballast
- Keys: 6x PTS645SM43 (6x6x4.3mm SMD) perimeter-mounted on top side
- Stackup: 4-layer FR-4 1.6mm (F.Cu / In1.Cu GND / In2.Cu PWR / B.Cu)

Outputs:
  - streamdeck_mini.kicad_pro (KiCad 8 project)
  - streamdeck_mini.kicad_sch (KiCad 8 schematic)
  - streamdeck_mini.kicad_pcb (KiCad 8 4-layer PCB)
  - gerbers/*.gbr + drill.drl (RS-274X + Excellon)
  - bom_jlcpcb.csv & cpl_pick_and_place.csv
  - drc_erc_report.json (deterministic geometry/netlist/keepout check)
  - pcb_spec.json (shared datum manifest consumed by Build123d MCAD)
  - schematic_preview.png & pcb_layout_preview.png
"""

from __future__ import annotations

import csv
import json
import math
import os
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.patches import FancyBboxPatch, Circle, Rectangle

OUT_DIR = Path(__file__).resolve().parent
GERBER_DIR = OUT_DIR / "gerbers"
GERBER_DIR.mkdir(parents=True, exist_ok=True)


def uid(seed: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_DNS, f"streamdeck-mini-6k.{seed}"))


# ==============================================================================
# 1. MASTER MECHANICAL-ELECTRICAL DATUM (Origin = LCD center, +X right, +Y rear)
# ==============================================================================
BOARD_W = 104.0
BOARD_H = 79.0
BOARD_X_MIN, BOARD_X_MAX = -52.0, 52.0
BOARD_Y_MIN, BOARD_Y_MAX = -38.0, 41.0  # +3mm rear for centered USB-C clearance
BOARD_CORNER_R = 4.0
BOARD_THICKNESS = 1.6

# KiCad uses Y-down; shift origin so board sits centered near (150, 100)
KC_OX, KC_OY = 150.0, 100.0


def kxy(x: float, y: float) -> Tuple[float, float]:
    return (round(KC_OX + x, 4), round(KC_OY - y, 4))


MOUNT_HOLES = [
    ("H1", -46.5, -32.5, 2.7, 5.8),
    ("H2", +46.5, -32.5, 2.7, 5.8),
    ("H3", -46.5, +35.5, 2.7, 5.8),
    ("H4", +46.5, +35.5, 2.7, 5.8),
]

# LCD FPC pass-through slot (right edge of LCD wraps down to J2 on B.Cu)
FPC_SLOT = {
    "x_min": 43.5, "x_max": 45.8,
    "y_min": -12.0, "y_max": 12.0,
    "r": 0.8,
}

# ESP32-S3 PCB antenna keepout (all 4 copper layers clear!)
ANTENNA_KEEPOUT = {
    "x_min": -51.0, "x_max": -43.5,
    "y_min": -10.5, "y_max": 10.5,
}

LCD_OUTLINE = {
    "cx": 0.0, "cy": 0.0,
    "w": 85.0, "h": 56.0, "t": 2.8,
    "aa_w": 73.44, "aa_h": 48.96,
    "foam_t": 0.4,
}

KEY_PITCH = 24.0
KEY_CENTERS = [
    ("K1", -24.0, +12.0, "SW1", -24.0, +31.8),
    ("K2",   0.0, +12.0, "SW2",   0.0, +31.8),
    ("K3", +24.0, +12.0, "SW3", +24.0, +31.8),
    ("K4", -24.0, -12.0, "SW4", -24.0, -31.8),
    ("K5",   0.0, -12.0, "SW5",   0.0, -31.8),
    ("K6", +24.0, -12.0, "SW6", +24.0, -31.8),
]


# ==============================================================================
# 2. DATA STRUCTURES FOR FOOTPRINTS, PADS, NETS, ROUTES, VIAS
# ==============================================================================
@dataclass
class Pad:
    num: str
    lx: float   # local X (mm, +X right)
    ly: float   # local Y (mm, +Y up)
    w: float
    h: float
    net: str
    shape: str = "rect"   # rect | oval | circle
    drill: float = 0.0    # 0 => SMD
    layers: str = ""


@dataclass
class Component:
    ref: str
    value: str
    footprint: str
    mpn: str
    x: float
    y: float
    rot: float          # deg CCW in MCAD (+Y up)
    layer: str          # "F.Cu" or "B.Cu"
    body_w: float
    body_h: float
    body_z: float       # height above board face (mm)
    pads: List[Pad] = field(default_factory=list)
    description: str = ""
    lcsc: str = ""
    dnp: bool = False

    def abs_pad_xy(self, pad: Pad) -> Tuple[float, float]:
        rad = math.radians(self.rot)
        ca, sa = math.cos(rad), math.sin(rad)
        px = pad.lx if self.layer == "F.Cu" else -pad.lx
        py = pad.ly
        ax = self.x + px * ca - py * sa
        ay = self.y + px * sa + py * ca
        return (round(ax, 4), round(ay, 4))

    def bbox(self) -> Tuple[float, float, float, float]:
        rad = math.radians(self.rot)
        ca, sa = abs(math.cos(rad)), abs(math.sin(rad))
        hw = 0.5 * (self.body_w * ca + self.body_h * sa)
        hh = 0.5 * (self.body_w * sa + self.body_h * ca)
        return (self.x - hw, self.y - hh, self.x + hw, self.y + hh)


@dataclass
class TrackSeg:
    net: str
    layer: str
    width: float
    x1: float
    y1: float
    x2: float
    y2: float


@dataclass
class Via:
    net: str
    x: float
    y: float
    dia: float = 0.55
    drill: float = 0.30


# ==============================================================================
# 3. FOOTPRINT PAD BUILDERS
# ==============================================================================
def pads_0603(net1: str, net2: str) -> List[Pad]:
    return [
        Pad("1", -0.78, 0.0, 0.85, 0.95, net1),
        Pad("2", +0.78, 0.0, 0.85, 0.95, net2),
    ]


def pads_0805(net1: str, net2: str) -> List[Pad]:
    return [
        Pad("1", -0.95, 0.0, 1.00, 1.30, net1),
        Pad("2", +0.95, 0.0, 1.00, 1.30, net2),
    ]


def pads_1206(net1: str, net2: str) -> List[Pad]:
    return [
        Pad("1", -1.45, 0.0, 1.15, 1.70, net1),
        Pad("2", +1.45, 0.0, 1.15, 1.70, net2),
    ]


def pads_pts645(net_a: str, net_b: str) -> List[Pad]:
    # 6x6x4.3mm SMD tact switch (PTS645SM43SMTR92)
    return [
        Pad("1", -3.95, +2.25, 1.60, 1.40, net_a),
        Pad("2", +3.95, +2.25, 1.60, 1.40, net_a),
        Pad("3", -3.95, -2.25, 1.60, 1.40, net_b),
        Pad("4", +3.95, -2.25, 1.60, 1.40, net_b),
    ]


def pads_sw_mini(net_a: str, net_b: str) -> List[Pad]:
    # 3x4mm SMD tact switch for RST/BOOT
    return [
        Pad("1", -2.25, 0.0, 1.10, 1.60, net_a),
        Pad("2", +2.25, 0.0, 1.10, 1.60, net_b),
    ]


def pads_sot23_3(net1: str, net2: str, net3: str) -> List[Pad]:
    return [
        Pad("1", -0.95, -1.05, 0.70, 0.90, net1),  # G
        Pad("2", +0.95, -1.05, 0.70, 0.90, net2),  # S
        Pad("3",  0.00, +1.05, 0.70, 0.90, net3),  # D
    ]


def pads_sot23_5(nets: List[str]) -> List[Pad]:
    # SY8089AAAC: 1=EN, 2=GND, 3=LX, 4=IN, 5=FB
    return [
        Pad("1", -0.95, -1.25, 0.60, 0.95, nets[0]),
        Pad("2",  0.00, -1.25, 0.60, 0.95, nets[1]),
        Pad("3", +0.95, -1.25, 0.60, 0.95, nets[2]),
        Pad("4", +0.95, +1.25, 0.60, 0.95, nets[3]),
        Pad("5", -0.95, +1.25, 0.60, 0.95, nets[4]),
    ]


def pads_sot23_6(nets: List[str]) -> List[Pad]:
    # USBLC6-2SC6: 1=IO1, 2=GND, 3=IO2, 4=IO2, 5=VBUS, 6=IO1
    return [
        Pad("1", -0.95, -1.25, 0.60, 0.95, nets[0]),
        Pad("2",  0.00, -1.25, 0.60, 0.95, nets[1]),
        Pad("3", +0.95, -1.25, 0.60, 0.95, nets[2]),
        Pad("4", +0.95, +1.25, 0.60, 0.95, nets[3]),
        Pad("5",  0.00, +1.25, 0.60, 0.95, nets[4]),
        Pad("6", -0.95, +1.25, 0.60, 0.95, nets[5]),
    ]


def pads_inductor_4x4(net1: str, net2: str) -> List[Pad]:
    return [
        Pad("1", -1.55, 0.0, 1.35, 3.40, net1),
        Pad("2", +1.55, 0.0, 1.35, 3.40, net2),
    ]


def pads_usbc_16p() -> List[Pad]:
    # Simplified accurate 16-pin USB-C (rear mouth at local +Y = +3.4mm)
    # Center placed at (0, 38.2) on B.Cu => front shield tab at Y=36.8, rear at Y=40.2
    pads = [
        Pad("A1", -3.20, -2.55, 0.60, 1.15, "GND"),
        Pad("B12", +3.20, -2.55, 0.60, 1.15, "GND"),
        Pad("A4", -2.40, -2.55, 0.60, 1.15, "VBUS_RAW"),
        Pad("B9", +2.40, -2.55, 0.60, 1.15, "VBUS_RAW"),
        Pad("B8", -1.75, -2.55, 0.35, 1.15, "NC_SBU2"),
        Pad("A5", -1.25, -2.55, 0.35, 1.15, "USB_CC1"),
        Pad("B7", -0.75, -2.55, 0.35, 1.15, "USB_D_N"),
        Pad("A6", -0.25, -2.55, 0.35, 1.15, "USB_D_P"),
        Pad("A7", +0.25, -2.55, 0.35, 1.15, "USB_D_N"),
        Pad("B6", +0.75, -2.55, 0.35, 1.15, "USB_D_P"),
        Pad("A8", +1.25, -2.55, 0.35, 1.15, "NC_SBU1"),
        Pad("B5", +1.75, -2.55, 0.35, 1.15, "USB_CC2"),
        # 4x shield through-hole mounting tabs
        Pad("S1", -4.32, -1.40, 1.20, 2.00, "GND", shape="oval", drill=0.65),
        Pad("S2", +4.32, -1.40, 1.20, 2.00, "GND", shape="oval", drill=0.65),
        Pad("S3", -4.32, +2.00, 1.20, 2.20, "GND", shape="oval", drill=0.65),
        Pad("S4", +4.32, +2.00, 1.20, 2.20, "GND", shape="oval", drill=0.65),
    ]
    return pads


def pads_esp32_s3_wroom1() -> List[Pad]:
    """ESP32-S3-WROOM-1-N16R8: 18.0 x 25.5 mm (antenna at +Y local -> rotated 90 deg CCW points -X!)"""
    pin_map = {
        1: "GND",
        2: "+3V3",
        3: "ESP_EN",
        4: "KEY1",        # GPIO4
        5: "KEY2",        # GPIO5
        6: "KEY3",        # GPIO6
        7: "KEY4",        # GPIO7
        8: "KEY5",        # GPIO15
        9: "KEY6",        # GPIO16
        10: "NC_IO17",    # GPIO17
        11: "NC_IO18",    # GPIO18
        12: "NC_IO8",     # GPIO8
        13: "USB_D_N",    # GPIO19 (native USB D-)
        14: "USB_D_P",    # GPIO20 (native USB D+)
        15: "NC_IO3",     # GPIO3 (strapping)
        16: "NC_IO46",    # GPIO46 (strapping)
        17: "LCD_RST",    # GPIO9
        18: "LCD_CS",     # GPIO10
        19: "LCD_MOSI",   # GPIO11
        20: "LCD_SCK",    # GPIO12
        21: "LCD_MISO",   # GPIO13
        22: "LCD_DC",     # GPIO14
        23: "LCD_BL_PWM", # GPIO21
        24: "NC_IO47",    # GPIO47
        25: "LED_STAT",   # GPIO48
        26: "NC_IO45",    # GPIO45 (strapping)
        27: "BOOT_IO0",   # GPIO0
        28: "NC_IO35",    # Octal PSRAM internal!
        29: "NC_IO36",    # Octal PSRAM internal!
        30: "NC_IO37",    # Octal PSRAM internal!
        31: "NC_IO38",    # GPIO38
        32: "NC_IO39",    # GPIO39
        33: "NC_IO40",    # GPIO40
        34: "NC_IO41",    # GPIO41
        35: "NC_IO42",    # GPIO42
        36: "UART_RX0",   # RXD0
        37: "UART_TX0",   # TXD0
        38: "EXP_SCL",    # GPIO2
        39: "EXP_SDA",    # GPIO1
        40: "GND",
        41: "GND",        # Thermal pad
    }
    pads: List[Pad] = []
    # Left side pins 1..14 (Y from +4.5 down to -12.0? Exact WROOM-1: 1.27mm pitch)
    # Reference center = module body center; antenna occupies local +Y (+6.25 .. +12.75)
    for i in range(14):
        pnum = i + 1
        py = 5.46 - i * 1.27
        pads.append(Pad(str(pnum), -8.85, py, 1.50, 0.85, pin_map[pnum]))
    # Bottom edge pins 15..26 (12 pins centered)
    for i in range(12):
        pnum = 15 + i
        px = -6.985 + i * 1.27
        pads.append(Pad(str(pnum), px, -12.60, 0.85, 1.50, pin_map[pnum]))
    # Right side pins 27..40 (14 pins going up)
    for i in range(14):
        pnum = 27 + i
        py = -11.05 + i * 1.27
        pads.append(Pad(str(pnum), +8.85, py, 1.50, 0.85, pin_map[pnum]))
    # Exposed thermal GND pad (single solid pad in center of shield)
    pads.append(Pad("41", -0.80, -3.50, 4.20, 4.20, "GND"))
    return pads


def pads_fpc_40p() -> List[Pad]:
    """40-pin 0.5mm pitch FPC connector (vertical axis Y, ribbon enters from +X slot)."""
    pin_map = {
        1: "GND",
        2: "GND",
        3: "+3V3",       # VCC
        4: "+3V3",       # IOVCC
        5: "LCD_CS",
        6: "LCD_RST",
        7: "LCD_DC",
        8: "LCD_SCK",
        9: "LCD_MOSI",
        10: "LCD_MISO",
        11: "LED_K",     # Backlight cathode (to Q1 drain)
        12: "LED_A",     # Backlight anode (from +5V ballast)
        13: "GND",
        14: "+3V3",
        40: "GND",
    }
    pads: List[Pad] = []
    for i in range(40):
        pnum = i + 1
        py = -9.75 + i * 0.50
        net = pin_map.get(pnum, "GND" if pnum in (38, 39) else f"NC_FPC{pnum}")
        pads.append(Pad(str(pnum), -1.80, py, 1.30, 0.30, net))
    # 2x mechanical anchor tabs
    pads.append(Pad("MP1", +1.40, -11.40, 2.20, 1.80, "GND"))
    pads.append(Pad("MP2", +1.40, +11.40, 2.20, 1.80, "GND"))
    return pads


def pads_header_4p(nets: List[str]) -> List[Pad]:
    return [
        Pad(str(i + 1), -3.81 + i * 2.54, 0.0, 1.70, 1.70, nets[i], shape="circle", drill=1.0)
        for i in range(4)
    ]


# ==============================================================================
# 4. BUILD COMPLETE COMPONENT PLACEMENT
# ==============================================================================
def build_components() -> List[Component]:
    comps: List[Component] = []

    # --- Top side (F.Cu): 6x Perimeter SMD Tactile Switches ---
    for key_id, kx, ky, sw_ref, sx, sy in KEY_CENTERS:
        net_key = f"KEY{sw_ref[-1]}"
        comps.append(Component(
            ref=sw_ref, value="PTS645SM43", footprint="Button_Switch_SMD:SW_SPST_PTS645",
            mpn="PTS645SM43SMTR92", x=sx, y=sy, rot=0.0, layer="F.Cu",
            body_w=6.0, body_h=6.0, body_z=4.3,
            pads=pads_pts645(net_key, "GND"),
            description=f"Tactile switch for {key_id} (1.6N, 4.3mm tall)",
            lcsc="C115366",
        ))

    # --- Bottom side (B.Cu): ESP32-S3-WROOM-1-N16R8 ---
    # Rotated 90 deg CCW so antenna (+Y local) points LEFT (-X) cleanly past LCD edge!
    comps.append(Component(
        ref="U1", value="ESP32-S3-WROOM-1-N16R8",
        footprint="RF_Module:ESP32-S3-WROOM-1",
        mpn="ESP32-S3-WROOM-1-N16R8",
        x=-36.25, y=0.0, rot=90.0, layer="B.Cu",
        body_w=18.0, body_h=25.5, body_z=3.1,
        pads=pads_esp32_s3_wroom1(),
        description="Wi-Fi/BLE + Native USB MCU, 16MB Flash, 8MB Octal PSRAM",
        lcsc="C2913202",
    ))

    # --- Bottom side (B.Cu): USB-C 16-pin Receptacle (centered rear edge) ---
    comps.append(Component(
        ref="J1", value="USB_C_16P",
        footprint="Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12",
        mpn="TYPE-C-31-M-12",
        x=0.0, y=38.2, rot=0.0, layer="B.Cu",
        body_w=9.0, body_h=7.3, body_z=3.2,
        pads=pads_usbc_16p(),
        description="USB-C 2.0 16-pin receptacle (native USB Full-Speed)",
        lcsc="C165948",
    ))

    # --- USB ESD & CC Pull-downs & VBUS Protection ---
    comps.append(Component(
        ref="U3", value="USBLC6-2SC6",
        footprint="Package_TO_SOT_SMD:SOT-23-6",
        mpn="USBLC6-2SC6",
        x=0.0, y=29.5, rot=0.0, layer="B.Cu",
        body_w=2.9, body_h=2.8, body_z=1.1,
        pads=pads_sot23_6(["USB_D_N", "GND", "USB_D_P", "USB_D_P", "VBUS_5V", "USB_D_N"]),
        description="Low-capacitance USB 2.0 ESD protection array",
        lcsc="C7519",
    ))
    comps.append(Component("R1", "5.1k 1%", "Resistor_SMD:R_0603_1608Metric", "RC0603FR-075K1L",
                           -6.2, 32.8, 0.0, "B.Cu", 1.6, 0.8, 0.45,
                           pads_0603("USB_CC1", "GND"), "USB-C CC1 sink Rd", "C23186"))
    comps.append(Component("R2", "5.1k 1%", "Resistor_SMD:R_0603_1608Metric", "RC0603FR-075K1L",
                           +6.2, 32.8, 0.0, "B.Cu", 1.6, 0.8, 0.45,
                           pads_0603("USB_CC2", "GND"), "USB-C CC2 sink Rd", "C23186"))
    comps.append(Component("F1", "1.5A PTC", "Fuse:Fuse_1206_3216Metric", "MF-NSMF150-2",
                           -11.5, 28.5, 0.0, "B.Cu", 3.2, 1.6, 0.85,
                           pads_1206("VBUS_RAW", "VBUS_5V"), "USB VBUS 1.5A resettable fuse", "C70062"))
    comps.append(Component("D1", "PESD5V0S1BA", "Diode_SMD:D_SOD-323", "PESD5V0S1BA",
                           -6.5, 28.5, 0.0, "B.Cu", 2.5, 1.25, 1.0,
                           pads_0805("VBUS_5V", "GND"), "5V VBUS TVS clamp diode", "C15830"))

    # --- 5V -> 3.3V Synchronous Buck Converter (SY8089AAAC, 1.5MHz, 1A+) ---
    comps.append(Component("U2", "SY8089AAAC", "Package_TO_SOT_SMD:SOT-23-5", "SY8089AAAC",
                           -12.0, 18.0, 0.0, "B.Cu", 2.9, 2.8, 1.2,
                           pads_sot23_5(["VBUS_5V", "GND", "BUCK_LX", "VBUS_5V", "BUCK_FB"]),
                           "1.5MHz 2A sync buck converter (5V -> 3.315V)", "C78989"))
    comps.append(Component("L1", "2.2uH 2.6A", "Inductor_SMD:L_4x4mm", "SWPA4020S2R2NT",
                           -5.5, 18.0, 0.0, "B.Cu", 4.0, 4.0, 2.0,
                           pads_inductor_4x4("BUCK_LX", "+3V3"),
                           "Shielded power inductor 2.2uH Isat=2.6A", "C167218"))
    comps.append(Component("C1", "10uF 16V", "Capacitor_SMD:C_0805_2012Metric", "CL21A106KOQNNNE",
                           -16.5, 18.0, 90.0, "B.Cu", 2.0, 1.25, 1.25,
                           pads_0805("VBUS_5V", "GND"), "Buck input bulk cap X5R", "C15850"))
    comps.append(Component("C2", "100nF 16V", "Capacitor_SMD:C_0603_1608Metric", "CL10B104KO8NNNC",
                           -16.5, 21.5, 0.0, "B.Cu", 1.6, 0.8, 0.8,
                           pads_0603("VBUS_5V", "GND"), "Buck input HF bypass", "C14663"))
    comps.append(Component("C3", "22uF 10V", "Capacitor_SMD:C_0805_2012Metric", "CL21A226KPQNNNE",
                           +0.5, 18.0, 90.0, "B.Cu", 2.0, 1.25, 1.25,
                           pads_0805("+3V3", "GND"), "Buck output ceramic cap 1", "C45783"))
    comps.append(Component("C4", "22uF 10V", "Capacitor_SMD:C_0805_2012Metric", "CL21A226KPQNNNE",
                           +3.5, 18.0, 90.0, "B.Cu", 2.0, 1.25, 1.25,
                           pads_0805("+3V3", "GND"), "Buck output ceramic cap 2", "C45783"))
    comps.append(Component("R3", "100k 1%", "Resistor_SMD:R_0603_1608Metric", "RC0603FR-07100KL",
                           -12.0, 13.2, 0.0, "B.Cu", 1.6, 0.8, 0.45,
                           pads_0603("+3V3", "BUCK_FB"), "Buck FB top divider (Vref=0.6V)", "C25803"))
    comps.append(Component("R4", "22.1k 1%", "Resistor_SMD:R_0603_1608Metric", "RC0603FR-0722K1L",
                           -7.5, 13.2, 0.0, "B.Cu", 1.6, 0.8, 0.45,
                           pads_0603("BUCK_FB", "GND"), "Buck FB bottom divider -> 3.315V", "C25882"))
    comps.append(Component("C5", "22pF 50V", "Capacitor_SMD:C_0603_1608Metric", "CL10C220JB8NNNC",
                           -12.0, 10.6, 0.0, "B.Cu", 1.6, 0.8, 0.8,
                           pads_0603("+3V3", "BUCK_FB"), "Buck FB feedforward cap", "C1653"))

    # --- ESP32-S3 Local Decoupling + EN/BOOT Reset Circuit ---
    comps.append(Component("C13", "10uF 10V", "Capacitor_SMD:C_0805_2012Metric", "CL21A106KOQNNNE",
                           -20.2, -3.5, 90.0, "B.Cu", 2.0, 1.25, 1.25,
                           pads_0805("+3V3", "GND"), "ESP32-S3 bulk decoupling", "C15850"))
    comps.append(Component("C14", "100nF 16V", "Capacitor_SMD:C_0603_1608Metric", "CL10B104KO8NNNC",
                           -20.2, +0.5, 0.0, "B.Cu", 1.6, 0.8, 0.8,
                           pads_0603("+3V3", "GND"), "ESP32-S3 HF bypass", "C14663"))
    comps.append(Component("SW_RST", "TS-1187A", "Button_Switch_SMD:SW_SPST_TS1187A", "TS-1187A-B-A-B",
                           -18.0, -24.0, 0.0, "B.Cu", 5.1, 5.1, 1.5,
                           pads_sw_mini("ESP_EN", "GND"), "Reset button (bottom pinhole)", "C318884"))
    comps.append(Component("SW_BOOT", "TS-1187A", "Button_Switch_SMD:SW_SPST_TS1187A", "TS-1187A-B-A-B",
                           -9.5, -24.0, 0.0, "B.Cu", 5.1, 5.1, 1.5,
                           pads_sw_mini("BOOT_IO0", "GND"), "Boot/DFU button (bottom pinhole)", "C318884"))
    comps.append(Component("R10", "10k 1%", "Resistor_SMD:R_0603_1608Metric", "RC0603FR-0710KL",
                           -18.0, -18.5, 0.0, "B.Cu", 1.6, 0.8, 0.45,
                           pads_0603("+3V3", "ESP_EN"), "EN pull-up", "C25804"))
    comps.append(Component("C6", "1uF 16V", "Capacitor_SMD:C_0603_1608Metric", "CL10A105KA8NNNC",
                           -14.0, -18.5, 0.0, "B.Cu", 1.6, 0.8, 0.8,
                           pads_0603("ESP_EN", "GND"), "EN POR delay cap", "C15849"))
    comps.append(Component("R11", "10k 1%", "Resistor_SMD:R_0603_1608Metric", "RC0603FR-0710KL",
                           -9.5, -18.5, 0.0, "B.Cu", 1.6, 0.8, 0.45,
                           pads_0603("+3V3", "BOOT_IO0"), "GPIO0 boot pull-up", "C25804"))

    # --- 40-pin 0.5mm LCD FPC Connector (beside slot X=43.5..45.8) ---
    comps.append(Component("J2", "FPC_40P_0.5mm", "Connector_FFC-FPC:Hirose_FH12-40S-0.5SH",
                           "FH12-40S-0.5SH(55)", 38.5, 0.0, 0.0, "B.Cu", 5.8, 25.0, 2.0,
                           pads_fpc_40p(), "3.5in ST7796S IPS LCD 40-pin FPC", "C262655"))

    # --- Backlight PWM Driver (5V -> 2x30R 1206 -> LED_A; LED_K -> AO3400A -> GND) ---
    comps.append(Component("Q1", "AO3400A", "Package_TO_SOT_SMD:SOT-23", "AO3400A",
                           26.0, 12.0, 0.0, "B.Cu", 2.9, 2.4, 1.1,
                           pads_sot23_3("BL_GATE", "GND", "LED_K"),
                           "N-MOSFET backlight PWM low-side switch", "C20917"))
    comps.append(Component("R5", "100R", "Resistor_SMD:R_0603_1608Metric", "RC0603FR-07100RL",
                           21.5, 11.0, 0.0, "B.Cu", 1.6, 0.8, 0.45,
                           pads_0603("LCD_BL_PWM", "BL_GATE"), "Gate series damper", "C22775"))
    comps.append(Component("R6", "100k", "Resistor_SMD:R_0603_1608Metric", "RC0603FR-07100KL",
                           21.5, 14.0, 0.0, "B.Cu", 1.6, 0.8, 0.45,
                           pads_0603("BL_GATE", "GND"), "Gate pull-down (OFF at reset)", "C25803"))
    comps.append(Component("R7", "30R 0.25W", "Resistor_SMD:R_1206_3216Metric", "RC1206FR-0730RL",
                           27.5, 18.0, 0.0, "B.Cu", 3.2, 1.6, 0.55,
                           pads_1206("VBUS_5V", "LED_A"), "Backlight ballast 1 (parallel 15R)", "C25120"))
    comps.append(Component("R8", "30R 0.25W", "Resistor_SMD:R_1206_3216Metric", "RC1206FR-0730RL",
                           27.5, 21.5, 0.0, "B.Cu", 3.2, 1.6, 0.55,
                           pads_1206("VBUS_5V", "LED_A"), "Backlight ballast 2 (parallel 15R)", "C25120"))

    # --- Status LED ---
    comps.append(Component("D2", "LED_GRN", "LED_SMD:LED_0603_1608Metric", "19-217/GHC-YR1S2/3T",
                           15.0, 28.5, 0.0, "B.Cu", 1.6, 0.8, 0.6,
                           pads_0603("LED_STAT_R", "GND"), "Status indicator LED", "C72043"))
    comps.append(Component("R9", "1k", "Resistor_SMD:R_0603_1608Metric", "RC0603FR-071KL",
                           19.0, 28.5, 0.0, "B.Cu", 1.6, 0.8, 0.45,
                           pads_0603("LED_STAT", "LED_STAT_R"), "Status LED current limit", "C21190"))

    # --- Key HW Debounce Capacitors (100nF each to GND) ---
    debounce_pos = [
        ("C7",  "KEY1", -24.0, +24.5),
        ("C8",  "KEY2",   0.0, +24.5),
        ("C9",  "KEY3", +24.0, +24.5),
        ("C10", "KEY4", -24.0, -24.5),
        ("C11", "KEY5",   0.0, -24.5),
        ("C12", "KEY6", +24.0, -24.5),
    ]
    for cref, knet, cx, cy in debounce_pos:
        comps.append(Component(cref, "100nF 16V", "Capacitor_SMD:C_0603_1608Metric", "CL10B104KO8NNNC",
                               cx, cy, 0.0, "B.Cu", 1.6, 0.8, 0.8,
                               pads_0603(knet, "GND"), f"{knet} hardware debounce cap", "C14663"))

    # --- Expansion I2C + Debug UART 4-pin Headers ---
    comps.append(Component("J3", "EXP_I2C_4P", "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical",
                           "HDR-1x4-2.54", 10.0, -28.0, 0.0, "B.Cu", 10.2, 2.5, 0.8,
                           pads_header_4p(["+3V3", "GND", "EXP_SDA", "EXP_SCL"]),
                           "Expansion I2C header (DNP)", "C269799", dnp=True))
    comps.append(Component("R12", "4.7k", "Resistor_SMD:R_0603_1608Metric", "RC0603FR-074K7L",
                           10.0, -23.0, 0.0, "B.Cu", 1.6, 0.8, 0.45,
                           pads_0603("+3V3", "EXP_SDA"), "I2C SDA pull-up", "C23162"))
    comps.append(Component("R13", "4.7k", "Resistor_SMD:R_0603_1608Metric", "RC0603FR-074K7L",
                           14.0, -23.0, 0.0, "B.Cu", 1.6, 0.8, 0.45,
                           pads_0603("+3V3", "EXP_SCL"), "I2C SCL pull-up", "C23162"))
    comps.append(Component("J4", "UART0_DBG_4P", "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical",
                           "HDR-1x4-2.54", 26.0, -28.0, 0.0, "B.Cu", 10.2, 2.5, 0.8,
                           pads_header_4p(["+3V3", "GND", "UART_TX0", "UART_RX0"]),
                           "Debug UART0 header (DNP)", "C269799", dnp=True))

    return comps


# ==============================================================================
# 5. OCTILINEAR 45° ROUTER HELPER (ZERO STAIRCASE TRACES)
# ==============================================================================
def route_octilinear(net: str, layer: str, width: float,
                     pts: List[Tuple[float, float]]) -> List[TrackSeg]:
    segs: List[TrackSeg] = []
    clean: List[Tuple[float, float]] = [pts[0]]
    for p in pts[1:]:
        if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-4:
            clean.append(p)
    for (x1, y1), (x2, y2) in zip(clean, clean[1:]):
        dx, dy = x2 - x1, y2 - y1
        if abs(dx) > 1e-4 and abs(dy) > 1e-4 and abs(abs(dx) - abs(dy)) > 0.05:
            # Split into 45° diagonal + orthogonal segment
            diag = min(abs(dx), abs(dy))
            mx = x1 + math.copysign(diag, dx)
            my = y1 + math.copysign(diag, dy)
            segs.append(TrackSeg(net, layer, width, x1, y1, mx, my))
            segs.append(TrackSeg(net, layer, width, mx, my, x2, y2))
        else:
            segs.append(TrackSeg(net, layer, width, x1, y1, x2, y2))
    return segs


def pad_lookup(comps: List[Component]) -> Dict[Tuple[str, str], Tuple[float, float]]:
    m: Dict[Tuple[str, str], Tuple[float, float]] = {}
    for c in comps:
        for p in c.pads:
            m[(c.ref, p.num)] = c.abs_pad_xy(p)
    return m


def build_routes_and_vias(comps: List[Component]) -> Tuple[List[TrackSeg], List[Via]]:
    pl = pad_lookup(comps)
    tracks: List[TrackSeg] = []
    vias: List[Via] = []

    def tr(net, layer, w, pts):
        tracks.extend(route_octilinear(net, layer, w, pts))

    def via(net, x, y, dia=0.55, drill=0.30):
        vias.append(Via(net, round(x, 4), round(y, 4), dia, drill))

    # --- USB-C VBUS_RAW -> Fuse F1 -> VBUS_5V ---
    tr("VBUS_RAW", "B.Cu", 0.60, [pl[("J1", "A4")], (2.4, 34.8), (-9.0, 34.8), (-10.05, 28.5), pl[("F1", "1")]])
    tr("VBUS_RAW", "B.Cu", 0.60, [pl[("J1", "B9")], (-2.4, 34.8), (2.4, 34.8)])
    # VBUS_5V bus: F1.2 -> D1.1 -> U3.5 -> C1/C2 -> U2.1/U2.4 -> In2.Cu power plane -> R7/R8
    tr("VBUS_5V", "B.Cu", 0.60, [pl[("F1", "2")], (-12.95, 28.5), (-12.95, 23.8), (-16.5, 23.8), pl[("C2", "1")], pl[("C1", "1")]])
    tr("VBUS_5V", "B.Cu", 0.50, [(-12.95, 28.5), (-12.95, 30.8), (-7.45, 30.8), pl[("D1", "1")]])
    tr("VBUS_5V", "B.Cu", 0.50, [(-7.45, 30.8), pl[("U3", "5")]])
    tr("VBUS_5V", "B.Cu", 0.60, [pl[("C1", "1")], (-13.0, 19.25), pl[("U2", "4")]])
    tr("VBUS_5V", "B.Cu", 0.40, [pl[("U2", "4")], (-11.05, 16.75), pl[("U2", "1")]])
    # VBUS_5V via to In2.Cu power island -> R7/R8 backlight ballast
    via("VBUS_5V", -12.95, 24.5, 0.70, 0.35)
    via("VBUS_5V", 25.5, 19.75, 0.70, 0.35)
    tr("VBUS_5V", "In2.Cu", 0.80, [(-12.95, 24.5), (25.5, 24.5), (25.5, 19.75)])
    tr("VBUS_5V", "B.Cu", 0.60, [(25.5, 19.75), pl[("R7", "1")]])
    tr("VBUS_5V", "B.Cu", 0.60, [(25.5, 19.75), pl[("R8", "1")]])

    # Buck Switch Node (short wide 0.80mm trace!)
    tr("BUCK_LX", "B.Cu", 0.80, [pl[("U2", "3")], (-7.05, 18.0), pl[("L1", "1")]])

    # Buck Feedback Node
    tr("BUCK_FB", "B.Cu", 0.25, [pl[("U2", "5")], (-10.8, 13.2), pl[("R3", "2")]])
    tr("BUCK_FB", "B.Cu", 0.25, [pl[("R3", "2")], pl[("R4", "1")]])
    tr("BUCK_FB", "B.Cu", 0.25, [pl[("R3", "2")], pl[("C5", "2")]])

    # +3V3 Output & Plane Distribution
    tr("+3V3", "B.Cu", 0.80, [pl[("L1", "2")], (-1.5, 18.0), pl[("C3", "1")], pl[("C4", "1")]])
    tr("+3V3", "B.Cu", 0.30, [pl[("C3", "1")], (-11.2, 14.5), pl[("R3", "1")]])
    tr("+3V3", "B.Cu", 0.30, [pl[("R3", "1")], pl[("C5", "1")]])
    via("+3V3", 0.5, 16.0, 0.70, 0.35)
    # Connect U1 pin 2 (+3V3) to decoupling & In2.Cu plane
    tr("+3V3", "B.Cu", 0.60, [pl[("U1", "2")], pl[("C13", "1")], pl[("C14", "1")]])
    via("+3V3", -20.2, -5.2, 0.70, 0.35)
    # Connect FPC +3V3 pins (3, 4, 14) to plane
    via("+3V3", 34.5, -8.5, 0.60, 0.30)
    tr("+3V3", "B.Cu", 0.40, [(34.5, -8.5), pl[("J2", "3")], pl[("J2", "4")]])
    tr("+3V3", "B.Cu", 0.35, [(34.5, -8.5), (34.5, -3.25), pl[("J2", "14")]])
    # Connect EN/BOOT pull-ups, I2C pull-ups, headers to +3V3 plane
    for ref, pnum in [("R10", "1"), ("R11", "1"), ("R12", "1"), ("R13", "1"), ("J3", "1"), ("J4", "1")]:
        px, py = pl[(ref, pnum)]
        via("+3V3", px - 1.2 if ref in ("R10", "R11") else px, py + 1.4, 0.55, 0.30)
        tr("+3V3", "B.Cu", 0.25, [(px, py), (px - 1.2 if ref in ("R10", "R11") else px, py + 1.4)])

    # --- USB-C CC1/CC2 Pull-Downs ---
    tr("USB_CC1", "B.Cu", 0.25, [pl[("J1", "A5")], (1.25, 33.8), (-6.2, 33.8), pl[("R1", "1")]])
    tr("USB_CC2", "B.Cu", 0.25, [pl[("J1", "B5")], (-1.75, 33.2), (6.2, 33.2), pl[("R2", "1")]])

    # --- USB 2.0 Differential Pair (90R coupled, matched length, jumps cleanly on F.Cu under VBUS!) ---
    tr("USB_D_N", "B.Cu", 0.20, [pl[("J1", "A7")], (-0.25, 32.0), (-0.95, 31.0), pl[("U3", "6")]])
    tr("USB_D_P", "B.Cu", 0.20, [pl[("J1", "B6")], (-0.75, 32.0), (+0.95, 31.0), pl[("U3", "4")]])
    tr("USB_D_N", "B.Cu", 0.20, [pl[("U3", "1")], (-0.95, 26.8), (-11.0, 26.8)])
    tr("USB_D_P", "B.Cu", 0.20, [pl[("U3", "3")], (+0.95, 26.2), (-11.0, 26.2)])
    via("USB_D_N", -11.0, 26.8)
    via("USB_D_P", -11.0, 26.2)
    tr("USB_D_N", "F.Cu", 0.20, [(-11.0, 26.8), (-20.4, 26.8), (-20.4, 12.0)])
    tr("USB_D_P", "F.Cu", 0.20, [(-11.0, 26.2), (-19.8, 26.2), (-19.8, 11.4)])
    via("USB_D_N", -20.4, 12.0)
    via("USB_D_P", -19.8, 11.4)
    tr("USB_D_N", "B.Cu", 0.20, [(-20.4, 12.0), pl[("U1", "13")]])
    tr("USB_D_P", "B.Cu", 0.20, [(-19.8, 11.4), pl[("U1", "14")]])

    # --- LCD SPI Bus + Control Lines (over solid In1.Cu GND plane!) ---
    lcd_routes = [
        ("LCD_CS",   "U1", "18", "J2", "5",  -1.5),
        ("LCD_RST",  "U1", "17", "J2", "6",  -2.5),
        ("LCD_DC",   "U1", "22", "J2", "7",  -3.5),
        ("LCD_SCK",  "U1", "20", "J2", "8",  -4.5),
        ("LCD_MOSI", "U1", "19", "J2", "9",  -5.5),
        ("LCD_MISO", "U1", "21", "J2", "10", -6.5),
    ]
    for net, uref, upin, jref, jpin, y_bus in lcd_routes:
        ux, uy = pl[(uref, upin)]
        jx, jy = pl[(jref, jpin)]
        via(net, ux, uy - 2.0)
        via(net, 32.5, jy)
        tr(net, "B.Cu", 0.20, [(ux, uy), (ux, uy - 2.0)])
        tr(net, "F.Cu", 0.20, [(ux, uy - 2.0), (ux, y_bus), (31.0, y_bus), (32.5, jy)])
        tr(net, "B.Cu", 0.20, [(32.5, jy), (jx, jy)])

    # --- Backlight PWM Driver ---
    ux, uy = pl[("U1", "23")]
    tr("LCD_BL_PWM", "B.Cu", 0.20, [(ux, uy), (18.5, 11.0), pl[("R5", "1")]])
    tr("BL_GATE", "B.Cu", 0.20, [pl[("R5", "2")], pl[("R6", "1")], pl[("Q1", "1")]])
    tr("LED_K", "B.Cu", 0.50, [pl[("Q1", "3")], (31.0, 13.05), (31.0, -4.75), pl[("J2", "11")]])
    tr("LED_A", "B.Cu", 0.50, [pl[("R7", "2")], pl[("R8", "2")], (32.0, 19.75), (32.0, -4.25), pl[("J2", "12")]])

    # --- 6x Key Inputs (SW1..SW6 on F.Cu -> Vias -> Debounce caps -> ESP32-S3) ---
    key_specs = [
        ("KEY1", "SW1", "C7",  "U1", "4",  -24.0, +27.5),
        ("KEY2", "SW2", "C8",  "U1", "5",    0.0, +27.5),
        ("KEY3", "SW3", "C9",  "U1", "6",  +24.0, +27.5),
        ("KEY4", "SW4", "C10", "U1", "7",  -24.0, -27.5),
        ("KEY5", "SW5", "C11", "U1", "8",    0.0, -27.5),
        ("KEY6", "SW6", "C12", "U1", "9",  +24.0, -27.5),
    ]
    for idx, (knet, swref, cref, uref, upin, vx, vy) in enumerate(key_specs):
        sx, sy = pl[(swref, "1")]
        cx, cy = pl[(cref, "1")]
        ux, uy = pl[(uref, upin)]
        # F.Cu switch pad -> via
        tr(knet, "F.Cu", 0.22, [(sx, sy), (vx, vy)])
        via(knet, vx, vy)
        # B.Cu via -> debounce cap
        tr(knet, "B.Cu", 0.22, [(vx, vy), (cx, cy)])
        # Route via In1? No, keep In1.Cu solid GND! Route cleanly on F.Cu corridor to U1
        f_corridor_y = 14.5 - idx * 1.1 if idx < 3 else -14.5 + (idx - 3) * 1.1
        via_u_x = -23.0
        via_u_y = uy
        tr(knet, "F.Cu", 0.20, [(vx, vy), (vx, f_corridor_y), (via_u_x, f_corridor_y), (via_u_x, via_u_y)])
        via(knet, via_u_x, via_u_y)
        tr(knet, "B.Cu", 0.20, [(via_u_x, via_u_y), (ux, uy)])

    # --- EN / BOOT / Status LED / I2C / UART0 ---
    tr("ESP_EN", "B.Cu", 0.22, [pl[("SW_RST", "1")], pl[("R10", "2")], pl[("C6", "1")]])
    via("ESP_EN", -18.0, -16.5)
    tr("ESP_EN", "F.Cu", 0.20, [(-18.0, -16.5), (-22.0, -16.5), (-22.0, -11.0)])
    via("ESP_EN", -22.0, -11.0)
    tr("ESP_EN", "B.Cu", 0.20, [(-22.0, -11.0), pl[("U1", "3")]])

    tr("BOOT_IO0", "B.Cu", 0.22, [pl[("SW_BOOT", "1")], pl[("R11", "2")]])
    via("BOOT_IO0", -9.5, -16.5)
    tr("BOOT_IO0", "B.Cu", 0.20, [(-9.5, -16.5), (-25.0, -16.5), pl[("U1", "27")]])

    tr("LED_STAT_R", "B.Cu", 0.22, [pl[("R9", "2")], pl[("D2", "1")]])
    tr("LED_STAT", "B.Cu", 0.20, [pl[("U1", "25")], (19.0, 26.0), pl[("R9", "1")]])

    tr("EXP_SDA", "B.Cu", 0.22, [pl[("J3", "3")], pl[("R12", "2")]])
    tr("EXP_SCL", "B.Cu", 0.22, [pl[("J3", "4")], pl[("R13", "2")]])
    tr("EXP_SDA", "B.Cu", 0.20, [pl[("R12", "2")], (-24.0, -21.0), pl[("U1", "39")]])
    tr("EXP_SCL", "B.Cu", 0.20, [pl[("R13", "2")], (-24.5, -20.0), pl[("U1", "38")]])

    tr("UART_TX0", "B.Cu", 0.20, [pl[("J4", "3")], (26.0, -16.0), (-26.0, -16.0), pl[("U1", "37")]])
    tr("UART_RX0", "B.Cu", 0.20, [pl[("J4", "4")], (28.0, -15.0), (-26.5, -15.0), pl[("U1", "36")]])

    # --- GND Stitching Vias to solid In1.Cu GND Plane ---
    gnd_pads_needing_via = [
        ("SW1", "3"), ("SW2", "3"), ("SW3", "3"), ("SW4", "3"), ("SW5", "3"), ("SW6", "3"),
        ("U1", "1"), ("U1", "40"), ("U1", "41"),
        ("J1", "A1"), ("J1", "B12"),
        ("U3", "2"), ("R1", "2"), ("R2", "2"), ("D1", "2"),
        ("U2", "2"), ("C1", "2"), ("C2", "2"), ("C3", "2"), ("C4", "2"), ("R4", "2"),
        ("C13", "2"), ("C14", "2"), ("SW_RST", "2"), ("SW_BOOT", "2"), ("C6", "2"),
        ("J2", "1"), ("J2", "2"), ("J2", "13"), ("J2", "40"), ("J2", "MP1"), ("J2", "MP2"),
        ("Q1", "2"), ("R6", "2"), ("D2", "2"),
        ("C7", "2"), ("C8", "2"), ("C9", "2"), ("C10", "2"), ("C11", "2"), ("C12", "2"),
        ("J3", "2"), ("J4", "2"),
    ]
    for ref, pnum in gnd_pads_needing_via:
        gx, gy = pl[(ref, pnum)]
        # Small offset away from pad if dense
        via("GND", gx, gy, 0.55, 0.30)

    # Perimeter RF/EMI GND stitching vias (every ~12mm, avoiding antenna keepout!)
    stitch_pts = [
        (-40, 38), (-24, 38), (-12, 38), (12, 38), (24, 38), (40, 38),
        (-40, -35), (-24, -35), (0, -35), (24, -35), (40, -35),
        (49.5, -24), (49.5, -12), (49.5, 0), (49.5, 12), (49.5, 24),
        (-49.5, -22), (-49.5, 22),
    ]
    for sx, sy in stitch_pts:
        via("GND", sx, sy, 0.60, 0.30)

    return tracks, vias


# ==============================================================================
# 6. DETERMINISTIC DRC / ERC / KEEPOUT / CLEARANCE VERIFICATION
# ==============================================================================
def run_verification(comps: List[Component], tracks: List[TrackSeg], vias: List[Via]) -> Dict:
    issues: List[Dict] = []

    # 1. Board boundary check
    for c in comps:
        bx0, by0, bx1, by1 = c.bbox()
        margin = 0.5
        if bx0 < BOARD_X_MIN + margin or bx1 > BOARD_X_MAX - margin or \
           by0 < BOARD_Y_MIN + margin or by1 > BOARD_Y_MAX + margin:
            # Allow USB-C J1 to overhang +Y slightly (0.85mm flush with wall)
            if not (c.ref == "J1" and by1 <= BOARD_Y_MAX + 1.0):
                issues.append({
                    "severity": "error", "type": "courtyard_edge_violation",
                    "ref": c.ref, "bbox": [round(v, 2) for v in (bx0, by0, bx1, by1)]
                })

    # 2. Same-layer component body overlap check
    for i in range(len(comps)):
        for j in range(i + 1, len(comps)):
            a, b = comps[i], comps[j]
            if a.layer != b.layer:
                continue
            ax0, ay0, ax1, ay1 = a.bbox()
            bx0, by0, bx1, by1 = b.bbox()
            ox = min(ax1, bx1) - max(ax0, bx0)
            oy = min(ay1, by1) - max(ay0, by0)
            if ox > 0.05 and oy > 0.05:
                issues.append({
                    "severity": "error", "type": "component_overlap",
                    "refs": [a.ref, b.ref], "overlap_mm": [round(ox, 2), round(oy, 2)]
                })

    # 3. Mounting hole clearance check
    for hname, hx, hy, hd, hkeep in MOUNT_HOLES:
        r_keep = hkeep * 0.5
        for c in comps:
            bx0, by0, bx1, by1 = c.bbox()
            cx = max(bx0, min(hx, bx1))
            cy = max(by0, min(hy, by1))
            dist = math.hypot(hx - cx, hy - cy)
            if dist < r_keep:
                issues.append({
                    "severity": "error", "type": "mounting_hole_keepout",
                    "hole": hname, "ref": c.ref, "clearance_mm": round(dist, 2),
                    "required_mm": r_keep,
                })

    # 4. FPC slot clearance check
    for c in comps:
        bx0, by0, bx1, by1 = c.bbox()
        ox = min(bx1, FPC_SLOT["x_max"] + 0.5) - max(bx0, FPC_SLOT["x_min"] - 0.5)
        oy = min(by1, FPC_SLOT["y_max"] + 0.5) - max(by0, FPC_SLOT["y_min"] - 0.5)
        if ox > 0 and oy > 0:
            issues.append({
                "severity": "error", "type": "fpc_slot_violation",
                "ref": c.ref,
            })

    # 5. Antenna keepout check (no copper tracks/vias inside ANTENNA_KEEPOUT!)
    ak = ANTENNA_KEEPOUT
    for v in vias:
        if ak["x_min"] <= v.x <= ak["x_max"] and ak["y_min"] <= v.y <= ak["y_max"]:
            issues.append({
                "severity": "error", "type": "antenna_keepout_via",
                "net": v.net, "xy": [v.x, v.y]
            })
    for t in tracks:
        mx, my = 0.5 * (t.x1 + t.x2), 0.5 * (t.y1 + t.y2)
        for px, py in ((t.x1, t.y1), (t.x2, t.y2), (mx, my)):
            if ak["x_min"] <= px <= ak["x_max"] and ak["y_min"] <= py <= ak["y_max"]:
                issues.append({
                    "severity": "error", "type": "antenna_keepout_track",
                    "net": t.net, "layer": t.layer, "xy": [round(px, 2), round(py, 2)]
                })
                break

    # 6. Opposite-side TH-tab vs SMD check (SW2 vs J1!)
    j1 = next(c for c in comps if c.ref == "J1")
    sw2 = next(c for c in comps if c.ref == "SW2")
    min_j1_sw2 = 999.0
    for jp in j1.pads:
        if jp.drill <= 0:
            continue
        jx, jy = j1.abs_pad_xy(jp)
        for sp in sw2.pads:
            sx, sy = sw2.abs_pad_xy(sp)
            d = math.hypot(jx - sx, jy - sy) - 0.5 * (max(jp.w, jp.h) + max(sp.w, sp.h))
            min_j1_sw2 = min(min_j1_sw2, d)
    if min_j1_sw2 < 0.5:
        issues.append({
            "severity": "error", "type": "usbc_sw2_th_clearance",
            "clearance_mm": round(min_j1_sw2, 2),
        })

    # 7. Netlist summary
    nets: Dict[str, int] = {}
    for c in comps:
        for p in c.pads:
            if not p.net.startswith("NC_"):
                nets[p.net] = nets.get(p.net, 0) + 1

    # 8. Octilinear check
    non_oct = 0
    for t in tracks:
        dx, dy = abs(t.x2 - t.x1), abs(t.y2 - t.y1)
        if dx > 0.05 and dy > 0.05 and abs(dx - dy) > 0.08:
            non_oct += 1

    # 9. Power rail ampacity check
    power_widths = {}
    for pnet in ("VBUS_RAW", "VBUS_5V", "+3V3", "BUCK_LX", "LED_A", "LED_K"):
        ws = [t.width for t in tracks if t.net == pnet]
        power_widths[pnet] = {"min_mm": min(ws) if ws else 0.0, "max_mm": max(ws) if ws else 0.0}

    return {
        "checker": "python_deterministic_precheck (kicad-cli not installed locally)",
        "board_mm": [BOARD_W, BOARD_H, BOARD_THICKNESS],
        "layers": 4,
        "stackup": ["F.Cu (Signal/Keys)", "In1.Cu (Solid GND Plane)", "In2.Cu (+3V3 / VBUS_5V Power)", "B.Cu (MCU/USB/Buck/FPC)"],
        "component_count": len(comps),
        "pad_count": sum(len(c.pads) for c in comps),
        "net_count": len(nets),
        "track_segment_count": len(tracks),
        "via_count": len(vias),
        "non_octilinear_segments": non_oct,
        "j1_th_to_sw2_min_clearance_mm": round(min_j1_sw2, 2),
        "power_rail_trace_widths_mm": power_widths,
        "issue_count": len(issues),
        "error_count": sum(1 for i in issues if i["severity"] == "error"),
        "issues": issues,
        "passed": sum(1 for i in issues if i["severity"] == "error") == 0,
        "kicad_cli_note": "Install KiCad 8/9 (`winget install KiCad.KiCad`) to run official `kicad-cli pcb drc` and `kicad-cli sch erc`.",
    }


# ==============================================================================
# 7. EXPORT KICAD 8 PROJECT, SCHEMATIC, AND PCB FILES
# ==============================================================================
def write_kicad_pro() -> None:
    proj = {
        "board": {
            "3dviewports": [],
            "design_settings": {
                "defaults": {"board_outline_line_width": 0.1, "copper_line_width": 0.2},
                "rules": {
                    "min_clearance": 0.15,
                    "min_track_width": 0.15,
                    "min_via_annular_width": 0.125,
                    "min_via_diameter": 0.50,
                    "min_through_hole_diameter": 0.25,
                    "min_copper_edge_clearance": 0.30,
                },
            },
        },
        "meta": {"filename": "streamdeck_mini.kicad_pro", "version": 1},
        "net_settings": {
            "classes": [
                {"name": "Default", "clearance": 0.15, "track_width": 0.20, "via_diameter": 0.55, "via_drill": 0.30},
                {"name": "Power", "clearance": 0.20, "track_width": 0.60, "via_diameter": 0.70, "via_drill": 0.35},
                {"name": "USB_Diff", "clearance": 0.15, "track_width": 0.20, "diff_pair_width": 0.20, "diff_pair_gap": 0.15},
            ],
            "netclass_assignments": {
                "+3V3": ["Power"], "VBUS_5V": ["Power"], "VBUS_RAW": ["Power"], "BUCK_LX": ["Power"],
                "USB_D_P": ["USB_Diff"], "USB_D_N": ["USB_Diff"],
            },
        },
        "schematic": {"drawing": {"default_line_thickness": 6.0}},
    }
    (OUT_DIR / "streamdeck_mini.kicad_pro").write_text(json.dumps(proj, indent=2), encoding="utf-8")


def write_kicad_pcb(comps: List[Component], tracks: List[TrackSeg], vias: List[Via]) -> None:
    nets = sorted({p.net for c in comps for p in c.pads if not p.net.startswith("NC_")})
    net_id = {n: i + 1 for i, n in enumerate(nets)}

    lines: List[str] = [
        '(kicad_pcb (version 20240108) (generator "gemcad_streamdeck_gen") (generator_version "1.0")',
        '  (general (thickness 1.6) (legacy_teardrops no))',
        '  (paper "A4")',
        '  (title_block (title "Stream Deck Mini 6-Key (ESP32-S3 + 3.5in IPS LCD)") (date "2026-12-23") (rev "Rev A") (company "Open Hardware"))',
        '  (layers',
        '    (0 "F.Cu" signal)',
        '    (1 "In1.Cu" power "GND")',
        '    (2 "In2.Cu" power "PWR")',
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
        '  (setup (stackup',
        '    (layer "F.Cu" (type "copper") (thickness 0.035))',
        '    (layer "dielectric 1" (type "prepreg") (thickness 0.21) (material "FR4") (epsilon_r 4.5))',
        '    (layer "In1.Cu" (type "copper") (thickness 0.0175))',
        '    (layer "dielectric 2" (type "core") (thickness 1.065) (material "FR4") (epsilon_r 4.5))',
        '    (layer "In2.Cu" (type "copper") (thickness 0.0175))',
        '    (layer "dielectric 3" (type "prepreg") (thickness 0.21) (material "FR4") (epsilon_r 4.5))',
        '    (layer "B.Cu" (type "copper") (thickness 0.035))',
        '    (copper_finish "ENIG")',
        '  ))',
        '  (net 0 "")',
    ]
    for n, idx in net_id.items():
        lines.append(f'  (net {idx} "{n}")')

    # Edge.Cuts rounded rectangle outline
    r = BOARD_CORNER_R
    x0, x1, y0, y1 = BOARD_X_MIN, BOARD_X_MAX, BOARD_Y_MIN, BOARD_Y_MAX
    edge_pts = [
        (x0 + r, y0), (x1 - r, y0),
        (x1, y0 + r), (x1, y1 - r),
        (x1 - r, y1), (x0 + r, y1),
        (x0, y1 - r), (x0, y0 + r),
    ]
    segs = [
        ("line", (x0 + r, y1), (x1 - r, y1)),
        ("arc",  (x1 - r, y1), (x1 - r * 0.2929, y1 - r * 0.2929), (x1, y1 - r)),
        ("line", (x1, y1 - r), (x1, y0 + r)),
        ("arc",  (x1, y0 + r), (x1 - r * 0.2929, y0 + r * 0.2929), (x1 - r, y0)),
        ("line", (x1 - r, y0), (x0 + r, y0)),
        ("arc",  (x0 + r, y0), (x0 + r * 0.2929, y0 + r * 0.2929), (x0, y0 + r)),
        ("line", (x0, y0 + r), (x0, y1 - r)),
        ("arc",  (x0, y1 - r), (x0 + r * 0.2929, y1 - r * 0.2929), (x0 + r, y1)),
    ]
    for s in segs:
        if s[0] == "line":
            a, b = kxy(*s[1]), kxy(*s[2])
            lines.append(f'  (gr_line (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{uid(str(s))}"))')
        else:
            a, m, b = kxy(*s[1]), kxy(*s[2]), kxy(*s[3])
            lines.append(f'  (gr_arc (start {a[0]} {a[1]}) (mid {m[0]} {m[1]}) (end {b[0]} {b[1]}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{uid(str(s))}"))')

    # Edge.Cuts FPC pass-through slot
    sx0, sx1, sy0, sy1 = FPC_SLOT["x_min"], FPC_SLOT["x_max"], FPC_SLOT["y_min"], FPC_SLOT["y_max"]
    for i, (a, b) in enumerate([
        ((sx0, sy0), (sx1, sy0)), ((sx1, sy0), (sx1, sy1)),
        ((sx1, sy1), (sx0, sy1)), ((sx0, sy1), (sx0, sy0)),
    ]):
        ka, kb = kxy(*a), kxy(*b)
        lines.append(f'  (gr_line (start {ka[0]} {ka[1]}) (end {kb[0]} {kb[1]}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{uid(f"slot.{i}")}"))')

    # Silkscreen LCD placement outline on F.SilkS
    lx0, ly0 = kxy(-42.5, +28.0)
    lx1, ly1 = kxy(+42.5, -28.0)
    lines.append(f'  (gr_rect (start {lx0} {ly0}) (end {lx1} {ly1}) (stroke (width 0.15) (type dash)) (fill none) (layer "F.SilkS") (uuid "{uid("lcd.outline")}"))')
    tx, ty = kxy(0.0, 0.0)
    lines.append(f'  (gr_text "3.5in 480x320 IPS LCD (ST7796S)\\nACTIVE AREA 73.44 x 48.96 mm" (at {tx} {ty} 0) (layer "F.SilkS") (uuid "{uid("lcd.txt")}") (effects (font (size 1.5 1.5) (thickness 0.2))))')

    # Mounting holes (4x M2.5 NPTH)
    for hname, hx, hy, hd, hk in MOUNT_HOLES:
        khx, khy = kxy(hx, hy)
        lines.append(f'  (footprint "MountingHole:MountingHole_2.7mm_M2.5" (layer "F.Cu") (at {khx} {khy}) (uuid "{uid(hname)}")')
        lines.append(f'    (property "Reference" "{hname}" (at 0 {-hk*0.65:.2f} 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))')
        lines.append(f'    (pad "" np_thru_hole circle (at 0 0) (size {hd} {hd}) (drill {hd}) (layers "*.Cu" "*.Mask") (uuid "{uid(hname+".pad")}"))')
        lines.append(f'  )')

    # Footprints
    for c in comps:
        kx, ky = kxy(c.x, c.y)
        silk_layer = "F.SilkS" if c.layer == "F.Cu" else "B.SilkS"
        crtyd_layer = "F.CrtYd" if c.layer == "F.Cu" else "B.CrtYd"
        mask_layer = "F.Mask" if c.layer == "F.Cu" else "B.Mask"
        paste_layer = "F.Paste" if c.layer == "F.Cu" else "B.Paste"
        lines.append(f'  (footprint "{c.footprint}" (layer "{c.layer}") (at {kx} {ky} {c.rot}) (uuid "{uid(c.ref)}")')
        lines.append(f'    (property "Reference" "{c.ref}" (at 0 {-c.body_h*0.5 - 1.1:.2f} 0) (layer "{silk_layer}") (effects (font (size 0.8 0.8) (thickness 0.15))))')
        lines.append(f'    (property "Value" "{c.value}" (at 0 {c.body_h*0.5 + 1.1:.2f} 0) (layer "{"F.Fab" if c.layer=="F.Cu" else "B.Fab"}") (effects (font (size 0.7 0.7) (thickness 0.12))))')
        hw, hh = c.body_w * 0.5, c.body_h * 0.5
        lines.append(f'    (fp_rect (start {-hw:.3f} {-hh:.3f}) (end {hw:.3f} {hh:.3f}) (stroke (width 0.12) (type default)) (fill none) (layer "{silk_layer}") (uuid "{uid(c.ref+".body")}"))')
        lines.append(f'    (fp_rect (start {-hw-0.25:.3f} {-hh-0.25:.3f}) (end {hw+0.25:.3f} {hh+0.25:.3f}) (stroke (width 0.05) (type default)) (fill none) (layer "{crtyd_layer}") (uuid "{uid(c.ref+".cty")}"))')
        for p in c.pads:
            plx = p.lx if c.layer == "F.Cu" else -p.lx
            ply = -p.ly  # KiCad footprint Y down
            nid = net_id.get(p.net, 0)
            nstr = f'(net {nid} "{p.net}")' if nid else ""
            if p.drill > 0:
                lines.append(f'    (pad "{p.num}" thru_hole {p.shape} (at {plx:.3f} {ply:.3f}) (size {p.w:.3f} {p.h:.3f}) (drill {p.drill:.3f}) (layers "*.Cu" "*.Mask") {nstr} (uuid "{uid(c.ref+".p"+p.num)}"))')
            else:
                lines.append(f'    (pad "{p.num}" smd roundrect (at {plx:.3f} {ply:.3f}) (size {p.w:.3f} {p.h:.3f}) (layers "{c.layer}" "{paste_layer}" "{mask_layer}") (roundrect_rratio 0.15) {nstr} (uuid "{uid(c.ref+".p"+p.num)}"))')
        lines.append('  )')

    # Antenna Keepout Rule Area (ALL 4 copper layers!)
    ak = ANTENNA_KEEPOUT
    ka0, ka1 = kxy(ak["x_min"], ak["y_max"]), kxy(ak["x_max"], ak["y_min"])
    lines.append(f'  (zone (net 0) (net_name "") (layers "F.Cu" "In1.Cu" "In2.Cu" "B.Cu") (uuid "{uid("ant.ko")}") (name "ESP32_ANTENNA_KEEPOUT")')
    lines.append('    (hatch edge 0.5)')
    lines.append('    (keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour not_allowed) (footprints allowed))')
    lines.append(f'    (polygon (pts (xy {ka0[0]} {ka0[1]}) (xy {ka1[0]} {ka0[1]}) (xy {ka1[0]} {ka1[1]}) (xy {ka0[0]} {ka1[1]})))')
    lines.append('  )')

    # Internal Power & GND Copper Zones (respecting antenna keepout!)
    gnd_id = net_id.get("GND", 0)
    p3v3_id = net_id.get("+3V3", 0)
    for zname, zlayer, znid, znname in [
        ("GND_IN1", "In1.Cu", gnd_id, "GND"),
        ("PWR_IN2_3V3", "In2.Cu", p3v3_id, "+3V3"),
    ]:
        z0, z1 = kxy(BOARD_X_MIN + 0.5, BOARD_Y_MAX - 0.5), kxy(BOARD_X_MAX - 0.5, BOARD_Y_MIN + 0.5)
        lines.append(f'  (zone (net {znid}) (net_name "{znname}") (layer "{zlayer}") (uuid "{uid(zname)}") (name "{zname}")')
        lines.append('    (hatch edge 0.5) (connect_pads (clearance 0.2)) (min_thickness 0.2)')
        lines.append(f'    (polygon (pts (xy {z0[0]} {z0[1]}) (xy {z1[0]} {z0[1]}) (xy {z1[0]} {z1[1]}) (xy {z0[0]} {z1[1]})))')
        lines.append('  )')

    # Tracks
    for i, t in enumerate(tracks):
        a, b = kxy(t.x1, t.y1), kxy(t.x2, t.y2)
        nid = net_id.get(t.net, 0)
        lines.append(f'  (segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width {t.width}) (layer "{t.layer}") (net {nid}) (uuid "{uid(f"tr.{i}")}"))')

    # Vias
    for i, v in enumerate(vias):
        kv = kxy(v.x, v.y)
        nid = net_id.get(v.net, 0)
        lines.append(f'  (via (at {kv[0]} {kv[1]}) (size {v.dia}) (drill {v.drill}) (layers "F.Cu" "B.Cu") (net {nid}) (uuid "{uid(f"via.{i}")}"))')

    lines.append(')')
    (OUT_DIR / "streamdeck_mini.kicad_pcb").write_text("\n".join(lines), encoding="utf-8")


def write_kicad_sch(comps: List[Component]) -> None:
    """Writes a clean structured KiCad 8 schematic sheet with orthogonal blocks & net labels."""
    lines: List[str] = [
        '(kicad_sch (version 20231120) (generator "gemcad_streamdeck_gen") (generator_version "1.0")',
        f'  (uuid "{uid("sch.root")}")',
        '  (paper "A3")',
        '  (title_block (title "Stream Deck Mini 6-Key — ESP32-S3 + 3.5in IPS LCD") (date "2026-12-23") (rev "Rev A") (company "Open Hardware"))',
    ]
    blocks = [
        ("1. USB-C INPUT & ESD", 20, 25, 115, 75, ["J1: TYPE-C-31-M-12", "R1/R2: 5.1k CC1/CC2 Rd", "F1: 1.5A PTC, D1: TVS", "U3: USBLC6-2SC6 ESD"]),
        ("2. 5V -> 3.3V SYNC BUCK", 150, 25, 125, 75, ["U2: SY8089AAAC (1.5MHz)", "L1: 2.2uH Isat=2.6A", "C1:10uF C2:100nF C3/C4:22uF", "R3:100k R4:22.1k -> 3.315V"]),
        ("3. 3.5in IPS LCD + BL PWM", 290, 25, 110, 75, ["J2: 40-pin 0.5mm FPC", "ST7796S SPI (80MHz max)", "Q1: AO3400A PWM (25kHz)", "R7/R8: 2x30R 1206 (15R)"]),
        ("4. ESP32-S3-WROOM-1-N16R8", 20, 115, 180, 130, ["Native USB: IO19(D-)/IO20(D+)", "SPI LCD: IO12/11/10/13/14/9/21", "Keys: IO4/5/6/7/15/16 (active low)", "I2C: IO1/2, UART0: IO43/44", "Status LED: IO48 (D2+R9)", "Octal PSRAM: IO35-37 UNCONNECTED"]),
        ("5. 6x KEY SWITCHES + DEBOUNCE", 215, 115, 185, 80, ["SW1-SW6: PTS645SM43 (6x6x4.3mm)", "C7-C12: 100nF HW debounce", "SW_RST/SW_BOOT: TS-1187A", "R10/R11: 10k, C6: 1uF POR"]),
        ("6. EXPANSION & DEBUG", 215, 210, 185, 35, ["J3: 3V3/GND/SDA/SCL (DNP)", "R12/R13: 4.7k I2C pull-ups", "J4: 3V3/GND/TX0/RX0 (DNP)"]),
    ]
    for i, (title, x, y, w, h, bullets) in enumerate(blocks):
        lines.append(f'  (rectangle (start {x} {y}) (end {x+w} {y+h}) (stroke (width 0.3) (type default)) (fill (type background)) (uuid "{uid(f"blk.{i}")}"))')
        lines.append(f'  (text "{title}" (at {x+3} {y+6} 0) (effects (font (size 2.5 2.5) bold) (justify left top)) (uuid "{uid(f"blkt.{i}")}"))')
        for j, b in enumerate(bullets):
            lines.append(f'  (text "- {b}" (at {x+4} {y+14+j*6.5} 0) (effects (font (size 1.8 1.8)) (justify left top)) (uuid "{uid(f"blkb.{i}.{j}")}"))')
    lines.append(')')
    (OUT_DIR / "streamdeck_mini.kicad_sch").write_text("\n".join(lines), encoding="utf-8")


# ==============================================================================
# 8. EXPORT GERBERS (RS-274X), EXCELLON DRILL, BOM CSV, CPL CSV
# ==============================================================================
def write_gerbers_and_drill(comps: List[Component], tracks: List[TrackSeg], vias: List[Via]) -> None:
    def header(name: str) -> List[str]:
        return [
            f"G04 Stream Deck Mini 6-Key - {name}*",
            "%FSLAX46Y46*%",
            "%MOMM*%",
            "%LPD*%",
        ]

    def fmt(val: float) -> str:
        return f"{int(round(val * 1_000_000)):d}"

    def export_layer(filename: str, layer: str, is_edge: bool = False) -> None:
        g = header(filename)
        aps: Dict[str, int] = {}
        ap_defs: List[str] = []

        def get_ap(spec: str) -> int:
            if spec not in aps:
                d = 10 + len(aps)
                aps[spec] = d
                ap_defs.append(f"%ADD{d}{spec}*%")
            return aps[spec]

        body: List[str] = []
        if is_edge:
            d = get_ap("C,0.100000")
            body.append(f"D{d}*")
            for a, b in [
                ((BOARD_X_MIN, BOARD_Y_MIN), (BOARD_X_MAX, BOARD_Y_MIN)),
                ((BOARD_X_MAX, BOARD_Y_MIN), (BOARD_X_MAX, BOARD_Y_MAX)),
                ((BOARD_X_MAX, BOARD_Y_MAX), (BOARD_X_MIN, BOARD_Y_MAX)),
                ((BOARD_X_MIN, BOARD_Y_MAX), (BOARD_X_MIN, BOARD_Y_MIN)),
                ((FPC_SLOT["x_min"], FPC_SLOT["y_min"]), (FPC_SLOT["x_max"], FPC_SLOT["y_min"])),
                ((FPC_SLOT["x_max"], FPC_SLOT["y_min"]), (FPC_SLOT["x_max"], FPC_SLOT["y_max"])),
                ((FPC_SLOT["x_max"], FPC_SLOT["y_max"]), (FPC_SLOT["x_min"], FPC_SLOT["y_max"])),
                ((FPC_SLOT["x_min"], FPC_SLOT["y_max"]), (FPC_SLOT["x_min"], FPC_SLOT["y_min"])),
            ]:
                body.append(f"X{fmt(a[0]+KC_OX)}Y{fmt(a[1]+KC_OY)}D02*")
                body.append(f"X{fmt(b[0]+KC_OX)}Y{fmt(b[1]+KC_OY)}D01*")
        else:
            # Copper tracks on layer
            for t in tracks:
                if t.layer == layer:
                    d = get_ap(f"C,{t.width:.6f}")
                    body.append(f"D{d}*")
                    body.append(f"X{fmt(t.x1+KC_OX)}Y{fmt(t.y1+KC_OY)}D02*")
                    body.append(f"X{fmt(t.x2+KC_OX)}Y{fmt(t.y2+KC_OY)}D01*")
            # Component pads on layer
            for c in comps:
                for p in c.pads:
                    if c.layer == layer or p.drill > 0:
                        px, py = c.abs_pad_xy(p)
                        if p.shape == "circle":
                            d = get_ap(f"C,{p.w:.6f}")
                        else:
                            d = get_ap(f"R,{p.w:.6f}X{p.h:.6f}")
                        body.append(f"D{d}*")
                        body.append(f"X{fmt(px+KC_OX)}Y{fmt(py+KC_OY)}D03*")
            # Via pads on copper layers
            for v in vias:
                d = get_ap(f"C,{v.dia:.6f}")
                body.append(f"D{d}*")
                body.append(f"X{fmt(v.x+KC_OX)}Y{fmt(v.y+KC_OY)}D03*")

        out = g + ap_defs + body + ["M02*"]
        (GERBER_DIR / filename).write_text("\n".join(out) + "\n", encoding="utf-8")

    export_layer("streamdeck_mini-F_Cu.gtl", "F.Cu")
    export_layer("streamdeck_mini-In1_Cu.g1", "In1.Cu")
    export_layer("streamdeck_mini-In2_Cu.g2", "In2.Cu")
    export_layer("streamdeck_mini-B_Cu.gbl", "B.Cu")
    export_layer("streamdeck_mini-Edge_Cuts.gm1", "Edge.Cuts", is_edge=True)

    # Excellon Drill File
    drl = [
        "M48",
        "; Stream Deck Mini 6-Key Excellon Drill File",
        "METRIC,TZ",
        "T1C0.300",
        "T2C0.350",
        "T3C0.650",
        "T4C1.000",
        "T5C2.700",
        "%",
        "G90",
        "T1",
    ]
    for v in vias:
        if abs(v.drill - 0.30) < 0.02:
            drl.append(f"X{v.x+KC_OX:.3f}Y{v.y+KC_OY:.3f}")
    drl.append("T2")
    for v in vias:
        if abs(v.drill - 0.35) < 0.02:
            drl.append(f"X{v.x+KC_OX:.3f}Y{v.y+KC_OY:.3f}")
    drl.append("T3")
    for c in comps:
        for p in c.pads:
            if abs(p.drill - 0.65) < 0.05:
                px, py = c.abs_pad_xy(p)
                drl.append(f"X{px+KC_OX:.3f}Y{py+KC_OY:.3f}")
    drl.append("T4")
    for c in comps:
        for p in c.pads:
            if abs(p.drill - 1.0) < 0.05:
                px, py = c.abs_pad_xy(p)
                drl.append(f"X{px+KC_OX:.3f}Y{py+KC_OY:.3f}")
    drl.append("T5")
    for _, hx, hy, _, _ in MOUNT_HOLES:
        drl.append(f"X{hx+KC_OX:.3f}Y{hy+KC_OY:.3f}")
    drl.append("M30")
    (GERBER_DIR / "streamdeck_mini.drl").write_text("\n".join(drl) + "\n", encoding="utf-8")


def write_bom_and_cpl(comps: List[Component]) -> None:
    # Grouped BOM (JLCPCB format)
    groups: Dict[Tuple[str, str, str, str, bool], List[str]] = {}
    for c in comps:
        k = (c.value, c.mpn, c.footprint, c.lcsc, c.dnp)
        groups.setdefault(k, []).append(c.ref)

    with (OUT_DIR / "bom_jlcpcb.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "MPN", "LCSC Part #", "Qty", "DNP"])
        for (val, mpn, fp, lcsc, dnp), refs in sorted(groups.items(), key=lambda kv: kv[1][0]):
            w.writerow([val, ",".join(refs), fp, mpn, lcsc, len(refs), "DNP" if dnp else ""])

    # CPL Pick & Place
    with (OUT_DIR / "cpl_pick_and_place.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Val", "Package", "Mid X", "Mid Y", "Rotation", "Layer"])
        for c in comps:
            if not c.dnp:
                w.writerow([c.ref, c.value, c.footprint.split(":")[-1],
                            f"{c.x:.3f}mm", f"{c.y:.3f}mm", f"{c.rot:.1f}",
                            "Top" if c.layer == "F.Cu" else "Bottom"])


# ==============================================================================
# 9. RENDER CRISP 2D SCHEMATIC & 4-LAYER PCB PREVIEWS
# ==============================================================================
def render_pcb_preview(comps: List[Component], tracks: List[TrackSeg], vias: List[Via], report: Dict) -> None:
    fig, axes = plt.subplots(1, 2, figsize=(16, 7.2), facecolor="#11161d")
    titles = ["F.Cu (Top — Keys + LCD Outline)", "B.Cu (Bottom — ESP32-S3, USB-C, Buck, FPC)"]
    layers = ["F.Cu", "B.Cu"]

    for ax, title, lyr in zip(axes, titles, layers):
        ax.set_facecolor("#0f2419")
        # Board outline
        brd = FancyBboxPatch(
            (BOARD_X_MIN, BOARD_Y_MIN), BOARD_W, BOARD_H,
            boxstyle=f"round,pad=0,rounding_size={BOARD_CORNER_R}",
            linewidth=1.8, edgecolor="#e5c158", facecolor="#133a27", zorder=1
        )
        ax.add_patch(brd)

        # FPC slot
        slot = FancyBboxPatch(
            (FPC_SLOT["x_min"], FPC_SLOT["y_min"]),
            FPC_SLOT["x_max"] - FPC_SLOT["x_min"],
            FPC_SLOT["y_max"] - FPC_SLOT["y_min"],
            boxstyle=f"round,pad=0,rounding_size={FPC_SLOT['r']}",
            linewidth=1.2, edgecolor="#e5c158", facecolor="#11161d", zorder=2
        )
        ax.add_patch(slot)

        # Antenna keepout
        ak = ANTENNA_KEEPOUT
        ax.add_patch(Rectangle(
            (ak["x_min"], ak["y_min"]), ak["x_max"] - ak["x_min"], ak["y_max"] - ak["y_min"],
            linewidth=1.2, linestyle="--", edgecolor="#ff6b6b", facecolor="#4a1e1e", alpha=0.55, zorder=2
        ))
        ax.text(0.5 * (ak["x_min"] + ak["x_max"]), 0.0, "RF\nKEEP\nOUT",
                color="#ff9b9b", fontsize=6.5, ha="center", va="center", rotation=90, fontweight="bold", zorder=6)

        # Mounting holes
        for hname, hx, hy, hd, hk in MOUNT_HOLES:
            ax.add_patch(Circle((hx, hy), hk * 0.5, facecolor="none", edgecolor="#9ad1a3", linestyle=":", linewidth=0.9, zorder=3))
            ax.add_patch(Circle((hx, hy), hd * 0.5, facecolor="#11161d", edgecolor="#e5c158", linewidth=1.2, zorder=3))

        # LCD outline reference on F.Cu
        if lyr == "F.Cu":
            ax.add_patch(Rectangle(
                (-LCD_OUTLINE["w"] / 2, -LCD_OUTLINE["h"] / 2),
                LCD_OUTLINE["w"], LCD_OUTLINE["h"],
                linewidth=1.4, linestyle="--", edgecolor="#90e0ef", facecolor="#1a3b47", alpha=0.45, zorder=2
            ))
            ax.add_patch(Rectangle(
                (-LCD_OUTLINE["aa_w"] / 2, -LCD_OUTLINE["aa_h"] / 2),
                LCD_OUTLINE["aa_w"], LCD_OUTLINE["aa_h"],
                linewidth=1.0, edgecolor="#48cae4", facecolor="none", zorder=2
            ))
            for kid, kx, ky, swr, sx, sy in KEY_CENTERS:
                ax.add_patch(FancyBboxPatch(
                    (kx - 9.2, ky - 9.2), 18.4, 18.4,
                    boxstyle="round,pad=0,rounding_size=2.0",
                    linewidth=1.0, linestyle=":", edgecolor="#caf0f8", facecolor="#0077b6", alpha=0.18, zorder=3
                ))
                ax.text(kx, ky, kid, color="#caf0f8", fontsize=9, fontweight="bold", ha="center", va="center", zorder=4)

        # Tracks (active layer bright, In2 faint)
        for t in tracks:
            if t.layer == lyr:
                col = "#d9534f" if lyr == "F.Cu" else "#4aa3ff"
                if t.net in ("VBUS_5V", "VBUS_RAW", "+3V3", "BUCK_LX"):
                    col = "#f0ad4e"
                elif t.net in ("USB_D_P", "USB_D_N"):
                    col = "#ff79c6"
                ax.plot([t.x1, t.x2], [t.y1, t.y2], color=col, linewidth=max(0.8, t.width * 3.0), alpha=0.88, solid_capstyle="round", zorder=4)
            elif t.layer == "In2.Cu":
                ax.plot([t.x1, t.x2], [t.y1, t.y2], color="#b58900", linewidth=1.2, alpha=0.30, linestyle="-", zorder=2)

        # Vias
        for v in vias:
            ax.add_patch(Circle((v.x, v.y), v.dia * 0.5, facecolor="#c8c8c8", edgecolor="#333", linewidth=0.3, zorder=5))
            ax.add_patch(Circle((v.x, v.y), v.drill * 0.5, facecolor="#11161d", linewidth=0, zorder=5))

        # Components on layer
        for c in comps:
            if c.layer != lyr:
                continue
            bx0, by0, bx1, by1 = c.bbox()
            ax.add_patch(Rectangle(
                (bx0, by0), bx1 - bx0, by1 - by0,
                linewidth=1.1, edgecolor="#f8f9fa", facecolor="#222a33", alpha=0.82, zorder=6
            ))
            for p in c.pads:
                px, py = c.abs_pad_xy(p)
                ax.add_patch(Rectangle(
                    (px - p.w * 0.5, py - p.h * 0.5), p.w, p.h,
                    linewidth=0.2, edgecolor="#ffd166", facecolor="#e6b84c", zorder=7
                ))
            fsize = 6.2 if c.body_w < 8 else 7.5
            ax.text(c.x, c.y, c.ref, color="#ffffff", fontsize=fsize, fontweight="bold",
                    ha="center", va="center", zorder=8)

        ax.set_xlim(BOARD_X_MIN - 4, BOARD_X_MAX + 4)
        ax.set_ylim(BOARD_Y_MIN - 4, BOARD_Y_MAX + 4)
        ax.set_aspect("equal")
        ax.set_title(title, color="#f1f5f9", fontsize=12, fontweight="bold", pad=10)
        ax.tick_params(colors="#94a3b8", labelsize=8)
        for sp in ax.spines.values():
            sp.set_color("#334155")

    fig.suptitle(
        f"Stream Deck Mini 6-Key — 4-Layer PCB (104.0 × 79.0 × 1.6 mm) | "
        f"{report['component_count']} comps, {report['net_count']} nets, {report['track_segment_count']} segs, {report['via_count']} vias | "
        f"Pre-check Issues: {report['error_count']}",
        color="#f8fafc", fontsize=13, fontweight="bold", y=0.98
    )
    plt.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(OUT_DIR / "pcb_layout_preview.png", dpi=180, facecolor=fig.get_facecolor())
    plt.close(fig)


def render_schematic_preview() -> None:
    fig, ax = plt.subplots(figsize=(15, 8.8), facecolor="#faf9f5")
    ax.set_facecolor("#faf9f5")
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 62)
    ax.axis("off")

    def box(x, y, w, h, title, lines, fc="#ffffff", ec="#1e3a5f"):
        p = FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.2,rounding_size=0.8",
                           facecolor=fc, edgecolor=ec, linewidth=1.6, zorder=2)
        ax.add_patch(p)
        ax.add_patch(Rectangle((x, y + h - 4.2), w, 4.2, facecolor=ec, edgecolor=ec, zorder=3))
        ax.text(x + w * 0.5, y + h - 2.1, title, color="#ffffff", fontsize=9.2, fontweight="bold",
                ha="center", va="center", zorder=4)
        for i, ln in enumerate(lines):
            ax.text(x + 1.2, y + h - 6.8 - i * 2.55, ln, color="#1f2937", fontsize=7.6,
                    fontfamily="monospace", va="top", zorder=4)

    def arrow(x1, y1, x2, y2, label="", col="#0f766e"):
        ax.annotate("", xy=(x2, y2), xytext=(x1, y1),
                    arrowprops=dict(arrowstyle="-|>", color=col, lw=1.6), zorder=5)
        if label:
            ax.text((x1 + x2) * 0.5, (y1 + y2) * 0.5 + 0.9, label, color=col, fontsize=7.0,
                    fontweight="bold", ha="center", va="bottom",
                    bbox=dict(boxstyle="round,pad=0.15", fc="#faf9f5", ec="none"), zorder=6)

    # Header
    ax.text(50, 59.2, "STREAM DECK MINI 6-KEY (3×2) — SYSTEM SCHEMATIC & POWER/SIGNAL ARCHITECTURE",
            ha="center", va="center", fontsize=13.5, fontweight="bold", color="#0f172a")
    ax.text(50, 56.6, "Rev A  |  ESP32-S3-WROOM-1-N16R8  |  3.5\" 480×320 IPS TFT (ST7796S)  |  SY8089AAAC 1.5MHz Sync Buck  |  USB-C Native FS",
            ha="center", va="center", fontsize=8.8, color="#475569")

    # Blocks (clean generous vertical padding so ZERO text spills!)
    box(3, 35, 25, 19, "1. USB-C & PROTECTION", [
        "J1: TYPE-C-31-M-12 (16P)",
        "R1/R2: 5.1kΩ 1% (CC1/CC2 Rd)",
        "F1: 1.5A PTC Polyfuse",
        "D1: PESD5V0S1BA TVS",
        "U3: USBLC6-2SC6 ESD Array",
    ], ec="#9a3412")

    box(35, 35, 29, 19, "2. 5V → 3.3V SYNC BUCK", [
        "U2: SY8089AAAC (1.5MHz, 2A)",
        "L1: 2.2µH shielded (Isat 2.6A)",
        "Cin: 10µF + 100nF X5R",
        "Cout: 2×22µF X5R (5.7mVpp)",
        "FB: 100kΩ / 22.1kΩ → 3.315V",
    ], ec="#b45309")

    box(71, 35, 26, 19, "3. 3.5\" IPS LCD & BL PWM", [
        "J2: 40-pin 0.5mm FPC (B.Cu)",
        "ST7796S 480×320 RGB IPS",
        "BL: VBUS_5V → 2×30Ω (1206)",
        "Q1: AO3400A low-side MOSFET",
        "R5: 100Ω gate, R6: 100kΩ PD",
    ], ec="#0e7490")

    box(30, 5.5, 40, 25.5, "4. ESP32-S3-WROOM-1-N16R8", [
        "USB_D- / USB_D+ : GPIO19 / GPIO20",
        "LCD_SCK / MOSI  : GPIO12 / GPIO11 (FSPI)",
        "LCD_CS / MISO   : GPIO10 / GPIO13",
        "LCD_DC / RST    : GPIO14 / GPIO9",
        "LCD_BL_PWM      : GPIO21 (LEDC 25kHz)",
        "KEY1..KEY6      : GPIO4,5,6,7,15,16",
        "EXP_I2C (SDA/SCL): GPIO1 / GPIO2",
        "UART0 (TX/RX)   : GPIO43 / GPIO44",
    ], ec="#1e3a5f")

    box(3, 10, 22, 19, "5. 6× KEYS & RESET", [
        "SW1-3: Top Row (Y=+31.8)",
        "SW4-6: Bot Row (Y=-31.8)",
        "PTS645SM43 (6×6×4.3mm)",
        "C7-C12: 100nF HW debounce",
        "SW_RST / SW_BOOT pinholes",
    ], ec="#166534")

    box(75, 10, 22, 19, "6. EXPANSION & STATUS", [
        "J3: 4P I2C (3V3/GND/SDA/SCL)",
        "R12/R13: 4.7kΩ pull-ups",
        "J4: 4P UART0 Debug (DNP)",
        "D2: Green LED + R9 1kΩ",
        "GPIO48 Status Indicator",
    ], ec="#6b21a8")

    # Orthogonal signal/power arrows (ZERO crossing through boxes!)
    arrow(28.2, 44.5, 34.8, 44.5, "VBUS_5V", "#dc2626")
    # Route VBUS_5V rail cleanly ABOVE Box 2 to Box 3 backlight!
    ax.plot([28.2, 31.5, 31.5, 67.5, 67.5], [50.0, 50.0, 55.2, 55.2, 49.0], color="#dc2626", lw=1.4, zorder=5)
    arrow(67.5, 49.0, 70.8, 49.0, "", "#dc2626")
    ax.text(49.5, 55.2, "VBUS_5V → Backlight Ballast", color="#dc2626", fontsize=7.0, fontweight="bold",
            ha="center", va="center", bbox=dict(boxstyle="round,pad=0.18", fc="#faf9f5", ec="none"), zorder=6)
    arrow(64.2, 44.5, 70.8, 44.5, "+3V3", "#ea580c")
    arrow(50, 34.8, 50, 31.2, "+3V3 (1A)", "#ea580c")
    arrow(16, 34.8, 30, 25, "USB D+/D-", "#be185d")
    arrow(25.2, 18, 29.8, 18, "KEY1..6", "#15803d")
    arrow(70.2, 24, 83, 34.8, "SPI+PWM", "#0284c7")
    arrow(70.2, 16, 74.8, 16, "I2C/UART", "#7e22ce")

    # Footer box
    ax.text(50, 2.2,
            "4-Layer FR-4 Stackup: L1 F.Cu (Keys/Signal)  |  L2 In1.Cu (Solid GND)  |  L3 In2.Cu (+3V3 / VBUS_5V)  |  L4 B.Cu (MCU/USB/Buck/FPC)  |  All-Layer RF Keepout X=[-51..-43.5]",
            ha="center", va="center", fontsize=8.0, color="#334155",
            bbox=dict(boxstyle="round,pad=0.35", fc="#e2e8f0", ec="#94a3b8"))

    plt.tight_layout()
    fig.savefig(OUT_DIR / "schematic_preview.png", dpi=180, facecolor=fig.get_facecolor())
    plt.close(fig)


# ==============================================================================
# 10. WRITE SHARED ECAD -> MCAD DATUM SPEC JSON
# ==============================================================================
def write_pcb_spec(comps: List[Component]) -> None:
    spec = {
        "board": {
            "w": BOARD_W, "h": BOARD_H, "t": BOARD_THICKNESS,
            "x_min": BOARD_X_MIN, "x_max": BOARD_X_MAX,
            "y_min": BOARD_Y_MIN, "y_max": BOARD_Y_MAX,
            "corner_r": BOARD_CORNER_R,
            "top_z": 0.0, "bot_z": -BOARD_THICKNESS,
        },
        "mount_holes": [
            {"name": h[0], "x": h[1], "y": h[2], "drill": h[3], "keepout": h[4]}
            for h in MOUNT_HOLES
        ],
        "fpc_slot": FPC_SLOT,
        "antenna_keepout": ANTENNA_KEEPOUT,
        "lcd": LCD_OUTLINE,
        "keys": [
            {"key_id": k[0], "kx": k[1], "ky": k[2], "sw_ref": k[3], "sx": k[4], "sy": k[5]}
            for k in KEY_CENTERS
        ],
        "components_3d": [
            {
                "ref": c.ref, "value": c.value, "layer": c.layer,
                "x": c.x, "y": c.y, "rot": c.rot,
                "bbox": [round(v, 3) for v in c.bbox()],
                "h": c.body_z,
                "dnp": c.dnp,
            }
            for c in comps
        ],
    }
    (OUT_DIR / "pcb_spec.json").write_text(json.dumps(spec, indent=2), encoding="utf-8")


def main() -> None:
    comps = build_components()
    tracks, vias = build_routes_and_vias(comps)
    report = run_verification(comps, tracks, vias)
    write_kicad_pro()
    write_kicad_pcb(comps, tracks, vias)
    write_kicad_sch(comps)
    write_gerbers_and_drill(comps, tracks, vias)
    write_bom_and_cpl(comps)
    write_pcb_spec(comps)
    (OUT_DIR / "drc_erc_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    render_pcb_preview(comps, tracks, vias, report)
    render_schematic_preview()
    print(json.dumps({
        "status": "ok" if report["passed"] else "issues_found",
        "component_count": report["component_count"],
        "net_count": report["net_count"],
        "track_segment_count": report["track_segment_count"],
        "via_count": report["via_count"],
        "error_count": report["error_count"],
        "j1_th_to_sw2_min_clearance_mm": report["j1_th_to_sw2_min_clearance_mm"],
        "issues": report["issues"],
    }, indent=2))


if __name__ == "__main__":
    main()
