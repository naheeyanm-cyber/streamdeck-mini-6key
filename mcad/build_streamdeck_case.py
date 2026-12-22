#!/usr/bin/env python3
"""
Parametric Build123d MCAD Assembly for Stream Deck Mini 6-Key (3x2)
Injection-Molded Plastic Enclosure (2-Plate Tooling, Zero Side Actions!)

Master Datum: Main PCB Top Face = Z = 0.0 mm, LCD/Key Center = (0, 0)
+X = Right, +Y = Rear (USB-C edge at Y = +41.0), +Z = Up (Keycaps)
Reads exact PCB/LCD/Switch/Hole coordinates from ../ecad/pcb_spec.json.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

from build123d import (
    Align,
    Axis,
    Box,
    BuildPart,
    BuildSketch,
    Compound,
    Cylinder,
    Locations,
    Mode,
    Plane,
    Pos,
    Rectangle,
    RectangleRounded,
    Rot,
    Solid,
    chamfer,
    Color,
    export_step,
    export_stl,
    extrude,
    fillet,
)

MCAD_DIR = Path(r"C:\Users\USER\.gemini\antigravity\scratch\streamdeck_mini_6key\mcad")
SPEC_PATH = Path(r"C:\Users\USER\.gemini\antigravity\scratch\streamdeck_mini_6key\ecad\pcb_spec.json")
MCAD_DIR.mkdir(parents=True, exist_ok=True)

SPEC = json.loads(SPEC_PATH.read_text(encoding="utf-8"))

# ==============================================================================
# 1. PARAMETRIC DIMENSIONS & INJECTION-MOLDING DFM RULES (ABS / PC-ABS)
# ==============================================================================
WALL = 2.4                  # Nominal uniform wall thickness (mm)
RIB_T = 1.3                 # Structural rib thickness (~54% of WALL -> zero sink!)
DRAFT_EXT_DEG = 2.0         # Exterior mold release draft (deg)
DRAFT_INT_DEG = 1.5         # Interior cavity mold release draft (deg)

# PCB bounds from ECAD spec
BRD_W = SPEC["board"]["w"]          # 104.0
BRD_H = SPEC["board"]["h"]          # 79.0
BRD_T = SPEC["board"]["t"]          # 1.6
BRD_X0 = SPEC["board"]["x_min"]     # -52.0
BRD_X1 = SPEC["board"]["x_max"]     # +52.0
BRD_Y0 = SPEC["board"]["y_min"]     # -38.0
BRD_Y1 = SPEC["board"]["y_max"]     # +41.0
BRD_CY = 0.5 * (BRD_Y0 + BRD_Y1)    # +1.5
BRD_R = SPEC["board"]["corner_r"]   # 4.0

# Outer enclosure footprint at parting line (Z = -3.2 mm)
PCB_CLEAR = 2.6                     # Radial clearance around PCB edge
CASE_W = BRD_W + 2 * (PCB_CLEAR + WALL)   # 114.0 mm
CASE_H = BRD_H + 2 * (PCB_CLEAR + WALL)   # 89.0 mm
CASE_CY = BRD_CY                          # +1.5 mm (centers Y: -43.0 .. +46.0)
CASE_Y0 = CASE_CY - 0.5 * CASE_H          # -43.0 mm
CASE_Y1 = CASE_CY + 0.5 * CASE_H          # +46.0 mm
CASE_R = 5.5
INNER_W = CASE_W - 2 * WALL               # 109.2 mm
INNER_H = CASE_H - 2 * WALL               # 84.2 mm
INNER_R = max(1.5, CASE_R - WALL)         # 3.1 mm

# Parting line centered RIGHT through USB-C receptacle mid-height -> ZERO side-actions!
Z_SPLIT = -3.2
Z_TOP_OUT = 9.5                     # Outer top bezel surface
Z_TOP_IN = Z_TOP_OUT - WALL         # 7.1 mm inner ceiling

# 20-degree ergonomic desk-tilt wedge bottom plane (low front -Y, tall rear +Y)
TILT_DEG = 20.0
TAN_TILT = math.tan(math.radians(TILT_DEG))
Z_BOT_FRONT = -8.5                  # Exterior bottom Z at Y = CASE_Y0 (-43.0)
# Desk plane: z_desk(y) = Z_BOT_FRONT - (y - CASE_Y0) * TAN_TILT
def z_desk(y: float) -> float:
    return Z_BOT_FRONT - (y - CASE_Y0) * TAN_TILT

Z_BOT_REAR = z_desk(CASE_Y1)        # ~ -40.89 mm (sleek upright Stream Deck Mini wedge!)

# LCD & Keycap Z-Stack (PCB Top = 0.0)
LCD_W = SPEC["lcd"]["w"]            # 85.0
LCD_H = SPEC["lcd"]["h"]            # 56.0
LCD_T = SPEC["lcd"]["t"]            # 2.8
LCD_FOAM_T = SPEC["lcd"]["foam_t"]  # 0.4
Z_LCD_BOT = LCD_FOAM_T              # +0.4
Z_LCD_TOP = LCD_FOAM_T + LCD_T      # +3.2

Z_SW_TOP = 4.3                      # PTS645SM43 plunger top
Z_CAP_BOT = 4.5                     # 1.3mm optical clearance above LCD glass!
Z_FLANGE_TOP = 5.8                  # 1.3mm thick retaining flange/arm
Z_CHIMNEY_BOT = 5.9                 # 0.1mm slip clearance above flange -> zero rattle!
Z_CAP_TOP = 12.6                    # 3.1mm proud of top bezel!
CAP_W = 18.4                        # Outer clear keycap square
CAP_R = 2.2
WELL_W = 19.0                       # Top shell cutout (0.30mm clearance per side!)
WELL_R = 2.6

# USB-C kiss-off notch centered at (0, CASE_Y1, Z_SPLIT)
USBC_OPEN_W = 10.2
USBC_OPEN_H = 4.8
USBC_BOOT_W = 13.0
USBC_BOOT_H = 7.6
USBC_BOOT_DEPTH = 1.0


def rounded_prism(w: float, h: float, r: float, z0: float, z1: float, cy: float = 0.0, cx: float = 0.0, taper: float = 0.0) -> Solid:
    """Create a vertical rounded-rectangle prism from z0 to z1 with optional draft taper (deg)."""
    with BuildPart() as bp:
        with BuildSketch(Plane.XY.offset(z0)):
            with Locations((cx, cy)):
                RectangleRounded(w, h, r)
        extrude(amount=z1 - z0, taper=taper)
    return bp.part


# ==============================================================================
# 2. BUILD TOP SHELL (ABS Matte Charcoal, Class-A Exterior, Zero Side Actions)
# ==============================================================================
def build_top_shell() -> Solid:
    h_top = Z_TOP_OUT - Z_SPLIT  # 12.7 mm
    outer = rounded_prism(CASE_W, CASE_H, CASE_R, Z_SPLIT, Z_TOP_OUT, cy=CASE_CY, taper=DRAFT_EXT_DEG)

    # Smooth Class-A top perimeter edge fillet
    top_edges = outer.edges().filter_by(lambda e: e.center().Z > Z_TOP_OUT - 0.1)
    if top_edges:
        outer = fillet(top_edges, 1.6)

    # Hollow interior cavity (Z_SPLIT .. Z_TOP_IN)
    cavity = rounded_prism(INNER_W, INNER_H, INNER_R, Z_SPLIT - 0.5, Z_TOP_IN, cy=CASE_CY, taper=DRAFT_INT_DEG)
    shell = outer - cavity

    # Add stepped lap-joint alignment lip (tongue) dropping 1.4mm below Z_SPLIT inside bottom shell wall
    lip_out = rounded_prism(INNER_W + 2.0, INNER_H + 2.0, INNER_R + 1.0, Z_SPLIT - 1.4, Z_SPLIT + 0.1, cy=CASE_CY)
    lip_in = rounded_prism(INNER_W - 0.2, INNER_H - 0.2, max(1.0, INNER_R - 0.1), Z_SPLIT - 1.5, Z_SPLIT + 0.2, cy=CASE_CY)
    shell = shell + (lip_out - lip_in)

    # Small recessed reveal groove at parting line
    rev_out = rounded_prism(CASE_W + 0.5, CASE_H + 0.5, CASE_R + 0.2, Z_SPLIT - 0.05, Z_SPLIT + 0.45, cy=CASE_CY)
    rev_in = rounded_prism(CASE_W - 0.8, CASE_H - 0.8, CASE_R - 0.4, Z_SPLIT - 0.1, Z_SPLIT + 0.5, cy=CASE_CY)
    shell = shell - (rev_out - rev_in)

    # 6x Key-Well Apertures (through top roof) + downward guide chimney collars
    for k in SPEC["keys"]:
        kx, ky = k["kx"], k["ky"]
        cut_well = rounded_prism(WELL_W, WELL_W, WELL_R, Z_TOP_IN - 0.5, Z_TOP_OUT + 1.0, cx=kx, cy=ky)
        shell = shell - cut_well
        # Guide chimney collar around each aperture down to Z_CHIMNEY_BOT (5.9)
        ch_out = rounded_prism(WELL_W + 2 * 1.4, WELL_W + 2 * 1.4, WELL_R + 1.2, Z_CHIMNEY_BOT, Z_TOP_IN + 0.2, cx=kx, cy=ky)
        ch_in = rounded_prism(WELL_W, WELL_W, WELL_R, Z_CHIMNEY_BOT - 0.2, Z_TOP_IN + 0.4, cx=kx, cy=ky)
        shell = shell + (ch_out - ch_in)

    # 4x M2.5 PT Self-Tapping Screw Bosses (drop cleanly to PCB top Z = 0.0!) + Anti-Sink Gussets
    for h in SPEC["mount_holes"]:
        hx, hy = h["x"], h["y"]
        with BuildPart() as bp_boss:
            with Locations((hx, hy, 0.0)):
                Cylinder(radius=2.9, height=Z_TOP_IN + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
            # Core pilot bore for M2.5 PT thread-forming screw
            with Locations((hx, hy, -0.1)):
                Cylinder(radius=1.05, height=5.8, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
        boss = bp_boss.part
        # Add 2 orthogonal stiffening gussets connecting boss to nearest walls (1.2mm = 50% wall!)
        gx_dir = 1.0 if hx > 0 else -1.0
        gy_dir = 1.0 if hy > CASE_CY else -1.0
        with BuildPart() as bp_rib:
            with Locations((hx + gx_dir * 3.8, hy, 1.5)):
                Box(4.4, 1.2, Z_TOP_IN - 1.3, align=(Align.CENTER, Align.CENTER, Align.MIN))
            with Locations((hx, hy + gy_dir * 3.8, 1.5)):
                Box(1.2, 4.4, Z_TOP_IN - 1.3, align=(Align.CENTER, Align.CENTER, Align.MIN))
        shell = shell + boss + bp_rib.part

    # Perimeter anti-sink internal stiffening ribs between top/bottom key rows and bezel edges
    for rx in (-36.0, -12.0, +12.0, +36.0):
        with BuildPart() as bp_r:
            with Locations((rx, 36.8, Z_TOP_IN - 2.2)):
                Box(RIB_T, 7.5, 2.3, align=(Align.CENTER, Align.CENTER, Align.MIN))
            with Locations((rx, -35.8, Z_TOP_IN - 2.2)):
                Box(RIB_T, 6.5, 2.3, align=(Align.CENTER, Align.CENTER, Align.MIN))
        shell = shell + bp_r.part

    # Upper half of USB-C rear kiss-off cutout (straddles Z_SPLIT -> ZERO side action!)
    with BuildPart() as bp_usbc:
        with BuildSketch(Plane.XZ.offset(-CASE_Y1 - 1.0)):
            with Locations((0.0, Z_SPLIT)):
                RectangleRounded(USBC_OPEN_W, USBC_OPEN_H, 1.4)
        extrude(amount=WALL + 4.0)
    shell = shell - bp_usbc.part

    # Outer recessed cable-boot pocket on rear face
    with BuildPart() as bp_boot:
        with BuildSketch(Plane.XZ.offset(-CASE_Y1 - 0.8)):
            with Locations((0.0, Z_SPLIT)):
                RectangleRounded(USBC_BOOT_W, USBC_BOOT_H, 2.0)
        extrude(amount=USBC_BOOT_DEPTH + 0.8)
    shell = shell - bp_boot.part

    shell.label = "Top_Shell_ABS"
    shell.color = Color(0.36, 0.40, 0.46, 1.0)
    return shell


# ==============================================================================
# 3. BUILD BOTTOM SHELL (20° Ergonomic Wedge, Cored-Out Uniform Wall, 2-Plate!)
# ==============================================================================
def build_bottom_shell() -> Solid:
    # Extrude DOWNWARD from Z_SPLIT (114.0 x 89.0 EXACT match to Top Shell!)
    # with +DRAFT_EXT_DEG so parting line is widest cross-section (true 2-plate pull!)
    down_h = Z_SPLIT - (Z_BOT_REAR - 4.0)
    with BuildPart() as bp_ot:
        with BuildSketch(Plane.XY.offset(Z_SPLIT)):
            with Locations((0.0, CASE_CY)):
                RectangleRounded(CASE_W, CASE_H, CASE_R)
        extrude(amount=-down_h, taper=DRAFT_EXT_DEG)
    outer_tall = bp_ot.part

    # Angled half-space cutter below the 20° desk plane
    # as Y increases, z_desk decreases => normal = (0, sin(tilt), cos(tilt))
    desk_origin = (0.0, CASE_Y0, Z_BOT_FRONT)
    desk_normal = (0.0, math.sin(math.radians(TILT_DEG)), math.cos(math.radians(TILT_DEG)))
    desk_plane = Plane(origin=desk_origin, z_dir=desk_normal)
    # Remove everything BELOW desk_plane
    with BuildPart() as bp_cut:
        with BuildSketch(desk_plane):
            Rectangle(260.0, 260.0)
        extrude(amount=-90.0)
    outer_wedge = outer_tall - bp_cut.part

    # Inner hollow cavity extruded DOWNWARD from Z_SPLIT+0.5 matching uniform WALL = 2.4 mm!
    with BuildPart() as bp_it:
        with BuildSketch(Plane.XY.offset(Z_SPLIT + 0.5)):
            with Locations((0.0, CASE_CY)):
                RectangleRounded(INNER_W, INNER_H, INNER_R)
        extrude(amount=-(down_h + 0.5), taper=DRAFT_INT_DEG)
    inner_tall = bp_it.part
    inner_desk_plane = Plane(
        origin=(0.0, CASE_Y0, Z_BOT_FRONT + WALL / math.cos(math.radians(TILT_DEG))),
        z_dir=desk_normal,
    )
    with BuildPart() as bp_in_cut:
        with BuildSketch(inner_desk_plane):
            Rectangle(240.0, 240.0)
        extrude(amount=-90.0)
    inner_cavity = inner_tall - bp_in_cut.part
    shell = outer_wedge - inner_cavity

    # Recessed lap-joint groove along parting line to receive Top Shell alignment lip!
    grv_out = rounded_prism(INNER_W + 2.3, INNER_H + 2.3, INNER_R + 1.15, Z_SPLIT - 1.6, Z_SPLIT + 0.1, cy=CASE_CY)
    grv_in = rounded_prism(INNER_W - 0.5, INNER_H - 0.5, max(1.0, INNER_R - 0.25), Z_SPLIT - 1.7, Z_SPLIT + 0.2, cy=CASE_CY)
    shell = shell - (grv_out - grv_in)

    # Internal Cross-Ribbing on sloped floor (1.3mm thick = 54% of wall, ZERO sink marks!)
    rib_top_z = -7.2
    with BuildPart() as bp_ribs:
        for rx in (-30.0, -10.0, +10.0, +30.0):
            with Locations((rx, CASE_CY, -26.0)):
                Box(RIB_T, INNER_H - 4.0, 26.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        for ry in (-22.0, -2.0, +18.0):
            with Locations((0.0, ry, -26.0)):
                Box(INNER_W - 4.0, RIB_T, 26.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    # Clip ribs cleanly between sloped floor + 0.5mm and safe component ceiling
    ribs_clipped = bp_ribs.part - bp_in_cut.part
    with BuildPart() as bp_cap:
        with Locations((0.0, CASE_CY, rib_top_z)):
            Box(200.0, 200.0, 40.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    ribs_final = ribs_clipped - bp_cap.part
    # Trim ribs inside inner cavity footprint
    ribs_final = ribs_final & inner_tall
    shell = shell + ribs_final

    # 4x PCB-Clamping Screw Standoffs (rise from sloped floor to PCB bottom Z = -1.6 mm!)
    for h in SPEC["mount_holes"]:
        hx, hy = h["x"], h["y"]
        z_fl = z_desk(hy)
        with BuildPart() as bp_st:
            with Locations((hx, hy, z_fl - 0.5)):
                Cylinder(radius=3.4, height=(-BRD_T) - (z_fl - 0.5), align=(Align.CENTER, Align.CENTER, Align.MIN))
        standoff = bp_st.part - bp_cut.part
        shell = shell + standoff
        # Through clearance bore for M2.5 screw + recessed counterbore pocket for screw head
        with BuildPart() as bp_hole:
            with Locations((hx, hy, z_fl - 2.0)):
                Cylinder(radius=1.45, height=(-BRD_T) - z_fl + 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            with Locations((hx, hy, z_fl - 2.0)):
                Cylinder(radius=2.8, height=5.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        shell = shell - bp_hole.part

    # 4x Silicone Rubber Foot Recesses on 20° desk-contact face (0.6mm deep, Ø9.0mm)
    foot_pts_local = [(-44.0, 10.0), (+44.0, 10.0), (-44.0, 79.0), (+44.0, 79.0)]
    for fx, fy_l in foot_pts_local:
        with BuildPart() as bp_ft:
            with BuildSketch(desk_plane):
                with Locations((fx, fy_l)):
                    Circle_r = 4.5
                    RectangleRounded(Circle_r * 2, Circle_r * 2, Circle_r - 0.05)
            extrude(amount=0.65)
        shell = shell - bp_ft.part

    # 2x Reset & Boot Pinhole Access Holes (under SW_RST at (-18,-24) and SW_BOOT at (-9.5,-24))
    for px, py in [(-18.0, -24.0), (-9.5, -24.0)]:
        z_fl = z_desk(py)
        with BuildPart() as bp_pin:
            with Locations((px, py, z_fl - 2.0)):
                Cylinder(radius=0.95, height=12.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        shell = shell - bp_pin.part

    # 3x Rear Convection Cooling Vent Slots (above ESP32-S3 / buck area, no water trap!)
    for vx in (-18.0, 0.0, +18.0):
        with BuildPart() as bp_v:
            with BuildSketch(desk_plane):
                with Locations((vx, 68.0)):
                    RectangleRounded(12.0, 1.8, 0.8)
            extrude(amount=8.0)
        shell = shell - bp_v.part

    # Lower half of USB-C rear kiss-off cutout (straddles Z_SPLIT!)
    with BuildPart() as bp_usbc:
        with BuildSketch(Plane.XZ.offset(-CASE_Y1 - 1.0)):
            with Locations((0.0, Z_SPLIT)):
                RectangleRounded(USBC_OPEN_W, USBC_OPEN_H, 1.4)
        extrude(amount=WALL + 4.0)
    shell = shell - bp_usbc.part

    with BuildPart() as bp_boot:
        with BuildSketch(Plane.XZ.offset(-CASE_Y1 - 0.8)):
            with Locations((0.0, Z_SPLIT)):
                RectangleRounded(USBC_BOOT_W, USBC_BOOT_H, 2.0)
        extrude(amount=USBC_BOOT_DEPTH + 0.8)
    shell = shell - bp_boot.part

    # Soften bottom desk perimeter edges
    shell.label = "Bottom_Shell_ABS_20deg"
    shell.color = Color(0.28, 0.31, 0.36, 1.0)
    return shell


# ==============================================================================
# 4. CLEAR OPTICAL POLYCARBONATE KEYCAP (WITH INTEGRAL ACTUATOR ARM & BOSS)
# ==============================================================================
def build_keycap(key_info: dict) -> Solid:
    kx, ky = key_info["kx"], key_info["ky"]
    sx, sy = key_info["sx"], key_info["sy"]
    arm_dir = 1.0 if sy > ky else -1.0

    with BuildPart() as bp:
        # Hollow vertical optical viewing skirt (Z_CAP_BOT .. Z_CAP_TOP)
        with BuildSketch(Plane.XY.offset(Z_CAP_BOT)):
            with Locations((kx, ky)):
                RectangleRounded(CAP_W, CAP_W, CAP_R)
        extrude(amount=Z_CAP_TOP - Z_CAP_BOT, taper=0.8)

        # Slightly recessed optical lens top face (0.25mm scratch-protect rim)
        with BuildSketch(Plane.XY.offset(Z_CAP_TOP - 0.30)):
            with Locations((kx, ky)):
                RectangleRounded(CAP_W - 2.6, CAP_W - 2.6, 1.4)
        extrude(amount=0.5, mode=Mode.SUBTRACT)

        # Hollow optical interior cavity (leaves 1.5mm crystal-clear lens roof!)
        with BuildSketch(Plane.XY.offset(Z_CAP_BOT - 0.1)):
            with Locations((kx, ky)):
                RectangleRounded(CAP_W - 2.8, CAP_W - 2.8, 1.2)
        extrude(amount=(Z_CAP_TOP - 0.30 - 1.5) - (Z_CAP_BOT - 0.1), mode=Mode.SUBTRACT)

        # Retaining flange base (prevents upward pull-out under top shell chimney!)
        with BuildSketch(Plane.XY.offset(Z_CAP_BOT)):
            with Locations((kx, ky)):
                RectangleRounded(CAP_W + 2.0, CAP_W + 2.0, CAP_R + 0.6)
        extrude(amount=Z_FLANGE_TOP - Z_CAP_BOT)
        # Re-open hollow optical tunnel through flange
        with BuildSketch(Plane.XY.offset(Z_CAP_BOT - 0.2)):
            with Locations((kx, ky)):
                RectangleRounded(CAP_W - 2.8, CAP_W - 2.8, 1.2)
        extrude(amount=2.0, mode=Mode.SUBTRACT)

        # Integral rigid actuator arm reaching cleanly outward to SWx center!
        arm_start = ky + arm_dir * (CAP_W * 0.5 + 0.4)
        arm_end = sy + arm_dir * 2.2
        arm_len = abs(arm_end - arm_start)
        arm_cy = 0.5 * (arm_start + arm_end)
        with BuildSketch(Plane.XY.offset(Z_CAP_BOT)):
            with Locations((kx, arm_cy)):
                RectangleRounded(6.2, arm_len, 1.0)
        extrude(amount=Z_FLANGE_TOP - Z_CAP_BOT)

        # Downward striker boss touching PTS645 switch plunger directly at Z = 4.3 mm!
        with Locations((sx, sy, Z_SW_TOP)):
            Cylinder(radius=1.7, height=Z_CAP_BOT - Z_SW_TOP + 0.1,
                     align=(Align.CENTER, Align.CENTER, Align.MIN))

    cap = bp.part
    cap.label = f"Keycap_PC_{key_info['key_id']}"
    cap.color = Color(0.84, 0.93, 0.99, 0.55)
    return cap


# ==============================================================================
# 5. SILICONE LIGHT-MASK GASKET (ZERO BACKLIGHT BLEED BETWEEN KEYS)
# ==============================================================================
def build_light_mask() -> Solid:
    with BuildPart() as bp:
        with BuildSketch(Plane.XY.offset(Z_LCD_TOP)):
            RectangleRounded(LCD_W - 1.0, LCD_H - 1.0, 1.5)
        extrude(amount=0.9)
        for k in SPEC["keys"]:
            with BuildSketch(Plane.XY.offset(Z_LCD_TOP - 0.1)):
                with Locations((k["kx"], k["ky"])):
                    RectangleRounded(16.0, 16.0, 1.6)
            extrude(amount=1.2, mode=Mode.SUBTRACT)
    m = bp.part
    m.label = "Light_Mask_Silicone"
    m.color = Color(0.20, 0.22, 0.25, 1.0)
    return m


# ==============================================================================
# 6. REFERENCE ECAD INTERNALS (PCB, LCD, ESP32-S3, USB-C, SWITCHES, FEET)
# ==============================================================================
def build_internals() -> list:
    parts = []

    # 4-layer FR-4 PCB (exact outline, 4x M2.5 holes, FPC pass-through slot!)
    with BuildPart() as bp_pcb:
        with BuildSketch(Plane.XY.offset(-BRD_T)):
            with Locations((0.0, BRD_CY)):
                RectangleRounded(BRD_W, BRD_H, BRD_R)
        extrude(amount=BRD_T)
        for h in SPEC["mount_holes"]:
            with Locations((h["x"], h["y"], -BRD_T - 0.1)):
                Cylinder(radius=h["drill"] * 0.5, height=BRD_T + 0.2,
                         align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
        sl = SPEC["fpc_slot"]
        with BuildSketch(Plane.XY.offset(-BRD_T - 0.1)):
            with Locations((0.5 * (sl["x_min"] + sl["x_max"]), 0.5 * (sl["y_min"] + sl["y_max"]))):
                RectangleRounded(sl["x_max"] - sl["x_min"], sl["y_max"] - sl["y_min"], sl["r"])
        extrude(amount=BRD_T + 0.2, mode=Mode.SUBTRACT)
    pcb = bp_pcb.part
    pcb.label = "PCB_FR4_4Layer"
    pcb.color = Color(0.08, 0.42, 0.24, 1.0)
    parts.append(pcb)

    # LCD Foam Gasket
    foam = rounded_prism(LCD_W - 2.0, LCD_H - 2.0, 1.0, 0.0, LCD_FOAM_T)
    foam.label = "LCD_Foam_Pad"
    foam.color = Color(0.20, 0.20, 0.22, 1.0)
    parts.append(foam)

    # 3.5" 480x320 IPS LCD Module
    lcd = rounded_prism(LCD_W, LCD_H, 1.0, Z_LCD_BOT, Z_LCD_TOP)
    lcd.label = "IPS_LCD_3p5in_ST7796S"
    lcd.color = Color(0.12, 0.22, 0.36, 1.0)
    parts.append(lcd)

    # 6x PTS645SM43 SMD Tactile Switches (top side, plunger reaching Z=4.3!)
    for k in SPEC["keys"]:
        with BuildPart() as bp_sw:
            with Locations((k["sx"], k["sy"], 0.0)):
                Box(6.0, 6.0, 2.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
            with Locations((k["sx"], k["sy"], 2.5)):
                Cylinder(radius=1.75, height=Z_SW_TOP - 2.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
        sw = bp_sw.part
        sw.label = f"Switch_{k['sw_ref']}"
        sw.color = Color(0.75, 0.77, 0.80, 1.0)
        parts.append(sw)

    # ESP32-S3-WROOM-1 (bottom side)
    with BuildPart() as bp_mcu:
        with Locations((-36.25, 0.0, -BRD_T - 3.1)):
            Box(25.5, 18.0, 3.1, align=(Align.CENTER, Align.CENTER, Align.MIN))
    mcu = bp_mcu.part
    mcu.label = "ESP32_S3_WROOM_1"
    mcu.color = Color(0.68, 0.71, 0.75, 1.0)
    parts.append(mcu)

    # USB-C Receptacle (bottom side, centered rear edge, shell centered at Z=-3.2!)
    with BuildPart() as bp_usb:
        with Locations((0.0, 38.2, -BRD_T - 3.2)):
            Box(9.0, 7.3, 3.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    usb = bp_usb.part
    usb.label = "USB_C_Receptacle_J1"
    usb.color = Color(0.80, 0.82, 0.85, 1.0)
    parts.append(usb)

    # 40-pin FPC Connector (bottom side)
    with BuildPart() as bp_fpc:
        with Locations((38.5, 0.0, -BRD_T - 2.0)):
            Box(5.8, 25.0, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    fpc = bp_fpc.part
    fpc.label = "FPC_40P_J2"
    fpc.color = Color(0.88, 0.84, 0.75, 1.0)
    parts.append(fpc)

    # Buck Inductor L1 (tallest passive bottom side: 2.0mm)
    with BuildPart() as bp_l1:
        with Locations((-5.5, 18.0, -BRD_T - 2.0)):
            Box(4.0, 4.0, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    l1 = bp_l1.part
    l1.label = "Inductor_L1_2u2H"
    l1.color = Color(0.28, 0.30, 0.34, 1.0)
    parts.append(l1)

    return parts


# ==============================================================================
# 7. BUILD & EXPORT FULL MULTI-SOLID ASSEMBLY + INDIVIDUAL MOLDING PARTS
# ==============================================================================
top_shell = build_top_shell()
bottom_shell = build_bottom_shell()
keycaps = [build_keycap(k) for k in SPEC["keys"]]
light_mask = build_light_mask()
internals = build_internals()

all_solids = [top_shell, bottom_shell, light_mask] + keycaps + internals

# Export individual injection-molding tooling STEP & STL files
export_step(top_shell, str(MCAD_DIR / "top_shell.step"))
export_stl(top_shell, str(MCAD_DIR / "top_shell.stl"))
export_step(bottom_shell, str(MCAD_DIR / "bottom_shell.step"))
export_stl(bottom_shell, str(MCAD_DIR / "bottom_shell.stl"))
export_step(keycaps[0], str(MCAD_DIR / "keycap_clear.step"))
export_stl(keycaps[0], str(MCAD_DIR / "keycap_clear.stl"))
export_step(light_mask, str(MCAD_DIR / "keycap_light_mask.step"))

# Assemble final colored Compound for Build123d runner & gemcad_viewer_open!
part = Compound(label="StreamDeck_Mini_6Key_Assembly", children=all_solids)
export_step(part, str(MCAD_DIR / "streamdeck_mini_assembly.step"))
print(f"Built {len(all_solids)} solids successfully.")
