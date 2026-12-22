# Stream Deck Mini 6-Key (3×2) — Complete ECAD & Injection-Molded MCAD Design

Open-source hardware design (Rev A) using **KiCad 8** (4-layer PCB) and **Build123d / OpenCASCADE** (injection-molded 2-plate ABS/PC-ABS enclosure + optical polycarbonate keycaps).

## Hardware Architecture
- **MCU**: `ESP32-S3-WROOM-1-N16R8` (16 MB Flash, 8 MB Octal PSRAM, native USB Full-Speed on `GPIO19/20`, Wi-Fi/BLE)
- **Display**: 3.5" 480×320 IPS TFT (`ST7796S`, `85.0 × 56.0 × 2.8 mm`, AA `73.44 × 48.96 mm`, 40-pin 0.5 mm FPC through rear-right PCB slot)
- **Power Stage (verified via `gemcad_power_and_spice_calc`)**:
  - `SY8089AAAC` 1.5 MHz synchronous buck (`5 V → 3.315 V`, 1 A rated, `L1 = 2.2 µH`, `Isat = 2.6 A`, `2 × 22 µF` X5R ceramic)
  - Ripple: **5.67 mVpp** (limit 30 mVpp) | Load-step droop (0.35 A): **1.86 mV** (limit 120 mV)
  - *(Why not LDO? A 5V→3.3V LDO at 0.5 A inside a sealed 40 °C plastic case hit `T_J = 157 °C > 125 °C`!)*
- **Backlight**: `VBUS_5V` → `2 × 30 Ω` 1206 ballast (`15 Ω`, 0.5 W) → `Q1` (`AO3400A` low-side PWM MOSFET at 25 kHz, `GPIO21`)
- **Keys**: 6× `PTS645SM43` (6×6×4.3 mm SMD tactile, 1.6 N) on outer horizontal edges (`Y = ±31.8 mm`), zero pixels blocked, direct dedicated GPIOs (`GPIO4, 5, 6, 7, 15, 16`) with `100 nF` HW debounce caps

## Verified PCB (`ecad/`)
- **Board**: `104.0 × 79.0 × 1.6 mm`, 4-layer FR-4 (`F.Cu` / `In1.Cu` solid GND / `In2.Cu` `+3V3` & `VBUS_5V` / `B.Cu`), ENIG
- **Stats**: 47 components, 211 pads, 34 nets, 233 octilinear track segments (`0` non-octilinear), 103 vias
- **RF & Mechanical Checks**: All-layer ESP32-S3 antenna keepout (`X = -51.0..-43.5, Y = -10.5..+10.5`), `J1` USB-C TH tabs clear `SW2` by `0.97 mm`, `0` deterministic pre-check errors
- **Files**:
  - `streamdeck_mini.kicad_pro`, `streamdeck_mini.kicad_sch`, `streamdeck_mini.kicad_pcb`
  - `gerbers/` (RS-274X `F_Cu`, `In1_Cu`, `In2_Cu`, `B_Cu`, `Edge_Cuts` + Excellon `.drl`)
  - `bom_jlcpcb.csv`, `cpl_pick_and_place.csv`, `pcb_spec.json`, `drc_erc_report.json`
  - `schematic_preview.png`, `pcb_layout_preview.png`

> **Note**: `kicad-cli` (GPL-3.0) is not installed locally. To run official KiCad DRC/ERC:
> ```powershell
> winget install KiCad.KiCad
> kicad-cli pcb drc --refill-zones ecad/streamdeck_mini.kicad_pcb
> kicad-cli sch erc ecad/streamdeck_mini.kicad_sch
> ```

## Verified Injection-Molded Enclosure (`mcad/`)
- **Datum**: Master origin = PCB top face (`Z = 0.0 mm`), LCD/key center `(0, 0)`, driven directly by `ecad/pcb_spec.json`
- **Footprint**: `114.0 × 89.0 × 53.0 mm` (20° ergonomic desk-tilt wedge, `Z_SPLIT = -3.2 mm` straddling USB-C symmetrically for **zero side-action 2-plate tooling**)
- **DFM Checks (`gemcad_check_step`, `process="injection_molding"`)**:
  - `top_shell.step` (ABS/PC-ABS): **PASS** (`p50 = 2.400 mm`, `2.0°` ext / `1.5°` int draft, gusseted M2.5 PT bosses, lap-joint lip)
  - `bottom_shell.step` (ABS/PC-ABS): **PASS** (`p50 = 2.286 mm`, `p90 = 2.400 mm`, `p10 = 1.300 mm` = 54% anti-sink cross-ribs, pinhole RST/BOOT access, vent slots, rubber foot recesses)
  - `keycap_clear.step` (Optical PC): **PASS** (`p50 = 1.498 mm` clear lens, retaining flange, integral actuator arm & Ø3.4 mm striker boss)
  - `streamdeck_mini_assembly.step`: **22 solids, 22 valid B-Rep, 0 collisions, 1 connected component**
- **Renders**: `streamdeck_mini_assembly_views.png`, `streamdeck_mini_assembly_section_views.png`
