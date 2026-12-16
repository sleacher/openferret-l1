# OpenFerret-L1 Sourcing & Procurement Guide

This document provides verified vendor selection rules, Build-Tier cost analysis, and PCB fabrication specifications for sourcing every component of the **OpenFerret-L1** DIY handheld 3D LiDAR scanner.

---

## 1. Build Tiers & Cost Breakdown

| Subsystem | Tier 1 (DIY Value Build) | Tier 2 (Precision / Turnkey) | Notes |
|---|---:|---:|---|
| Center 940 nm iToF + 2MP RGB (`MS-A075V`) | \$62.00 | \$69.00 | AliExpress Sipeed store vs. Youyeetoo direct |
| 2x Global-Shutter Stereo (`OV9281` USB 2.0) | \$68.00 | \$84.00 | Generic 120 fps USB (`S1M03`) vs. Waveshare `(A)` |
| 2x `3.6 mm` Low-Distortion M12 Lenses | \$11.00 | \$15.00 | Must specify **No IR-Cut Filter** |
| 2x `850 nm` Narrow Bandpass Filters | \$6.40 | \$9.60 | Rejects `>99.9%` of `940 nm` ToF crosstalk |
| `850 nm` Laser + DOE Matrix Optic | \$25.20 | \$65.20 | eBay Laserlands DOE (\$14) vs. Picotronic glass DOE (\$54) |
| ST `VL53L8CXV0GC/1` 8x8 dToF (DigiKey) | \$8.77 | \$8.77 | Safety proximity interlock + distance guidance |
| Main 4L PCB + Sub 2L PCB + SMD BOM | \$16.60 | \$30.20 | JLCPCB 5-pc prorated bare+DIY vs. JLCPCB SMT Turnkey |
| Cables, `21700` Grip Pack, Fasteners, Filament | \$21.30 | \$26.00 | Optional grip/battery adds mobility (`+9.80–14.50`) |
| ChArUco Optical Calibration Target | \$1.50 | \$12.00 | Matte laser print vs. anodized aluminum plate |
| **Total System Cost (USD)** | **\$220.77** | **\$319.77** | Compare to **\$349–\$449** Creality CR-Scan Ferret / Pro |

> **Head-Only Build Option**: Excluding the detachable `21700` battery grip and aluminum calibration target drops Tier 1 total build cost to **\$209.47** when powered directly from a laptop/phone USB-C host port.

---

## 2. Critical Optical & AliExpress Buying Checklist

1. **OV9281 Cameras (`SYS-02`)**:
   - Buy **Monochrome Global Shutter USB 2.0** (`1280x720` or `1280x800` UVC) — **NOT** the bare 22-pin MIPI Raspberry Pi ribbon version (which cannot connect over USB to `USB2514B`).
   - Verify the PCB includes a **4-pin JST-SH (`1.0 mm`)** or **JST-GH (`1.25 mm`)** USB header.
   - If buying 38x38 mm standard modules instead of Waveshare `25x25 mm` Rev A boards, confirm the breakaway 38 mm outer score tabs snap down to **`25 x 25 mm`** (most ELP/GXIVISION S1M03 boards ship scored to 32/25 mm).
2. **M12 Lenses (`SYS-03`)**:
   - Explicitly select **"No IR Filter / IR Sensitive"** (650 nm IR-cut filters block >98% of your 850 nm laser pattern).
   - Verify `3.6 mm` focal length, `M12x0.5` thread, and **"Low Distortion / No Distortion"** (<1.5% TV distortion).
3. **850 nm Narrow Bandpass Filters (`SYS-04`)**:
   - Peak transmittance `>= 85%` at `850 nm`, FWHM `20–30 nm`, blocking `OD3–OD4` (`<0.1%`) at `940 nm` so the `MS-A075V` and `VL53L8CX` 940 nm VCSEL flood illuminators cannot fog stereo matching.
   - Match diameter to your optical bench recess (`Ø10.4 mm` front-mounted or `Ø8.0 mm` rear-of-lens cemented).
4. **850 nm DOE Laser Assembly (`SYS-05`, `SYS-06`)**:
   - Standard AliExpress `Ø12 x 35 mm` 850 nm laser modules contain a rear constant-voltage/uncontrolled spring driver sleeve. Unscrew and **discard the rear brass driver section**, retaining ONLY the `Ø12 x 20 mm` aluminum collimator barrel holding the raw `TO-18` `850 nm` diode and glass collimating lens.
   - Solder 28 AWG silicone leads from the TO-18 anode/cathode to `J5` (`VBUS_5V_LASER` / `LASER_K`) on the Main PCB so the **hardware-interlocked (`SN74LVC1G08` + `LMV321`) constant-current driver** limits maximum drive current to **`254 mA`**.
   - Place the `Ø8 mm` DOE optic in the printed retaining cap in front of the collimating lens and rotate/focus until projected speckles are crisp at `350 mm`.
5. **VL53L8CX (`SYS-07`)**:
   - Order from an authorized distributor ([DigiKey](https://www.digikey.com/en/product-highlight/s/stmicroelectronics/vl53l8cx-time-of-flight-sensor)) to guarantee genuine ST factory calibration NVM and optical LGA-16 integrity. Remove protective Kapton liner ONLY after ultrasonically cleaning flux residue!

---

## 3. JLCPCB / LCSC Fabrication & PCBA Ordering Workflow

### 3.1 Main Controller & USB Hub Board (`openferret_l1_main`)
- **Gerber Archive**: [openferret_l1_main_jlcpcb_gerbers.zip](../hardware/kicad/main_board/gerbers/openferret_l1_main_jlcpcb_gerbers.zip)
- **BOM & CPL**: [pcba_main_jlcpcb_bom.csv](pcba_main_jlcpcb_bom.csv), [pcba_main_jlcpcb_cpl.csv](pcba_main_jlcpcb_cpl.csv)
- **JLCPCB Spec Settings**:
  - Layers: **4 Layers**
  - Dimensions: `128.0 mm x 32.0 mm`
  - Thickness: **`1.6 mm`**
  - Impedance Stackup: **`JLC04161H-7628`** (`L1=F.Cu 1oz`, `7628 Prepreg 0.2104mm er=4.6`, `L2=In1.Cu GND 0.5oz`, `Core 1.065mm`, `L3=In2.Cu PWR 0.5oz`, `7628 Prepreg`, `L4=B.Cu 1oz`)
  - USB 2.0 Differential Pair Geometry: **`0.25 mm` trace width / `0.16 mm` gap** referenced to `In1.Cu GND` -> yields **~90.2 Ω differential impedance**.
  - Surface Finish: **ENIG-RoHS** (strongly recommended for `0.4 mm` pitch `RP2040` QFN-56 and `0.5 mm` pitch `USB2514B` TQFN-36)
  - PCBA Assembly Side: Double-sided (`J1` USB-C + ICs + connectors on Top; `5x WS2812B-2020` + decoupling caps on Bottom) — or choose Top-side JLCPCB SMT and hand-solder the 5 rear `WS2812B-2020` LEDs + `C_LED` to eliminate double-sided PCBA surcharge!

### 3.2 Front Optical Sub-Board (`openferret_l1_opt`)
- **Gerber Archive**: [openferret_l1_opt_jlcpcb_gerbers.zip](../hardware/kicad/optical_subboard/gerbers/openferret_l1_opt_jlcpcb_gerbers.zip)
- **BOM & CPL**: [pcba_opt_jlcpcb_bom.csv](pcba_opt_jlcpcb_bom.csv), [pcba_opt_jlcpcb_cpl.csv](pcba_opt_jlcpcb_cpl.csv)
- **JLCPCB Spec Settings**:
  - Layers: **2 Layers**, `14.0 mm x 32.0 mm`, thickness **`1.6 mm`**, **ENIG** finish, Matte Black soldermask (minimizes internal stray IR reflections around `VL53L8CX`!).
  - **Cleanliness Rule**: After reflowing `VL53L8CX`, keep the optical cover glass sealed during any ultrasonic wash, or use **No-Clean SAC305** paste for `U101` alone.
