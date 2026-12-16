# OpenFerret-L1 3D Printing & Optical Bench Assembly Guide

## 1. Enclosure Kit Overview

| STL File | Part Name | Bounding Size (W × H × D mm) | Recommended Filament | Perimeters / Infill | Supports |
|---|---|---|---|---|---|
| `01_front_optical_bezel.stl` | Front Optical Shroud & Filter Plate | `144.0 × 44.0 × 6.0` | Matte Black PLA+ / PETG-CF | 4 walls, 25% grid | None (print face down) |
| `02_optical_bench_chassis.stl` | Structural Optical Bench Chassis | `144.0 × 52.3 × 24.0` | Matte Black PETG-CF | 5 walls, 40% gyroid | None (flat Z=4 face down) |
| `03_rear_shell_cover.stl` | Rear Vent & Distance Bar Cover | `144.0 × 44.0 × 8.0` | Matte Black PLA+ / PETG | 4 walls, 25% gyroid | None (rear face down) |
| `04_ergonomic_battery_grip.stl` | Fluted 21700 Battery Handle Grip | `36.0 × 118.0 × 36.0` | PETG-CF or ASA | 5 walls, 35% gyroid | Minimal brim only |
| `05_smartphone_clamp_mount.stl` | Cold-Shoe Dovetail Phone Clamp | `21.0 × 62.8 × 17.0` | PETG-CF | 5 walls, 40% cubic | None (side-lying on X face) |

> [!IMPORTANT]
> Print at **0.16 mm or 0.20 mm layer height** with a hardened-steel **0.4 mm nozzle** when using PETG-CF (`255 °C` nozzle / `80 °C` textured PEI bed). Matte interior baffles minimize 850 nm stray reflections across the stereo baseline.

---

## 2. Heat-Set Brass Inserts & Hardware Fasteners

1. **Corner Shell Inserts (8 locations):** Using a soldering iron set to **235 °C**, press eight `M2 × D3.2 × L4.0 mm` knurled brass inserts into the four front (`Z = 4 mm`) and four rear (`Z = 28 mm`) corner bosses at `(X = ±68.0 mm, Y = ±16.5 mm)` in Part 02.
2. **Main PCB Standoff Inserts (4 locations):** Press four `M2 × D3.2 × L4.0 mm` inserts into the internal Main PCB bosses at `(X = ±60.0 mm, Y = ±12.5 mm)`.
3. **1/4"-20 Tripod Insert (1 location):** Press the `1/4"-20 × Ø8.0 × 10 mm` knurled brass insert flush into the bottom lug of Part 02 (`X = 0.0 mm, Y = -25.8 mm, Z = 16.0 mm`). Keep adjacent bottom slots (`X = -30.0 mm` USB-C `J1`, `X = +30.0 mm` Aux 5V `J8`) completely free of flash.

---

## 3. Step-by-Step Electro-Optical Assembly

1. **Bandpass Filters & M12 Optics (`X = ±52.0 mm`):**
   - Bond one `Ø10.4 × 1.1 mm` 850 nm narrow bandpass filter (`FWHM 28–30 nm`) inside each rear lens seat of `01_front_optical_bezel.stl` using minimal black RTV silicone around the perimeter.
   - Thread the two `3.6 mm f/2.0` M12 No-IR lenses into the left and right `OV9281` USB camera boards. Temporarily connect each camera to USB to focus on a crisp target at `350 mm`, then tighten the M12 lock rings.
2. **Optical Bench Population (`02_optical_bench_chassis.stl`):**
   - Seat left and right `OV9281` modules into the `25.6 × 26.0 mm` isolated stereo pockets (`B = 104.0 mm` center-to-center).
   - Clamp the `Ø12 × 35 mm` `850 nm` DOE laser barrel at `X = -29.0 mm` with thermal grease and bond the `10 kΩ NTC` bead directly against the copper diode sleeve (leads terminated to `J6`). Leave the front knurled focus ring aligned behind the bezel baffle.
   - Seat the `MS-A075V` iToF+RGB module (`36 × 36 × 13.5 mm`) into the center pocket (`X = 0.0 mm`) with thermally conductive silicone pad (`1.5 W/m·K`) facing the rear Main PCB cavity.
   - Mount the 2-layer `14 × 32 mm` Optical Sub-PCB (`VL53L8CX` + dual `850 nm` IR LEDs) into the `X = +29.0 mm` pocket via two `M2 × 5 mm` screws and plug the 8-pin `JST-SH` harness into `J101` on `B.Cu`.
3. **Main Controller PCB & Harnesses (`Z = 24.5 mm`):**
   - Connect `J2` (Left OV9281 4-pin), `J3` (Right OV9281 4-pin), `J4` (MS-A075V `JST-GH` 4-pin), `J5` (Laser diode 2-pin), `J6` (Laser NTC 2-pin), `J7` (Optical Sub-Board `JST-SH` 8-pin), and `J8` (Aux 5V grip lead).
   - Fasten the 4-layer Main PCB to the chassis standoffs with four `M2 × 4 mm` screws, confirming alignment of USB-C `J1` (`X = -30.0`), Aux 5V `J8` (`X = +30.0`), and top Scan tactile actuator `SW1` (`X = +38.0`).
4. **Front Bezel & Rear Cover Closure:**
   - Attach Part 01 (`01_front_optical_bezel.stl`) with four countersunk `M2 × 6 mm` screws. Ensure the `VL53L8CX` `45° × 45°` aperture at `X = +29.0 mm` is free of any glue or coverglass.
   - Attach Part 03 (`03_rear_shell_cover.stl`) over the rear `5× WS2812B-2020` distance bar window (`44 × 6 mm`) with four `M2 × 6 mm` screws.
5. **Battery Grip & Phone Clamp:**
   - Assemble the `21700` cell (`>= 4800 mAh`) + `IP5328P`/`IP5356` USB-C PD 5V/3A module inside Part 04 (`04_ergonomic_battery_grip.stl`), thread the captive `1/4"-20` thumbscrew into Part 02, and plug the 5V tail into `J8`. Slide Part 05 into the top cold-shoe rail.

---

## 4. Post-Assembly Optical Alignment & Verification

1. **Class 1 Laser Interlock Test:** Cover the `VL53L8CX` aperture (`X = +29.0 mm`) with a matte card inside `120 mm` while monitoring `LASER_SAFETY_OK` (`GPIO12`). Confirm the hardware AND gate (`U9`) drops laser emission to `0 mW` within `< 35 ms`, and re-arms only when moved past `140 mm`.
2. **DOE Fringe Focusing:** At `350 mm` target distance, view the `OV9281` stream (`Y800`) and rotate the `Ø12 mm` laser collimator lens for sharpest pseudo-random speckle contrast, then secure with one drop of removable threadlocker.
3. **Stereo + iToF ChArUco Calibration:** Capture `25–30` multi-angle frames of a `9 × 6` ChArUco target at `200–800 mm` under subdued ambient light with dual `850 nm` marker LEDs enabled; run `firmware/host_sdk/openferret_capture.py --calibrate` to solve intrinsics, exact `B = 104.0 mm` stereo baseline rectifiers, and `MS-A075V` extrinsic transformation.
