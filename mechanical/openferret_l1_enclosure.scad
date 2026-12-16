// ============================================================================
// OpenFerret-L1 Handheld 3D LiDAR Scanner — Parametric OpenSCAD Enclosure
// ============================================================================
// Global Coordinate Origin (0,0,0) = Front Optical Window Plane Center
//   +X = Right | +Y = Up | +Z = Rearwards into housing
// Shared Envelope & Baseline Constants (synchronized 1:1 with PCBs & BOM):
//   Scanner Head : 144.0 (W) x 44.0 (H) x 34.0 (D) mm
//   Stereo Base  : B = 104.0 mm (OV9281 centers at X = +-52.0 mm, Y = 0)
//   Center MS-A075V ToF+RGB : X = 0.0, Y = 0.0, Z = 2.5..16.0 mm
//   850nm DOE Laser Barrel  : X = -29.0, Y = 0.0, Z = 1.5..21.5 mm (OD 12mm)
//   Front Optical Sub-PCB   : X = +29.0, Y = 0.0, Z = 4.5..6.1 mm (14x32mm)
//   Main Controller PCB     : X = 0.0, Y = 0.0, Z = 24.5..26.1 mm (128x32mm)
//   Bottom USB-C (J1)       : X = -30.0 (clears 1/4"-20 tripod boss at X = 0)
//   Bottom Aux 5V (J8)      : X = +30.0
//   Top Scan Button (SW1)   : X = +38.0
// ============================================================================

PART_TO_RENDER = "all_assembled"; // "front_bezel" | "chassis" | "rear_cover" | "battery_grip" | "phone_clamp" | "all_assembled" | "exploded"
$fn = 48;

HEAD_W = 144.0;
HEAD_H = 44.0;
HEAD_D = 34.0;
CORNER_R = 5.0;
WALL = 2.4;

BASELINE_X = 52.0;   // +-52.0 -> 104.0 mm stereo baseline
LASER_X    = -29.0;
OPT_PCB_X  = +29.0;
USBC_X     = -30.0;
AUX5V_X    = +30.0;
SCAN_BTN_X = +38.0;

module rounded_box(w, h, d, r=CORNER_R) {
    linear_extrude(height=d)
        offset(r=r) offset(r=-r)
            square([w, h], center=true);
}

module part_01_front_optical_bezel() {
    // 144 x 44 x 6 mm matte-black front optical shroud (Z = 0..6 mm)
    difference() {
        rounded_box(HEAD_W, HEAD_H, 6.0, CORNER_R);

        // Left & Right OV9281 M12 lens + 850nm narrow bandpass filter ports (Z = 0..6)
        for (sx = [-BASELINE_X, BASELINE_X]) {
            translate([sx, 0, -0.5]) cylinder(d=14.0, h=7.0);
            // Inner filter seating counterbore (OD 16.0mm, depth 2.5mm from rear)
            translate([sx, 0, 3.2]) cylinder(d=16.5, h=3.2);
        }

        // Left-center 850nm DOE laser aperture & stray-light baffle at X = -29 mm
        translate([LASER_X, 0, -0.5]) cylinder(d=12.4, h=7.0);

        // Center MaixSense MS-A075V ToF + 2MP RGB optical window (30 x 22 mm)
        translate([0, 0, -0.5]) linear_extrude(height=7.0) square([30.0, 22.0], center=true);

        // Right-center Optical Sub-PCB: chamfered 45x45 deg VL53L8CX FoV cone + dual 850nm LED ports
        translate([OPT_PCB_X, 0, -0.5]) cylinder(d1=13.5, d2=9.0, h=7.0);
        for (sy = [-10.0, 10.0]) {
            translate([OPT_PCB_X, sy, -0.5]) cylinder(d=5.2, h=7.0);
        }

        // 4x corner M2.0 countersunk bezel screws
        for (mx = [-66.0, 66.0], my = [-16.5, 16.5]) {
            translate([mx, my, -0.2]) cylinder(d=2.2, h=6.5);
            translate([mx, my, -0.1]) cylinder(d1=4.2, d2=2.2, h=1.8);
        }
    }
}

module part_02_optical_bench_chassis() {
    // 144 x 44 x 24 mm structural optical bench (PETG-CF, Z = 4.0..28.0 mm)
    translate([0, 0, 4.0])
    difference() {
        union() {
            rounded_box(HEAD_W, HEAD_H, 24.0, CORNER_R);
            // Bottom 1/4"-20 tripod reinforcing lug at X = 0
            translate([0, -HEAD_H/2 - 1.5, 12.0]) cube([20.0, 3.5, 16.0], center=true);
            // Top cold-shoe dovetail accessory boss at X = 0
            translate([0, HEAD_H/2 + 2.2, 12.0]) cube([24.0, 4.4, 20.0], center=true);
        }

        // Main rear PCB & internal wiring cavity (Z = 20.0..24.5 local = 24.0..28.5 global)
        translate([0, 0, 17.5]) rounded_box(HEAD_W - 2*WALL, HEAD_H - 2*WALL, 7.2, CORNER_R - 1.5);

        // Isolated Bay 1 & 2: L/R OV9281 (26x26x19mm at X = +-52mm)
        for (sx = [-BASELINE_X, BASELINE_X]) {
            translate([sx, 0, -0.5]) cube([26.2, 26.2, 18.5], center=false); // cut shifted below:
        }
        // Clean centered pockets for 5 optical bays:
        translate([-BASELINE_X, 0, 9.0]) cube([26.2, 26.2, 19.0], center=true);
        translate([+BASELINE_X, 0, 9.0]) cube([26.2, 26.2, 19.0], center=true);
        // Laser barrel saddle bore (OD 12.3 mm at X = -29 mm)
        translate([LASER_X, 0, -0.5]) cylinder(d=12.4, h=20.0);
        // MS-A075V ToF cube pocket (36.8 x 36.8 mm, clears walls nicely)
        translate([0, 0, 8.5]) cube([36.8, 36.8, 18.0], center=true);
        // Optical Sub-PCB bay (14.6 x 32.8 mm at X = +29 mm)
        translate([OPT_PCB_X, 0, 8.5]) cube([14.6, 32.8, 18.0], center=true);

        // Bottom 1/4"-20 knurled heat-set insert pocket at X = 0, Y = bottom, Z_global = 16 mm
        translate([0, -HEAD_H/2 + 4.0, 12.0]) rotate([90, 0, 0]) cylinder(d=8.2, h=11.0, center=true);
        // Bottom USB-C (J1) access slot at X = -30.0 mm
        translate([USBC_X, -HEAD_H/2 + 1.0, 20.5]) cube([10.5, 6.0, 4.6], center=true);
        // Bottom Aux 5V power port slot at X = +30.0 mm
        translate([AUX5V_X, -HEAD_H/2 + 1.0, 20.5]) cube([8.0, 6.0, 4.6], center=true);
        // Top tactile Scan button slot at X = +38.0 mm
        translate([SCAN_BTN_X, HEAD_H/2 - 1.0, 20.5]) cube([6.5, 6.0, 4.2], center=true);
        // Top cold-shoe T-slot channel
        translate([0, HEAD_H/2 + 3.2, 12.0]) cube([18.6, 2.8, 21.0], center=true);
        translate([0, HEAD_H/2 + 4.0, 12.0]) cube([12.8, 3.0, 21.0], center=true);

        // 4x Corner M2 heat-set insert bores (front and rear)
        for (mx = [-66.0, 66.0], my = [-16.5, 16.5]) {
            translate([mx, my, -0.2]) cylinder(d=3.2, h=7.0);
            translate([mx, my, 17.5]) cylinder(d=3.2, h=7.0);
        }
        // Main PCB 4x M2 standoff bores (X=+-60, Y=+-12.5)
        for (mx = [-60.0, 60.0], my = [-12.5, 12.5]) {
            translate([mx, my, 14.0]) cylinder(d=3.2, h=7.0);
        }
    }
}

module part_03_rear_shell_cover() {
    // 144 x 44 x 8 mm contoured rear cover (Z = 26.0..34.0 mm)
    translate([0, 0, 26.0])
    difference() {
        rounded_box(HEAD_W, HEAD_H, 8.0, CORNER_R);
        // Interior clearance pocket for Main PCB rear WS2812B & headers
        translate([0, 0, -0.5]) rounded_box(HEAD_W - 2*WALL, HEAD_H - 2*WALL, 6.0, CORNER_R - 1.5);
        // Rear 5-LED WS2812B distance bar window (44 x 6 mm centered at Y = +6 mm)
        translate([0, 6.0, 4.0]) cube([44.0, 6.0, 6.0], center=true);
        // Subtle vertical convection louvers on left/right rear flanks
        for (sx = [-52.0, -47.0, 47.0, 52.0]) {
            translate([sx, 0, 4.0]) cube([2.0, 22.0, 6.0], center=true);
        }
        // 4x corner rear M2 screws
        for (mx = [-66.0, 66.0], my = [-16.5, 16.5]) {
            translate([mx, my, -0.5]) cylinder(d=2.2, h=9.0);
        }
    }
}

module part_04_ergonomic_battery_grip() {
    // Detachable Dia 34 x 118 mm 21700 battery handle below tripod boss
    translate([0, -HEAD_H/2 - 61.0, 16.0]) rotate([-90, 0, 0])
    difference() {
        union() {
            cylinder(d1=31.0, d2=35.0, h=116.0, center=true);
            // Top tripod mating collar flange
            translate([0, 0, 55.0]) cylinder(d=38.0, h=6.0, center=true);
        }
        // Internal 21700 Li-Ion battery tube (Dia 22.0 x 78mm)
        translate([0, 0, -6.0]) cylinder(d=22.0, h=80.0, center=true);
        // Top IP5328P power bank PCB bay + cable gland slot
        translate([0, 0, 43.0]) cube([24.0, 18.0, 22.0], center=true);
        translate([0, 0, 56.0]) cylinder(d=6.8, h=8.0, center=true); // 1/4"-20 stud bore
        // Tactile longitudinal grip flutes
        for (a = [0:30:330]) {
            rotate([0, 0, a]) translate([17.5, 0, -4.0]) cylinder(d=2.6, h=84.0, center=true);
        }
        // Bottom USB-C recharge cutout
        translate([0, -14.0, -55.0]) cube([10.5, 8.0, 6.0], center=true);
    }
}

module part_05_smartphone_clamp_mount() {
    // Top cold-shoe dovetail foot + dual-jaw smartphone clamp (58..90mm width)
    translate([0, HEAD_H/2 + 28.0, 16.0])
    difference() {
        union() {
            // Cold-shoe foot
            translate([0, -22.5, 0]) cube([18.0, 2.2, 18.0], center=true);
            translate([0, -18.0, 0]) cube([12.0, 9.0, 12.0], center=true);
            // Fixed backplate & jaws
            cube([24.0, 42.0, 6.0], center=true);
            translate([0, -19.0, 9.0]) cube([24.0, 5.0, 16.0], center=true);
            translate([0, +19.0, 9.0]) cube([24.0, 5.0, 16.0], center=true);
        }
        // Thumbscrew slot for phone width tensioning
        translate([0, 0, 0]) cube([8.0, 26.0, 8.0], center=true);
    }
}

if (PART_TO_RENDER == "front_bezel") part_01_front_optical_bezel();
else if (PART_TO_RENDER == "chassis") part_02_optical_bench_chassis();
else if (PART_TO_RENDER == "rear_cover") part_03_rear_shell_cover();
else if (PART_TO_RENDER == "battery_grip") part_04_ergonomic_battery_grip();
else if (PART_TO_RENDER == "phone_clamp") part_05_smartphone_clamp_mount();
else if (PART_TO_RENDER == "exploded") {
    translate([0, 0, -18.0]) color("#1F2937") part_01_front_optical_bezel();
    color("#374151") part_02_optical_bench_chassis();
    translate([0, 0, +20.0]) color("#4B5563") part_03_rear_shell_cover();
    translate([0, -24.0, 0]) color("#1E3A5F") part_04_ergonomic_battery_grip();
    translate([0, +22.0, 0]) color("#0F766E") part_05_smartphone_clamp_mount();
} else {
    color("#1F2937") part_01_front_optical_bezel();
    color("#374151") part_02_optical_bench_chassis();
    color("#4B5563") part_03_rear_shell_cover();
    color("#1E3A5F") part_04_ergonomic_battery_grip();
    color("#0F766E") part_05_smartphone_clamp_mount();
}
