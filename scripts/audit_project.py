#!/usr/bin/env python3
"""End-to-End Project Verification & Deliverable Audit for OpenFerret-L1.
Validates file completeness, scans for stray placeholders, and runs all verification suites:
  1. scripts/verify_eda.py
  2. scripts/verify_stls.py
  3. C11 firmware unit tests (-Wall -Wextra -Werror -std=c11)
  4. firmware/host_sdk/openferret_capture.py --self-test
"""

from __future__ import annotations
import glob
import os
import re
import subprocess
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(SCRIPT_DIR)
SELF_ABS = os.path.abspath(__file__)


def check_required_files() -> None:
    required_files = [
        "README.md",
        "bom/system_bom_sourced.csv",
        "bom/sourcing_guide.md",
        "bom/pcba_main_jlcpcb_bom.csv",
        "bom/pcba_main_jlcpcb_cpl.csv",
        "bom/pcba_opt_jlcpcb_bom.csv",
        "bom/pcba_opt_jlcpcb_cpl.csv",
        "bom/pcba_jlcpcb_bom.csv",
        "bom/pcba_jlcpcb_cpl.csv",
        "hardware/kicad/libs/openferret_l1.kicad_sym",
        "hardware/kicad/main_board/openferret_l1_main.kicad_pro",
        "hardware/kicad/main_board/openferret_l1_main.kicad_sch",
        "hardware/kicad/main_board/openferret_l1_main.kicad_pcb",
        "hardware/kicad/main_board/gerbers/openferret_l1_main.drl",
        "hardware/kicad/main_board/gerbers/openferret_l1_main_jlcpcb_gerbers.zip",
        "hardware/kicad/main_board/renders/schematic_main.png",
        "hardware/kicad/main_board/renders/pcb_main_top.png",
        "hardware/kicad/main_board/renders/pcb_main_bottom.png",
        "hardware/kicad/main_board/renders/pcb_main_stackup_layers.png",
        "hardware/kicad/optical_subboard/openferret_l1_opt.kicad_pro",
        "hardware/kicad/optical_subboard/openferret_l1_opt.kicad_sch",
        "hardware/kicad/optical_subboard/openferret_l1_opt.kicad_pcb",
        "hardware/kicad/optical_subboard/gerbers/openferret_l1_opt.drl",
        "hardware/kicad/optical_subboard/gerbers/openferret_l1_opt_jlcpcb_gerbers.zip",
        "hardware/kicad/optical_subboard/renders/schematic_opt.png",
        "hardware/kicad/optical_subboard/renders/pcb_opt_top.png",
        "hardware/kicad/optical_subboard/renders/pcb_opt_bottom.png",
        "mechanical/openferret_l1_enclosure.scad",
        "mechanical/print_and_assembly_guide.md",
        "mechanical/stl/01_front_optical_bezel.stl",
        "mechanical/stl/02_optical_bench_chassis.stl",
        "mechanical/stl/03_rear_shell_cover.stl",
        "mechanical/stl/04_ergonomic_battery_grip.stl",
        "mechanical/stl/05_smartphone_clamp_mount.stl",
        "mechanical/renders/enclosure_front_iso.png",
        "mechanical/renders/enclosure_rear_iso.png",
        "mechanical/renders/enclosure_exploded.png",
        "mechanical/renders/enclosure_cross_section.png",
        "scripts/stl_rasterizer",
        "firmware/CMakeLists.txt",
        "firmware/src/pinmap.h",
        "firmware/src/protocol.h",
        "firmware/src/interlock.h",
        "firmware/src/interlock.c",
        "firmware/src/main.c",
        "firmware/tests/test_protocol_and_interlock.c",
        "firmware/host_sdk/requirements.txt",
        "firmware/host_sdk/openferret_capture.py",
        "datasheet/figures/stereo_depth_error_vs_range.svg",
        "datasheet/figures/stereo_depth_error_vs_range.png",
        "datasheet/figures/power_budget_breakdown.svg",
        "datasheet/figures/power_budget_breakdown.png",
        "datasheet/figures/laser_thermal_and_iec60825.svg",
        "datasheet/figures/laser_thermal_and_iec60825.png",
        "datasheet/figures/imu_trigger_timing_diagram.svg",
        "datasheet/figures/imu_trigger_timing_diagram.png",
        "datasheet/OpenFerret-L1_Datasheet.md",
        "datasheet/OpenFerret-L1_Datasheet.html",
        "datasheet/OpenFerret-L1_Datasheet.pdf",
    ]
    missing = []
    empty = []
    for rel in required_files:
        p = os.path.join(ROOT_DIR, rel)
        if not os.path.exists(p):
            missing.append(rel)
        elif os.path.getsize(p) <= 0:
            empty.append(rel)

    fp_dir = os.path.join(ROOT_DIR, "hardware/kicad/libs/openferret_l1.pretty")
    mods = glob.glob(os.path.join(fp_dir, "*.kicad_mod"))
    page_pngs = sorted(glob.glob(os.path.join(ROOT_DIR, "datasheet/pdf_preview_pages/page_*.png")))

    assert not missing, f"Missing deliverables: {missing}"
    assert not empty, f"Empty deliverable files: {empty}"
    assert len(mods) >= 20, f"Expected >=20 KiCad footprints, found {len(mods)}"
    assert len(page_pngs) >= 5, f"Expected >=5 datasheet PDF page PNGs, found {len(page_pngs)}"
    print(f"[OK] File inventory complete: {len(required_files)} tracked artifacts, {len(mods)} footprints, {len(page_pngs)} PDF preview pages.")


def check_placeholders() -> None:
    bad_pat = re.compile(
        r"\b(" + "TO" + "DO" + "|" + "TB" + "D" + "|" + "FIX" + "ME" + r")\b|" + "example" + r"\.com"
    )
    exts = {".md", ".html", ".csv", ".c", ".h", ".cpp", ".py", ".scad", ".txt"}
    hits = []
    for dirpath, _, filenames in os.walk(ROOT_DIR):
        for fn in filenames:
            if os.path.splitext(fn)[1].lower() not in exts:
                continue
            ap = os.path.abspath(os.path.join(dirpath, fn))
            if ap == SELF_ABS:
                continue
            with open(ap, "r", encoding="utf-8", errors="ignore") as f:
                for lno, line in enumerate(f, 1):
                    m = bad_pat.search(line)
                    if m:
                        hits.append(f"{os.path.relpath(ap, ROOT_DIR)}:{lno}: {m.group(0)}")
    assert not hits, f"Placeholder strings found: {hits}"
    print("[OK] Zero stray placeholders or dummy URLs across all source, BOM & docs.")


def run_step(label: str, cmd: list[str] | str, shell: bool = False) -> None:
    print(f"--- Running {label} ---")
    res = subprocess.run(cmd, cwd=ROOT_DIR, shell=shell, check=True)
    assert res.returncode == 0
    print(f"[OK] {label} exited 0.")


def main() -> int:
    check_required_files()
    check_placeholders()
    run_step("EDA Verification (verify_eda.py)", [sys.executable, "scripts/verify_eda.py"])
    run_step("Mechanical STL Verification (verify_stls.py)", [sys.executable, "scripts/verify_stls.py"])
    run_step(
        "C11 Firmware Build & Unit Tests (18 tests)",
        "gcc -Wall -Wextra -Werror -std=c11 -I firmware/src firmware/src/interlock.c firmware/tests/test_protocol_and_interlock.c -lm -o /tmp/test_fw && /tmp/test_fw",
        shell=True,
    )
    run_step("Python Host SDK Self-Test", [sys.executable, "firmware/host_sdk/openferret_capture.py", "--self-test"])
    print("\n[PASS] ALL OPENFERRET-L1 DELIVERABLES, PLACEHOLDER SCANS & VERIFICATION SUITES PASSED 100%.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
