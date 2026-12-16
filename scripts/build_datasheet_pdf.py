#!/usr/bin/env python3
"""Render OpenFerret-L1_Datasheet.html -> A4 PDF via Playwright Chromium, verify zero broken
images and zero horizontal/vertical overflow on every .sheet page, and save per-page PNGs
to datasheet/pdf_preview_pages/page_NN.png for visual inspection.
"""

from __future__ import annotations
import os
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(SCRIPT_DIR)
HTML_PATH = os.path.join(ROOT_DIR, "datasheet/OpenFerret-L1_Datasheet.html")
PDF_PATH = os.path.join(ROOT_DIR, "datasheet/OpenFerret-L1_Datasheet.pdf")
PREVIEW_DIR = os.path.join(ROOT_DIR, "datasheet/pdf_preview_pages")


def main() -> int:
    from playwright.sync_api import sync_playwright

    os.makedirs(PREVIEW_DIR, exist_ok=True)
    # Remove stale preview PNGs from prior revisions
    for fn in os.listdir(PREVIEW_DIR):
        if fn.endswith(".png"):
            os.remove(os.path.join(PREVIEW_DIR, fn))

    with sync_playwright() as p:
        browser = p.chromium.launch(headless=True, args=["--no-sandbox", "--disable-gpu"])
        page = browser.new_page(viewport={"width": 1240, "height": 1754}, device_scale_factor=2)
        page.goto(f"file://{os.path.abspath(HTML_PATH)}", wait_until="networkidle")
        page.evaluate("document.fonts.ready")

        # 1. Verify zero broken images across entire datasheet
        img_stats = page.evaluate("""() => {
            const imgs = Array.from(document.querySelectorAll('img'));
            return imgs.map(im => ({
                src: im.getAttribute('src'),
                complete: im.complete,
                naturalWidth: im.naturalWidth,
                naturalHeight: im.naturalHeight
            }));
        }""")
        broken = [im for im in img_stats if not im["complete"] or im["naturalWidth"] <= 0]
        assert not broken, f"Broken images in datasheet HTML: {broken}"

        # 2. Verify zero overflow horizontally and on every fixed A4 .sheet vertically
        sheet_stats = page.evaluate("""() => {
            const sheets = Array.from(document.querySelectorAll('.sheet'));
            return {
                docOverflowX: document.documentElement.scrollWidth - document.documentElement.clientWidth,
                sheets: sheets.map((s, idx) => ({
                    page: idx + 1,
                    scrollW: s.scrollWidth,
                    clientW: s.clientWidth,
                    scrollH: s.scrollHeight,
                    clientH: s.clientHeight,
                    overflowY: s.scrollHeight - s.clientHeight,
                    overflowX: s.scrollWidth - s.clientWidth
                }))
            };
        }""")
        assert sheet_stats["docOverflowX"] <= 1, f"Document horizontal overflow: {sheet_stats['docOverflowX']}"
        bad_pages = []
        for s in sheet_stats["sheets"]:
            print(f"  Sheet {s['page']}: {s['scrollW']}x{s['scrollH']} (box {s['clientW']}x{s['clientH']}, dy={s['overflowY']}, dx={s['overflowX']})")
            if s["overflowX"] > 1 or s["overflowY"] > 2:
                bad_pages.append(s)
        assert not bad_pages, f"Page overflow detected: {bad_pages}"

        # 3. Export exact CSS A4 PDF
        page.pdf(path=PDF_PATH, format="A4", print_background=True, prefer_css_page_size=True)

        # 4. Screenshot every .sheet element cleanly at 2x resolution
        loc = page.locator(".sheet")
        count = loc.count()
        for i in range(count):
            png_out = os.path.join(PREVIEW_DIR, f"page_{i + 1:02d}.png")
            loc.nth(i).screenshot(path=png_out)
            print(f"Saved preview {png_out}")

        browser.close()

    print(f"[PASS] Built {PDF_PATH} ({count} pages, {len(img_stats)} verified images, 0 overflows).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
