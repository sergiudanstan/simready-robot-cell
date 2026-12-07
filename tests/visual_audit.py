#!/usr/bin/env python3
"""Multi-angle Chrome visual audit for the UR5e Industrial Kitting Cell."""

import http.server
import os
import socketserver
import sys
import threading
from pathlib import Path
from playwright.sync_api import sync_playwright

REPO_DIR = Path(__file__).resolve().parent.parent
OUT_DIR = Path(sys.argv[1]) if len(sys.argv) > 1 else (REPO_DIR / "audit_shots")
OUT_DIR.mkdir(parents=True, exist_ok=True)


def main():
    os.chdir(REPO_DIR)

    class QuietHandler(http.server.SimpleHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

    httpd = socketserver.TCPServer(("127.0.0.1", 0), QuietHandler)
    port = httpd.server_address[1]
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{port}/"

    console_errors = []
    page_errors = []
    failed_reqs = []

    with sync_playwright() as p:
        browser = p.chromium.launch(channel="chrome", headless=True)
        page = browser.new_page(viewport={"width": 1440, "height": 900})
        page.on("console", lambda m: console_errors.append(m.text) if m.type == "error" else None)
        page.on("pageerror", lambda e: page_errors.append(str(e)))
        page.on("requestfailed", lambda r: failed_reqs.append(f"{r.url}: {r.failure}"))

        page.goto(url, wait_until="networkidle")
        page.wait_for_function("() => window.__cellDebug && window.__cellDebug.ready", timeout=30000)

        def snap(fname, state):
            page.evaluate("(s) => window.__cellDebug.setState(s)", state)
            page.wait_for_timeout(150)
            out_path = OUT_DIR / fname
            page.screenshot(path=str(out_path))
            print(f"CAPTURED {fname}")

        t_feed = page.evaluate("() => window.__cellDebug.findStepTime('S1', 0) + 0.55")
        t_grasp = page.evaluate("() => window.__cellDebug.findStepTime('S4', 0)")
        t_klt_place = page.evaluate("() => window.__cellDebug.findStepTime('S7', 0)")
        t_crate_place = page.evaluate("() => window.__cellDebug.findStepTime('S7', 1)")

        # 1. Overview during S1_FEED
        snap("01_overview_feed.png", {"run": "nominal", "playing": False, "time": t_feed, "camera": "overview", "signals": True, "safety": False, "reach": False, "tab": "part"})
        # 2. Pick Zone close-up at S4_GRASP
        snap("02_pick_grasp.png", {"run": "nominal", "playing": False, "time": t_grasp, "camera": "pick", "signals": True, "safety": False, "reach": False, "tab": "io"})
        # 3. KLT Place close-up (Type-A block)
        snap("03_klt_place.png", {"run": "nominal", "playing": False, "time": t_klt_place, "camera": "klt", "signals": True, "safety": False, "reach": False, "tab": "seq"})
        # 4. Blue Crate Place close-up (Type-B bushing)
        snap("04_crate_place.png", {"run": "nominal", "playing": False, "time": t_crate_place, "camera": "klt", "signals": True, "safety": False, "reach": False, "tab": "plc"})
        # 5. Stack light + Euro pallet + guards
        snap("05_stacklight_pallet.png", {"run": "nominal", "playing": False, "time": t_feed, "camera": "pallet", "signals": True, "safety": False, "reach": False, "tab": "part"})
        # 6. Top Plan floor layout
        snap("06_top_plan.png", {"run": "nominal", "playing": False, "time": t_klt_place, "camera": "top", "signals": True, "safety": False, "reach": False, "tab": "run"})
        # 7. All Overlays (Signals + Safety Curtain + UR5e Reach)
        snap("07_overlays.png", {"run": "nominal", "playing": False, "time": t_feed, "camera": "overview", "signals": True, "safety": True, "reach": True, "tab": "io"})
        # 8. E-Stop fault state
        page.evaluate("() => window.__cellDebug.setState({ run: 'estop', playing: false })")
        t_estop = page.evaluate("() => window.__cellDebug.findStepTime('S9', 0) + 0.3")
        snap("08_estop_fault.png", {"run": "estop", "playing": False, "time": t_estop, "camera": "overview", "signals": True, "safety": False, "reach": False, "tab": "io"})

        # Interactive sanity checks: Explode slider & click-to-inspect
        page.evaluate("() => window.__cellDebug.setState({ run: 'nominal', playing: false, explode: 0.6 })")
        page.wait_for_timeout(100)
        page.evaluate("() => window.__cellDebug.setState({ explode: 0.0 })")
        page.mouse.click(480, 500)
        page.wait_for_timeout(150)
        part_text = page.locator("#tab-part").inner_text()
        print("CLICK-TO-INSPECT RESULT:", part_text.splitlines()[0] if part_text.strip() else "EMPTY")

        browser.close()
    httpd.shutdown()

    print(f"\nCONSOLE ERRORS: {len(console_errors)}")
    for e in console_errors:
        print("  ERR:", e)
    print(f"PAGE ERRORS:    {len(page_errors)}")
    for e in page_errors:
        print("  PERR:", e)
    print(f"FAILED REQS:    {len(failed_reqs)}")
    for e in failed_reqs:
        print("  FREQ:", e)

    if console_errors or page_errors or failed_reqs:
        sys.exit(1)


if __name__ == "__main__":
    main()
