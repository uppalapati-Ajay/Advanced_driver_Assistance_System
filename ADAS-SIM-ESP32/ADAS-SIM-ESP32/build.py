#!/usr/bin/env python3
"""Build the single-file dashboard:
   web/dashboard.html = dashboard.template.html + core.js + dashboard.js
   The page is the whole system: drive the car, the ECU (browser copy or your ESP32) reacts."""
import pathlib
root = pathlib.Path(__file__).parent / "web"
core = (root / "core.js").read_text()
d = (root / "dashboard.template.html").read_text()
d = d.replace("/*__CORE__*/", core).replace("/*__DASH__*/", (root / "dashboard.js").read_text())
(root / "dashboard.html").write_text(d)
print("built web/dashboard.html ", len(d) // 1024, "KB")
