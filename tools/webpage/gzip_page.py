#!/usr/bin/env python3
# Regenerate webpage/cfg_page_gz.h from webpage/cfg_page.html.
#
# The config portal serves the page pre-gzipped straight from flash
# (Content-Encoding: gzip): ~29 KB of HTML/JS shrinks to ~8 KB, which both
# loads faster over the lean SoftAP and saves ~21 KB of flash vs the old
# uncompressed PROGMEM string.
#
# build.sh runs this before every compile, so editing cfg_page.html is all
# that's needed — the generated header is committed only so the sketch also
# builds without the script having run.
#
# The gzip stream is DETERMINISTIC (mtime=0, no filename), so the generated
# header only changes when the HTML actually changes.
import gzip, pathlib, sys

root = pathlib.Path(__file__).resolve().parents[2]
src = root / "webpage" / "cfg_page.html"
dst = root / "webpage" / "cfg_page_gz.h"

html = src.read_bytes()
gz = gzip.compress(html, compresslevel=9, mtime=0)

lines = [
    "// GENERATED FILE — do not edit. Source: webpage/cfg_page.html;",
    "// regenerate with tools/webpage/gzip_page.py (build.sh does this automatically).",
    "#pragma once",
    "#include <stdint.h>",
    f"// {len(html)} bytes of HTML -> {len(gz)} bytes gzipped",
    f"static const uint32_t CFG_PAGE_GZ_LEN = {len(gz)};",
    "static const uint8_t  CFG_PAGE_GZ[] PROGMEM = {",
]
for i in range(0, len(gz), 20):
    lines.append("  " + ",".join(str(b) for b in gz[i:i + 20]) + ",")
lines.append("};")
out = "\n".join(lines) + "\n"

if dst.exists() and dst.read_text() == out:
    print(f"cfg_page_gz.h up to date ({len(html)} -> {len(gz)} bytes)")
else:
    dst.write_text(out)
    print(f"wrote cfg_page_gz.h ({len(html)} -> {len(gz)} bytes)")
