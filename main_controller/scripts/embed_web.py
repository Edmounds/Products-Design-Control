import gzip
from pathlib import Path

Import("env")
project = Path(env.subst("$PROJECT_DIR"))
compressed = gzip.compress((project / "web/index.html").read_bytes(), mtime=0)
if len(compressed) >= 15000:
    raise ValueError("Compressed web console exceeds the 15 KB budget")
rows = [", ".join(f"0x{b:02x}" for b in compressed[i:i + 16])
        for i in range(0, len(compressed), 16)]
header = "#pragma once\nstatic const unsigned char webUiGz[] PROGMEM = {\n    "
header += ",\n    ".join(rows) + "\n};\n"
target = project / "include/web_ui_gz.h"
if not target.exists() or target.read_text() != header:
    target.write_text(header)
