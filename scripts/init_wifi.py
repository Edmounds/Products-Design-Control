"""Create local AP credentials once, without printing or overwriting them."""
import secrets
from pathlib import Path

target = Path(__file__).resolve().parents[1] / "wifi_local.h"
try:
    target.touch(mode=0o600, exist_ok=False)
except FileExistsError:
    print("Keeping existing wifi_local.h")
else:
    target.write_text(
        "#pragma once\n"
        f'#define MD_WIFI_PASSWORD "{secrets.token_hex(12)}"\n'
        f'#define CAM_TEST_PASSWORD "{secrets.token_hex(12)}"\n',
        encoding="utf-8",
    )
    print("Created wifi_local.h for the controller, camera and standalone camera test.")
