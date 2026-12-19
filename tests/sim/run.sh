#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
dir=$(mktemp -d "${TMPDIR:-/tmp}/md-sim.XXXXXXXX")
trap 'unlink "$dir/sim" 2>/dev/null || true; rmdir "$dir"' EXIT
json=main_controller/.pio/libdeps/esp32-s3-devkitc-1/ArduinoJson/src
if [ ! -f "$json/ArduinoJson.h" ]; then
  echo "Build main_controller with PlatformIO first to install ArduinoJson." >&2
  exit 1
fi
flags=$(sed -n 's/^[[:space:]]*\(-D[XY]_ENA_ACTIVE_LOW=[01]\)$/\1/p' main_controller/platformio.ini)
"${CXX:-c++}" -std=c++17 -Wall -Wextra $flags -Itests/sim -Imain_controller/include -I"$json" tests/sim/controller.cpp -o "$dir/sim"
if [ "${1:-}" = --serve ]; then
  python3 tests/sim/serve.py "$dir/sim" "${2:-8765}"
  exit
fi
for group in rain motion travel calibration patrol exhausted batch climate disabled recheck quota \
             retarget timed failure stop_pump status persistence types photo retry stop interruption; do
  "$dir/sim" "$group"
done
