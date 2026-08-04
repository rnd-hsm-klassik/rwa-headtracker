#!/usr/bin/env bash
# Build and upload to the attached headtracker unit, baking the unit's BLE
# device name (from tools/known-boards.txt) into the firmware.
#
# Usage:
#   tools/flash.sh            # exactly one known unit must be attached
#   tools/flash.sh 01643F64   # require this specific unit (serial or name)
#
# The FQBN and upload speed come from rwaht/sketch.yaml. Each unit builds into
# its own build/<name>/ dir, so switching units never reuses a cached binary
# that advertises the wrong name (and re-flashing the same unit stays fast).
set -uo pipefail

cd "$(dirname "$0")/.."

PORT=$(tools/find-board.sh "${1:-}") || exit 2
SERIAL="${PORT##*-}"
NAME=$(sed 's/#.*//' tools/known-boards.txt | awk -v s="$SERIAL" '$1 == s { print $2; exit }')
if [ -z "$NAME" ]; then
  echo "flash: no device name mapped to serial $SERIAL in tools/known-boards.txt" >&2
  exit 2
fi

CLI=$(command -v arduino-cli || true)
if [ -z "$CLI" ]; then
  # Fall back to the CLI bundled with the Arduino IDE
  CLI="/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli"
fi
if [ ! -x "$CLI" ]; then
  echo "flash: arduino-cli not found on PATH or in the Arduino IDE bundle" >&2
  exit 2
fi

echo "flash: $NAME -> $PORT" >&2
exec "$CLI" compile -u -p "$PORT" \
  --build-path "$PWD/build/$NAME" \
  --build-property "compiler.cpp.extra_flags=-DDEVICE_NAME=\"$NAME\"" \
  rwaht
