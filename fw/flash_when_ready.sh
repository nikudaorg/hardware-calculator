#!/bin/zsh
# Wait for a BOOTSEL device, then flash the given UF2 (default hello_safe.uf2)
SCRIPT_DIR=$(cd -- "$(dirname -- "$0")" && pwd)
UF2=${1:-$SCRIPT_DIR/bridge/build/bridge.uf2}
for i in {1..1200}; do
  if picotool info >/dev/null 2>&1; then
    echo "$(date +%T) BOOTSEL device found, flashing $UF2"
    picotool load -x "$UF2" 2>&1 | tail -2
    exit 0
  fi
  sleep 1
done
echo "timeout waiting for BOOTSEL"; exit 1
