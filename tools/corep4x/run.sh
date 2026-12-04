#!/usr/bin/env bash
set -euo pipefail

sim=${ESP32SIM_P4:?set ESP32SIM_P4 to the esp32sim-p4 executable}
rom=${ESP32SIM_ROM_DIR:?set ESP32SIM_ROM_DIR to the ROM directory}/esp32p4_rev300_rom.elf
firmware=${FIRMWARE_DIR:?set FIRMWARE_DIR to devices/corep4x/arduino-docs in the firmware archive}
case_name=${1:?pass display, imu, touch, or multi-touch}
out=${2:?pass a new output directory}
mkdir "$out"
image="$firmware/$case_name/sketch.ino.merged.bin"
set --
case "$case_name" in
  display|imu) ;;
  touch|multi-touch)
    cp "$(dirname "$0")/$case_name.txt" "$out/input.txt"
    set -- --script "$out/input.txt"
    ;;
  *) printf 'Unknown case %s\n' "$case_name" >&2; exit 2 ;;
esac

shasum -a 256 "$sim" "$rom" "$image" > "$out/sha256"
"$sim" --board m5stack-corep4x --boot rom --rom "$rom" --flash-image "$image" \
  --max-seconds "${COREP4X_SECONDS:-6}" --timeout 60s --console both --tft-png "$out/frame.png" \
  "$@" > "$out/console.log" 2> "$out/model.log"
