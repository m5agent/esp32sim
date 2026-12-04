#!/usr/bin/env bash
set -euo pipefail

sim=${ESP32SIM_P4:?set ESP32SIM_P4 to the esp32sim-p4 executable}
rom=${ESP32SIM_ROM_DIR:?set ESP32SIM_ROM_DIR to the ROM directory}/esp32p4_rev300_rom.elf
case_name=${1:?pass display, imu, touch, multi-touch, or user-demo}
out=${2:?pass a new output directory}
mkdir "$out"
if [[ $case_name == user-demo ]]; then
  image=${USER_DEMO_BIN:?set USER_DEMO_BIN to user-demo.merged.bin in the firmware archive}
  here=$(dirname "$0")
  cp "$here/user-demo.txt" "$out/input.txt"
  shasum -a 256 "$sim" "$rom" "$image" > "$out/sha256"
  python3 "$here/user-demo-input.py" return > "$out/return.txt"
  for capture in idle function drag-300ms drag-1000ms tap return-mid return; do
    set --
    case "$capture" in
      idle) ;;
      function) set -- --script "$out/input.txt" ;;
      return-mid|return) set -- --script "$out/return.txt" ;;
      *)
        python3 "$here/user-demo-input.py" "$capture" > "$out/$capture.txt"
        set -- --script "$out/$capture.txt"
        ;;
    esac
    seconds=10
    if [[ $capture == return ]]; then seconds=12; fi
    if [[ $# != 0 ]]; then shasum -a 256 "$2" >> "$out/sha256"; fi
    "$sim" --board m5stack-corep4x --boot rom --rom "$rom" --flash-image "$image" \
      --max-seconds "$seconds" --timeout 90s --console both --tft-png "$out/$capture.png" \
      "$@" > "$out/$capture.log" 2> "$out/$capture.model"
  done
  python3 "$(dirname "$0")/check.py" user-demo "$out"
  exit
fi
firmware=${FIRMWARE_DIR:?set FIRMWARE_DIR to devices/corep4x/arduino-docs in the firmware archive}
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
