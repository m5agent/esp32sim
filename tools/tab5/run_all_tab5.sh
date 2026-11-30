#!/bin/bash
set -euo pipefail
source "$(dirname "$0")/paths.sh"
: "${TAB5_C6_WLAN_BUILD:?set TAB5_C6_WLAN_BUILD to the ESP-Hosted SDIO build directory}"
: "${ESP32SIM_P4:?set ESP32SIM_P4 to the esp32sim-p4 executable}"
: "${ESP32SIM_ROM_DIR:?set ESP32SIM_ROM_DIR to the ROM directory}"
stock_build=${TAB5_C6_STOCK_BUILD:-"$TAB5_C6_WLAN_BUILD"}
ocr=${TAB5_OCR:-"$TAB5_RUN_DIR/frame-text"}
if [[ -z "${TAB5_OCR:-}" ]]; then
    swiftc "$harness/frame-text.swift" -o "$ocr"
fi
need() {
    for file in "$@"; do
        if [[ ! -s "$file" ]]; then
            printf 'Missing Tab5 input %s\n' "$file" >&2
            return 1
        fi
    done
}
for case_name in touch-1 touch-2 imu-1 power-1 rtc-1 rtc-2 microsd-1 wakeup-1 wakeup-2 wifi-1 wifi-2 wifi-3 wifi-1-softap mic-1 speaker-1-corrected; do
    need "$docs_firmware/$case_name/sketch.ino.merged.bin"
done
for probe in sdmmc-probe power-outputs usb-probe usb-register-compat; do
    need "$TAB5_FIXTURE_DIR/$probe/build/sketch.ino.merged.bin"
done
need "$TAB5_FIXTURE_DIR/speaker-1/compile.log" "$TAB5_FIXTURE_DIR/speaker-1/result.json"
need "$ESP32SIM_P4" "$ESP32SIM_ROM_DIR"/{esp32p4_rev0_rom,esp32c6_rev0_rom}.elf "$ocr"
for build in "$stock_build" "$TAB5_C6_WLAN_BUILD"; do
    need "$build"/{bootloader/bootloader.bin,partition_table/partition-table.bin,ota_data_initial.bin,network_adapter.bin}
done
need "$TAB5_C6_WLAN_BUILD/network_adapter.elf"
python3 "$harness/prepare_inputs.py" "$TAB5_FIRMWARE_DIR" "$TAB5_RUN_DIR"
cat > press.txt <<'SCRIPT'
2.0 touch 360 640 1
SCRIPT
cat > release.txt <<'SCRIPT'
2.0 touch 360 640 1
2.5 touch 360 640 0
SCRIPT
cat > multi.txt <<'SCRIPT'
2.0 contact 0 160 400 1
2.1 contact 1 540 880 1
SCRIPT
python3 - <<'PY'
from pathlib import Path
steps = [
    (5.6, 'serial import M5; M5.begin(); M5.Display.fillScreen(0x123456); print("TAB5_REPL_DRAW", M5.getBoard())'),
    (6.0, 'touch 233 456 1'),
    (6.2, 'serial M5.update(); print("TAB5_REPL_TOUCH", M5.Touch.getCount(), M5.Touch.getX(), M5.Touch.getY())'),
    (6.5, 'touch 233 456 0'),
    (6.7, 'serial M5.update()'),
    (6.8, 'serial M5.update()'),
    (6.9, 'serial M5.update(); print("TAB5_REPL_UP", M5.Touch.getCount())'),
]
# USB-JTAG REPL consumes CR. NUL keeps CR inside the action's text.
Path("uiflow-repl-cr.txt").write_bytes(b"".join(
    f"{sec} {action}".encode() + (b"\r\0" if action.startswith("serial ") else b"") + b"\n"
    for sec, action in steps))
PY
"$harness/run_tab5.sh" m5stack-tab5 final-gt-idle "$docs_firmware/touch-1/sketch.ino.merged.bin" 3.1
"$harness/run_tab5.sh" m5stack-tab5 final-gt-press "$docs_firmware/touch-1/sketch.ino.merged.bin" 2.8 --script press.txt --debug i2c1
"$harness/run_tab5.sh" m5stack-tab5 final-gt-release "$docs_firmware/touch-1/sketch.ino.merged.bin" 3.1 --script release.txt --debug i2c1
"$harness/run_tab5.sh" m5stack-tab5-st7123 final-st-multi "$docs_firmware/touch-2/sketch.ino.merged.bin" 2.8 --script multi.txt --debug i2c1
for version in 3 4; do
    "$harness/run_tab5.sh" m5stack-tab5 "final-25${version}-release" "firmware/uiflow2-v2.5.${version}.bin" 7.2 \
        --script uiflow-repl-cr.txt --debug dsi,i2c1
done

# Stock application validation. The same stock C6 adapter is required for both images.
coproc="c6:bootloader=$stock_build/bootloader/bootloader.bin,ptable=$stock_build/partition_table/partition-table.bin,otadata=$stock_build/ota_data_initial.bin,app=$stock_build/network_adapter.bin"
cat > stock-touch.txt <<'SCRIPT'
7.0 touch 83 755 1
7.45 touch 83 755 0
SCRIPT
for version in 3 4; do
    label="stock-final-25${version}"
    image="firmware/uiflow2-v2.5.${version}.bin"
    "$harness/run_tab5.sh" m5stack-tab5 "${label}-home" "$image" 9 --debug dma2d,ppa,dsi --coproc "$coproc"
    "$harness/run_tab5.sh" m5stack-tab5 "${label}-adc" "$image" 9 --script stock-touch.txt --debug i2c1 --coproc "$coproc"
done

# Prebuilt, separately labeled probe and corrected speaker copies are inputs.
"$harness/run_board_tab5.sh"
"$harness/run_network_tab5.sh"
"$harness/run_tab5.sh" m5stack-tab5 maker-final-prompt68 firmware/maker-fighter-1.4.bin 6.8 --script "$harness"/gamepad-idle.txt --debug usb_otg
"$harness/run_tab5.sh" m5stack-tab5 maker-final-idle firmware/maker-fighter-1.4.bin 7.5 --script "$harness"/gamepad-idle.txt --debug usb_otg
"$harness/run_tab5.sh" m5stack-tab5 maker-final-gamepad firmware/maker-fighter-1.4.bin 7.5 --script "$harness"/gamepad.txt --debug usb_otg
printf '2.0 usb-msc fs\n' > msc-full-speed.txt
"$harness/run_tab5.sh" m5stack-tab5 msc-final-sdk "$TAB5_FIXTURE_DIR/usb-probe/build/sketch.ino.merged.bin" 4 --script msc-full-speed.txt --debug usb_otg
"$harness/run_tab5.sh" m5stack-tab5 msc-final-register "$TAB5_FIXTURE_DIR/usb-register-compat/build/sketch.ino.merged.bin" 4.9 --script "$harness/msc.txt" --debug usb_otg
"$harness/run_tab5.sh" m5stack-tab5 speaker-final-full "$docs_firmware/speaker-1-corrected/sketch.ino.merged.bin" 12 --wav speaker-final-full.wav --debug i2c1
for source in tone silence; do
    "$harness/run_tab5.sh" m5stack-tab5 "mic-final-$source" "$docs_firmware/mic-1/sketch.ino.merged.bin" 4 --mic-wav "mic-$source.wav"
done
"$harness/run_tab5.sh" m5stack-tab5 mic-final-play "$docs_firmware/mic-1/sketch.ino.merged.bin" 16 --mic-wav mic-tone.wav --wav mic-final-play.wav --script "$harness/mic-play.txt"
python3 "$harness/check_tab5.py" "$ocr"
