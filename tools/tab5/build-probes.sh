#!/usr/bin/env bash
# Compile the archived probe sources with the caller's pinned Arduino environment.
set -euo pipefail
harness=$(cd "$(dirname "$0")" && pwd)
: "${TAB5_FIXTURE_DIR:?set TAB5_FIXTURE_DIR to the compiled probe directory}"
TAB5_FIRMWARE_DIR=${TAB5_FIRMWARE_DIR:-"$HOME/Documents/m5stack-firmware-archive/devices/tab5"}
fqbn=${TAB5_FQBN:-m5stack:esp32:m5stack_tab5}
cli=("${ARDUINO_CLI:-arduino-cli}")
if [[ -n "${TAB5_ARDUINO_CONFIG:-}" ]]; then
    cli+=(--config-file "$TAB5_ARDUINO_CONFIG")
fi
mkdir -p "$TAB5_FIXTURE_DIR"
for source_dir in "$harness"/probes/*; do
    name=${source_dir##*/}
    fixture="$TAB5_FIXTURE_DIR/$name"
    mkdir -p "$fixture/sketch"
    cp "$source_dir/$name.ino" "$fixture/sketch/sketch.ino"
    "${cli[@]}" compile --fqbn "$fqbn" --build-path "$fixture/build" "$fixture/sketch" > "$fixture/build.log" 2>&1
done

sketch="$TAB5_FIRMWARE_DIR/arduino-docs/speaker-1/sketch/sketch/sketch.ino"
if [[ ! -s "$sketch" ]]; then
    sketch="$TAB5_FIRMWARE_DIR/speaker-1/sketch/sketch.ino"
fi
fixture="$TAB5_FIXTURE_DIR/speaker-1"
mkdir -p "$fixture/sketch"
cp "$sketch" "$fixture/sketch/sketch.ino"
status=0
"${cli[@]}" compile --fqbn "$fqbn" --build-path "$fixture/build" "$fixture/sketch" > "$fixture/compile.log" 2>&1 || status=$?
if [[ "$status" -eq 0 ]] || ! grep -Fq "stray '##' in program" "$fixture/compile.log"; then
    printf 'Unexpected original speaker build result (%s). See %s\n' "$status" "$fixture/compile.log" >&2
    exit 1
fi
printf '{"exit_code":%s}\n' "$status" > "$fixture/result.json"
