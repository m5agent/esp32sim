# Shared by the Tab5 entry points. Resolve caller-provided paths before cd.
harness=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
: "${TAB5_RUN_DIR:?set TAB5_RUN_DIR to a run-output directory}"
: "${TAB5_FIXTURE_DIR:?set TAB5_FIXTURE_DIR to the compiled probe directory}"
TAB5_FIRMWARE_DIR=${TAB5_FIRMWARE_DIR:-"$HOME/Documents/m5stack-firmware-archive/devices/tab5"}
mkdir -p "$TAB5_RUN_DIR"
TAB5_RUN_DIR=$(cd "$TAB5_RUN_DIR" && pwd)
TAB5_FIXTURE_DIR=$(cd "$TAB5_FIXTURE_DIR" && pwd)
TAB5_FIRMWARE_DIR=$(cd "$TAB5_FIRMWARE_DIR" && pwd)
if [[ -d "$TAB5_FIRMWARE_DIR/arduino-docs" ]]; then
    docs_firmware="$TAB5_FIRMWARE_DIR/arduino-docs"
else
    docs_firmware="$TAB5_FIRMWARE_DIR"
fi
export TAB5_RUN_DIR TAB5_FIXTURE_DIR TAB5_FIRMWARE_DIR
cd "$TAB5_RUN_DIR"
