#!/usr/bin/env bash
# Build positive and negative P4 rev >= 3 diagnostics from the same ESP-IDF example.
set -euo pipefail
: "${IDF_PATH:?Activate ESP-IDF v5.5.4}"
out=${1:?Supply a fresh output directory}
version=$(idf.py --version)
if [[ "$version" != "ESP-IDF v5.5.4" ]]; then
    printf 'Expected ESP-IDF v5.5.4, got %s\n' "$version" >&2
    exit 1
fi

harness=$(cd "$(dirname "$0")" && pwd)
mkdir "$out"
out=$(cd "$out" && pwd)
project="$out/project"
mkdir "$project"
example="$IDF_PATH/examples/wifi/getting_started/station"
cp "$example/CMakeLists.txt" "$project/"
cp -R "$example/main" "$project/"
cp "$harness/rev3-sdio-dependencies.lock" "$project/dependencies.lock"
cd "$project"

cat > main/idf_component.yml <<'MANIFEST'
dependencies:
  espressif/esp_wifi_remote:
    version: "==1.3.0"
  espressif/esp_hosted:
    version: "==2.0.13"
MANIFEST
cat > sdkconfig.defaults <<'CONFIG'
CONFIG_ESP_WIFI_SOFTAP_SUPPORT=n
CONFIG_IDF_TARGET="esp32p4"
CONFIG_ESP32P4_REV_MIN_301=y
CONFIG_ESP_WIFI_SSID="esp32sim"
CONFIG_ESP_WIFI_PASSWORD="esp32sim-pass"
CONFIG_ESP_HOSTED_CUSTOM_SDIO_PINS=y
CONFIG_ESP_HOSTED_SDIO_GPIO_RESET_SLAVE=15
CONFIG_ESP_HOSTED_SDIO_RESET_ACTIVE_LOW=y
CONFIG_ESP_HOSTED_PRIV_SDIO_PIN_CMD_SLOT_1=13
CONFIG_ESP_HOSTED_PRIV_SDIO_PIN_CLK_SLOT_1=12
CONFIG_ESP_HOSTED_PRIV_SDIO_PIN_D0_SLOT_1=11
CONFIG_ESP_HOSTED_PRIV_SDIO_PIN_D1_4BIT_BUS_SLOT_1=10
CONFIG_ESP_HOSTED_PRIV_SDIO_PIN_D2_4BIT_BUS_SLOT_1=9
CONFIG_ESP_HOSTED_PRIV_SDIO_PIN_D3_4BIT_BUS_SLOT_1=8
CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y
CONFIG

export ESP_IDF_VERSION=5.5
idf.py -D IDF_TARGET=esp32p4 -D CCACHE_ENABLE=0 build
cmp dependencies.lock "$harness/rev3-sdio-dependencies.lock"
grep -qx 'CONFIG_SLAVE_IDF_TARGET_ESP32C6=y' sdkconfig
grep -qx 'CONFIG_ESP_HOSTED_SDIO_HOST_INTERFACE=y' sdkconfig
grep -qx 'CONFIG_ESP_HOSTED_RESET_GPIO_ACTIVE_LOW=y' sdkconfig
grep -qx 'CONFIG_ESP32P4_REV_MIN_FULL=301' sdkconfig

merge_image() (
    cd build
    python -m esptool --chip esp32p4 merge_bin -o "$1" -f raw @flash_args
)

merge_image "$out/baseline.bin"
component=managed_components/espressif__esp_hosted
preimage="$component/host/drivers/transport/transport_drv.c"
printf '%s  %s\n'   4a1739f54b718d304595d405e745db4af924af686473efdeecd810afbda44931 "$preimage" |
    shasum -a 256 -c -
patch -s -p1 -d "$component" < "$harness/patches/esp-hosted-2.0.13-keep-c6-enabled.patch"
cmake --build build
merge_image "$out/corrected.bin"
shasum -a 256 "$out/baseline.bin" "$out/corrected.bin" > "$out/firmware.sha256"
