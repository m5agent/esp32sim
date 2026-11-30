#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "$0")/paths.sh"
c6=${TAB5_C6_WLAN_BUILD:?set TAB5_C6_WLAN_BUILD to the ESP-Hosted 2.0.13 SDIO slave build directory}
coproc="c6:bootloader=$c6/bootloader/bootloader.bin,ptable=$c6/partition_table/partition-table.bin,otadata=$c6/ota_data_initial.bin,app=$c6/network_adapter.bin,elf=$c6/network_adapter.elf,stub=bb_init=0"
ap=$(python3 - "$docs_firmware/wifi-1" <<'PY'
from pathlib import Path
import json
import re
import sys
root = Path(sys.argv[1])
manifest = root / "firmware.json"
if manifest.is_file():
    relative = Path(json.loads(manifest.read_text())["sketch_files"]["sketch.ino"]["path"])
    sketch = root / relative.relative_to(Path("devices/tab5/arduino-docs/wifi-1"))
else:
    sketch = root / "sketch/sketch.ino"
s = sketch.read_text()
ssid, password = [re.search(r'\b' + name + r'\s*=\s*"([^"]*)"', s)[1] for name in ("ssid", "password")]
assert (ssid, password) == ("ssid", "password"), "expected the published example placeholder AP values"
print(f"ssid={ssid},psk={password}")
PY
)
"$harness/run_tab5.sh" m5stack-tab5 tab5-wifi-ap "$docs_firmware/wifi-1/sketch.ino.merged.bin" 10 --coproc "$coproc" --wifi "$ap" --net nat --debug net &
sta=$!
"$harness/run_tab5.sh" m5stack-tab5 tab5-scan-ap "$docs_firmware/wifi-2/sketch.ino.merged.bin" 9 --coproc "$coproc" --wifi "$ap" --net none --debug net &
scan=$!
"$harness/run_tab5.sh" m5stack-tab5 tab5-sntp-ap "$docs_firmware/rtc-2/sketch.ino.merged.bin" 18 --coproc "$coproc" --wifi "$ap" --net none,epoch=1764150000 --debug net,i2c1 &
sntp=$!
"$harness/run_tab5.sh" m5stack-tab5 tab5-softap "$docs_firmware/wifi-1-softap/sketch.ino.merged.bin" 10 --coproc "$coproc" --wifi-sta "$ap" --debug wifi-frames &
softap=$!
status=0
for pid in "$sta" "$scan" "$sntp" "$softap"; do
    wait "$pid" || status=1
done
exit "$status"
