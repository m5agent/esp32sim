# Tab5 standalone regression

Run the original Tab5 board matrix against a release build of esp32sim-p4.
The checker emits 28 JSON verdicts. The reference result is 25 PASS,
one DOCS-DEFECT for the extra hash in the published Speaker example,
and two NOT RUN entries for documentation without runnable sketches.

## Inputs

- Set `ESP32SIM_P4` to the absolute path of the release executable and
  `ESP32SIM_ROM_DIR` to the P4 rev0 and C6 rev0 ROM ELF directory.
- `TAB5_FIRMWARE_DIR` defaults to
  `$HOME/Documents/m5stack-firmware-archive/devices/tab5`. Clone the
  [firmware archive](https://github.com/m5agent/m5stack-firmware-archive)
  and materialize its Git LFS objects before running. The harness verifies the
  Arduino merged images against their manifests. It retrieves the original
  M5Burner images for UIFlow2 v2.5.3, v2.5.4 and Maker Fighter 1.4 and verifies
  their SHA-256. A flat restored firmware directory containing the same named
  case directories and the pin-verified stock images also works.
- Set `TAB5_FIXTURE_DIR` to a directory for Arduino probe builds. Use Arduino
  CLI 1.3.1, M5Stack Arduino 3.2.5, M5Unified 0.3.0 and M5GFX 0.3.0. For an
  isolated Arduino installation, set `ARDUINO_CLI` and `TAB5_ARDUINO_CONFIG`.
  `TAB5_FQBN` overrides the default `m5stack:esp32:m5stack_tab5`.
- With ESP-IDF v5.4.2 active, run `build-c6-wlan.sh` from an empty build
  directory. Set `TAB5_C6_WLAN_BUILD` to the resulting `slave/build` directory.
  The stock UIFlow2 cases use that C6 image by default. To replay an older stock
  fixture, set `TAB5_C6_STOCK_BUILD` to a separate build with the same filenames.
  Check the ESP-Hosted component hashes in the
  [milestone manifest](https://github.com/m5agent/agent-work-logs/blob/b2c5b12a4d45e63069a6d15e6393b0c60f72e1b6/records/esp32sim/2026-11-26-tab5-milestone-3/run.json).
- Use macOS with Swift and `sips`, Python 3.12+, and Mtools. The runner builds
  the Swift OCR helper. `TAB5_OCR` can point to an existing copy.
- Set `TAB5_RUN_DIR` to a fresh output directory. All mutable flash-adjacent
  SD copies, input scripts, frames, serial, controller logs, and WAV captures
  go there. The runner generates the two FAT32 seeds and 733 Hz audio.
  `TAB5_TIMEOUT` and `TAB5_WAKE_TIMEOUT` extend the wall-clock budget on a
  busy host without changing virtual time or verdict logic.

From the fork root, with the variables above exported:

```sh
tools/tab5/build-probes.sh
tools/tab5/run_all_tab5.sh
```

After a run, recheck the same captures with:

```sh
python3 tools/tab5/check_tab5.py "$TAB5_RUN_DIR/frame-text"
```

The probe sources and guest criteria are from the
[Tab5 launcher work record](https://github.com/m5agent/agent-work-logs/tree/b50268351888f4ac0c1f061038188dee6092107a/records/esp32sim/2026-11-26-tab5-launcher).

## P4 rev 3 SDIO reset regression

The ESP-Hosted 2.0.13 station diagnostic on Tab5 must leave its active-low
C6 EN line released after reset. A separate regression builds the official
ESP-IDF v5.5.4 station example for P4 rev 3.1 with Tab5 slot 1 wiring and
preserves a baseline image. It applies the local diagnostic patch to the
hash-checked ESP-Hosted host source and rebuilds the corrected image.

With ESP-IDF v5.5.4 activated, use separate nonexistent directories for the
firmware build and regression output. Set the executable and ROM directory as
above. The ROM directory also needs `esp32p4_rev300_rom.elf`. Use the
[hash-pinned Tab5 C6 ZIP](https://github.com/m5agent/esp32sim/releases/download/m5-device-service-20261127/tab5-esp-hosted-2.0.13-c6.zip).

```sh
tools/tab5/build-rev3-sdio.sh "$TAB5_REV3_BUILD"
python3 tools/tab5/run-rev3-sdio.py "$TAB5_REV3_BUILD" "$TAB5_C6_ZIP" "$TAB5_REV3_RESULTS"
```

The baseline must reach slot 1 and time out on CMD5 with the C6 held in
reset. The corrected image must receive the CMD5 OCR, complete host setup
and return ESP-Hosted RPC `0x216` for `0x116` without a P4 reset. Both
results and all runtime and input hashes appear in `report.json`.
This diagnostic covers C6 transport on the modeled Tab5. The separate stock
launcher cases above exercise the display and touch behavior.
