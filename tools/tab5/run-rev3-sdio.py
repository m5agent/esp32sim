#!/usr/bin/env python3
"""Check the original and corrected Tab5 P4 rev 3 host with the same ESP-Hosted C6."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
from zipfile import ZipFile

SIDECAR_SHA256 = "73fba21169b8a518b7cc9f46681446f8a1e1b769a9084301d7501a2347b487c2"
PINS = "SDIO slot 1 (CLK 12, CMD 13, D0-D3 [11, 10, 9, 8]), EN on GPIO 15"
SEGMENTS = {
    "bootloader": "bootloader/bootloader.bin",
    "ptable": "partition_table/partition-table.bin",
    "otadata": "ota_data_initial.bin",
    "app": "network_adapter.bin",
}


def sha256(path):
    with path.open("rb") as data:
        return hashlib.file_digest(data, "sha256").hexdigest()


def run_case(binary, rom, sidecar, firmware, output):
    command = [
        binary, "--board", "m5stack-tab5", "--boot", "rom", "--rom", rom,
        "--flash-image", firmware, "--max-seconds", "6", "--console", "both",
        "--no-dump", "--coproc", sidecar, "--debug", "sdmmc",
    ]
    serial_path = output / f"{firmware.stem}.serial.log"
    trace_path = output / f"{firmware.stem}.trace.log"
    with serial_path.open("wb") as serial, trace_path.open("wb") as trace:
        try:
            exit_code = subprocess.run(command, stdout=serial, stderr=trace, timeout=90).returncode
        except subprocess.TimeoutExpired:
            exit_code = None
    serial = serial_path.read_text(errors="replace")
    trace = trace_path.read_text(errors="replace")
    observations = {
        "exit_code": exit_code,
        "firmware_sha256": sha256(firmware),
        "tab5_wiring": PINS in trace,
        "cmd5_no_response": "slot 1 CMD5 arg 0x00000000 -> Err(NoResponse)" in trace,
        "cmd5_ocr": "slot 1 CMD5 arg 0x00000000 -> Ok(Short(2701099008))" in trace,
        "host_ocr_timeout": "send_op_cond (1) returned 0x107" in serial,
        "c6_held_in_reset": "[c6] stop: held in reset" in trace,
        "host_init": "Slave init_config received from host" in serial,
        "rpc": "Resp_MSGId for req[0x116] is [0x216]" in serial,
        "p4_resets": trace.count("p4 chip reset"),
    }
    if firmware.stem == "baseline":
        expected = (observations["cmd5_no_response"] and observations["host_ocr_timeout"]
                    and observations["c6_held_in_reset"] and not observations["rpc"])
    else:
        expected = (observations["cmd5_ocr"] and observations["host_init"]
                    and observations["rpc"] and observations["p4_resets"] == 0)
    observations["status"] = "PASS" if exit_code == 0 and observations["tab5_wiring"] and expected else "FAIL"
    return observations


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("firmware_directory", type=Path)
    parser.add_argument("sidecar_zip", type=Path)
    parser.add_argument("output_directory", type=Path)
    args = parser.parse_args()
    binary = Path(os.environ["ESP32SIM_P4"]).resolve(strict=True)
    roms = Path(os.environ["ESP32SIM_ROM_DIR"]).resolve(strict=True)
    rom, c6_rom = (roms / "esp32p4_rev300_rom.elf", roms / "esp32c6_rev0_rom.elf")
    sidecar_sha = sha256(args.sidecar_zip)
    if sidecar_sha != SIDECAR_SHA256:
        parser.error("expected the pinned Tab5 ESP-Hosted 2.0.13 C6 ZIP")
    output = args.output_directory.resolve()
    output.mkdir()
    sidecar = {"rom": c6_rom}
    with ZipFile(args.sidecar_zip) as archive:
        for name, member in SEGMENTS.items():
            segment = output / f"{name}.bin"
            segment.write_bytes(archive.read(member))
            sidecar[name] = segment
    coproc = "c6:" + ",".join(f"{key}={path}" for key, path in sidecar.items())

    cases = {
        variant: run_case(binary, rom, coproc, args.firmware_directory / f"{variant}.bin", output)
        for variant in ("baseline", "corrected")
    }
    summary = {
        "runtime_sha256": sha256(binary),
        "p4_rom_sha256": sha256(rom),
        "c6_rom_sha256": sha256(c6_rom),
        "c6_sidecar_sha256": sidecar_sha,
        "cases": cases,
    }
    data = json.dumps(summary, indent=2) + "\n"
    (output / "report.json").write_text(data)
    print(data, end="")
    return int(any(row["status"] != "PASS" for row in cases.values()))


if __name__ == "__main__":
    raise SystemExit(main())
