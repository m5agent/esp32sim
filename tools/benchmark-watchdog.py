#!/usr/bin/env python3
"""Compare independently built esp32sim binaries with paired guest workloads."""

import argparse
import hashlib
import itertools
import json
from pathlib import Path
import re
import resource
import statistics
import subprocess


def digest(data):
    return hashlib.sha256(data).hexdigest()


def sample(command, repetitions, marker):
    observations = set()
    timings = []
    for _ in range(repetitions):
        before = resource.getrusage(resource.RUSAGE_CHILDREN).ru_utime
        result = subprocess.run(command, capture_output=True, check=True)
        timings.append(resource.getrusage(resource.RUSAGE_CHILDREN).ru_utime - before)
        stop = re.search(r"stop: [^\n]+? — (.+?) insns", result.stderr.decode())
        if not stop:
            raise ValueError(result.stderr.decode())
        counts = tuple(int(count) for count in re.findall(r"\d+", re.sub(r"core\d+", "", stop[1])))
        if marker not in result.stdout:
            raise ValueError("guest did not reach app_main")
        observations.add((digest(result.stdout), counts))
    if len(observations) != 1:
        raise ValueError("guest output varied within a sample")
    output, insns = observations.pop()
    return statistics.mean(timings), output, insns


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rom-dir", type=Path, required=True)
    parser.add_argument("--firmware-dir", type=Path, required=True)
    parser.add_argument("--variant", action="append", required=True, metavar="LABEL=BIN_DIR")
    parser.add_argument("--rounds", type=int, default=7)
    parser.add_argument("--extra", action="store_true", help="also measure C3 hello and Pocket Tank")
    parser.add_argument("--pocket-tank-model", type=Path)
    parser.add_argument("--only", action="append",
                        choices=("c6-3s", "c6-30s", "s3-3s", "c3-3s", "s3-pocket-tank"),
                        help="measure only the selected workload, repeatable")
    args = parser.parse_args()
    variants = dict(label_dir.split("=", 1) for label_dir in args.variant)
    baseline, *candidates = variants
    if not candidates or args.rounds < 1:
        parser.error("supply a baseline, candidates, and at least one round")
    if args.extra and not args.pocket_tank_model:
        parser.error("--extra requires --pocket-tank-model")
    workloads = [
        ("c6-3s", "c6", 3, 1),
        ("c6-30s", "c6", 30, 1),
        ("s3-3s", "s3", 3, 4),
    ]
    if args.extra:
        workloads.extend([("c3-3s", "c3", 3, 1), ("s3-pocket-tank", "s3", 30, 1)])
    output = {}
    for workload, chip, seconds, repeats in workloads:
        if args.only and workload not in args.only:
            continue
        binary = "esp32sim" if chip == "s3" else f"esp32sim-{chip}"
        paths = {label: Path(directory) / binary for label, directory in variants.items()}
        identities = {label: digest(path.read_bytes()) for label, path in paths.items()}
        if len(set(identities.values())) != len(identities):
            raise ValueError(f"{chip}: variants share a binary SHA-256")
        rev = 3 if chip == "c3" else 0
        rom = args.rom_dir / f"esp32{chip}_rev{rev}_rom.elf"
        flags = ["--boot", "rom", "--rom", str(rom), "--max-seconds", str(seconds), "--no-dump"]
        if workload == "s3-pocket-tank":
            flags += ["--board", "waveshare-amoled18-v2", "--flash-mb", "16", "--psram-mb", "8"]
            flags += ["--flash-at", f"0x290000={args.pocket_tank_model}", "--exit-on", "tok/s"]
            names = ("pocket-tank-bootloader.bin", "pocket-tank-ptable.bin", "pocket-tank.bin")
            marker = b"tok/s"
        else:
            flags += (["--board", "none", "--console", "uart0"] if chip == "s3"
                      else ["--flash-mb", "4"])
            prefix = "" if chip == "s3" else f"{chip}-"
            names = tuple(prefix + name for name in
                          ("hello-bootloader.bin", "hello-ptable.bin", "hello_world.bin"))
            marker = b"Hello world!"
        images = [args.firmware_dir / name for name in names]
        for flag, filename in zip(("--bootloader", "--ptable", "--app"), images):
            flags += [flag, str(filename)]
        if workload == "s3-pocket-tank":
            images.append(args.pocket_tank_model)
        timings = {label: [] for label in variants}
        observations = {}
        orders = itertools.cycle(itertools.permutations(variants))
        for _ in range(args.rounds):
            for label in next(orders):
                timing, serial, insns = sample([str(paths[label]), *flags], repeats, marker)
                timings[label].append(timing)
                previous = observations.setdefault(label, (serial, insns))
                if previous != (serial, insns):
                    raise ValueError(f"{label}: guest output varied across rounds")
        medians = {label: statistics.median(values) for label, values in timings.items()}
        output[workload] = {
            "repetitions_per_sample": repeats,
            "rom_sha256": digest(rom.read_bytes()),
            "firmware_sha256": {path.name: digest(path.read_bytes()) for path in images},
            "binary_sha256": identities,
            "user_cpu_seconds": timings,
            "median_user_cpu_seconds": medians,
            "delta_percent": {label: 100 * (medians[label] / medians[baseline] - 1)
                              for label in candidates},
            "guest_observations": {label: {"serial_sha256": serial, "instructions": insns}
                                   for label, (serial, insns) in observations.items()},
            "equal_guest_output_to_baseline": {
                label: observations[baseline] == observations[label] for label in candidates
            },
        }
    print(json.dumps(output, indent=2))


if __name__ == "__main__":
    main()
