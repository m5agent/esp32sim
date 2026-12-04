# Native P4 DMA2D RX2 routing

Baseline: `55786fbf5b1833c54580cf02f4c88f24472889ff` (branch point on
`m5/main`). Original Core P4X commit: `f0c2b85d2dc958ceda3e5a370b20114732a5e37f`.
Candidate: `156438b25bad59e3af4635acc87a16688f17a5a5`.

The original `esp32p4/src/periph.rs::refresh_lines` added a second DMA2D IRQ
scan on rev3 and extended the per-core CLIC route computation on both revisions.
The candidate dispatches to a specialization without RX2 scan, pending state
or route processing until the guest writes the RX2 map register at `0x214`.
The rev3 completion test and Core P4X UserDemo exercise the configured route.

Build both versions with `cargo build --release --bins`. Run serially on an
Apple Silicon 10-CPU Mac. The harness used this invocation for each binary and
alternated which binary ran first in each pair.

```sh
/usr/bin/time -p nice -n 10 "$SIM" --boot rom --rom "$ROM" \
  --flash-mb "$FLASH" --psram-mb "$PSRAM" --bootloader "$BOOT" \
  --ptable "$TABLE" --app "$APP" --console uart0 \
  --max-seconds 4 --timeout 40s --no-dump
```

Rev3 uses ESP-IDF v6.1 SMP hello_world and the rev3 ROM, 16 MiB flash and
32 MiB PSRAM. Rev1 uses the shipped p4-hello SMP segments and the rev0
ROM, 2 MiB flash and zero PSRAM. Board selection is omitted. Each row uses
five pairs of main vs candidate and five pairs of main vs itself interleaved
with those comparisons. Host load averaged 7.52 at start and 6.32 near end.

| Demo | Main median (range), user s | Candidate median (range), user s | Median change | Core 0 + core 1 guest instructions |
| --- | ---: | ---: | ---: | --- |
| P4 rev3 | 2.92 (2.87–3.00) | 2.97 (2.86–3.00) | +1.71% | 1,440,000,000 + 1,428,675,840 |
| P4 rev1 | 2.72 (2.70–2.76) | 2.71 (2.70–2.73) | −0.37% | 1,440,000,000 + 1,437,722,496 |

The largest absolute within-pair main-vs-main differences were 3.69% on
rev3 and 2.25% on rev1. The median signed within-pair candidate deltas were
0.00% and −0.37%, respectively. Console hashes and per-core instruction
counts matched in every run of each demo. See [CPU samples](hello-serial-pairs.json).

| Demo | ROM SHA-256 | Bootloader SHA-256 | Partition table SHA-256 | Application SHA-256 |
| --- | --- | --- | --- | --- |
| rev3 | 90e723f71fe4701adee7e40bfab6971d8ecf5e356f4d5a81e77743248abc3a97 | d0bd2d07fc9eed07be1ef21c6754130eace0da96ebf8b88847b8e2d26eb4510d | 7f00b6c042a89b15b0cac534f82ed988caf29278ff5700b0c511eb1b5bb7c820 | c107bf1abf66dae018a58750b21f5a346c5572e93cf2c8e33c4d93d23f97b947 |
| rev1 | 948f2c7d108d04a9c3a982f9c1c498fb17f2c4a68abc51f87782592034d7ce44 | fc8698c1520e0d6469861e917d84568c94d17721faa93937896ae427e8f91717 | 7f00b6c042a89b15b0cac534f82ed988caf29278ff5700b0c511eb1b5bb7c820 | 9476bccf819114fe30ad55dde4d0917e7f5213df34ec6f159b81c4a84e053f8b |

## Repeat with the original branch as a third arm

Rust stable 1.100.1, same invocations and fixtures. Load averaged 7.70 at
start and 12.36 at finish. Each arm again ran five times; the main-vs-main
pair was interleaved in each round.

| Demo | Main median (range), user s | Original branch median (range), user s | Candidate median (range), user s | Candidate median change |
| --- | ---: | ---: | ---: | ---: |
| rev3 | 2.85 (2.81–3.64) | 3.14 (3.10–3.81) | 2.83 (2.79–3.58) | −0.70% |
| rev1 | 2.69 (2.65–2.72) | 3.02 (2.93–3.28) | 2.68 (2.65–2.91) | −0.37% |

Median absolute main-vs-main paired noise was 0.70% on rev3 and 8.05%
on rev1 in the repeat. The largest individual control-pair deltas were
10.20% and 15.79%. The original-branch median was 10.18% slower on rev3
and 12.27% slower on rev1. The candidate preserved every console SHA-256
and per-core guest instruction count. See [repeat samples](hello-serial-repeat.json).

## S3 Pocket Tank control

Use the native command in `docs/evidence/rv32-blocks/cpu_pairs.py` for
Pocket Tank, with the manifest's pinned ROM and model and the documented
eight guest seconds. Each round alternated the baseline and candidate
and interleaved a main-vs-main pair. A 30-second pilot on main alone took
58.09 user seconds, so the comparison used the existing eight-second
CPU workload.

| Run | Main median (range), user s | Candidate median (range), user s | Median change |
| --- | ---: | ---: | ---: |
| Initial | 10.63 (9.08–12.17) | 11.22 (9.95–12.51) | +5.55% |
| Repeat | 9.16 (9.10–9.20) | 9.01 (8.59–9.19) | −1.64% |

All 40 measurements matched the console hash and core counts
1,115,772,031 + 946,151,715. The initial load exceeded 12 near the
start and was 9.39 near the finish. The repeat began at 8.90 and
finished at 5.97. The largest control-pair differences were 11.64%
initially and 1.98% on the repeat. See [initial S3 samples](pocket-serial-pairs.json)
and [repeat S3 samples](pocket-serial-repeat.json).
