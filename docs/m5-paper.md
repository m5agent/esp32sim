# M5Stack S3 e-paper boards

| CLI board | Panel | Frame in glass coordinates | Flash / RAM |
| --- | --- | --- | --- |
| `m5stack-paperdiy` | ET047TC1 parallel | 540 × 960 | 16 MiB flash, 8 MiB OPI PSRAM |
| `m5stack-papers3` | ET047TC1 parallel | 540 × 960 | 16 MiB flash, 8 MiB OPI PSRAM |
| `m5stack-papermono` | SSD1677 SPI | 480 × 800 | 16 MiB flash, 8 MiB OPI PSRAM |
| `m5stack-papercolor` | ED2208 SPI | 400 × 600 | 16 MiB flash, 8 MiB OPI PSRAM |

Use a compatible merged flash image and the ESP32-S3 mask ROM.

```sh
esp32sim --board m5stack-paperdiy --boot rom --flash-image sketch.merged.bin \
  --console both --max-seconds 12 --tft-png frame.png --no-dump
```

The parallel boards sample LCD_CAM I80 source data at LE. The M5GFX 0.3.0
path uses 248-byte rows, recognizes the quality and text waveforms and
publishes at boost shutdown. PaperS3 also recognizes the 256-byte row
format from the pinned [FastEPD driver](https://github.com/bitbank2/FastEPD/blob/59cd613518d3cd42970792488cf4e220fc063683/src/FastEPD.inl).
Qualification requires several rows separated by LE. In both formats the
first 240 bytes carry source pixels and the rest are padding.

The same ET047TC1 model also accepts the RGB wiring used by EPDiy. LCD_CAM
fetches each DE interval from GDMA trigger 5. The GPIO matrix maps the data
lanes and routes PCLK, DE and HSYNC to XCL, XSTL and XLE. EPDiy uses
LCD_DATA_OUT8–15 for its eight physical data wires. An HSYNC latch
commits the previous source row after a CKV pulse from RMT or GPIO. The
board checks SPV and the panel rail, drops the leading dummy sample in a
241-byte interval, and uses the 540 physical gate rows. EPDiy's additional
active lines provide the clocks and latch after the final image row. The
panel uses the same digital pulse integrator for these scans.

For qualified rows, black and white drive symbols move the optical level
by five steps on a saturated 0–15 scale. Both neutral symbols leave it in
place. The model matches each pixel's most recent eight consecutive
active symbols against the pinned FastEPD four-bit matrix when that
pixel receives a neutral symbol. An idle or rail snapshot can also
read the calibrated shade from a matching active sequence. An unmatched sequence retains its scalar
integral. A later rectangle leaves undriven pixels at their calibrated
levels. Explicit and inferred final LE can occur in the same update,
as in a smooth update. Physical reflectance accuracy is unestablished.

FastEPD explicitly waits 230 µs between source scans. Every completed
discharge is classified the same way whether LE, the next SPV, the
last-row dwell, or rail shutdown finishes that scan. An eligible
discharge commits a candidate frame. The optical plane retains a
recognised erase until the draw completes, and the previous eligible
candidate remains available to publish. The erase matcher checks the
driven region and polarity across each eight-pass block. The known
two- and four-block alternating clears remain recognisable after a
two-bit differential whose fine pass and discharge are both neutral.
A completed erase can stay pending across a rail edge so the resumed
draw can replace it. Idle or rail-off publishes the erased plane if
no draw has followed. Consecutive erases can flash, as on the physical
panel. Uniform four-bit draws with polarity changes
within a block remain eligible. A known five- or six-pass full
draw can publish after 3 ms of virtual quiet. A 250 ms deadline from the
last publication, or initial activity before the first publication,
can publish the latest eligible candidate even while another scan is in
progress. The 100 ms idle and rail-off paths can capture unfinished
drive as a fallback. Frame publication copies the committed pixels and
increments the version when they differ from the visible frame.
Decoder and classifier history continue across publication.

Closely spaced draws can coalesce. Some wire sequences can represent
either a terminal discharge or an erase. An opaque erase can appear
as a frame. A continuous stream without a discharge needs an idle or
rail edge. A qualified scan retains its decoder for 248- and 256-byte
transfers, including width changes in the middle of a scan. Each
transfer contributes its first 240 source bytes.

For the final DMA row of a qualified scan, the model accepts the retained
source data at the next SPV edge, rail shutdown or a 2 ms virtual dwell
when no final LE arrives. This is a compatibility assumption pending a
hardware trace of the source latch and the last optical row. The digital
levels approximate optical behavior. For example, FastEPD's two-bit
`CLEAR_BLACK` suppresses white coarse drives, and its two-bit partial loop
does not apply the caller's row bounds. The model follows the emitted
symbols and rows.

The two SPI controllers retain their last visible frame during BUSY,
including during partial updates. PaperColor uses a 15-second virtual
refresh at the low end of the driver's documented range.

The board exposes SD through its SPI socket for PaperDIY, PaperS3 and
PaperColor, and through the S3 SDMMC host for PaperMono. Use `--sd-rw image.img`
for a private writable copy of a fixture. PaperS3 and PaperMono accept
`touch X Y DOWN` in portrait glass coordinates. PaperDIY and PaperMono
provide the script buttons `a` and `b`. PaperColor also provides `c`.

Additional script inputs:

- `paper-battery MILLIVOLTS CHARGING` on PaperMono and PaperColor.
- `adc 3 VOLTS` on PaperS3, before the 2:1 divider factor applied by the guest.
- `sht40 CELSIUS PERCENT_RH` on PaperColor.
- `imu AX AY AZ GX GY GZ` on PaperMono, with acceleration in g and angular velocity in degrees per second.
- `paper-tag HEX_UID` or `paper-tag none` on PaperMono. The modeled NFC-A reader supports 4- or 7-byte UIDs.
- `--lora-peer IN:OUT` synchronizes two PaperMono processes over loopback TCP. Give the other process the reversed port pair. See [paired radios](cli.md#paired-sx1262-and-cc1101-radios).

The board matrix runners in `tools/run-*-docs.sh` accept a simulator binary,
a directory containing prebuilt `CASE/sketch.merged.bin` images, and a new
output directory. Use `--source COMMIT --rom-dir ROM_DIR` to bind the run to
its source and ROM. Pass `--sd` with a FAT32 fixture for the SD examples, or
`--stock` with a matching UIFlow2 image to exercise stock display, USB CDC and
board input. `tools/check-paper-docs.py OUT` checks the guest and its captured
output. `tools/probe-paper-service.py` exercises the service stream via an
inherited Unix socket.

PaperMono's NFC examples cover reader-side scanning, block reads and NDEF
write/readback. The card-emulation example requires NFC power via IOE1 GPIO4
and an external reader fixture. PaperColor's GPIO48 IR decoder observes the
LEDC carrier and validates completed NEC frames. The board package's built-in
RGB LED alias shares GPIO48, so disable IRremote's send feedback for this
transmitter. The PaperColor SHT40 sketch uses `Wire1` to share the controller
that owns the internal GPIO3 SDA and GPIO2 SCL lines. The original 3.2.5
Arduino build selections are recorded in the individual receipts. The
M5Stack 3.3.10 package provides all four board IDs.

The ESP Online Tester board and I80 implementations at `81bc93c0` served
as comparative references. The pin routes, refresh commands and waveform
sequences here follow the pinned M5GFX board descriptions and drivers.
