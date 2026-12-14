# Native Device Service control protocol

`--service-fd FD` takes ownership of an inherited Unix stream socket. The
owner sends a four-byte big-endian length followed by a UTF-8 JSON request
of at most 128 KiB. Replies use server-side WebSocket framing without an
HTTP handshake. `hello` continues to report protocol 1. New operations
are additive, and an older runtime responds with `ok:false`.

A request has `t:"service"`, a caller-assigned unsigned 32-bit `id`, an
`op`, and an `args` string with ASCII whitespace-delimited arguments. Text
replies echo `t` and `id`, and carry `ok` plus `value` for the operations
below. The owner must demultiplex replies and unsolicited serial, display,
audio and stats messages. Samples come from the live machine at a scheduler
boundary.

| Operation | Arguments | Result |
| --- | --- | --- |
| `checkpoint` | empty | `cycle`, `clock_hz`, `instructions`, `interrupts`, `exceptions`. Divide cycle by clock_hz for guest seconds. These are execution counters, not wall-clock pacing estimates. |
| `guest-progress` | empty | Schema 1 CPU retirement and reset sample (below). |
| `state-snapshot` | empty | JSON object keyed by absolute device paths. |
| `state-get` | `PATH [PROPERTY]` | The node or one of its properties, with the same shape and names as the snapshot. |
| `state-set` | `/soc/gpio/PIN input_drive true\|false\|null` | Drive a modeled GPIO input or release the host drive. The resolved input is readable under `level`. |
| `state-set` | `/board/imu sample AX AY AZ GX GY GZ` | Place a sample on a board that implements the six-axis input. Acceleration is in g and angular velocity is in degrees per second. |
| `state-set` | `/board/camera auto-increment true\|false` | Advance or freeze the synthetic RGB565 camera pattern. AtomS3R-CAM and M12 also accept `/machine/m5-lcd-cam` for both reads and writes. |
| `state-set` | `/board/sd present true\|false` | Change physical media presence and return card state. |
| `controller-report` | empty | `checkpoint` plus the existing `soc` and `board` diagnostic report strings. CLI checker counters can be sampled before stop. Report strings retain the existing model-specific diagnostic format. |
| `sd-media` | `insert\|eject` | Reinsert or remove the same launch-time card. Identical requests are idempotent. SPI/SDMMC transactions use the new presence state and the card protocol resets on either transition. The media store and its writes survive. |
| `network-fault` | `link\|radio up\|down` | Cut or restore the attached Ethernet data path or virtual Wi-Fi air link and return the resulting `/soc/wifi` state. Radio loss clears virtual association so firmware must recover it. |
| `flash-snapshot` | empty | Atomically replace the configured Flash image and return its byte count and guest cycle. |
| `flash-stop` | empty | Atomically replace the configured Flash image at the final scheduler boundary and exit the emulator. The success receipt is process exit status 0, with no JSON reply. A rejection returns `ok:false` and leaves the guest running. |
| `state-set` | `/board/imu PROPERTY VALUE`, `/board/magnetometer PROPERTY VALUE` | Set a supported scalar sensor input. Other axes retain their current sample. The corresponding guest data registers apply the chip's normal range and encoding. |
| `state-set` | `/board/pmic PROPERTY VALUE`, `/board/ioe1 PROPERTY VALUE`, `/board/ip5306 PROPERTY VALUE` | Set a supported board input. The PMIC and expander read paths use these values for voltage, ADC, charging or pin status. |
| `state-set` | `/board/sht40 temperature-c\|humidity-pct VALUE` | Set one PaperColor environmental input, leaving the other at its current value. |

The read-only `guest-progress` operation samples cumulative CPU retirement
without flushing deferred peripheral ticks. It returns `schema_version: 1`,
`source: "runtime"`, `kind: "retired_instructions"`, and `value` (the sum
of `cores[].retired`, indexed by zero-based `cores[].id`). Only retired CPU
instructions contribute. Idle skipping, trapping instructions, trap entry and
host function hooks do not contribute. The `waiti` or `wfi` instruction
itself retires once. The counts survive core and chip reset.

`virtual_time_ns` is the scheduler time in nanoseconds. It can advance
while all CPU cores are idle. `reset_count` counts completed chip reboots
after launch and `last_reset_reason` holds the SoC's numeric cause from the
last reboot, or null initially. CPU execution alone does not establish
application readiness.

Paths describe device roles, with `/soc` for controller state and
`/board` for board-wired devices. Model-specific detail can use a child
path. For example `/board/panel` provides frame count, version and rotation,
while `/board/panel/controller` can expose a display controller's BUSY
deadline or pixel counters. GPIO nodes use decimal pin numbers.
`/board/leds` and `/board/leds/NAME` expose RGB output and update count.
Where implemented, `/board/pmic`, `/board/rtc`, `/board/imu` and
`/board/touch` describe current device state. Raw register arrays start at
address zero and reflect stored register bytes. Host reads do not perform
I2C reads or clear IRQ flags. The AtomS3U snapshot adds `/soc/rmt/0` counters for real channel 0 TX
symbols, completions and errors. Board-specific nodes expose the wired
camera identity, e-paper scan counters, and peripheral state for Device
Service compatibility. Unsupported nodes, properties and writes
return `ok:false`.

`/board/sd` describes prepared media with `present`, `blocks`,
`commands`, `blocks_read` and `blocks_written`. Prepare the image through
`--sd` or `--sd-rw`. Add `--sd-ejected` to prepare the image and begin with an
empty slot before the first guest instruction. The socket does not accept
new filenames. SPI slots also report `accepted_cmd17`, `accepted_cmd18`,
`completed_blocks` and `reset_generation`. A read command is accepted once
its first data block is available. A response block counts only after the
guest clocks its last CRC byte, so raising CS during the response never
counts as delivery. Machine reset and each media-presence change increment
the generation and clear the three observation counters. Guest CMD0
reinitializes the card protocol within the current observation generation.

PaperDIY
drives active-low GPIO48, CoreS3 and StackChan drive the AW9523 socket switch,
and PaperColor routes powered card detect through the PMIC. Native SDMMC
and SPI presentations of a Tab5 card share the same media; the ESP-Hosted
SDIO function has its own independent lifecycle.

For Flash export supply `--service-flash-out PATH` at launch. Use a path
inside the lease directory, distinct from the firmware input and owned by
that lease. The emulator stages bytes in the same directory and atomically
renames the complete image. The control socket carries only the receipt.
Serialize snapshot requests per lease when collecting each file. For final
export send `flash-stop` and keep the socket open until the process exits.
Force-kill or closing the socket is an abrupt termination and has no final
export guarantee. The caller handles retention, hashing and deletion of
each image.

Configure networking when spawning the runtime. Omit both radio options
for an offline lease. Use `--wifi SPEC --net nat` for STA with host TCP/UDP
egress, or `--wifi SPEC --net restricted` to keep guest packets inside the
virtual AP, DHCP, DNS and SNTP model with no host NAT or port forwarding.
`--net none` is the existing spelling of the same isolation.
`--net diagnostic` adds virtual AP/network tracing with the same isolation.
`--net allowlist` with `--net-allow` (and, for a measured Flash grant,
`--net-flash-region`) admits only the launcher-resolved names, addresses and
ports the grants name. It reports `allowlisted` from `/soc/wifi` and sends
`{"t":"cloud-egress","active":true|false}` on the same text channel as serial
output whenever the Flash grant changes, so the owner demultiplexes it beside
serial, display, audio and stats messages. `false` is final for the lease and
the runtime has already reset the admitted TCP flows; `true` means every
measured region still matches.
For a `NAME,IP,tcp,PORT,tls-sni` grant, the guest must first receive the
pinned A answer for NAME. The runtime inspects the first TLS ClientHello
within five seconds and one TCP receive window before opening the host
socket. The sampled `tcp-egress` decision reports `allowlisted_sni` and
`"sni":"matched"` on admission, or an `sni_*` denial reason. The runtime
caps SNI-scoped flows at six of the eight allowlist slots and reports
`sni_capacity` when it refuses a TLS SYN for capacity.
It forwards the original stream after admission. It cannot inspect the
encrypted HTTP authority or establish isolation between tenants of a server.
Use `--wifi-sta SPEC` for the guest SoftAP and its virtual station. The
control socket cannot change an isolated session into a NAT session.
`/soc/wifi` reports the mode, fault state, frame counters and available
virtual network counters. The Tab5 ESP-Hosted coprocessor can use the CLI
network modes. Its live fault controls and Wi-Fi state are currently
unavailable through the P4 control socket.

## E-paper readiness

PaperColor publishes a new six-color frame when its ED2208 BUSY interval
ends. The 15-second guest interval is at the lower end of the 15–30 seconds
documented for the display. When replaying an input on PaperMono, wait for
the app's first complete frame. A composed UIFlow2 test can still be inside
its synchronous startup drawing calls when the initial frames are visible.
PaperMono's touch node exposes the active-low INT state and report-read
count. Check the pixel after the redraw completes as well as the touch
report count.

- [PaperColor specifications](https://docs.m5stack.com/en/core/PaperColor)
- [PaperMono specifications](https://docs.m5stack.com/en/core/PaperMono)

## Classic and camera compatibility fixtures

On AtomS3R-CAM and M12, `/board/camera` exposes `auto-increment`,
`frame-seed`, `powered` and the source `frames` count. Without an uploaded
image the RGB565 source starts at a static seed of zero. Enabling
auto-increment selects the advancing pattern even when a raw picture is
loaded. Disabling it returns to that picture or holds the current seed.
The raw synthetic source preserves the guest-selected output dimensions.
Encoded JPEG input continues to use the sensor's existing JPEG path.
The guest must drive GPIO18 low before probing SCCB, as on the board.
[M5Stack camera power and wiring](https://docs.m5stack.com/en/core/AtomS3R-CAM)

Use `--grove tmp105` to provide the classic QEMU test fixture at address
`0x48` for a single launch. Atom Echo routes it through SDA26/SCL32 and
Basic v2.7 through SDA21/SCL22. Either ESP32 controller may select that
pin pair. Basic's IP5306 remains on the shared bus at `0x75`. The TMP105
models the temperature, configuration and two threshold registers with
a fixed zero-degree test input. The option is for compatibility runs,
and the standard board remains available with an empty Grove port.
[TI TMP105 register reference](https://www.ti.com/lit/ds/symlink/tmp105.pdf)

Basic's IP5306 preserves reserved bits in the SYS_CTL0 and CHG_DIG_CTL0
registers. After the stock UIFlow2 initialization, these read `0xb9`
and `0x01`. Its disconnected-cell fixture shows `READ0=0x00` and
`READ4=0xff`. Classic QEMU returns `READ0=0x08` in that setup because
it treats the charger as active even with its battery-absent sentinel.
The IP5306 defines bit 3 as charge in progress.
[Injoinic register manual](https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/datasheet/core/IIC_IP5306_REG_V1.4_cn.pdf)

## CoreS3 Dual Kmeter example fixture

Create a CoreS3 with board name `m5stack-cores3+dual-kmeter` to attach the
example's temperature device at address `0x11` on the MBUS GPIO12/GPIO11 pair.
The default CoreS3 keeps that address open. The fixture models the
example's data-ready and signed thermocouple temperature registers. Use
`state-set /board/dual-kmeter temperature-centi-c VALUE` to set a sample.
The browser WebSocket transport accepts
`{"t":"dual-kmeter-temperature","centi_c":-1234}` and acknowledges with a
matching message type and an `ok` boolean. Sample limits are -20,000 to
135,000 centi-Celsius. Read bursts latch the sample on the I2C read address
phase. Native state receipts include addressed transactions and bytes read.

## CoreS3 Ultrasonic-I2C and Relay example fixtures

Create a CoreS3 with `m5stack-cores3+ultrasonic-i2c` to attach the Unit at
address 0x57 through the Port A GPIO2/GPIO1 pair. A write of 0x01 starts a
50 ms conversion, followed by a three-byte big-endian reading in thousandths
of a millimetre. Each fixture starts at 1000 mm. The browser accepts
`{"t":"ultrasonic-distance","millimeters":321}` and returns an `ok` boolean.
Distances range from 20 to 4500 mm.

The `m5stack-cores3+relay` fixture reads the guest's driven Port B GPIO9.
The browser message `{"t":"unit-example-state","unit":"relay"}` returns
the output level and transition count under `value`. With `unit` set to
`ultrasonic-i2c`, the receipt includes the configured distance and I²C
transaction and byte counters. The same observations are available under
`/board/relay` or `/board/ultrasonic-i2c` in native service snapshots.

## CoreS3 Modbus RTU peers

`m5stack-cores3+modbus-rtu-master` attaches a slave to UART2 TX GPIO17 and
RX GPIO18 at 115200 baud. Address 1 exposes coils and registers 1000–1004,
with the values used by the stock UIFlow2 examples. Reads and writes use
the guest's routed UART frames and the Modbus RTU CRC.

`m5stack-cores3+modbus-rtu-slave` attaches a master to UART2 TX GPIO2 and
RX GPIO1. The browser message `{"t":"rtu-peer","action":"read-holding"}`
queues a read of 1000–1004. The `write-single` action writes 4660 to register
1000. A request waits for a matching response or a two-second virtual timeout.
The `attach` and `detach` actions connect or disconnect the current peer.
The `{"t":"unit-example-state","unit":"modbus-rtu"}` message returns frame
counters and the last CRC-validated frame under `value`.

## CoreS3 USB HID examples

The `m5stack-cores3+cardkb` profile puts the original CardKB I²C key FIFO
at address 0x5f on Port A SDA GPIO2 and SCL GPIO1. Browser text message
`{"t":"cardkb-key","key":"a"}` queues one printable ASCII key. The
`{"t":"unit-example-state","unit":"cardkb"}` receipt exposes the queue
depth and the number of keys consumed through I²C.

After running the stock USB Keyboard or USB Mouse example, send Worker
`{"op":"usb-hid-host","action":"attach"}` to power and enumerate a local
USB host through the SoC's modeled device controller. `poll` reads the
HID interrupt IN endpoint and returns its report in `reportHex`. An idle
poll has an empty report. `detach` turns off VBUS and releases the host.
Each operation is limited to the current emulated CoreS3.

## CoreS3 restricted TCP server peer

In the browser TCP Server preset, the Worker receives `review-server`
before boot to configure a local virtual Wi-Fi network and restrict the NAT
to the modeled example peer. After the original server is running,
`{"op":"review-server-send","payload":"M5-IN-A"}` opens or reuses the
modeled TCP stream and queues 1–64 printable ASCII bytes. The guest
listener receives the data through its real socket. A second send is
accepted after the original echoes the preceding message.
`review-server-state` reports the echo count, last payload, pending state
and restricted-network rejection count.


## Cardputer-ADV browser radio peers

The `m5stack-cardputer-adv+cc1101`, `m5stack-cardputer-adv+lora1262` and
`m5stack-cardputer-adv+lora868` board profiles attach the corresponding
device to the normal EXT bus pins. In a browser pair the host reads
`{"t":"cap-radio-state"}`. The response's `value` reports the radio reset
epoch, receiver readiness, completed TX sequence and last transmitted
`frameHex`.

`{"t":"cap-radio-frame","frameHex":"..."}` submits a packet to the
current receiver. The byte envelope contains one modem kind, ten bytes of
channel configuration and up to 255 bytes of completed guest TX data.
The radio acknowledges only when the packet matches the modeled channel
and the chip accepts it into its RX path. The transport reproduces the
modeled packet path through the two guests.

### CoreS3 QRCode Module

The optional `m5stack-cores3+fingerprint2` profile attaches the Unit's
115200 baud UART to CoreS3 Port A (guest TX GPIO2, RX GPIO1).
`{"t":"fingerprint2-input","action":"sample-a"}`, `sample-b` and
`release` present or remove synthetic samples.
`unit-example-state` with `unit:"fingerprint2"` reports feature, slot,
template and image transfer state. The model delivers UART bytes at the
configured baud rate. The source uses synthetic samples and raster data.

The optional `m5stack-cores3+mini-scales` profile adds the U177 Unit at
Port A I²C address `0x26`. `{"t":"mini-scales-adc","adc":102000}` changes
the 24-bit ADC sample. The actual guest driver reads its raw sample and
weight registers and writes the four-byte calibration gain through the
controller. `unit-example-state` with `unit:"mini-scales"` returns the
current ADC value, weight in milligrams, gain in thousandths of an ADC
count per gram, average setting and bytes read. The ADC and register
model uses synthetic measurements.

The optional `m5stack-cores3+qrcode-module` profile attaches the Module's
PI4IOE5V6408 at M-Bus I²C address `0x43`. P0 controls scanner power and P4
provides the active-low trigger. The M14 serial endpoint uses the guest's
GPIO17 TX and GPIO18 RX at 115200 baud, on UART1 or UART2.

The browser message `{"t":"qrcode-module-result","payload":"M5-QR"}` presents
one decoded result through the scanner UART. The acknowledgement reports
whether the powered and configured scanner accepted it. Payloads are 1–64
printable ASCII bytes. Continuous mode requires the guest start command.
Pulse mode requires the expander trigger, which one accepted result consumes.
Each presentation supplies the deterministic stimulus for the auto and motion
examples. `unit-example-state` with `unit:"qrcode-module"` reports the active
mode, trigger states and UART transfer counts. Optical decoding is outside this
fixture.

### CoreS3 FACES III

Use the optional `m5stack-cores3+faces-calculator`,
`m5stack-cores3+faces-keyboard` or `m5stack-cores3+faces-gamepad` profile for
the corresponding M-Bus accessory. All three peripherals use I²C address
`0x08`. The keyboard and gamepad signal pending input through GPIO10.

Send `{"t":"faces-input","action":"key","value":"9"}` for one printable
ASCII character in the calculator or keyboard profile. For the gamepad, send
`{"t":"faces-input","action":"button","value":"up","state":"down"}` and
then use `"state":"up"` to release it. The model delivers active-low
gamepad bits through the I²C controller and keeps GPIO10 low while events are
queued. The response is `{"t":"faces-input","ok":true}` on acceptance, or
`ok:false` for invalid or duplicate input or a full queue.

Request `unit-example-state` with `unit:"faces-module"` to inspect the
variant ID, interrupt level, queue depth, register writes and consumed events.
The model covers the original calculator, normal keyboard and gamepad
examples. Keyboard Direct-mode packets, LED effects and auxiliary identity
fields are outside these profiles' current coverage.

### CoreS3 ENV examples

The optional `m5stack-cores3+env-iii` and `m5stack-cores3+env-pro` profiles
attach the sensors on Port A (GPIO2 SDA, GPIO1 SCL). The chart uses
SHT30 and QMP6988.
The ENV Pro uses BME688 at 0x77 and supplies an inverted fixture ADC sample
for the guest's normal temperature, humidity and barometric compensation.
Pressure is fixed. The gas heater and IAQ path are outside the fixture.

Send `{"t":"env-sample","temperature":3150,"humidity":7000}` with temperature
in hundredths of a degree Celsius and humidity in hundredths of percent RH.
Valid inputs are 0–6000 and 0–10000 respectively. The acknowledgement
reports whether the sample was accepted. Use `unit-example-state` with
`unit:"env"` to inspect the profile and the real I²C read-byte counter.

### CoreS3 restricted browser network fixtures

The Worker accepts `wifi-station` with a `StaConfig` string before boot.
This attaches the same local virtual station as the CLI's `--wifi-sta`.
Query `wifi-station-state` for the association state. Values 0, 1 and 2
mean absent, joining and joined.

For the original CoreS3 TCP client, `review-tcp` starts an isolated
`M5ExampleNet` access point with DHCP and a memory-only transport for
the example's socket on port 8001. The relay checks the exact
demonstration destination before accepting a flow. A decimal counter
receives its value prefixed by `fixture:`. Other TCP destinations are
refused and DNS and UDP have no external transport. Query
`review-tcp-state` for the connection, exchange and refusal counters.

### CoreS3 ByteSwitch, Step16 and NCIR2

The `m5stack-cores3+byteswitch`, `m5stack-cores3+step16` and
`m5stack-cores3+ncir2` profiles attach one Port A I²C device (SDA2, SCL1)
at `0x46`, `0x48` or `0x5a`, respectively.
`{"t":"unit-example-value","unit":"byteswitch","value":"245"}` updates the
eight input bits (0 is closed in the driver). For `unit:"step16"`, valid
values are detents 0 through 15. For `unit:"ncir2"`, the value is a signed
object temperature in hundredths of a degree Celsius, from −4000 to 32767.
The profile rejects other unit names and out-of-range values. Poll `unit-example-state` with the same unit name to
read I²C counters and the guest's LED and RGB register writes. Each session
owns its state. The attachment models the examples' register paths at the
default addresses.

### CoreS3 Audio Module

The optional `m5stack-cores3+audio-module` profile attaches ES8388 at
M-Bus I²C address `0x10` and its expander at `0x33`. The original examples
program a duplex I²S0 connection with BCK7, WS6, MCLK0, DOUT13 and DIN14.
The model uses the codec power, microphone enable and mute register states
to gate PCM from and to the existing I²S controller. Use
`unit-example-state` with `unit:"audio-module"` to inspect these gates.
The controls exercise the digital route and codec registers.

### CoreS3 DoF and BMM350 Unit fixtures

The `m5stack-cores3+dof6`, `+dof9`, `+dof10` and `+bmm350` profiles attach
only their documented chips on Port A. BMI270 uses `0x68`, BMM350 `0x14`
and SPL06-001 `0x76`. `dof-sample` accepts `sample:"a"` or `sample:"b"`
to set the simulated sensor input. The original guest firmware reads the
registers and applies its own compensation and orientation calculation.
`unit-example-state` with `unit:"dof"` returns the selected sample and
per-chip I²C read counts.

### CoreS3 M-Bus radio Module fixtures

`m5stack-cores3+cc1101` and `m5stack-cores3+lora868-v12` share the existing
session-local radio peer frame format. CoreS3 uses M-Bus SPI pins SCLK36,
MOSI37 and MISO35. CC1101 uses CS5, GDO0 on GPIO7 and GDO2 on GPIO10.
LoRa868 V1.2 uses CS1, reset on GPIO5, BUSY on GPIO2 and DIO1 on GPIO10.
`m5stack-cores3+lora1262` attaches M5IOE1 at `0x74` on M-Bus I²C and
wires its G2, G3 and G5 outputs to SX1262 reset, RF switch and power.
SX1262 uses CS0, BUSY on GPIO2 and DIO1 on GPIO14.
The peer checks the channel and receiver state before accepting a frame.

### CoreS3 USB Module

`m5stack-cores3+usb-module-gpio` and `m5stack-cores3+usb-module-mouse` attach a
MAX3421E to M-Bus SPI with GPIO1 chip select and GPIO10 interrupt. The base
CoreS3 profile has no module. The virtual mouse starts disconnected.

Browser message `{"t":"usb-module-input","action":"gpio","value":21}` sets
the module's eight GPIO input bits (0–255) in the GPIO profile. The mouse
profile accepts `attach`, `detach`, and `mouse` with `value:"left"` or
`"right"`. A mouse click supplies movement and a press/release pair through
the guest's USB interrupt endpoint after enumeration. The command returns
`ok:false` for unsupported inputs or a busy or unconfigured endpoint.

Query `unit-example-state` using the profile name after `+` to observe
connection, configuration, GPIO input/output bitmaps, SPI bytes, USB
transfers and consumed HID reports. State belongs to the selected session.

### CoreS3 PWM Units

The `m5stack-cores3+servo180` profile observes the
routed LEDC signal on Port B GPIO9. The `m5stack-cores3+servo360` profile
observes Port A GPIO2. Read `unit-example-state` with the matching
`unit` to obtain the current frequency, pulse high time and completed
burst duration from the guest-controlled register state. The model
observes the digital output configuration and burst timing.

### CoreS3 Port B GPIO and ADC Units

`m5stack-cores3+key-unit` takes `{"t":"port-b-key","action":"press"}` or
`"release"` and drives GPIO8 active low. A separate `m5stack-cores3+fader-unit`
accepts `{"t":"port-b-adc","raw":2048}` with a raw 12-bit ADC sample on GPIO8.
Both decode their routed GPIO9 SK6812 stream. `m5stack-cores3+flashlight-unit`
captures the GPIO9 high intervals emitted by the original flash program.
The input commands reject unsupported profiles.

`unit-example-state` reports observed key/LED, ADC conversion, or flash
duration state according to the selected Unit. LED colors and timed
GPIO states represent inputs and outputs of the digital model.

### CoreS3 monochrome display Units

`m5stack-cores3+glass`, `+glass2`, `+mini-oled`, and `+oled` attach a
single display on Port A (SDA2 and SCL1). The original GLASS uses address
`0x3d` and the distinct STM32 picture-buffer, blit and show commands.
GLASS2 and MiniOLED use SSD1306-compatible page/window addressing at
`0x3c`; OLED uses SH1107 at `0x3c`. The simulated read phase supports the
one-byte presence check in the bundled M5GFX driver.

Query `unit-example-state` with the Unit name to read the dimensions,
I²C counters, and controller frame. Each byte of `frame` stores eight
consecutive pixels in a row with the leftmost pixel in bit 0.

### CoreS3 Watering, Grove2Grove and Catch Units

The Watering and Grove2Grove profiles use the existing `port-b-adc`
request for a raw reading on GPIO8. Their `unit-example-state` replies
report the last ADC conversion and the guest-driven GPIO9 output. Use
`watering-unit` or `grove2grove-unit` for the state name.

The `catch-unit` profile reports the LEDC waveform routed to GPIO9 using
the same frequency and pulse-width fields as the Servo Units. These
fixtures observe data through ADC, GPIO and LEDC. They carry no pump,
current draw or clamp mechanics model.

### CoreS3 Thermal Unit

`m5stack-cores3+thermal-unit` exposes an MLX90640 at I²C address `0x33`
on Port A. The guest reads synthetic EEPROM calibration and alternating
RAM subpages through the bus. Register `0x800d` sets the refresh rate and
the guest clears the ready bit of `0x8000` after each subpage.

`{"t":"thermal-scene","scene":"left"}` or `"right"` selects a generated
heat pattern at the next pair boundary. `unit-example-state` with
`unit:"thermal-unit"` reports the active scene, subpage count, refresh
register and RAM/EEPROM transfer counts. The fixture supplies raw words
for the guest's existing temperature algorithm.

### CoreS3 built-in sensor examples

`cores3-sensor-sample` selects sample `a` or `b` for `sensor:"imu"` or
`sensor:"als"` on CoreS3. The existing BMI270 and LTR553 bus models
provide register values to the firmware. These controller inputs
exercise the example displays without a physical sensor.

### CoreS3 NFC Unit

The `m5stack-cores3+nfc-unit` fixture attaches the ST25R3916 to Port A
address `0x50` and starts with the virtual tag absent. Use
`unit-example-value` with `unit:"nfc-unit"` and value `"1"` or `"0"` to
present or remove the same synthetic Classic tag for the session. Repeating the same state
keeps the current modeled tag memory. `unit-example-state` with
`unit:"nfc-unit"` reports tag presence and the number of guest selections.

### CoreS3 UART Unit examples

The profiles `m5stack-cores3+laser-tx`, `m5stack-cores3+midi-unit`,
`m5stack-cores3+synth-unit`, and `m5stack-cores3+asr-unit` expose separate
session fixtures. The first three observe guest UART1 bytes on the
configured output pin and baud. MIDI uses GPIO17 at 31,250 baud. Synth
uses GPIO2 at 31,250 baud. Laser TX uses GPIO2 at 9,600 baud.

Only the ASR profile accepts a `uart-example-sample` message with a sample
field of `hello` or `up`. The fixture emits the documented five-byte ASR
frame on GPIO1 at 115,200 baud. The guest's configured UART receives
those bytes through its normal RX FIFO. An in-flight frame rejects a
second sample.

Query `unit-example-state` with the matching fixture name to read the
number of transmitted and received bytes and the last 64 guest TX
bytes. The fixtures model the digital UART data plane. Optical output,
speech recognition, instrument synthesis and acoustics remain outside
these profiles.

### CoreS3 Finger Unit

`m5stack-cores3+finger-unit` attaches the FPC1020A fixture to Port C.
It handles the version, user count, add mode, enrollment, match and clear
commands through UART1 (TX GPIO17, RX GPIO18, 19200 baud). `finger-input`
accepts `sample-a`, `sample-b` and `release`. The samples are synthetic.
`unit-example-state` with `unit:"finger-unit"` reports command, enrolled
user, match and miss counts. Enrollment is discarded with the session.

### CoreS3 16340 Battery, PPS and RS232 fixtures

The 16340 Battery module exposes the INA226 register interface at I²C
address 0x45 with its 20 mΩ shunt. PPS exposes its digital setup and
readback registers at 0x35. On either profile, `instrument-sample`
with `sample:"a"` or `"b"` selects the virtual source or load scenario.
Use `unit-example-state` with `module-16340` or `pps-module` to read
the corresponding controller counts and digital outputs.

On `m5stack-cores3+rs232-module`, `rs232-line` with 1–64 printable ASCII
characters in `line` schedules that line plus CRLF on GPIO10 at 115200 baud.
`unit-example-state` for `rs232-module` returns the delivered byte count.
These fixtures cover the digital interfaces.

### CoreS3 SIMCom NB-IoT documentation fixtures

`m5stack-cores3+sim7020` and `m5stack-cores3+sim7028` attach the
selected digital modem on RX18/TX17 at 115200 baud. The original examples
issue AT commands through UART1 for the Unit or UART2 for the Module. The
model resolves the documented HTTP and MQTT destinations to local test
addresses and serves `POST /post` and MQTT 3.1.1 QoS 0 on `testtopic/a` in
memory. It refuses other destinations. The model has no host network transport.

Send `nbiot-mqtt-message` with a 1–64-character printable ASCII `message` after the original
guest subscribes. The next receive polls deliver the MQTT publication over
the same AT socket. `unit-example-state` with `unit:"sim7020"` or
`unit:"sim7028"` reports the current session's UART, HTTP and MQTT counters.

### CoreS3 BLDC Driver and HBridge Units

`m5stack-cores3+bldc-driver` and `m5stack-cores3+hbridge` each attach one
Unit to Port A (SDA2 and SCL1). The BLDC Driver uses `0x65`; its example
writes the loop mode, signed 16-bit open-loop PWM and signed 32-bit target
RPM. The HBridge uses `0x20`; its example writes PWM frequency, 8-bit duty
and direction. Multi-byte registers use little-endian order.

`unit-example-state` with `unit:"bldc-driver"` or `unit:"hbridge"`
reports the guest's last register values and bus byte counts. The values
are digital commands to the modeled Unit.

### CoreS3 M-Bus drive modules

`m5stack-cores3+dc-motor-module` exposes the DC Motor module's signed
command and encoder registers at address 0x56 on CoreS3 M-Bus I²C1. The
fixture `{"t":"drive-module-sample","step":-125}` sets the signed encoder
increment per complete channel 1 command. It does not derive mechanical
speed from PWM.

`m5stack-cores3+fan-module` exposes the Fan module control and tachometer
registers on the same bus at 0x18. The fixture
`{"t":"drive-module-sample","rpm":2340,"frequency":78}` provides the two
independent 16-bit feedback readings. They read zero while the guest has
disabled the fan. `unit-example-state` reports the actual register reads and
writes, output settings and fixture feedback.

### CoreS3 PDM Unit

`m5stack-cores3+pdm-unit` selects the PDM microphone on I²S0. The Unit
uses GPIO1 for clock and GPIO2 for data on Port A. Browser PCM16 WAV
input (binary type 6) queues samples for that receiver. The guest has
to configure the PDM-to-PCM path and GDMA before samples enter its
recording buffer. The speaker remains on the board's I²S1 path. The
fixture supplies digital samples at the decimator output.

### CoreS3 ECG Module

The `m5stack-cores3+ecg-module` profile attaches a UART1 fixture at 115,200 baud. The guest's TX is GPIO1 and its RX is GPIO7. Send `{"t":"uart-example-sample","sample":"sample-a"}` or `sample-b` to deliver eight synthetic frames in the format consumed by the official ECG driver. Each frame includes a 16-bit sample and a configured rate of 72 or 105. The command is rejected for an unconnected fixture or while a burst is pending. The `ecg-module` state reports UART traffic. These synthetic samples exercise the protocol and guest display.

### CoreS3 LoRa868 SX1276 Module

`m5stack-cores3+lora868-sx1276` attaches the LoRa-mode SX1276 SPI and
DIO0 fixture. M-Bus uses GPIO36 SCK, GPIO37 MOSI, GPIO35 MISO, GPIO0
NSS, GPIO5 reset and GPIO10 DIO0. `cap-radio-frame` accepts protocol
kind `03` with a matching modem configuration only while receive is
armed. The fixture fills the actual FIFO, raises DIO0 and clears the
IRQ through register writes. This is a virtual packet link.

### CoreS3 LCD Unit

Use the `m5stack-cores3+lcd-unit` board profile to attach the 135×240 color LCD Unit on Port A at I²C address `0x3e` (SDA GPIO2, SCL GPIO1). The model receives the identification, buffer, window, and drawing commands emitted by M5GFX. It supports RGB and alpha pixel streams and run-length encoded pixels. Set `unit` to `lcd-unit` in `unit-example-state` to read byte counts and the portrait-order hexadecimal `frame-rgb565le` snapshot.

The controller model uses the published firmware protocol. Its drawing path does not model the firmware updater, flash-backed address changes, or physical brightness. [M5Stack LCD Unit firmware](https://github.com/m5stack/M5Unit-LCD-Internal-FW/blob/8c123afa3e9cc7dec0cc1d56c3ce469ba750a9d7/src/command_processor.cpp)

### CoreS3 RF433T Unit

The `m5stack-cores3+rf433t-unit` profile attaches a protocol observer to Port B GPIO9. It decodes the sync, header, length, payload and tail from the ESP32-S3 RMT transfer used by the stock UIFlow2 RF433T driver. Read `unit-example-state` with `unit:"rf433t-unit"` to inspect the number of accepted frames and the last payload. This fixture observes the controller output in the current session.

### CoreS3 MQTT and MQTTPoE Units

`m5stack-cores3+mqtt-unit` and `m5stack-cores3+mqttpoe-unit` serve the
original examples' AT protocol over UART1 at 9600 baud, RX18 and TX17.
Each Unit accepts the documented MQTT server and the `SubTopic` subscription
in its own session. The fixture has no host network connection.

`mqtt-unit-message` publishes a 1–64-character printable ASCII `message`
without double quotes after the guest subscribes. The Unit serializes each
publication as a `+MQRECV` line. `unit-example-state` returns the command,
delivered byte and publication counters for `mqtt-unit` or `mqttpoe-unit`.

### CoreS3 Weight Unit

`m5stack-cores3+weight-unit` attaches an HX711 to Port B with GPIO9 clock
and GPIO8 data. The guest clocks the signed 24-bit sample most-significant
bit first. Data goes high after the transfer and returns low at the next
conversion deadline.

`{"t":"weight-unit-sample","raw":250}` supplies a signed 24-bit sample for
the next transfer. A transfer retains a single word when the sample is
updated mid-read. Other profiles and values outside the signed 24-bit
range reject the command. `unit-example-state` with `unit:"weight-unit"`
reports the setpoint, last transferred word, conversion count and data
level. The signed sample represents ADC counts.

### CoreS3 Zigbee send examples

`m5stack-cores3+zigbee-unit` uses UART1 and `m5stack-cores3+zigbee-module`
uses UART2. Both original examples use RX18, TX17 and 38,400 baud.
Each session has a DRF1609H command endpoint that responds to checksummed
identification, parameter read/write and restart requests. After the guest
has configured and restarted its adapter, the endpoint records writes to
the documented local peer at `0x0066` and broadcast address `0xffff`.
`unit-example-state` with the corresponding Unit or Module name reports
actual sent payloads and counters. The fixture covers the adapter's UART
exchange and local transmit observation.


### CoreS3 UHF-RFID Unit

The `m5stack-cores3+uhf-rfid-unit` profile attaches a JRD4035 fixture
on UART2 (TX GPIO17, RX GPIO18, 115200 baud). The fixture implements
single inventory, the 96-bit Select mask and Reserved-bank read/write
through the serialized JRD4035 frames. It holds one synthetic tag
and discards that tag's memory when the session ends.

`unit-example-state` with `unit:"uhf-rfid-unit"` reports inventory,
read and write counts, Select bank, last error, and the eight
Reserved-bank bytes. The fixture covers the reader's digital commands.

### Restricted LabelPlus HTTP peer

The browser worker admits one private IPv4 address from the verified example
source on port 8000 using the `label-plus` restricted TCP mode. It parses `GET /data` from the guest
socket and returns a bounded JSON response before closing the connection.
`review-http-data` sets the next `data` string to 1–32 ASCII letters, digits,
spaces or hyphens. The worker exposes its completed request count and last
reply using `review-tcp-state`. The route stays inside the virtual network.

### CoreS3 LoRa E220-433 Unit

The `m5stack-cores3+e220-433` profile connects a preconfigured fixed-address
Unit to Port C on TX17, RX18 at 9600 baud. The firmware writes a two-byte
target address and channel byte before the payload. A full 200-byte
subpacket or UART idle gap releases data to the peer. The peer bridge uses
the existing `cap-radio-state` and `cap-radio-frame` messages with packet
kind `03`. This example pairs to receiver address `0x9999` on channel zero.
A matching packet delivers only the payload through the guest UART RX.
Each browser session owns its own frame and output state.

### CoreS3 ESP-NOW example fixture

On `m5stack-cores3+espnow-echo`, send `espnow-peer` with
`action:"attach"` or `"detach"` to connect or remove the local echo peer.
The peer receives the authorized guest's vendor action frames through the
Wi-Fi transmit descriptors and returns their data over the simulated receive
ring. It accepts the single-element unencrypted frames used by the example.
The peer derives the destination addressing from each simulated frame and
reports only transmit and echo counts through `espnow-state`.

### CoreS3 LAN Module

The `m5stack-cores3+lan-module` profile attaches W5500 socket 0 in MACRAW
mode to SPI2. GPIO1 selects it, GPIO0 resets it, and GPIO10 carries its
active-low interrupt. The Ethernet frame path uses the per-session virtual
network, including DHCP and ARP. The browser can attach its existing bounded
NAT relay to this wired network by calling `esp32sim_nat_relay` with the
existing flags. The profile has no external socket backend by default.

`unit-example-state lan-module` reports SPI transactions, TX and RX frames,
DHCP ACKs and ARP replies. These counters reflect the emulated SPI controller
and network. They do not describe physical Ethernet timings.

### CoreS3 Display Module

The `m5stack-cores3+display-module` profile adds an I²C1 transmitter at
address 0x39 and a mode-3 SPI2 display controller on GPIO7 chip select.
It tracks the framebuffer written through the SPI controller separately
from the built-in CoreS3 display. The model accepts the timing and frame
drawing commands for the documented 1280×720 example.

`unit-example-state` for `display-module` returns I²C/SPI counts and the
logical frame dimensions. Send `{"t":"display-module-frame"}` to request
a snapshot. Each item in `rgb-runs` contains a run length and a packed
24-bit RGB color, in raster order. The snapshot returns null if the
device is absent or the image exceeds the bounded compressed response.

### CoreS3 Gateway H2 Unit and Module

`m5stack-cores3+gateway-h2-unit` uses UART1, RX1 and TX2.
`m5stack-cores3+gateway-h2-module` uses UART2, RX10 and TX17.
Both profiles exchange the Gateway H2 network coordinator protocol at
115200 baud. After the guest forms its virtual network, `gateway-h2-join`
announces one synthetic On/Off endpoint through the UART interface.

The original program discovers and binds that endpoint and issues its own
On/Off cluster commands. `unit-example-state` for the selected profile
returns network setup, join, bind and light state. The fixture models the
serial protocol and one virtual endpoint.
