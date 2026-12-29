# Command line

```
esp32sim [--chip esp32|s3|c3|c6|p4|s31] --boot rom --bootloader B.bin --ptable P.bin --app A.bin [--elf X.elf ...] [options]
esp32sim --flash-image flash.bin --boot rom ...
```

One binary for every chip; `esp32sim-c3` is `esp32sim --chip c3`, `esp32sim-c6` is
`esp32sim --chip c6`, `esp32sim-p4` is `esp32sim --chip p4`, and `esp32sim-s31` is
`esp32sim --chip s31`. The RISC-V chips' defaults differ
where the chip does (`--boot rom`, `--console uart0`, `--flash-mb 4`) and they refuse the flags
their chip has nothing behind: the C3 board, camera, PSRAM and register presets; the C6, which has
a board and WiFi, only camera, PSRAM and register presets. The P4 boots from its ROM on UART0 by
default too, with 16 MB of flash ([esp32p4.md](esp32p4.md)).

## Classic M5Stack Core boards

Use `--chip esp32 --board m5stack-basic-v27` for Basic v2.7. The
`m5stack-core2` preset has the Core2 v1.1 AXP2101 and INA3221. Select
`m5stack-core2-axp192` for the original AXP192 revision. Guest firmware
discovers the PMIC at I2C address 0x34 using register 0x03.
For the catalog image named `M5STACK BASIC(4MB)`, add `--flash-mb 4` so
UIFlow2 finds the resources in that image's partition layout.

UART0 carries the console. In an input script, Basic accepts `press a`,
`press b` and `press c`. Core2 uses `touch X Y 1` and `touch X Y 0`,
including the button strip below the LCD at Y=260. Use X=63, 160 or 258
for A, B or C.

The input commands are prefixed with their emulated timestamps.

| Model | Command arguments |
| --- | --- |
| Basic IP5306 | `battery BARS CHARGING FULL` with 0–4 gauge bars and 0/1 status flags |
| Core2 v1.1 AXP2101 | `battery MV PERCENT CHARGING` with 0–100 percent and a 0/1 charge flag |
| Core2 AXP192 | `battery MV MA` with signed battery current, positive when charging |
| Core2 v1.1 INA3221 | `ina CHANNEL BUS_MV SHUNT_UV` with zero-based channel and signed differential voltage |
| Core2 MPU6886 | `imu AX AY AZ GX GY GZ` in g and degrees per second |

Core2 microphone injection uses the controller's converted PDM path
with `--i2s-tone 0:FREQUENCY:AMPLITUDE` or `--mic-wav 0:FILE`.
Capture the Basic DAC or Core2 I2S speaker using `--wav FILE`.

The [documentation runner](../tools/run-lx6-cores.py) replays the prebuilt
Arduino examples and stock UIFlow2. Supply the firmware plan with
`CORE_PLAN_DIR`, the catalog images with `CORE_STOCK_DIR`, the classic ROM
with `ESP32SIM_ROM_DIR`, and a FAT32 image with `CORE_SD_SEED`.

## Images and boot
| Flag | Meaning |
| --- | --- |
| `--boot rom\|app` | `rom`: start at the mask ROM reset vector (real boot chain). `app`: load the app image segments and jump to its entry |
| `--bootloader F`, `--ptable F`, `--app F` | written to flash at 0x0 / 0x8000 / 0x10000 |
| `--flash-image F` | whole flash dump written at 0 |
| `--chip esp32\|s3\|c3\|c6\|p4\|s31` | which chip (default s3; `esp32` is the classic ESP32) |
| `--rom F` | mask ROM ELF (default: the chip's in `ESP32SIM_ROM_DIR`, then `~/.espressif/tools/esp-rom-elfs/*/`) |
| `--mac xx:xx:xx:xx:xx:xx` | the station MAC the efuses report |
| `--cam-stream PATH\|-`, `--cam-size WIDTHxHEIGHT` | live RGB24 camera source and its dimensions; requires `waveshare-cam` |
| `--serial TEXT` | bytes into the USB-Serial/JTAG console before the run |
| `--elf F` (repeatable) | symbols for logs/profiles (app ELF, bootloader ELF) |
| `--flash-mb N`, `--psram-mb N` | flash size (JEDEC follows it) and PSRAM size. S3 defaults: 8 / 2, or 16 / 8 for StopWatch; octal MR2 density follows 4, 8, 16, 32 and 64 MiB. Classic ESP32 defaults: 4 / 0, 16 / 0 on Basic v2.7 and 16 / 8 on Core2 and 8 / 2 on StickC Plus2. Classic quad PSRAM accepts 0, 2, 4 or 8 MiB. S31: 2 MiB by default (16 MiB with `--board mosaico`, which also has 16 MiB in-package PSRAM); 1, 2, 4, 8 or 16 |
| `--flash-octal` | octal SPI flash (ESP32-S3-WROOM-2): Macronix octal commands, JEDEC C2 80 xx, efuse FLASH_TYPE octal; S3 only. An `--efuse-regs` dump is loaded after it: a dump that includes RD_REPEAT_DATA3 (efuse +0x3c) replaces that word, FLASH_TYPE (bit 9) with it |
| `--sd IMAGE`, `--sd-rw IMAGE` | An SD card holding the image. Basic v2.7 and Core2 expose the SPI socket on GPIO 4, sharing clock and data output with the LCD; on the P4 in the reference board's socket (CLK 43, CMD 44, D0-D3 39-42), on CoreS3 in the SPI microSD socket shared with the LCD (CS GPIO 4, powered by AXP2101 ALDO4), and on other S3 boards on whichever pins the firmware routes an SDMMC slot's clock to through the GPIO matrix (the first slot that has one). The card is a high capacity card of the image's size, rounded down to 512 KiB. `--sd` is copy-on-write: what the firmware writes stays in memory and the file is never modified. `--sd-rw` writes through to the file. See [esp32p4.md](esp32p4.md), "SD card" |
| `--sd-prg-us N`, `--sd-serial HEX` | (P4, S3) the card's programming time after a write or an erase, in microseconds of emulated time (default 0: instant), and its CID serial number (default: derived from the image size) |
| `--sd-timing` | (P4 only: the S3 refuses it, its SDMMC clock tree is not decoded) commands and data take their time on the SD bus at the slot's card clock and width: CMD_DONE, DATA_OVER and the auto-stop come when the bits are through (default: at once); with `--coproc` the SDIO link's too. See [esp32p4.md](esp32p4.md), "The host" |
| `--usb-host F` | (P4, S3, S31) a USB host on the USB-OTG port (high speed on the P4 and S31, full speed on the S3), running the commands in F (below) from power-up; the run then goes on to `--max-seconds`. On the S3 the host sees the device only once the firmware gives the internal PHY to USB-OTG (TinyUSB does). See [esp32p4.md](esp32p4.md), "USB", and [peripherals.md](peripherals.md) |
| `--coproc c6:KEY=VALUE,...` | (P4) an ESP32-C6 co-processor on SDIO slot 1, run in lock-step with the P4 (below); `--wifi`, `--wifi-sta`, `--net` and `--ble full` configure the C6 |
| `--board atech14\|waveshare-cam\|waveshare-lcd4b\|waveshare-amoled18-v2\|stopwatch\|none` | board model (default atech14); on the C6: `waveshare-c6-lcd147`, `xiao-esp32c6`, `m5stack-nanoc6`, `m5stack-nanoc6-enviii`, `arduino-nesso-n1` or `none`; on the P4: `waveshare-p4-lcd35` (rev ≥ 3) or `none`; on the S31: `mosaico` (alias `esp-mosaico`) or `none`; on the classic ESP32: `m5stack-basic-v27`, `m5stack-core2`, `m5stack-core2-axp192`, `ttgo-tdisplay` (alias `tdisplay`), `cyd` (alias `esp32-2432s028`), `ulanzi-tc001` (alias `tc001`), `ai-thinker-cam` (alias `esp32cam`), `esp32dev-loopback`, [classic Stick models](lx6-stick.md) or `none`/`esp32dev` |
| `--strap HEX`, `--reset-cause HEX`, `--efuse-regs F`, `--regs-init F` | reproduce a real chip's boot state (used by the differential tests) |
| `--no-reboot` | stop at the first chip reset instead of rebooting from ROM |
| `--flash-at OFFSET=FILE` (repeatable) | write a file into flash at a hex offset — a data partition's contents (the panel's `demo` partition takes `energydata.json`) |
| `--stub SYMBOL[=value]` (repeatable) | return `value` (default 0) immediately when execution reaches the function's entry; numeric function addresses require a `0x` prefix; accepts decimal, `0x` hex, `true` (1) or `false` (0); rejects invalid values |
| `--ble full` | experimental register-level BLE controller for C3, S3 and C6. C3 and S3 use RWBLE exchange memory and interrupt source 8. C6 uses its own BLE MAC and radio registers |
| `--ble-scan` | enable a virtual active scanner in C3, S3 or C6 full mode; sends SCAN_REQ and observes guest-configured SCAN_RSP |
| `--ble-observe` | passive full-mode PDU log. C6 reports modeled microseconds, channel, access address and raw PDU. C3 reports half-microseconds, type, AdvA, decoded AD and raw PDU |
| `--ble` | opt-in virtual BLE controller on S3/C3/C6; requires the matching application `--elf` |
| `--ble-nearby SPEC` (repeatable) | a Bluetooth LE device around the station, heard but not connectable: the guest's scans report it (ADV_SCAN_IND, plus SCAN_RSP for an active scan) next to the virtual peer — `name=Thermo,rssi=-60` (`name` 1 to 26 bytes, a Complete Local Name after the Flags; `adv` / `rsp` the advertising data / scan response as hex, at most 31 bytes each, `adv` instead of `name`; `addr` aa:bb:cc:dd:ee:ff, default a random static address derived from the data, a random one not with the reserved top bits 10; `type` random (default) or public; `rssi` -127 to 20 dBm or 127 for not available, default -60; a `name` cannot hold `,`, use `adv` for one that does); reported as scannable and not connectable (ADV_SCAN_IND); up to 32, each on an address of its own, needs `--ble` |
| `--wifi SPEC` (repeatable) | attach a virtual access point the WiFi blob hears, plus a virtual network (DHCP/ARP/ICMP/DNS/SNTP; station 10.0.2.15, gateway 10.0.2.2) — for example `ssid=demo,chan=6,psk=demo-password,bssid=02:00:00:00:00:01`. `password` and `pass` alias `psk`; unknown keys and invalid values are rejected. Open and WPA2-PSK networks both join end to end, on S3, C3, C6 and the classic ESP32 (docs/wifi-plan.md, docs/esp32c3.md, docs/wifi-c6-plan.md). `--hostfwd` publishes a guest TCP or UDP port on the host. Given several times, each spec is one more joinable access point (up to 8): every one beacons and answers probes, so a scan lists them all, and the station joins one at a time (associating with another leaves the first), e.g. `--wifi ssid=guest --wifi ssid=home,psk=home-pass`. Without `bssid` the first keeps 02:53:49:4d:00:01 and later ones derive a locally administered BSSID from their SSID; two access points may share neither SSID nor BSSID. All of them sit in front of the same virtual network, and the network's clock is the first spec's `epoch` (or `--net`'s); `epoch=` in a later spec is an error |
| `--wifi-sta SPEC` | a virtual station that joins the guest's own access point (the guest in `WIFI_MODE_AP`): `ssid=NAME[,psk=PASSPHRASE][,mac=xx:xx:xx:xx:xx:xx]` (`password` and `pass` alias `psk`, 8 to 63 characters; `mac` default 02:53:54:41:00:01). It follows the guest's beacons for that SSID, authenticates (open system), associates, takes the supplicant's side of the WPA2 four-way handshake when given a passphrase, then takes a lease from the guest's DHCP server and answers ARP for it. Joined, it sends a null data frame whenever it has sent the access point nothing for 8 s (or half the BSS Max Idle Period the access point gives, if that is shorter; a protected data frame if it requires protected keep-alives), so the guest does not disassociate it as inactive, and it renews its lease at T1 (unicast to the server), rebinds at T2 (broadcast) and starts again with DISCOVER at the lease's end. With the Ethernet relay on (`set_ethernet_relay`), a host program is that host instead, sending and taking the station's MAC; switched on while the station holds a lease, the station gives it up and does not renew it. The end-of-run line `[emu] wifi-sta:` gives its state, joins, lease and frame counts, and the keep-alives and lease renewals (rebinds among them) when there are any; the keep-alives are among the frames to the access point, so `87 frames to the access point, …, 81 keep-alives` is 87 frames, 81 of them keep-alives; `--debug wifi-frames` logs each step. It leaves a network it cannot join alone and says why in that line: WEP and WPA, WPA3-SAE only, and protected management frames required. It takes the access point's group cipher (CCMP or TKIP) and needs CCMP pairwise. It listens again after a refusal, a deauthentication or disassociation (to it or to every station), 3 s without a beacon, or a beacon whose timestamp is lower than the last one's, and stops after three refusals in a row with the same authentication or association status, until the guest reboots. A wrong passphrase is not a refusal: message 3 of the handshake never comes, the station gives up after 1 s and tries again a second later, so every 2 s or so for the whole run, with "wrong passphrase?" in the end-of-run line. `--wifi-sta` can be given once, and is refused with `--net`, which configures `--wifi`'s network. With the Ethernet relay on, frames the host program relayed that the station could not carry, because it left the access point after taking them, are counted in the end-of-run line. On the classic ESP32, S3, C3, C6 and S31 (each with `examples/wifi-softap`: joined, WPA2, a lease from the guest), and on P4 through `--coproc`, open and WPA2-PSK networks. The CLI refuses it beside `--wifi`: a virtual access point and a virtual station at once are not modelled. `--pcap` captures the Ethernet frames the station and the guest's access point exchange (docs/wifi-plan.md) |
| `--wifi-nearby SPEC` (repeatable) | a network around the station, heard but not joinable: a scan lists it with its channel, signal and security, joining it fails as out of reach — `ssid=Home,chan=1,rssi=-60,secure=1` (`chan` 1 through 14, default 1; `rssi` in dBm, default -60; `secure` 0 or 1, default 1; `bssid` optional, derived from the SSID otherwise); up to 32, each on a BSSID of its own, needs `--wifi`; one with an access point's SSID or BSSID is left out with a log line |
| `--net nat\|restricted\|diagnostic\|allowlist[,epoch=S]` | what the virtual network does with traffic it is not itself answering: `nat` (default; `user` is an alias) forwards TCP and UDP to the host's own network through ordinary sockets, `restricted` (alias `none`) refuses it, `allowlist` opens only the destinations `--net-allow` names and keeps the guest's DNS local to those names. `diagnostic` adds AP and network tracing with the same isolation. `epoch=S` sets the network's clock at power-on (seconds since 1970, at most 4294967295): its SNTP answers are that plus emulated time, so a run that asks for the time is reproducible; without it the host's clock at the first answer fixes it. `epoch=` in the `--wifi` spec does the same |
| `--net-allow NAME,IP,tcp\|udp,PORT` (repeatable), `--net-allow NAME` | with `--net allowlist`, one immutable grant the trusted launcher already resolved: the guest's DNS answers NAME with IP (only along its CNAME chain, decided by the launcher) and a TCP or UDP flow to exactly IP:PORT is admitted. A bare NAME records a failed resolution: the guest's query gets NXDOMAIN and no socket is granted. Special-use addresses and port 53 are refused. The mode opens no listeners, caps active flows at 8 and admits no other name, address or port, so it is the caller's contract that the guest may reach that service. Up to 32 entries |
| `--net-allow NAME,IP,tcp,PORT,tls-sni` | after a guest A query receives the pinned IP for NAME, admit only a TLS ClientHello whose plaintext SNI exactly matches NAME (ASCII case-insensitive). The relay waits up to five seconds and buffers up to 5840 bytes across TCP segments and TLS records. Direct grants cannot overlap the same TCP tuple |
| `--net-flash-region OFFSET,SIZE,SHA256` (repeatable) | with `--net allowlist`, bind the grant to the physical Flash: every region is measured at launch (decimal offsets, a nonzero size and the digest of those bytes). A guest program or erase that overlaps one, or a session Flash write through the launcher, withdraws the grant at once and resets the admitted TCP flows; the guest keeps the local AP, DHCP, DNS and SNTP and sees no route out. Every reset re-measures the regions, and a lease stays withdrawn even if the same bytes come back. Writes outside the named regions, such as a filesystem or NVS write, leave the grant in place. 1 to 96 regions |

| `--hostfwd tcp:HOST:HOSTPORT-GUEST:GUESTPORT`, `--hostfwd udp:HOST:HOSTPORT-GUEST:GUESTPORT` | (repeatable) listen on the host and deliver accepted TCP connections as SYNs to the station, or the datagrams arriving at a UDP port: each sender's come from a gateway port of its own (10.0.2.2, 50000 up), and what the guest sends back there goes to that sender from HOSTPORT. Empty HOST binds 127.0.0.1; empty GUEST is 10.0.2.15. Examples: `tcp:127.0.0.1:8080-:80`, `udp::5353-:3333`. Up to 8 listeners, TCP and UDP together. New UDP senders never push the guest's own UDP flows out of the NAT's table, and datagrams over 1472 bytes are dropped either way (docs/networking-howto.md). Requires `--wifi` and `--net nat` |
| `--pcap FILE` | write every Ethernet frame the WiFi station sends and receives (what the virtual network, the NAT or the host relay sees, both directions) to a classic pcap: linktype 1 (Ethernet), microsecond timestamps in emulated time, flushed per frame so the file can be read during the run (`tcpdump -r`, Wireshark, dpkt-js). One capture of the station's traffic, however many `--wifi` access points; every chip with `--wifi`, and the co-processor's C6 on a P4 run. With `--wifi-sta` it holds what the guest's access point and the virtual station exchange. The 4 bytes of the 802.11 FCS slot that end a frame the guest sends are left out, so both directions hold the Ethernet frame as it went on the wire. Requires `--wifi` or `--wifi-sta` |
| `--trace-fn PREFIX` (repeatable) | log every call to functions whose name starts with PREFIX, with args and caller; append `$` for an exact name |
| `--regstat FILE` | write per-register access statistics (count, pc, symbol) at exit — for reverse-engineering |

## Running
| Flag | Meaning |
| --- | --- |
| `--version`, `-V` | print `esp32sim <version>` and exit |
| `--help`, `-h` | print the usage line and exit |
| `--imu-motion N` | scripted IMU motion: 0 at rest, 1 the shared 30 s tilt, flip and shake script on guest time. Boards with an IMU model only: `waveshare-amoled18-v2` (QMI8658, S3) and `mosaico` (BMI270, S31; the two BMM150 magnetometers turn with it) |
| `--max-seconds S` | stop after this much emulated time, including all reboots; also applies to `--cooja` |
| `--max-insns N` | cap scheduler work across all reboots (details below); unavailable with `--cooja`, which uses `--max-seconds` |
| `--i2s-tone PORT:HZ:AMPLITUDE` | continuous RX sine on I2S controller 0 or 1; amplitude 0..1, for example `0:1000:0.5`; repeat for multiple controllers |
| `--mic-wav [PORT:]FILE` | a host WAV file as the microphone on I2S controller PORT (default 0): 16-bit integer PCM, mono or stereo (mono goes to both slots), any rate from 1 to 192 kHz, resampled to the firmware's RX rate by zero-order hold (no filter); other formats are refused. Played once from the first frame the receiver takes, then silence; repeat for several controllers |
| `--script F` | host actions at emulated times (below) |
| `--exit-on TEXT` | end the run as soon as UART0 or the USB-Serial/JTAG console prints TEXT (also when it arrives in two pieces), with exit status 0. A run given `--exit-on` that ends any other way exits with status 1 (124 at `--timeout`). TEXT is taken as written, without the escapes `--inject` reads. The text is matched from the start of the run, and on UART0 also while `--uart-tcp` carries it |
| `--timeout DURATION` | end the run after this much wall-clock time — `500ms`, `5s`, `6.5s`, `2m`, `1h`, a bare number is seconds — with exit status 124 (as coreutils `timeout`). The run stops as at `--max-seconds`, report included; `--max-seconds` counts emulated time instead |
| `--inject DATA`, `--inject-on TEXT` (both repeatable) | DATA into UART0's receive FIFO, with `\n`, `\r`, `\t`, `\\` and `\xNN` (00 to 7f) for control characters. The first `--inject-on` pairs with the first `--inject`, and so on, and holds it back until UART0 has printed TEXT; an `--inject` left without a trigger goes in at the start. They are action-script steps (`waituart0` without a timeout, then `uart0`), so the triggered pairs form one chain: each trigger is looked for after the previous payload went in, as the prompts of a dialogue come in turn. `--inject-on` is not available with `--script`, whose actions its waits would hold back: put `waituart0` and `uart0` lines in the script instead; a plain `--inject` goes in at the start alongside the script. TEXT is taken as written |
| `--uart-tcp HOST:PORT` | UART0's bytes both ways over a TCP socket, raw, to one client at a time: esptool and espefuse connect with `--port socket://HOST:PORT` (below). Port 0 picks a free port; the address is printed as `[emu] UART0 on tcp ...`. A second client waits until the first closes; without a client UART0's output is dropped. UART0 no longer goes to stdout, the USB-Serial/JTAG console still does. Implies `--realtime`, whose pacing step polls the socket |
| `--uart1-tcp HOST:PORT` | the same for UART1: a host script plays a serial device (a GPS, a modem) wired to the firmware's UART1, while UART0 stays on stdout (checked with IDF's `peripherals/uart/uart_echo` on the C3) |
| `--uart1-link listen:HOST:PORT\|connect:HOST:PORT` | Connect two emulators over UART1 in 1 ms slices. Use loopback on a trusted host. The socket has no authentication. Port 0 selects a free listening port. Each guest receives at its configured line rate. Unavailable with `--service-fd`, `--uart1-tcp`, `--usb-host`, `--cooja` or `--coproc`. |
| `--console usb\|uart0\|both\|all\|none`, `--console-prefix` | which consoles to print |
| `--realtime` | pace to wall time without the UI. Standalone CLI runs without this mode advance as fast as the host can execute. |
| `--web PORT [--web-dir DIR]` | browser UI (implies real time). With `--wifi` the page gets a Network panel: the station's Ethernet frames live (time, ↑ sent / ↓ received, a dissection summary from [dpkt-js](https://www.npmjs.com/package/dpkt-js) 0.1.0, vendored under web/vendor/dpkt-js and loaded when the panel is first opened or a row clicked; until then, length and hex), a filter, pause, clear, the dissection tree of a clicked frame and a pcap download of the frames the page received. They arrive as binary WebSocket messages `[5][dir: 0 sent, 1 received][emulated µs, u64 LE][frame]`, only while a page is connected; at most 512 frames or 1 MiB wait between pushes, the rest are dropped |
| `--grove tmp105` | attach the legacy QEMU TMP105 at I2C address 0x48 on Atom Echo or Basic v2.7 |
| `--port-a-unit UNIT,A,B,PRESSED` | attach one `joystick2`, `ncir2`, or `4relay` peer to Core2/CoreS3 Port A or Cardputer-ADV PORT.CUSTOM. A and B are axis positions, temperatures in hundredths of a degree Celsius, or zero for 4Relay. PRESSED is `true` or `false` (use `false` for 4Relay). |
| `--i2c-unit SDA,SCL,[channel=N,]UNIT,FIELDS` | attach a modeled unit to the given GPIO pins. Repeat for each root or downstream unit. |
| `--cam-image F`, `--cam-fps N` | camera source for boards with a camera |
| `--service-fd FD` | Unix Device Service integration. Uses an inherited stream socket and enables real-time execution. Cannot be used with `--web`. |
| `--cap NAME` | Cardputer-ADV radio accessory, one of `lora1262`, `lora868` or `cc1101` |
| `--cap-peer IN:OUT` | synchronized radio pair for Cardputer-ADV with `--cap`, or Arduino Nesso N1's built-in SX1262 |
| `--lora-peer IN:OUT` | synchronized radio pair for PaperMono's built-in SX1262 |
| `--cooja` (C6) | run as a Cooja-NG external mote: the lock-step NDJSON protocol on stdin/stdout, the guest console as `log` events, the 802.15.4 frames as `tx`/`rx`. Honors `--no-reboot` and `--max-seconds` (see [esp32c6.md](esp32c6.md), "Cooja-NG lock-step") |
| `--cooja-slice-us N` | how long a busy guest runs before asking csim to step it again (default 100; `hello.args.slice_us` overrides). A transmission reaches csim's medium at the end of the slice it started in, so this bounds how late it is |
| `--cooja-rx-timing start\|end` | what an `rx` at `t` is: the frame's start (default — csim hands a frame-consuming mote the frame when it starts: `t` is the first preamble byte, the SFD five byte times later, RX_DONE after the whole PPDU, the ACK 192 µs after that) or its end, complete at `t` |
| `--cooja-verbose` | narrate the exchange on stderr |

Real-time pacing sleeps when the guest is ahead of wall time. If the host
cannot keep up, it does not skip guest instructions to catch up. The native
Device Service socket always enables pacing. For a faster offline run, use
the standalone CLI without the service socket or the options that imply
pacing. Schedule inputs with `--script` when comparing guest work across runs.

The legacy name `--max-insns` counts scheduler work, not total retired instructions. The
default scheduler charges one unit per core 0 instruction or idle cycle advanced; another
core does not add to that count. It checks the cap between scheduling rounds, so it may finish
the current round past the requested number. With an approximate cost model, it counts
scheduled events. Use `--max-seconds` for a predictable duration. The final execution report
separately lists the actual instruction count for each core.

### esptool over a socket

`--uart-tcp` puts UART0 on a TCP port, and with the strapping pins set for download mode the mask
ROM's UART download protocol is on it: stock esptool and espefuse drive the emulator as they drive a
board on a serial port, through pyserial's `socket://` (the QEMU-Espressif workflow). The socket is
raw: `rfc2217://` would send its telnet negotiation to the ROM as data.
The `--strap` value is the chip's own GPIO_STRAP: download boot is bits [3:2] = 0 on the S3, C3, C6
and P4 and bits [4:3] = 0 on the classic ESP32 (`components/soc/<chip>/include/soc/boot_mode.h`, IDF
v5.5.4), so `0x2` on the S3, C3, C6 and P4 and `0x3` on the classic ESP32.

```sh
esp32sim-c3 --boot rom --flash-mb 4 --strap 0x2 --uart-tcp 127.0.0.1:5555
# in another shell
python -m esptool --port socket://127.0.0.1:5555 --chip esp32c3 --before no-reset --after no-reset flash-id
python -m esptool --port socket://127.0.0.1:5555 --chip esp32c3 --before no-reset --after no-reset write-flash 0x10000 app.bin
python -m esptool --port socket://127.0.0.1:5555 --chip esp32c3 --before no-reset --after no-reset read-flash 0x10000 0x1000 back.bin
```

A socket has no DTR and RTS, so esptool cannot reset the chip into the bootloader: pass
`--before no-reset --after no-reset` (`no_reset` in esptool 4.x). With esptool v5 the stub it uploads
keeps running between commands, and the next command finds it ("Stub flasher is already running"). The
emulator holds emulated time to wall time while the socket is open (as `--realtime`), so the
UART runs at its baud rate in real time. Flash written this way lasts as long as the run: nothing
writes it back to a file at exit.

Checked with stock esptool v5.6.0 on all five chips (`chip-id`, `flash-id`, `write-flash` of 8 KiB
of random data with its hash verified, `verify-flash`, `read-flash` compared byte for byte), and
espefuse v5.6.0 `summary` on the C3; `idf.py flash` with `ESPPORT=socket://...` runs the same esptool
but was not tried. esptool v4.12 (the one ESP-IDF 5.5 installs) works with `--no-stub` (checked on
the C3). Its default stub faults when it unlocks the flash, on the C3 in `write_flash` and in the
return to the ROM that ends each command, on the S3 in that return: it hands the ROM a flash-chip
pointer whose status mask lies at an address the emulator does not map (0x3fce0008 on the C3,
0x3ffae284 on the S3), and the emulator raises a load fault there.

Where esp32sim differs from Espressif's esp-emu, whose flag names these follow:

- `--strap` is the chip's raw GPIO_STRAP value; esp-emu's `--strap-mode 0x02` means "UART download" on
  every chip and remaps it.
- `--exit-on` matches UART0 and USB-Serial/JTAG output, whichever console the firmware uses;
  `--inject-on` matches UART0 only and `--inject` writes UART0 only, the console UART.
- The `--inject-on` triggers are a chain, each looked for after the previous payload went in.
- `--timeout` exits with status 124; a run given `--exit-on` that never matched exits with 1.
- There is no `--control-tcp` (resets and flash operations over a second socket), and flash and eFuse
  changes are not saved back to a file at exit.

## Paired SX1262 and CC1101 radios

Launch both native processes with reciprocal loopback TCP ports, for example
`--lora-peer 42101:42102` on one PaperMono and `--lora-peer 42102:42101` on
the other. Either process can launch first. They wait for each other before
starting guest execution. Omit the peer flag for an isolated radio.

The guests share a guest-time origin and exchange transmissions at each 1 ms
barrier. The receiver schedules each packet for the sender's virtual TX
completion time plus 2 ms of fixed delivery delay. At that time the receiver
must be powered, listening and on the matching channel. Use guest-time limits
and scripted inputs for replay. A peer reaching its limit closes the link
after sending its final frames, and the surviving peer runs through its own
limit. A missing or stalled configured peer times out after 60 seconds of
waiting and reports a transport failure.

The synchronized stream protocol replaces the previous raw UDP datagrams.
It models packet delivery, with no RF propagation or analog measurements.

## Outputs
| Flag | Meaning |
| --- | --- |
| `--wav F` | audio captured from I2S (whichever controller played) |
| `--tft-png F`, `--gram-png F` | display frame (visible, scaled) / raw GRAM |
| `--no-dump` | skip the register dump at exit |
| `--adc PIN` | (repeatable) last completed ADC conversion on that GPIO: 12-bit raw count and generation |
| `--adc-raw PIN=COUNT` | (repeatable) a post-attenuation 12-bit count (0..4095) on that pad, before the first instruction |

### PWM observation

`--pwm PIN` reports the GPIO-matrix PWM frequency in Hz and duty percentage when the run stops.
Repeat it to observe several pins. PIN is an unsigned 8-bit decimal number.
LEDC is supported on S3, C3, C6, P4 and the classic ESP32; MCPWM on S3, C6, P4 and the classic ESP32. During an LEDC hardware fade
it reports the duty in effect when the run stops.
A running timer with 0% or 100% duty still has a snapshot. "No supported running PWM" means
unrouted, disabled, paused or unsupported configuration; it does not imply a low GPIO level.
A paused hardware timer can hold its last level. This reports register-derived steady state,
not sampled edges. MCPWM dead time, carrier and extra generator actions are unsupported.

### ADC observation

`--adc PIN` reports the last completed conversion on that pad when the run stops: the 12-bit
raw count and the generation (zero until the firmware samples, then one step per completed
conversion). Repeat it to observe several pads. PIN is an unsigned 8-bit decimal number.
`--adc-raw PIN=COUNT` puts a post-attenuation count on the pad before the first instruction;
unsupported pins and counts above 4095 are refused. Voltage scripts (`adc`, `adcwave`) still
set the transfer-curve input; a script on the same pin replaces the raw count at its timestamp.
Pads, units and the voltage curve are in [peripherals.md](peripherals.md#host-adc-inputs).
"no ADC pad" means that GPIO is not an ADC input on this chip.

## Debugging
| Flag | Meaning |
| --- | --- |
| `--trace`, `--trace-from N` | per-instruction trace (from instruction N) |
| `--break PC` (repeatable) | stop at PC |
| `--watch ADDR` | stop when a word changes |
| `--peek ADDR,N`, `--disasm ADDR,N` | dump memory / disassemble at exit |
| `--profile` | top PCs by instruction count (single-steps, and keeps idle cores stepping: an idle core shows as a hot `waiti`) |
| `--profile-blocks` | time per function from the block path — full speed, no timing change; needs `--elf` for names |
| `--coverage`, `--coverage-file F` | block starts reached, per function; with a file, one `addr symbol` line each |
| `--irq-latency` | cycles from an interrupt line appearing at a core to the core taking it, per line; retains block execution |
| `--vcd F` | GPIO edges and interrupt lines as a VCD waveform (1 ps units); retains block execution |
| `--debug AREAS` | what the model prints: device names or prefixes (`spi`, `usb`, `i2c`, `wifi`, `gdma`, `sha`, `rsa`, `lcd_cam`, `sdmmc`, `usb_otg` for the USB-OTG core and the host's link; `usb` also takes USB-Serial/JTAG), `net`, `wifi-frames`, `aes`, `rom`, `mmio`, `rt`; also `ESP_EMU_DEBUG=a,b` |
| `--log-periph` | log the first access to every unknown peripheral register |
| `--no-jit` | run blocks through the interpreter instead of native code (aarch64 hosts compile blocks to machine code by default); the two must produce identical results, so this is the oracle when something looks wrong |
| `--stop-after-exceptions N` | stop after N exceptions |
| `--regtrace F`, `--regtrace-from-pc PC`, `--regtrace-max N` | register trace file for `hw/compare.py` |

Environment: `ESP_EMU_DEBUG=wifi,spi,net` is `--debug` for every run (the older
`ESP_EMU_DEBUG_SPI`, `ESP_EMU_DEBUG_NET`, `ESP_EMU_LOG_ALL`, `ESP_EMU_RT_LOG`... still work as aliases).
`RV32_JIT=0` keeps the RISC-V chips' decoded blocks (C3, C6, P4 and S31) but runs them through the interpreter
(`--no-jit` runs no blocks either), and `RV32_JIT_HOT=N` compiles a block after N whole runs instead of 32.
Both are read once per process. The JIT has AArch64 and WebAssembly backends; on other hosts the blocks run
without it.
`XTENSA_DIS_FILES=a.dis:b.dis` feeds the decoder equivalence test.

## Action scripts

One action per line, `<seconds> <cmd> [args]`; buttons/encoder are active low.

```
1.5  press btn1 150        # press for 150 ms (btn1, btn2, knob/sw, or a GPIO number)
2.0  release 16
2.5  gpio 17 0
3.0  knob cw 3             # 3 detents clockwise (ccw for the other way)
4.0  serial {"action":"set_note","value":"5"}
4.2  uart0 root              # a line into UART0's receive FIFO (also `uart1`): a login on a Linux console
4.5  touch 450 30 1        # touch panel press at (450,30); `touch x y 0` releases
5.5  stop
```

`hw/wsdrive.py [port] [seconds]` drives the same inputs over the UI's WebSocket and reports
real-time keep-up (push gaps, lag, audio delivered); `hw/wsaudio.py [port] [seconds]` listens to the
UI's audio stream and reports sample counts/peak (how to check sound without listening).

### AtomS3 board inputs

See [AtomS3 family profiles](atom-s3.md) for board variants, input scripts and the documentation runner.

### M5Stack e-paper boards

See [M5Stack S3 e-paper boards](m5-paper.md) for board names, memory
profiles, timed frame publication and the PaperMono loopback option.

### CoreS3 power inputs

On `m5stack-cores3`, `pwrkey <ms>` holds the AXP2101 power key for the specified
duration. `battery <mV> <percent> <charging 0|1> [vbus 0|1]` supplies battery
readings and optionally disconnects VBUS (0) or supplies 5 V (1). Omitting VBUS
keeps its previous value.

### StamPLC and StackChan inputs

Select `--board m5stack-stamplc` for the K141 profile (8 MiB flash, no PSRAM),
or `--board m5stack-stackchan` for the K151 profile (16 MiB flash, 8 MiB PSRAM).
Both profiles expose their SPI microSD sockets through `--sd` and `--sd-rw`.

| Board | Script action | Effect |
| --- | --- | --- |
| StamPLC | `plc-key a\|b\|c MS` | Press a front key on the PI4IOE5V6408 for the specified duration. |
| StamPLC | `plc-input 0..7 0\|1` | Set a level at an AW9523 optocoupler input. |
| StamPLC | `plc-supply MILLIVOLTS MILLIAMPS` | Set the INA226 supply and load input. |
| StamPLC | `plc-temperature MILLICELSIUS` | Set the LM75B input temperature. |
| StamPLC | `plc-modbus-coil 0..3 0\|1` | Issue a Modbus RTU coil write from the virtual peer. |
| StackChan | `head-touch 0..2 0..3` | Set the capacitive pad intensity. Zero releases the pad. |
| StackChan | `base-supply MILLIVOLTS MILLIAMPS` | Set the base INA226 input. |
| StackChan | `servo-pose YAW PITCH` | Displace the two virtual servos to the supplied encoder counts (0–1000). |
| StackChan | `servo-angle` | Print the current yaw and pitch in degrees relative to factory zero. |
| StackChan | `nfc-tag HEX_UID\|none` | Insert a synthetic Classic 1K (four-byte UID) or Ultralight EV1 (seven-byte UID) tag, or remove it. |
| StackChan | `nfc-field on\|off` | Turn the virtual reader field on or off for guest passive tag emulation. |
| StackChan | `nfc-reader HEX_BYTES` | Send a reader frame for NFC-A selection or access. The model adds CRC-A to access frames. |
| StackChan | `nfc-reply` | Print the latest guest tag response after its scheduled SPI or I²C work. |

StackChan inherits the CoreS3 touch, PMIC key, camera, audio and `als` and `imu`
controls. Its RGB ring comes from the PY32 expander and the yaw and pitch
feedback come from two SCSCL addresses on UART1. The NFC model covers
UID selection and the read-only Ultralight EV1 subset.

The StamPLC UART2 fixture supports selected Modbus RTU coil and input-register
functions at 115200 baud. The TWAI fixture acknowledges routed frames and returns
the transmitted payload with the next identifier. Both fixtures are local to the
simulator process.

### ADC inputs

Scripts accept `adc <gpio> <volts>` for a constant voltage and
`adcwave <gpio> <file> <rate_hz>` for voltage samples separated by whitespace or
commas. The waveform starts at the action's emulated time. A later input replaces
the previous source. S3 GPIO1–10 select ADC1 and GPIO11–20 select ADC2; C3 GPIO0–4
select ADC1 and GPIO5 selects ADC2; C6 GPIO0–6 select ADC1.

```
0 adc 1 0.5
0 waituart0 10 ADC READY
0 uart0 A
1 adc 1 1.0
1 uart0 C
2 adcwave 1 /tmp/adc-volts.txt 1000
```

`waituart0 <timeout_s> <text>` holds later actions until UART0 prints the text or
the timeout expires. Raw counts and completed-conversion observations are exposed
through the [host ADC API](peripherals.md#host-adc-inputs). `--adc PIN` prints the last completed
sample at exit; `--adc-raw PIN=COUNT` injects a 12-bit count before the run.

## USB host (P4, S3, S31)

`--usb-host FILE` plugs a host into the chip's USB-OTG port (the P4's high-speed one, the S3's
full-speed one) and runs FILE's commands in
order, one a line (`#` starts a comment), each taking the emulated time it takes on the bus while
the firmware runs, within the run's `--max-insns` and `--max-seconds` and its reboot policy
(`--no-reboot`, an app-mode Restart). The first command that fails ends the file, unless its line
starts with `?`: then the failure is logged and the file goes on. A failure that leaves no device
on the port drops the interface and the volume, as Linux's disconnect does. The run then goes on
to its time limit.
What each command did goes to stderr as `[usb-host] t=<seconds> ...`, and the end-of-run report
adds a `[usb]` line with the core's and the host's counts. A time is at most a day (86400000 ms),
a block count at most 65536 and a file at most 1 GiB; a larger value is a usage error.

| Command | What the host does |
| --- | --- |
| `attach [timeout_ms]` | VBUS on, wait for the device to connect (10 s), debounce 100 ms, port reset, GET_DESCRIPTOR, SET_ADDRESS, the configuration and strings, SET_CONFIGURATION |
| `detach`, `reset` | VBUS off; reset and enumerate again |
| `port-reset` | Linux's `usb_reset_device`: reset, GET_DESCRIPTOR(64), reset, SET_ADDRESS to the same address, the descriptors read and compared, SET_CONFIGURATION again |
| `suspend`, `resume`, `idle MS` | stop SOFs; drive resume for 20 ms; let time pass |
| `rate MBPS` | cap the host's bulk payload per microframe (a slower host) |
| `msc` | open the bulk-only mass-storage interface: GET MAX LUN, INQUIRY |
| `recovery linux`, `recovery bot` | how a transport error or a timed-out command is recovered: Linux v6.12 usb-storage's port reset, its class reset only if that fails (the default), or BOT 1.0's reset recovery |
| `timeout MS` | how long a command may take before the host aborts it (30000, sd's SD_TIMEOUT) |
| `inject vbus-off MS` | VBUS goes MS from now, whatever the host is doing then; a transfer in flight ends disconnected |
| `ready INTERVAL_MS TIMEOUT_MS` | TEST UNIT READY until it passes, REQUEST SENSE after each failure |
| `poll INTERVAL_MS MS` | TEST UNIT READY every interval for a while, as a host polls a removable drive; a NOT READY seen here or by `ready` drops the mounted volume |
| `capacity`, `mode-sense`, `prevent`, `allow`, `sync`, `eject` | READ CAPACITY(10), MODE SENSE(6), PREVENT ALLOW MEDIUM REMOVAL, SYNCHRONIZE CACHE(10) (a refusal is logged, not an error), START STOP UNIT with LoEj |
| `read LBA COUNT`, `write LBA COUNT BYTE`, `verify LBA COUNT BYTE` | READ(10) (its hash), WRITE(10) of one byte value (hex), READ(10) and compare |
| `mount`, `ls` | mount the FAT32 volume on the LUN (an MBR's partition or from LBA 0); list its root directory |
| `fat-write NAME BYTES CHUNK_KIB [GAP_MS] [FAT_EVERY]` | write an 8.3 file of test bytes into the root directory in a vfat-like order: the directory entry, the data in chunks, the FAT sectors (both copies) after every FAT_EVERY chunks (1), then the entry's size and cluster and FSInfo. Chunk i is due GAP_MS·i after the start, as a fixed-rate source produces them; the log gives the rate overall and over the second half, the worst lateness against that schedule and whether the host kept up (never a whole chunk behind) |
| `fat-read NAME` | read a file back; one this file wrote is compared with what it wrote |
| `uart0 TEXT` | a line into the firmware's UART0 (its console) |
| `cdc MS [TEXT]` | open the CDC-ACM interface (SET_LINE_CODING, DTR+RTS), send TEXT plus CR LF on its bulk OUT endpoint when given, and copy what the device sends to stdout for MS milliseconds |

`examples/usb_msc-p4/host.txt` writes a file, ejects the drive, polls it while the
example's application owns the card (MEDIUM NOT PRESENT) and takes it again.
`examples/usb_msc-p4/faults.txt` meets faults: a command that times out mid-transfer,
a port reset after an eject, and VBUS lost while a file is being written.

## Co-processor (P4)

`--coproc c6:KEY=VALUE,...` puts an ESP32-C6 on the P4's SDIO slot 1, wired as ESP-Hosted wires it
on the reference board (CLK 18, CMD 19, D0-D3 14-17, the C6's EN on GPIO 54), and runs the two
chips in lock-step on one clock ([esp32p4.md](esp32p4.md), "The co-processor"). The C6 boots
from its mask ROM at power-up; `--wifi` attaches the virtual access point to its radio and `--net`
the network behind it. Native only: the browser build has no co-processor.

```sh
esp32sim-p4 --flash-mb 2 --bootloader p4-bootloader.bin --ptable p4-ptable.bin --app wifi_station.bin \
    --coproc c6:bootloader=c6-bootloader.bin,ptable=c6-ptable.bin,app=network_adapter.bin,otadata=ota_data_initial.bin,stub=bb_init=0,elf=network_adapter.elf \
    --wifi ssid=esp32sim,psk=esp32sim-pass --max-seconds 6
```

| Key | Meaning |
| --- | --- |
| `bootloader=F`, `ptable=F`, `app=F` | the C6's segmented images, at 0x0, 0x8000 and 0x10000 (`app` is required in segmented mode) |
| `flash=F` | a merged C6 Flash image at 0x0. Use this key by itself for the images |
| `otadata=F[@OFFSET]` | the OTA data partition's image, at 0xD000 unless an offset follows (hex) |
| `elf=F` (repeatable), `stub=SYMBOL[=value]` (repeatable) | the C6's symbols and function stubs, as `--elf` and `--stub` for a C6 run (a C6 radio run needs `stub=bb_init=0`) |
| `rom=F` | the C6's mask ROM ELF (default: `esp32c6_rev0_rom.elf` found as for `--rom`) |
| `flash-mb=N`, `mac=xx:..` | the C6's flash size (4) and efuse MAC (40:4c:ca:00:11:22) |
| `en=N`, `en=!N` | the P4 GPIO the C6's EN follows (54): driven low holds the C6 in reset, driven high or not driven (the pull-up) lets it run; `!` inverts the line |
| `slice-us=N` | the lock-step slice (10): how late, at most, the slave's SDIO interrupt reaches the P4 |
| `console=F` | write the C6's console to F instead of stdout |
| `fault=KIND@WHEN` (repeatable) | inject a fault on the SDIO link at a point the run fixes: `read-crc@N[:K]`, `read-timeout@N` (the Nth FIFO read fails after the slave gave its data, or at the block holding byte K), `reg-read-crc@N` (the Nth register-window read), `write-crc@N`, `write-nostatus@N` (the Nth FIFO write), `cmd-timeout@N`, `resp-crc@N` (the Nth command), `wedge@T` (the C6's CPU stops, its SDIO hardware answers on), `dead-bus@T`, `drop-irq@T` (one DAT1 edge unlatched), `spurious-irq@T+D`, `token-stall@T+D` (TOKEN1 shows no free buffer); T and D as `3.5s`, `200ms`, `1500us`. See [esp32p4.md](esp32p4.md), "Faults" |

Both consoles go to stdout a line at a time, in the order the slices produced them: the P4's as
they are (`[p4] ` in front with `--console-prefix`), the C6's UART0 with `[c6] ` in front. The
end-of-run report adds the C6's lines (`[c6] stop:`, its SDIO counts, its WiFi and network counts)
and `[cosim]` (slices, EN changes, P4 resets; when there are any, commands that found the C6
ahead of them, EN pulses too short to reset it, and each fault with the time it fired). `--debug sdio` prints the C6 slave's commands and DMA,
`--debug sdmmc` the P4 host's commands. `--max-seconds` is rounded up to a whole slice;
`--max-insns` does not apply.

## Virtual BLE

`--ble --elf firmware.elf` substitutes the controller lifecycle and legacy VHCI
functions on S3 and C3, or the native NimBLE transport on C6. The guest host and sketch remain unchanged.
An emulator-created FreeRTOS task delivers controller packets through guest
callbacks. S3 uses the windowed Xtensa ABI; C3 uses RV32IMC. Unstripped controller,
VHCI, task and BSS symbols are required on S3/C3. C6 requires native transport,
NPL and mbuf allocator symbols; its board image needs `--flash-mb 8`.
C6 is **ESP-IDF 5.5.x only**. Enable reads `esp_app_desc.idf_ver` from the application
ELF and refuses missing, malformed or other versions before installing hooks.
Its native transport uses that version's `os_mbuf` layout and NPL initialization.
S3/C3 accept builds exposing the required VHCI/lifecycle symbols, controller BSS
and function sizes; there is no IDF version gate. Enable takes the mode of the
config given to init, as IDF does: BLE (1) on S3/C3, whose init takes nothing
else, and 1, 2 or 3 on the classic ESP32 ([esp32.md](esp32.md)). Arduino 3.3.8
with IDF 5.5.4 is validated. IDF 4.4 Bluedroid is unsupported and fails with a missing-symbol error.
Other IDF releases have not been validated.

VHCI transmit packets may also reside in mapped PSRAM: on the S3, as used by
StopWatch's ESP-IDF 6.1 build with external NimBLE allocation, and on the
classic ESP32 with `--psram-mb 4`, as Bluedroid built with
`CONFIG_BT_ALLOCATION_FROM_SPIRAM_FIRST` sends them. Every page must map to
installed PSRAM, and on the classic ESP32 the cache must be able to read it;
flash, invalid mappings and out-of-range packets are rejected. The controller
task trampoline and its receive buffer still require internal controller BSS.

`[ble]` output reports advertising data and discovered GATT handles. Script commands
use seconds like the other script actions. For example:

```text
0.5 ble connect
0.6 ble discover
1.0 ble read 0x0010
1.1 ble write 0x0010 68656c6c6f
```

Use handles reported by discovery. `ble subscribe CCC_HANDLE` writes notification
enable to a discovered client configuration descriptor. Commands are validated when
CLI arguments are parsed, before loading the ROM, and require `--ble`. `connect` waits for guest advertising;
ATT commands wait for the connection and run in order, with one request outstanding.
At exit, the CLI reports the number of queued or in-flight commands still pending.
Writes are limited to 20 bytes. A scanning guest sees a virtual
peripheral named `esp32sim` advertising the Battery Service.

This models one unencrypted LE link, legacy advertisements and ATT MTU 23.
It does not model RF, pairing, physical connection timing or the controller's
registers. Unsupported HCI commands return Unknown Command. The controller reports LL
Privacy and keeps a 10-entry resolving list with an ESP32-S3 controller's statuses, so a host
stack can set up controller privacy; it resolves no addresses and makes no resolvable private
address. The callback task
and its storage stay allocated until reboot. C6 initializes the guest NPL support
and a heap-backed mbuf pool; it uses no controller BSS reservation. Cost-model execution
does not support function substitutions; reported cycle time is not radio timing.

`--ble full` selects the experimental link-controller register model and is
mutually exclusive with `--ble`. It runs the original guest controller without
ELF hooks. On C6, it enables [RFPLL calibration, legacy advertising and active
scanning](esp32c6.md#ble-controller-and-legacy-advertising). The passive
receiver writes `[ble-observer]` lines to stderr with the received bytes.
On C6, `[ble-central]` lines report the virtual scanner's SCAN_REQ, and
`--ble-scan` completes SCAN_REQ/SCAN_RSP exchanges through the guest's own RX
descriptors on channels 37–39. The C6 virtual central supports
`ble connect`, `ble read-uuid`, `ble disconnect` and `ble central-stop`, plus
Link Layer Encryption Start and encrypted ATT on the NanoC6 test bond.

On S3 the virtual central also accepts `ble subscribe-hid` after connection.
It discovers the HID service, selects a notifying Report characteristic and
writes the discovered CCCD. `[ble-hid]` events include the handle and bytes
from guest notifications. This path uses a single legacy LE 1M link with
default ATT MTU and reports any ATT permission error from the guest.

With a P4 and `--coproc`, `--ble full` enables this same radio on the C6.
Use ESP-Hosted firmware with HCI over SDIO on both chips. The virtual central
exchanges air frames with the C6, and the guest firmware exchanges HCI over SDIO.
BLE script commands and Device Service observations address the C6 through
the session's P4.

On C3 the model implements initialization, clock capture, timer IRQs and legacy advertising on
channels 37–39. Completion IRQs let the guest schedule its next event. `--ble-observe`
logs to stderr emitted ADV_IND, ADV_NONCONN_IND or ADV_SCAN_IND packets as `[ble-air]` lines;
`hus` is modeled time in half-microseconds. `[ble-config]` reports configured
SCAN_RSP data separately; a passive observer cannot elicit that response. The queue
holds the latest 1024 observations and reports dropped entries when polled.
`--ble-scan` enables active SCAN_REQ/SCAN_RSP exchanges through guest RX descriptors.
Use script commands `ble connect`, `ble read-uuid SERVICE CHARACTERISTIC`,
`ble central-stop`, and `ble disconnect`. The last sends LL_TERMINATE_IND;
`central-stop` silences the central so the guest supervision timer can expire.
A `read-uuid` sent between `central-stop` and that timeout is queued on the
silent link and lost; send it after the next `connect`.
For example, pass this file with `--ble full --script connection.txt`:

```text
0.5 ble connect
0.7 ble read-uuid 4fafc201-1fb5-459e-8fcc-c5c9c331914b beb5483e-36e1-4688-b7f5-ea07361b26a8
3.1 ble central-stop
```

On C6, `ble encrypt-test-bond` uses the public bond in the NimBLE example
built for C6. Add `mismatch` for the wrong-LTK negative control.
`ble encrypt-ltk KEY` accepts a fixture LTK as 32 hex digits in LL octet
order with zero Rand and EDIV. Wait for `[ble-encryption] started` before
`read-uuid` on the encrypted link. C3 rejects the encryption commands. C6
full mode rejects the C3-only `discover`, `read` and `write` commands.

The C3 model supports one unencrypted 1M CSA#1 link, a fixed 30 ms interval and
2 s supervision timeout, default ATT MTU 23 and no L2CAP fragmentation. It replies
to LL_VERSION_IND even without an ATT request. Pairing, CSA#2, PHY updates and
optional LL procedures are unsupported. Register meanings and packet timing
remain inferred/model choices. [EX213 evidence](evidence/ble-c3-connection/README.md)
separates the historical probe-b field checks from unvalidated RF timing.

## Live camera input

For classic ESP32 use `--chip esp32 --board ai-thinker-cam --cam-image image.bmp`
(BMP or PPM). This is a still source for OV2640 raw RGB565/YUV422 capture,
with fixed approximate 10 FPS. A baseline JPEG file (`--cam-image photo.jpg`) is
delivered verbatim to `PIXFORMAT_JPEG` firmware when its size equals the configured
frame size; a malformed or non-baseline one is a usage error, and one of another
size yields no frame (one `[camera] JPEG output` notice). Adjustable classic
frame cadence is unsupported. The public-driver fixture and
complete command are in [esp32.md](esp32.md#the-camera---board-ai-thinker-cam).
The live stream, crop and adjustable FPS description below applies to the S3
`waveshare-cam`, not the classic model.

On `--board waveshare-cam`, `--cam-stream PATH --cam-size WIDTHxHEIGHT` reads
consecutive RGB24 frames with no headers or row padding. Use `-` for stdin or a FIFO
path for a producer in another process. Streaming enables real-time pacing, keeps only
the latest complete input, and retains the last image at EOF. A truncated frame reports
an error and leaves the previous image intact. This is a live source only: regular
files are read as fast as possible, so the frames observed by firmware are not
deterministic. Use `--cam-image` for deterministic still input. FIFO opening runs
on the reader thread and never blocks emulator startup or shutdown. Input dimensions
share the browser limit: an equivalent RGBA message must fit 8 MiB. This limit also applies to `--cam-image`. `--console` still selects firmware console output.

For a macOS webcam, choose a video device with
`ffmpeg -f avfoundation -list_devices true -i ''`, then replace `0` below with its index:

```sh
ffmpeg -f avfoundation -framerate 10 -video_size 640x480 -i '0:none' \
  -an -pix_fmt rgb24 -f rawvideo - |
  target/release/esp32sim --board waveshare-cam --boot rom \
    --rom "$ROM" --bootloader "$BOOTLOADER" --ptable "$PTABLE" --app "$APP" \
    --cam-stream - --cam-size 640x480 --no-dump
```

The firmware programs the OV5640 through SCCB. The model crops its sensor-array
window, scales to its output dimensions with nearest-neighbour sampling, and emits
RGB565 MSB first, YUYV422, or grayscale Y8. `--cam-image` still loads BMP or PPM;
a live frame replaces that image through the same board hook. Without a host image,
the configured sensor supplies black frames so firmware can initialize. `--cam-fps` controls
emulated capture cadence independently of host updates. JPEG encoding and RAW Bayer
are unsupported and produce no frame. Optical black pixels, ISP offsets, binning,
mirror/flip, exposure and sensor clock calibration are not modeled.

Camera crop/scale does not model ISP offsets (0x3810–0x3813), mirror/flip
(0x3820/0x3821), or binning. Typical driver settings can differ from the sensor
by about 2.5% horizontally and 1.6% vertically; mirror/flip is not applied.

On classic ESP32, `touchpad <gpio> <0|1>` drives a capacitive pad separately
from the panel's `touch <x> <y> <0|1>` action. For example, `0 touchpad 4 1`
applies a touch at time zero. `adc` and `adcwave` also support classic ADC pads.

## I2S microphone input

Standard I2S RX supports 16/24/32-bit mono or stereo, and TDM RX up to 16 slots (the S3, C3 and C6
allow 128 bits in a frame, `I2S_LL_SLOT_FRAME_BIT_MAX` in IDF v5.5.4's `i2s_ll.h`: 8 slots of 16 bits), on
S3 controllers 0/1, C3/C6 controller 0 and S31 controllers 0/1 (through the AHB-GDMA).
S3, C3 and S31 also run the full-duplex slave RX on the TX clock, as ESP-IDF sets it
up when TX and RX share a port. S3 controller 0 also accepts PDM-to-PCM RX at 16 bits.
`--i2s-tone 0:1000:0.5` supplies a continuous 1 kHz sine at half full scale;
`--mic-wav 0:speech.wav` plays a recording once; omit both for silence. The
source survives software resets.

For generic TDM input the stereo pair repeats over the slots: left on slots 0, 2, 4..., right on 1, 3, 5....
An ES7210 sends MIC1, MIC3, MIC2, MIC4 in slots 0 to 3, so on a board that wires the
speaker reference to MIC3 the left channel is the voice and the right one the echo
reference. Give such a board a stereo file with a silent right channel: a mono file
puts the voice on the reference too, and the echo canceller removes it.
On Tab5 the ES7210 model keeps four independent ADC lanes in MIC1, MIC3, MIC2, MIC4
order. Mono or stereo input there uses MIC1 and MIC2, with MIC3 and MIC4 silent.
A four-channel recording retains the individual samples in wire order.

Rust hosts use `SocBus::i2s_input(port)` to access `PcmInput`. `push(&[[left, right]])`
queues signed 16-bit stereo frames at the firmware's programmed sample rate.
For mono input, duplicate each sample into both lanes. `push` returns the number
accepted, up to a queue limit of 65,536 frames; retry the remaining frames later.
`clear()` removes queued data and disables the tone. Empty queues read as zero.
Queued input pauses while RX or its DMA channel is stopped, including during reboot.
Each 16-bit input sample is the top 16 bits of the guest's sample, low bits zero.
32-bit RX writes 4 bytes per sample. 24-bit RX writes 3 bytes per sample, the size
ESP-IDF allocates, unless the firmware sets RX_24_FILL_EN (RX_CONF bit 16), which
pads each sample to 4 bytes. An unprogrammed RX_EOF_NUM uses the hardware reset value 0x40.

Input attaches to a controller at the PCM/DMA boundary. It does not simulate GPIO
wiring, serial bit timing, or PDM filter response. Raw PDM, external slave clocks,
companding, and reversed bit/byte order are unsupported.
C3/C6 and S3 controller 1 have no hardware PDM-to-PCM converter, so their raw PDM
mode does not consume this PCM source. Existing I2S TX capture is unchanged.

### Independent source clocks

Rust hosts attach the shared source bank with `SocBus::attach_pcm_sources()` and
append `PcmSource` values to its `inputs` slot vector. Each source names `PcmPins::I2s`
with BCLK/WS/data pins, or `PcmPins::Pdm` with clock/data pins, and a rate from
8 to 96 kHz. Pushes retain the newest two seconds. Call `attach_pcm_sources()`
before each push or slot edit; it synchronizes the bank's clock (on S3 it also
flushes deferred ticks). `SocBus::pcm_sources()` is read-only: it returns the
attached bank as of its last synchronization, or None, and changes nothing.
Queues advance during RX/DMA stalls and survive resets. Matrix routes select the
lowest matching slot; a matched source that underruns produces silence. A receiver
whose route matches no slot keeps its per-controller input, so `--i2s-tone` and
`i2s_input` pushes keep working with a bank attached. `tone()` is rejected on a
routed source; push generated frames instead.

Routing matches the RX BCK/WS output signals only. In ESP-IDF full-duplex standard
mode the later-initialised channel becomes the slave and the BCK/WS pins usually carry
the TX output signals (IDF v5.5.5 `esp_driver_i2s/i2s_std.c`, lines 214–237 and
292–297). Such a duplex codec setup matches no routed source and reads its
per-controller input instead. This
models matrix selection and PCM samples, not IO_MUX, pad enable, serial edges or
PDM filtering.

For ADC audio, attach `AnalogSource::Stream(stream.clone())` through `analog_set`.
Create `AnalogStream::new(rate, bias_volts, cycles)` and push finite `f32` volts
with `push(samples, cycles, CPU_HZ)`. For exact 12-bit counts, create
`AnalogStream::new_raw(rate, bias_count, cycles)`, attach it as
`AnalogSource::RawStream`, and call `push_raw(samples, cycles, CPU_HZ)`.
Stream rates are 1 Hz to 96 kHz, so slow sensor streams work too.
Invalid samples leave queue and time intact. Push between emulator runs at the
bus's current cycle count. Conversion uses `AnalogInputs.cpu_hz`. Buffers retain
two seconds, drop oldest samples on overflow, and hold the last value on
underrun. Both forms preserve main's completed-conversion observation counters.

### M5Stack small-display S3 boards

| CLI board | Model | Default flash / PSRAM |
| --- | --- | --- |
| `m5stack-cardputer` | Original Cardputer K132 | 8 MiB / 0 MiB |
| `m5stack-dial` | Dial K130 | 8 MiB / 0 MiB |
| `m5stack-sticks3` | StickS3 K150 | 8 MiB / 8 MiB |
| `stopwatch` or `m5stack-stopwatch` | StopWatch C152 with CST820 | 16 MiB / 8 MiB |

Load a compatible prebuilt merged firmware with `--boot rom --flash-image FILE`.
Use `--script FILE` for input and `--tft-png FILE` for the final framebuffer.
Cardputer and Cardputer-ADV have distinct keyboard and microphone wiring. The
original profile uses the K132 GPIO matrix, `key LABEL [ms]` for timed key
presses, `key-edge LABEL 0|1` for explicit state, `press g0 MS`, and `--sd`
or `--sd-rw` for the SPI microSD. The Cardputer microphone takes `--mic-wav`
on I2S0 with PDM clock GPIO43 and data GPIO46. Use `power-switch 0|1`
for the battery switch and `vbus 0|1` for USB power.

Dial supports `knob cw|ccw STEPS`, `press button MS`, and `touch X Y 0|1`.
`rfid 04010203` presents a synthetic four-byte UID and `rfid none` removes
it. The virtual MIFARE Classic 1K tag supports selection and authenticated
data-block reads and writes. RF modulation and Crypto1 are outside this model.

StickS3 and StopWatch use `press a MS`, `press b MS`, `battery MV 0|1`,
`pwrkey`, and `imu AX AY AZ GX GY GZ` (g and degrees per second).
`pm1-gpio PIN 0|1` drives an external PM1 pin. The digital power model
uses guest I2C configuration for the timer and power switch. StickS3 also
accepts `ir-nec HEX_ADDRESS HEX_COMMAND` and drives the demodulated signal
onto GPIO42. StopWatch motion and RX8130 nIRQ share the PM1 wake input.
The StopWatch framebuffer retains the existing 468×466 API layout.

Run the prebuilt regression cases with
`tools/run-s3b-docs.sh BOARD BINARY OUTDIR`, using a board slug from the table
without the `m5stack-` prefix. Set `S3B_FIRMWARE_DIR` to the firmware parent
with `BOARD/CASE/sketch.merged.bin`, `ESP32SIM_ROM_DIR` to the ROM directory,
and optionally `S3B_STOCK_IMAGE` to a separate official UIFlow2 image. Cardputer
SD cases need `S3B_SD_SEED`, a FAT32 image with the docs playback fixture.
Use `tools/check-s3b-docs.py BOARD OUTDIR` to check saved captures.

The private native Device Service socket is described in the
[control protocol](control-protocol.md).


### Pin-routed I2C Unit fixtures

Use decimal GPIO pins and addresses. Boolean fields take `true` or `false`.

For Cardputer-ADV PORT.CUSTOM, use `--i2c-unit 2,1,UNIT,FIELDS`.
GPIO8/9 on the EXT header share the onboard keyboard, IMU and audio codec bus.

| Unit | Comma-separated fields |
| --- | --- |
| `joystick2`, `ncir2`, `4relay` | The same fields as `--port-a-unit`. |
| `pahub` | Address (112–119), initial channel mask. |
| `bytebutton`, `byteswitch` | State bitmap, brightness, mode, IRQ enable, optional RGB data as 54 hex characters (empty for default). |
| `thermal2` | Median, average, differential (°C), button pressed, alarm status, refresh rate. |
| `bmm350` | Magnetic X, Y, Z, temperature (°C). |
| `dof6`, `dof9`, `dof10` | Acceleration X/Y/Z in g, gyroscope X/Y/Z in degrees/s, temperature in °C, pressure in Pa, and optional IMU address (104 or 105, default 104). DoF9 and DoF10 also accept magnetic X/Y/Z in µT and magnetometer temperature in °C after the address. |
| `8servos2-i2c` | Rotary setting, eight hex blocks described below, reference/Grove/DC voltage in mV, current in mA, firmware version. |
| `ina226-1a`, `ina226-10a` | Bus voltage in V, current in A. |
| `bldc-driver` | Mode, direction, pole pairs, PWM, RPM, optional status byte. |
| `ac-measure` | Voltage, current, active power, apparent power, power factor, energy in kWh, data-ready flag. |
| `8angle` | Eight ADC12 readings, eight ADC8 readings, switch pressed. |
| `cardkb2` | Legacy key byte. |

Servos8 hex blocks follow this order: channel modes, servo angles, ADC values,
RGB, PWM, timer frequencies, UID, input levels. Keep an empty field for each
block that should use its default.

For a PaHub child, prefix the unit name with `channel=N,` where N is
0 through 5. Use the same pins as the root. Root and child arguments can
appear in either order.
