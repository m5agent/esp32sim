# C6 BLE RTC capture and clock load

Virtual-device validation. The ESP32-C6 model clocks the BLE RTC at 100 kHz.
The Tab5 sidecar selected the modem clock's XTAL path with
`MODEM_LPCON_LP_TIMER_CONF_REG=0x44`. For C6 ECO1 the controller configures
the 500 kHz workaround source and divides it by five.
[Clock selection in ESP-IDF v5.5.5](https://github.com/espressif/esp-idf/blob/b774170ff46c393eeb5e495ea37936038d3f4f4f/components/bt/controller/esp32c6/bt.c#L650)
· [ESP32-C6 TRM, low-power clock gating](https://documentation.espressif.com/esp32-c6_technical_reference_manual_en.pdf#page=425).

The controller records the next RTC tick before calling the sleep callback.
A MODEM ETM channel captures the MAC counter on that same edge. The driver
reads the capture after the callback has disabled the PHY. In the baseline
the register kept returning the live MAC time. After waking, the controller
added the elapsed RTC ticks to that newer MAC value. The reset accumulated
roughly 0.34 ms per connection interval. The wake sequence uses another
MODEM ETM channel to apply the preset when the RTC synchronization comparison
fires. The guest programs this comparison after requesting the MAC load.

A 12 s guest trace measured the MAC anchor advance against the projected live
counter. Across 49 sleep intervals of 27.00–29.00 ms the advance was
322–331 µs (median 328 µs). Across 122 intervals of 55.36–65.39 ms it was
321–335 µs (median 328 µs). The capture error is independent of the time
asleep. In those samples the guest acknowledged the RTC expiry IRQ 0.8 µs
after the emulated compare edge. The first connection comparison loaded the
MAC 120 µs after the expiry edge. These are virtual timing observations.

Separate TIMG0 system RTC calibration read back 273066 XTAL cycles over
1024 RC_SLOW cycles, equivalent to about 150 kHz and a Q13.19 period
of 3495245. With a nominal 136 kHz RC oscillator the same measurement
would be about 301176 XTAL cycles and a Q13.19 period of 3855053.
The Bluetooth controller used its separate XTAL-derived 100 kHz clock.
[Clock source definitions](https://github.com/espressif/esp-idf/blob/b774170ff46c393eeb5e495ea37936038d3f4f4f/components/soc/esp32c6/include/soc/clk_tree_defs.h)
· [System RTC calibration](https://github.com/espressif/esp-idf/blob/b774170ff46c393eeb5e495ea37936038d3f4f4f/components/esp_hw_support/port/esp32c6/rtc_time.c).

## Replay

Build `esp32sim-p4` at base `8ddc8860e7532a93eb1564809084cd59e281ca47` and
at the candidate revision. Use the P4 rev0 and C6 rev0 ROMs whose SHA-256
values are `948f2c7d108d04a9c3a982f9c1c498fb17f2c4a68abc51f87782592034d7ce44`
and `788e1d38724aeb8fd974fa10c4a7b089c02627d35342ce84b9e0b12b239f3551`.
Build [the platform NimBLE probe](https://github.com/m5agent/m5stack-esp-emulator/tree/fa8b7b563f7ff2bf27f0b42907acf8cbfd3a2b60/tests/firmware/tab5_hosted_ble).
The reference probe artifact SHA-256 is
`011e18e8b3a34d887d87c9d47357fc451c9ebc4e3d038912db7d5785801ecc20`.
Use [M5Burner's official C6 sidecar](https://m5burner-cdn.m5stack.com/firmware/56f899501ecd1b536a1fd17f95634b3f.bin)
with SHA-256 `38669a215f8b290ec53bbbaeda154a77c8ab276c5deeb6beb85248e95986d554`.

```sh
cat > peer.script <<'SCRIPT'
6.0 ble connect
6.2 ble read-uuid 59462f12-9543-9999-12c8-58b459a2712d 33333333-2222-2222-1111-111100000000
SCRIPT
esp32sim-p4 --board m5stack-tab5-auto --boot rom --rom "$P4_ROM" \
  --flash-mb 16 --psram-mb 32 --flash-image "$P4_PROBE" \
  --coproc "c6:rom=$C6_ROM,flash=$C6_OFFICIAL" \
  --max-seconds 12 --no-dump --ble full --ble-observe --ble-scan --script peer.script
```

Look for `BLE modem sleep is enabled`, the C6 receive-window observations,
and `[ble-att] value=00`. Baseline missed 67 windows with no value. The
first ETM implementation kept three initial misses and read the expected
byte. The diagnostic used the original, unmodified guest images.
Physical wake latency, RF and power are NOT RUN.
