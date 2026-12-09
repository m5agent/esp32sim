# NanoC6 Zigbee leave and rejoin probe

The coordinator sketch uses M5Stack Arduino-ESP32 3.3.10-a. Pair it with the
original M5Burner Zigbee HA On/Off light For NanoC6 v1.0
(`a736daf26ca51983bf6a9bd30dd79c3148631291edf50acea1b8f29600183504`).

```sh
arduino-cli compile \
  -b m5stack:esp32:m5stack_nano_c6:PartitionScheme=zigbee_zczr,ZigbeeMode=zczr,DebugLevel=info \
  --build-path "$BUILD" tools/c6-zigbee-leave/c6_zigbee_leave
python3 tools/run-nanoc6-peers.py "$SIM" "$C6_ROM" \
  "$BUILD/c6_zigbee_leave.ino.merged.bin" "$ORIGINAL_LIGHT" "$OUT" \
  --commit "$(git rev-parse HEAD)" --seconds 27 --observe-leds \
  --debug ieee802154,wifi_mac
```

The coordinator checks its own eFuse, radio-register and stack addresses and
queries the light's IEEE address over ZDO. It sends On, Off and On before a
management leave request with rejoin enabled. It queries the light again
before sending the final Off. Check both IEEE responses, the light's
`ZDO Leave (0x3), status: ESP_OK`, and the GPIO20 WS2812 transitions. The raw
debug and Cooja files include emulated addresses and frame contents.
