use esp_soc::DebugFlags;

#[test]
fn reboot_preserves_debug_areas() {
    for area in ["", "spi", "wifi", "mmio", "spi,wifi,mmio"] {
        let mut m = esp32c6::Machine::new([0; 6], esp32c6::bus::SocBus::new(4 << 20, [0; 6]));
        let mut debug = DebugFlags::default();
        debug.parse(area);
        m.set_debug(&debug);
        for boot in 0..3 {
            if boot != 0 { m.reboot(); }
            let p = &m.bus.periph;
            assert_eq!(m.bus.debug, debug, "area={area}, boot={boot}");
            assert_eq!(p.spi1.0.log, debug.has("spi"), "SPI: area={area}, boot={boot}");
            assert_eq!(p.wifi_mac.log, debug.has("wifi"), "Wi-Fi: area={area}, boot={boot}");
            assert_eq!(p.misc.log_all, debug.has("mmio"), "MMIO: area={area}, boot={boot}");
        }
    }
}

#[test]
fn c6_mwdt_cpu_reset_reaches_hp_core_while_idle() {
    use emu_core::Bus as _;
    use esp_soc::Stop;

    const TIMG1: u32 = 0x6000_9000;
    let mut m = esp32c6::Machine::new([0; 6], esp32c6::bus::SocBus::new(4 << 20, [0; 6]));
    m.cores[0].pc = 0x4080_0000;
    m.cores[0].waiting = true;
    m.bus.write32(0x6009_6050, (1 << 22) | (1 << 20)).unwrap();
    m.bus.write32(TIMG1 + 0x64, 0x50d8_3aa1).unwrap();
    m.bus.write32(TIMG1 + 0x4c, 1 << 16).unwrap();
    m.bus.write32(TIMG1 + 0x50, 5).unwrap();
    m.bus
        .write32(TIMG1 + 0x48, (1 << 31) | (2 << 29) | (1 << 13))
        .unwrap();
    m.max_cycles = 32;

    assert!(matches!(m.run(u64::MAX), Stop::SwReset));
    assert_eq!(m.reboot(), 0x11);
    assert_eq!(m.cores[0].pc, 0x4000_0000);
    assert!(!m.cores[0].waiting);
}
