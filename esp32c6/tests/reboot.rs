use emu_core::Bus as _;
use esp32c6::bus::{LP_SRAM_LOW, SRAM_LOW};
use esp_periph::{RST_POWERON, RST_RTCWDT_RTC, RST_RTCWDT_SYS, RST_SW_CPU, RST_SW_SYS};
use esp_soc::{DebugFlags, SocBus as _};

#[test]
fn c6_reset_preserves_sram_except_at_power_on() {
    // ESP-IDF v5.5.5 components/soc/esp32c6/register/soc/lp_aon_reg.h: LP_AON_STORE7.
    const STORE7: u32 = 0x600b_101c;
    const COOKIE: u32 = 0x1234_abcd;
    for cause in [RST_SW_CPU, RST_SW_SYS, RST_RTCWDT_SYS, RST_RTCWDT_RTC, RST_POWERON] {
        let mut m = esp32c6::machine([0; 6], 4 << 20);
        let hp_last = SRAM_LOW + m.bus.sram.len() as u32 - 4;
        let lp_last = LP_SRAM_LOW + m.bus.lp_sram.len() as u32 - 4;
        let addresses = [SRAM_LOW, hp_last, LP_SRAM_LOW, lp_last];
        for address in addresses { m.bus.write32(address, COOKIE).unwrap(); }
        let pages = addresses.map(|address| m.bus.code_page(address) as usize);
        let versions = pages.map(|page| m.bus.page_versions()[page]);
        m.bus.write32(STORE7, COOKIE).unwrap();
        m.bus.tick(10_000);
        let slow_ticks = m.bus.periph.lpsys.slow_ticks;
        assert_ne!(slow_ticks, 0);
        m.write_flash(0x8000, &[0x5a]).unwrap();
        m.bus.request_reset(cause);
        assert_eq!(m.reboot(), cause);
        let cold = cause == RST_POWERON;
        let lp_reset = cold || cause == RST_RTCWDT_RTC;
        for (address, (page, version)) in addresses.into_iter().zip(pages.into_iter().zip(versions)) {
            assert_eq!(m.bus.read32(address).unwrap(), if cold { 0 } else { COOKIE }, "cause={cause:#x}, address={address:#x}");
            assert_eq!(m.bus.page_versions()[page] != version, cold, "SRAM code version");
        }
        assert_eq!(m.bus.read32(STORE7).unwrap(), if lp_reset { 0 } else { COOKIE });
        assert_eq!(m.bus.periph.lpsys.slow_ticks, if lp_reset { 0 } else { slow_ticks });
        assert_eq!(m.bus.flash[0x8000], 0x5a);
    }
}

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
