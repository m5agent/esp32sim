use emu_core::bus::{Bus, Fault};
use esp_soc::{Soc, SocBus};
use esp32c61::{C61, Machine};

fn machine(psram: usize) -> Machine { esp32c61::machine([2, 0, 0, 0, 0, 0x61], 16 << 20, psram) }

#[test]
fn c61_boot_header_checks_chip_and_revision() {
    let mut header = [0; 24];
    header[0] = 0xe9;
    header[12] = 20;
    header[15..17].copy_from_slice(&100u16.to_le_bytes());
    header[17..19].copy_from_slice(&199u16.to_le_bytes());
    assert!(C61::check_image(&header).is_ok());
    header[15..17].copy_from_slice(&101u16.to_le_bytes());
    assert!(C61::check_image(&header).is_err());
    header[12] = 13;
    assert!(C61::check_image(&header).is_err());
}

#[test]
fn c61_mmu_flash_and_psram_do_not_alias() {
    let mut m = machine(8 << 20);
    m.bus.write_flash(0, &[1, 2, 3, 4]).unwrap();
    assert!(matches!(m.bus.read32(0x4200_0000), Err(Fault::Unmapped)));
    // The same physical page number addresses independent Flash and PSRAM arrays.
    m.bus.write32(0x6000_237c, 0x400).unwrap();
    m.bus.write32(0x6000_2380, 1).unwrap();
    m.bus.write32(0x6000_237c, 0x600).unwrap();
    m.bus.write32(0x4201_0000, 0xdead_beef).unwrap();
    assert_eq!(m.bus.read32(0x4200_0000), Ok(0x0403_0201));
    assert_eq!(m.bus.read32(0x4201_0000), Ok(0xdead_beef));
    assert_eq!(m.bus.write8(0x4200_0000, 0), Err(Fault::Prohibited));

    // Physical page 127 is the last 64 KiB of an HR8; page 128 must fault.
    m.bus.write32(0x6000_237c, 0x600 | 127).unwrap();
    m.bus.write8(0x4201_ffff, 0xa5).unwrap();
    assert_eq!(m.bus.read8(0x4201_ffff), Ok(0xa5));
    m.bus.write32(0x6000_237c, 0x600 | 128).unwrap();
    assert_eq!(m.bus.read8(0x4201_0000), Err(Fault::Unmapped));
    assert_eq!(m.bus.read8(0x4085_0000), Err(Fault::Unmapped));
}

#[test]
fn c61_software_interrupt_routes_clic_id_and_clears() {
    let mut m = machine(0);
    m.bus.write32(0x6001_004c, 19).unwrap(); // source 19 -> CLIC ID 19 (CPU line 3)
    m.bus.write8(0x2080_104d, 1).unwrap();
    m.bus.write8(0x2080_104f, 0x40).unwrap();
    m.bus.write32(0x600c_5090, 1).unwrap();
    m.bus.refresh_irq();
    let mut irq = [None];
    C61::irqs(&m.bus, &mut irq);
    assert_eq!(irq[0].map(|raw| raw & 31), Some(3));
    m.bus.write32(0x600c_5090, 0).unwrap();
    m.bus.refresh_irq();
    C61::irqs(&m.bus, &mut irq);
    assert_eq!(irq, [None]);
}
