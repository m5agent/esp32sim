//! The BLE controller's AES engine at 0x600A9400, driven exactly as the controller library does:
//! key, mode, length, DMA enable, source, destination, start, then poll `DONE`.
use emu_core::Bus;
use esp32c6::bus::{SocBus, SRAM_LOW as RAM};

const BLE_AES: u32 = 0x600a_9400;
const SRC: u32 = RAM + 0x100;
const DST: u32 = RAM + 0x200;

fn bus_with_plaintext(plaintext: [u8; 16]) -> SocBus {
    let mut bus = SocBus::new(4 << 20, [0; 6]);
    for (i, b) in plaintext.iter().enumerate() { bus.write8(SRC + i as u32, *b).unwrap(); }
    bus
}

/// The write order `r_ble_hw_encrypt_block` uses, then the poll it performs on +0xc4.
fn encrypt(bus: &mut SocBus, key: [u8; 16]) {
    for (i, word) in key.chunks(4).enumerate() {
        bus.write32(BLE_AES + 0x10 + 4 * i as u32, u32::from_le_bytes(word.try_into().unwrap())).unwrap();
    }
    bus.write32(BLE_AES + 0x08, 1).unwrap();                 // MODE: AES-128 ECB
    bus.write32(BLE_AES + 0x0c, 16).unwrap();                // LENGTH
    let dma = bus.read32(BLE_AES + 0xb8).unwrap();
    bus.write32(BLE_AES + 0xb8, dma | 3).unwrap();           // DMA enable, both directions
    bus.write32(BLE_AES + 0x20, SRC).unwrap();               // SOURCE
    bus.write32(BLE_AES + 0x24, DST).unwrap();               // DESTINATION
    bus.write32(BLE_AES + 0x04, 1).unwrap();                 // START
}

fn dst(bus: &mut SocBus) -> [u8; 16] {
    let mut out = [0u8; 16];
    for (i, b) in out.iter_mut().enumerate() { *b = bus.read8(DST + i as u32).unwrap(); }
    out
}

/// FIPS-197 Appendix C.1, which is also what Bluetooth's `e(k, p)` evaluates to.
#[test]
fn one_block_reaches_destination_and_reports_done() {
    let plaintext = [0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff];
    let key = [0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f];
    let mut bus = bus_with_plaintext(plaintext);
    encrypt(&mut bus, key);
    assert_eq!(bus.read32(BLE_AES + 0xc4).unwrap(), 1, "the register the controller polls");
    assert_eq!(dst(&mut bus), [0x69, 0xc4, 0xe0, 0xd8, 0x6a, 0x7b, 0x04, 0x30, 0xd8, 0xcd, 0xb7, 0x80, 0x70, 0xb4, 0xc5, 0x5a]);
    assert_eq!(&bus.sram[(SRC - RAM) as usize..(SRC - RAM) as usize + 16], &plaintext, "the source block is left alone");
}

/// NIST SP 800-38A F.1.1 ECB-AES128, second block: a second key and byte order that would not fall
/// out of the first vector.
#[test]
fn a_second_vector_with_another_key() {
    let plaintext = [0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96, 0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93, 0x17, 0x2a];
    let key = [0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6, 0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c];
    let mut bus = bus_with_plaintext(plaintext);
    encrypt(&mut bus, key);
    assert_eq!(dst(&mut bus), [0x3a, 0xd7, 0x7b, 0xb4, 0x0d, 0x7a, 0x36, 0x60, 0xa8, 0x9e, 0xca, 0xf3, 0x24, 0x66, 0xef, 0x97]);
}

/// A transaction the engine does not support leaves `DONE` clear: the controller then takes its own
/// assert path rather than being handed a result the hardware would never produce.
#[test]
fn an_unsupported_mode_never_sets_done() {
    let mut bus = bus_with_plaintext([0x11; 16]);
    bus.write32(BLE_AES + 0x08, 4).unwrap(); // AES-128 decrypt, not issued by the controller
    bus.write32(BLE_AES + 0x0c, 16).unwrap();
    bus.write32(BLE_AES + 0xb8, 3).unwrap();
    bus.write32(BLE_AES + 0x20, SRC).unwrap();
    bus.write32(BLE_AES + 0x24, DST).unwrap();
    bus.write32(BLE_AES + 0x04, 1).unwrap();
    assert_eq!(bus.read32(BLE_AES + 0xc4).unwrap(), 0);
    assert_eq!(dst(&mut bus), [0; 16]);
}

/// A source outside HP SRAM is a failed DMA on silicon too: no completion, no destination write.
#[test]
fn a_source_outside_sram_never_completes() {
    let mut bus = bus_with_plaintext([0x22; 16]);
    bus.write32(BLE_AES + 0x08, 1).unwrap();
    bus.write32(BLE_AES + 0x0c, 16).unwrap();
    bus.write32(BLE_AES + 0xb8, 3).unwrap();
    bus.write32(BLE_AES + 0x20, 0x5000_0000).unwrap(); // LP SRAM is not this engine's data path
    bus.write32(BLE_AES + 0x24, DST).unwrap();
    bus.write32(BLE_AES + 0x04, 1).unwrap();
    assert_eq!(bus.read32(BLE_AES + 0xc4).unwrap(), 0);
    assert_eq!(dst(&mut bus), [0; 16]);
}

fn hex16(s: &str) -> [u8; 16] {
    let mut out = [0u8; 16];
    for (i, b) in out.iter_mut().enumerate() { *b = u8::from_str_radix(&s[2 * i..2 * i + 2], 16).unwrap(); }
    out
}

/// `r_swap_buf(dst, src, 16)`: copy the source forward into the destination backward.
fn swap_buf(src: [u8; 16]) -> [u8; 16] {
    let mut out = src;
    out.reverse();
    out
}

/// Bluetooth Core Vol 3 Part H, Appendix D `e()` sample, through the byte order the controller
/// library actually uses. `ble_ll_hci_le_encrypt` carries each 128-bit value least significant
/// octet first (HCI order), calls `r_swap_buf` on the key and plaintext, runs the block, and calls
/// `r_swap_buf` again on the result. After the first swap the block's SRAM holds the
/// memory-order block, so the engine's AES input is the specification's byte string.
#[test]
fn core_spec_e_sample_through_the_hci_byte_order() {
    let key = hex16("4c68384139f574d836bcf34e9dfb01bf");
    let plaintext = hex16("0213243546576879acbdcedfe0f10213");
    let ciphertext = hex16("99ad1b5226a37e3e058e3b8e27c2c666");

    let hci_key = swap_buf(key);
    let hci_plaintext = swap_buf(plaintext);
    let block_key = swap_buf(hci_key);            // what the block receives after the first swap
    let block_plaintext = swap_buf(hci_plaintext);
    assert_eq!((block_key, block_plaintext), (key, plaintext));

    // Without that first swap the block would be handed HCI order and produce another block.
    assert_ne!(bus_output(hci_plaintext, hci_key), ciphertext);

    let mut bus = bus_with_plaintext(block_plaintext);
    encrypt(&mut bus, block_key);
    assert_eq!(dst(&mut bus), ciphertext, "the block's memory-order result");
    assert_eq!(swap_buf(dst(&mut bus)), swap_buf(ciphertext), "the HCI event after the second swap");
}

fn bus_output(plaintext: [u8; 16], key: [u8; 16]) -> [u8; 16] {
    let mut bus = bus_with_plaintext(plaintext);
    encrypt(&mut bus, key);
    dst(&mut bus)
}

/// The device is mounted inside the modem block without covering MODEM_SYSCON's own registers,
/// which start at 0x600A9800.
#[test]
fn neighbour_registers_still_read_back_as_written() {
    let mut bus = SocBus::new(4 << 20, [0; 6]);
    bus.write32(0x600a_9804, 0xffff_ffff).unwrap();
    assert_eq!(bus.read32(0x600a_9804).unwrap(), 0xffff_ffff);
}

/// Same DMA register writes as r_ble_phy_ccm_encrypt_block (IDF v5.5.5).
/// This operates across two AES blocks and uses unaligned RX payload storage.
#[test]
fn link_ccm_dma_authenticates_before_publishing_plaintext() {
    const PLAIN: &[u8] = b"BLE link data over two blocks";
    let encrypted = esp_soc::web::hex_decode(
        "9906900323308d66de6d60eddf582090df97b90e0e2020e5324c87f3b878258649",
    ).unwrap();
    let mut bus = SocBus::new(4 << 20, [0; 6]);
    for (i, byte) in encrypted.iter().enumerate() {
        bus.write8(SRC + 2 + i as u32, *byte).unwrap();
    }
    for (offset, value) in [
        (0x30, (PLAIN.len() as u32) << 12 | 0x13),
        (0x38, SRC + 2),
        (0x3c, DST),
        (0x40, 0x0302_0100),
        (0x44, 0x0706_0504),
        (0x48, 0x0b0a_0908),
        (0x4c, 0x0f0e_0d0c),
        (0x50, 0x0033_2211),
        (0x54, 0xa2a1_a080),
        (0x58, 0xa6a5_a4a3),
        (0x5c, 0x0000_00a7),
        (0x60, 2),
        (0xb8, 64),
        (0x28, 1),
    ] {
        bus.write32(BLE_AES + offset, value).unwrap();
    }
    assert_eq!(bus.read32(BLE_AES + 0xc0).unwrap(), 1);
    assert_eq!(bus.read32(BLE_AES + 0x34).unwrap(), 1);
    let start = (DST - RAM) as usize;
    assert_eq!(&bus.sram[start..start + PLAIN.len()], PLAIN);

    bus.sram[start..start + PLAIN.len()].fill(0xa5);
    bus.write32(BLE_AES + 0x40, 0x0302_01ff).unwrap();
    bus.write32(BLE_AES + 0x28, 1).unwrap();
    assert_eq!(bus.read32(BLE_AES + 0xc0).unwrap(), 1);
    assert_eq!(bus.read32(BLE_AES + 0x34).unwrap(), 0);
    assert_eq!(&bus.sram[start..start + PLAIN.len()], &[0xa5; PLAIN.len()]);
    assert_eq!(bus.read32(BLE_AES + 0xc4).unwrap(), 0);
}
