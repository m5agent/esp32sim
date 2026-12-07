//! The Bluetooth LE controller's single-block AES engine (`0x600A9400`).
//!
//! Undocumented in the C6 TRM: the BLE link-layer controller sits outside the published
//! peripheral map. This register contract comes from the controller itself. `r_ble_hw_encrypt_block`
//! in the shipped BLE library (`components/bt/controller/lib_esp32c6`, asserted as `bt.c:451` when
//! the block never completes) writes, in this order:
//!
//! ```text
//! +0x10..+0x1c  key, four words little-endian
//! +0x08  mode, 1 = AES-128 ECB
//! +0x0c  length, 0x10 bytes
//! +0xb8  DMA enable, bits 0 and 1 (source and destination)
//! +0x20  source pointer
//! +0x24  destination pointer
//! +0x04  start, then polls +0xc4 until it is non-zero (16 M iterations) and asserts when it never is
//! ```
//!
//! All offsets are relative to `0x600A9400`, inside the modem window (IDF v5.5.4
//! `components/soc/esp32c6/include/modem/reg_base.h` puts MODEM_SYSCON at `0x600A9800`, so
//! `0x400`..`0x4FF` is not its register space). Bluetooth's `e(k, p)` security function is AES-128
//! encryption of one block under the session key (`Core` Vol 3 Part H 2.2.1), so the data path is
//! the FIPS-197 primitive over a 16-byte DMA read/write.
//!
//! The engine reports completion only for the transaction it supports (ECB, one 16-byte block,
//! both DMA directions enabled). Any other mode leaves `DONE` clear, as the hardware does: the
//! controller then takes its own assert path instead of being handed a result.
use esp_periph::{Device, RegRam, WriteEffect};

const START: u32 = 0x04;
const MODE: u32 = 0x08;
const LENGTH: u32 = 0x0c;
const KEY: u32 = 0x10;
const SOURCE: u32 = 0x20;
const DESTINATION: u32 = 0x24;
const DMA_ENABLE: u32 = 0xb8;
/// The register the controller polls: non-zero means the block is in memory.
const DONE: u32 = 0xc4;

/// `MODE` value for AES-128 encryption, the only transaction the controller issues.
const MODE_AES128_ECB: u32 = 1;
/// Both the source and destination DMA directions.
const DMA_BOTH: u32 = 3;

pub struct BleAes {
    key: [u32; 4],
    mode: u32,
    length: u32,
    source: u32,
    destination: u32,
    dma_enable: u32,
    done: u32,
    /// A supported transaction was started and the bus still has to move the bytes.
    pub pending: bool,
    ram: RegRam,
}
impl Default for BleAes { fn default() -> Self { Self::new() } }
impl BleAes {
    pub fn new() -> Self {
        BleAes { key: [0; 4], mode: 0, length: 0, source: 0, destination: 0, dma_enable: 0, done: 0, pending: false, ram: RegRam::new() }
    }
    /// The key as the cipher takes it: the four registers in memory order.
    pub fn key_bytes(&self) -> [u8; 16] {
        let mut k = [0u8; 16];
        for (i, w) in self.key.iter().enumerate() { k[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes()); }
        k
    }
    pub fn source(&self) -> u32 { self.source }
    pub fn destination(&self) -> u32 { self.destination }
    pub fn done(&self) -> bool { self.done != 0 }
    /// The bus has written the result block: report completion.
    pub fn complete(&mut self) { self.done = 1; }
}
impl Device for BleAes {
    fn read(&mut self, off: u32) -> u32 {
        match off {
            START => 0, // write-only start pulse
            MODE => self.mode,
            LENGTH => self.length,
            KEY..=0x1c => self.key[((off - KEY) / 4) as usize],
            SOURCE => self.source,
            DESTINATION => self.destination,
            DMA_ENABLE => self.dma_enable,
            DONE => self.done,
            _ => self.ram.read(off),
        }
    }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect {
        match off {
            START => {
                if v & 1 != 0 {
                    self.done = 0;
                    self.pending = self.mode == MODE_AES128_ECB
                        && self.length == 16
                        && self.dma_enable & DMA_BOTH == DMA_BOTH;
                }
            }
            MODE => self.mode = v,
            LENGTH => self.length = v,
            KEY..=0x1c => self.key[((off - KEY) / 4) as usize] = v,
            SOURCE => self.source = v,
            DESTINATION => self.destination = v,
            DMA_ENABLE => self.dma_enable = v,
            DONE => {} // read-only status
            _ => { self.ram.write(off, v); }
        }
        WriteEffect::NONE
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// FIPS-197 Appendix C.1 / NIST SP 800-38A F.1.1. Bluetooth's `e(k, p)` is this primitive.
    #[test]
    fn aes_128_block_fips_197() {
        let mut d = BleAes::new();
        let key = [0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f];
        for (i, word) in key.chunks(4).enumerate() { d.write(KEY + 4 * i as u32, u32::from_le_bytes(word.try_into().unwrap())); }
        assert_eq!(d.key_bytes(), key);
        let out = esp_periph::crypto::aes_block(&d.key_bytes(), &[0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff], false);
        assert_eq!(out, [0x69, 0xc4, 0xe0, 0xd8, 0x6a, 0x7b, 0x04, 0x30, 0xd8, 0xcd, 0xb7, 0x80, 0x70, 0xb4, 0xc5, 0x5a]);
    }

    #[test]
    fn a_supported_start_requests_the_transfer_and_clears_done_first() {
        let mut d = BleAes::new();
        d.write(MODE, MODE_AES128_ECB);
        d.write(LENGTH, 16);
        d.write(DMA_ENABLE, DMA_BOTH);
        d.complete();
        d.write(START, 1);
        assert!(d.pending);
        assert!(!d.done());

        d.complete();
        d.write(START, 1);
        assert!(d.pending, "a second block starts over");
    }

    /// An unsupported mode must leave the controller polling, not hand it a block: that is the
    /// silicon behaviour the assert report exists to show.
    #[test]
    fn unsupported_transactions_never_complete() {
        for (mode, length, dma) in [(2u32, 16u32, 3u32), (MODE_AES128_ECB, 32, 3), (MODE_AES128_ECB, 16, 1), (MODE_AES128_ECB, 16, 2)] {
            let mut d = BleAes::new();
            d.write(MODE, mode);
            d.write(LENGTH, length);
            d.write(DMA_ENABLE, dma);
            d.write(START, 1);
            assert!(!d.pending, "mode {mode} length {length} dma {dma}");
            assert!(!d.done());
        }
    }
}
