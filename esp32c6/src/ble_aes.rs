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
//! ECB completion requires a 16-byte transfer and both ECB DMA directions.
//! The separate CCM register bank follows `r_ble_phy_ccm_encrypt_block`
//! in the same v5.5.5 controller and has its own completion and MIC status.
use esp_periph::{Device, RegRam, WriteEffect};
use crate::ble_ccm::{Cipher, MIC_LEN};

const START: u32 = 0x04;
const MODE: u32 = 0x08;
const LENGTH: u32 = 0x0c;
const KEY: u32 = 0x10;
const SOURCE: u32 = 0x20;
const DESTINATION: u32 = 0x24;
const DMA_ENABLE: u32 = 0xb8;
// C6 ESP-IDF v5.5.5 libble_app.a, r_ble_phy_ccm_encrypt_block.
const CCM_START: u32 = 0x28;
const CCM_RESET: u32 = 0x2c;
const CCM_CONFIG: u32 = 0x30;
const CCM_RESULT: u32 = 0x34;
const CCM_SOURCE: u32 = 0x38;
const CCM_DESTINATION: u32 = 0x3c;
const CCM_KEY: u32 = 0x40;
const CCM_COUNTER_LOW: u32 = 0x50;
const CCM_COUNTER_HIGH_IV: u32 = 0x54;
const CCM_AAD: u32 = 0x60;
const CCM_DONE: u32 = 0xc0;
const CCM_MODE: u32 = 0x12;
const CCM_DMA: u32 = 1 << 6;

pub(crate) struct CcmDma {
    pub(crate) source: u32,
    pub(crate) destination: u32,
    length: usize,
    encrypt: bool,
    cipher: Cipher,
    counter: u64,
    central_to_peripheral: bool,
    header: u8,
}

impl CcmDma {
    pub(crate) fn input_length(&self) -> usize {
        self.length + if self.encrypt { 0 } else { MIC_LEN }
    }

    pub(crate) fn peripheral_rx_counter(&self) -> Option<u64> {
        (!self.encrypt && self.central_to_peripheral).then_some(self.counter)
    }

    pub(crate) fn transform(&self, input: &[u8]) -> Option<Vec<u8>> {
        if self.encrypt {
            Some(self.cipher.seal(self.counter, self.central_to_peripheral, self.header, input))
        } else {
            self.cipher.open(self.counter, self.central_to_peripheral, self.header, input)
        }
    }
}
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
    pub(crate) ccm_pending: bool,
    ccm_done: bool,
    ccm_result: u32,
    ram: RegRam,
}
impl Default for BleAes { fn default() -> Self { Self::new() } }
impl BleAes {
    pub fn new() -> Self {
        BleAes { key: [0; 4], mode: 0, length: 0, source: 0, destination: 0, dma_enable: 0, done: 0, pending: false, ccm_pending: false, ccm_done: false, ccm_result: 0, ram: RegRam::new() }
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
    pub(crate) fn ccm_transaction(&mut self) -> CcmDma {
        self.ccm_pending = false;
        let config = self.ram.read(CCM_CONFIG);
        let key = std::array::from_fn(|i| self.ram.read(CCM_KEY + (i as u32 / 4) * 4).to_le_bytes()[i % 4]);
        let counter_high_iv = self.ram.read(CCM_COUNTER_HIGH_IV);
        let tail = self.ram.read(CCM_COUNTER_HIGH_IV + 4).to_le_bytes();
        let iv_head = counter_high_iv.to_le_bytes();
        let iv = [iv_head[1], iv_head[2], iv_head[3], tail[0], tail[1], tail[2], tail[3],
                  self.ram.read(CCM_COUNTER_HIGH_IV + 8) as u8];
        CcmDma {
            source: self.ram.read(CCM_SOURCE),
            destination: self.ram.read(CCM_DESTINATION),
            length: ((config >> 12) & 0xff) as usize,
            encrypt: config & 1 == 0,
            cipher: Cipher { key, iv },
            counter: (u64::from(counter_high_iv & 0x7f) << 32) | u64::from(self.ram.read(CCM_COUNTER_LOW)),
            central_to_peripheral: counter_high_iv & 0x80 != 0,
            header: self.ram.read(CCM_AAD) as u8,
        }
    }

    pub(crate) fn ccm_complete(&mut self, authenticated: bool) {
        self.ccm_result = if authenticated { 1 } else { 0 };
        self.ccm_done = true;
    }

    /// The bus has written the result block: report completion.
    pub fn complete(&mut self) { self.done = 1; }
}
impl Device for BleAes {
    fn read(&mut self, off: u32) -> u32 {
        match off {
            START | CCM_START | CCM_RESET => 0, // write-only pulses
            CCM_DONE => u32::from(self.ccm_done),
            CCM_RESULT => self.ccm_result,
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
                    self.ccm_pending = false;
                    self.pending = self.mode == MODE_AES128_ECB
                        && self.length == 16
                        && self.dma_enable & DMA_BOTH == DMA_BOTH;
                }
            }
            CCM_START if v & 1 != 0 => {
                self.ccm_done = false;
                self.ccm_result = 0;
                let config = self.ram.read(CCM_CONFIG);
                self.ccm_pending = config & 0xfff & !1 == CCM_MODE && self.dma_enable & CCM_DMA != 0;
                self.pending = self.ccm_pending;
            }
            CCM_RESET if v & 1 != 0 => {
                if self.ccm_pending { self.pending = false; }
                self.ccm_pending = false;
                self.ccm_done = false;
                self.ccm_result = 0;
            }
            CCM_START | CCM_RESET | CCM_DONE | CCM_RESULT => {}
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
