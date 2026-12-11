//! ESP32-P4 DesignWare AXI DMA (VDMA in the TRM), shared by CSI and DSI.
//! Register offsets and channel fields: ESP-IDF 5.5, soc/dw_gdma_reg.h.
use esp_periph::{Device, RegRam, WriteEffect};
use esp_periph::sdmmc::SdmmcMemory;

pub const BLOCK: u32 = 0x50081;
const DSI_FIFO: u32 = 0x5010_5000;

pub struct DwDma {
    ram: RegRam,
    enabled: u32,
    raw: [u32; 4],
    pub due: Option<u64>,
    pub bytes: Vec<u8>,
}
impl Default for DwDma {
    fn default() -> Self {
        let mut ram = RegRam::new();
        for channel in 0..4 { ram.write(0x180 + 0x100 * channel, u32::MAX); }
        Self { ram, enabled: 0, raw: [0; 4], due: None, bytes: Vec::new() }
    }
}
impl DwDma {
    fn active(&self) -> bool { self.enabled != 0 && self.ram.read(0x10) & 1 != 0 }

    pub fn dsi_active(&self) -> bool {
        self.active() && (0..4).any(|i| self.enabled & (1 << i) != 0
            && self.ram.read(0x124 + i * 0x100) & 7 == 1)
    }

    /// CSI bridge -> memory, peripheral flow control and hardware source
    /// handshake 1. IDF's CSI driver uses a contiguous transfer (SAR/DAR/
    /// BLOCK_TS in the channel itself); DSI continues to use the LLI walker.
    /// Return the bytes committed by a completed block.
    pub fn capture(&mut self, memory: &mut impl SdmmcMemory, fifo: crate::csi::Fifo<'_>) -> Option<usize> {
        if !self.active() { return None; }
        for i in 0..4 {
            let off = 0x100 + i * 0x100;
            if self.enabled & (1 << i) == 0 || self.ram.read(off + 0x24) & 0x18f != 0x84 {
                continue;
            }
            let config = self.ram.read(off + 0x20);
            let ctl = self.ram.read(off + 0x18);
            let destination = self.ram.read(off + 8);
            let source_valid = self.ram.read(off) == crate::csi::FIFO_ADDR && self.ram.read(off + 4) == 0;
            let destination_valid = self.ram.read(off + 0x0c) == 0 && destination.is_multiple_of(8);
            // IDF v5.5.5 hal/dw_gdma_ll.h encodes the CSI driver's buffer count
            // as BLOCK_TS = source beats - 1. Bound the frame-level model's
            // writes by that capacity. The source can finish a shorter frame.
            let beats = (self.ram.read(off + 0x10) & 0x3f_ffff) as usize + 1;
            let bytes = (beats * 8).min(fifo.bytes.len());
            // IDF v5.5.5 soc/dw_gdma_reg.h: CTL1.IOC_BLKTFR gates block-done;
            // DMA transfer-done is independent of the block interrupt.
            let done = 2 | (self.ram.read(off + 0x1c) >> 26 & 1);
            let result = if !source_valid { 1 << 5 }
                else if !destination_valid { 1 << 6 }
                else if config & 15 != 0 || ctl & 0x3f50 != 0x1b10 { 1 << 13 }
                else if Self::drain_csi(memory, destination, fifo, bytes) { done }
                else { 1 << 6 };
            self.enabled &= !(1 << i);
            self.raw[i as usize] |= result;
            return (result & 2 != 0).then_some(bytes);
        }
        None
    }

    fn drain_csi(memory: &mut impl SdmmcMemory, mut addr: u32, fifo: crate::csi::Fifo<'_>, bytes: usize) -> bool {
        let mut swapped = Vec::new();
        for burst in fifo.bytes[..bytes].chunks(fifo.burst) {
            let bytes = if fifo.reverse_bytes {
                swapped.clear();
                for beat in burst.as_chunks::<8>().0 {
                    swapped.extend(beat.iter().rev().copied());
                }
                &swapped
            } else { burst };
            if memory.write(addr, bytes).is_err() { return false; }
            addr = addr.wrapping_add(bytes.len() as u32);
        }
        true
    }
    fn status(&self, channel: usize) -> u32 {
        let off = channel as u32 * 0x100 + 0x100;
        // INTSTATUS_ENABLE resets each implemented bit high. When the guest
        // writes the mask, zero is a meaningful value.
        self.raw[channel] & self.ram.read(off + 0x80)
    }
    fn signalled(&self, i: usize) -> bool { self.status(i) & self.ram.read(i as u32 * 0x100 + 0x190) != 0 }

    pub fn scan(&mut self, memory: &mut impl SdmmcMemory, expected: usize) -> bool {
        let mut frame = false;
        for channel in 0..4 {
            if self.enabled & (1 << channel) == 0 { continue; }
            let off = channel as u32 * 0x100 + 0x100;
            // CFG_HI.TT_FC = memory to peripheral, DMA flow control.
            if self.ram.read(off + 0x24) & 7 != 1 { continue; }
            let mut desc = self.ram.read(off + 0x28) & !63;
            if desc == 0 { continue; }
            self.bytes.clear();
            let mut result = 1 << 13; // invalid or unterminated LLI
            for _ in 0..64 {
                let mut data = [0; 40];
                if memory.read(desc, &mut data).is_err() { result = 1 << 9; break; }
                let words: [u32; 10] = std::array::from_fn(|i| u32::from_le_bytes(data.as_chunks::<4>().0[i]));
                let [src, 0, DSI_FIFO, 0, block, _, next, 0, ctl, hi] = words else { break };
                if hi >> 31 == 0 || ctl & (1 << 4) != 0 { break; }
                let size = (((block & 0x3f_ffff) + 1) as usize) << (ctl >> 8 & 7);
                let start = self.bytes.len();
                if size > expected - start { break; }
                self.bytes.resize(start + size, 0);
                if memory.read(src, &mut self.bytes[start..]).is_err() { result = 1 << 5; break; }
                if memory.write(desc.wrapping_add(36), &(hi & !(1 << 31)).to_le_bytes()).is_err() { result = 1 << 10; break; }
                if hi & (1 << 30) != 0 {
                    if self.bytes.len() == expected { result = 1 << 1; frame = true; }
                    break;
                }
                desc = next & !63;
                if desc == 0 { break; }
            }
            self.enabled &= !(1 << channel);
            self.raw[channel] |= result;
            if frame { break; }
        }
        frame
    }
}
impl Device for DwDma {
    fn read(&mut self, off: u32) -> u32 {
        match off {
            0x18 => self.enabled,
            0x30 => (0..4).fold(0, |mask, i| mask | (u32::from(self.status(i) != 0) << i)),
            0x58 => 0, // reset completes immediately
            0x188..=0x488 if off & 255 == 0x88 => self.status(((off - 0x188) / 256) as usize),
            _ => self.ram.read(off),
        }
    }
    fn write(&mut self, off: u32, value: u32) -> WriteEffect {
        match off {
            0x18 => {
                let write_mask = value >> 8 & 15;
                self.enabled = (self.enabled & !write_mask) | (value & write_mask);
            }
            0x58 if value & 1 != 0 => *self = Self::default(),
            0x198..=0x498 if off & 255 == 0x98 => self.raw[((off - 0x198) / 256) as usize] &= !value,
            _ => self.ram.write(off, value),
        }
        WriteEffect::NONE
    }
    fn irq_sources(&self) -> u64 { u64::from(self.ram.read(0x10) & 2 != 0 && (0..4).any(|i| self.signalled(i))) }
}
