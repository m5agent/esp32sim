//! P4 MIPI-DSI DBI packet transport and DPI bridge.
//!
//! Register layouts: ESP-IDF v5.4.1 soc/esp32p4/register/soc/{reg_base,
//! mipi_dsi_host_reg,mipi_dsi_bridge_reg,dw_gdma_reg}.h, checked with the
//! Arduino 3.2.5 headers (idf-release_v5.4-858a988d-v1). Both v5.4.1
//! and v5.5.4 esp_lcd/dsi/esp_lcd_panel_dpi.c use DW-GDMA linked lists
//! for scanout and DMA2D only for the optional application blit.
use esp_periph::{Device, RegRam, WriteEffect};
use esp_soc::BoardModel;
use std::collections::VecDeque;

use crate::periph::CPU_HZ;

pub const HOST_BLOCK: u32 = 0x500a0;
const MAX_FRAME_BYTES: usize = 4 * 1024 * 1024;

// ESP-IDF v5.5.5 soc/esp32p4/register/hw_ver{1,3}/soc/mipi_dsi_host_reg.h.
const BTA_EN: u32 = 1 << 2;
const RX_EMPTY: u32 = 1 << 4;
const RX_FULL: u32 = 1 << 5;
const RD_BUSY: u32 = 1 << 6;
const TO_LP_RX: u32 = 1 << 1;
const GEN_CMD_WR_ERR: u32 = 1 << 8;
const GEN_PLD_RD_ERR: u32 = 1 << 11;
const GEN_PLD_RECEV_ERR: u32 = 1 << 12;
// Bound the model to one maximum-sized DSI long payload. The physical FIFO
// depth and streaming timing are not modeled.
const RX_WORDS: usize = 65536 / 4;
// Tab5's ILI9881C and ST7123 run at 1040 Mbps (M5GFX 0.2.30 M5GFX.cpp).
// Use the nominal byte clock for digital timeout accounting; no PHY timing.
const LANE_BYTE_HZ: u64 = 1_040_000_000 / 8;

struct ReadTransfer {
    due: Option<u64>,
    data: Vec<u8>,
}

#[derive(Default)]
pub struct Dsi {
    host: RegRam,
    bridge: RegRam,
    tx: Vec<u8>,
    rx: VecDeque<(u32, usize)>,
    receiving: Option<ReadTransfer>,
    host_errors: u32,
    header: Option<u32>,
    max_return: [u16; 4],
    bridge_raw: u32,
    debug: bool,
    traced_status: Option<u32>,
}
impl Dsi {
    pub fn deliver(&mut self, board: &mut dyn BoardModel, now: u64) {
        if self.receiving.is_some() { return; }
        let Some(header) = self.header.take() else { return };
        let [id, lo, hi, _] = header.to_le_bytes();
        let channel = id >> 6;
        let dtype = id & 63;
        let arg = [lo, hi];
        let count = u16::from_le_bytes(arg) as usize;
        // MIPI data types as used in IDF v5.4.1 hal/mipi_dsi_hal.c.
        let short = match dtype { 0x03 | 0x04 => 0, 0x13 | 0x14 | 0x05 | 0x06 => 1, _ => 2 };
        match dtype {
            0x37 => {
                self.max_return[channel as usize] = count as u16;
                if self.debug { eprintln!("[dsi] GEN_HDR W {header:#010x} set maximum return size vc={channel} bytes={count}"); }
            }
            0x04 | 0x14 | 0x24 | 0x06 => self.start_read(board, now, header, channel, dtype, &arg[..short]),
            0x03 | 0x13 | 0x23 | 0x05 | 0x15 => board.dsi_write(channel, dtype, &arg[..short]),
            0x29 | 0x39 => {
                if count <= self.tx.len() {
                    let data = &self.tx[..count];
                    if self.debug && matches!(data, [0xff, 0x98, 0x81, _] | [0x60, 0x71, 0x23, _]) {
                        eprintln!("[dsi] GEN_HDR W {header:#010x} panel command {:02x?}", data);
                    }
                    board.dsi_write(channel, dtype, data);
                }
                self.tx.clear();
            }
            _ => {}
        }
    }

    fn start_read(&mut self, board: &mut dyn BoardModel, now: u64, header: u32, channel: u8, dtype: u8, request: &[u8]) {
        let bta = self.host.read(0x2c) & BTA_EN != 0;
        let rx_channel = (self.host.read(0x30) & 3) as u8;
        let len = self.max_return[channel as usize].max(1) as usize;
        if self.debug {
            eprintln!("[dsi] GEN_HDR W {header:#010x} BTA={} GEN_VCID_RX={rx_channel} max_return={len}", u8::from(bta));
        }
        if !bta { return; }

        let mut data = board.dsi_read(channel, dtype, request, len);
        if channel != rx_channel { data.clear(); }
        data.truncate(len);
        if self.debug {
            let cmd = request.first().copied().unwrap_or(0);
            eprintln!("[dsi] read vc={channel} dt={dtype:#04x} cmd={cmd:#04x}: {:02x?}", data);
        }
        let divider = (self.host.read(0x08) >> 8 & 0xff) as u64;
        let timeout_ticks = u64::from(self.host.read(0x78) & 0xffff) * divider;
        // TRM v1.0 §44.8.2: LP reception uses LPRX_TO_CNT × TO_CLK_DIVISION.
        // LP_RD_TO_CNT and BTA_TO_CNT are link quiet times, not error timers.
        let due = if data.is_empty() {
            (timeout_ticks != 0).then(|| now + (timeout_ticks * CPU_HZ).div_ceil(LANE_BYTE_HZ))
        } else {
            // A successful turnaround takes one modeled timeout-clock period.
            Some(now + (divider.max(1) * CPU_HZ).div_ceil(LANE_BYTE_HZ))
        };
        self.receiving = Some(ReadTransfer { due, data });
        if self.debug {
            eprintln!("[dsi] CMD_PKT_STATUS {:#010x} (read pending)", self.command_status());
        }
    }

    pub fn next_deadline(&self) -> Option<u64> {
        self.receiving.as_ref()?.due
    }

    /// Finish a read at its virtual deadline. Returns whether the host IRQ rose.
    pub fn advance(&mut self, board: &mut dyn BoardModel, now: u64) -> bool {
        if self.next_deadline().is_none_or(|due| due > now) { return false; }
        let Some(ReadTransfer { data, .. }) = self.receiving.take() else { return false };
        let before = self.host_irq();
        if data.is_empty() {
            self.host_errors |= TO_LP_RX;
            if self.debug { eprintln!("[dsi] INT_ST1 TO_LP_RX"); }
        } else {
            for chunk in data.chunks(4) {
                if self.rx.len() == RX_WORDS {
                    self.host_errors |= GEN_PLD_RECEV_ERR;
                    break;
                }
                let mut word = [0; 4];
                word[..chunk.len()].copy_from_slice(chunk);
                self.rx.push_back((u32::from_le_bytes(word), chunk.len()));
            }
            if self.debug {
                eprintln!("[dsi] CMD_PKT_STATUS {:#010x} (RX complete) payload={:02x?}", self.command_status(), data);
            }
        }
        self.deliver(board, now);
        before != self.host_irq()
    }

    pub fn host_irq(&self) -> bool { self.host_errors & !self.host.read(0xc8) != 0 }

    fn command_status(&self) -> u32 {
        (1 << 18) | (1 << 16) | (if self.header.is_some() { 2 } else { 1 }) |
            (u32::from(self.tx.is_empty()) << 2) | (u32::from(self.tx.len() == 65536) << 3) |
            (if self.rx.is_empty() { RX_EMPTY } else if self.rx.len() == RX_WORDS { RX_FULL } else { 0 }) |
            (if self.receiving.is_some() { RD_BUSY } else { 0 })
    }

    pub fn video(&self) -> Option<(u32, u32, usize)> {
        if self.host.read(0x04) & 1 == 0 || self.host.read(0x34) & 1 != 0 ||
            self.bridge.read(0x04) & 1 == 0 || self.bridge.read(0x40) & 1 == 0 { return None; }
        let w = self.bridge.read(0x38) >> 16 & 0xfff;
        let h = self.bridge.read(0x30) >> 16 & 0xfff;
        // mipi_dsi_host_ll.h: DPI color coding (16-bit or 24-bit packed).
        let bpp = match self.host.read(0x10) & 15 { 0..=2 => 2, 5 => 3, _ => return None };
        let bytes = w as usize * h as usize * bpp;
        (bytes > 0 && bytes <= MAX_FRAME_BYTES).then_some((w, h, bpp))
    }

    pub fn vsync(&mut self) { self.bridge_raw |= 1 << 1; }
}
impl Device for Dsi {
    fn read(&mut self, off: u32) -> u32 {
        match off {
            0x70 => {
                let Some((word, bytes)) = self.rx.pop_front() else {
                    self.host_errors |= GEN_PLD_RD_ERR;
                    return 0;
                };
                if self.debug {
                    eprintln!("[dsi] GEN_PLD_DATA R RX FIFO pop: bytes={bytes} word={word:#010x} status={:#010x}", self.command_status());
                }
                word
            }
            0x74 => {
                let status = self.command_status();
                if self.debug && self.traced_status != Some(status) {
                    self.traced_status = Some(status);
                    eprintln!("[dsi] CMD_PKT_STATUS R {status:#010x}");
                }
                status
            }
            0xc0 => std::mem::take(&mut self.host_errors), // INT_ST1 is clear-on-read (TRM §44.4.2.4).
            0xb0 => if self.host.read(0xa0) & 3 == 3 { 0x1bd } else { 0 }, // locked, lanes in LP stop state
            0x858 => self.bridge_raw,
            0x85c => self.bridge_raw & self.bridge.read(0x50),
            0x800.. => self.bridge.read(off - 0x800),
            _ => self.host.read(off),
        }
    }
    fn write(&mut self, off: u32, value: u32) -> WriteEffect {
        match off {
            0x04 => {
                self.host.write(off, value);
                if value & 1 == 0 {
                    self.tx.clear();
                    self.rx.clear();
                    self.header = None;
                    self.receiving = None;
                    self.host_errors = 0;
                    self.traced_status = None;
                    self.max_return = [0; 4];
                }
            }
            0x6c if self.header.is_some() => self.host_errors |= GEN_CMD_WR_ERR,
            0x6c => {
                self.host.write(off, value & 0xff_ffff);
                if self.host.read(0x04) & 1 != 0 { self.header = Some(value); }
            }
            0x70 if self.tx.len() < 65536 => self.tx.extend(value.to_le_bytes()),
            0x70 | 0x74 | 0xb0 | 0xc0 => {}
            0x854 => self.bridge_raw &= !value,
            0x858 | 0x85c => {}
            0x800.. => self.bridge.write(off - 0x800, value),
            _ => self.host.write(off, value),
        }
        WriteEffect::NONE
    }
    fn irq_sources(&self) -> u64 {
        u64::from(self.bridge_raw & self.bridge.read(0x50) != 0) | (u64::from(self.host_irq()) << 1)
    }
    fn debug(&mut self, on: bool) { self.debug = on; }
}
