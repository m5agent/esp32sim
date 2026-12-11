//! ESP32-P4 CSI host and CSI bridge, at a digital frame boundary.
//! ESP32-P4 rev 1.3 TRM chapters 34 and 38; ESP-IDF 5.5 mipi_csi_hal.c.
use esp_periph::{
    device::{Device, WriteEffect},
    regram::RegRam,
};
use esp_soc::camera::CsiFrame;

pub const BLOCK: u32 = 0x5009f;
pub const FIFO_ADDR: u32 = 0x5010_4000;
const BRIDGE: u32 = 0x800;
const FRAME_PERIOD: u64 = crate::periph::CPU_HZ / 30;
const ROWS_GREATER: u32 = 1;
const ROWS_LESS: u32 = 2;
const DISCARD: u32 = 1 << 2;
const BUFFER_OVERRUN: u32 = 1 << 3;
const BRIDGE_IRQS: u32 = 0x3f;

#[derive(Default)]
pub struct Csi {
    host: RegRam,
    bridge: RegRam,
    raw: u32,
    bus_clocks: u32,
    reset: u32,
    pub due: Option<u64>,
    pub frames: u64,
    debug: bool,
}

impl Csi {
    pub fn new() -> Self {
        let mut csi = Self::default();
        csi.reset_host();
        csi.reset_bridge();
        csi
    }

    fn reset_host(&mut self) {
        self.host.regs.fill(0);
        self.host.write(0x04, 1); // two lanes by default
        self.host.write(0x50, 1); // PHY_TESTCLR
    }

    fn reset_bridge(&mut self) {
        self.bridge.regs.fill(0);
        for (off, val) in [
            (8, 128),
            (0xc, 2040),
            (0x10, 0x2f18),
            (0x14, 0x011e_01e0),
            (0x2c, 1),
            (0x30, 8191),
            (0x40, 3),
        ] {
            self.bridge.write(off, val);
        }
        self.raw = 0;
        self.due = None;
    }

    pub fn set_clocks(&mut self, value: u32) {
        self.bus_clocks = value >> 10 & 3;
    }

    pub fn set_reset(&mut self, value: u32) {
        self.reset = value >> 27 & 3;
        if self.reset & 1 != 0 {
            self.reset_host();
        }
        if self.reset & 2 != 0 {
            self.reset_bridge();
        }
    }

    fn host_ready(&self) -> bool {
        self.bus_clocks == 3
            && self.reset == 0
            && [0x08, 0x40, 0x44]
                .into_iter()
                .all(|off| self.host.read(off) & 1 != 0)
    }

    pub fn schedule(&mut self, now: u64) {
        if !self.host_ready() || self.bridge.read(4) & 1 == 0 || self.bridge.read(0x40) & 1 == 0 {
            self.due = None;
        } else if self.due.is_none_or(|due| due <= now) {
            self.due = Some(now.saturating_add(FRAME_PERIOD));
        }
    }

    /// Accept only packets matching the receiver and bridge. In bypass the
    /// bridge passes through the CSI payload without unpacking Bayer pixels.
    pub fn fifo<'a>(&mut self, frame: &CsiFrame, payload: Option<&'a [u8]>) -> Option<Fifo<'a>> {
        let types = self.bridge.read(0x10);
        let type_min = (types & 0x3f) as u8;
        let type_max = (types >> 8 & 0x3f) as u8;
        let frame_cfg = self.bridge.read(0x14);
        let rows = frame_cfg & 0xfff;
        let burst = (self.bridge.read(8) & 0xfff) as usize * 8;
        // The board source is a one-lane VC0 sensor.
        if self.host.read(4) & 7 != 0
            || !(type_min..=type_max).contains(&frame.data_type)
            || payload.is_none_or(|bytes| bytes.is_empty() || !bytes.len().is_multiple_of(8))
            || burst == 0
        {
            self.raw |= DISCARD;
            if self.debug {
                eprintln!(
                    "[csi] discarded {}x{} dt={:#04x} lanes={} isp_supported={} dma_burst={burst}",
                    frame.width,
                    frame.height,
                    frame.data_type,
                    (self.host.read(4) & 7) + 1,
                    payload.is_some(),
                );
            }
            return None;
        }
        if frame_cfg & (1 << 25) != 0 && frame.height != rows {
            self.raw |= if frame.height > rows {
                ROWS_GREATER
            } else {
                ROWS_LESS
            };
            return None;
        }
        Some(Fifo {
            bytes: payload?,
            burst,
            reverse_bytes: self.bridge.read(0x18) & 1 != 0,
        })
    }

    pub fn complete(&mut self, received: Option<usize>, frame: &CsiFrame, bytes: usize) {
        if received == Some(bytes) {
            self.frames += 1;
            if self.debug {
                eprintln!(
                    "[csi] frame={} {}x{} dt=0x{:02x} fifo_bytes={} dw-gdma=complete",
                    self.frames, frame.width, frame.height, frame.data_type, bytes
                );
            }
        } else {
            self.raw |= BUFFER_OVERRUN;
            if self.debug {
                eprintln!("[csi] FIFO stall: DW-GDMA drained {}/{bytes} bytes", received.unwrap_or(0));
            }
        }
    }
}

/// Source-side hardware handshake. Only a configured DW-GDMA channel can
/// drain this port. The frame is exposed in bounded bridge bursts.
pub struct Fifo<'a> {
    pub bytes: &'a [u8],
    pub burst: usize,
    pub reverse_bytes: bool,
}

impl Device for Csi {
    fn read(&mut self, off: u32) -> u32 {
        match off {
            0x00 => 825_569_322, // CSI_HOST_VERSION
            0x0c => 0,           // Physical protocol errors are outside the frame model.
            0x48 => 1 << 16,     // clock lane not in ultra-low-power state
            0x4c => {
                if self.host_ready() {
                    (1 << 16) | ((1 << ((self.host.read(4) & 1) + 1)) - 1)
                } else {
                    0
                }
            }
            0x81c => self.raw,
            0x820 => 0,
            0x824 => self.raw & self.bridge.read(0x28),
            _ if off < BRIDGE => self.host.read(off),
            _ => self.bridge.read(off - BRIDGE),
        }
    }

    fn write(&mut self, off: u32, value: u32) -> WriteEffect {
        match off {
            0x00 | 0x0c | 0x48 | 0x4c | 0x824 => {}
            0x81c | 0x820 => self.raw &= !value,
            0x80c => self.bridge.write(off - BRIDGE, value & 0x3fff),
            0x828 => self.bridge.write(off - BRIDGE, value & BRIDGE_IRQS),
            _ if off < BRIDGE => self.host.write(off, value),
            _ => self.bridge.write(off - BRIDGE, value),
        }
        WriteEffect::NONE
    }

    fn irq_sources(&self) -> u64 {
        u64::from(self.raw & self.bridge.read(0x28) != 0)
    }
    fn debug(&mut self, on: bool) {
        self.debug = on;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frame_gated_by_host_clock_reset_and_bridge_enable() {
        let mut csi = Csi::new();
        for off in [8, 0x40, 0x44, 0x804] {
            csi.write(off, 1);
        }
        csi.schedule(50);
        assert_eq!(csi.due, None);
        csi.set_clocks(3 << 10);
        csi.schedule(50);
        assert_eq!(csi.due, Some(50 + FRAME_PERIOD));
        csi.set_reset(1 << 28);
        assert_eq!(csi.due, None);
        assert_eq!(csi.read(0x804), 0);
    }

    #[test]
    fn data_filter_and_status_irq_w1c() {
        let mut csi = Csi::new();
        csi.write(4, 0);
        let frame = CsiFrame {
            width: 4,
            height: 2,
            data_type: 0x2a,
            bytes: vec![0; 8].into(),
        };
        assert!(csi.fifo(&frame, Some(frame.bytes.as_slice())).is_some());
        assert!(csi.fifo(&frame, None).is_none());
        csi.write(0x828, DISCARD);
        assert_eq!(csi.irq_sources(), 1);
        assert_eq!(csi.read(0x824), DISCARD);
        csi.write(0x820, DISCARD);
        assert_eq!(csi.irq_sources(), 0);
        csi.write(0x814, (1 << 25) | 1);
        assert!(csi.fifo(&frame, Some(frame.bytes.as_slice())).is_none());
        assert_eq!(csi.read(0x81c), ROWS_GREATER);
    }
}
