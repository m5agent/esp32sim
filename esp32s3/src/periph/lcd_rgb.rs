use esp_soc::board::{LcdRgbLevels, LcdRgbPins};
use std::collections::VecDeque;

/// ESP32-S3 TRM v1.8 §29.4.1, IDF v5.5.2 lcd_ll.h RGB timing helpers.
/// Widths, sync lengths and the end of each back porch are encoded minus one.
#[derive(Clone, Copy, Default)]
pub(crate) struct Timing {
    pub pclk_hz: u64,
    pub width: u32,
    pub height: u32,
    pub ht: u32,
    pub vt: u32,
    pub hb: u32,
    pub vb: u32,
    pub hs_start: u32,
    pub hs_end: u32,
    pub vs_lines: u32,
    pub hs_blank: bool,
    pub idle: LcdRgbLevels,
    pub user: u32,
}

impl Timing {
    pub fn from_regs(clock: u32, ctrl: u32, ctrl1: u32, ctrl2: u32, user: u32) -> Self {
        let src = match (clock >> 29) & 3 { 1 => 40_000_000, 2 => 240_000_000, 3 => 160_000_000, _ => 0 };
        let div = u64::from(((clock >> 9) & 0xff).max(1));
        let numerator = u64::from((clock >> 17) & 0x3f);
        let denominator = u64::from((clock >> 23) & 0x3f);
        let n = if clock & (1 << 6) != 0 { 1 } else { u64::from(clock & 0x3f) + 1 };
        let pclk_hz = if denominator == 0 { src / (div * n) }
            else { src * denominator / ((div * denominator + numerator) * n) };
        let hs_start = ctrl2 >> 24;
        Self {
            pclk_hz, width: ((ctrl1 >> 8) & 0xfff) + 1, height: ((ctrl >> 11) & 0x3ff) + 1,
            ht: (ctrl1 >> 20) + 1, vt: ((ctrl >> 21) & 0x3ff) + 1,
            hb: (ctrl & 0x7ff) + 1, vb: (ctrl1 & 0xff) + 1,
            hs_start, hs_end: hs_start + ((ctrl2 >> 16) & 0x7f) + 1,
            vs_lines: (ctrl2 & 0x7f) + 1, hs_blank: ctrl2 & (1 << 9) != 0,
            idle: LcdRgbLevels { hsync: ctrl2 & (1 << 23) != 0, vsync: ctrl2 & (1 << 7) != 0, de: ctrl2 & (1 << 8) != 0 },
            user,
        }
    }

    pub fn bytes_per_sample(self) -> usize { if self.user & (1 << 23) != 0 { 2 } else { 1 } }
    pub fn active_line(self, line: u32) -> bool { line >= self.vb && line < self.vb + self.height }
    pub fn data_end(self) -> u32 { self.ht.min(self.hb + self.width) }
    pub fn dout(self) -> bool { self.user & (1 << 24) != 0 }

    pub fn signals(self, line: u32, x: u32) -> LcdRgbLevels {
        let active = self.active_line(line);
        LcdRgbLevels {
            hsync: self.idle.hsync ^ ((active || self.hs_blank) && (self.hs_start..self.hs_end).contains(&x)),
            vsync: self.idle.vsync ^ (line < self.vs_lines),
            de: self.idle.de ^ (active && (self.hb..self.data_end()).contains(&x)),
        }
    }

    pub fn next_dot(self, line: u32, x: u32) -> u32 {
        let mut next = self.ht;
        let active = self.active_line(line);
        if active || self.hs_blank {
            for edge in [self.hs_start, self.hs_end] {
                if edge > x { next = next.min(edge); }
            }
        }
        if active {
            for edge in [self.hb, self.data_end()] {
                if edge > x { next = next.min(edge); }
            }
        }
        next
    }
}

#[derive(Default)]
pub(crate) struct Scanout {
    pub active: Timing,
    pub pending: Option<Timing>,
    pub pins: Option<LcdRgbPins>,
    pub last_levels: Option<LcdRgbLevels>,
    /// Fractional PCLK phase in CPU_HZ units, carried across ticks and blanking.
    pub phase: u64,
    pub x: u32,
    pub y: u32,
    pub fifo: VecDeque<u8>,
    pub line: Vec<u8>,
    pub dma_bytes: Vec<u8>,
    pub frame: Vec<u8>,
    pub line_valid: bool,
    pub frame_valid: bool,
}

impl Scanout {
    pub fn begin(&mut self, timing: Timing) {
        self.active = timing;
        self.pending = None;
        self.phase = 0;
        self.last_levels = Some(timing.idle);
        self.next_frame();
    }

    pub fn next_frame(&mut self) {
        if let Some(timing) = self.pending.take() { self.active = timing; }
        self.x = 0;
        self.y = 0;
        self.line.clear();
        self.frame.clear();
        self.line_valid = true;
        self.frame_valid = true;
    }

    pub fn reset(&mut self) {
        self.begin(Timing::default());
        self.fifo.clear();
    }
}
