//! Frame statistics for the P4 ISP RGB565 path, at demosaiced 2×2 sample granularity.
//! Offsets and fields: ESP-IDF v5.5.5 register/hw_ver1/soc/isp_reg.h and hal/isp_ll.h.
use esp_periph::RegRam;

const AE_EN: u32 = 1 << 14;
const AF_EN: u32 = 1 << 15;
const AWB_EN: u32 = 1 << 16;
const HIST_EN: u32 = 1 << 17;
const SHARP_EN: u32 = 1 << 11;
const AE_DONE: u32 = 1 << 9;
const AF_DONE: u32 = 1 << 10;
const AWB_DONE: u32 = 1 << 12;
const HIST_DONE: u32 = 1 << 13;
const SHARP_DONE: u32 = 1 << 24;

const AE_CTRL: u32 = 0xc0;
const AE_BX: u32 = 0xc8;
const AE_BY: u32 = 0xcc;
const AE_BLOCK_MEAN: u32 = 0xd8;
const SHARP_CTRL1: u32 = 0x108;
const AF_CTRL0: u32 = 0x11c;
const AF_THRESHOLD: u32 = 0x130;
const AF_HSCALE: u32 = 0x134;
const AF_SUM: u32 = 0x14c;
const AF_LUM: u32 = 0x158;
const AWB_HSCALE: u32 = 0x168;
const AWB_LUM: u32 = 0x170;
const AWB_RG: u32 = 0x174;
const AWB_BG: u32 = 0x178;
const AWB_COUNT: u32 = 0x17c;
const HIST_MODE: u32 = 0x1a4;
const HIST_COEFF: u32 = 0x1a8;
const HIST_OFFS: u32 = 0x1ac;
const HIST_SIZE: u32 = 0x1b0;
const HIST_SEG: u32 = 0x1b4;
const HIST_WEIGHT: u32 = 0x1c4;
// Only the low byte of the last register is implemented, unlike the
// preceding groups of four weights (hw_ver1 ISP_HIST_WEIGHT_44).
const HIST_LAST_WEIGHT: u32 = HIST_WEIGHT + 24;
const HIST_BIN: u32 = 0x1e0;

#[derive(Default)]
pub(super) struct Stats {
    ae_armed: bool,
    af_armed: bool,
    awb_armed: bool,
}

impl Stats {
    pub fn new(regs: &mut RegRam) -> Self {
        regs.write(HIST_LAST_WEIGHT, 1);
        Self::default()
    }

    pub fn write_control(&mut self, old: u32, value: u32) {
        // P4 rev 1.3 TRM §34.7.11: start once on 0 -> 1. ESP-IDF
        // v5.5.5 isp_awb.c toggles AWB_EN in the continuous-mode ISR.
        if (old ^ value) & AWB_EN != 0 {
            self.awb_armed = value & AWB_EN != 0;
        }
    }

    pub fn engines(&self, cntl: u32, regs: &RegRam) -> u32 {
        let mut events = 0;
        if cntl & AE_EN != 0 && self.ae_armed { events |= AE_DONE; }
        if cntl & AF_EN != 0 && (self.af_armed || regs.read(AF_CTRL0) & 1 != 0) { events |= AF_DONE; }
        if self.awb_armed { events |= AWB_DONE; }
        if cntl & HIST_EN != 0 { events |= HIST_DONE; }
        if cntl & SHARP_EN != 0 { events |= SHARP_DONE; }
        events
    }

    pub fn finish(&mut self, regs: &mut RegRam, events: u32, result: Results) {
        if events & AE_DONE != 0 {
            self.ae_armed = false;
            for (word, blocks) in result.ae.chunks(4).enumerate() {
                let mut means = [0; 4];
                for (dst, &(sum, count)) in means.iter_mut().zip(blocks) {
                    *dst = sum.checked_div(count).unwrap_or(0) as u8;
                }
                regs.write(AE_BLOCK_MEAN + word as u32 * 4, u32::from_be_bytes(means));
            }
        }
        if events & AF_DONE != 0 {
            self.af_armed = false;
            if let Some(windows) = result.af {
                for (i, (edge, luma)) in windows.into_iter().enumerate() {
                    regs.write(AF_SUM + i as u32 * 4, edge.min((1 << 30) - 1));
                    regs.write(AF_LUM + i as u32 * 4, luma.min((1 << 28) - 1));
                }
            }
        }
        if events & AWB_DONE != 0 {
            self.awb_armed = false;
            for (i, val) in result.awb.into_iter().enumerate() {
                regs.write(AWB_COUNT + i as u32 * 4, val);
            }
        }
        if events & HIST_DONE != 0 {
            for (i, count) in result.hist.into_iter().enumerate() {
                regs.write(HIST_BIN + i as u32 * 4, (count >> 8).min(0x1ffff));
            }
        }
        if events & SHARP_DONE != 0 {
            regs.write(SHARP_CTRL1, (regs.read(SHARP_CTRL1) & !0xff) | result.max_edge);
        }
    }

    pub fn write(&mut self, regs: &mut RegRam, off: u32, val: u32) {
        match off {
            AE_CTRL => {
                self.ae_armed |= val & 1 != 0;
                regs.write(off, val & !1);
            }
            AF_CTRL0 => {
                self.af_armed |= val & (1 << 4) != 0;
                regs.write(off, val & !(1 << 4));
            }
            AE_BLOCK_MEAN..=0xf0 | AF_SUM..=0x160 | AWB_COUNT..=0x188 | HIST_BIN..=0x21c => {}
            HIST_LAST_WEIGHT => regs.write(off, val & 255),
            SHARP_CTRL1 => regs.write(off, (val & !0xff) | (regs.read(off) & 0xff)),
            _ => regs.write(off, val),
        }
    }
}

#[derive(Default)]
pub(super) struct Results {
    ae: [(u32, u32); 25],
    af: Option<[(u32, u32); 3]>,
    awb: [u32; 4],
    hist: [u32; 16],
    max_edge: u32,
}

struct Grid {
    x: u32,
    y: u32,
    w: u32,
    h: u32,
}

impl Grid {
    fn block(&self, x: u32, y: u32) -> Option<usize> {
        let x = x.checked_sub(self.x)?.checked_div(self.w)?;
        let y = y.checked_sub(self.y)?.checked_div(self.h)?;
        (x < 5 && y < 5).then_some((y * 5 + x) as usize)
    }
}

struct Window { x: u32, y: u32, right: u32, bottom: u32 }

impl Window {
    fn new(regs: &RegRam, hscale: u32) -> Self {
        let h = regs.read(hscale);
        let v = regs.read(hscale + 4);
        Self { x: h >> 16 & 0xfff, y: v >> 16 & 0xfff, right: h & 0xfff, bottom: v & 0xfff }
    }

    fn af_window(regs: &RegRam, hscale: u32) -> Option<Self> {
        let window = Self::new(regs, hscale);
        // The endpoints are inclusive. TRM §34.7.10 limits the extent
        // to 1024x1024 and does not specify oversize behavior. Leave
        // the registers readable and omit invalid windows from sampling.
        (window.right.checked_sub(window.x)? < 1024
            && window.bottom.checked_sub(window.y)? < 1024).then_some(window)
    }

    fn contains(&self, x: u32, y: u32) -> bool {
        self.x <= x && x <= self.right && self.y <= y && y <= self.bottom
    }
}

fn bytes(regs: &RegRam, start: u32, index: usize) -> u32 {
    let word = regs.read(start + (index as u32 / 4) * 4);
    word >> (24 - (index % 4) * 8) & 255
}

fn luma([r, g, b]: [u32; 3]) -> u32 {
    (77 * r + 150 * g + 29 * b) >> 8
}

fn within(value: u32, limits: u32) -> bool {
    (limits & 0x3ff..=limits >> 16 & 0x3ff).contains(&value)
}

// Use the pixels of this frame and the guest-programmed regions. Each quad
// contributes four pixels of the model's demosaiced output. Horizontal
// luma differences approximate edge metrics at this sample granularity.
pub(super) fn measure(
    regs: &RegRam,
    width: u32,
    height: u32,
    events: u32,
    sample: impl Fn(usize) -> ([u8; 3], [u8; 3]),
) -> Results {
    let ae_x = regs.read(AE_BX);
    let ae_y = regs.read(AE_BY);
    let ae = Grid { x: ae_x >> 11 & 0x7ff, y: ae_y >> 11 & 0x7ff, w: ae_x & 0x7ff, h: ae_y & 0x7ff };
    let ae_after_gamma = regs.read(AE_CTRL) & 2 != 0;
    let awb = Window::new(regs, AWB_HSCALE);
    let limits = [AWB_LUM, AWB_RG, AWB_BG].map(|off| regs.read(off));
    let edge_threshold = regs.read(AF_THRESHOLD) & 0xffff;
    let af: [Option<Window>; 3] = std::array::from_fn(|i| Window::af_window(regs, AF_HSCALE + i as u32 * 8));
    let offs = regs.read(HIST_OFFS);
    let size = regs.read(HIST_SIZE);
    let hist = Grid { x: offs >> 16 & 0xfff, y: offs & 0xfff, w: size >> 16 & 0x1ff, h: size & 0x1ff };
    let thresholds: [u32; 15] = std::array::from_fn(|i| bytes(regs, HIST_SEG, i));
    let weights: [u32; 25] = std::array::from_fn(|i| {
        if i == 24 { regs.read(HIST_LAST_WEIGHT) } else { bytes(regs, HIST_WEIGHT, i) }
    });
    let hist_mode = regs.read(HIST_MODE) & 7;
    let coeff = regs.read(HIST_COEFF);
    // AF samples the sharpen output (TRM §34.5.2.11). The modeled
    // bypass passes post-gamma luma through. With the filter enabled
    // retain completion timing but leave AF counters at their last value.
    let mut result = Results {
        af: (events & (AF_DONE | SHARP_DONE) == AF_DONE).then_some([(0, 0); 3]),
        ..Results::default()
    };
    for y in (0..height).step_by(2) {
        let mut previous_raw = 0;
        let mut previous_gamma = 0;
        for x in (0..width).step_by(2) {
            let (raw, corrected) = sample((y * width + x) as usize);
            let raw = raw.map(u32::from);
            let corrected = corrected.map(u32::from);
            let y0 = luma(raw);
            let y1 = luma(corrected);
            if events & SHARP_DONE != 0 {
                let edge = if x > 0 { y0.abs_diff(previous_raw) } else { 0 };
                result.max_edge = result.max_edge.max(edge);
                previous_raw = y0;
            }
            if let Some(block) = ae.block(x, y).filter(|_| events & AE_DONE != 0) {
                result.ae[block].0 += if ae_after_gamma { y1 } else { y0 };
                result.ae[block].1 += 1;
            }
            if events & AWB_DONE != 0 && awb.contains(x, y) {
                let [r, g, b] = raw;
                if g != 0 && within(r + g + b, limits[0])
                    && within((r << 8) / g, limits[1]) && within((b << 8) / g, limits[2])
                {
                    for (sum, channel) in result.awb.iter_mut().zip([1, r, g, b]) {
                        *sum += channel * 4;
                    }
                }
            }
            if let Some(windows) = &mut result.af {
                let edge = if x > 0 { y1.abs_diff(previous_gamma) } else { 0 };
                previous_gamma = y1;
                for (window, (definition, lum)) in af.iter().zip(windows) {
                    if window.as_ref().is_some_and(|window| window.contains(x, y)) {
                        if edge >= edge_threshold { *definition += edge * 4; }
                        *lum += y1 * 4;
                    }
                }
            }
            if let Some(block) = hist.block(x, y).filter(|_| events & HIST_DONE != 0) {
                let sample = match hist_mode {
                    0 => raw[2], 1 | 2 => raw[1], 3 => raw[0],
                    4 => ((coeff >> 16 & 255) * corrected[0] + (coeff >> 8 & 255) * corrected[1]
                          + (coeff & 255) * corrected[2]) >> 8,
                    _ => y1, // YUV luma on the esp_video path.
                };
                let bin = thresholds.iter().take_while(|&&limit| sample >= limit).count();
                result.hist[bin] += weights[block] * 4;
            }
        }
    }
    result
}
