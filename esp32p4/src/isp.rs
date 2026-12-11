//! Digital subset of the P4 ISP, on the CSI -> ISP -> CSI bridge path.
//! Register fields and RGB565 byte layout: ESP32-P4 rev 1.3 TRM chapter 34.
use esp_periph::{Device, RegRam, WriteEffect};
use esp_soc::camera::CsiFrame;
use std::sync::Arc;

#[path = "isp_stats.rs"]
mod stats;
use stats::Stats;

// ESP-IDF v5.5.5: components/soc/esp32p4/register/hw_ver1/soc/isp_reg.h.
const INT_RAW: u32 = 0x64;
const INT_ST: u32 = 0x68;
const INT_ENA: u32 = 0x6c;
const INT_CLR: u32 = 0x70;
const GAMMA_CTRL: u32 = 0x74;
const GAMMA_UPDATE: u32 = 1;
pub(crate) const BLOCK: u32 = 0x500a1;
const FRAME_DONE: u32 = 1 << 14;
const DEMOSAIC_FRAME: u32 = 1 << 19;
const GAMMA_FRAME: u32 = 1 << 22;

const CNTL: u32 = 0x08;
const FRAME_CFG: u32 = 0x10;
const MIPI_DATA_EN: u32 = 1;
const ISP_EN: u32 = 1 << 1;
const DEMOSAIC_EN: u32 = 1 << 6;
const GAMMA_EN: u32 = 1 << 9;
const RGB565: u32 = 4 << 29;

struct Converted {
    source: Arc<Vec<u8>>,
    bayer_order: u32,
    gamma_enabled: bool,
    bytes: Vec<u8>,
}

pub struct Isp {
    regs: RegRam,
    converted: Option<Converted>,
    gamma: [[u8; 256]; 3],
    int_raw: u32,
    stats: Stats,
    debug: bool,
}

impl Default for Isp {
    fn default() -> Self {
        let mut regs = RegRam::new();
        regs.write(CNTL, (2 << 29) | DEMOSAIC_EN | ISP_EN);
        regs.write(INT_ENA, 3);
        regs.write(GAMMA_CTRL, 0xe);
        for channel in 0..3 {
            for (word, values) in [0x10203040, 0x50607080, 0x90a0b0c0, 0xd0e0f0ff].into_iter().enumerate() {
                regs.write(0x78 + channel * 16 + word as u32 * 4, values);
            }
            for word in 0..2 { regs.write(0xa8 + channel * 8 + word * 4, 0x924924); }
        }
        let stats = Stats::new(&mut regs);
        Self {
            regs,
            converted: None,
            gamma: [std::array::from_fn(|i| i as u8); 3],
            int_raw: 0,
            stats,
            debug: false,
        }
    }
}

impl Isp {
    pub fn reset(&mut self) {
        *self = Self { debug: self.debug, ..Self::default() };
    }

    // isp_ll_gamma_set_correction_curve() (IDF v5.5.5) polls UPDATE
    // before the sensor streams. Latch the programmed curve and clear the
    // strobe independently of VSYNC. The 16 X deltas encode powers of two.
    fn update_gamma(&mut self, ctrl: u32) {
        for (channel, lut) in self.gamma.iter_mut().enumerate() {
            let mut x0 = 0;
            let mut y0 = 0;
            for segment in 0..16 {
                let x_word = self.regs.read(0xa8 + channel as u32 * 8 + (segment / 8) * 4);
                let y_word = self.regs.read(0x78 + channel as u32 * 16 + (segment / 4) * 4);
                let delta = 1 << ((x_word >> (21 - (segment % 8) * 3)) & 7);
                let y1 = (y_word >> (24 - (segment % 4) * 8)) & 255;
                let last = segment == 15;
                let slope_width = delta - u32::from(last && ctrl & (1 << (3 - channel)) != 0);
                for x in x0..(x0 + delta).min(256) {
                    let offset = (x - x0).min(slope_width);
                    lut[x as usize] = (y0 * (slope_width - offset) + y1 * offset)
                        .checked_div(slope_width).unwrap_or(y1) as u8;
                }
                x0 += delta;
                y0 = y1;
            }
            lut[x0.min(256) as usize..].fill(y0.min(255) as u8);
        }
        self.converted = None;
    }

    fn sample(&self, frame: &CsiFrame, top: usize, order: usize) -> [u8; 3] {
        let bottom = top + frame.width as usize;
        let pixels = [top, top + 1, bottom, bottom + 1].map(|i| frame.bytes[i]);
        [
            pixels[3 ^ order],
            ((u16::from(pixels[1 ^ order]) + u16::from(pixels[2 ^ order])) / 2) as u8,
            pixels[order],
        ]
    }

    fn corrected(&self, rgb: [u8; 3], gamma: bool) -> [u8; 3] {
        if gamma { std::array::from_fn(|i| self.gamma[i][rgb[i] as usize]) } else { rgb }
    }

    /// The bypass path feeds the received bytes straight to the bridge. With
    /// RAW8 -> RGB565 configured, reconstruct color within each Bayer quad.
    pub fn process<'a>(&'a mut self, frame: &'a CsiFrame) -> Option<&'a [u8]> {
        let cntl = self.regs.read(CNTL);
        if cntl & (MIPI_DATA_EN | ISP_EN) != MIPI_DATA_EN | ISP_EN {
            return Some(frame.bytes.as_slice());
        }
        let width = frame.width as usize;
        let height = frame.height as usize;
        let cfg = self.regs.read(FRAME_CFG);
        if frame.data_type != 0x2a
            || cntl & (0xfe00_0000 | DEMOSAIC_EN) != RGB565 | DEMOSAIC_EN
            || (cfg >> 12 & 0xfff) + 1 != frame.width
            || (cfg & 0xfff) + 1 != frame.height
            || frame.bytes.len() != width * height
            || !width.is_multiple_of(2)
            || !height.is_multiple_of(2)
        {
            return None;
        }
        let order = cfg >> 27 & 3;
        let gamma = cntl & GAMMA_EN != 0;
        let engines = self.stats.engines(cntl, &self.regs);
        if engines != 0 {
            let results = stats::measure(&self.regs, frame.width, frame.height, engines, |top| {
                let raw = self.sample(frame, top, order as usize);
                (raw, self.corrected(raw, gamma))
            });
            self.stats.finish(&mut self.regs, engines, results);
            if self.debug && self.int_raw & engines == 0 {
                eprintln!("[isp] {}x{} stats={engines:#010x}", frame.width, frame.height);
            }
        }
        self.int_raw |= engines | FRAME_DONE | DEMOSAIC_FRAME;
        if gamma { self.int_raw |= GAMMA_FRAME; }
        if self
            .converted
            .as_ref()
            .is_none_or(|old| !Arc::ptr_eq(&old.source, &frame.bytes) || old.bayer_order != order
                        || old.gamma_enabled != gamma)
        {
            let mut bytes = vec![0; width * height * 2];
            for y in (0..height).step_by(2) {
                for x in (0..width).step_by(2) {
                    let top = y * width + x;
                    let bottom = top + width;
                    let [r, g, b] = self.corrected(self.sample(frame, top, order as usize), gamma).map(u16::from);
                    let color = (((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)).to_le_bytes();
                    for pixel in [top, top + 1, bottom, bottom + 1] {
                        bytes[pixel * 2..pixel * 2 + 2].copy_from_slice(&color);
                    }
                }
            }
            self.converted = Some(Converted {
                source: frame.bytes.clone(),
                bayer_order: order,
                gamma_enabled: gamma,
                bytes,
            });
        }
        self.converted.as_ref().map(|frame| frame.bytes.as_slice())
    }
}

impl Device for Isp {
    fn read(&mut self, off: u32) -> u32 {
        match off {
            INT_RAW => self.int_raw,
            INT_ST => self.int_raw & self.regs.read(INT_ENA),
            INT_CLR => 0,
            _ => self.regs.read(off),
        }
    }

    fn write(&mut self, off: u32, value: u32) -> WriteEffect {
        match off {
            INT_RAW | INT_CLR => self.int_raw &= !value,
            INT_ST => {}
            GAMMA_CTRL => {
                self.regs.write(off, value & 0xe);
                if value & GAMMA_UPDATE != 0 { self.update_gamma(value); }
            }
            CNTL => {
                self.stats.write_control(self.regs.read(CNTL), value);
                self.regs.write(CNTL, value);
            }
            off => self.stats.write(&mut self.regs, off, value),
        }
        WriteEffect::NONE
    }

    fn irq_sources(&self) -> u64 {
        u64::from(self.int_raw & self.regs.read(INT_ENA) != 0)
    }

    fn debug(&mut self, on: bool) { self.debug = on; }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csi_bypass_and_rgb565_follow_isp_registers() {
        let mut isp = Isp::default();
        let frame = CsiFrame {
            width: 2,
            height: 2,
            data_type: 0x2a,
            bytes: vec![0x10, 0x84, 0x7c, 0xf0].into(),
        };
        assert_eq!(isp.process(&frame), Some(frame.bytes.as_slice()));
        isp.write(FRAME_CFG, (1 << 12) | 1);
        isp.write(CNTL, RGB565 | DEMOSAIC_EN | MIPI_DATA_EN | ISP_EN);
        assert_eq!(isp.process(&frame).unwrap(), [0x02, 0xf4].repeat(4));
        isp.write(CNTL, DEMOSAIC_EN | MIPI_DATA_EN | ISP_EN);
        assert!(isp.process(&frame).is_none());
        isp.write(CNTL, MIPI_DATA_EN);
        assert_eq!(isp.process(&frame), Some(frame.bytes.as_slice()));
    }

    #[test]
    fn gamma_strobe_latches_curve_before_stream_on() {
        let mut isp = Isp::default();
        let frame = CsiFrame {
            width: 2, height: 2, data_type: 0x2a,
            bytes: vec![32, 64, 64, 160].into(),
        };
        isp.write(FRAME_CFG, (1 << 12) | 1);
        isp.write(CNTL, RGB565 | DEMOSAIC_EN | GAMMA_EN | MIPI_DATA_EN | ISP_EN);
        assert_eq!(isp.process(&frame).unwrap(), [0x04, 0xa2].repeat(4));

        // Program half-scale red. Curve writes remain staged until UPDATE.
        for (word, values) in [0x08101820, 0x28303840, 0x48505860, 0x68707880].into_iter().enumerate() {
            isp.write(0x78 + word as u32 * 4, values);
        }
        assert_eq!(isp.process(&frame).unwrap(), [0x04, 0xa2].repeat(4));
        isp.write(GAMMA_CTRL, 0xf);
        assert_eq!(isp.read(GAMMA_CTRL), 0xe);
        assert_eq!(isp.process(&frame).unwrap(), [0x04, 0x52].repeat(4));
        isp.reset();
        assert_eq!(isp.read(INT_RAW), 0);
        assert_eq!(isp.process(&frame), Some(frame.bytes.as_slice()));
    }

    #[test]
    fn stats_follow_frame_pixels_and_enable_clear_and_rearm() {
        let mut isp = Isp::default();
        let frame = CsiFrame {
            width: 4, height: 2, data_type: 0x2a,
            bytes: vec![32, 32, 96, 96, 32, 32, 96, 96].into(),
        };
        const EVENTS: u32 = (1 << 9) | (1 << 10) | (1 << 12) | (1 << 13) | (1 << 24);
        isp.write(FRAME_CFG, (3 << 12) | 1);
        const RUN: u32 = RGB565 | DEMOSAIC_EN | MIPI_DATA_EN | ISP_EN | (0xf << 14);
        const SHARP_DONE: u32 = 1 << 24;
        const AWB_DONE: u32 = 1 << 12;
        isp.write(CNTL, RUN);
        isp.write(0xc8, 2); // 2x2 AE blocks
        isp.write(0xcc, 2);
        isp.write(0xc0, 1); // one-shot AE
        isp.write(0x11c, 1); // continuous AF
        isp.write(0x134, 3); // AF window A
        isp.write(0x138, 1);
        isp.write(0x168, 3); // AWB window
        isp.write(0x16c, 1);
        isp.write(0x170, 765 << 16);
        isp.write(0x174, 1023 << 16);
        isp.write(0x178, 1023 << 16);
        isp.write(0x1a4, 5); // luma histogram
        isp.write(0x1b0, (2 << 16) | 2);
        for (word, values) in [0x10203040, 0x50607080, 0x90a0b0c0, 0xd0e0f000].into_iter().enumerate() {
            isp.write(0x1b4 + word as u32 * 4, values);
        }
        isp.write(0x1c4, 0x8080_0000);
        assert_eq!(isp.read(0x1dc), 1);
        isp.write(0x1dc, 0x0a00_0001);
        assert_eq!(isp.read(0x1dc), 1);
        isp.write(INT_ENA, 0);
        assert!(isp.process(&frame).is_some());
        assert_eq!(isp.read(INT_RAW) & EVENTS, EVENTS & !SHARP_DONE);
        assert_eq!(isp.read(INT_ST), 0);
        assert_eq!(isp.read(0xd8), 0x2060_0000);
        assert_eq!(isp.read(0x14c), 64 * 4);
        assert_eq!(isp.read(0x158), (32 + 96) * 4);
        assert_eq!(isp.read(0x17c), 8);
        assert_eq!(isp.read(0x180), (32 + 96) * 4);
        assert_eq!(isp.read(0x1e0 + 2 * 4), 2);
        assert_eq!(isp.read(0x1e0 + 6 * 4), 2);

        isp.write(INT_ENA, EVENTS);
        assert_eq!(isp.irq_sources(), 1);
        isp.write(INT_CLR, EVENTS);
        assert_eq!(isp.irq_sources(), 0);
        assert_ne!(isp.read(INT_RAW) & FRAME_DONE, 0);
        let changed = CsiFrame { bytes: vec![72; 8].into(), ..frame };
        assert!(isp.process(&changed).is_some());
        assert_eq!(isp.read(INT_ST), EVENTS & !((1 << 9) | AWB_DONE | SHARP_DONE));
        assert_eq!(isp.read(0x180), (32 + 96) * 4);
        isp.write(INT_CLR, EVENTS);
        isp.write(CNTL, RUN); // Writing an already-high AWB_EN is not an edge.
        assert!(isp.process(&changed).is_some());
        assert_eq!(isp.read(INT_RAW) & AWB_DONE, 0);
        isp.write(INT_CLR, EVENTS);

        // Re-arm as the continuous IDF ISR does. A falling edge before
        // the next valid frame cancels a pending measurement.
        isp.write(CNTL, RUN & !(1 << 16));
        isp.write(CNTL, RUN);
        isp.write(CNTL, RUN & !(1 << 16));
        assert!(isp.process(&changed).is_some());
        assert_eq!(isp.read(INT_RAW) & AWB_DONE, 0);
        isp.write(INT_CLR, EVENTS);
        isp.write(CNTL, RUN);
        isp.write(0xc0, 1);
        let changed = CsiFrame { bytes: vec![80; 8].into(), ..changed };
        assert!(isp.process(&changed).is_some());
        assert_eq!(isp.read(INT_ST), EVENTS & !SHARP_DONE);
        assert_eq!(isp.read(0x180), 80 * 8);
    }

    #[test]
    fn af_uses_post_gamma_luma_through_sharpen_bypass() {
        let mut isp = Isp::default();
        let frame = CsiFrame {
            width: 4, height: 2, data_type: 0x2a,
            bytes: vec![32, 32, 96, 96, 32, 32, 96, 96].into(),
        };
        const RUN: u32 = RGB565 | DEMOSAIC_EN | GAMMA_EN | MIPI_DATA_EN | ISP_EN | (1 << 15);
        const AF_DONE: u32 = 1 << 10;
        isp.write(FRAME_CFG, (3 << 12) | 1);
        isp.write(CNTL, RUN);
        for channel in 0..3 {
            for (word, values) in [0x08101820, 0x28303840, 0x48505860, 0x68707880].into_iter().enumerate() {
                isp.write(0x78 + channel * 16 + word as u32 * 4, values);
            }
        }
        isp.write(GAMMA_CTRL, 0xf);
        isp.write(0x11c, 1);
        isp.write(0x134, 1023);
        isp.write(0x138, 1023);
        isp.write(0x13c, 1024); // B exceeds the width limit by one pixel.
        isp.write(0x140, 1);
        isp.write(0x144, 3);
        isp.write(0x148, 1024); // C exceeds the height limit by one pixel.
        assert!(isp.process(&frame).is_some());
        assert_eq!(isp.read(INT_RAW) & AF_DONE, AF_DONE);
        assert_eq!(isp.read(0x14c), 32 * 4);
        assert_eq!(isp.read(0x158), (16 + 48) * 4);
        for result_reg in [0x150, 0x154, 0x15c, 0x160] {
            assert_eq!(isp.read(result_reg), 0);
        }

        isp.write(INT_CLR, AF_DONE);
        isp.write(CNTL, RUN | (1 << 11));
        let changed = CsiFrame { bytes: vec![128; 8].into(), ..frame };
        assert!(isp.process(&changed).is_some());
        assert_eq!(isp.read(INT_RAW) & AF_DONE, AF_DONE);
        // Filtered AF is unsupported; preserve cadence and the last valid counters.
        assert_eq!(isp.read(0x14c), 32 * 4);
        assert_eq!(isp.read(0x158), (16 + 48) * 4);
    }
}
