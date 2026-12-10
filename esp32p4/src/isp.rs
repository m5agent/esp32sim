//! Digital subset of the P4 ISP, on the CSI -> ISP -> CSI bridge path.
//! Register fields and RGB565 byte layout: ESP32-P4 rev 1.3 TRM chapter 34.
use esp_periph::{Device, RegRam, WriteEffect};
use esp_soc::camera::CsiFrame;
use std::sync::Arc;

const CNTL: u32 = 0x08;
const FRAME_CFG: u32 = 0x10;
const MIPI_DATA_EN: u32 = 1;
const ISP_EN: u32 = 1 << 1;
const DEMOSAIC_EN: u32 = 1 << 6;
const RGB565: u32 = 4 << 29;

struct Converted {
    source: Arc<Vec<u8>>,
    bayer_order: u32,
    bytes: Vec<u8>,
}

pub struct Isp {
    regs: RegRam,
    converted: Option<Converted>,
}

impl Default for Isp {
    fn default() -> Self {
        let mut regs = RegRam::new();
        regs.write(CNTL, (2 << 29) | DEMOSAIC_EN | ISP_EN);
        Self {
            regs,
            converted: None,
        }
    }
}

impl Isp {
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
        if self
            .converted
            .as_ref()
            .is_none_or(|old| !Arc::ptr_eq(&old.source, &frame.bytes) || old.bayer_order != order)
        {
            let mut bytes = vec![0; width * height * 2];
            for y in (0..height).step_by(2) {
                for x in (0..width).step_by(2) {
                    let top = y * width + x;
                    let bottom = top + width;
                    let px = [top, top + 1, bottom, bottom + 1].map(|i| u16::from(frame.bytes[i]));
                    // BGGR, GBRG, GRBG, RGGB: each successive order flips
                    // the corresponding axis of the 2x2 sample.
                    let index = order as usize;
                    let (r, g, b) = (
                        px[3 ^ index],
                        (px[1 ^ index] + px[2 ^ index]) / 2,
                        px[index],
                    );
                    let color = (((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)).to_le_bytes();
                    for pixel in [top, top + 1, bottom, bottom + 1] {
                        bytes[pixel * 2..pixel * 2 + 2].copy_from_slice(&color);
                    }
                }
            }
            self.converted = Some(Converted {
                source: frame.bytes.clone(),
                bayer_order: order,
                bytes,
            });
        }
        self.converted.as_ref().map(|frame| frame.bytes.as_slice())
    }
}

impl Device for Isp {
    fn read(&mut self, off: u32) -> u32 {
        match off {
            0x64 | 0x68 | 0x70 => 0,
            _ => self.regs.read(off),
        }
    }

    fn write(&mut self, off: u32, value: u32) -> WriteEffect {
        if !matches!(off, 0x64 | 0x68 | 0x70) {
            self.regs.write(off, value);
        }
        WriteEffect::NONE
    }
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
}
