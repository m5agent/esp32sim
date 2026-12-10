//! SmartSens SC2356 (SC202CS in esp_cam_sensor), one-lane MIPI CSI-2.
use crate::{
    camera::{CsiFrame, HostFrameSource},
    picture::{Picture, PixelFormat},
};
use esp_periph::i2c::I2cDevice;
use std::collections::HashMap;

pub const ADDRESS: u8 = 0x36;
const CHIP_ID: u16 = 0xeb52;
const STREAM: u16 = 0x0100;
const RESET: u16 = 0x0103;
const BIT_DEPTH: u16 = 0x3031;
const ID_HIGH: u16 = 0x3107;
const ID_LOW: u16 = 0x3108;
const OUTPUT_WIDTH: u16 = 0x3208;
const OUTPUT_HEIGHT: u16 = 0x320a;
const MIRROR_FLIP: u16 = 0x3221;

#[derive(Default)]
pub struct Sc2356 {
    regs: HashMap<u16, u8>,
    pointer: u16,
    address_bytes: u8,
    enabled: bool,
    source: HostFrameSource,
}

impl Sc2356 {
    pub fn set_enabled(&mut self, enabled: bool) {
        if self.enabled && !enabled {
            self.reset();
            self.pointer = 0;
        }
        self.enabled = enabled;
    }

    pub fn set_picture(&mut self, picture: Picture) -> Result<(), &'static str> {
        self.source.set_camera_picture(picture)
    }

    pub fn preview(&self, width: u32, height: u32) -> Option<Vec<u8>> {
        self.source.camera_preview(width, height)
    }

    pub fn frame(&mut self) -> Option<CsiFrame> {
        if !self.enabled || self.reg(STREAM) & 1 == 0 {
            return None;
        }
        let word = |addr| u32::from(u16::from_be_bytes([self.reg(addr), self.reg(addr + 1)]));
        let (width, height) = (word(OUTPUT_WIDTH), word(OUTPUT_HEIGHT));
        if width > 1600 || height > 1200 {
            return None;
        }
        let (data_type, format) = match self.reg(BIT_DEPTH) & 0x0f {
            8 => (0x2a, PixelFormat::BayerBggr8),
            10 => (0x2b, PixelFormat::BayerBggr10),
            _ => return None,
        };
        let orientation = self.reg(MIRROR_FLIP);
        let flip = [orientation & 0x06 == 0x06, orientation & 0x60 == 0x60];
        let (_, _, bytes) = self
            .source
            .oriented_frame(width, height, format, None, flip)?;
        Some(CsiFrame {
            width,
            height,
            data_type,
            bytes,
        })
    }

    fn reset(&mut self) {
        self.regs.clear();
    }

    fn reg(&self, addr: u16) -> u8 {
        self.regs.get(&addr).copied().unwrap_or(match addr {
            ID_HIGH => CHIP_ID.to_be_bytes()[0],
            ID_LOW => CHIP_ID.to_be_bytes()[1],
            BIT_DEPTH => 10,
            OUTPUT_WIDTH => 1600u16.to_be_bytes()[0],
            0x3209 => 1600u16.to_be_bytes()[1],
            OUTPUT_HEIGHT => 1200u16.to_be_bytes()[0],
            0x320b => 1200u16.to_be_bytes()[1],
            _ => 0,
        })
    }
}

impl I2cDevice for Sc2356 {
    fn start(&mut self, read: bool) -> bool {
        if !read {
            self.address_bytes = 0;
        }
        self.enabled
    }

    fn write(&mut self, byte: u8) -> bool {
        match self.address_bytes {
            0 => {
                self.pointer = u16::from(byte) << 8;
                self.address_bytes = 1;
            }
            1 => {
                self.pointer |= u16::from(byte);
                self.address_bytes = 2;
            }
            _ => {
                match self.pointer {
                    RESET if byte & 1 != 0 => self.reset(),
                    RESET | ID_HIGH | ID_LOW => {}
                    _ => {
                        self.regs.insert(self.pointer, byte);
                    }
                }
                self.pointer = self.pointer.wrapping_add(1);
            }
        }
        true
    }

    fn read(&mut self) -> u8 {
        let byte = self.reg(self.pointer);
        self.pointer = self.pointer.wrapping_add(1);
        byte
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    fn write(sensor: &mut Sc2356, bytes: &[u8]) {
        assert!(sensor.start(false));
        for &byte in bytes {
            assert!(sensor.write(byte));
        }
    }

    #[test]
    fn sccb_identity_reset_and_raw8_stream() {
        let mut sensor = Sc2356::default();
        assert!(!sensor.start(false));
        sensor.set_enabled(true);
        write(&mut sensor, &[0x31, 0x07, 0, 0]);
        write(&mut sensor, &[0x31, 0x07]);
        assert!(sensor.start(true));
        assert_eq!([sensor.read(), sensor.read()], [0xeb, 0x52]);
        sensor
            .set_picture(Picture {
                w: 1,
                h: 1,
                rgb: vec![0xf0, 0x80, 0x10],
            })
            .unwrap();
        write(&mut sensor, &[0x32, 0x08, 0, 2, 0, 2]);
        write(&mut sensor, &[0x30, 0x31, 8]);
        assert!(sensor.frame().is_none());
        write(&mut sensor, &[1, 0, 1]);
        let frame = sensor.frame().unwrap();
        assert_eq!((frame.width, frame.height, frame.data_type), (2, 2, 0x2a));
        assert_eq!(*frame.bytes, [0x10, 0x80, 0x80, 0xf0]);
        assert!(Arc::ptr_eq(&frame.bytes, &sensor.frame().unwrap().bytes));
        write(&mut sensor, &[1, 3, 1]);
        assert!(sensor.frame().is_none());
        write(&mut sensor, &[1, 0, 1]);
        sensor.set_enabled(false);
        sensor.set_enabled(true);
        assert!(sensor.frame().is_none());
    }

    #[test]
    fn raw10_packs_four_samples_and_their_low_bits() {
        let mut sensor = Sc2356::default();
        sensor.set_enabled(true);
        sensor
            .set_picture(Picture {
                w: 1,
                h: 1,
                rgb: vec![0xc0, 0x80, 0x40],
            })
            .unwrap();
        write(&mut sensor, &[0x32, 0x08, 0, 4, 0, 2]);
        write(&mut sensor, &[1, 0, 1]);
        let frame = sensor.frame().unwrap();
        assert_eq!(frame.data_type, 0x2b);
        assert_eq!(
            *frame.bytes,
            [0x40, 0x80, 0x40, 0x80, 0x99, 0x80, 0xc0, 0x80, 0xc0, 0xee]
        );
    }
}
