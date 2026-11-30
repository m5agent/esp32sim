//! Unit 8Servos on CoreS3 Port A. Register layout follows UIFlow2's servos8.py.
use std::cell::RefCell;
use std::rc::Rc;

use esp_periph::i2c::{I2cDevice, Reg8Device};
use esp_soc::json::Json;

pub(super) const ADDRESS: u8 = 0x25;
const CHANNELS: usize = 8;
const MODE: usize = 0x00;
const ANGLE: usize = 0x50;
const RGB: usize = 0x70;

pub(super) struct Servos8(pub Reg8Device);

impl Default for Servos8 {
    fn default() -> Self {
        Self(Reg8Device::new("Unit 8Servos", &[(0xff, ADDRESS)]))
    }
}

impl Servos8 {
    pub fn state(&self) -> Json {
        let regs = &self.0.regs;
        Json::object([
            ("mode", Json::register_bytes(regs[MODE..MODE + CHANNELS].iter().copied())),
            ("angle", Json::register_bytes(regs[ANGLE..ANGLE + CHANNELS].iter().copied())),
            ("rgb", Json::Arr(regs[RGB..RGB + CHANNELS * 3].as_chunks::<3>().0.iter()
                .map(|color| Json::register_bytes(color.iter().copied())).collect())),
        ])
    }
}

pub(super) struct Servos8Port(pub Rc<RefCell<Servos8>>);

impl I2cDevice for Servos8Port {
    fn pins(&self) -> Option<(u8, u8)> { Some((2, 1)) }
    fn start(&mut self, read: bool) -> bool { self.0.borrow_mut().0.start(read) }
    fn write(&mut self, byte: u8) -> bool { self.0.borrow_mut().0.write(byte) }
    fn read(&mut self) -> u8 { self.0.borrow_mut().0.read() }
    fn stop(&mut self) { self.0.borrow_mut().0.stop(); }
}
