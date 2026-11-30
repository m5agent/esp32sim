//! CardKB's one-byte I²C key FIFO on CoreS3 Port A.
use esp_periph::i2c::I2cDevice;
use esp_soc::json::Json;
use std::{cell::RefCell, collections::VecDeque, rc::Rc};

pub(super) const ADDRESS: u8 = 0x5f;

#[derive(Default)]
pub(super) struct CardKb {
    keys: VecDeque<u8>,
    read_keys: u64,
}

impl CardKb {
    pub fn queue(&mut self, value: &str) -> bool {
        let [key] = value.as_bytes() else { return false };
        if !(0x20..=0x7e).contains(key) || self.keys.len() >= 16 { return false; }
        self.keys.push_back(*key);
        true
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("pending", Json::counter(self.keys.len() as u64)),
            ("keys-read", Json::counter(self.read_keys)),
        ])
    }
}

pub(super) struct Port(pub Rc<RefCell<CardKb>>);

impl I2cDevice for Port {
    fn pins(&self) -> Option<(u8, u8)> { Some((2, 1)) }
    fn write(&mut self, _byte: u8) -> bool { true }
    fn read(&mut self) -> u8 {
        let mut state = self.0.borrow_mut();
        if let Some(key) = state.keys.pop_front() {
            state.read_keys += 1;
            key
        } else {
            0
        }
    }
}
