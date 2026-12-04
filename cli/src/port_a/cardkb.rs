//! Original CardKB and CardKB v1.1 share a byte-oriented I2C key stream.

use esp_periph::i2c::I2cDevice;
use std::collections::VecDeque;

pub(super) struct CardKb {
    keys: VecDeque<u8>,
    register: Option<u8>,
    startup: bool,
    firmware: u8,
}

impl CardKb {
    pub(super) fn parse(mut fields: std::str::Split<'_, char>) -> Option<Self> {
        let firmware = fields.next()?.parse().ok()?;
        let mut keys = VecDeque::new();
        for field in fields {
            if keys.len() == 64 {
                return None;
            }
            keys.push_back(field.parse::<u8>().ok().filter(|key| *key != 0)?);
        }
        Some(Self {
            keys,
            register: None,
            startup: true,
            firmware,
        })
    }
}

impl I2cDevice for CardKb {
    fn start(&mut self, read: bool) -> bool {
        if !read {
            self.register = None;
        }
        true
    }

    fn write(&mut self, register: u8) -> bool {
        if self.register.is_none() {
            self.register = Some(register);
        }
        true
    }

    fn read(&mut self) -> u8 {
        match self.register {
            Some(0x02) => 0,
            Some(0xf1) => self.firmware,
            Some(_) => 0xff,
            None if self.startup => {
                self.startup = false;
                0
            }
            None => self.keys.pop_front().unwrap_or(0),
        }
    }

    fn stop(&mut self) {
        self.register = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn legacy_probe_leaves_the_fifo_for_raw_reads() {
        assert!(CardKb::parse("1,0".split(',')).is_none());
        let mut keyboard = CardKb::parse("1,65,180".split(',')).unwrap();
        keyboard.start(false);
        assert!(keyboard.write(2));
        keyboard.start(true);
        assert_eq!(keyboard.read(), 0);
        keyboard.stop();
        assert_eq!(keyboard.read(), 0);
        assert_eq!(keyboard.read(), 65);
        assert_eq!(keyboard.read(), 180);
        assert_eq!(keyboard.read(), 0);
    }
}
