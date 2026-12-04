//! Sensirion SCD40 and SCD41 I2C sample, CRC, and configuration commands.

use super::tvoc::crc;
use esp_periph::i2c::I2cDevice;

pub(super) struct Scd {
    words: [u16; 3],
    data_ready: bool,
    enabled: bool,
    periodic: u64,
    due: Option<u64>,
    now: u64,
    settings: [u16; 4],
    saved: [u16; 4],
    serial: [u16; 3],
    command: u16,
    tx: [u8; 5],
    offset: usize,
    reply: [u8; 9],
    reply_len: usize,
    sleeping: bool,
}

impl Scd {
    pub(super) fn parse(kind: &str, mut fields: std::str::Split<'_, char>) -> Option<Self> {
        let co2 = fields
            .next()?
            .parse::<u16>()
            .ok()
            .filter(|v| (400..=5000).contains(v))?;
        let temp = fields
            .next()?
            .parse::<f64>()
            .ok()
            .filter(|v| (-10.0..=60.0).contains(v))?;
        let humidity = fields
            .next()?
            .parse::<f64>()
            .ok()
            .filter(|v| (0.0..=95.0).contains(v))?;
        let enabled = fields.next()?.parse::<bool>().ok()?;
        if fields.next().is_some() {
            return None;
        }
        let temp = ((temp + 45.0) / 175.0 * 65535.0).round() as u16;
        let humidity = (humidity * 655.35).round() as u16;
        Some(Self {
            words: [co2, temp, humidity],
            data_ready: enabled,
            enabled,
            periodic: 0,
            due: None,
            now: 0,
            settings: [0, 0, 0, 1],
            saved: [0, 0, 0, 1],
            serial: [if kind == "co2l" { 0x41 } else { 0x40 }, 1, 1],
            command: 0,
            tx: [0; 5],
            offset: 0,
            reply: [0; 9],
            reply_len: 0,
            sleeping: false,
        })
    }

    fn execute(&mut self) -> bool {
        if self.sleeping && self.command != 0x36f6 {
            return false;
        }
        match self.command {
            0x21b1 | 0x21ac => {
                self.periodic = if self.command == 0x21ac {
                    30_000_000_000
                } else {
                    5_000_000_000
                };
                self.due = Some(self.now.saturating_add(self.periodic));
                self.data_ready = self.enabled;
            }
            0x3f86 => {
                self.periodic = 0;
                self.due = None;
                self.data_ready = false;
            }
            0x219d | 0x2196 => {
                self.due = Some(self.now.saturating_add(if self.command == 0x219d {
                    5_000_000_000
                } else {
                    50_000_000
                }))
            }
            0x3646 | 0x3632 => {
                if self.command == 0x3632 {
                    self.saved = [0, 0, 0, 1];
                }
                self.settings = self.saved;
                self.periodic = 0;
                self.due = None;
                self.data_ready = false;
            }
            0x3615 => self.saved = self.settings,
            0x36e0 => {
                self.sleeping = true;
                self.due = None;
                self.data_ready = false;
            }
            0x36f6 => self.sleeping = false,
            0xe4b8 | 0xec05 | 0x2318 | 0x2322 | 0x2313 | 0x3682 | 0x3639 | 0x241d | 0x2427
            | 0xe000 | 0x2416 | 0x362f => {}
            _ => return false,
        }
        true
    }

    fn prepare_read(&mut self) -> bool {
        let ready = [u16::from(self.data_ready)];
        let offset = [self.settings[0]];
        let altitude = [self.settings[1]];
        let asc = [self.settings[3]];
        let words: &[u16] = match self.command {
            0xe4b8 => &ready,
            0xec05 => {
                self.data_ready = false;
                &self.words
            }
            0x2318 => &offset,
            0x2322 => &altitude,
            0x2313 => &asc,
            0x3682 => &self.serial,
            0x3639 => &[0],
            0x362f => &[0x8000],
            _ => return false,
        };
        self.reply_len = words.len() * 3;
        for (index, word) in words.iter().enumerate() {
            let bytes = word.to_be_bytes();
            self.reply[index * 3..][..3].copy_from_slice(&[bytes[0], bytes[1], crc(bytes)]);
        }
        true
    }
}

impl I2cDevice for Scd {
    fn synchronize_time(&mut self, nanos: u64) {
        self.now = nanos;
        if self.due.is_some_and(|due| nanos >= due) {
            self.data_ready = self.enabled;
            self.due = (self.periodic != 0).then(|| nanos.saturating_add(self.periodic));
        }
    }
    fn start(&mut self, read: bool) -> bool {
        self.offset = 0;
        !read || self.prepare_read()
    }
    fn write(&mut self, byte: u8) -> bool {
        if self.offset >= self.tx.len() {
            return false;
        }
        self.tx[self.offset] = byte;
        self.offset += 1;
        if self.offset == 1 {
            return true;
        }
        if self.offset == 2 {
            self.command = u16::from_be_bytes([self.tx[0], self.tx[1]]);
            return self.execute();
        }
        let setting = match self.command {
            0x241d => Some(0),
            0x2427 => Some(1),
            0xe000 => Some(2),
            0x2416 => Some(3),
            0x362f => None,
            _ => return false,
        };
        if self.offset == 5 {
            let value = [self.tx[2], self.tx[3]];
            if crc(value) != self.tx[4] {
                return false;
            }
            if let Some(index) = setting {
                self.settings[index] = u16::from_be_bytes(value);
            }
        }
        true
    }
    fn read(&mut self) -> u8 {
        let value = self.reply[..self.reply_len]
            .get(self.offset)
            .copied()
            .unwrap_or(0xff);
        self.offset += 1;
        value
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn measured_sample_frame_has_crc_and_fixture_readiness() {
        for kind in ["co2", "co2l"] {
            let mut sensor = Scd::parse(kind, "600,25,44,true".split(',')).unwrap();
            assert!(sensor.write(0xec) && sensor.write(5));
            assert!(sensor.start(true));
            assert_eq!(
                [sensor.read(), sensor.read(), sensor.read()],
                [2, 88, crc([2, 88])]
            );
            assert!(!sensor.data_ready);
        }
        assert!(Scd::parse("co2l", "600,91,44,true".split(',')).is_none());
    }
}
