//! Sensirion SGP30 TVOC command, timing, and CRC transport.

use esp_periph::i2c::I2cDevice;

pub(super) struct Tvoc {
    fixture: [u16; 4],
    baseline: [u16; 2],
    humidity: u16,
    iaq_start: Option<u64>,
    now: u64,
    due: u64,
    tx: [u8; 8],
    tx_len: usize,
    rx: [u8; 9],
    rx_len: usize,
    cursor: usize,
}

impl Tvoc {
    pub(super) fn parse(mut fields: std::str::Split<'_, char>) -> Option<Self> {
        let mut fixture = [0; 4];
        for value in &mut fixture {
            *value = fields.next()?.parse().ok()?;
        }
        if fields.next().is_some() {
            return None;
        }
        Some(Self {
            fixture,
            baseline: [0; 2],
            humidity: 0,
            iaq_start: None,
            now: 0,
            due: 0,
            tx: [0; 8],
            tx_len: 0,
            rx: [0; 9],
            rx_len: 0,
            cursor: 0,
        })
    }

    fn reply(&mut self, delay_ms: u64, words: &[u16]) {
        self.due = self.now.saturating_add(delay_ms * 1_000_000);
        self.rx_len = words.len() * 3;
        for (index, word) in words.iter().enumerate() {
            let bytes = word.to_be_bytes();
            self.rx[index * 3..][..3].copy_from_slice(&[bytes[0], bytes[1], crc(bytes)]);
        }
    }

    fn execute(&mut self, command: u16) -> bool {
        match command {
            0x2003 => {
                self.iaq_start = Some(self.now);
                self.reply(10, &[]);
            }
            0x2008 => {
                let Some(start) = self.iaq_start else {
                    return false;
                };
                let data = if self.now.saturating_sub(start) < 15_000_000_000 {
                    [400, 0]
                } else {
                    [self.fixture[0], self.fixture[1]]
                };
                self.reply(12, &data);
            }
            0x2015 => self.reply(10, &[self.baseline[0], self.baseline[1]]),
            0x2032 => self.reply(220, &[0xd400]),
            0x202f => self.reply(2, &[0x22]),
            0x2050 => self.reply(25, &[self.fixture[2], self.fixture[3]]),
            0x20b3 => self.reply(10, &[self.baseline[1]]),
            0x3682 => self.reply(1, &[1, 2, 3]),
            0x201e | 0x2061 | 0x2077 => self.reply(10, &[]),
            _ => return false,
        }
        true
    }
}

pub(super) fn crc(bytes: [u8; 2]) -> u8 {
    bytes.into_iter().fold(0xff, |crc, byte| {
        (0..8).fold(crc ^ byte, |crc, _| {
            (crc << 1) ^ if crc & 0x80 != 0 { 0x31 } else { 0 }
        })
    })
}

impl I2cDevice for Tvoc {
    fn synchronize_time(&mut self, nanos: u64) {
        self.now = nanos;
    }

    fn start(&mut self, read: bool) -> bool {
        self.cursor = 0;
        if read {
            self.rx_len != 0 && self.now >= self.due
        } else {
            self.tx_len = 0;
            true
        }
    }

    fn write(&mut self, byte: u8) -> bool {
        if self.tx_len >= self.tx.len() {
            return false;
        }
        self.tx[self.tx_len] = byte;
        self.tx_len += 1;
        if self.tx_len < 2 {
            return true;
        }
        let command = u16::from_be_bytes([self.tx[0], self.tx[1]]);
        if self.tx_len == 2 {
            return self.execute(command);
        }
        let words = match command {
            0x201e => 2,
            0x2061 | 0x2077 => 1,
            _ => return false,
        };
        if self.tx_len > 2 + words * 3 {
            return false;
        }
        if self.tx_len != 2 + words * 3 {
            return true;
        }
        let mut args = [0; 2];
        for (index, value) in args.iter_mut().take(words).enumerate() {
            let base = index * 3 + 2;
            let bytes = [self.tx[base], self.tx[base + 1]];
            if crc(bytes) != self.tx[base + 2] {
                return false;
            }
            *value = u16::from_be_bytes(bytes);
        }
        match command {
            0x201e => self.baseline = [args[1], args[0]],
            0x2061 => self.humidity = args[0],
            0x2077 => self.baseline[1] = args[0],
            _ => unreachable!(),
        }
        true
    }

    fn read(&mut self) -> u8 {
        if self.cursor >= self.rx_len {
            return 0xff;
        }
        let value = self.rx[self.cursor];
        self.cursor += 1;
        value
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_and_measurement_delay() {
        assert_eq!(crc([0xbe, 0xef]), 0x92);
        let mut sensor = Tvoc::parse("500,24,48879,123".split(',')).unwrap();
        assert!(sensor.write(0x20) && sensor.write(0x50));
        assert!(!sensor.start(true));
        sensor.synchronize_time(25_000_000);
        assert!(sensor.start(true));
        assert_eq!(
            [sensor.read(), sensor.read(), sensor.read()],
            [0xbe, 0xef, 0x92]
        );
    }
}
