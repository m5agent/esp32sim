//! MLX90640 word transport using the supplied EEPROM and alternating subpages.

use esp_periph::i2c::I2cDevice;

const WORDS: usize = 832;
const STATUS: u16 = 0x8000;
const CONTROL: u16 = 0x800d;

pub(super) struct Thermal {
    eeprom: Vec<u16>,
    frames: [Vec<u16>; 2],
    control: u16,
    page: usize,
    ready: bool,
    now: u64,
    deadline: Option<u64>,
    register: u16,
    address_bytes: u8,
    high: Option<u8>,
    read_word: Option<u16>,
}

impl Thermal {
    pub(super) fn parse(mut fields: std::str::Split<'_, char>) -> Option<Self> {
        let control = fields.next()?.parse().ok()?;
        let eeprom = parse_words(fields.next()?)?;
        let frames = [parse_words(fields.next()?)?, parse_words(fields.next()?)?];
        if fields.next().is_some() {
            return None;
        }
        Some(Self {
            eeprom,
            frames,
            control,
            page: 0,
            ready: true,
            now: 0,
            deadline: None,
            register: 0,
            address_bytes: 0,
            high: None,
            read_word: None,
        })
    }

    fn word(&self) -> u16 {
        match self.register {
            STATUS => self.page as u16 | (u16::from(self.ready) << 3),
            CONTROL => self.control,
            0x0400..=0x073f => self.frames[self.page][usize::from(self.register - 0x0400)],
            0x2400..=0x273f => self.eeprom[usize::from(self.register - 0x2400)],
            _ => 0,
        }
    }
}

fn parse_words(hex: &str) -> Option<Vec<u16>> {
    if !hex.is_ascii() || hex.len() != WORDS * 4 {
        return None;
    }
    (0..hex.len())
        .step_by(4)
        .map(|index| u16::from_str_radix(&hex[index..index + 4], 16).ok())
        .collect()
}

impl I2cDevice for Thermal {
    fn synchronize_time(&mut self, nanos: u64) {
        self.now = nanos;
        if self.deadline.is_some_and(|deadline| nanos >= deadline) {
            self.deadline = None;
            self.page ^= 1;
            self.ready = true;
        }
    }

    fn start(&mut self, read: bool) -> bool {
        self.high = None;
        self.read_word = None;
        if !read {
            self.address_bytes = 0;
        }
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        if self.address_bytes < 2 {
            self.register = (self.register << 8) | u16::from(byte);
            self.address_bytes += 1;
            return true;
        }
        if !matches!(self.register, STATUS | CONTROL) {
            return false;
        }
        let Some(high) = self.high.take() else {
            self.high = Some(byte);
            return true;
        };
        let word = u16::from_be_bytes([high, byte]);
        if self.register == CONTROL {
            self.control = word;
        } else if self.ready && word & 8 == 0 {
            self.ready = false;
            let rate = (self.control >> 7) & 7;
            self.deadline = Some(self.now.saturating_add(2_000_000_000 >> rate));
        }
        self.register = self.register.wrapping_add(1);
        true
    }

    fn read(&mut self) -> u8 {
        if let Some(word) = self.read_word.take() {
            self.register = self.register.wrapping_add(1);
            return word.to_be_bytes()[1];
        }
        let word = self.word();
        self.read_word = Some(word);
        word.to_be_bytes()[0]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fixture_words_and_subpage_clock() {
        assert!(parse_words("ab").is_none());
        let calibration = "a05c".repeat(WORDS);
        let frame = "0000".repeat(WORDS);
        let spec = format!("6401,{calibration},{frame},{calibration}");
        let mut model = Thermal::parse(spec.split(',')).unwrap();
        assert!(model.start(false));
        assert!(model.write(0x24));
        assert!(model.write(0x00));
        assert!(!model.write(0));
        assert!(model.start(true));
        assert_eq!(
            [model.read(), model.read(), model.read(), model.read()],
            [0xa0, 0x5c, 0xa0, 0x5c]
        );
        model.start(false);
        for b in [0x80, 0, 0, 0x30] {
            assert!(model.write(b));
        }
        model.synchronize_time(model.deadline.unwrap());
        assert_eq!(model.page, 1);
        assert!(model.ready);
    }
}
