//! Unit QRCode I2C interface and decoded-data injection boundary.
use esp_periph::i2c::I2cDevice;

pub(super) struct QrCode {
    address: u8,
    status: u8,
    trigger_mode: u8,
    button_pressed: bool,
    data: Vec<u8>,
    pointer: u16,
    select_bytes: u8,
}

impl QrCode {
    pub(super) fn parse(mut fields: std::str::Split<'_, char>) -> Option<Self> {
        let status = fields.next()?.parse::<u8>().ok().filter(|value| *value <= 2)?;
        let trigger_mode = fields.next()?.parse::<u8>().ok().filter(|value| *value <= 1)?;
        let button_pressed = fields.next()?.parse().ok()?;
        let hex = fields.next()?;
        if !hex.is_ascii() || hex.len() > 1024 || !hex.len().is_multiple_of(2) || fields.next().is_some() {
            return None;
        }
        let data = (0..hex.len()).step_by(2)
            .map(|index| u8::from_str_radix(&hex[index..index + 2], 16))
            .collect::<Result<Vec<_>, _>>().ok()?;
        Some(Self {
            address: 0x21, status, trigger_mode, button_pressed, data,
            pointer: 0, select_bytes: 2,
        })
    }
}

impl I2cDevice for QrCode {
    fn address(&self, _: u8) -> u8 { self.address }

    fn start(&mut self, read: bool) -> bool {
        if !read {
            self.select_bytes = 2;
        }
        true
    }

    fn requested_address(&self, byte: u8) -> Option<u8> {
        (self.select_bytes == 0 && self.pointer == 0xff && (0x08..=0x77).contains(&byte))
            .then_some(byte)
    }

    fn write(&mut self, byte: u8) -> bool {
        match self.select_bytes {
            2 => {
                self.pointer = u16::from(byte);
                self.select_bytes -= 1;
                return true;
            }
            1 => {
                self.pointer |= u16::from(byte) << 8;
                self.select_bytes -= 1;
                return true;
            }
            _ => {}
        }
        match self.pointer {
            0 if byte <= 1 => self.status = u8::from(byte != 0 && !self.data.is_empty()),
            0x10 if byte == 0 => self.status = 0,
            0x30 if byte <= 1 => self.trigger_mode = byte,
            0xff if self.requested_address(byte).is_some() => self.address = byte,
            _ => return false,
        }
        self.pointer = self.pointer.wrapping_add(1);
        true
    }

    fn read(&mut self) -> u8 {
        let register = self.pointer;
        self.pointer = self.pointer.wrapping_add(1);
        let length = (self.data.len() as u16).to_le_bytes();
        match register {
            0x10 => self.status,
            0x20 => length[0],
            0x21 => length[1],
            0x30 => self.trigger_mode,
            0x40 => u8::from(!self.button_pressed),
            0xfe => 1,
            0xff => self.address,
            0x1000..=0x11ff => self.data.get(usize::from(register - 0x1000)).copied().unwrap_or(0xff),
            _ => 0xff,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_little_endian_window_and_returns_exact_payload() {
        let mut qr = QrCode::parse("1,0,true,4d352c".split(',')).unwrap();
        assert!(qr.start(false));
        assert!(qr.write(0) && qr.write(0x10));
        assert!(qr.start(true));
        assert_eq!([qr.read(), qr.read(), qr.read(), qr.read()], *b"M5,\xff");
        assert!(qr.start(false));
        assert!(qr.write(0x10) && qr.write(0) && qr.write(0));
        assert_eq!(qr.status, 0);
        assert!(QrCode::parse("1,0,true,f".split(',')).is_none());
    }
}
