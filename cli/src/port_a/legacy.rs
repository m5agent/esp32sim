//! Legacy NCIR (MLX90614) SMBus word reads with packet error checking.

pub(super) struct Ncir {
    ambient: u16,
    object: u16,
}

impl Ncir {
    pub(super) fn parse(fields: &mut std::str::Split<'_, char>) -> Option<Self> {
        let mut temperature = |min, max| {
            let value = fields.next()?.parse::<f64>().ok()?;
            (min..=max).contains(&value).then(|| ((value + 273.15) / 0.02).round() as u16)
        };
        Some(Self {
            ambient: temperature(-40.0, 125.0)?,
            object: temperature(-70.0, 380.0)?,
        })
    }

    pub(super) fn read(&self, register: u8, offset: u16) -> u8 {
        let word = match register {
            6 => self.ambient,
            7 => self.object,
            _ => 0xffff,
        };
        let [low, high] = word.to_le_bytes();
        match offset {
            0 => low,
            1 => high,
            2 => {
                let mut crc = 0u8;
                for byte in [0xb4, register, 0xb5, low, high] {
                    crc ^= byte;
                    for _ in 0..8 {
                        crc = (crc << 1) ^ if crc & 0x80 != 0 { 7 } else { 0 };
                    }
                }
                crc
            }
            _ => 0xff,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::Ncir;

    #[test]
    fn reports_little_endian_smbus_words_with_pec() {
        let sensor = Ncir::parse(&mut "23.25:37.65".split(':')).unwrap();
        for (register, expected) in [(6, [0xe4, 0x39, 0xa8]), (7, [0xb4, 0x3c, 0xa9])] {
            assert_eq!(std::array::from_fn(|offset| sensor.read(register, offset as u16)), expected);
        }
        assert!(Ncir::parse(&mut "23.25:381".split(':')).is_none());
    }
}
