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
