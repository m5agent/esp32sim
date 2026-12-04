//! The three HX711 Grove controllers use distinct register layouts.
pub(super) enum Scales {
    Weight,
    Mini,
    Integrated,
}

impl Scales {
    pub(super) fn parse(name: &str, mut fields: std::str::Split<'_, char>) -> Option<(Self, [u8; 256])> {
        let mut regs = [0; 256];
        let weight: f32 = fields.next()?.parse().ok()?;
        let (model, limit) = match name {
            "weight-i2c" => {
                let raw: u32 = fields.next()?.parse().ok()?;
                regs[..4].copy_from_slice(&raw.to_le_bytes());
                regs[0xfe] = fields.next()?.parse().ok()?;
                (Self::Weight, 1_000_000.0)
            }
            "mini-scales" => {
                let raw: u32 = fields.next()?.parse().ok()?;
                regs[..4].copy_from_slice(&raw.to_le_bytes());
                regs[0x20] = 1; // Normally released, active-low hardware.
                regs[0xfe] = 1;
                (Self::Mini, 5000.0)
            }
            "scales" => {
                let raw: i32 = fields.next()?.parse().ok()?;
                if !(-8_388_608..=8_388_607).contains(&raw) {
                    return None;
                }
                regs[0x10..0x14].copy_from_slice(&raw.to_be_bytes());
                regs[0x22] = fields.next()?.parse().ok()?;
                regs[0xfe] = 2;
                (Self::Integrated, 20_000.0)
            }
            _ => return None,
        };
        if !(-limit..=limit).contains(&weight) || fields.next().is_some() {
            return None;
        }
        regs[0xff] = 0x26;
        model.set_weight(&mut regs, weight);
        Some((model, regs))
    }

    fn set_weight(&self, regs: &mut [u8; 256], grams: f32) {
        match self {
            Self::Integrated => regs[0x14..0x18].copy_from_slice(&((grams * 100.0).round() as i32).to_be_bytes()),
            Self::Mini | Self::Weight => regs[0x10..0x14].copy_from_slice(&grams.to_le_bytes()),
        }
        if matches!(self, Self::Weight) {
            regs[0x60..0x64].copy_from_slice(&((grams * 100.0).round() as i32).to_le_bytes());
            let text = format!("{grams:.3}");
            regs[0x70..0x80].fill(0);
            regs[0x70..0x70 + text.len()].copy_from_slice(text.as_bytes());
        }
    }

    pub(super) fn write(&self, regs: &mut [u8; 256], register: u8, byte: u8) -> bool {
        let index = usize::from(register);
        if register == 0xff && (0x08..=0x77).contains(&byte) {
            regs[index] = byte;
            return true;
        }
        match self {
            Self::Weight | Self::Mini => match register {
                0x30..=0x32 if matches!(self, Self::Mini) => regs[index] = byte,
                0x40..=0x43 => regs[index] = byte,
                0x50 if byte == 1 => self.set_weight(regs, 0.0),
                0x80 if byte <= 1 => regs[index] = byte,
                0x81 if byte <= 50 => regs[index] = byte,
                0x82 if byte <= 99 => regs[index] = byte,
                _ => return false,
            },
            Self::Integrated => match register {
                0x10..=0x13 | 0x18..=0x1b | 0x25 | 0x30..=0x33 | 0x50..=0x52 => regs[index] = byte,
                0x24 if byte == 1 => {
                    regs.copy_within(0x10..0x14, 0x18);
                    self.set_weight(regs, 0.0);
                }
                _ => return false,
            },
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scale_variants_keep_distinct_signed_weight_formats() {
        let (weight, mut regs) = Scales::parse("weight-i2c", "-123.5,123456,4".split(',')).unwrap();
        assert_eq!(&regs[0x10..0x14], &(-123.5f32).to_le_bytes());
        assert_eq!(&regs[0x60..0x64], &(-12350i32).to_le_bytes());
        assert!(weight.write(&mut regs, 0x50, 1));
        assert_eq!(&regs[0x60..0x64], &[0; 4]);
        let (scales, mut regs) = Scales::parse("scales", "-42.5,-777,0".split(',')).unwrap();
        assert_eq!(&regs[0x10..0x14], &(-777i32).to_be_bytes());
        assert_eq!(&regs[0x14..0x18], &(-4250i32).to_be_bytes());
        assert!(scales.write(&mut regs, 0x24, 1));
        assert_eq!(&regs[0x18..0x1c], &(-777i32).to_be_bytes());
        let (_, regs) = Scales::parse("mini-scales", "3.5,120000".split(',')).unwrap();
        assert_eq!(&regs[0x10..0x14], &3.5f32.to_le_bytes());
        assert_eq!(regs[0x20], 1);
    }
}
