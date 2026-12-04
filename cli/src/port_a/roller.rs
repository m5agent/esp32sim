//! I2C register plane shared by Roller485 and RollerCAN, including Lite.
pub(super) const ADDRESS: u8 = 0x64;

pub(super) struct Roller {
    write_end: Option<u8>,
    save_count: u64,
    calibration_busy: bool,
}

impl Roller {
    pub(super) fn parse(
        kind: &str,
        mut fields: std::str::Split<'_, char>,
    ) -> Option<(Self, [u8; 256])> {
        let family = match kind {
            "roller485" | "roller485-lite" => 1,
            "rollercan" | "rollercan-lite" => 2,
            _ => return None,
        };
        let mode = match fields.next()? {
            "speed" => 1,
            "position" => 2,
            "current" => 3,
            "dial" => 4,
            _ => return None,
        };
        let mut scaled = |limit: f64| {
            let value = fields.next()?.parse::<f64>().ok()?;
            (-limit..=limit).contains(&value).then(|| (value * 100.0).round() as i32)
        };
        let speed = scaled(2100.0)?;
        let position = scaled(3600.0)?;
        if fields.next().is_some() {
            return None;
        }

        let mut registers = [0; 256];
        registers[1] = mode;
        registers[0x12] = 40;
        registers[0x20..0x24].copy_from_slice(&120_000i32.to_le_bytes());
        registers[0x34..0x38].copy_from_slice(&1200i32.to_le_bytes());
        registers[0x38..0x3c].copy_from_slice(&30i32.to_le_bytes());
        registers[0x40..0x44].copy_from_slice(&speed.to_le_bytes());
        registers[0x50..0x54].copy_from_slice(&120_000i32.to_le_bytes());
        registers[0x80..0x84].copy_from_slice(&position.to_le_bytes());
        Self::expand_position(&mut registers);
        registers[0xe0..0xec].copy_from_slice(b"SIM-ROLLER00");
        registers[0xf4] = family;
        registers[0xfe] = 3;
        registers[0xff] = ADDRESS;
        Some((Self { write_end: None, save_count: 0, calibration_busy: false }, registers))
    }

    fn expand_position(registers: &mut [u8; 256]) {
        let position = i32::from_le_bytes(registers[0x80..0x84].try_into().unwrap());
        let turns = position.div_euclid(36_000);
        let angle = position.rem_euclid(36_000) as u16;
        registers[0x88..0x8c].copy_from_slice(&turns.to_le_bytes());
        registers[0x8c..0x8e].copy_from_slice(&angle.to_le_bytes());
    }

    fn write_end(register: u8) -> Option<u8> {
        Some(match register {
            0x00..=0x01 => 0x01,
            0x0a..=0x0b => 0x0b,
            0x0e..=0x0f => 0x0f,
            0x10..=0x12 => 0x12,
            0x20..=0x23 => 0x23,
            0x30..=0x33 => 0x33,
            0x3c..=0x43 => 0x43,
            0x50..=0x53 => 0x53,
            0x70..=0x7b => 0x7b,
            0x80..=0x83 => 0x83,
            0x88..=0x8d => 0x8d,
            0xa0..=0xab => 0xab,
            0xb0..=0xb3 => 0xb3,
            0xf0..=0xf2 | 0xff => register,
            _ => return None,
        })
    }

    pub(super) fn select(&mut self, register: u8) {
        self.write_end = Self::write_end(register);
    }

    pub(super) fn write(&mut self, registers: &mut [u8; 256], register: u8, byte: u8) -> bool {
        if self.write_end.is_none_or(|end| register > end) {
            return false;
        }
        let index = usize::from(register);
        match register {
            0x00 | 0x0a | 0x0e | 0x0f | 0x33 => {
                registers[index] = u8::from(byte != 0);
                if register == 0 && registers[0x0d] == 0 {
                    registers[0x0c] = registers[0];
                }
            }
            0x01 => {
                if (1..=4).contains(&byte) && registers[0x0d] & 2 == 0 {
                    registers[index] = byte;
                }
            }
            0x0b if byte != 0 => {
                registers[0x0d] &= !2;
                if registers[0x0d] == 0 {
                    registers[0x0c] = registers[0];
                }
            }
            0x0b => {}
            0x12 if byte > 100 => return false,
            0x80..=0x83 => {
                registers[index] = byte;
                Self::expand_position(registers);
            }
            0x88..=0x8d => {
                let previous = registers[index];
                registers[index] = byte;
                let turns = i32::from_le_bytes(registers[0x88..0x8c].try_into().unwrap());
                let angle = u16::from_le_bytes(registers[0x8c..0x8e].try_into().unwrap());
                if angle >= 36_000 {
                    registers[index] = previous;
                    return false;
                }
                let position = i64::from(turns) * 36_000 + i64::from(angle);
                let legacy = position.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32;
                registers[0x80..0x84].copy_from_slice(&legacy.to_le_bytes());
            }
            0xf0 => {
                if byte == 1 {
                    self.save_count = self.save_count.saturating_add(1);
                }
            }
            0xf1 => {
                if byte != 0 && registers[0x0d] & 1 == 0 {
                    self.calibration_busy = true;
                }
            }
            0xf2 => {
                if byte != 0 && !self.calibration_busy {
                    self.save_count = self.save_count.saturating_add(1);
                }
            }
            0xff if !(0x08..=0x77).contains(&byte) => return false,
            _ => registers[index] = byte,
        }
        if self.write_end == Some(register) {
            self.write_end = None;
        }
        true
    }

    pub(super) fn read(&mut self, registers: &[u8; 256], register: u8) -> u8 {
        if register == 0xf3 {
            // The fixture completes calibration after the guest observes busy.
            return u8::from(std::mem::take(&mut self.calibration_busy));
        }
        registers[usize::from(register)]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fixture_distinguishes_families_and_encodes_signed_position() {
        for (kind, id) in [
            ("roller485", 1), ("roller485-lite", 1),
            ("rollercan", 2), ("rollercan-lite", 2),
        ] {
            let (mut roller, mut regs) = Roller::parse(kind, "dial,-12.34,-1.0".split(',')).unwrap();
            assert_eq!([regs[0xf4], regs[0xfe], regs[0xff]], [id, 3, 0x64]);
            assert_eq!(&regs[0x40..0x44], &(-1234i32).to_le_bytes());
            assert_eq!(&regs[0x88..0x8c], &(-1i32).to_le_bytes());
            assert_eq!(&regs[0x8c..0x8e], &35_900u16.to_le_bytes());
            roller.select(0xf4);
            assert!(!roller.write(&mut regs, 0xf4, 42));
            roller.select(0xff);
            assert!(!roller.write(&mut regs, 0xff, 0x78));
            assert!(roller.write(&mut regs, 0xff, 0x65));
            assert_eq!(roller.read(&regs, 0xff), 0x65);
        }
        assert!(Roller::parse("roller485", "speed,2101,0".split(',')).is_none());
        assert!(Roller::parse("rollercan", "speed,0,NaN".split(',')).is_none());
    }
}
