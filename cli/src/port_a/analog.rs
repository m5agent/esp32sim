//! Register fixtures for the HBridge, MQ, AIN4-20mA and ADXL345 Units.

pub(super) enum Analog {
    Hbridge,
    Mq,
    Ain,
    Accel([f64; 3]),
}

impl Analog {
    pub(super) fn parse(name: &str, mut fields: std::str::Split<'_, char>) -> Option<(Self, u8, [u8; 256])> {
        let mut regs = [0; 256];
        regs[0xfe] = 1;
        let (model, address) = match name {
            "hbridge" | "hbridge-v11" => {
                let mv = number(fields.next()?, 0.0, 3300.0)?;
                let current = number(fields.next()?, -1000.0, 1000.0)? as f32;
                regs[0x10] = (mv * 255.0 / 3300.0).round() as u8;
                put16(&mut regs, 0x20, (mv * 4095.0 / 3300.0).round() as u16);
                regs[0x30..0x34].copy_from_slice(&current.to_le_bytes());
                (Self::Hbridge, 0x20)
            }
            "mq" => {
                let sensor = number(fields.next()?, 0.0, 3300.0)?;
                let reference = number(fields.next()?, 1.0, 3300.0)?;
                let ntc = number(fields.next()?, 0.0, 3300.0)?;
                let ohms = number(fields.next()?, 0.0, 65535.0)?;
                let valid = fields.next()?.parse::<bool>().ok()?;
                let mode = fields.next()?.parse::<u8>().ok().filter(|value| *value <= 2)?;
                let led = fields.next()?.parse::<u8>().ok().filter(|value| *value <= 1)?;
                regs[0] = mode;
                regs[1] = led;
                regs[0x10] = fields.next()?.parse().ok()?;
                regs[0x11] = fields.next()?.parse().ok()?;
                for (mv, adc8, adc12) in [(sensor, 0x20, 0x30), (ntc, 0x50, 0x60)] {
                    let raw = (mv * 4095.0 / reference).round().min(4095.0) as u16;
                    regs[adc8] = (raw >> 4) as u8;
                    put16(&mut regs, adc12, raw);
                }
                // The hardware protocol uses a low register value for a valid sample.
                regs[0x40] = u8::from(valid);
                for (reg, value) in [(0x70, ohms), (0x80, reference), (0x82, sensor), (0x84, ntc)] {
                    put16(&mut regs, reg, value.round() as u16);
                }
                (Self::Mq, 0x11)
            }
            "ain4-20ma" => {
                let current = number(fields.next()?, 4.0, 20.0)?;
                let calibration = number(fields.next()?, 4.0, 20.0)?;
                let raw = fields.next()?.parse().ok()?;
                regs[0xfe] = fields.next()?.parse().ok()?;
                put16(&mut regs, 0, raw);
                put16(&mut regs, 0x20, (current * 100.0).round() as u16);
                put16(&mut regs, 0x30, (calibration * 100.0).round() as u16);
                (Self::Ain, 0x55)
            }
            "accel" => {
                let mut axes = [0.0; 3];
                for axis in &mut axes {
                    *axis = number(fields.next()?, -16.0, 16.0)?;
                }
                regs[0] = 0xe5;
                regs[0x2c] = 0x0a;
                regs[0x30] = fields.next()?.parse().ok()?;
                (Self::Accel(axes), 0x53)
            }
            _ => return None,
        };
        if fields.next().is_some() {
            return None;
        }
        regs[0xff] = address;
        Some((model, address, regs))
    }

    pub(super) fn requested_address(&self, byte: u8) -> bool {
        match self {
            Self::Hbridge => (0x20..=0x2f).contains(&byte),
            Self::Accel(_) => false,
            _ => (0x08..=0x77).contains(&byte),
        }
    }

    pub(super) fn write(&self, regs: &mut [u8; 256], register: u8, byte: u8) -> bool {
        let valid = match self {
            Self::Hbridge => register == 0 && byte <= 2 || (1..=5).contains(&register),
            Self::Mq => matches!(register, 0 if byte <= 2)
                || matches!(register, 1 if byte <= 1)
                || matches!(register, 0x10 | 0x11),
            Self::Ain => matches!(register, 0x30 | 0x31),
            Self::Accel(_) => matches!(register, 0x1d..=0x2e | 0x31 | 0x38),
        };
        if valid || register == 0xff && self.requested_address(byte) {
            regs[usize::from(register)] = byte;
            true
        } else {
            false
        }
    }

    pub(super) fn read(&self, regs: &mut [u8; 256], register: u8) -> u8 {
        if let Self::Accel(axes) = self {
            match register {
                0x30 => {
                    let source = regs[0x30];
                    regs[0x30] = 0;
                    return source;
                }
                0x32..=0x37 => {
                    if regs[0x2d] & 8 == 0 {
                        return 0;
                    }
                    let index = (register - 0x32) as usize;
                    let range = regs[0x31] & 3;
                    let full = regs[0x31] & 8 != 0;
                    let bits = if full { 10 + range } else { 10 };
                    let counts_per_g = if full { 256.0 } else { f64::from(256 >> range) };
                    let limit = 1i16 << (bits - 1);
                    let axis = index / 2;
                    let offset = f64::from(regs[0x1e + axis] as i8) / 64.0;
                    let mut value = (((axes[axis] + offset) * counts_per_g).round() as i16)
                        .clamp(-limit, limit - 1);
                    if regs[0x31] & 4 != 0 {
                        value <<= 16 - bits;
                    }
                    return value.to_le_bytes()[index % 2];
                }
                _ => {}
            }
        }
        regs[usize::from(register)]
    }
}

fn number(value: &str, min: f64, max: f64) -> Option<f64> {
    value.parse().ok().filter(|value| (min..=max).contains(value))
}

fn put16(registers: &mut [u8; 256], base: usize, word: u16) {
    registers[base..base + 2].copy_from_slice(&word.to_le_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hbridge_and_current_input_use_little_endian_telemetry() {
        let (model, address, mut regs) = Analog::parse("hbridge", "1650,-0.5".split(',')).unwrap();
        assert_eq!((address, regs[0x10]), (0x20, 128));
        assert_eq!(&regs[0x20..0x22], &2048u16.to_le_bytes());
        assert_eq!(&regs[0x30..0x34], &(-0.5f32).to_le_bytes());
        assert!(!model.write(&mut regs, 0x20, 0));
        let (_, addr, regs) = Analog::parse("ain4-20ma", "12.5,10,65535,1".split(',')).unwrap();
        assert_eq!(addr, 0x55);
        assert_eq!(&regs[0x20..0x22], &1250u16.to_le_bytes());
    }

    #[test]
    fn mq_has_active_high_validity_and_saturating_adc() {
        let (_, addr, regs) = Analog::parse("mq", "900,1100,1150,10000,true,0,0,30,5".split(',')).unwrap();
        assert_eq!((addr, regs[0x40], regs[0x50]), (0x11, 1, 255));
        assert_eq!(&regs[0x70..0x72], &10_000u16.to_le_bytes());
    }

    #[test]
    fn accel_applies_data_format_to_signed_samples() {
        let (model, _, mut regs) = Analog::parse("accel", "-3,0,1,64".split(',')).unwrap();
        assert_eq!(model.read(&mut regs, 0x30), 64);
        assert_eq!(model.read(&mut regs, 0x30), 0);
        assert!(model.write(&mut regs, 0x2d, 8));
        assert!(model.write(&mut regs, 0x31, 0x0b));
        assert_eq!([model.read(&mut regs, 0x32), model.read(&mut regs, 0x33)], (-768i16).to_le_bytes());
    }
}
