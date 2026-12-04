//! U181 BLDC Driver and U164 AC Measure, register behavior from host patch 0136.

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Bldc,
    AcMeasure,
    EncoderMotor(u8),
    DigiClock,
    KMeter,
}

impl Kind {
    pub fn parse(name: &str, mut fields: std::str::Split<'_, char>) -> Option<(Self, u8, [u8; 256])> {
        let mut regs = [0; 256];
        let (kind, address) = match name {
            "bldc-driver" => {
                regs[0] = fields.next()?.parse::<u8>().ok().filter(|mode| *mode <= 1)?;
                regs[0x60] = fields.next()?.parse().ok()?;
                regs[0x71] = fields.next()?.parse().ok()?;
                let pwm = fields.next()?.parse::<u16>().ok().filter(|value| *value <= 2047)?;
                let rpm = fields.next()?.parse::<f64>().ok().filter(|value| value.is_finite())?;
                regs[0x10..0x12].copy_from_slice(&pwm.to_le_bytes());
                set_speed(&mut regs, rpm);
                regs[0x80] = fields.next().map(str::parse::<u8>).transpose().ok()?.unwrap_or(0);
                (Self::Bldc, 0x65)
            }
            "ac-measure" => {
                let mut number = || fields.next()?.parse::<f64>().ok().filter(|value| value.is_finite());
                let voltage = number()?;
                let current = number()?;
                let active = number()?;
                let apparent = number()?;
                let factor = number()?;
                let kwh = number()?;
                regs.fill(0xff);
                for (base, width, text) in [
                    (0x00, 7, format!("{voltage:.1}")),
                    (0x10, 7, format!("{current:.2}")),
                    (0x20, 7, format!("{active:.0}")),
                    (0x30, 7, format!("{apparent:.0}")),
                    (0x40, 4, format!("{factor:.2}")),
                    (0x50, 11, format!("{kwh:.2}")),
                ] {
                    let n = text.len().min(width);
                    regs[base..base + width].fill(b' ');
                    regs[base + width - n..base + width].copy_from_slice(&text.as_bytes()[..n]);
                }
                for (base, value) in [(0x60, voltage * 100.0), (0x70, current * 1000.0)] {
                    regs[base..base + 2].copy_from_slice(&(value.round() as u16).to_le_bytes());
                }
                for (base, value) in [(0x80, active), (0x90, apparent), (0xb0, kwh)] {
                    regs[base..base + 4].copy_from_slice(&((value * 100.0).round() as u32).to_le_bytes());
                }
                regs[0xa0] = (factor * 100.0).round() as u8;
                regs[0xc0] = 0;
                regs[0xd0] = 0;
                regs[0xfc] = u8::from(fields.next()?.parse::<bool>().ok()?);
                (Self::AcMeasure, 0x42)
            }
            "encoder-motor-driver" | "encoder4-motor-driver" => {
                let (channels, address) = if name == "encoder-motor-driver" { (1, 0x2f) } else { (4, 0x24) };
                super::late_units::motor_defaults(&mut regs, channels);
                (Self::EncoderMotor(channels), address)
            }
            "digi-clock" => (Self::DigiClock, 0x30),
            "kmeter" => {
                for (index, min, max, scale) in [(0, -270.0, 1372.0, 16.0), (2, -40.0, 125.0, 256.0)] {
                    let value = fields.next()?.parse::<f64>().ok()?;
                    if !(min..=max).contains(&value) {
                        return None;
                    }
                    let word = (value * scale / if index == 0 { 4.0 } else { 16.0 }).round() as i16;
                    let encoded = word << if index == 0 { 2 } else { 4 };
                    regs[index..index + 2].copy_from_slice(&encoded.to_be_bytes());
                }
                regs[4..9].copy_from_slice(&[0x31, 0x85, 1, 0, 0x66]);
                (Self::KMeter, 0x66)
            }
            _ => return None,
        };
        if fields.next().is_some() {
            return None;
        }
        regs[0xfe] = 1;
        regs[0xff] = address;
        Some((kind, address, regs))
    }

    pub fn requested_address(self, regs: &[u8; 256], pointer: u8, byte: u8) -> Option<u8> {
        match self {
            Self::KMeter if pointer == 9 && byte == !regs[9] && (8..=0x77).contains(&regs[9]) => Some(regs[9]),
            Self::EncoderMotor(_) if pointer == 0xff && (8..=0x77).contains(&byte) => Some(byte),
            Self::Bldc | Self::AcMeasure if pointer == 0xff && (1..=0x7f).contains(&byte) => Some(byte),
            _ => None,
        }
    }

    pub fn write(self, regs: &mut [u8; 256], register: u8, byte: u8) -> bool {
        let offset = usize::from(register);
        match self {
            Self::Bldc => match register {
                0x00 if byte <= 1 => regs[offset] = byte,
                0x10..=0x11 | 0x40..=0x43 | 0x50..=0x5b | 0x60 | 0x70..=0x71 | 0xd0..=0xd3 => {
                    regs[offset] = byte;
                    if register == 0x11 {
                        let pwm = i16::from_le_bytes([regs[0x10], regs[0x11]]).clamp(0, 2047);
                        regs[0x10..0x12].copy_from_slice(&pwm.to_le_bytes());
                    } else if register == 0x43 {
                        let value = f32::from_le_bytes([regs[0x40], regs[0x41], regs[0x42], byte]);
                        if value.is_finite() { set_speed(regs, f64::from(value)); }
                    } else if register == 0xd3 {
                        let value = i32::from_le_bytes([regs[0xd0], regs[0xd1], regs[0xd2], byte]);
                        set_speed(regs, f64::from(value));
                    }
                }
                0xf0 => {}
                0xff if (1..=0x7f).contains(&byte) => regs[0xff] = byte,
                _ => return false,
            },
            Self::AcMeasure => match register {
                0xc0 | 0xd0 => regs[offset] = byte,
                0xe0 | 0xfd => {}
                0xff if (1..=0x7f).contains(&byte) => regs[0xff] = byte,
                _ => return false,
            },
            _ => return super::late_units::write(self, regs, register, byte),
        }
        true
    }
}

fn set_speed(regs: &mut [u8; 256], rpm: f64) {
    let frequency = rpm / 60.0;
    for (base, value) in [(0x20, rpm), (0x30, frequency), (0x40, rpm)] {
        regs[base..base + 4].copy_from_slice(&(value as f32).to_le_bytes());
    }
    for (base, value) in [(0x90, rpm), (0xa0, frequency), (0xd0, rpm)] {
        regs[base..base + 4].copy_from_slice(&(value.round() as i32).to_le_bytes());
    }
    for (base, value) in [(0xb0, rpm), (0xc0, frequency)] {
        let text = format!("{value:.2}");
        let n = text.len().min(15);
        regs[base..base + 16].fill(0);
        regs[base..base + n].copy_from_slice(&text.as_bytes()[..n]);
    }
}
