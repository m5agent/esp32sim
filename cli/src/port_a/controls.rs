//! Register fixtures for the Step16 rotary control and TimerPWR.
use esp_periph::i2c::I2cDevice;
use esp_soc::devices::bm8563::{BM8563_ADDRESS, Bm8563};
use super::{analog::Analog, ads1115::Ads1115, pbhub::PbHub, qrcode::QrCode, roller::Roller, scales::Scales};

pub(super) enum Control {
    Roller(Roller),
    Step16,
    TimerPwr,
    PbHub(Box<PbHub>),
    Encoder8 { selected: u8 },
    ExtEncoder,
    Servos8,
    Rtc(Box<Bm8563>),
    Ads1115(Ads1115),
    ReadOnly,
    QrCode(QrCode),
    Analog(Analog),
    Scales(Scales),
    Peripheral(Box<dyn I2cDevice>),
}

impl Control {
    pub(super) fn parse(
        name: &str,
        mut fields: std::str::Split<'_, char>,
    ) -> Option<(Self, u8, [u8; 256])> {
        let mut regs = [0; 256];
        let (model, address) = match name {
            "step16" => {
                regs[0] = bounded_byte(fields.next()?, 15)?;
                regs[0x10] = fields.next()?.parse().ok()?;
                regs[0x20] = bounded_byte(fields.next()?, 100)?;
                regs[0x30] = bounded_byte(fields.next()?, 1)?;
                let rgb = fields.next()?.parse::<u32>().ok().filter(|value| *value <= 0xff_ffff)?;
                regs[0x50..0x53].copy_from_slice(&rgb.to_be_bytes()[1..]);
                regs[0x40] = u8::from(fields.next()?.parse::<bool>().ok()?);
                regs[0x41] = fields.next()?.parse().ok()?;
                (Self::Step16, 0x48)
            }
            "timerpwr" => {
                for base in [0x30, 0x80] {
                    let mut time = fields.next()?.split(':');
                    regs[base] = time.next()?.parse().ok()?;
                    regs[base + 1] = bounded_byte(time.next()?, 59)?;
                    regs[base + 2] = bounded_byte(time.next()?, 59)?;
                    if time.next().is_some() {
                        return None;
                    }
                }
                for (base, maximum, scale) in [
                    (0x60, 24.0, 100.0), (0x64, 5000.0, 100.0),
                    (0x68, 24.0, 100.0), (0x6c, 5000.0, 100.0),
                    (0x70, 9000.0, 0.1), (0x74, 5000.0, 100.0),
                ] {
                    let value = fields.next()?.parse::<f64>().ok()?;
                    if !(0.0..=maximum).contains(&value) {
                        return None;
                    }
                    regs[base..base + 4].copy_from_slice(&((value * scale).round() as i32).to_le_bytes());
                }
                regs[0x90] = u8::from(fields.next()?.parse::<bool>().ok()?);
                regs[0] = u8::from(fields.next()?.parse::<bool>().ok()?);
                regs[1] = bounded_byte(fields.next()?, 1)?;
                let trigger = bounded_byte(fields.next()?, 7)?;
                regs[0x20..0x22].fill(trigger);
                regs[0x41] = bounded_byte(fields.next()?, 1)?;
                // The protocol and UIFlow driver both use active-low buttons.
                regs[0x10..0x12].fill(1);
                (Self::TimerPwr, 0x56)
            }
            "8encoder" => {
                for offset in (0..32).step_by(4) {
                    let count = fields.next()?.parse::<i32>().ok()?.to_le_bytes();
                    regs[offset..offset + 4].copy_from_slice(&count);
                    regs[0x20 + offset..0x24 + offset].copy_from_slice(&count);
                }
                for button in &mut regs[0x50..0x58] {
                    *button = u8::from(!fields.next()?.parse::<bool>().ok()?);
                }
                regs[0x60] = u8::from(fields.next()?.parse::<bool>().ok()?);
                (Self::Encoder8 { selected: 0 }, 0x41)
            }
            "extencoder" => {
                let count = fields.next()?.parse::<i32>().ok()?;
                set_ext_count(&mut regs, count);
                for base in [0x40, 0x50, 0x60] {
                    regs[base..base + 4].copy_from_slice(&fields.next()?.parse::<u32>().ok()?.to_le_bytes());
                }
                regs[0x70] = fields.next()?.parse().ok()?;
                regs[0xfe] = fields.next()?.parse().ok()?;
                (Self::ExtEncoder, 0x59)
            }
            "rtc" => {
                let mut rtc = Bm8563::new(1_000_000_000);
                if !rtc.set_unix_time(fields.next()?) {
                    return None;
                }
                let running: bool = fields.next()?.parse().ok()?;
                rtc.start(false);
                rtc.write(0);
                rtc.write(if running { 0 } else { 0x20 });
                (Self::Rtc(Box::new(rtc)), BM8563_ADDRESS)
            }
            "qrcode" => {
                return Some((Self::QrCode(QrCode::parse(fields)?), 0x21, regs));
            }
            "hbridge" | "hbridge-v11" | "mq" | "ain4-20ma" | "accel" => {
                let (model, address, regs) = Analog::parse(name, fields)?;
                return Some((Self::Analog(model), address, regs));
            }
            "weight-i2c" | "scales" | "mini-scales" => {
                let (model, regs) = Scales::parse(name, fields)?;
                return Some((Self::Scales(model), 0x26, regs));
            }
            "8servos" => (Self::Servos8, 0x25),
            "pbhub" | "pbhub-v11" => {
                let revision = if name == "pbhub" { 1 } else { 2 };
                regs[0xfe] = revision;
                regs[0xff] = 0x61;
                return Some((Self::PbHub(Box::new(PbHub::parse(revision, fields)?)), 0x61, regs));
            }
            _ => {
                let (roller, regs) = Roller::parse(name, fields)?;
                return Some((Self::Roller(roller), super::roller::ADDRESS, regs));
            }
        };
        if fields.next().is_some() {
            return None;
        }
        if !matches!(model, Self::ExtEncoder) {
            regs[0xfe] = 1;
        }
        regs[0xff] = address;
        Some((model, address, regs))
    }

    pub(super) fn select(&mut self, register: u8) {
        match self {
            Self::Roller(model) => model.select(register),
            Self::Ads1115(model) => model.select(register),
            Self::PbHub(model) => model.select(register),
            Self::Encoder8 { selected } => *selected = register,
            _ => {}
        }
    }

    pub(super) fn requested_address(&self, byte: u8) -> bool {
        match self {
            Self::PbHub(model) => model.requested_address(byte).is_some(),
            Self::Analog(model) => model.requested_address(byte),
            Self::ExtEncoder => (0x08..=0x77).contains(&byte),
            Self::Rtc(_) | Self::Peripheral(_) | Self::QrCode(_) | Self::Ads1115(_) | Self::ReadOnly => false,
            _ => (0x08..=0x77).contains(&byte),
        }
    }

    pub(super) fn write(&mut self, regs: &mut [u8; 256], register: u8, byte: u8) -> bool {
        let index = usize::from(register);
        match self {
            Self::Roller(model) => return model.write(regs, register, byte),
            Self::PbHub(model) => return model.write(regs, register, byte),
            Self::Rtc(_) | Self::Peripheral(_) | Self::QrCode(_) | Self::ReadOnly => return false,
            Self::Ads1115(model) => return model.write(byte),
            Self::Analog(model) => return model.write(regs, register, byte),
            Self::Scales(model) => return model.write(regs, register, byte),
            Self::Encoder8 { .. } => match register {
                0..=0x1f | 0x70..=0x8a => regs[index] = byte,
                0x40..=0x47 => {
                    if byte == 1 {
                        let base = (index - 0x40) * 4;
                        regs[base..base + 4].fill(0);
                        regs[0x20 + base..0x24 + base].fill(0);
                    }
                }
                0xff if (0x08..=0x77).contains(&byte) => regs[index] = byte,
                _ => return false,
            },
            Self::ExtEncoder => match register {
                0x30 if byte == 1 => set_ext_count(regs, 0),
                0x40..=0x43 | 0x50..=0x53 | 0x60..=0x63 | 0x70 => regs[index] = byte,
                0xff if (0x08..=0x77).contains(&byte) => regs[index] = byte,
                _ => return false,
            },
            Self::Servos8 => match register {
                0..=7 if byte <= 5 => regs[index] = byte,
                0x10..=0x17 if byte <= 1 => regs[index] = byte,
                0x50..=0x57 if byte <= 180 => regs[index] = byte,
                0x60..=0x87 | 0x90..=0x97 => regs[index] = byte,
                0xff if (0x08..=0x77).contains(&byte) => regs[index] = byte,
                _ => return false,
            },
            Self::Step16 => match register {
                0x10 | 0x41 | 0x50..=0x52 => regs[index] = byte,
                0x20 if byte <= 100 => regs[index] = byte,
                0x30 | 0x40 => regs[index] = byte & 1,
                0xf0 => {}
                0xff if (0x08..=0x77).contains(&byte) => regs[index] = byte,
                _ => return false,
            },
            Self::TimerPwr => match register {
                0 | 1 | 0x41 if byte <= 1 => regs[index] = byte,
                0x20 | 0x21 if byte <= 7 => regs[index] = byte,
                0x30 | 0x80 => regs[index] = byte,
                0x31 | 0x32 | 0x81 | 0x82 if byte <= 59 => regs[index] = byte,
                0x40 | 0xf0 => {}
                0xff if (0x08..=0x77).contains(&byte) => regs[index] = byte,
                _ => return false,
            },
        }
        true
    }

    pub(super) fn read(&mut self, regs: &mut [u8; 256], register: u8) -> u8 {
        match self {
            Self::Roller(model) => model.read(regs, register),
            Self::Ads1115(model) => model.read(),
            Self::Analog(model) => model.read(regs, register),
            Self::PbHub(model) => model.read(regs, register),
            Self::Encoder8 { selected } => {
                let index = usize::from(register);
                let value = regs[index];
                if (0x20..=0x3f).contains(&register) && register & 3 == 3
                    && *selected <= register - 3
                {
                    regs[index - 3..=index].fill(0);
                }
                value
            }
            _ => regs[usize::from(register)],
        }
    }
}

fn set_ext_count(regs: &mut [u8; 256], count: i32) {
    regs[0..4].copy_from_slice(&count.to_le_bytes());
    regs[0x10..0x14].copy_from_slice(&count.to_le_bytes());
    let ascii = count.to_string();
    regs[0x20..0x30].fill(0);
    regs[0x20..0x20 + ascii.len()].copy_from_slice(ascii.as_bytes());
}

fn bounded_byte(value: &str, max: u8) -> Option<u8> {
    value.parse().ok().filter(|value| *value <= max)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rtc_uses_virtual_bus_time_and_preserves_stop_bit() {
        for (running, second) in [(true, 2), (false, 0)] {
            let fixture = format!("1704067200,{running}");
            let (Control::Rtc(mut rtc), address, _) = Control::parse("rtc", fixture.split(',')).unwrap()
            else { panic!("expected RTC fixture") };
            assert_eq!(address, 0x51);
            rtc.advance_to(2_000_000_000);
            rtc.start(false);
            rtc.write(2);
            rtc.start(true);
            assert_eq!(rtc.read(), second);
        }
    }

    #[test]
    fn original_servos8_exposes_the_legacy_layout() {
        let mut fields = "8servos".split(',');
        let name = fields.next().unwrap();
        let (mut model, address, mut regs) = Control::parse(name, fields).unwrap();
        assert_eq!(address, 0x25);
        assert_eq!(regs[0xfe], 1);
        assert!(model.write(&mut regs, 0x50, 76));
        assert_eq!(regs[0x50], 76);
        assert!(!model.write(&mut regs, 0x20, 1));
    }

    #[test]
    fn encoder8_uses_signed_words_and_consumes_a_complete_increment() {
        let (mut model, _, mut regs) = Control::parse(
            "8encoder", "-41,2,3,4,5,6,7,8,true,false,false,false,false,false,false,false,true".split(','),
        ).unwrap();
        assert_eq!(&regs[..4], &(-41i32).to_le_bytes());
        assert_eq!((regs[0x50], regs[0x51], regs[0x60]), (0, 1, 1));
        model.select(0x23);
        model.read(&mut regs, 0x23);
        assert_eq!(&regs[0x20..0x24], &(-41i32).to_le_bytes());
        model.select(0x20);
        assert_eq!(std::array::from_fn(|offset| model.read(&mut regs, 0x20 + offset as u8)), (-41i32).to_le_bytes());
        assert_eq!(&regs[0x20..0x24], &[0; 4]);
    }

    #[test]
    fn external_encoder_preserves_full_unsigned_configuration_fields() {
        let (mut model, _, mut regs) = Control::parse(
            "extencoder", "-8192,4294967295,2000,10,1,2".split(','),
        ).unwrap();
        assert_eq!(&regs[..4], &(-8192i32).to_le_bytes());
        assert_eq!(&regs[0x40..0x44], &[0xff; 4]);
        assert!(model.write(&mut regs, 0x30, 1));
        assert_eq!(&regs[..4], &[0; 4]);
    }

    #[test]
    fn step16_parses_position_and_rgb_without_making_position_writable() {
        let (mut model, addr, mut regs) =
            Control::parse("step16", "13,254,60,1,1122867,true,255".split(',')).unwrap();
        assert_eq!((addr, regs[0], regs[0x20]), (0x48, 13, 60));
        assert_eq!(&regs[0x50..0x53], &[0x11, 0x22, 0x33]);
        assert!(!model.write(&mut regs, 0, 7));
        assert!(Control::parse("step16", "16,254,60,1,0,true,255".split(',')).is_none());
    }

    #[test]
    fn timerpwr_keeps_triggers_independent_and_scales_measurements() {
        let (mut model, addr, mut regs) = Control::parse(
            "timerpwr", "01:02:03,04:05:06,5.01,123,5,27,3770,75,true,false,1,3,0".split(','),
        ).unwrap();
        assert_eq!(addr, 0x56);
        assert_eq!(&regs[0x10..0x12], &[1, 1]);
        assert_eq!(&regs[0x60..0x64], &501i32.to_le_bytes());
        assert_eq!(&regs[0x70..0x74], &377i32.to_le_bytes());
        assert_eq!(&regs[0x80..0x83], &[4, 5, 6]);
        assert!(model.write(&mut regs, 0x21, 4));
        assert_eq!(&regs[0x20..0x22], &[3, 4]);
        assert!(!model.write(&mut regs, 0x70, 0));
        assert!(Control::parse("timerpwr", "01:02:60,00:00:00".split(',')).is_none());
    }
}
