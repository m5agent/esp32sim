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
            Self::Rtc(_) | Self::QrCode(_) | Self::Ads1115(_) | Self::ReadOnly => false,
