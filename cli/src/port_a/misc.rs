//! Simple register files for the rotary, relay, DDS and KMeter ISO Units.

use esp_periph::i2c::I2cDevice;

enum Kind {
    Encoder,
    Scroll,
    Relay,
    Kmeter,
    Dds {
        frequencies: [u32; 2],
        phases: [u16; 2],
        bytes: [u8; 6],
    },
}

pub(super) struct Device {
    kind: Kind,
    regs: [u8; 256],
    address: u8,
    register: u8,
    offset: u8,
    select: bool,
}

impl Device {
    pub(super) fn parse(name: &str, mut fields: std::str::Split<'_, char>) -> Option<Self> {
        let mut regs = [0; 256];
        regs[0xfe] = 1;
        let (kind, address) = match name {
            "encoder" => {
                let count = fields.next()?.parse::<i16>().ok()?;
                regs[0x10..0x12].copy_from_slice(&count.to_le_bytes());
                regs[0x20] = u8::from(!fields.next()?.parse::<bool>().ok()?);
                (Kind::Encoder, 0x40)
            }
            "scroll" => {
                let count = fields.next()?.parse::<i32>().ok()?;
                for base in [0x10, 0x50] {
                    regs[base..base + 4].copy_from_slice(&count.to_le_bytes());
                }
                regs[0x20] = u8::from(!fields.next()?.parse::<bool>().ok()?);
                regs[0x60] = u8::from(count >= 0);
                (Kind::Scroll, 0x40)
            }
            "acssr" => {
                regs[0xfe] = fields.next()?.parse().ok()?;
                (Kind::Relay, 0x50)
            }
            "kmeter-iso-v11" => {
                let thermocouple = bounded(fields.next()?, -200.0, 1350.0)?;
                let internal = bounded(fields.next()?, -40.0, 125.0)?;
                regs[0x20] = u8::from(!fields.next()?.parse::<bool>().ok()?);
                for (index, celsius) in [thermocouple, internal].into_iter().enumerate() {
                    for scale in 0..2 {
                        let value = if scale == 0 {
                            celsius
                        } else {
                            celsius * 1.8 + 32.0
                        };
                        let base = index * 0x10 + scale * 4;
                        regs[base..base + 4]
                            .copy_from_slice(&((value * 100.0).round() as i32).to_le_bytes());
                        let text = format!("{value:.2}");
                        let base = 0x30 + index * 0x20 + scale * 0x10;
                        regs[base..base + text.len()].copy_from_slice(text.as_bytes());
                    }
                }
                (Kind::Kmeter, 0x66)
            }
            "dds" => {
                let waveform = fields
                    .next()?
                    .parse::<u8>()
                    .ok()
                    .filter(|value| (1..=5).contains(value))?;
                let freq = bounded(fields.next()?, 0.0, 1_000_000.0)?;
                let phase = bounded(fields.next()?, 0.0, 360.0)?;
                let i = usize::from(
                    fields
                        .next()?
                        .parse::<u8>()
                        .ok()
                        .filter(|value| *value <= 1)?,
                );
                let j = usize::from(
                    fields
                        .next()?
                        .parse::<u8>()
                        .ok()
                        .filter(|value| *value <= 1)?,
                );
                regs[0x20] = 0x80 | waveform;
                regs[0x21] = 0x80 | ((i as u8) << 6) | ((j as u8) << 5);
                let mut frequencies = [0; 2];
                let mut phases = [0; 2];
                frequencies[i] = (freq * 268_435_456.0 / 10_000_000.0) as u32;
                phases[j] = (phase * 2048.0 / 360.0) as u16 & 0x0fff;
                (
                    Kind::Dds {
                        frequencies,
                        phases,
                        bytes: [0; 6],
                    },
                    0x31,
                )
            }
            _ => return None,
        };
        if fields.next().is_some() {
            return None;
        }
        Some(Self {
            kind,
            regs,
            address,
            register: 0,
            offset: 0,
            select: true,
        })
    }

    fn addr_register(&self) -> Option<u8> {
        match self.kind {
            Kind::Relay => Some(0x20),
            Kind::Scroll | Kind::Kmeter => Some(0xff),
            _ => None,
        }
    }

    fn read_dds(&self, reg: u8, frequencies: &[u32; 2], phases: &[u16; 2]) -> u8 {
        let i = usize::from((self.regs[0x21] >> 6) & 1);
        let j = usize::from((self.regs[0x21] >> 5) & 1);
        match reg {
            0x30..=0x33 => (frequencies[i] | 0x8000_0000 | ((i as u32) << 30)).to_be_bytes()
                [usize::from(reg - 0x30)],
            0x34..=0x35 => {
                (phases[j] | 0x8000 | ((j as u16) << 14)).to_be_bytes()[usize::from(reg - 0x34)]
            }
            _ => self.regs[usize::from(reg)],
        }
    }
}

impl I2cDevice for Device {
    fn address(&self, _: u8) -> u8 {
        self.address
    }

    fn start(&mut self, read: bool) -> bool {
        self.offset = 0;
        if !read {
            self.select = true;
        }
        true
    }

    fn requested_address(&self, byte: u8) -> Option<u8> {
        (!self.select
            && self.offset == 0
            && self.addr_register() == Some(self.register)
            && (0x08..=0x77).contains(&byte))
        .then_some(byte)
    }

    fn write(&mut self, byte: u8) -> bool {
        if self.select {
            self.register = byte;
            self.select = false;
            return true;
        }
        let register = self.register.wrapping_add(self.offset);
        let index = usize::from(register);
        if let Some(address) = self.requested_address(byte) {
            self.address = address;
        } else {
            match self.kind {
                Kind::Encoder => match register {
                    0 | 0x10..=0x11 | 0x30..=0x35 => self.regs[index] = byte,
                    _ => return false,
                },
                Kind::Scroll => match register {
                    0x10..=0x13 | 0x30..=0x33 => self.regs[index] = byte,
                    0x40 if byte == 1 => {
                        self.regs[0x10..0x14].fill(0);
                        self.regs[0x50..0x54].fill(0);
                    }
                    0xfb => self.regs[index] = u8::from(byte != 0),
                    _ => return false,
                },
                Kind::Relay => match register {
                    0 if byte <= 1 => self.regs[index] = byte,
                    0x10..=0x12 => self.regs[index] = byte,
                    _ => return false,
                },
                Kind::Kmeter => return false,
                Kind::Dds {
                    ref mut frequencies,
                    ref mut phases,
                    ref mut bytes,
                } => match self.register {
                    0x20 | 0x21 if self.offset == 0 && byte & 0x80 != 0 => self.regs[index] = byte,
                    0x30 if self.offset < 6 => {
                        bytes[usize::from(self.offset)] = byte;
                        if self.offset == 3 {
                            let index = usize::from((bytes[0] >> 6) & 1);
                            frequencies[index] =
                                u32::from_be_bytes(bytes[..4].try_into().unwrap()) & 0x0fff_ffff;
                        } else if self.offset == 5 {
                            let index = usize::from((bytes[4] >> 6) & 1);
                            phases[index] = u16::from_be_bytes([bytes[4], bytes[5]]) & 0x0fff;
                        }
                    }
                    0x34 if self.offset < 2 => {
                        bytes[usize::from(self.offset)] = byte;
                        if self.offset == 1 {
                            let index = usize::from((bytes[0] >> 6) & 1);
                            phases[index] = u16::from_be_bytes([bytes[0], bytes[1]]) & 0x0fff;
                        }
                    }
                    _ => return false,
                },
            }
        }
        self.offset = self.offset.saturating_add(1);
        true
    }

    fn read(&mut self) -> u8 {
        let reg = self.register.wrapping_add(self.offset);
        self.offset = self.offset.saturating_add(1);
        if reg == 0xff {
            return self.address;
        }
        if let Kind::Dds {
            frequencies,
            phases,
            ..
        } = &self.kind
        {
            return self.read_dds(reg, frequencies, phases);
        }
        let value = self.regs[usize::from(reg)];
        if matches!(self.kind, Kind::Scroll) && reg == 0x53 && self.register == 0x50 {
            self.regs[0x50..0x54].fill(0);
        }
        value
    }
}

fn bounded(value: &str, min: f64, max: f64) -> Option<f64> {
    value
        .parse()
        .ok()
        .filter(|value| (min..=max).contains(value))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kmeter_words_are_signed_le_and_led_relays_can_renumber() {
        let meter = Device::parse("kmeter-iso-v11", "-12.25,22.5,true".split(',')).unwrap();
        assert_eq!(&meter.regs[..4], &(-1225i32).to_le_bytes());
        assert_eq!(meter.regs[0x20], 0);
        let mut relay = Device::parse("acssr", "7".split(',')).unwrap();
        relay.start(false);
        relay.write(0x20);
        assert_eq!(relay.requested_address(0x51), Some(0x51));
        assert!(relay.write(0x51));
        assert_eq!(relay.address(0), 0x51);
    }

    #[test]
    fn encoder_and_scroll_keep_their_distinct_register_widths() {
        let encoder = Device::parse("encoder", "-41,true".split(',')).unwrap();
        assert_eq!(&encoder.regs[0x10..0x12], &(-41i16).to_le_bytes());
        assert_eq!(encoder.regs[0x20], 0);
        let mut scroll = Device::parse("scroll", "-67000,false".split(',')).unwrap();
        scroll.start(false);
        scroll.write(0x50);
        scroll.start(true);
        assert_eq!(
            std::array::from_fn(|_| scroll.read()),
            (-67000i32).to_le_bytes()
        );
        assert_eq!(&scroll.regs[0x50..0x54], &[0; 4]);
    }

    #[test]
    fn dds_combined_command_programs_both_banks() {
        let mut dds = Device::parse("dds", "1,1000,0,0,0".split(',')).unwrap();
        dds.start(false);
        dds.write(0x30);
        for byte in [0xc0, 0x12, 0x34, 0x56, 0xc1, 0x23] {
            assert!(dds.write(byte));
        }
        dds.start(false);
        dds.write(0x21);
        assert!(dds.write(0xe0));
        dds.start(false);
        dds.write(0x30);
        dds.start(true);
        assert_eq!(
            std::array::from_fn(|_| dds.read()),
            [0xc0, 0x12, 0x34, 0x56, 0xc1, 0x23]
        );
    }
}
