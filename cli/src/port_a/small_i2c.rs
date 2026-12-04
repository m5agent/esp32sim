//! Register and conversion framing for simple Port A Units.

use esp_periph::i2c::I2cDevice;

enum Kind {
    Adc {
        volts: f64,
        v11: bool,
        config: u8,
    },
    Ultrasound {
        sample: [u8; 3],
        due: Option<u64>,
    },
    Dac {
        regs: [u8; 6],
        pointer: u8,
    },
    Gesture {
        regs: Box<[[u8; 256]; 2]>,
        bank: usize,
        pointer: u8,
        flags: u16,
    },
}

pub(super) struct SmallDevice {
    kind: Kind,
    offset: usize,
    now: u64,
}

impl SmallDevice {
    pub(super) fn parse(
        name: &str,
        mut fields: impl Iterator<Item = impl AsRef<str>>,
    ) -> Option<(u8, Self)> {
        let (address, kind) = match name {
            "adc" | "adc-v11" => {
                let v11 = name == "adc-v11";
                let value = fields.next()?.as_ref().parse::<f64>().ok()?;
                let volts = if v11 { value / 1000.0 } else { value };
                if !(0.0..=13.2).contains(&volts) {
                    return None;
                }
                (
                    0x48,
                    Kind::Adc {
                        volts,
                        v11,
                        config: 0x0c,
                    },
                )
            }
            "ultrasonic-i2c" => {
                let distance = fields
                    .next()?
                    .as_ref()
                    .parse::<f64>()
                    .ok()
                    .filter(|v| (0.0..=10_000.0).contains(v))?;
                let [_, a, b, c] = ((distance * 1000.0).round() as u32).to_be_bytes();
                (
                    0x57,
                    Kind::Ultrasound {
                        sample: [a, b, c],
                        due: None,
                    },
                )
            }
            "dac2" => (
                0x59,
                Kind::Dac {
                    regs: [0; 6],
                    pointer: 0,
                },
            ),
            "gesture" => {
                let gesture = fields
                    .next()?
                    .as_ref()
                    .parse::<u16>()
                    .ok()
                    .filter(|v| *v <= 0x1ff)?;
                let explicit = fields.next()?.as_ref().parse::<u16>().ok()?;
                let flags = if explicit == 0 { gesture } else { explicit };
                (
                    0x73,
                    Kind::Gesture {
                        regs: Box::new([[0; 256]; 2]),
                        bank: 0,
                        pointer: 0,
                        flags,
                    },
                )
            }
            _ => return None,
        };
        if fields.next().is_some() {
            return None;
        }
        Some((
            address,
            Self {
                kind,
                offset: 0,
                now: 0,
            },
        ))
    }
}

impl I2cDevice for SmallDevice {
    fn synchronize_time(&mut self, nanos: u64) {
        self.now = nanos;
    }

    fn start(&mut self, _: bool) -> bool {
        self.offset = 0;
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        match &mut self.kind {
            Kind::Adc { config, .. } if self.offset == 0 => *config = byte & 0x1f,
            Kind::Ultrasound { due, .. } if self.offset == 0 && byte == 1 => {
                *due = Some(self.now.saturating_add(100_000_000));
            }
            Kind::Dac { pointer, .. } | Kind::Gesture { pointer, .. } if self.offset == 0 => {
                *pointer = byte
            }
            Kind::Dac { regs, pointer } => {
                if !matches!(*pointer, 1..=5) || (*pointer == 1 && !matches!(byte, 0 | 0x11)) {
                    return false;
                }
                regs[usize::from(*pointer)] = byte;
                *pointer += 1;
            }
            Kind::Gesture {
                regs,
                bank,
                pointer,
                ..
            } => {
                match *pointer {
                    0xef if byte <= 1 => *bank = usize::from(byte),
                    0xef => return false,
                    0..=3 if *bank == 0 => {}
                    register => regs[*bank][usize::from(register)] = byte,
                }
                *pointer = pointer.wrapping_add(1);
            }
            _ => return false,
        }
        self.offset += 1;
        true
    }

    fn read(&mut self) -> u8 {
        let value = match &mut self.kind {
            Kind::Adc { volts, v11, config } => {
                let index = usize::from((*config >> 2) & 3);
                let gain = f64::from(1 << (*config & 3));
                let raw = if *v11 {
                    let full_scale = f64::from([2048, 8192, 16384, 32768][index]);
                    let code = *volts * full_scale * gain * (100.0 / 610.0) / 2.048;
                    code.round().clamp(-full_scale, full_scale - 1.0) as i16 as u16
                } else {
                    let full_scale = f64::from([2048, 8192, 16384, 32768][index]);
                    (*volts * full_scale * gain / 13.2)
                        .round()
                        .clamp(0.0, full_scale - 1.0) as u16
                };
                let [high, low] = raw.to_be_bytes();
                [high, low, *config]
                    .get(self.offset)
                    .copied()
                    .unwrap_or(0xff)
            }
            Kind::Ultrasound { sample, due } => {
                if due.is_some_and(|deadline| self.now >= deadline) {
                    sample.get(self.offset).copied().unwrap_or(0xff)
                } else {
                    0
                }
            }
            Kind::Dac { regs, pointer } => {
                let value = regs.get(usize::from(*pointer)).copied().unwrap_or(0xff);
                *pointer = pointer.wrapping_add(1);
                value
            }
            Kind::Gesture {
                regs,
                bank,
                pointer,
                flags,
            } => {
                let register = *pointer;
                *pointer = pointer.wrapping_add(1);
                match (*bank, register) {
                    (0, 0..=3) => [0x20, 0x76, 1, 0][usize::from(register)],
                    (0, 0x43..=0x44) => flags.to_le_bytes()[usize::from(register - 0x43)],
                    (_, 0xef) => *bank as u8,
                    _ => regs[*bank][usize::from(register)],
                }
            }
        };
        self.offset += 1;
        value
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn simple_unit_wire_framing() {
        let (_, mut dac) = SmallDevice::parse("dac2", "dac2".split(',').skip(1)).unwrap();
        assert!(dac.write(2) && dac.write(0x34) && dac.write(0x12));
        dac.start(false);
        assert!(dac.write(2));
        dac.start(true);
        assert_eq!([dac.read(), dac.read()], [0x34, 0x12]);
        let (_, mut us) = SmallDevice::parse("ultrasonic-i2c", "250.5".split(',')).unwrap();
        assert!(us.write(1));
        us.synchronize_time(100_000_000);
        us.start(true);
        assert_eq!([us.read(), us.read(), us.read()], [3, 0xd2, 0x84]);
        assert!(SmallDevice::parse("adc", "314".split(',')).is_none());
        assert!(SmallDevice::parse("adc-v11", "1240".split(',')).is_some());
        assert!(SmallDevice::parse("gesture", "0,256".split(',')).is_some());
    }
}
