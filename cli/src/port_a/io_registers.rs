//! Register-oriented Port A GPIO, servo and color devices.

use esp_periph::i2c::I2cDevice;

#[derive(Clone, Copy)]
enum Kind {
    Color,
    ExtIo,
    ExtIo2,
    Servo,
    Relay,
}

pub(super) struct IoRegisters {
    kind: Kind,
    address: u8,
    registers: [u8; 256],
    pointer: u8,
    select: bool,
    inputs: u8,
    now: u64,
    ready: u64,
}

impl IoRegisters {
    pub(super) fn parse(name: &str, mut fields: std::str::Split<'_, char>) -> Option<(u8, Self)> {
        let mut registers = [0; 256];
        let mut inputs = 0;
        let (kind, address) = match name {
            "color" => {
                registers[1] = 0xff;
                registers[0x12] = 0x44;
                for base in (0x14..=0x1a).step_by(2) {
                    registers[base..base + 2]
                        .copy_from_slice(&fields.next()?.parse::<u16>().ok()?.to_le_bytes());
                }
                (Kind::Color, 0x29)
            }
            "extio" | "extio2" => {
                for bit in 0..8 {
                    let state = fields.next()?.parse::<bool>().ok()?;
                    inputs |= u8::from(state) << bit;
                    registers[0x20 + bit] = u8::from(state);
                }
                if name == "extio" {
                    registers[1] = 0xff;
                    registers[3] = 0xff;
                    (Kind::ExtIo, 0x27)
                } else {
                    for index in 0..8 {
                        let millivolts = fields
                            .next()?
                            .parse::<f64>()
                            .ok()
                            .filter(|v| (0.0..=3300.0).contains(v))?;
                        let raw = (millivolts * 4095.0 / 3300.0).round() as u16;
                        registers[0x30 + index] = (millivolts * 255.0 / 3300.0).round() as u8;
                        registers[0x40 + 2 * index..0x42 + 2 * index]
                            .copy_from_slice(&raw.to_le_bytes());
                    }
                    registers[0xfe] = fields.next()?.parse().ok()?;
                    (Kind::ExtIo2, 0x45)
                }
            }
            "servo8-hat" => (Kind::Servo, 0x36),
            "dcssr" => {
                registers[0] = u8::from(fields.next()?.parse::<bool>().ok()?);
                registers[0xfe] = 1;
                (Kind::Relay, 0x50)
            }
            _ => return None,
        };
        if fields.next().is_some() {
            return None;
        }
        registers[0xff] = address;
        Some((
            address,
            Self {
                kind,
                address,
                registers,
                pointer: 0,
                select: true,
                inputs,
                now: 0,
                ready: 0,
            },
        ))
    }

    fn is_address(&self) -> bool {
        matches!(
            (self.kind, self.pointer),
            (Kind::ExtIo2, 0xff) | (Kind::Relay, 0x20)
        )
    }

    fn writable(&self, value: u8) -> bool {
        match self.kind {
            Kind::Color => matches!(self.pointer, 0..=1 | 3..=7 | 0xc..=0xf),
            Kind::ExtIo => matches!(self.pointer, 1..=3),
            Kind::ExtIo2 => match self.pointer {
                0..=7 => value <= 6,
                0x10..=0x17 => value <= 1,
                0x50..=0x57 | 0x60..=0x87 | 0x90..=0x97 | 0xa0 => true,
                _ => false,
            },
            Kind::Servo => matches!(self.pointer, 0..=7 | 0x10..=0x1f | 0x30),
            Kind::Relay => {
                matches!(self.pointer, 0 if value <= 1) || matches!(self.pointer, 0x10..=0x12)
            }
        }
    }
}

impl I2cDevice for IoRegisters {
    fn address(&self, _: u8) -> u8 {
        self.address
    }
    fn synchronize_time(&mut self, nanos: u64) {
        self.now = nanos;
    }
    fn start(&mut self, read: bool) -> bool {
        self.select = !read;
        true
    }

    fn requested_address(&self, byte: u8) -> Option<u8> {
        (!self.select && self.is_address() && (0x08..=0x77).contains(&byte)).then_some(byte)
    }

    fn write(&mut self, byte: u8) -> bool {
        if self.select {
            self.pointer = if matches!(self.kind, Kind::Color) {
                byte & 0x1f
            } else {
                byte
            };
            self.select = false;
            return true;
        }
        if let Some(address) = self.requested_address(byte) {
            self.address = address;
            self.registers[0xff] = address;
        } else if self.writable(byte) {
            if matches!(self.kind, Kind::Color) && self.pointer == 0 && byte & 3 == 3 {
                self.ready = self
                    .now
                    .saturating_add((256 - u64::from(self.registers[1])) * 2_400_000);
            }
            self.registers[usize::from(self.pointer)] = byte;
        } else {
            return false;
        }
        self.pointer = self.pointer.wrapping_add(1);
        true
    }

    fn read(&mut self) -> u8 {
        let register = self.pointer;
        self.pointer = if matches!(self.kind, Kind::ExtIo) {
            self.pointer.wrapping_add(1) & 3
        } else {
            self.pointer.wrapping_add(1)
        };
        match (self.kind, register) {
            (Kind::Color, 0x14..=0x1b) => {
                let base = usize::from(register & !1);
                let raw = u16::from_le_bytes([self.registers[base], self.registers[base + 1]]);
                let saturation = ((256 - u32::from(self.registers[1])) * 1024).min(65535) as u16;
                raw.min(saturation).to_le_bytes()[usize::from(register & 1)]
            }
            (Kind::Color, 0x13) => u8::from(self.registers[0] & 3 == 3 && self.now >= self.ready),
            (Kind::ExtIo, 0) => {
                ((self.inputs & self.registers[3]) | (self.registers[1] & !self.registers[3]))
                    ^ self.registers[2]
            }
            (Kind::ExtIo2, 0x20..=0x27) if self.registers[usize::from(register - 0x20)] == 1 => {
                self.registers[usize::from(register - 0x10)]
            }
            _ => self.registers[usize::from(register)],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn color_channels_saturate_by_integration_time() {
        // Clear channel is the first fixture field; the default ATIME 0xFF caps
        // every raw channel at (256-255)*1024.
        let (_, mut color) = IoRegisters::parse("color", "2500,400,300,200".split(',')).unwrap();
        assert!(color.write(0x94));
        assert_eq!([color.read(), color.read()], 1024u16.to_le_bytes());
        color.start(false);
        assert!(color.write(0x01));
        assert!(color.write(0xfe));
        color.start(false);
        assert!(color.write(0x94));
        assert_eq!([color.read(), color.read()], 2048u16.to_le_bytes());
        color.start(false);
        assert!(color.write(0x01));
        assert!(color.write(0x00));
        color.start(false);
        assert!(color.write(0x94));
        assert_eq!([color.read(), color.read()], 2500u16.to_le_bytes());
    }

    #[test]
    fn color_words_and_direct_io_defaults() {
        let (_, mut color) = IoRegisters::parse("color", "1000,400,300,200".split(',')).unwrap();
        assert!(color.write(0x96));
        assert_eq!([color.read(), color.read()], 400u16.to_le_bytes());
        let (_, mut extio) = IoRegisters::parse(
            "extio",
            "false,true,false,false,false,false,false,true".split(','),
        )
        .unwrap();
        assert_eq!(extio.read(), 0x82);
        assert!(IoRegisters::parse("dcssr", "true".split(',')).is_some());
    }
}
