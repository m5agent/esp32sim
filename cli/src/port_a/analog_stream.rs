//! Wire streams for MCP4725 and BH1750.

use esp_periph::i2c::I2cDevice;

enum Kind {
    Dac {
        raw: u16,
        eeprom: u16,
        command: u8,
        high: u8,
        power: u8,
    },
    Light {
        lux: f64,
        timing: u8,
        powered: bool,
        due: u64,
        period: u64,
        mode: u8,
        raw: u16,
    },
}

pub(super) struct AnalogStream {
    kind: Kind,
    offset: usize,
    now: u64,
    eeprom_busy_until: u64,
}

impl AnalogStream {
    pub(super) fn parse(name: &str, mut fields: std::str::Split<'_, char>) -> Option<(u8, Self)> {
        let (address, kind) = match name {
            "dac" => {
                let raw = fields.next()?.parse().ok().filter(|v| *v <= 4095)?;
                (
                    0x60,
                    Kind::Dac {
                        raw,
                        eeprom: 0,
                        command: 0,
                        high: 0,
                        power: 0,
                    },
                )
            }
            "dlight" => {
                let lux = fields
                    .next()?
                    .parse()
                    .ok()
                    .filter(|v| (0.0..=100_000.0).contains(v))?;
                (
                    0x23,
                    Kind::Light {
                        lux,
                        timing: 69,
                        powered: false,
                        due: 0,
                        period: 0,
                        mode: 0,
                        raw: 0,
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
                eeprom_busy_until: 0,
            },
        ))
    }
}

impl I2cDevice for AnalogStream {
    fn synchronize_time(&mut self, nanos: u64) {
        self.now = nanos;
        if let Kind::Light {
            lux,
            timing,
            powered,
            due,
            period,
            mode,
            raw,
        } = &mut self.kind
        {
            if *period != 0 && nanos >= *due && *powered {
                let multiplier = if *mode & 0x0f == 1 { 2.0 } else { 1.0 };
                *raw = (*lux * 1.2 * multiplier * f64::from(*timing) / 69.0)
                    .round()
                    .clamp(0.0, 65535.0) as u16;
                if *mode & 0x20 != 0 {
                    *powered = false;
                    *period = 0;
                } else {
                    *due = nanos.saturating_add(*period);
                }
            }
        }
    }

    fn start(&mut self, _: bool) -> bool {
        self.offset = 0;
        true
    }

    fn write(&mut self, value: u8) -> bool {
        match &mut self.kind {
            Kind::Dac {
                raw,
                eeprom,
                command,
                high,
                power,
            } => match self.offset {
                0 if self.now >= self.eeprom_busy_until => *command = value,
                1 if *command & 0xc0 == 0 => {
                    *power = (*command >> 4) & 3;
                    *raw = u16::from_be_bytes([*command & 15, value]);
                }
                // Fast mode can be streamed in consecutive two-byte pairs.
                // The stock driver sends a trailing buffer byte before STOP.
                2 if *command & 0xc0 == 0 => {
                    self.offset = 0;
                    *command = value;
                }
                1 if matches!(*command & 0xe0, 0x40 | 0x60) => *high = value,
                2 if matches!(*command & 0xe0, 0x40 | 0x60) => {
                    *power = (*command >> 1) & 3;
                    *raw = u16::from_be_bytes([*high, value]) >> 4;
                    if *command & 0xe0 == 0x60 {
                        *eeprom = *raw;
                        self.eeprom_busy_until = self.now.saturating_add(25_000_000);
                    }
                }
                _ => return false,
            },
            Kind::Light {
                timing,
                powered,
                due,
                period,
                mode,
                raw,
                ..
            } if self.offset == 0 => match value {
                0 => {
                    *powered = false;
                    *period = 0;
                }
                1 => *powered = true,
                // BH1750FVI datasheet: the data register cannot be reset in
                // power-down mode, so the command is acknowledged but ignored.
                7 if *powered => {
                    *raw = 0;
                    *timing = 69;
                    *period = 0;
                    *mode = 0;
                }
                7 => {}
                0x40..=0x47 => *timing = (*timing & 31) | ((value & 7) << 5),
                0x60..=0x7f => *timing = (*timing & 0xe0) | (value & 31),
                0x10 | 0x11 | 0x13 | 0x20 | 0x21 | 0x23 if (31..=254).contains(timing) => {
                    *mode = value;
                    *powered = true;
                    let default = if value & 15 == 3 {
                        24_000_000
                    } else {
                        180_000_000
                    };
                    *period = default * u64::from(*timing) / 69;
                    *due = self.now.saturating_add(*period);
                }
                _ => return false,
            },
            _ => return false,
        }
        self.offset += 1;
        true
    }

    fn read(&mut self) -> u8 {
        let value = match self.kind {
            Kind::Dac {
                raw, eeprom, power, ..
            } => {
                let [high, low] = (raw << 4).to_be_bytes();
                let [e_high, e_low] = eeprom.to_be_bytes();
                let status = (u8::from(self.now >= self.eeprom_busy_until) << 7) | (power << 1);
                [status, high, low, e_high, e_low].get(self.offset).copied()
            }
            Kind::Light { raw, .. } => raw.to_be_bytes().get(self.offset).copied(),
        };
        self.offset += 1;
        value.unwrap_or(0xff)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn light_reset_is_ignored_in_power_down() {
        let (_, mut light) = AnalogStream::parse("dlight", "200".split(',')).unwrap();
        assert!(light.write(0x10));
        light.synchronize_time(180_000_000);
        light.start(true);
        assert_eq!([light.read(), light.read()], 240u16.to_be_bytes());
        // Power down, then reset: the BH1750FVI keeps the data register.
        light.start(false);
        assert!(light.write(0x00));
        light.start(false);
        assert!(light.write(0x07));
        light.start(true);
        assert_eq!([light.read(), light.read()], 240u16.to_be_bytes());
        // In measurement mode the same command clears it.
        light.start(false);
        assert!(light.write(0x10));
        light.start(false);
        assert!(light.write(0x07));
        light.start(true);
        assert_eq!([light.read(), light.read()], [0, 0]);
    }

    #[test]
    fn dac_fast_write_and_light_conversion() {
        let (_, mut dac) = AnalogStream::parse("dac", "300".split(',')).unwrap();
        assert!(dac.write(0x0a) && dac.write(0xbc));
        dac.start(true);
        assert_eq!([dac.read(), dac.read(), dac.read()], [0x80, 0xab, 0xc0]);
        let (_, mut light) = AnalogStream::parse("dlight", "200".split(',')).unwrap();
        assert!(light.write(0x10));
        light.synchronize_time(180_000_000);
        light.start(true);
        assert_eq!([light.read(), light.read()], 240u16.to_be_bytes());
    }
}
