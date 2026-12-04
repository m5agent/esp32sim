//! STHS34PF80 status, temperature and embedded function windows.

use esp_periph::i2c::I2cDevice;

pub(super) struct Tmos {
    registers: [u8; 64],
    embedded: [u8; 256],
    func_addr: u8,
    pointer: u8,
    select: bool,
    ready: bool,
    now: u64,
    due: Option<u64>,
}

impl Tmos {
    pub(super) fn parse(mut fields: std::str::Split<'_, char>) -> Option<Self> {
        let mut registers = [0; 64];
        let object = temperature(fields.next()?, 200.0)?;
        let ambient = temperature(fields.next()?, 125.0)?;
        let presence = fields.next()?.parse::<bool>().ok()?;
        let motion = fields.next()?.parse::<bool>().ok()?;
        let shock = fields.next()?.parse::<bool>().ok()?;
        let gain = fields.next()?.parse::<u8>().ok().filter(|v| *v <= 3)?;
        let odr = fields.next()?.parse::<u8>().ok().filter(|v| *v <= 15)?;
        if fields.next().is_some() {
            return None;
        }
        registers[0x0f] = 0xd3;
        registers[0x17] = gain << 4;
        registers[0x20] = odr;
        registers[0x25] = (u8::from(presence) << 2) | (u8::from(motion) << 1) | u8::from(shock);
        for (reg, value) in [
            (0x26, object),
            (0x28, ambient),
            (0x38, object),
            (0x3a, i16::from(presence)),
            (0x3c, i16::from(motion)),
            (0x3e, i16::from(shock)),
        ] {
            registers[reg..reg + 2].copy_from_slice(&value.to_le_bytes());
        }
        Some(Self {
            registers,
            embedded: [0; 256],
            func_addr: 0,
            pointer: 0,
            select: true,
            ready: odr != 0,
            now: 0,
            due: None,
        })
    }

    fn reschedule(&mut self) {
        let millihz = [0, 250, 500, 1000, 2000, 4000, 8000, 15_000, 30_000]
            .get(usize::from(self.registers[0x20] & 15))
            .copied()
            .unwrap_or(0);
        self.due = (millihz != 0).then(|| self.now.saturating_add(1_000_000_000_000 / millihz));
    }

    fn embedded_open(&self, mode: u8) -> bool {
        self.registers[0x21] & 0x10 != 0 && self.registers[0x11] & mode != 0
    }
}

fn temperature(raw: &str, maximum: f64) -> Option<i16> {
    let value = raw
        .parse::<f64>()
        .ok()
        .filter(|v| (-40.0..=maximum).contains(v))?;
    Some((value * 100.0).round().clamp(-32768.0, 32767.0) as i16)
}

impl I2cDevice for Tmos {
    fn synchronize_time(&mut self, nanos: u64) {
        self.now = nanos;
        if self.due.is_some_and(|deadline| nanos >= deadline) {
            self.ready = true;
            self.due = None;
        }
    }

    fn start(&mut self, read: bool) -> bool {
        self.select = !read;
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        if self.select {
            self.select = false;
            self.pointer = byte;
            return true;
        }
        match self.pointer {
            0x08 if self.registers[0x21] & 0x10 != 0 => self.func_addr = byte,
            0x09 if self.embedded_open(0x40) => {
                self.embedded[usize::from(self.func_addr)] = byte;
                self.func_addr = self.func_addr.wrapping_add(1);
                return true;
            }
            0x20 => {
                self.registers[0x20] = byte;
                self.ready = byte & 15 != 0;
                self.reschedule();
            }
            0x21 => {
                self.registers[0x21] = byte & !0x81;
                if byte & 1 != 0 {
                    self.ready = true;
                }
            }
            0x0c | 0x0d | 0x10 | 0x11 | 0x17 | 0x1d | 0x22 => {
                self.registers[usize::from(self.pointer)] = byte
            }
            _ => return false,
        }
        self.pointer = self.pointer.wrapping_add(1);
        true
    }

    fn read(&mut self) -> u8 {
        let reg = self.pointer;
        self.pointer = self.pointer.wrapping_add(1);
        match reg {
            0x09 if self.embedded_open(0x20) => {
                let value = self.embedded[usize::from(self.func_addr)];
                self.func_addr = self.func_addr.wrapping_add(1);
                self.pointer = reg;
                value
            }
            0x23 => u8::from(self.ready) << 2,
            0x25 => {
                self.ready = false;
                self.reschedule();
                self.registers[0x25]
            }
            _ => self.registers.get(usize::from(reg)).copied().unwrap_or(0),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sensitivity_register_holds_the_written_byte() {
        let mut sensor = Tmos::parse("32.4,22.25,true,false,true,2,1".split(',')).unwrap();
        assert!(sensor.write(0x1d));
        assert!(sensor.write(0x0a));
        sensor.start(false);
        assert!(sensor.write(0x1d));
        assert_eq!(sensor.read(), 0x0a);
    }

    #[test]
    fn status_bit_order_and_signed_temperature() {
        let mut sensor = Tmos::parse("32.4,-5.3,true,false,false,0,1".split(',')).unwrap();
        assert!(sensor.write(0x25));
        assert_eq!(
            [sensor.read(), sensor.read(), sensor.read()],
            [4, 0xa8, 0x0c]
        );
        sensor.start(false);
        assert!(sensor.write(0x28));
        assert_eq!([sensor.read(), sensor.read()], (-530i16).to_le_bytes());
    }
}
