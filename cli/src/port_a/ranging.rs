//! VL53L0X banked and VL53L1X 16-bit register-addressed ranging.

use esp_periph::i2c::I2cDevice;

struct Legacy {
    banks: Box<[[u8; 256]; 8]>,
    page: usize,
    resetting: bool,
    aux_due: Option<u64>,
}

impl Default for Legacy {
    fn default() -> Self {
        let mut banks = Box::new([[0; 256]; 8]);
        let main = &mut banks[0];
        main[0xbf] = 1;
        main[0xc0..=0xc2].copy_from_slice(&[0xee, 0xaa, 0x10]);
        main[0x50..=0x52].copy_from_slice(&[6, 0, 0x96]);
        main[0x70..=0x72].copy_from_slice(&[4, 1, 0xfe]);
        main[0xf9] = 1;
        main[0xb0..=0xb5].fill(0xff);
        banks[1][0x91] = 0x3c;
        banks[7][0x92] = 0x8c;
        Self {
            banks,
            page: 0,
            resetting: false,
            aux_due: None,
        }
    }
}

enum Chip {
    L0(Legacy),
    L1(Box<[u8; 512]>),
}

pub(super) struct Ranging {
    chip: Chip,
    address: u8,
    pointer: u16,
    address_bytes: u8,
    distance: u16,
    now: u64,
    due: Option<u64>,
    raw_ready: bool,
    enabled: bool,
    continuous: bool,
}

impl Ranging {
    pub(super) fn parse(kind: &str, mut fields: std::str::Split<'_, char>) -> Option<Self> {
        let l1 = kind == "tof4m";
        let minimum = if l1 { 40.0 } else { 30.0 };
        let maximum = if l1 { 4000.0 } else { 2000.0 };
        let distance = fields
            .next()?
            .parse::<f64>()
            .ok()
            .filter(|v| (minimum..=maximum).contains(v))?
            .round() as u16;
        let enabled = !l1 || fields.next()?.parse::<bool>().ok()?;
        if fields.next().is_some() {
            return None;
        }
        let chip = if l1 {
            let mut regs = Box::new([0; 512]);
            regs[1] = 0x29;
            regs[0xe5] = 1;
            regs[0x10f..=0x112].copy_from_slice(&[0xea, 0xcc, 0x10, 0x10]);
            Chip::L1(regs)
        } else {
            Chip::L0(Legacy::default())
        };
        Some(Self {
            chip,
            address: 0x29,
            pointer: 0,
            address_bytes: 0,
            distance,
            now: 0,
            due: None,
            raw_ready: false,
            enabled,
            continuous: false,
        })
    }

    fn address_width(&self) -> u8 {
        if matches!(self.chip, Chip::L1(_)) {
            2
        } else {
            1
        }
    }

    fn schedule(&mut self) {
        self.raw_ready = false;
        self.due = Some(self.now.saturating_add(20_000_000));
    }
}

impl I2cDevice for Ranging {
    fn address(&self, _: u8) -> u8 {
        self.address
    }

    fn synchronize_time(&mut self, nanos: u64) {
        self.now = nanos;
        if let Chip::L0(legacy) = &mut self.chip {
            if legacy.aux_due.is_some_and(|deadline| nanos >= deadline) {
                legacy.aux_due = None;
                legacy.banks[7][0x83] = 1;
            }
        }
        if self.due.is_some_and(|deadline| nanos >= deadline) {
            self.due = None;
            self.raw_ready = true;
            if let Chip::L0(legacy) = &mut self.chip {
                legacy.banks[0][0] &= !1;
                legacy.banks[0][0x13] = 7;
                legacy.banks[0][0x1e..=0x1f].copy_from_slice(&self.distance.to_be_bytes());
            }
        }
    }

    fn start(&mut self, read: bool) -> bool {
        if !read {
            self.address_bytes = 0;
            self.pointer = 0;
        }
        true
    }

    fn requested_address(&self, byte: u8) -> Option<u8> {
        if self.address_bytes < self.address_width() || !(0x08..=0x77).contains(&byte) {
            return None;
        }
        match (&self.chip, self.pointer) {
            (Chip::L0(legacy), 0x8a) if legacy.page == 0 => Some(byte),
            (Chip::L1(_), 1) => Some(byte),
            _ => None,
        }
    }

    fn write(&mut self, byte: u8) -> bool {
        if self.address_bytes < self.address_width() {
            self.address_bytes += 1;
            self.pointer = (self.pointer << 8) | u16::from(byte);
            return true;
        }
        let new_address = self.requested_address(byte);
        let mut schedule = false;
        match &mut self.chip {
            Chip::L0(legacy) => {
                let register = self.pointer as u8;
                if register == 0xff {
                    if byte > 7 {
                        return false;
                    }
                    legacy.page = usize::from(byte);
                    self.pointer = 0;
                    return true;
                }
                match (legacy.page, register) {
                    (0, 0x8a) if new_address.is_none() => return false,
                    (0, 0xc0..=0xc2) => return false,
                    (0, 0xbf) if byte == 0 => {
                        legacy.resetting = true;
                        self.due = None;
                    }
                    (0, 0xbf) if legacy.resetting => *legacy = Legacy::default(),
                    (7, 0x83) if byte == 0 => {
                        legacy.aux_due = Some(self.now.saturating_add(1_000_000))
                    }
                    (0, 0) => {
                        schedule = byte != 0;
                        self.continuous = byte & 6 != 0;
                        self.due = None;
                        legacy.banks[0][0x13] = 0;
                    }
                    (0, 0x0b) if byte & 1 != 0 => {
                        schedule = self.continuous;
                        legacy.banks[0][0x13] = 0;
                    }
                    _ => {}
                }
                legacy.banks[legacy.page][usize::from(register)] = byte;
            }
            Chip::L1(regs) => {
                match self.pointer {
                    1 if new_address.is_none() => return false,
                    0x10f..=0x112 => return false,
                    0x87 => {
                        self.continuous = byte & 0x40 != 0;
                        self.raw_ready = false;
                        self.due = None;
                        schedule = self.continuous;
                    }
                    0x86 if byte & 1 != 0 => schedule = self.continuous,
                    _ => {}
                }
                if let Some(cell) = regs.get_mut(usize::from(self.pointer)) {
                    *cell = byte;
                }
            }
        }
        if let Some(address) = new_address {
            self.address = address;
        }
        if schedule {
            self.schedule();
        }
        self.pointer = self.pointer.wrapping_add(1);
        true
    }

    fn read(&mut self) -> u8 {
        let reg = self.pointer;
        self.pointer = self.pointer.wrapping_add(1);
        match &self.chip {
            Chip::L0(legacy) => match reg as u8 {
                0xff => legacy.page as u8,
                0xc0..=0xc2 if legacy.resetting && legacy.page == 0 => 0,
                reg => legacy.banks[legacy.page][usize::from(reg)],
            },
            Chip::L1(regs) => {
                let ready = self.raw_ready && self.enabled;
                match reg {
                    0x31 => u8::from(ready) ^ u8::from(regs[0x30] & 0x10 != 0),
                    0x89 => {
                        if ready {
                            9
                        } else {
                            0
                        }
                    }
                    0x96..=0x97 => self.distance.to_be_bytes()[usize::from(reg - 0x96)],
                    _ => regs.get(usize::from(reg)).copied().unwrap_or(0),
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chip_identity_and_address_width() {
        for kind in ["tof", "mini-tof-90"] {
            let mut device = Ranging::parse(kind, "734".split(',')).unwrap();
            assert!(device.write(0xc0));
            assert_eq!([device.read(), device.read()], [0xee, 0xaa]);
        }
        let mut device = Ranging::parse("tof4m", "2800,true".split(',')).unwrap();
        assert!(device.write(1) && device.write(0x0f));
        assert_eq!(
            [device.read(), device.read(), device.read()],
            [0xea, 0xcc, 0x10]
        );
    }
}
