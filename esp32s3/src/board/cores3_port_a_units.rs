//! Switch, temperature and motor Unit registers on CoreS3 Port A (SDA2, SCL1).

use std::cell::RefCell;
use std::rc::Rc;

use esp_periph::i2c::I2cDevice;
use esp_soc::json::Json;

#[derive(Clone, Copy)]
pub(super) enum Kind {
    ByteSwitch,
    Step16,
    Ncir2,
    BldcDriver,
    Hbridge,
}

impl Kind {
    pub fn address(self) -> u8 {
        match self {
            Self::ByteSwitch => 0x46,
            Self::Step16 => 0x48,
            Self::Ncir2 => 0x5a,
            Self::BldcDriver => 0x65,
            Self::Hbridge => 0x20,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::ByteSwitch => "byteswitch",
            Self::Step16 => "step16",
            Self::Ncir2 => "ncir2",
            Self::BldcDriver => "bldc-driver",
            Self::Hbridge => "hbridge",
        }
    }

    fn writable(self, register: u8) -> bool {
        match self {
            Self::ByteSwitch => matches!(register, 0x10..=0x58 | 0x70..=0xaf | 0xf1),
            Self::Step16 => matches!(register, 0x10 | 0x20 | 0x30 | 0x40 | 0x41 | 0x50..=0x52),
            Self::Ncir2 => false, // The official example reads object temperature and thresholds.
            Self::BldcDriver => matches!(register, 0x00 | 0x10..=0x11 | 0xd0..=0xd3),
            Self::Hbridge => matches!(register, 0x00..=0x05),
        }
    }
}

pub(super) struct PortAUnit {
    pub kind: Kind,
    regs: [u8; 256],
    reads: u64,
    writes: u64,
}

impl PortAUnit {
    pub fn new(kind: Kind) -> Self {
        let mut regs = [0; 256];
        regs[0xfe] = 1;
        regs[0xff] = kind.address();
        match kind {
            Kind::ByteSwitch => {
                regs[0x00] = 0xff;
                regs[0x10..=0x18].fill(128);
                regs[0x60..=0x67].fill(1);
            }
            Kind::Step16 => {
                regs[0x10] = 0xfe;
                regs[0x20] = 50;
                regs[0x30] = 1;
                regs[0x40] = 1;
                regs[0x41] = 255;
            }
            Kind::Ncir2 => {
                regs[0x00..0x02].copy_from_slice(&2550i16.to_le_bytes());
                regs[0x20..0x22].copy_from_slice(&1000i16.to_le_bytes());
                regs[0x22..0x24].copy_from_slice(&4500i16.to_le_bytes());
            }
            Kind::BldcDriver | Kind::Hbridge => {}
        }
        Self { kind, regs, reads: 0, writes: 0 }
    }

    pub fn set_value(&mut self, unit: &str, value: &str) -> bool {
        if unit != self.kind.name() {
            return false;
        }
        let Ok(value) = value.parse::<i16>() else { return false; };
        match self.kind {
            Kind::ByteSwitch if (0..=255).contains(&value) => {
                let bitmap = value as u8;
                self.regs[0x00] = bitmap;
                for bit in 0..8 {
                    self.regs[0x60 + bit] = (bitmap >> bit) & 1;
                }
            }
            Kind::Step16 if (0..=15).contains(&value) => self.regs[0x00] = value as u8,
            Kind::Ncir2 if value >= -4000 => {
                self.regs[0x00..0x02].copy_from_slice(&value.to_le_bytes());
            }
            _ => return false,
        }
        true
    }

    pub fn state(&self) -> Json {
        let signed_register = |start| i16::from_le_bytes([self.regs[start], self.regs[start + 1]]);
        let unsigned_register = |start| u16::from_le_bytes([self.regs[start], self.regs[start + 1]]);
        let input = match self.kind {
            Kind::Ncir2 => Some(i64::from(signed_register(0))),
            Kind::BldcDriver | Kind::Hbridge => None,
            _ => Some(i64::from(self.regs[0])),
        };
        let mut state = vec![
            ("i2c-address", Json::Int(self.regs[0xff].into())),
            ("read-bytes", Json::counter(self.reads)),
            ("written-bytes", Json::counter(self.writes)),
        ];
        if let Some(value) = input {
            state.push(("input-value", Json::Int(value)));
        }
        match self.kind {
            Kind::ByteSwitch => {
                let rgb = |start| Json::register_bytes(self.regs[start..start + 3].iter().copied());
                state.extend([
                    ("led-mode", Json::Int(self.regs[0x19].into())),
                    ("indicator-brightness", Json::Int(self.regs[0x18].into())),
                    ("indicator-bgr", rgb(0x40)),
                    ("user-channel-zero-bgr", rgb(0x20)),
                    ("closed-channel-zero-bgr", rgb(0x70)),
                    ("open-channel-zero-bgr", rgb(0x90)),
                ]);
            }
            Kind::Step16 => state.extend([
                ("led-mode", Json::Int(self.regs[0x10].into())),
                ("led-brightness", Json::Int(self.regs[0x20].into())),
                ("rgb-power", Json::Bool(self.regs[0x40] & 1 != 0)),
                ("rgb", Json::register_bytes(self.regs[0x50..=0x52].iter().copied())),
            ]),
            Kind::Ncir2 => state.extend([
                ("low-alarm-centi-c", Json::Int(signed_register(0x20).into())),
                ("high-alarm-centi-c", Json::Int(signed_register(0x22).into())),
            ]),
            Kind::BldcDriver => {
                let rpm = i32::from_le_bytes([self.regs[0xd0], self.regs[0xd1], self.regs[0xd2], self.regs[0xd3]]);
                state.extend([
                    ("loop-mode", Json::Int(self.regs[0].into())),
                    ("open-loop-pwm", Json::Int(signed_register(0x10).into())),
                    ("target-rpm", Json::Int(rpm.into())),
                ]);
            }
            Kind::Hbridge => state.extend([
                ("direction", Json::Int(self.regs[0].into())),
                ("pwm8-duty", Json::Int(self.regs[1].into())),
                ("pwm16-duty", Json::Int(unsigned_register(0x02).into())),
                ("pwm-hz", Json::Int(unsigned_register(0x04).into())),
            ]),
        }
        Json::Obj(state.into_iter().map(|(k, v)| (k.into(), v)).collect())
    }
}

pub(super) struct Port {
    device: Rc<RefCell<PortAUnit>>,
    cursor: u8,
    next_is_pointer: bool,
}

impl Port {
    pub fn new(device: Rc<RefCell<PortAUnit>>) -> Self {
        Self { device, cursor: 0, next_is_pointer: true }
    }
}

impl I2cDevice for Port {
    fn pins(&self) -> Option<(u8, u8)> { Some((2, 1)) }

    fn address(&self, _configured: u8) -> u8 { self.device.borrow().regs[0xff] }

    fn requested_address(&self, value: u8) -> Option<u8> {
        (!self.next_is_pointer && self.cursor == 0xff
            && matches!(self.device.borrow().kind, Kind::ByteSwitch)
            && (0x08..=0x77).contains(&value)).then_some(value)
    }

    fn start(&mut self, read: bool) -> bool {
        if !read { self.next_is_pointer = true; }
        true
    }

    fn write(&mut self, value: u8) -> bool {
        if self.next_is_pointer {
            self.cursor = value;
            self.next_is_pointer = false;
            return true;
        }
        let address_change = self.requested_address(value).is_some();
        let mut device = self.device.borrow_mut();
        if self.cursor == 0xff && matches!(device.kind, Kind::ByteSwitch) && !address_change {
            return false;
        }
        if address_change || device.kind.writable(self.cursor) {
            device.regs[usize::from(self.cursor)] = value;
            device.writes = device.writes.saturating_add(1);
        }
        self.cursor = self.cursor.wrapping_add(1);
        true
    }

    fn read(&mut self) -> u8 {
        let mut device = self.device.borrow_mut();
        let value = device.regs[usize::from(self.cursor)];
        device.reads = device.reads.saturating_add(1);
        self.cursor = self.cursor.wrapping_add(1);
        value
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn port_preserves_input_registers_and_rejects_foreign_controls() {
        let unit = Rc::new(RefCell::new(PortAUnit::new(Kind::ByteSwitch)));
        let mut port = Port::new(unit.clone());
        assert!(!unit.borrow_mut().set_value("step16", "12"));
        assert!(unit.borrow_mut().set_value("byteswitch", "245"));
        assert!(port.start(false));
        assert!(port.write(0));
        assert!(port.write(0));
        assert!(port.start(false));
        assert!(port.write(0));
        assert!(port.start(true));
        assert_eq!(port.read(), 245);
        assert!(port.start(false));
        assert!(port.write(0x60));
        assert!(port.start(true));
        assert_eq!([port.read(), port.read(), port.read(), port.read()], [1, 0, 1, 0]);
    }

    #[test]
    fn byteswitch_responds_at_the_new_address_only() {
        let unit = Rc::new(RefCell::new(PortAUnit::new(Kind::ByteSwitch)));
        let mut port = Port::new(unit);
        assert!(port.start_address(0x46, 0x46, false));
        assert!(port.write(0xff));
        assert!(!port.write(0x78));
        assert_eq!(port.requested_address(0x47), Some(0x47));
        assert!(port.write(0x47));
        assert!(!port.start_address(0x46, 0x46, false));
        assert!(port.start_address(0x46, 0x47, false));
        assert!(port.write(0xff));
        assert!(port.start_address(0x46, 0x47, true));
        assert_eq!(port.read(), 0x47);
    }

    #[test]
    fn step16_reports_detents_and_guest_rgb() {
        let unit = Rc::new(RefCell::new(PortAUnit::new(Kind::Step16)));
        assert!(!unit.borrow_mut().set_value("step16", "16"));
        assert!(unit.borrow_mut().set_value("step16", "12"));
        let mut port = Port::new(unit);
        assert!(port.start(false));
        assert!(port.write(0x50));
        for value in [0x33, 0x33, 0xff] { assert!(port.write(value)); }
        assert!(port.start(false));
        assert!(port.write(0x50));
        assert!(port.start(true));
        assert_eq!([port.read(), port.read(), port.read()], [0x33, 0x33, 0xff]);
        assert!(port.start(false));
        assert!(port.write(0));
        assert!(port.start(true));
        assert_eq!(port.read(), 12);
    }
}
