//! ByteSwitch and Step16 register paths on CoreS3 Port A (SDA2, SCL1).

use std::cell::RefCell;
use std::rc::Rc;

use esp_periph::i2c::I2cDevice;
use esp_soc::json::Json;

#[derive(Clone, Copy)]
pub(super) enum Kind {
    ByteSwitch,
    Step16,
}

impl Kind {
    pub fn address(self) -> u8 {
        match self {
            Self::ByteSwitch => 0x46,
            Self::Step16 => 0x48,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::ByteSwitch => "byteswitch",
            Self::Step16 => "step16",
        }
    }

    fn writable(self, register: u8) -> bool {
        match self {
            Self::ByteSwitch => matches!(register, 0x10..=0x58 | 0x70..=0xaf | 0xf1),
            Self::Step16 => matches!(register, 0x10 | 0x20 | 0x30 | 0x40 | 0x41 | 0x50..=0x52),
        }
    }
}

pub(super) struct SwitchEncoder {
    pub kind: Kind,
    regs: [u8; 256],
    reads: u64,
    writes: u64,
}

impl SwitchEncoder {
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
        }
        Self { kind, regs, reads: 0, writes: 0 }
    }

    pub fn set_value(&mut self, unit: &str, value: &str) -> bool {
        let Ok(value) = value.parse::<u8>() else { return false; };
        if unit != self.kind.name() || (matches!(self.kind, Kind::Step16) && value > 15) {
            return false;
        }
        self.regs[0x00] = value;
        if matches!(self.kind, Kind::ByteSwitch) {
            for bit in 0..8 {
                self.regs[0x60 + bit] = (value >> bit) & 1;
            }
        }
        true
    }

    pub fn state(&self) -> Json {
        let mut state = vec![
            ("i2c-address", Json::Int(self.kind.address().into())),
            ("input-value", Json::Int(self.regs[0x00].into())),
            ("read-bytes", Json::counter(self.reads)),
            ("written-bytes", Json::counter(self.writes)),
        ];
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
        }
        Json::Obj(state.into_iter().map(|(k, v)| (k.into(), v)).collect())
    }
}

pub(super) struct Port {
    device: Rc<RefCell<SwitchEncoder>>,
    cursor: u8,
    next_is_pointer: bool,
}

impl Port {
    pub fn new(device: Rc<RefCell<SwitchEncoder>>) -> Self {
        Self { device, cursor: 0, next_is_pointer: true }
    }
}

impl I2cDevice for Port {
    fn pins(&self) -> Option<(u8, u8)> { Some((2, 1)) }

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
        let mut device = self.device.borrow_mut();
        if device.kind.writable(self.cursor) {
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
        let unit = Rc::new(RefCell::new(SwitchEncoder::new(Kind::ByteSwitch)));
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
    fn step16_reports_detents_and_guest_rgb() {
        let unit = Rc::new(RefCell::new(SwitchEncoder::new(Kind::Step16)));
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
