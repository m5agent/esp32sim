//! CoreS3 M-Bus register fixtures for the DC Motor and Fan modules.

use std::{cell::RefCell, rc::Rc};

use esp_periph::i2c::I2cDevice;
use esp_soc::json::Json;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Kind { DcMotor, Fan }

impl Kind {
    pub fn name(self) -> &'static str {
        match self { Self::DcMotor => "dc-motor-module", Self::Fan => "fan-module" }
    }

    pub fn address(self) -> u8 {
        match self { Self::DcMotor => 0x56, Self::Fan => 0x18 }
    }
}

pub(super) struct DriveModule {
    pub kind: Kind,
    registers: [u8; 256],
    encoder_step: i16,
    encoder: i32,
    rpm: u16,
    frequency: u16,
    reads: u64,
    writes: u64,
    motor_updates: u64,
}

impl DriveModule {
    pub fn new(kind: Kind) -> Self {
        let mut registers = [0; 256];
        registers[0xfe] = 1;
        registers[0xff] = kind.address();
        Self {
            kind, registers, encoder_step: 0, encoder: 0, rpm: 1530, frequency: 51,
            reads: 0, writes: 0, motor_updates: 0,
        }
    }

    pub fn sample(&mut self, args: &[&str]) -> bool {
        match (self.kind,args) {
            (Kind::DcMotor,[step]) => {
                let Ok(step) = step.parse() else { return false; };
                self.encoder_step = step;
            }
            (Kind::Fan,[rpm,frequency]) => {
                let (Ok(rpm),Ok(frequency)) = (rpm.parse(),frequency.parse()) else { return false; };
                (self.rpm,self.frequency) = (rpm,frequency);
            }
            _ => return false,
        }
        true
    }

    fn fan_on(&self) -> bool { self.registers[0] == 1 }

    fn read(&mut self, address: u8) -> u8 {
        self.reads = self.reads.saturating_add(1);
        match (self.kind,address) {
            (Kind::DcMotor, 0x08..=0x0b) => self.encoder.to_le_bytes()[usize::from(address - 0x08)],
            (Kind::Fan, 0x30..=0x31) if self.fan_on() => self.rpm.to_le_bytes()[usize::from(address - 0x30)],
            (Kind::Fan, 0x40..=0x41) if self.fan_on() => self.frequency.to_le_bytes()[usize::from(address - 0x40)],
            _ => self.registers[usize::from(address)],
        }
    }

    fn write(&mut self, address: u8, value: u8) {
        let writable = match self.kind {
            Kind::DcMotor => address <= 7,
            Kind::Fan => matches!(address, 0x00 | 0x10 | 0x20),
        };
        if !writable { return; }
        self.registers[usize::from(address)] = value;
        self.writes = self.writes.saturating_add(1);
        if self.kind == Kind::DcMotor && address == 1 {
            self.encoder = self.encoder.wrapping_add(i32::from(self.encoder_step));
            self.motor_updates = self.motor_updates.saturating_add(1);
        }
    }

    pub fn state(&self) -> Json {
        let mut fields = vec![
            ("i2c-address",Json::Int(self.kind.address().into())),
            ("read-bytes",Json::counter(self.reads)),
            ("written-bytes",Json::counter(self.writes)),
        ];
        match self.kind {
            Kind::DcMotor => fields.extend([
                ("motor-1-command",Json::Int(i16::from_le_bytes([self.registers[0], self.registers[1]]).into())),
                ("encoder-1-count",Json::Int(self.encoder.into())),
                ("encoder-1-step",Json::Int(self.encoder_step.into())),
                ("motor-updates",Json::counter(self.motor_updates)),
            ]),
            Kind::Fan => fields.extend([
                ("enabled",Json::Bool(self.fan_on())),
                ("pwm-frequency-mode",Json::Int(self.registers[0x10].into())),
                ("pwm-duty-percent",Json::Int(self.registers[0x20].into())),
                ("tach-rpm",Json::Int(if self.fan_on() { self.rpm.into() } else { 0 })),
                ("signal-frequency",Json::Int(if self.fan_on() { self.frequency.into() } else { 0 })),
            ]),
        }
        Json::Obj(fields.into_iter().map(|(name,value)|(name.into(),value)).collect())
    }
}

pub(super) struct Port {
    module: Rc<RefCell<DriveModule>>,
    pointer: u8,
    address_pending: bool,
}

impl Port {
    pub fn new(module: Rc<RefCell<DriveModule>>) -> Self {
        Self { module, pointer: 0, address_pending: true }
    }
}

impl I2cDevice for Port {
    fn start(&mut self, read: bool) -> bool {
        if !read { self.address_pending = true; }
        true
    }

    fn write(&mut self, value: u8) -> bool {
        if self.address_pending {
            self.pointer = value;
            self.address_pending = false;
        } else {
            self.module.borrow_mut().write(self.pointer, value);
            self.pointer = self.pointer.wrapping_add(1);
        }
        true
    }

    fn read(&mut self) -> u8 {
        let value = self.module.borrow_mut().read(self.pointer);
        self.pointer = self.pointer.wrapping_add(1);
        value
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn motor_command_advances_the_signed_encoder_fixture() {
        let mut module = DriveModule::new(Kind::DcMotor);
        assert!(module.sample(&["-125"]));
        module.write(0, 250);
        assert_eq!(module.encoder, 0);
        module.write(1, 0xff);
        let bytes = [0x08,0x09,0x0a,0x0b].map(|register| module.read(register));
        assert_eq!(i32::from_le_bytes(bytes), -125);
        assert_eq!(module.motor_updates, 1);
    }

    #[test]
    fn fan_exposes_the_tachometer_only_while_enabled() {
        let mut module = DriveModule::new(Kind::Fan);
        assert!(module.sample(&["2340","78"]));
        assert_eq!(module.read(0x30), 0);
        module.write(0, 1);
        assert_eq!(u16::from_le_bytes([module.read(0x30),module.read(0x31)]),2340);
        assert_eq!(module.read(0x40),78);
    }
}
