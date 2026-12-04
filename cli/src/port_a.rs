//! Native Port A I2C peers. The register layouts match the host's QEMU fixtures
//! (0048 for Joystick2, 0123 for NCIR2 and 0119 for 4Relay).
use esp_periph::i2c::I2cDevice;
use std::{cell::RefCell, rc::Rc};

pub struct Unit {
    address: u8,
    registers: [u8; 256],
    pointer: u8,
    selecting: bool,
}

impl Unit {
    pub fn parse(spec: &str) -> Option<Self> {
        let mut fields = spec.split(',');
        let kind = fields.next()?;
        let first = fields.next()?.parse::<i16>().ok()?.to_le_bytes();
        let second = fields.next()?.parse::<i16>().ok()?.to_le_bytes();
        let released = u8::from(!fields.next()?.parse::<bool>().ok()?);
        if fields.next().is_some() {
            return None;
        }
        let mut registers = [0; 256];
        registers[0..2].copy_from_slice(&first);
        registers[0xfe] = 1;
        let address = match kind {
            "joystick2" => {
                registers[2..4].copy_from_slice(&second);
                registers[0x50..0x52].copy_from_slice(&first);
                registers[0x52..0x54].copy_from_slice(&second);
                registers[0x20] = released;
                0x63
            }
            "ncir2" => {
                registers[0x10..0x12].fill(0xff);
                registers[0x70] = released;
                registers[0x90..0x92].copy_from_slice(&second);
                0x5a
            }
            "4relay" if first == [0; 2] && second == [0; 2] && released == 1 => 0x26,
            _ => return None,
        };
        registers[0xff] = address;
        Some(Self { address, registers, pointer: 0, selecting: false })
    }

    pub fn attach<const N: usize>(self, pins: (u8, u8), controllers: &mut [esp_periph::i2c::I2c<N>])
    where
        esp_periph::i2c::I2c<N>: Attach,
    {
        let address = self.address;
        let shared = Rc::new(RefCell::new(self));
        for controller in controllers {
            controller.attach_unit(address, Peer { pins, shared: shared.clone() });
        }
    }
}

pub trait Attach {
    fn attach_unit(&mut self, addr: u8, peer: Peer);
}

macro_rules! controller {
    ($slots:literal) => {
        impl Attach for esp_periph::i2c::I2c<$slots> {
            fn attach_unit(&mut self, addr: u8, peer: Peer) {
                self.attach(addr, Box::new(peer));
            }
        }
    };
}
controller!(8);
controller!(16);

pub struct Peer {
    pins: (u8, u8),
    shared: Rc<RefCell<Unit>>,
}

impl I2cDevice for Peer {
    fn pins(&self) -> Option<(u8, u8)> { Some(self.pins) }

    fn start(&mut self, read: bool) -> bool {
        self.shared.borrow_mut().selecting = !read;
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        let mut unit = self.shared.borrow_mut();
        if unit.selecting {
            unit.pointer = byte;
            unit.selecting = false;
            return true;
        }
        let register = unit.pointer;
        let writable = match unit.address {
            0x26 => matches!(register, 0x10 | 0x11),
            0x63 => matches!(register, 0x30..=0x32),
            0x5a => matches!(register, 0x10..=0x11 | 0x20..=0x23 | 0x30..=0x35 |
                0x40..=0x53 | 0x60..=0x62 | 0x80),
            _ => false,
        };
        if writable {
            unit.registers[register as usize] = byte;
            unit.pointer = register.wrapping_add(1);
        }
        writable
    }

    fn read(&mut self) -> u8 {
        let mut unit = self.shared.borrow_mut();
        let value = unit.registers[unit.pointer as usize];
        unit.pointer = unit.pointer.wrapping_add(1);
        value
    }
}
