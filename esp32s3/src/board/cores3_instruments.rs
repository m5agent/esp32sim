//! CoreS3 I²C documentation fixtures. The battery module reuses the existing
//! INA226 conversion model. PPS exposes its digital control and readback registers.
use std::{cell::RefCell, rc::Rc};

use esp_periph::i2c::I2cDevice;
use esp_soc::{devices::ina226::Ina226, json::Json};

use crate::periph::CPU_HZ;

#[derive(Clone, Copy)]
pub(super) enum Kind {
    Battery,
    Pps,
}

impl Kind {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Battery => "module-16340",
            Self::Pps => "pps-module",
        }
    }

    pub const fn address(self) -> u8 {
        match self {
            Self::Battery => 0x45,
            Self::Pps => 0x35,
        }
    }
}

enum Chip {
    Battery(Ina226),
    Pps(Pps),
}

pub(super) struct Instrument {
    pub kind: Kind,
    chip: Chip,
    reads: u64,
    writes: u64,
}

impl Instrument {
    pub fn new(kind: Kind) -> Self {
        let chip = match kind {
            Kind::Battery => Chip::Battery(Ina226::new(CPU_HZ, 20_000, false, 7800, 250)),
            Kind::Pps => Chip::Pps(Pps::default()),
        };
        Self { kind, chip, reads: 0, writes: 0 }
    }

    pub fn advance(&mut self, cycle: u64) {
        if let Chip::Battery(ina) = &mut self.chip { ina.advance(cycle); }
    }

    pub fn sample(&mut self, sample: &str) -> bool {
        match (&mut self.chip, sample) {
            (Chip::Battery(ina), "a") => ina.supply(7800, 250),
            (Chip::Battery(ina), "b") => ina.supply(6800, 750),
            (Chip::Pps(pps), "a" | "b") => {
                pps.load_ohms = if sample == "a" { 20.0 } else { 2.0 };
                pps.update_output();
            }
            _ => return false,
        }
        true
    }

    pub fn state(&self) -> Json {
        let reads = ("read-bytes", Json::counter(self.reads));
        let writes = ("written-bytes", Json::counter(self.writes));
        match &self.chip {
            Chip::Battery(_) => Json::object([reads, writes]),
            Chip::Pps(pps) => Json::object([
                reads,
                writes,
                ("enabled", Json::Bool(pps.data[0x04] != 0)),
                ("mode", Json::Int(i64::from(pps.data[0x05]))),
                ("voltage-mv", Json::Int((pps.float(0x08) * 1000.0).round() as i64)),
                ("current-ma", Json::Int((pps.float(0x0c) * 1000.0).round() as i64)),
            ]),
        }
    }

    fn device(&mut self) -> &mut dyn I2cDevice {
        match &mut self.chip {
            Chip::Battery(ina) => ina,
            Chip::Pps(pps) => pps,
        }
    }
}

pub(super) struct Port(pub Rc<RefCell<Instrument>>);

impl I2cDevice for Port {
    fn start(&mut self, read: bool) -> bool { self.0.borrow_mut().device().start(read) }
    fn write(&mut self, byte: u8) -> bool {
        let mut instrument = self.0.borrow_mut();
        instrument.writes += 1;
        instrument.device().write(byte)
    }
    fn read(&mut self) -> u8 {
        let mut instrument = self.0.borrow_mut();
        instrument.reads += 1;
        instrument.device().read()
    }
    fn stop(&mut self) { self.0.borrow_mut().device().stop(); }
}

struct Pps {
    data: [u8; 32],
    pointer: u8,
    address_phase: bool,
    load_ohms: f32,
}

impl Default for Pps {
    fn default() -> Self {
        Self { data: [0; 32], pointer: 0, address_phase: true, load_ohms: 20.0 }
    }
}

impl Pps {
    fn float(&self, register: usize) -> f32 {
        f32::from_le_bytes(std::array::from_fn(|offset| self.data[register + offset]))
    }

    fn update_output(&mut self) {
        let voltage = self.float(0x18);
        let limit = self.float(0x1c);
        if !(0.0..=30.0).contains(&voltage) || !(0.0..=5.0).contains(&limit) { return; }
        let ideal_current = voltage / self.load_ohms;
        let (mode, voltage, current) = if self.data[0x04] == 0 {
            (0, 0.0, 0.0)
        } else if ideal_current <= limit {
            (1, voltage, ideal_current)
        } else {
            (2, self.load_ohms * limit, limit)
        };
        self.data[0x05] = mode;
        self.data[0x08..0x0c].copy_from_slice(&voltage.to_le_bytes());
        self.data[0x0c..0x10].copy_from_slice(&current.to_le_bytes());
    }
}

impl I2cDevice for Pps {
    fn start(&mut self, read: bool) -> bool {
        self.address_phase = !read;
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        if self.address_phase {
            self.pointer = byte;
            self.address_phase = false;
            return true;
        }
        let register = self.pointer;
        self.pointer = self.pointer.wrapping_add(1);
        if matches!(register, 0x04 | 0x18..=0x1f) {
            self.data[usize::from(register)] = byte;
        }
        true
    }

    fn read(&mut self) -> u8 {
        let data = self.data.get(usize::from(self.pointer)).copied().unwrap_or(0);
        self.pointer = self.pointer.wrapping_add(1);
        data
    }

    fn stop(&mut self) { self.update_output(); }
}
