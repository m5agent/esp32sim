//! CoreS3 Port A Unit Ultrasonic-I2C and Port B Unit Relay examples.

use std::cell::RefCell;
use std::rc::Rc;

use esp_periph::i2c::I2cDevice;
use esp_soc::board::VirtualCycle;
use esp_soc::json::Json;

use crate::periph::CPU_HZ;

const DISTANCE_CONVERSION_CYCLES: VirtualCycle = CPU_HZ / 20;

pub(super) const ULTRASONIC_ADDRESS: u8 = 0x57;
pub(super) const RELAY_PIN: u8 = 9;

pub(super) struct Ultrasonic {
    cycle: VirtualCycle,
    ready_at: Option<VirtualCycle>,
    distance_mm: u32,
    response: [u8; 3],
    conversion_done: bool,
    triggered: bool,
    read_index: usize,
    reads: u64,
    writes: u64,
    transactions: u64,
}

impl Default for Ultrasonic {
    fn default() -> Self {
        Self {
            cycle: 0, ready_at: None, distance_mm: 1000, response: [0; 3],
            conversion_done: false, triggered: false, read_index: 0, reads: 0, writes: 0, transactions: 0,
        }
    }
}

impl Ultrasonic {
    pub fn advance(&mut self, cycle: VirtualCycle) {
        self.cycle = cycle;
        if self.ready_at.is_some_and(|ready| cycle >= ready) {
            let [_, high, mid, low] = (self.distance_mm * 1000).to_be_bytes();
            self.response = [high, mid, low];
            self.ready_at = None;
            self.conversion_done = true;
        }
    }

    pub fn set_distance(&mut self, value: &str) -> bool {
        let Ok(distance) = value.parse() else { return false; };
        if !(20..=4500).contains(&distance) { return false; }
        self.distance_mm = distance;
        true
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("distance-mm", Json::Int(self.distance_mm.into())),
            ("read-bytes", Json::counter(self.reads)),
            ("written-bytes", Json::counter(self.writes)),
            ("transactions", Json::counter(self.transactions)),
        ])
    }
}

pub(super) struct UltrasonicPort(pub Rc<RefCell<Ultrasonic>>);

impl I2cDevice for UltrasonicPort {
    fn pins(&self) -> Option<(u8, u8)> { Some((2, 1)) }

    fn start(&mut self, read: bool) -> bool {
        let mut device = self.0.borrow_mut();
        if read && !device.conversion_done { return false; }
        device.transactions = device.transactions.saturating_add(1);
        if read { device.read_index = 0; }
        else { device.triggered = false; }
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        let mut device = self.0.borrow_mut();
        if byte != 1 || device.triggered { return false; }
        device.triggered = true;
        device.writes = device.writes.saturating_add(1);
        device.ready_at = Some(device.cycle.saturating_add(DISTANCE_CONVERSION_CYCLES));
        device.conversion_done = false;
        true
    }

    fn read(&mut self) -> u8 {
        let mut device = self.0.borrow_mut();
        let value = device.response.get(device.read_index).copied().unwrap_or(0xff);
        device.read_index = device.read_index.saturating_add(1);
        device.reads = device.reads.saturating_add(1);
        value
    }
}

#[derive(Default)]
pub(super) struct Relay { level: bool, transitions: u64 }

impl Relay {
    pub fn drive(&mut self, level: bool) {
        if self.level != level {
            self.level = level;
            self.transitions = self.transitions.saturating_add(1);
        }
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("output-level", Json::Bool(self.level)),
            ("output-transitions", Json::counter(self.transitions)),
        ])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sonar_acknowledges_a_completed_measurement_on_port_a() {
        let device = Rc::new(RefCell::new(Ultrasonic::default()));
        assert!(!device.borrow_mut().set_distance("4501"));
        assert!(device.borrow_mut().set_distance("1777"));
        let mut port = UltrasonicPort(device.clone());
        assert_eq!(port.pins(), Some((2, 1)));
        assert!(!port.start(true));
        assert!(port.start(false));
        assert!(!port.write(0));
        assert!(port.write(1));
        assert!(!port.write(1));
        device.borrow_mut().advance(DISTANCE_CONVERSION_CYCLES - 1);
        assert!(!port.start(true));
        device.borrow_mut().advance(DISTANCE_CONVERSION_CYCLES);
        assert!(port.start(true));
        assert_eq!(u32::from_be_bytes([0, port.read(), port.read(), port.read()]), 1_777_000);
        assert_eq!(port.read(), 0xff);
    }
}
