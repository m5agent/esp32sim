//! M-Bus connection used by the three FACES III accessories.
use std::collections::VecDeque;

use esp_periph::i2c::I2cDevice;
use esp_soc::json::Json;

pub(super) const ADDRESS: u8 = 0x08;
pub(super) const IRQ_PIN: u8 = 10;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum FacesKind {
    Calculator = 0x01,
    Keyboard = 0x02,
    Gamepad = 0x03,
}

pub(super) struct Faces {
    kind: FacesKind,
    events: VecDeque<u8>,
    buttons: u8,
    register: Option<u8>,
    read_register: Option<u8>,
    writes: u64,
    event_reads: u64,
}

impl Faces {
    pub fn new(kind: FacesKind) -> Self {
        Self { kind, events: VecDeque::new(), buttons: 0xff, register: None,
               read_register: None, writes: 0, event_reads: 0 }
    }

    pub fn reset(&mut self) { *self = Self::new(self.kind); }

    pub fn irq_high(&self) -> bool { self.events.is_empty() }

    pub fn input(&mut self, args: &[&str]) -> bool {
        if self.events.len() >= 16 { return false; }
        let event = match (self.kind, args) {
            (FacesKind::Calculator | FacesKind::Keyboard, ["key", value]) => {
                let bytes = value.as_bytes();
                if bytes.len() != 1 || !(b' '..=b'~').contains(&bytes[0]) { return false; }
                bytes[0]
            }
            (FacesKind::Gamepad, ["button", button, state @ ("down" | "up")]) => {
                let mask = match *button {
                    "up" => 0x01,
                    "down" => 0x02,
                    "left" => 0x04,
                    "right" => 0x08,
                    "a" => 0x10,
                    "b" => 0x20,
                    "select" => 0x40,
                    "start" => 0x80,
                    _ => return false,
                };
                let next = if *state == "down" { self.buttons & !mask } else { self.buttons | mask };
                if next == self.buttons { return false; }
                self.buttons = next;
                next
            }
            _ => return false,
        };
        self.events.push_back(event);
        true
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("device-id", Json::Int(self.kind as i64)),
            ("irq-high", Json::Bool(self.irq_high())),
            ("queued-events", Json::Int(self.events.len() as i64)),
            ("register-writes", Json::Int(self.writes as i64)),
            ("event-reads", Json::Int(self.event_reads as i64)),
        ])
    }
}

impl I2cDevice for Faces {
    fn start(&mut self, read: bool) -> bool {
        if read { self.read_register = self.register.take(); }
        else { self.register = None; }
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        self.writes += 1;
        if self.register.is_none() { self.register = Some(byte); }
        true
    }

    fn stop(&mut self) {
        self.register = None;
        self.read_register = None;
    }

    fn read(&mut self) -> u8 {
        match self.read_register {
            Some(0xd0) => self.kind as u8,
            Some(0xff) => ADDRESS,
            Some(_) => 0,
            None => {
                if let Some(event) = self.events.pop_front() {
                    self.event_reads += 1;
                    event
                } else if self.kind == FacesKind::Gamepad {
                    self.buttons
                } else { 0 }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gamepad_reports_variant_and_clears_irq_only_after_both_transitions_are_read() {
        let mut pad = Faces::new(FacesKind::Gamepad);
        assert!(pad.start(false));
        assert!(pad.write(0xd0));
        assert!(pad.start(true));
        assert_eq!(pad.read(), 3);
        pad.stop();
        assert!(!pad.input(&["key", "X"]));
        assert!(pad.input(&["button", "up", "down"]));
        assert!(!pad.input(&["button", "up", "down"]));
        assert!(pad.input(&["button", "up", "up"]));
        assert!(!pad.irq_high());
        assert!(pad.start(true));
        assert_eq!(pad.read(), 0xfe);
        assert!(!pad.irq_high());
        pad.stop();
        assert!(pad.start(true));
        assert_eq!(pad.read(), 0xff);
        assert!(pad.irq_high());
    }
}
