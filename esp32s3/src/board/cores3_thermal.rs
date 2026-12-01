//! MLX90640 Port A fixture. The generated EEPROM and RAM words exercise
//! the original driver's calibration, two-subpage readout and RGB rendering.
use std::cell::RefCell;
use std::rc::Rc;

use esp_periph::i2c::I2cDevice;
use esp_soc::json::Json;

use crate::periph::CPU_HZ;

pub(super) const ADDRESS: u8 = 0x33;
const STATUS: u16 = 0x8000;
const CONTROL: u16 = 0x800d;
const READY: u16 = 0x0008;
const RAM: u16 = 0x0400;
const EEPROM: u16 = 0x2400;
const WORDS: u16 = 832;

#[derive(Clone, Copy)]
enum Scene {
    Left,
    Right,
}

impl Scene {
    fn name(self) -> &'static str {
        match self {
            Self::Left => "left",
            Self::Right => "right",
        }
    }

    fn word(self, offset: u16) -> u16 {
        let (center, background, hot) = match self {
            Self::Left => (8, 20, 140),
            Self::Right => (23, 20, 140),
        };
        match offset {
            0..=767 => {
                let x = i32::from(offset % 32) - center;
                let y = i32::from(offset / 32) - 11;
                if x * x + y * y < 49 { hot } else { background }
            }
            768 => 19_400,
            778 => 6273,
            800 => 1700,
            810 => (-13056i16) as u16,
            _ => 0,
        }
    }
}

fn calibration(offset: u16) -> u16 {
    // Synthetic profile with a nominal 25 °C ambient and 3.3 V supply at
    // the programmed ADC resolution. The MLX90640 datasheet sections
    // 10.7.3 and 11.1 define the packed fields. All 768 pixels share gain,
    // sensitivity and fine offset terms, with no outlier flag.
    match offset {
        12 => 0x8901, // default control
        16 => 0x4000, // PTAT alpha = 9, zero offset correction scales
        32 => 0x1000, // sensitivity scale
        33 => 64,     // sensitivity base
        48 => 6273,   // gain
        49 => 12_842, // reference PTAT for the synthetic RAM words
        50 => 0x0150, // PTAT temperature coefficient
        51 => 0x9d68, // VDD coefficient and reference
        52 => 0x1111, // voltage correction terms
        54 | 55 => 0x0101, // temperature correction terms
        56 => 0x2333, // ADC resolution and correction scales
        63 => 0x2889, // sensitivity temperature ranges
        64..=831 => 0x0010,
        _ => 0,
    }
}

pub(super) struct Thermal {
    control: u16,
    page: u16,
    ready: bool,
    deadline: Option<u64>,
    selected: Scene,
    frame: Scene,
    subpages: u64,
    ram_read: u64,
    eeprom_read: u64,
    guest_cycle: u64,
}

impl Default for Thermal {
    fn default() -> Self {
        Self {
            control: calibration(12), page: 1, ready: false, deadline: Some(CPU_HZ),
            selected: Scene::Left, frame: Scene::Left, subpages: 0,
            ram_read: 0, eeprom_read: 0, guest_cycle: 0,
        }
    }
}

impl Thermal {
    pub(super) fn deadline(&self) -> Option<u64> { self.deadline }

    fn period(&self) -> u64 {
        let rate = (self.control >> 7) & 7;
        (2 * CPU_HZ) >> rate
    }

    pub(super) fn advance(&mut self, cycle: u64) {
        self.guest_cycle = cycle;
        if self.deadline.is_none_or(|deadline| cycle < deadline) { return; }
        self.deadline = None;
        self.page ^= 1;
        if self.page == 0 { self.frame = self.selected; }
        self.ready = true;
        self.subpages += 1;
    }

    pub(super) fn set_scene(&mut self, name: &str) -> bool {
        self.selected = match name {
            "left" => Scene::Left,
            "right" => Scene::Right,
            _ => return false,
        };
        true
    }

    fn write(&mut self, register: u16, word: u16) {
        match register {
            STATUS if word & READY == 0 && self.ready => {
                self.ready = false;
                self.deadline = Some(self.guest_cycle.saturating_add(self.period()));
            }
            CONTROL => self.control = word,
            _ => {}
        }
    }

    fn read(&mut self, register: u16) -> u16 {
        match register {
            STATUS => self.page | if self.ready { READY } else { 0 },
            CONTROL => self.control,
            reg if (RAM..RAM + WORDS).contains(&reg) => {
                self.ram_read += 1;
                self.frame.word(reg - RAM)
            }
            reg if (EEPROM..EEPROM + WORDS).contains(&reg) => {
                self.eeprom_read += 1;
                calibration(reg - EEPROM)
            }
            _ => 0,
        }
    }

    pub(super) fn state(&self) -> Json {
        Json::object([
            ("scene", Json::Str(self.frame.name().into())),
            ("subpages", Json::counter(self.subpages)),
            ("ram-words-read", Json::counter(self.ram_read)),
            ("eeprom-words-read", Json::counter(self.eeprom_read)),
            ("refresh-code", Json::Int(((self.control >> 7) & 7).into())),
        ])
    }
}

pub(super) struct Port {
    thermal: Rc<RefCell<Thermal>>,
    register: u16,
    address_bytes: u8,
    high: Option<u8>,
    rx_word: Option<u16>,
}

impl Port {
    pub(super) fn new(thermal: Rc<RefCell<Thermal>>) -> Self {
        Self { thermal, register: 0, address_bytes: 0, high: None, rx_word: None }
    }
}

impl I2cDevice for Port {
    fn pins(&self) -> Option<(u8, u8)> { Some((2, 1)) }

    fn start(&mut self, read: bool) -> bool {
        self.high = None;
        self.rx_word = None;
        if !read { self.address_bytes = 0; }
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        if self.address_bytes < 2 {
            self.register = self.register << 8 | u16::from(byte);
            self.address_bytes += 1;
        } else if let Some(high) = self.high.take() {
            self.thermal.borrow_mut().write(self.register, u16::from_be_bytes([high, byte]));
            self.register = self.register.wrapping_add(1);
        } else {
            self.high = Some(byte);
        }
        true
    }

    fn read(&mut self) -> u8 {
        if let Some(word) = self.rx_word.take() {
            self.register = self.register.wrapping_add(1);
            word as u8
        } else {
            let word = self.thermal.borrow_mut().read(self.register);
            self.rx_word = Some(word);
            (word >> 8) as u8
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn register_reads_and_scene_changes_at_a_frame_boundary() {
        let state = Rc::new(RefCell::new(Thermal::default()));
        let mut port = Port::new(state.clone());
        fn read_word(port: &mut Port, register: u16) -> u16 {
            assert!(port.start(false));
            for byte in register.to_be_bytes() { assert!(port.write(byte)); }
            assert!(port.start(true));
            u16::from_be_bytes([port.read(), port.read()])
        }
        assert_eq!(read_word(&mut port, EEPROM + 48), 6273);
        state.borrow_mut().advance(CPU_HZ);
        assert_eq!(read_word(&mut port, STATUS), READY);
        assert_eq!(read_word(&mut port, RAM + 11 * 32 + 8), 140);
        assert!(state.borrow_mut().set_scene("right"));
        assert!(!state.borrow_mut().set_scene("other"));
        state.borrow_mut().write(STATUS, 0x0030);
        let next_due = state.borrow().deadline().unwrap();
        state.borrow_mut().advance(next_due);
        assert_eq!(read_word(&mut port, STATUS), READY | 1);
        assert_eq!(read_word(&mut port, RAM + 11 * 32 + 8), 140);
        state.borrow_mut().write(STATUS, 0x0030);
        let next_due = state.borrow().deadline().unwrap();
        state.borrow_mut().advance(next_due);
        assert_eq!(read_word(&mut port, RAM + 11 * 32 + 8), 20);
        assert_eq!(read_word(&mut port, RAM + 11 * 32 + 23), 140);
    }
}
