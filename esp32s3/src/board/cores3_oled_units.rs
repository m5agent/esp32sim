//! Port A monochrome displays used by the pinned M5GFX Unit drivers.
use std::cell::RefCell;
use std::rc::Rc;

use esp_periph::i2c::I2cDevice;
use esp_soc::{devices::sh1107::Sh1107, json::Json};

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Kind {
    Glass,
    Glass2,
    MiniOled,
    Oled,
}

impl Kind {
    pub(super) fn name(self) -> &'static str {
        match self {
            Self::Glass => "glass",
            Self::Glass2 => "glass2",
            Self::MiniOled => "mini-oled",
            Self::Oled => "oled",
        }
    }

    pub(super) fn address(self) -> u8 {
        if self == Self::Glass { 0x3d } else { 0x3c }
    }

    fn dimensions(self) -> (usize, usize) {
        match self {
            Self::Glass | Self::Glass2 => (128, 64),
            Self::MiniOled => (72, 40),
            Self::Oled => (64, 128),
        }
    }
}

struct Ssd1306 {
    ram: [u8; 1024],
    column: u8,
    page: u8,
    columns: (u8, u8),
    pages: (u8, u8),
    mode: u8,
    command: u8,
    pending: u8,
    first: u8,
    on: bool,
    inverse: bool,
    all_on: bool,
    remap: bool,
    reverse_com: bool,
    start_line: u8,
    offset: u8,
}

impl Default for Ssd1306 {
    fn default() -> Self {
        Self {
            ram: [0; 1024], column: 0, page: 0, columns: (0, 127), pages: (0, 7),
            mode: 2, command: 0, pending: 0, first: 0, on: false, inverse: false, all_on: false,
            remap: false, reverse_com: false, start_line: 0, offset: 0,
        }
    }
}

impl Ssd1306 {
    fn command(&mut self, byte: u8) {
        if self.pending != 0 {
            self.pending -= 1;
            match (self.command, self.pending) {
                (0x20, _) => self.mode = byte & 3,
                (0xd3, _) => self.offset = byte & 63,
                (0x21 | 0x22, 1) => self.first = byte,
                (0x21, 0) => {
                    self.column = self.first & 127;
                    self.columns = (self.column, byte & 127);
                }
                (0x22, 0) => {
                    self.page = self.first & 7;
                    self.pages = (self.page, byte & 7);
                }
                _ => {}
            }
            return;
        }
        self.command = byte;
        match byte {
            0x00..=0x0f => self.column = (self.column & 0x70) | byte,
            0x10..=0x17 => self.column = (self.column & 0x0f) | ((byte & 7) << 4),
            0x20 | 0x81 | 0x8d | 0xa8 | 0xad | 0xd3 | 0xd5 | 0xd9 | 0xda | 0xdb => self.pending = 1,
            0x21 | 0x22 => self.pending = 2,
            0x40..=0x7f => self.start_line = byte & 63,
            0xa0 | 0xa1 => self.remap = byte & 1 != 0,
            0xa4 | 0xa5 => self.all_on = byte & 1 != 0,
            0xa6 | 0xa7 => self.inverse = byte & 1 != 0,
            0xae | 0xaf => self.on = byte & 1 != 0,
            0xb0..=0xb7 => self.page = byte & 7,
            0xc0 | 0xc8 => self.reverse_com = byte & 8 != 0,
            _ => {}
        }
    }

    fn write_data(&mut self, byte: u8) {
        self.ram[usize::from(self.page) * 128 + usize::from(self.column)] = byte;
        let advance = |value, (min, max)| if value >= max { min } else { value + 1 };
        match self.mode {
            0 => {
                self.column = advance(self.column, self.columns);
                if self.column == self.columns.0 { self.page = advance(self.page, self.pages); }
            }
            1 => {
                self.page = advance(self.page, self.pages);
                if self.page == self.pages.0 { self.column = advance(self.column, self.columns); }
            }
            _ => self.column = (self.column + 1) & 127,
        }
    }

    fn pixel(&self, column: usize, row: usize) -> bool {
        let column = if self.remap { 127 - column } else { column };
        let row = if self.reverse_com { 63 - row } else { row };
        let row = (row + usize::from(self.start_line) + 64 - usize::from(self.offset)) & 63;
        self.on && (self.all_on || ((self.ram[(row / 8) * 128 + column] & (1 << (row % 8)) != 0) ^ self.inverse))
    }
}

struct Glass {
    picture: [u8; 1024],
    gram: [u8; 1024],
    visible: [u8; 1024],
    register: u8,
    on: bool,
    inverse: bool,
    buttons: u8,
    buzzer: [u8; 8],
}

impl Default for Glass {
    fn default() -> Self {
        Self { picture: [0; 1024], gram: [0; 1024], visible: [0; 1024], register: 0, on: true, inverse: false, buttons: 0, buzzer: [0; 8] }
    }
}

impl Glass {
    fn command(&mut self, data: &[u8]) -> usize {
        let Some((&register, payload)) = data.split_first() else { return 0 };
        self.register = register;
        match (register, payload) {
            (0x00, [_]) => self.gram.fill(0),
            (0x10, [1]) => self.visible = self.gram,
            (0x70, [sleep]) => self.on = *sleep == 0,
            (0x90, [lo, hi, value]) => {
                let index = usize::from(u16::from_le_bytes([*lo, *hi]));
                if let Some(byte) = self.picture.get_mut(index) {
                    *byte = *value;
                    return 1;
                }
            }
            (0xa0, [inverse]) => self.inverse = *inverse != 0,
            // The M5GFX driver copies one vertical 8-row slice per blit.
            (0xb0, [x, y, width, 8, 1]) if *x < 128 && *y < 64 && y & 7 == 0 => {
                let column = usize::from(*x);
                let start = usize::from(*y / 8) * 128 + column;
                let width = usize::from(*width).min(128 - column);
                self.gram[start..start + width].copy_from_slice(&self.picture[..width]);
            }
            _ => {}
        }
        0
    }

    fn read(&self) -> u8 {
        match self.register {
            0xfe => 1,
            0xd0 => u8::from(self.buttons & 1 == 0),
            0xd1 => u8::from(self.buttons & 2 == 0),
            _ => 0,
        }
    }

    fn pixel(&self, column: usize, row: usize) -> bool {
        self.on && ((self.visible[(row / 8) * 128 + column] & (1 << (row % 8)) != 0) ^ self.inverse)
    }
}

enum Panel {
    Glass(Box<Glass>),
    Ssd(Box<Ssd1306>),
    Sh(Box<Sh1107>),
}

pub(super) struct OledUnit {
    pub(super) kind: Kind,
    panel: Panel,
    commands: u64,
    data_bytes: u64,
    read_bytes: u64,
}

impl OledUnit {
    pub(super) fn new(kind: Kind) -> Self {
        let panel = match kind {
            Kind::Glass => Panel::Glass(Box::default()),
            Kind::Glass2 | Kind::MiniOled => Panel::Ssd(Box::default()),
            Kind::Oled => Panel::Sh(Box::default()),
        };
        Self { kind, panel, commands: 0, data_bytes: 0, read_bytes: 0 }
    }

    pub(super) fn set_glass_inputs(&mut self, buttons: u8, buzzer: [u8; 8]) {
        if let Panel::Glass(panel) = &mut self.panel {
            panel.buttons = buttons;
            panel.buzzer = buzzer;
        }
    }

    pub(super) fn set_oled_inputs(&mut self, contrast: u8, on: bool, inverted: bool, line: u8) {
        let power = 0xae | u8::from(on);
        let inverse = 0xa6 | u8::from(inverted);
        match &mut self.panel {
            Panel::Ssd(panel) => {
                for command in [0x81, contrast, power, inverse, 0x40 | (line & 63)] {
                    panel.command(command);
                }
            }
            Panel::Sh(panel) => {
                for command in [0x81, contrast, power, inverse, 0xdc, line] {
                    panel.write(false, command);
                }
            }
            Panel::Glass(_) => {}
        }
    }

    pub(super) fn state(&self) -> Json {
        let (width, height) = self.kind.dimensions();
        let mut frame = Vec::with_capacity(width * height / 8);
        for row in 0..height {
            for base in (0..width).step_by(8) {
                let mut byte = 0;
                for bit in 0..8 {
                    let column = base + bit;
                    let lit = match &self.panel {
                        Panel::Glass(panel) => panel.pixel(column, row),
                        Panel::Ssd(panel) => {
                            // Both SSD panels mount with the opposite scan corner from GLASS.
                            let offset = if self.kind == Kind::MiniOled { 28 } else { 0 };
                            panel.pixel(offset + width - 1 - column, height - 1 - row)
                        }
                        Panel::Sh(panel) => panel.pixel(column + 32, row) != 0,
                    };
                    if lit { byte |= 1 << bit; }
                }
                frame.push(byte);
            }
        }
        Json::object([
            ("width", Json::Int(width as i64)),
            ("height", Json::Int(height as i64)),
            ("commands", Json::counter(self.commands)),
            ("data-bytes", Json::counter(self.data_bytes)),
            ("read-bytes", Json::counter(self.read_bytes)),
            ("frame", Json::register_bytes(frame)),
            ("buzzer", Json::register_bytes(match &self.panel {
                Panel::Glass(panel) => panel.buzzer.to_vec(),
                _ => Vec::new(),
            })),
        ])
    }
}

pub(super) struct Port {
    unit: Rc<RefCell<OledUnit>>,
    glass_packet: Vec<u8>,
    prefix: Option<u8>,
}

impl Port {
    pub(super) fn new(unit: Rc<RefCell<OledUnit>>) -> Self {
        Self { unit, glass_packet: Vec::with_capacity(6), prefix: None }
    }
}

impl I2cDevice for Port {
    fn pins(&self) -> Option<(u8, u8)> { Some((2, 1)) }

    fn start(&mut self, _read: bool) -> bool {
        self.stop();
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        let mut unit = self.unit.borrow_mut();
        if unit.kind == Kind::Glass {
            if self.glass_packet.len() == 6 { return false; }
            self.glass_packet.push(byte);
        } else if let Some(prefix) = self.prefix {
            let data = prefix & 0x40 != 0;
            match &mut unit.panel {
                Panel::Sh(panel) => panel.write(data, byte),
                Panel::Ssd(panel) if data => panel.write_data(byte),
                Panel::Ssd(panel) => panel.command(byte),
                Panel::Glass(_) => unreachable!(),
            }
            if data { unit.data_bytes += 1; } else { unit.commands += 1; }
            if prefix & 0x80 != 0 { self.prefix = None; }
        } else {
            if byte & 0x3f != 0 { return false; }
            self.prefix = Some(byte);
        }
        true
    }

    fn stop(&mut self) {
        self.prefix = None;
        if self.glass_packet.is_empty() { return; }
        let mut unit = self.unit.borrow_mut();
        if let Panel::Glass(panel) = &mut unit.panel {
            let stored = panel.command(&self.glass_packet);
            unit.commands += 1;
            unit.data_bytes += stored as u64;
        }
        self.glass_packet.clear();
    }

    fn read(&mut self) -> u8 {
        let mut unit = self.unit.borrow_mut();
        unit.read_bytes += 1;
        match &unit.panel {
            Panel::Glass(panel) => panel.read(),
            // Panel_1bitOLED::init checks for the ACK on a one-byte read.
            _ => 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn send(port: &mut Port, bytes: &[u8]) {
        assert!(port.start(false));
        for &byte in bytes { assert!(port.write(byte)); }
        port.stop();
    }

    #[test]
    fn ssd_command_prefixes_and_ram_window() {
        let unit = Rc::new(RefCell::new(OledUnit::new(Kind::MiniOled)));
        let mut port = Port::new(unit.clone());
        assert!(port.start(true));
        assert_eq!(port.read(), 0);
        send(&mut port, &[0x80, 0xaf, 0x00, 0x20, 0, 0x21, 28, 29, 0x22, 1, 2]);
        send(&mut port, &[0x40, 1, 2, 4, 8]);
        let u = unit.borrow();
        let Panel::Ssd(panel) = &u.panel else { panic!("expected SSD"); };
        assert!(panel.pixel(28, 8) && panel.pixel(29, 9));
        assert!(panel.pixel(28, 18) && panel.pixel(29, 19));
        assert!(!panel.pixel(29, 8));
        assert_eq!(u.data_bytes, 4);
        assert_eq!(u.read_bytes, 1);
    }

    #[test]
    fn glass_shows_only_after_blit_and_show() {
        let unit = Rc::new(RefCell::new(OledUnit::new(Kind::Glass)));
        let mut port = Port::new(unit.clone());
        send(&mut port, &[0xfe]);
        assert!(port.start(true));
        assert_eq!(port.read(), 1);
        send(&mut port, &[0x90, 0, 0, 1]);
        send(&mut port, &[0x90, 1, 0, 2]);
        send(&mut port, &[0xb0, 22, 16, 2, 8, 1]);
        let lit = || {
            let u = unit.borrow();
            let Panel::Glass(panel) = &u.panel else { panic!("expected Glass"); };
            panel.pixel(22, 16) && panel.pixel(23, 17)
        };
        assert!(!lit());
        send(&mut port, &[0x10, 1]);
        assert!(lit());
    }
}
