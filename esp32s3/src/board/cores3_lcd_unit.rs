//! CoreS3 Port A LCD Unit, using the M5Stack LCD Unit drawing protocol.
use std::{cell::RefCell, rc::Rc};

use esp_periph::i2c::I2cDevice;
use esp_soc::json::Json;

pub(super) const ADDRESS: u8 = 0x3e;
const WIDTH: usize = 135;
const HEIGHT: usize = 240;
const ID: [u8; 4] = [0x77, 0x89, 0x00, 0x03];

pub(super) struct LcdUnit {
    pixels: Vec<u16>,
    rotation: u8,
    swap_bytes: bool,
    asleep: bool,
    inverted: bool,
    brightness: u8,
    color: u32,
    columns: (usize, usize),
    rows: (usize, usize),
    cursor: (usize, usize),
    commands: u64,
    writes: u64,
    reads: u64,
}

impl Default for LcdUnit {
    fn default() -> Self {
        Self {
            pixels: vec![0; WIDTH * HEIGHT],
            rotation: 0,
            swap_bytes: false,
            asleep: false,
            inverted: false,
            brightness: 255,
            color: 0xff000000,
            columns: (0, WIDTH - 1),
            rows: (0, HEIGHT - 1),
            cursor: (0, 0),
            commands: 0,
            writes: 0,
            reads: 0,
        }
    }
}

fn expand(value: u32, bits: u32) -> u32 {
    value * 255 / ((1 << bits) - 1)
}

fn unpack565(pixel: u16) -> u32 {
    let p = u32::from(pixel);
    expand(p >> 11, 5) << 16 | expand((p >> 5) & 63, 6) << 8 | expand(p & 31, 5)
}

fn pack565(rgb: u32) -> u16 {
    (((rgb >> 8) & 0xf800) | ((rgb >> 5) & 0x07e0) | ((rgb >> 3) & 0x001f)) as u16
}

fn blend(old: u32, new: u32, alpha: u32) -> u32 {
    if alpha == 255 { return new; }
    let channel = |shift: u32| {
        let old = (old >> shift) & 255;
        let new = (new >> shift) & 255;
        ((old * (255 - alpha) + new * alpha) / 255) << shift
    };
    channel(16) | channel(8) | channel(0)
}

impl LcdUnit {
    fn set_color(&mut self, bytes: &[u8]) {
        let mut data = [0; 4];
        let filled = &mut data[4 - bytes.len()..];
        filled.copy_from_slice(bytes);
        if self.swap_bytes { filled.reverse(); }
        let packed = u32::from_be_bytes(data);
        let rgb = match bytes.len() {
            1 => expand(packed >> 5, 3) << 16 | expand((packed >> 2) & 7, 3) << 8 | expand(packed & 3, 2),
            2 => unpack565(packed as u16),
            _ => packed,
        };
        self.color = if bytes.len() < 4 { 0xff000000 | rgb } else { rgb };
    }

    fn pixel(&mut self, x: usize, y: usize) {
        let (width, height) = if self.rotation & 1 == 0 { (WIDTH, HEIGHT) } else { (HEIGHT, WIDTH) };
        if x >= width || y >= height { return; }
        let y = if self.rotation & 4 != 0 { height - 1 - y } else { y };
        let index = match self.rotation & 3 {
            0 => y * WIDTH + x,
            1 => (HEIGHT - 1 - x) * WIDTH + y,
            2 => (HEIGHT - 1 - y) * WIDTH + WIDTH - 1 - x,
            _ => x * WIDTH + WIDTH - 1 - y,
        };
        self.pixels[index] = pack565(blend(unpack565(self.pixels[index]), self.color, self.color >> 24));
    }

    fn span(&mut self, count: usize) {
        for _ in 0..count {
            let (x, y) = self.cursor;
            self.pixel(x, y);
            self.cursor = if x < self.columns.1 {
                (x + 1, y)
            } else {
                (self.columns.0, if y < self.rows.1 { y + 1 } else { self.rows.0 })
            };
        }
    }

    fn reset_cursor(&mut self) {
        self.cursor = (self.columns.0, self.rows.0);
    }

    fn fill(&mut self) {
        self.reset_cursor();
        self.span((self.columns.1 - self.columns.0 + 1) * (self.rows.1 - self.rows.0 + 1));
    }

    fn dispatch(&mut self, command: u8, args: &[u8]) {
        self.commands += 1;
        match (command, args) {
            (0x20 | 0x21, []) => self.inverted = command == 0x21,
            (0x22, [value]) => self.brightness = *value,
            (0x2a | 0x2b, [a, b]) => {
                let range = (usize::from(*a.min(b)), usize::from(*a.max(b)));
                if command == 0x2a { self.columns = range; } else { self.rows = range; }
                self.reset_cursor();
            }
            (0x36, [rotation]) => self.rotation = rotation & 7,
            (0x39, [sleep]) => self.asleep = *sleep != 0,
            (0x3a, [swap]) => self.swap_bytes = *swap != 0,
            (0x50, []) => self.fill(),
            (0x51..=0x54, color) => self.set_color(color),
            (0x60..=0x64, [x, y, color @ ..]) => {
                if !color.is_empty() { self.set_color(color); }
                let (x, y) = (usize::from(*x), usize::from(*y));
                self.columns = (x, x);
                self.rows = (y, y);
                self.fill();
            }
            (0x68..=0x6c, [x0, y0, x1, y1, color @ ..]) => {
                if !color.is_empty() { self.set_color(color); }
                self.columns = (usize::from(*x0.min(x1)), usize::from(*x0.max(x1)));
                self.rows = (usize::from(*y0.min(y1)), usize::from(*y0.max(y1)));
                self.fill();
            }
            (0xff, [0x77, 0x89, 0xff]) => {
                let (commands, writes, reads) = (self.commands, self.writes, self.reads);
                *self = Self::default();
                (self.commands, self.writes, self.reads) = (commands, writes, reads);
            }
            _ => {}
        }
    }

    fn stream_pixel(&mut self, alpha_only: bool, color: &[u8], count: usize) {
        if alpha_only {
            self.color = (self.color & 0x00ffffff) | (u32::from(color[0]) << 24);
        } else {
            self.set_color(color);
        }
        self.span(count);
    }

    pub(super) fn state(&self) -> Json {
        let pixels: Vec<_> = self.pixels.iter().flat_map(|value| {
            let visible = if self.asleep || self.brightness == 0 { 0 } else if self.inverted { !value } else { *value };
            visible.to_le_bytes()
        }).collect();
        Json::object([
            ("width", Json::Int(WIDTH as i64)),
            ("height", Json::Int(HEIGHT as i64)),
            ("commands", Json::counter(self.commands)),
            ("data-bytes", Json::counter(self.writes)),
            ("read-bytes", Json::counter(self.reads)),
            ("frame-rgb565le", Json::Str(esp_soc::web::hex_encode(&pixels))),
        ])
    }
}

enum Parser {
    Command,
    Fixed { command: u8, expected: usize, args: Vec<u8> },
    Raw { command: u8, color: Vec<u8> },
    RleCount(u8),
    RleLiteral(u8),
    RleColors { command: u8, count: usize, literal: bool, color: Vec<u8> },
    Ignore,
}

pub(super) struct Port {
    unit: Rc<RefCell<LcdUnit>>,
    parser: Parser,
    response: u8,
    read_offset: usize,
}

impl Port {
    pub(super) fn new(unit: Rc<RefCell<LcdUnit>>) -> Self {
        Self { unit, parser: Parser::Command, response: 0, read_offset: 0 }
    }

    fn command(&mut self, command: u8) -> Parser {
        self.response = command;
        let expected = match command {
            0x00 | 0x04 | 0x09 | 0x20 | 0x21 | 0x50 => 0,
            0x22 | 0x36 | 0x38..=0x3a => 1,
            0x2a | 0x2b => 2,
            0xff => 3,
            0x51..=0x54 => usize::from(command & 7),
            0x60..=0x64 => 2 + usize::from(command & 7),
            0x68..=0x6c => 4 + usize::from(command & 7),
            0x41..=0x45 => {
                self.unit.borrow_mut().commands += 1;
                return Parser::Raw { command, color: Vec::with_capacity(4) };
            }
            0x49..=0x4d => {
                self.unit.borrow_mut().commands += 1;
                return Parser::RleCount(command);
            }
            _ => return Parser::Ignore,
        };
        if expected == 0 {
            self.unit.borrow_mut().dispatch(command, &[]);
            Parser::Command
        } else {
            Parser::Fixed { command, expected, args: Vec::with_capacity(expected) }
        }
    }
}

impl I2cDevice for Port {
    fn pins(&self) -> Option<(u8, u8)> { Some((2, 1)) }

    fn start(&mut self, read: bool) -> bool {
        self.stop();
        if read { self.read_offset = 0; }
        true
    }

    fn stop(&mut self) {
        self.parser = Parser::Command;
    }

    fn write(&mut self, value: u8) -> bool {
        self.unit.borrow_mut().writes += 1;
        self.parser = match std::mem::replace(&mut self.parser, Parser::Command) {
            Parser::Command => self.command(value),
            Parser::Fixed { command, expected, mut args } => {
                args.push(value);
                if args.len() == expected {
                    self.unit.borrow_mut().dispatch(command, &args);
                    Parser::Command
                } else {
                    Parser::Fixed { command, expected, args }
                }
            }
            Parser::Raw { command, mut color } => {
                color.push(value);
                if color.len() == usize::from((command - 1) & 3) + 1 {
                    self.unit.borrow_mut().stream_pixel(command == 0x45, &color, 1);
                    color.clear();
                }
                Parser::Raw { command, color }
            }
            Parser::RleCount(command) if value == 0 => Parser::RleLiteral(command),
            Parser::RleLiteral(command) if value == 0 => Parser::RleCount(command),
            run @ (Parser::RleCount(command) | Parser::RleLiteral(command)) => {
                let literal = matches!(run, Parser::RleLiteral(_));
                Parser::RleColors { command, count: usize::from(value), literal, color: Vec::with_capacity(4) }
            }
            Parser::RleColors { command, mut count, literal, mut color } => {
                color.push(value);
                if color.len() == usize::from((command - 1) & 3) + 1 {
                    self.unit.borrow_mut().stream_pixel(command == 0x4d, &color, if literal { 1 } else { count });
                    count = if literal { count - 1 } else { 0 };
                    color.clear();
                }
                if count == 0 { Parser::RleCount(command) } else { Parser::RleColors { command, count, literal, color } }
            }
            Parser::Ignore => Parser::Ignore,
        };
        true
    }

    fn read(&mut self) -> u8 {
        self.unit.borrow_mut().reads += 1;
        let index = self.read_offset;
        self.read_offset += 1;
        if self.response == 0x04 { ID[index % ID.len()] } else { 0xff }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn send(port: &mut Port, bytes: &[u8]) {
        assert!(port.start(false));
        for byte in bytes {
            assert!(port.write(*byte));
        }
        port.stop();
    }

    #[test]
    fn repeated_start_reads_unit_identifier() {
        let unit = Rc::new(RefCell::new(LcdUnit::default()));
        let mut port = Port::new(unit);
        assert_eq!(port.pins(), Some((2, 1)));
        assert!(port.start(false));
        assert!(port.write(0x04));
        assert!(port.start(true));
        assert_eq!([port.read(), port.read(), port.read(), port.read()], ID);
    }

    #[test]
    fn window_stream_decodes_repeated_and_literal_rgb565_pixels() {
        let unit = Rc::new(RefCell::new(LcdUnit::default()));
        let mut port = Port::new(unit.clone());
        send(&mut port, &[0x2a, 0, 3, 0x2b, 0, 0]);
        send(&mut port, &[0x4a, 2, 0xf8, 0x00, 0, 2, 0x07, 0xe0, 0, 0x1f]);
        assert_eq!(&unit.borrow().pixels[..5], &[0xf800, 0xf800, 0x07e0, 0x001f, 0]);
        send(&mut port, &[0x62, 4, 0, 0xff, 0xff]);
        assert_eq!(unit.borrow().pixels[4], 0xffff);
    }

    #[test]
    fn incomplete_stream_does_not_consume_the_next_transaction() {
        let unit = Rc::new(RefCell::new(LcdUnit::default()));
        let mut port = Port::new(unit.clone());
        send(&mut port, &[0x42, 0x12]);
        send(&mut port, &[0x62, 1, 0, 0xf8, 0x00]);
        assert_eq!(&unit.borrow().pixels[..2], &[0, 0xf800]);
    }
}
