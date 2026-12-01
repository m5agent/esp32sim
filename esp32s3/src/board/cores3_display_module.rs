//! Digital M-Bus FPGA display and transmitter register models for CoreS3.
//! The command layout follows the pinned M5GFX Panel_M5HDMI protocol.
use std::{cell::RefCell, collections::VecDeque, rc::Rc};

use esp_periph::i2c::I2cDevice;
use esp_soc::{board::SpiPins, json::Json};

pub(super) const ADDRESS: u8 = 0x39;
pub(super) const CS: u8 = 7;
const CLK: u8 = 36;
const MOSI: u8 = 37;
const MISO: u8 = 35;
const MAX_PIXELS: usize = 1280 * 720;
const MAX_RLE_RUNS: usize = 8192;

struct Transmitter {
    address_latched: bool,
    index: u8,
    page: u8,
    registers: [[u8; 256]; 8],
    pll_phase: usize,
    pll_locked: bool,
    reads: u64,
    writes: u64,
}

impl Default for Transmitter {
    fn default() -> Self {
        let mut registers = [[0; 256]; 8];
        registers[0][..3].copy_from_slice(&[0x17, 0x02, 0xe2]);
        Self {
            address_latched: false, index: 0, page: 0, registers,
            pll_phase: 0, pll_locked: false, reads: 0, writes: 0,
        }
    }
}

impl I2cDevice for Transmitter {
    fn pins(&self) -> Option<(u8, u8)> { Some((12, 11)) }

    fn start(&mut self, read: bool) -> bool {
        self.address_latched = read;
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        if !self.address_latched {
            self.index = byte;
            self.address_latched = true;
            return true;
        }
        self.writes += 1;
        let reg = self.index;
        self.index = self.index.wrapping_add(1);
        if reg == 0xff {
            self.page = byte.wrapping_sub(0x80) & 7;
        } else {
            self.registers[usize::from(self.page)][usize::from(reg)] = byte;
            const PLL_SEQUENCE: [(u8, u8); 6] = [
                (0x16, 0xf1), (0x18, 0xdc), (0x18, 0xfc),
                (0x16, 0xf3), (0x16, 0xe3), (0x16, 0xf3),
            ];
            if self.page == 0 && PLL_SEQUENCE[self.pll_phase] == (reg, byte) {
                self.pll_phase += 1;
                if self.pll_phase == PLL_SEQUENCE.len() {
                    self.pll_locked = true;
                    self.pll_phase = 0;
                }
            }
        }
        true
    }

    fn read(&mut self) -> u8 {
        let reg = self.index;
        self.index = self.index.wrapping_add(1);
        self.reads += 1;
        match (self.page, reg) {
            (2, 0x15 | 0xeb) if self.pll_locked => 0x80,
            _ => self.registers[usize::from(self.page)][usize::from(reg)],
        }
    }
}


pub(super) struct Port(Rc<RefCell<Transmitter>>);

impl I2cDevice for Port {
    fn pins(&self) -> Option<(u8,u8)> { self.0.borrow().pins() }
    fn start(&mut self, read: bool) -> bool { self.0.borrow_mut().start(read) }
    fn write(&mut self, byte: u8) -> bool { self.0.borrow_mut().write(byte) }
    fn read(&mut self) -> u8 { self.0.borrow_mut().read() }
}

#[derive(Default)]
pub(super) struct DisplayModule {
    transmitter: Rc<RefCell<Transmitter>>,
    selected: bool,
    bytes: Vec<u8>,
    replies: VecDeque<u8>,
    pixel_bytes: usize,
    raw: [u8; 3],
    raw_used: usize,
    x_range: (usize, usize),
    y_range: (usize, usize),
    cursor: (usize, usize),
    width: usize,
    height: usize,
    frame: Vec<u32>,
    color: u32,
    id_reads: u64,
    timing_commands: u64,
    draw_commands: u64,
}

impl DisplayModule {
    pub(super) fn port(&self) -> Port { Port(self.transmitter.clone()) }

    pub(super) fn gpio(&mut self, level: Option<bool>) {
        let selected = level == Some(false);
        if self.selected && !selected {
            self.bytes.clear();
            self.replies.clear();
            self.pixel_bytes = 0;
            self.raw_used = 0;
        }
        self.selected = selected;
    }

    pub(super) fn spi(&mut self, pins: SpiPins, tx: &[u8], rx_len: usize) -> Option<Vec<u8>> {
        if (pins.cs & (1 << CS) == 0 && !self.selected) || pins.sclk & (1 << CLK) == 0 {
            return None;
        }
        if pins.mosi & (1 << MOSI) != 0 {
            for &byte in tx {
                self.byte(byte);
            }
        }
        let reply = (0..rx_len).map(|_| {
            if pins.miso == Some(MISO) { self.replies.pop_front().unwrap_or(0xff) } else { 0xff }
        }).collect();
        Some(reply)
    }

    fn byte(&mut self, byte: u8) {
        if self.pixel_bytes != 0 {
            self.raw[self.raw_used] = byte;
            self.raw_used += 1;
            if self.raw_used == self.pixel_bytes {
                let color = rgb(&self.raw[..self.raw_used]);
                self.pixel(self.cursor.0, self.cursor.1, color);
                self.raw_used = 0;
                self.cursor.0 += 1;
                if self.cursor.0 > self.x_range.1 {
                    self.cursor.0 = self.x_range.0;
                    self.cursor.1 += 1;
                    if self.cursor.1 > self.y_range.1 {
                        self.cursor.1 = self.y_range.0;
                    }
                }
            }
            return;
        }

        if self.bytes.is_empty() && matches!(byte, 0x41..=0x43) {
            self.pixel_bytes = usize::from(byte & 0x07);
            self.cursor = (self.x_range.0, self.y_range.0);
            self.draw_commands += 1;
            return;
        }
        self.bytes.push(byte);
        let command = self.bytes[0];
        let length = match command {
            0x18 | 0xb2 => 8,
            0x19 => 6,
            0x23 => 13,
            0x2a | 0x2b => 5,
            0x60..=0x63 => 5 + usize::from(command & 7),
            0x68..=0x6b => 9 + usize::from(command & 7),
            0xb0 | 0xb1 => 10,
            _ => 1,
        };
        if self.bytes.len() != length { return; }
        let mut bytes = std::mem::take(&mut self.bytes);
        self.execute(&bytes);
        bytes.clear();
        self.bytes = bytes;
    }

    fn execute(&mut self, bytes: &[u8]) {
        let command = bytes[0];
        let word = |at| usize::from(u16::from_be_bytes([bytes[at], bytes[at + 1]]));
        let checksum = || bytes.iter().copied().fold(0, u8::wrapping_add) == 0xff;
        match command {
            0x04 => {
                self.id_reads += 1;
                // Latch, turnaround byte, and four-byte FPGA identity.
                self.replies = VecDeque::from([0x00, 0xff, b'H', b'D', 1, 0]);
            }
            0x18 if checksum() => {
                let (width, height) = (word(3), word(5));
                if width != 0 && height != 0 && width * height <= MAX_PIXELS {
                    self.width = width;
                    self.height = height;
                    self.frame.resize(width * height, 0);
                }
            }
            0x19 | 0xb0..=0xb2 if checksum() => self.timing_commands += 1,
            0x2a => self.x_range = (word(1), word(3)),
            0x2b => self.y_range = (word(1), word(3)),
            0x60..=0x63 => {
                if bytes.len() > 5 { self.color = rgb(&bytes[5..]); }
                self.pixel(word(1), word(3), self.color);
                self.draw_commands += 1;
            }
            0x68..=0x6b => {
                if bytes.len() > 9 { self.color = rgb(&bytes[9..]); }
                let (x1, y1, x2, y2) = (word(1), word(3), word(5) + 1, word(7) + 1);
                let end = x2.min(self.width);
                if x1 < end {
                    for y in y1..y2.min(self.height) {
                        self.frame[y * self.width + x1..y * self.width + end].fill(self.color);
                    }
                }
                self.draw_commands += 1;
            }
            _ => {}
        }
    }

    fn pixel(&mut self, x: usize, y: usize, color: u32) {
        if x < self.width && y < self.height {
            self.frame[y * self.width + x] = color;
        }
    }

    pub(super) fn counters(&self) -> Json {
        let i2c = self.transmitter.borrow();
        Json::object([
            ("width", Json::Int(self.width as i64)),
            ("height", Json::Int(self.height as i64)),
            ("id-reads", Json::counter(self.id_reads)),
            ("i2c-read-bytes", Json::counter(i2c.reads)),
            ("i2c-write-bytes", Json::counter(i2c.writes)),
            ("timing-commands", Json::counter(self.timing_commands)),
            ("draw-commands", Json::counter(self.draw_commands)),
        ])
    }

    /// Snapshot read on demand. Bound the compressed response even for noisy input.
    pub(super) fn frame(&self) -> Json {
        if self.frame.is_empty() { return Json::Null; }
        let mut runs = Vec::new();
        for chunk in self.frame.chunk_by(|a, b| a == b) {
            if runs.len() >= MAX_RLE_RUNS {
                return Json::Null;
            }
            runs.push(Json::Arr(vec![Json::Int(chunk.len() as i64), Json::Int(chunk[0].into())]));
        }
        Json::object([
            ("width", Json::Int(self.width as i64)),
            ("height", Json::Int(self.height as i64)),
            ("rgb-runs", Json::Arr(runs)),
        ])
    }
}

fn rgb(bytes: &[u8]) -> u32 {
    let (r, g, b) = match bytes {
        [pixel] => (
            (u32::from(pixel >> 5) * 255) / 7,
            (u32::from((pixel >> 2) & 7) * 255) / 7,
            (u32::from(pixel & 3) * 255) / 3,
        ),
        [high, low] => {
            let pixel = u32::from(u16::from_be_bytes([*high, *low]));
            ((pixel >> 11) * 255 / 31, ((pixel >> 5) & 63) * 255 / 63, (pixel & 31) * 255 / 31)
        }
        [r, g, b] => (u32::from(*r), u32::from(*g), u32::from(*b)),
        _ => return 0,
    };
    (r << 16) | (g << 8) | b
}
