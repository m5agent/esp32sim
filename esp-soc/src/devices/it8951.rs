//! IT8951 host SPI words and four-bit image/display buffers for M5Paper.
//!
//! Command and packed pixel framing follow M5EPD and M5GFX. The display holds
//! its last visible pixels until a display-area command commits new data.

use std::collections::BTreeMap;


pub const WIDTH: usize = 960;
pub const HEIGHT: usize = 540;
const IMAGE_ADDRESS: u32 = 0x0012_36e0;

#[derive(Default)]
enum Transfer {
    #[default]
    Prefix,
    Command,
    Arguments,
    Read,
}

struct Load {
    rect: [usize; 4],
    rotation: u16,
    big_endian: bool,
    pixels: usize,
}

pub struct It8951 {
    image: Vec<u8>,
    visible: Vec<u16>,
    transfer: Transfer,
    command: u16,
    registers: BTreeMap<u16, u16>,
    args: Vec<u16>,
    reply: Vec<u16>,
    read_cursor: usize,
    load: Option<Load>,
    pub frames: u64,
    pub commands: u64,
    pub pixels: u64,
}

impl Default for It8951 {
    fn default() -> Self {
        Self {
            image: vec![15; WIDTH * HEIGHT],
            visible: vec![0xffff; WIDTH * HEIGHT],
            transfer: Transfer::Prefix,
            command: 0,
            registers: BTreeMap::new(),
            args: Vec::new(),
            reply: Vec::new(),
            read_cursor: 0,
            load: None,
            frames: 0,
            commands: 0,
            pixels: 0,
        }
    }
}

impl It8951 {
    pub fn cs_high(&mut self) {
        self.transfer = Transfer::Prefix;
    }

    pub fn reset(&mut self) {
        self.cs_high();
        self.command = 0;
        self.registers.clear();
        self.args.clear();
        self.reply.clear();
        self.read_cursor = 0;
        self.load = None;
    }

    pub fn visible(&self) -> &[u16] { &self.visible }

    pub fn read_bit(&self, bit: usize) -> bool {
        if !matches!(self.transfer, Transfer::Read) {
            return false;
        }
        let offset = self.read_cursor * 16 + bit;
        let word = self.reply.get(offset / 16).copied().unwrap_or(0);
        word & (0x8000 >> (offset % 16)) != 0
    }

    pub fn exchange(&mut self, word: u16) -> u16 {
        match self.transfer {
            Transfer::Prefix => {
                self.transfer = match word {
                    0x6000 => Transfer::Command,
                    0x0000 => Transfer::Arguments,
                    0x1000 => {
                        self.prepare_reply();
                        Transfer::Read
                    }
                    _ => Transfer::Prefix,
                };
            }
            Transfer::Command => {
                self.command = word;
                self.args.clear();
                self.commands += 1;
                if word == 0x0022 {
                    self.load = None;
                }
            }
            Transfer::Arguments => self.argument(word),
            Transfer::Read => {
                let response = self.reply.get(self.read_cursor).copied().unwrap_or(0);
                self.read_cursor += 1;
                return response;
            }
        }
        0
    }

    fn prepare_reply(&mut self) {
        self.read_cursor = 0;
        self.reply.clear();
        self.reply.push(0); // one dummy word
        match self.command {
            0x0302 => {
                self.reply.extend([
                    WIDTH as u16, HEIGHT as u16, IMAGE_ADDRESS as u16, (IMAGE_ADDRESS >> 16) as u16,
                ]);
                self.reply.resize(21, 0);
            }
            0x0010 => {
                let register = self.args.first().copied().unwrap_or(0);
                self.reply.push(self.registers.get(&register).copied().unwrap_or(0));
            }
            _ => {}
        }
    }

    fn argument(&mut self, word: u16) {
        if matches!(self.command, 0x0020 | 0x0021) && self.load.is_some() {
            self.load_pixels(word);
            return;
        }
        self.args.push(word);
        match (self.command, self.args.as_slice()) {
            (0x0011, [register, value]) => {
                self.registers.insert(*register, *value);
            }
            (0x0020, [format]) => {
                let (w, h) = if format & 1 == 0 { (WIDTH, HEIGHT) } else { (HEIGHT, WIDTH) };
                self.start_load(*format, [0, 0, w, h]);
            }
            (0x0021, [format, x, y, w, h]) => {
                self.start_load(*format, [*x as usize, *y as usize, *w as usize, *h as usize]);
            }
            (0x0034, [x, y, w, h, _]) | (0x0037, [x, y, w, h, _, _, _]) => {
                self.refresh([*x as usize, *y as usize, *w as usize, *h as usize]);
            }
            _ if self.args.len() >= 8 => self.args.clear(),
            _ => {}
        }
    }

    fn start_load(&mut self, format: u16, rect: [usize; 4]) {
        if (format >> 4) & 3 == 2 && rect[2] != 0 && rect[3] != 0 {
            self.load = Some(Load {
                rect, rotation: format & 3, big_endian: format & 0x100 != 0, pixels: 0,
            });
        }
    }

    fn load_pixels(&mut self, word: u16) {
        let Some(load) = self.load.as_mut() else { return };
        let [x, y, w, h] = load.rect;
        let aligned_x = x & !3;
        let stride = ((x & 3) + w).next_multiple_of(4);
        for index in 0..4 {
            let column = aligned_x + load.pixels % stride;
            let row = y + load.pixels / stride;
            load.pixels += 1;
            if row >= y + h || column < x || column >= x + w { continue; }
            let physical = match load.rotation {
                0 if column < WIDTH && row < HEIGHT => Some((column, row)),
                1 if column < HEIGHT && row < WIDTH => Some((row, HEIGHT - 1 - column)),
                2 if column < WIDTH && row < HEIGHT => Some((WIDTH - 1 - column, HEIGHT - 1 - row)),
                3 if column < HEIGHT && row < WIDTH => Some((WIDTH - 1 - row, column)),
                _ => None,
            };
            if let Some((px, py)) = physical {
                let shift = if load.big_endian { 12 - 4 * index } else { 4 * index };
                self.image[py * WIDTH + px] = ((word >> shift) & 15) as u8;
                self.pixels += 1;
            }
        }
    }

    fn refresh(&mut self, [x, y, w, h]: [usize; 4]) {
        for row in y..(y + h).min(HEIGHT) {
            for col in x..(x + w).min(WIDTH) {
                let index = row * WIDTH + col;
                let level = u16::from(self.image[index]) * 17;
                self.visible[index] = (level >> 3) << 11 | (level >> 2) << 5 | (level >> 3);
            }
        }
        self.frames += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn transaction(dev: &mut It8951, words: &[u16]) -> Vec<u16> {
        dev.cs_high();
        words.iter().map(|word| dev.exchange(*word)).collect()
    }

    #[test]
    fn spi_panel_dimensions_and_packed_pixels_are_committed_on_refresh() {
        let mut panel = It8951::default();
        transaction(&mut panel, &[0x6000, 0x0302]);
        assert_eq!(transaction(&mut panel, &[0x1000, 0, 0, 0]), [0, 0, 960, 540]);
        transaction(&mut panel, &[0x6000, 0x0021]);
        transaction(&mut panel, &[0, 0x120, 4, 3, 4, 1]);
        transaction(&mut panel, &[0, 0x0a4f]);
        transaction(&mut panel, &[0x6000, 0x0022]);
        assert_eq!(panel.visible()[3 * WIDTH + 4], 0xffff);
        transaction(&mut panel, &[0x6000, 0x0037]);
        transaction(&mut panel, &[0, 4, 3, 4, 1, 2, 0x36e0, 0x12]);
        let pixels = &panel.visible()[3 * WIDTH + 4..][..4];
        assert_eq!(pixels[0], 0);
        assert_eq!(pixels[3], 0xffff);
        assert_eq!((panel.frames, panel.pixels), (1, 4));
    }
}
