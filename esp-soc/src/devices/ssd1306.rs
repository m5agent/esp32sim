//! SSD1306 GDDRAM and SPI command/data interface.
//! Addressing and scan commands follow the SSD1306 Rev 1.1 datasheet.

pub struct Ssd1306 {
    ram: [u8; 1024],
    column: u8,
    page: u8,
    columns: [u8; 2],
    pages: [u8; 2],
    addressing: u8,
    command: u8,
    args: [u8; 2],
    received: usize,
    remaining: usize,
    enabled: bool,
    inverted: bool,
    entire_on: bool,
    segment_reverse: bool,
    com_reverse: bool,
    start_line: u8,
    display_offset: u8,
    mux: u8,
    version: u64,
}

impl Default for Ssd1306 {
    fn default() -> Self {
        Self {
            ram: [0; 1024], column: 0, page: 0, columns: [0, 127], pages: [0, 7],
            addressing: 2, command: 0, args: [0; 2], received: 0, remaining: 0,
            enabled: false, inverted: false, entire_on: false, segment_reverse: false,
            com_reverse: false, start_line: 0, display_offset: 0, mux: 63, version: 0,
        }
    }
}

impl Ssd1306 {
    pub fn reset(&mut self) {
        let version = self.version.wrapping_add(1);
        *self = Self { version, ..Self::default() };
    }

    pub fn version(&self) -> u64 { self.version }

    pub fn write(&mut self, data: bool, bytes: &[u8]) {
        for &byte in bytes {
            if data { self.write_data(byte); } else { self.write_command(byte); }
        }
    }

    fn write_command(&mut self, byte: u8) {
        if self.remaining != 0 {
            if self.received < self.args.len() { self.args[self.received] = byte; }
            self.received += 1;
            self.remaining -= 1;
            if self.remaining == 0 {
                let [start, end] = self.args;
                match self.command {
                    0x20 => self.addressing = start & 3,
                    0x21 => {
                        self.column = start & 127;
                        self.columns = [self.column, (end & 127).max(self.column)];
                    }
                    0x22 => {
                        self.page = start & 7;
                        self.pages = [self.page, (end & 7).max(self.page)];
                    }
                    0xa8 => { self.mux = start & 63; self.version += 1; }
                    0xd3 => { self.display_offset = start & 63; self.version += 1; }
                    _ => {}
                }
            }
            return;
        }
        self.command = byte;
        self.received = 0;
        self.remaining = match byte {
            0x21 | 0x22 => 2,
            0x20 | 0x81 | 0x8d | 0xa8 | 0xd3 | 0xd5 | 0xd9 | 0xda | 0xdb => 1,
            0x26 | 0x27 => 6,
            0x29 | 0x2a => 5,
            0xa3 => 2,
            _ => 0,
        };
        match byte {
            0x00..=0x0f => self.column = (self.column & 0x70) | byte,
            0x10..=0x17 => self.column = (self.column & 15) | ((byte & 7) << 4),
            0x40..=0x7f => { self.start_line = byte & 63; self.version += 1; }
            0xb0..=0xb7 => self.page = byte & 7,
            0xa0..=0xa1 => { self.segment_reverse = byte == 0xa1; self.version += 1; }
            0xa4..=0xa5 => { self.entire_on = byte == 0xa5; self.version += 1; }
            0xa6..=0xa7 => { self.inverted = byte == 0xa7; self.version += 1; }
            0xae..=0xaf => { self.enabled = byte == 0xaf; self.version += 1; }
            0xc0 | 0xc8 => { self.com_reverse = byte == 0xc8; self.version += 1; }
            _ => {}
        }
    }

    fn write_data(&mut self, byte: u8) {
        let cell = &mut self.ram[usize::from(self.page) * 128 + usize::from(self.column)];
        if *cell != byte {
            *cell = byte;
            self.version += 1;
        }
        let step = |value: &mut u8, [start, end]: [u8; 2]| {
            let wrap = *value >= end;
            *value = if wrap { start } else { *value + 1 };
            wrap
        };
        match self.addressing {
            0 => { if step(&mut self.column, self.columns) { step(&mut self.page, self.pages); } }
            1 => { if step(&mut self.page, self.pages) { step(&mut self.column, self.columns); } }
            _ => self.column = (self.column + 1) & 127,
        }
    }

    pub fn frame(&self, width: u8, height: u8, offset_x: u8) -> Vec<u16> {
        let mut pixels = vec![0; usize::from(width) * usize::from(height)];
        if !self.enabled { return pixels; }
        for y in 0..height.min(self.mux + 1) {
            let scan = if self.com_reverse { self.mux - y } else { y };
            let row = scan.wrapping_add(self.start_line).wrapping_sub(self.display_offset) & 63;
            for x in 0..width {
                let segment = (offset_x.wrapping_add(x)) & 127;
                let col = if self.segment_reverse { 127 - segment } else { segment };
                let cell = self.ram[usize::from(row / 8) * 128 + usize::from(col)];
                let lit = self.entire_on || (cell & (1 << (row & 7)) != 0) != self.inverted;
                pixels[usize::from(y) * usize::from(width) + usize::from(x)] = if lit { 0xffff } else { 0 };
            }
        }
        pixels
    }
}

#[cfg(test)]
mod tests {
    use super::Ssd1306;

    #[test]
    fn horizontal_window_writes_cross_pages_and_clip_to_the_visible_glass() {
        let mut panel = Ssd1306::default();
        panel.write(false, &[0x20, 0, 0x21, 32, 33, 0x22, 0, 1, 0xa8, 47, 0xaf]);
        panel.write(true, &[1, 2, 4, 8]);
        let pixels = panel.frame(64, 48, 32);
        assert_eq!(pixels.iter().filter(|&&pixel| pixel != 0).count(), 4);
        for index in [0, 65, 640, 705] { assert_eq!(pixels[index], 0xffff); }
        panel.write(false, &[0xae]);
        assert!(panel.frame(64, 48, 32).iter().all(|&pixel| pixel == 0));
    }
}
