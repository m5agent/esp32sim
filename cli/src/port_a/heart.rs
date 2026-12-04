//! MAX30100 synthetic optical samples on the I2C FIFO.
use esp_periph::i2c::I2cDevice;
use std::collections::VecDeque;

pub(super) struct Heart {
    regs: [u8; 256],
    pointer: u8,
    select: bool,
    sample: [u16; 2],
    fifo: VecDeque<[u8; 4]>,
    index: usize,
    now: u64,
    last_sample: u64,
    temp_due: Option<u64>,
    reset_due: Option<u64>,
}

impl Heart {
    pub(super) fn parse(mut fields: std::str::Split<'_, char>) -> Option<Self> {
        let sample = [fields.next()?.parse().ok()?, fields.next()?.parse().ok()?];
        if fields.next().is_some() {
            return None;
        }
        let mut regs = [0; 256];
        regs[0] = 1;
        regs[0xff] = 0x11;
        Some(Self {
            regs,
            pointer: 0,
            select: true,
            sample,
            fifo: VecDeque::with_capacity(16),
            index: 0,
            now: 0,
            last_sample: 0,
            temp_due: None,
            reset_due: None,
        })
    }

    fn queue_samples(&mut self, count: u64) {
        let bits = 13 + (self.regs[7] & 3);
        let maximum = ((1u32 << bits) - 1) as u16;
        let [ir0, ir1] = self.sample[0].min(maximum).to_be_bytes();
        let red = if self.regs[6] & 7 == 3 {
            self.sample[1].min(maximum)
        } else {
            0
        };
        let [red0, red1] = red.to_be_bytes();
        let room = (16 - self.fifo.len()) as u64;
        let accepted = room.min(count);
        for _ in 0..accepted {
            self.fifo.push_back([ir0, ir1, red0, red1]);
            self.regs[2] = (self.regs[2] + 1) & 15;
        }
        if count > accepted {
            self.regs[3] = (u64::from(self.regs[3]) + count - accepted).min(15) as u8;
        }
        if accepted != 0 {
            self.regs[0] |= if self.regs[6] & 7 == 3 { 0x10 } else { 0x20 };
        }
        if self.fifo.len() >= 15 {
            self.regs[0] |= 0x80;
        }
    }
}

impl I2cDevice for Heart {
    fn synchronize_time(&mut self, nanos: u64) {
        self.now = self.now.max(nanos);
        if self.reset_due.is_some_and(|due| self.now >= due) {
            self.regs[6] &= !0x40;
            self.reset_due = None;
        }
        if self.temp_due.is_some_and(|due| self.now >= due) {
            self.regs[6] &= !8;
            self.regs[0] |= 0x40;
            self.regs[0x16] = 25;
            self.temp_due = None;
        }
        if self.regs[6] & 0xc0 == 0 && matches!(self.regs[6] & 7, 2 | 3) {
            let rate =
                [50, 100, 167, 200, 400, 600, 800, 1000][usize::from((self.regs[7] >> 2) & 7)];
            let period = 1_000_000_000 / rate;
            let count = (self.now - self.last_sample) / period;
            self.last_sample += count * period;
            if count != 0 {
                self.queue_samples(count);
            }
        }
    }

    fn start(&mut self, read: bool) -> bool {
        if !read {
            self.select = true;
        }
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        if self.select {
            self.pointer = byte;
            self.select = false;
            return true;
        }
        let index = usize::from(self.pointer);
        match self.pointer {
            1 | 9 => self.regs[index] = byte,
            2 | 4 => {
                self.regs[index] = byte & 15;
                self.fifo.clear();
                self.index = 0;
            }
            3 => self.regs[3] = byte & 15,
            6 if byte & 0x40 != 0 => {
                self.regs.fill(0);
                self.regs[0xff] = 0x11;
                self.regs[6] = 0x40;
                self.fifo.clear();
                self.index = 0;
                self.temp_due = None;
                self.reset_due = Some(self.now.saturating_add(1_000_000));
            }
            6 => {
                self.regs[6] = byte & 0x8f;
                self.last_sample = self.now;
                if byte & 8 != 0 {
                    self.temp_due = Some(self.now.saturating_add(16_000_000));
                }
            }
            7 => {
                self.regs[7] = byte;
                self.last_sample = self.now;
            }
            _ => return false,
        }
        self.pointer = self.pointer.wrapping_add(1);
        true
    }

    fn read(&mut self) -> u8 {
        if self.pointer == 5 {
            let Some(sample) = self.fifo.front() else {
                return 0;
            };
            let value = sample[self.index];
            self.index += 1;
            if self.index == 4 {
                self.index = 0;
                self.fifo.pop_front();
                self.regs[4] = (self.regs[4] + 1) & 15;
                self.regs[3] = 0;
            }
            return value;
        }
        let register = self.pointer;
        self.pointer = self.pointer.wrapping_add(1);
        if register == 0 {
            return std::mem::take(&mut self.regs[0]);
        }
        self.regs[usize::from(register)]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn heart_publishes_big_endian_ir_before_red_only_after_sampling() {
        let mut heart = Heart::parse("4660,22136".split(',')).unwrap();
        heart.start(false);
        heart.write(6);
        assert!(heart.write(3));
        assert!(heart.write(3)); // 16-bit pulse width, 50 Hz.
        heart.synchronize_time(20_000_000);
        heart.start(false);
        heart.write(5);
        heart.start(true);
        assert_eq!(
            std::array::from_fn(|_| heart.read()),
            [0x12, 0x34, 0x56, 0x78]
        );
        assert_eq!(heart.read(), 0);
    }
}
