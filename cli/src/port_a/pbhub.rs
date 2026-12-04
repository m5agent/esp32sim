//! PbHub channel commands carry independent payloads, even at adjacent offsets.

const BASES: [u8; 6] = [0x40, 0x50, 0x60, 0x70, 0x80, 0xa0];
const LEDS: usize = 75;

#[derive(Default)]
struct Channel {
    digital: [u8; 2],
    analog: u16,
    output: [u8; 2],
    pwm: [u8; 2],
    servo_angle: [u8; 2],
    servo_pulse: [u16; 2],
    rgb_count: u16,
    rgb: Vec<[u8; 3]>,
    brightness: u8,
}

pub(super) struct PbHub {
    channels: [Channel; 6],
    revision: u8,
    command: u8,
    buffer: [u8; 7],
    offset: usize,
}

impl PbHub {
    pub(super) fn parse(revision: u8, mut fields: std::str::Split<'_, char>) -> Option<Self> {
        let mut channels: [Channel; 6] = std::array::from_fn(|_| Channel::default());
        for channel in &mut channels {
            let input = u8::from(fields.next()?.parse::<bool>().ok()?);
            channel.digital = [input; 2];
        }
        for channel in &mut channels {
            channel.analog = fields.next()?.parse::<u16>().ok().filter(|value| *value <= 4095)?;
        }
        if fields.next().is_some() {
            return None;
        }
        Some(Self { channels, revision, command: 0, buffer: [0; 7], offset: 0 })
    }

    pub(super) fn select(&mut self, command: u8) {
        self.command = command;
        self.offset = 0;
    }

    fn channel(&self) -> Option<(usize, u8)> {
        BASES.iter().enumerate().find_map(|(index, base)| {
            self.command.checked_sub(*base).filter(|offset| *offset <= 0x0f).map(|offset| (index, offset))
        })
    }

    pub(super) fn requested_address(&self, byte: u8) -> Option<u8> {
        (self.revision == 2 && self.command == 0xff && self.offset == 0
            && (0x08..=0x77).contains(&byte)).then_some(byte)
    }

    pub(super) fn read(&mut self, regs: &[u8; 256], _register: u8) -> u8 {
        let offset = self.offset;
        self.offset += 1;
        if let Some((index, command)) = self.channel() {
            let channel = &self.channels[index];
            return match command {
                0..=1 if offset == 0 => channel.output[usize::from(command)],
                2..=3 if offset == 0 => channel.pwm[usize::from(command - 2)],
                4..=5 if offset == 0 => channel.digital[usize::from(command - 4)],
                6 => channel.analog.to_le_bytes().get(offset).copied().unwrap_or(0xff),
                8 => channel.rgb_count.to_le_bytes().get(offset).copied().unwrap_or(0xff),
                0x0b if offset == 0 => channel.brightness,
                _ => 0xff,
            };
        }
        if offset == 0 && matches!(self.command, 0xfa | 0xfe | 0xff) {
            return regs[usize::from(self.command)];
        }
        0xff
    }

    pub(super) fn write(&mut self, regs: &mut [u8; 256], _register: u8, byte: u8) -> bool {
        let offset = self.offset;
        if let Some(address) = self.requested_address(byte) {
            regs[0xff] = address;
            self.offset += 1;
            return true;
        }
        if self.command == 0xfa && offset == 0 && byte <= 1 {
            regs[0xfa] = byte;
            self.offset += 1;
            return true;
        }
        let Some((index, command)) = self.channel() else { return false; };
        let width = match command {
            0..=3 | 0x0b => 1,
            8 => 2,
            9 => 5,
            0x0a => 7,
            0x0c..=0x0d if self.revision == 2 => 1,
            0x0e..=0x0f if self.revision == 2 => 2,
            _ => return false,
        };
        if offset >= width {
            return false;
        }
        self.buffer[offset] = byte;
        self.offset += 1;
        if self.offset != width {
            return true;
        }

        let word = |start| u16::from_le_bytes([self.buffer[start], self.buffer[start + 1]]);
        let channel = &mut self.channels[index];
        match command {
            0..=1 => channel.output[usize::from(command)] = u8::from(byte != 0),
            2..=3 => channel.pwm[usize::from(command - 2)] = byte,
            8 => {
                let count = word(0);
                if usize::from(count) > LEDS {
                    return false;
                }
                channel.rgb_count = count;
                channel.rgb.resize(usize::from(count), [0; 3]);
            }
            9 | 0x0a => {
                let start = usize::from(word(0));
                let (count, color) = if command == 9 {
                    (1, self.buffer[2..5].try_into().unwrap())
                } else {
                    (usize::from(word(2)), self.buffer[4..7].try_into().unwrap())
                };
                if let Some(pixels) = channel.rgb.get_mut(start..start.saturating_add(count)) {
                    pixels.fill(color);
                }
            }
            0x0b if byte <= 100 => channel.brightness = byte,
            0x0c..=0x0d if byte <= 180 => channel.servo_angle[usize::from(command - 0x0c)] = byte,
            0x0e..=0x0f if (500..=2500).contains(&word(0)) => {
                channel.servo_pulse[usize::from(command - 0x0e)] = word(0);
            }
            _ => return false,
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn channel_payloads_keep_adjacent_commands_independent() {
        let fixture = "true,false,true,false,true,false,1,2,3,4,4095,6";
        let mut hub = PbHub::parse(2, fixture.split(',')).unwrap();
        let mut regs = [0; 256];
        hub.select(0x86);
        assert_eq!([hub.read(&regs, 0), hub.read(&regs, 0)], [0xff, 0x0f]);
        hub.select(0x88);
        assert!(hub.write(&mut regs, 0, 2));
        assert!(hub.write(&mut regs, 0, 0));
        hub.select(0x89);
        for byte in [1, 0, 0xaa, 0xbb, 0xcc] {
            assert!(hub.write(&mut regs, 0, byte));
        }
        assert_eq!(hub.channels[4].rgb, [[0; 3], [0xaa, 0xbb, 0xcc]]);
        hub.select(0x8f);
        assert!(hub.write(&mut regs, 0, 0xdc));
        assert!(hub.write(&mut regs, 0, 0x05));
        assert_eq!(hub.channels[4].servo_pulse[1], 1500);
        assert!(PbHub::parse(1, fixture.replace("4095", "4096").split(',')).is_none());
    }
}
