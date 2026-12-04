//! Command framing for the Unit ID synthetic ATECC608B fixture.
#[derive(Default)]
pub(super) struct Id {
    command: Vec<u8>,
    response: Vec<u8>,
    offset: usize,
    first: bool,
}

impl Id {
    pub(super) fn start(&mut self, read: bool) {
        self.first = !read;
        self.offset = 0;
    }

    pub(super) fn write(&mut self, byte: u8) -> bool {
        if self.first {
            self.first = false;
            if byte == 3 {
                self.command.clear();
                self.response.clear();
                return true;
            }
            return byte <= 2;
        }
        if self.command.len() >= 255 {
            return false;
        }
        self.command.push(byte);
        if self.command.len() == usize::from(self.command[0]) {
            self.respond();
        }
        true
    }

    pub(super) fn read(&mut self) -> u8 {
        let byte = self.response.get(self.offset).copied().unwrap_or(0xff);
        self.offset += 1;
        byte
    }

    fn respond(&mut self) {
        let count = self.command.len();
        if count < 7 || crc(&self.command[..count - 2]).to_le_bytes() != self.command[count - 2..] {
            self.response.push(4);
            self.response.push(0xff);
        } else {
            let zone = [0x10, 0x11, 0x12, 0x13, 0, 0, 0, 0, 0x14, 0x15, 0x16, 0x17, 0x18, 0, 0, 0];
            let random: [u8; 32] = std::array::from_fn(|index| 0x10 + index as u8);
            let word = usize::from(u16::from_le_bytes([self.command[3], self.command[4]]));
            let payload: &[u8] = match (self.command[1], self.command[2]) {
                (0x30, 0) => &[0, 0, 2, 0x60],
                (0x02, 0) => zone.get(word * 4..word * 4 + 4).unwrap_or(&[0; 4]),
                (0x1b, _) => &random,
                _ => &[0x03],
            };
            self.response.push((payload.len() + 3) as u8);
            self.response.extend_from_slice(payload);
        }
        self.response.extend_from_slice(&crc(&self.response).to_le_bytes());
    }
}

fn crc(bytes: &[u8]) -> u16 {
    let mut crc = 0u16;
    for byte in bytes {
        for shift in 0..8 {
            let feedback = ((u16::from(*byte) >> shift) ^ (crc >> 15)) & 1;
            crc <<= 1;
            if feedback != 0 {
                crc ^= 0x8005;
            }
        }
    }
    crc
}

#[cfg(test)]
mod tests {
    use super::Id;

    #[test]
    fn config_read_checks_crc_and_decodes_little_endian_word_address() {
        let mut id = Id::default();
        for (crc, expected) in [
            ([0x18, 0xad], &[7, 0x14, 0x15, 0x16, 0x17, 0x59, 0xf7][..]),
            ([0xad, 0x18], &[4, 0xff, 0x01, 0x42][..]),
        ] {
            id.start(false);
            for byte in [3, 7, 2, 0, 2, 0, crc[0], crc[1]] {
                assert!(id.write(byte));
            }
            id.start(true);
            for &byte in expected {
                assert_eq!(id.read(), byte);
            }
            assert_eq!(id.read(), 0xff);
        }
    }
}
