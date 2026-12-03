//! M5Chain UART framing and positional addressing, as used by M5Chain's
//! ChainCommon and the accessory input drivers.
#[derive(Clone, Copy)]
pub enum ChainInput {
    Encoder { count: i16, delta: i16, button: u8 },
    Angle(u16),
    Key(u8),
    Joystick { x: u16, y: u16, button: u8 },
    ToF(u16),
}

impl ChainInput {
    fn kind(self) -> u8 {
        match self {
            Self::Encoder { .. } => 1,
            Self::Angle(_) => 2,
            Self::Key(_) => 3,
            Self::Joystick { .. } => 4,
            Self::ToF(_) => 5,
        }
    }

    fn read(&mut self, command: u8) -> Option<Vec<u8>> {
        let bytes = match (command, self) {
            (0xfb, input) => vec![input.kind(), 0],
            (0x10, Self::Encoder { count, .. }) => count.to_le_bytes().to_vec(),
            (0x11, Self::Encoder { delta, .. }) => std::mem::take(delta).to_le_bytes().to_vec(),
            (0x13, Self::Encoder { count, .. }) => { *count = 0; vec![1] }
            (0x14, Self::Encoder { delta, .. }) => { *delta = 0; vec![1] }
            (0x30, Self::Angle(value)) => (*value).min(4095).to_le_bytes().to_vec(),
            (0x31, Self::Angle(value)) => vec![((*value).min(4095) >> 4) as u8],
            (0x30, Self::Joystick { x, y, .. }) => [x.to_le_bytes(), y.to_le_bytes()].concat(),
            (0x31, Self::Joystick { x, y, .. }) => vec![(*x >> 8) as u8, (*y >> 8) as u8],
            (0x35, Self::Joystick { x, y, .. }) => vec![((*x >> 8) as u8) ^ 0x80, ((*y >> 8) as u8) ^ 0x80],
            (0x50, Self::ToF(mm)) => mm.to_le_bytes().to_vec(),
            (0xe1, Self::Key(button) | Self::Encoder { button, .. } | Self::Joystick { button, .. }) => vec![*button],
            _ => return None,
        };
        Some(bytes)
    }
}

pub struct ChainBus {
    nodes: Vec<ChainInput>,
    request: Vec<u8>,
    enumerations: u64,
    type_reads: u64,
    encoder_reads: u64,
}

fn checksum(body: &[u8]) -> u8 {
    body.iter().copied().fold(0, u8::wrapping_add)
}

fn frame(index: u8, command: u8, payload: &[u8]) -> Vec<u8> {
    let length = (payload.len() as u16 + 3).to_le_bytes();
    let mut bytes = vec![0xaa, 0x55, length[0], length[1], index, command];
    bytes.extend_from_slice(payload);
    bytes.extend_from_slice(&[checksum(&bytes[4..]), 0x55, 0xaa]);
    bytes
}

impl ChainBus {
    pub fn new(mut nodes: Vec<ChainInput>) -> Self {
        nodes.truncate(254);
        Self { nodes, request: Vec::new(), enumerations: 0, type_reads: 0, encoder_reads: 0 }
    }

    pub fn enumerations(&self) -> u64 { self.enumerations }
    pub fn type_reads(&self) -> u64 { self.type_reads }
    pub fn encoder_reads(&self) -> u64 { self.encoder_reads }

    pub fn reset_receiver(&mut self) { self.request.clear(); }

    pub fn inject(&mut self, index: u8, input: ChainInput) -> bool {
        let Some(node) = index.checked_sub(1).and_then(|offset| self.nodes.get_mut(usize::from(offset))) else { return false };
        if node.kind() != input.kind() { return false; }
        *node = input;
        true
    }

    pub fn transmit(&mut self, byte: u8) -> Option<Vec<u8>> {
        self.request.push(byte);
        loop {
            if self.request.len() < 2 { return None; }
            if self.request[..2] != [0xaa, 0x55] {
                self.request.remove(0);
                continue;
            }
            if self.request.len() < 4 { return None; }
            let length = u16::from_le_bytes([self.request[2], self.request[3]]) as usize;
            if !(3..=250).contains(&length) {
                self.request.remove(0);
                continue;
            }
            let end = length + 4;
            if self.request.len() < end + 2 { return None; }
            if self.request[end..end + 2] != [0x55, 0xaa]
                || checksum(&self.request[4..end - 1]) != self.request[end - 1]
            {
                self.request.remove(0);
                continue;
            }
            let index = self.request[4];
            let command = self.request[5];
            let payload = &self.request[6..end - 1];
            let reply = match (index, command, payload) {
                (0xff, 0xfe, [count]) if !self.nodes.is_empty() => {
                    Some(vec![count.wrapping_add(self.nodes.len() as u8)])
                }
                (0xff, 0xfd, []) if !self.nodes.is_empty() => Some(vec![]),
                (1..=254, 0xf8, [0]) if usize::from(index) <= self.nodes.len() => {
                    // Stable simulator-local UID for the virtual accessory in this slot.
                    Some(vec![1, index, 0, 0, 0x53])
                }
                (1..=254, _, []) => self.nodes.get_mut(usize::from(index - 1)).and_then(|node| node.read(command)),
                _ => None,
            };
            if reply.is_some() {
                match command {
                    0xfe => self.enumerations += 1,
                    0xfb => self.type_reads += 1,
                    0x10 => self.encoder_reads += 1,
                    _ => {}
                }
            }
            self.request.drain(..end + 2);
            return reply.map(|data| frame(index, command, &data));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn enumerates_and_reads_injected_encoder_delta_once() {
        let mut bus = ChainBus::new(vec![ChainInput::Encoder { count: 0, delta: 0, button: 0 }]);
        fn send(bus: &mut ChainBus, index: u8, command: u8, payload: &[u8]) -> Option<Vec<u8>> {
            frame(index, command, payload).into_iter().find_map(|byte| bus.transmit(byte))
        }
        assert_eq!(send(&mut bus, 255, 0xfe, &[0]), Some(vec![0xaa, 0x55, 4, 0, 255, 0xfe, 1, 0xfe, 0x55, 0xaa]));
        assert_eq!(send(&mut bus, 1, 0xfb, &[]), Some(frame(1, 0xfb, &[1, 0])));
        assert!(bus.inject(1, ChainInput::Encoder { count: 7, delta: -3, button: 0 }));
        assert_eq!(send(&mut bus, 1, 0x11, &[]), Some(frame(1, 0x11, &[0xfd, 0xff])));
        assert_eq!(send(&mut bus, 1, 0x11, &[]), Some(frame(1, 0x11, &[0, 0])));
        assert_eq!(send(&mut bus, 2, 0xfb, &[]), None);
    }
}
