//! Session-local unencrypted ESP-NOW echo peer using the vendor action frame.
//! See the ESP32-S3 ESP-IDF Programming Guide, ESP-NOW Frame Format.
use crate::json::Json;

const VENDOR_ID: [u8; 3] = [0x18, 0xfe, 0x34];
const CATEGORY: u8 = 127;
const ELEMENT: u8 = 0xdd;
const ESP_NOW_TYPE: u8 = 4;
const HEADER: usize = 24;
const ELEMENT_OFFSET: usize = HEADER + 8;
const MAX_BODY: usize = 250;

#[derive(Default)]
pub(super) struct Echo {
    pending: Option<Vec<u8>>,
    sent: u64,
    delivered: u64,
    sequence: u16,
}

impl Echo {
    pub fn station_tx(&mut self, frame: &[u8], now_us: u64) -> bool {
        let Some(end) = validate_action(frame) else { return false; };
        self.sent += 1;
        if self.pending.is_some() { return true; }

        let mut reply = frame[..end].to_vec();
        reply[2..4].fill(0);
        reply[4..10].copy_from_slice(&frame[10..16]);
        reply[10..16].copy_from_slice(&frame[4..10]);
        self.sequence = (self.sequence + 1) % 4096;
        reply[22..24].copy_from_slice(&(self.sequence << 4).to_le_bytes());
        reply[28..32].copy_from_slice(&(now_us as u32 ^ u32::from(self.sequence)).to_le_bytes());
        self.pending = Some(reply);
        true
    }

    pub fn pending(&self) -> bool { self.pending.is_some() }

    pub fn receive(&mut self) -> Option<Vec<u8>> {
        let frame = self.pending.take()?;
        self.delivered += 1;
        Some(frame)
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("transmit-actions", Json::counter(self.sent)),
            ("echo-actions", Json::counter(self.delivered)),
        ])
    }
}

fn validate_action(frame: &[u8]) -> Option<usize> {
    let header = frame.get(..HEADER)?;
    if header[0] != 0xd0 || header[1] & 0x43 != 0
        || header[4] & 1 != 0 || header[16..22] != [0xff; 6]
        || *frame.get(HEADER)? != CATEGORY || frame.get(25..28)? != VENDOR_ID
    {
        return None;
    }
    let element = frame.get(ELEMENT_OFFSET..)?;
    let [ELEMENT, length, 0x18, 0xfe, 0x34, ESP_NOW_TYPE, flags, ..] = element else { return None; };
    let content: usize = (*length).into();
    if !(6..=MAX_BODY + 5).contains(&content) || !matches!(*flags & 0x1f, 1 | 2) {
        return None;
    }
    let end = ELEMENT_OFFSET + 2 + content;
    matches!(frame.len().checked_sub(end), Some(0 | 4)).then_some(end)
}
