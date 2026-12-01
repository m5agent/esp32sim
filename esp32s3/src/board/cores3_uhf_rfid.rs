//! CoreS3 Port C digital reference fixture for the JRD4035 UART commands.
use std::collections::VecDeque;

use esp_soc::{
    json::Json,
    uart::{UartInput, UartRoute},
};

use crate::periph::CPU_HZ;

const TX: u8 = 17;
const RX: u8 = 18;
const BAUD: u32 = 115_200;
const CHARACTER_CYCLES: u64 = (CPU_HZ * 10).div_ceil(BAUD as u64);
const MAX_PAYLOAD: usize = 73;
const EPC: [u8; 12] = *b"M5VIRTUAL001";
const PC: [u8; 2] = [0x30, 0x00];

#[derive(Default)]
pub(super) struct UhfRfid {
    request: Vec<u8>,
    reply: VecDeque<u8>,
    reply_at: Option<u64>,
    reserved: [u8; 8],
    selected: bool,
    select_bank: Option<u8>,
    last_error: Option<u8>,
    inventories: u64,
    reads: u64,
    writes: u64,
}

impl UhfRfid {
    pub(super) fn transmit(&mut self, cycle: u64, route: UartRoute, byte: u8) {
        if route.port == 2 && route.transmits_on(TX) && route.matches_baud(BAUD) {
            self.serial_byte(cycle, byte);
        }
    }

    fn serial_byte(&mut self, cycle: u64, byte: u8) {
        if self.request.is_empty() && byte != 0xbb {
            return;
        }
        self.request.push(byte);
        let [0xbb, _, _, high, low, ..] = self.request.as_slice() else { return };
        let size = usize::from(u16::from_be_bytes([*high, *low]));
        if size > MAX_PAYLOAD {
            self.request.clear();
        } else if self.request.len() == size + 7 {
            let frame = std::mem::take(&mut self.request);
            if frame[1] == 0 && frame[size + 6] == 0x7e
                && checksum(&frame[1..size + 5]) == frame[size + 5]
            {
                self.command(cycle, frame[2], &frame[5..size + 5]);
            }
        }
    }

    fn command(&mut self, cycle: u64, command: u8, payload: &[u8]) {
        self.last_error = None;
        match (command, payload) {
            (0x22, []) => {
                self.inventories += 1;
                let mut inventory = vec![0xc9];
                inventory.extend_from_slice(&PC);
                inventory.extend_from_slice(&EPC);
                inventory.extend_from_slice(&epc_crc(&inventory[1..]).to_be_bytes());
                self.respond(cycle, 2, command, &inventory);
            }
            (0x0c, [bank @ (0 | 1), 0, 0, 0, 0x20, 0x60, 0, mask @ ..])
                if mask.len() == EPC.len() =>
            {
                self.select_bank = Some(*bank);
                // Bit pointer 32 starts the EPC in bank 1. In Reserved memory
                // the same pointer reaches the four-byte access password.
                self.selected = *bank == 1 && mask == EPC;
                self.respond(cycle, 1, command, &[0]);
            }
            (0x39 | 0x49, [p0, p1, p2, p3, 0, sh, sl, lh, ll, bytes @ ..]) => {
                let start = usize::from(u16::from_be_bytes([*sh, *sl])) * 2;
                let size = usize::from(u16::from_be_bytes([*lh, *ll])) * 2;
                let reading = command == 0x39;
                if !self.selected {
                    self.fail(cycle, if reading { 0x09 } else { 0x10 }, false);
                } else if [*p0, *p1, *p2, *p3] != [0; 4] {
                    self.fail(cycle, 0x16, true);
                } else if size == 0 || start + size > self.reserved.len() {
                    self.fail(cycle, if reading { 0xa3 } else { 0xb3 }, true);
                } else if reading && bytes.is_empty() {
                    self.reads += 1;
                    let mut data = tag_identity();
                    data.extend_from_slice(&self.reserved[start..start + size]);
                    self.respond(cycle, 1, command, &data);
                } else if !reading && bytes.len() == size {
                    self.writes += 1;
                    self.reserved[start..start + size].copy_from_slice(bytes);
                    let mut data = tag_identity();
                    data.push(0);
                    self.respond(cycle, 1, command, &data);
                } else {
                    self.fail(cycle, 0x17, false);
                }
            }
            _ => self.fail(cycle, 0x17, false),
        }
    }

    fn fail(&mut self, cycle: u64, code: u8, include_tag: bool) {
        self.last_error = Some(code);
        let mut payload = vec![code];
        if include_tag {
            payload.extend(tag_identity());
        }
        self.respond(cycle, 1, 0xff, &payload);
    }

    fn respond(&mut self, cycle: u64, kind: u8, command: u8, payload: &[u8]) {
        if self.reply.len() + payload.len() + 7 > 256 {
            return;
        }
        let mut response = vec![0xbb, kind, command];
        response.extend_from_slice(&(payload.len() as u16).to_be_bytes());
        response.extend_from_slice(payload);
        response.push(checksum(&response[1..]));
        response.push(0x7e);
        self.reply.extend(response);
        self.reply_at.get_or_insert(cycle.saturating_add(CHARACTER_CYCLES * 2));
    }

    pub(super) fn deadline(&self) -> Option<u64> {
        self.reply_at
    }

    pub(super) fn receive(&mut self, cycle: u64) -> Option<UartInput> {
        let at = self.reply_at?;
        if cycle < at {
            return None;
        }
        let count = (((cycle - at) / CHARACTER_CYCLES + 1) as usize).min(self.reply.len());
        let bytes = self.reply.drain(..count).collect();
        self.reply_at = (!self.reply.is_empty())
            .then(|| at.saturating_add(count as u64 * CHARACTER_CYCLES));
        Some(UartInput::new(RX, BAUD, bytes))
    }

    pub(super) fn state(&self) -> Json {
        Json::object([
            ("inventories", Json::counter(self.inventories)),
            ("select-bank", self.select_bank.map_or(Json::Null, |value| Json::Int(value.into()))),
            ("selected", Json::Bool(self.selected)),
            ("reads", Json::counter(self.reads)),
            ("writes", Json::counter(self.writes)),
            ("last-error", self.last_error.map_or(Json::Null, |value| Json::Int(value.into()))),
            ("reserved", Json::register_bytes(self.reserved)),
        ])
    }
}

fn tag_identity() -> Vec<u8> {
    let mut response = vec![(PC.len() + EPC.len()) as u8];
    response.extend_from_slice(&PC);
    response.extend_from_slice(&EPC);
    response
}

fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().copied().fold(0, u8::wrapping_add)
}

fn epc_crc(bytes: &[u8]) -> u16 {
    let mut crc = 0xffff;
    for byte in bytes {
        crc ^= u16::from(*byte) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x1021 } else { crc << 1 };
        }
    }
    !crc
}
