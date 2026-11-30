//! A frame-level RS485 peer behind CoreS3 UART2 for the original Modbus RTU examples.
use esp_soc::json::Json;
use esp_soc::uart::{UartInput, UartRoute};

use super::stamplc_modbus::{crc, frame};
use crate::periph::CPU_HZ;

const BAUD: u32 = 115_200;
const GAP: u64 = CPU_HZ * 1750 / 1_000_000;
const REPLY_TIMEOUT: u64 = CPU_HZ * 2;
const UNIT: u8 = 1;
const ACSSR_UNIT: u8 = 4;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Role { GuestMaster, GuestSlave, Acssr }

pub(super) struct Peer {
    role: Role,
    rx: u8,
    tx: u8,
    active: bool,
    data: Vec<u8>,
    deadline: Option<u64>,
    queued: Option<Vec<u8>>,
    transmitted: u64,
    received: u64,
    invalid: u64,
    timeouts: u64,
    last: Vec<u8>,
    expected: Option<(u8, u64)>,
    coils: [bool; 5],
    holding: [u16; 5],
}

impl Peer {
    pub fn new(role: Role) -> Self {
        let (rx, tx) = match role { Role::GuestMaster | Role::Acssr => (18, 17), Role::GuestSlave => (1, 2) };
        Self {
            role, rx, tx, active: true, data: Vec::new(), deadline: None, queued: None,
            transmitted: 0, received: 0, invalid: 0, timeouts: 0, last: Vec::new(), expected: None,
            coils: [role != Role::Acssr, false, true, false, true], holding: [if role == Role::Acssr { 0 } else { 0x0102 }, 0x0304, 0x0304, 0x0304, 0x0304],
        }
    }

    pub fn deadline(&self) -> Option<u64> {
        self.deadline.into_iter().chain(self.expected.map(|(_, due)| due)).min()
    }

    pub fn transmit(&mut self, cycle: u64, route: UartRoute, byte: u8) {
        if !self.active || route.port != 2 || !route.transmits_on(self.tx) || !route.matches_baud(BAUD) { return; }
        if self.data.len() < 257 { self.data.push(byte); }
        self.deadline = Some(cycle.saturating_add(GAP));
    }

    pub fn attach(&mut self, active: bool) {
        self.active = active;
        if !active {
            self.deadline = None;
            self.data.clear();
            self.queued = None;
            self.expected = None;
        }
    }

    pub fn request(&mut self, action: &str, cycle: u64) -> bool {
        if self.role != Role::GuestSlave || !self.active || self.queued.is_some() || self.expected.is_some() { return false; }
        let (function, argument) = match action {
            "read-holding" => (3,5u16),
            "write-single" => (6,4660u16),
            _ => return false,
        };
        let [hi,lo] = argument.to_be_bytes();
        self.queued = Some(frame(&[UNIT,function,0x03,0xe8,hi,lo]));
        self.expected = Some((function, cycle.saturating_add(REPLY_TIMEOUT)));
        true
    }

    pub fn receive(&mut self, cycle: u64) -> Option<UartInput> {
        if self.deadline.is_some_and(|deadline| deadline <= cycle) {
            self.deadline = None;
            let data = std::mem::take(&mut self.data);
            let address = if self.role == Role::Acssr { ACSSR_UNIT } else { UNIT };
            if !(5..=256).contains(&data.len()) || data[0] != address || crc(&data) != 0 {
                self.invalid += 1;
            } else if self.role != Role::GuestSlave || self.expected.is_some_and(|(function, due)| {
                cycle <= due && (data[1] == function || data[1] == (function | 0x80))
            }) {
                self.received += 1;
                self.last = data;
                if self.role != Role::GuestSlave {
                    let request = self.last[..self.last.len()-2].to_vec();
                    self.queued = self.response(&request);
                } else {
                    self.expected = None;
                }
            }
        }
        if self.expected.is_some_and(|(_, due)| due <= cycle) {
            self.expected = None;
            self.queued = None;
            self.timeouts += 1;
        }
        self.queued.take().map(|data| {
            self.transmitted += 1;
            UartInput::new(self.rx, BAUD, data)
        })
    }

    pub fn state(&self) -> Json {
        let last: String = self.last.iter().map(|b| format!("{b:02x}")).collect();
        Json::object([
            ("attached", Json::Bool(self.active)),
            ("rx-frames", Json::counter(self.received)),
            ("tx-frames", Json::counter(self.transmitted)),
            ("invalid-frames", Json::counter(self.invalid)),
            ("timeouts", Json::counter(self.timeouts)),
            ("last-frame", Json::Str(last)),
            ("first-holding", Json::Int(i64::from(self.holding[0]))),
            ("first-coil", Json::Bool(self.coils[0])),
        ])
    }

    fn acssr_response(&mut self, data: &[u8]) -> Vec<u8> {
        match data {
            [ACSSR_UNIT, 3, 0, 1, 0, 1] => frame(&[ACSSR_UNIT, 3, 2, 0, 1]),
            [ACSSR_UNIT, 1, 0, 0, 0, 1] => frame(&[ACSSR_UNIT, 1, 1, u8::from(self.coils[0])]),
            [ACSSR_UNIT, 5, 0, 0, value @ (0 | 255), 0] => {
                self.coils[0] = *value != 0;
                frame(data)
            }
            [ACSSR_UNIT, 6, 0, 0, high, low] => {
                self.holding[0] = u16::from_be_bytes([*high, *low]);
                frame(data)
            }
            [ACSSR_UNIT, function @ (1 | 3 | 5 | 6), ..] => frame(&[ACSSR_UNIT, function | 0x80, 2]),
            [ACSSR_UNIT, function, ..] => frame(&[ACSSR_UNIT, function | 0x80, 1]),
            _ => Vec::new(),
        }
    }

    fn response(&mut self, data: &[u8]) -> Option<Vec<u8>> {
        if self.role == Role::Acssr { return Some(self.acssr_response(data)); }
        let &[_, function, ah, al, vh, vl, ref extra @ ..] = data else { return None; };
        let address = u16::from_be_bytes([ah,al]);
        let value = usize::from(u16::from_be_bytes([vh,vl]));
        let offset = usize::from(address.wrapping_sub(1000));
        let span = |length| (offset < 5 && length > 0 && length <= 5 - offset).then(|| offset..offset + length);
        let reply = match function {
            1 | 2 if extra.is_empty() => span(value).map(|range| {
                let discrete = [true, false, true, false, true];
                let bits = if function == 1 { &self.coils } else { &discrete };
                let packed = bits[range].iter().enumerate().fold(0, |n, (i, bit)| n | (u8::from(*bit) << i));
                vec![UNIT,function,1,packed]
            }),
            3 | 4 if extra.is_empty() => span(value).map(|range| {
                let inputs = [0x0102u16, 0x0304, 0x0304, 0x0304, 0x0304];
                let registers = if function == 3 { &self.holding } else { &inputs };
                let mut reply = vec![UNIT,function,(value * 2) as u8];
                reply.extend(registers[range].iter().flat_map(|n| n.to_be_bytes()));
                reply
            }),
            5 if offset < 5 && matches!(value,0|0xff00) && extra.is_empty() => {
                self.coils[offset] = value != 0;
                Some(data.to_vec())
            }
            6 if offset < 5 && extra.is_empty() => {
                self.holding[offset] = value as u16;
                Some(data.to_vec())
            }
            15 if extra.len() == 2 && extra[0] == 1 => span(value).map(|range| {
                let packed = extra[1];
                for (i, cell) in self.coils[range].iter_mut().enumerate() { *cell = packed & (1 << i) != 0; }
                data[..6].to_vec()
            }),
            16 if extra.len() == value * 2 + 1 && usize::from(extra[0]) == value * 2 => span(value).map(|range| {
                for (cell, bytes) in self.holding[range].iter_mut().zip(extra[1..].as_chunks::<2>().0) {
                    *cell = u16::from_be_bytes(*bytes);
                }
                data[..6].to_vec()
            }),
            _ => return Some(frame(&[UNIT,function | 0x80,1])),
        };
        Some(frame(&reply.unwrap_or_else(|| vec![UNIT,function | 0x80,2])))
    }
}
