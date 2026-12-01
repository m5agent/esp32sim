//! Controlled light peer reached through the Gateway H2 UART NCP protocol.
//! Wire formats follow the public esp_zigbee_host interface at 52dda1ff.
//! Framing combines RFC 1055 SLIP with the Espressif ROM CRC-16 LE profile.
use std::collections::VecDeque;

use esp_soc::{json::Json, uart::{UartInput, UartRoute}};

use crate::periph::CPU_HZ;

const BAUD: u32 = 115_200;
const CHARACTER_CYCLES: u64 = (CPU_HZ * 10).div_ceil(BAUD as u64);
const END: u8 = 0xc0;
const ESCAPE: u8 = 0xdb;
const MAX_FRAME_BYTES: usize = 256;
const NETWORK_INIT: u16 = 0x0000;
const NETWORK_START: u16 = 0x0001;
const FORM_NETWORK: u16 = 0x0004;
const PERMIT_JOIN: u16 = 0x0005;
const JOIN_NETWORK: u16 = 0x0006;
const PAN_ID: u16 = 0x000b;
const EXT_PAN_ID: u16 = 0x000d;
const PRIMARY_CHANNEL_SET: u16 = 0x0010;
const CHANNEL: u16 = 0x0013;
const SHORT_ADDRESS: u16 = 0x001d;
const LONG_ADDRESS: u16 = 0x001f;
const SHORT_TO_IEEE: u16 = 0x002c;
const ZCL_WRITE: u16 = 0x0107;
const BIND: u16 = 0x0200;
const FIND: u16 = 0x0202;
const PEER_SHORT: [u8; 2] = 0x1234u16.to_le_bytes();
const PEER_IEEE: [u8; 8] = [2, 0, 0, 0, 0, 0, 0, 2];
const GATEWAY_IEEE: [u8; 8] = [2, 0, 0, 0, 0, 0, 0, 1];
const PAN: [u8; 2] = 0x8242u16.to_le_bytes();

#[derive(Clone, Copy)]
pub(super) enum Kind {
    Unit,
    Module,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self { Self::Unit => "gateway-h2-unit", Self::Module => "gateway-h2-module" }
    }

    fn uart(self) -> (usize, u8, u8) {
        // UART port, guest RX pad, guest TX pad.
        match self { Self::Unit => (1, 1, 2), Self::Module => (2, 10, 17) }
    }
}

pub(super) struct Gateway {
    pub kind: Kind,
    frame: Vec<u8>,
    escaping: bool,
    dropping: bool,
    outgoing: VecDeque<u8>,
    scheduled: Option<u64>,
    initialized: bool,
    forming: bool,
    ready: bool,
    joined: bool,
    matched: bool,
    bound: bool,
    light: bool,
    requests: u64,
    rejected: u64,
    transitions: u64,
}

impl Gateway {
    pub fn new(kind: Kind) -> Self {
        Self { kind, frame: Vec::new(), escaping: false, dropping: false, outgoing: VecDeque::new(),
               scheduled: None, initialized: false, forming: false, ready: false, joined: false,
               matched: false, bound: false, light: false, requests: 0, rejected: 0, transitions: 0 }
    }

    pub fn deadline(&self) -> Option<u64> { self.scheduled }

    pub fn transmit(&mut self, cycle: u64, route: UartRoute, byte: u8) {
        let (port, _, tx) = self.kind.uart();
        if route.port != port || !route.transmits_on(tx) || !route.matches_baud(BAUD) { return; }
        if byte == END {
            if !self.dropping && !self.escaping && !self.frame.is_empty() {
                let packet = std::mem::take(&mut self.frame);
                self.request(cycle, &packet);
            }
            self.frame.clear();
            self.escaping = false;
            self.dropping = false;
            return;
        }
        if self.dropping { return; }
        if self.frame.len() == MAX_FRAME_BYTES {
            self.dropping = true;
        } else if self.escaping {
            match byte {
                0xdc => self.frame.push(END),
                0xdd => self.frame.push(ESCAPE),
                _ => self.dropping = true,
            }
            self.escaping = false;
        } else if byte == ESCAPE {
            self.escaping = true;
        } else {
            self.frame.push(byte);
        }
    }

    pub fn receive(&mut self, cycle: u64) -> Option<UartInput> {
        let at = self.scheduled.filter(|&at| cycle >= at)?;
        let count = (((cycle - at) / CHARACTER_CYCLES + 1) as usize).min(self.outgoing.len());
        let data = self.outgoing.drain(..count).collect();
        self.scheduled = (!self.outgoing.is_empty()).then(|| at.saturating_add(count as u64 * CHARACTER_CYCLES));
        Some(UartInput::new(self.kind.uart().1, BAUD, data))
    }

    pub fn join(&mut self, cycle: u64) -> bool {
        if !self.ready || self.joined { return false; }
        let mut announce = PEER_SHORT.to_vec();
        announce.extend(PEER_IEEE);
        announce.extend([0x8e, 0]);
        if !self.enqueue(cycle, 0x20, JOIN_NETWORK, 0, &announce) { return false; }
        self.joined = true;
        true
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("requests", Json::counter(self.requests)),
            ("rejected", Json::counter(self.rejected)),
            ("ready", Json::Bool(self.ready)),
            ("joined", Json::Bool(self.joined)),
            ("bound", Json::Bool(self.bound)),
            ("light-on", Json::Bool(self.light)),
            ("light-transitions", Json::counter(self.transitions)),
        ])
    }

    fn request(&mut self, cycle: u64, packet: &[u8]) {
        let [0, 0, id_low, id_high, seq, len_low, len_high, rest @ ..] = packet else { return; };
        let length: usize = u16::from_le_bytes([*len_low, *len_high]).into();
        if rest.len() != length + 2 || crc16(&packet[..7 + length]).to_le_bytes() != rest[length..] {
            self.rejected += 1;
            return;
        }
        self.requests += 1;
        let id = u16::from_le_bytes([*id_low, *id_high]);
        let payload = &rest[..length];
        let mut followup = Vec::new();
        let reply: &[u8] = match (id, payload) {
            (NETWORK_INIT, []) => { self.initialized = true; &[0] }
            (FORM_NETWORK, _) if self.initialized => { self.forming = true; &[0] }
            (PRIMARY_CHANNEL_SET, [_, _, _, _]) if self.initialized => &[0],
            (NETWORK_START, [_]) if self.forming => {
                self.ready = true;
                followup.extend(GATEWAY_IEEE);
                followup.extend(PAN);
                followup.push(15);
                &[0]
            }
            (PAN_ID, []) if self.ready => &PAN,
            (EXT_PAN_ID | LONG_ADDRESS, []) if self.ready => &GATEWAY_IEEE,
            (SHORT_ADDRESS, []) if self.ready => &[0, 0],
            (CHANNEL, []) if self.ready => &[15],
            (SHORT_TO_IEEE, address) if self.joined && address == PEER_SHORT => &PEER_IEEE,
            (FIND, [context @ .., first, last]) if self.joined && context.len() == 18 && [*first, *last] == [6, 0]
                && context[8..10] == PEER_SHORT && context[10..12] == PEER_SHORT =>
            {
                self.matched = true;
                followup.extend([0; 4]);
                followup.extend(PEER_SHORT);
                followup.push(1);
                followup.extend(&context[..8]);
                &[0]
            }
            (BIND, payload) if self.matched && (30..=40).contains(&payload.len()) => {
                self.bound = true;
                followup.extend([0; 4]);
                followup.extend(&payload[payload.len() - 8..]);
                &[0]
            }
            (ZCL_WRITE, payload) if self.bound && self.apply_light(payload) => &[0],
            _ => { self.rejected += 1; &[2] }
        };
        self.enqueue(cycle, 0x10, id, *seq, reply);
        if !followup.is_empty() {
            let event = if id == NETWORK_START { FORM_NETWORK } else { id };
            self.enqueue(cycle, 0x20, event, *seq, &followup);
            if id == NETWORK_START { self.enqueue(cycle, 0x20, PERMIT_JOIN, *seq, &[60]); }
        }
    }

    fn apply_light(&mut self, payload: &[u8]) -> bool {
        let [.., _, 0x04, 0x01, 6, 0, command, 0, 0, 0x10, 1, 0, _] = payload else { return false; };
        let next = match command { 0 => false, 1 => true, 2 => !self.light, _ => return false };
        self.transitions += u64::from(next != self.light);
        self.light = next;
        true
    }

    fn enqueue(&mut self, cycle: u64, flags: u8, id: u16, sequence: u8, payload: &[u8]) -> bool {
        if self.outgoing.len() > 1024 { return false; }
        let mut packet = vec![flags, 0];
        packet.extend(id.to_le_bytes());
        packet.push(sequence);
        packet.extend((payload.len() as u16).to_le_bytes());
        packet.extend(payload);
        packet.extend(crc16(&packet).to_le_bytes());
        self.outgoing.push_back(END);
        for byte in packet {
            match byte {
                END => self.outgoing.extend([ESCAPE, 0xdc]),
                ESCAPE => self.outgoing.extend([ESCAPE, 0xdd]),
                byte => self.outgoing.push_back(byte),
            }
        }
        self.outgoing.push_back(END);
        self.scheduled.get_or_insert(cycle.saturating_add(CHARACTER_CYCLES * 2));
        true
    }
}

fn crc16(bytes: &[u8]) -> u16 {
    // esp_crc16_le(UINT16_MAX, ...), reflected CCITT polynomial.
    let mut value = 0u16;
    for &byte in bytes {
        value ^= u16::from(byte);
        for _ in 0..8 {
            value = (value >> 1) ^ if value & 1 == 0 { 0 } else { 0x8408 };
        }
    }
    !value
}
