//! Session-local DRF1609H serial endpoint for the CoreS3 send examples.
use std::collections::VecDeque;

use esp_soc::{json::Json, uart::{UartInput, UartRoute}};

use crate::periph::CPU_HZ;

const TX: u8 = 17;
const RX: u8 = 18;
const BAUD: u32 = 38_400;
const CHARACTER_CYCLES: u64 = (CPU_HZ * 10).div_ceil(BAUD as u64);
const MAX_PAYLOAD: usize = 92;

pub(super) struct Zigbee {
    port: u8,
    frame: Vec<u8>,
    reply: VecDeque<u8>,
    reply_at: Option<u64>,
    parameters: [u8; 33],
    configured: bool,
    restarted: bool,
    commands: u64,
    directed: u64,
    broadcasts: u64,
    last_directed: Vec<u8>,
    last_broadcast: Vec<u8>,
}

impl Zigbee {
    pub(super) fn new(port: u8) -> Self {
        let mut parameters = [0; 33];
        parameters[0] = 0x07;
        Self {
            port, frame: Vec::new(), reply: VecDeque::new(), reply_at: None, parameters,
            configured: false, restarted: false, commands: 0, directed: 0, broadcasts: 0,
            last_directed: Vec::new(), last_broadcast: Vec::new(),
        }
    }

    pub(super) fn transmit(&mut self, cycle: u64, route: UartRoute, byte: u8) {
        if route.port == usize::from(self.port) && route.transmits_on(TX) && route.matches_baud(BAUD) {
            self.serial_byte(cycle, byte);
        }
    }

    fn serial_byte(&mut self, cycle: u64, byte: u8) {
        if self.frame.is_empty() && !matches!(byte, 0xfc | 0xed) { return; }
        self.frame.push(byte);
        let [header, length, ..] = self.frame.as_slice() else { return; };
        if usize::from(*length) > MAX_PAYLOAD {
            self.frame.clear();
            return;
        }
        let total = usize::from(*length) + if *header == 0xfc { 3 } else { 4 };
        if self.frame.len() < total { return; }
        let mut frame = std::mem::take(&mut self.frame);
        if frame[0] == 0xfc {
            let last = frame.pop().expect("command checksum");
            if checksum(&frame) == last { self.command(cycle, &frame[2..]); }
        } else if self.configured && self.restarted {
            match u16::from_be_bytes([frame[2], frame[3]]) {
                0x0066 => {
                    self.directed += 1;
                    self.last_directed = frame[4..].to_vec();
                }
                0xffff => {
                    self.broadcasts += 1;
                    self.last_broadcast = frame[4..].to_vec();
                }
                _ => {}
            }
        }
    }

    fn command(&mut self, cycle: u64, payload: &[u8]) {
        self.commands += 1;
        match payload {
            b"\x04DTKRF" => self.respond(cycle, 0x0a, b"\x04DTK\x00\x47"),
            b"\x05DTKRF" => {
                let mut response = [0; 43];
                response[0] = 0x05;
                response[1..17].copy_from_slice(&self.parameters[1..17]);
                response[25..41].copy_from_slice(&self.parameters[17..33]);
                self.respond(cycle, 0x0a, &response);
            }
            b"\x06DTK\xaa\xbb" => {
                self.restarted = self.configured;
                self.respond(cycle, 0x0a, &[0x06]);
            }
            [0x07, ..] if payload.len() == self.parameters.len() => {
                self.parameters.copy_from_slice(payload);
                self.configured = true;
                self.restarted = false;
                self.respond(cycle, 0x0a, &[0x07]);
            }
            _ => self.respond(cycle, 0x01, &[]),
        }
    }

    fn respond(&mut self, cycle: u64, status: u8, payload: &[u8]) {
        if self.reply.len() + payload.len() + 4 > 256 { return; }
        let mut packet = vec![0xfa, payload.len() as u8, status];
        packet.extend_from_slice(payload);
        packet.push(checksum(&packet));
        self.reply.extend(packet);
        self.reply_at.get_or_insert(cycle.saturating_add(CHARACTER_CYCLES * 2));
    }

    pub(super) fn deadline(&self) -> Option<u64> { self.reply_at }

    pub(super) fn receive(&mut self, cycle: u64) -> Option<UartInput> {
        let at = self.reply_at?;
        if cycle < at { return None; }
        let count = (((cycle - at) / CHARACTER_CYCLES + 1) as usize).min(self.reply.len());
        let bytes = self.reply.drain(..count).collect();
        self.reply_at = (!self.reply.is_empty()).then(|| at.saturating_add(count as u64 * CHARACTER_CYCLES));
        Some(UartInput::new(RX, BAUD, bytes))
    }

    pub(super) fn name(&self) -> &'static str {
        if self.port == 1 { "zigbee-unit" } else { "zigbee-module" }
    }

    pub(super) fn state(&self) -> Json {
        Json::object([
            ("uart", Json::Int(self.port.into())),
            ("commands", Json::counter(self.commands)),
            ("configured", Json::Bool(self.restarted)),
            ("pan-id", Json::Int(u16::from_be_bytes([self.parameters[2], self.parameters[3]]).into())),
            ("channel", Json::Int(self.parameters[4].into())),
            ("directed", Json::counter(self.directed)),
            ("broadcasts", Json::counter(self.broadcasts)),
            ("last-directed", Json::register_bytes(self.last_directed.iter().copied())),
            ("last-broadcast", Json::register_bytes(self.last_broadcast.iter().copied())),
        ])
    }
}

fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().copied().fold(0u8, u8::wrapping_add)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn complete_checked_commands_and_directed_and_broadcast_payloads() {
        let mut radio = Zigbee::new(1);
        let send = |radio: &mut Zigbee, frame: &[u8]| {
            for &byte in frame { radio.serial_byte(0, byte); }
        };
        send(&mut radio, b"\xfc\x06\x04DTKRF\x00");
        assert!(radio.deadline().is_none());
        send(&mut radio, b"\xfc\x06\x04DTKRF\x81");
        let reply: Vec<u8> = radio.reply.iter().copied().collect();
        assert_eq!(&reply[..reply.len()-1], b"\xfa\x06\x0a\x04DTK\x00\x47");
        assert_eq!(checksum(&reply[..reply.len()-1]), reply[reply.len()-1]);
        let mut config = vec![0xfc, 33, 0x07, 1, 0x16, 0x20, 11];
        config.resize(35, 0);
        config.push(checksum(&config));
        send(&mut radio, &config);
        send(&mut radio, b"\xed\x03\x00\x66p2p");
        assert!(radio.last_directed.is_empty());
        let mut restart = b"\xfc\x06\x06DTK\xaa\xbb".to_vec();
        restart.push(checksum(&restart));
        send(&mut radio, &restart);
        send(&mut radio, b"\xed\x03\x00\x66p2p");
        send(&mut radio, b"\xed\x09\xff\xffbroadcast");
        assert_eq!(radio.last_directed, b"p2p");
        assert_eq!(radio.last_broadcast, b"broadcast");
        assert_eq!((radio.directed, radio.broadcasts), (1, 1));
    }
}
