//! LoRa E220-433 Unit fixed-address mode on the CoreS3 Port C UART.

use std::collections::VecDeque;

use esp_soc::{
    json::Json,
    uart::{UartInput, UartRoute},
};

use super::cardputer_adv_cap::WebRadioPeer;
use crate::periph::CPU_HZ;

const UART: usize = 1;
const RX: u8 = 18;
const TX: u8 = 17;
const BAUD: u32 = 9600;
const CHARACTER: u64 = (CPU_HZ * 10).div_ceil(BAUD as u64);
const PACKET_GAP: u64 = CHARACTER * 4;
const MAX_PAYLOAD: usize = 200;
const PACKET_TYPE: u8 = 3;
// The documented pair addresses a preconfigured 0x9999 receiver on channel 0.
const RECEIVER: [u8; 3] = [0x99, 0x99, 0];

#[derive(Default)]
pub(super) struct E220 {
    outgoing: Vec<u8>,
    send_at: Option<u64>,
    incoming: VecDeque<u8>,
    receive_at: Option<u64>,
    sent: u64,
    web: WebRadioPeer,
}

impl E220 {
    pub fn transmit(&mut self, cycle: u64, route: UartRoute, byte: u8) {
        if route.port != UART || !route.transmits_on(TX) || !route.matches_baud(BAUD) {
            return;
        }
        self.advance(cycle);
        // Keep one extra byte so an out-of-range frame is dropped in full.
        if self.outgoing.len() <= RECEIVER.len() + MAX_PAYLOAD {
            self.outgoing.push(byte);
        }
        self.send_at = Some(cycle.saturating_add(PACKET_GAP));
    }

    pub fn deadline(&self) -> Option<u64> {
        self.send_at.into_iter().chain(self.receive_at).min()
    }

    pub fn advance(&mut self, cycle: u64) {
        if self.send_at.is_none_or(|at| cycle < at) {
            return;
        }
        self.send_at = None;
        let packet = std::mem::take(&mut self.outgoing);
        let Some((address, payload)) = packet.split_at_checked(RECEIVER.len()) else { return; };
        if payload.is_empty() || payload.len() > MAX_PAYLOAD {
            return;
        }
        let mut channel = [0; 10];
        channel[..RECEIVER.len()].copy_from_slice(address);
        self.web.capture(PACKET_TYPE, channel, payload);
        self.sent = self.sent.saturating_add(1);
    }

    pub fn web_state(&self) -> Json {
        self.web.state(self.sent, self.receive_at.is_none())
    }

    pub fn receive_web_frame(&mut self, cycle: u64, frame: &str) -> bool {
        const HEADER: usize = 22;
        if !frame.is_ascii() || !frame.len().is_multiple_of(2) || self.receive_at.is_some()
            || !(HEADER + 2..=HEADER + MAX_PAYLOAD * 2).contains(&frame.len()) {
            return false;
        }
        let Ok(data) = (0..frame.len()).step_by(2)
            .map(|offset| u8::from_str_radix(&frame[offset..offset + 2], 16))
            .collect::<Result<Vec<_>, _>>() else { return false; };
        let (header, payload) = data.split_at(HEADER / 2);
        if header[0] != PACKET_TYPE || header[1..4] != RECEIVER || header[4..] != [0; 7] {
            return false;
        }
        self.incoming.extend(payload);
        self.receive_at = Some(cycle.saturating_add(CHARACTER));
        true
    }

    pub fn receive(&mut self, cycle: u64) -> Option<UartInput> {
        let at = self.receive_at.filter(|at| cycle >= *at)?;
        let count = (((cycle - at) / CHARACTER + 1) as usize).min(self.incoming.len());
        let data = self.incoming.drain(..count).collect();
        self.receive_at = (!self.incoming.is_empty()).then(|| at.saturating_add(count as u64 * CHARACTER));
        Some(UartInput::new(RX, BAUD, data))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fixed_address_peer_uses_only_port_c_uart_and_the_addressed_payload() {
        let mut tx = E220::default();
        let wrong = UartRoute::new(2, 1 << TX, Some(RX), Some(BAUD));
        tx.transmit(0, wrong, 0x99);
        assert_eq!(tx.deadline(), None);
        let route = UartRoute::new(UART, 1 << TX, Some(RX), Some(BAUD));
        let bytes = [0x99, 0x99, 0, b'H', b'i'];
        for (index, byte) in bytes.into_iter().enumerate() {
            tx.transmit(index as u64 * CHARACTER, route, byte);
        }
        let deadline = tx.deadline().unwrap();
        tx.advance(deadline - 1);
        assert_eq!(tx.sent, 0);
        tx.advance(deadline);
        assert_eq!(tx.sent, 1);
        let state = tx.web_state();
        let frame = state.get("frameHex").and_then(Json::as_str).unwrap();
        let mut rx = E220::default();
        assert!(!rx.receive_web_frame(0, "03999800000000000000004869"));
        assert!(!rx.receive_web_frame(0, "03999901000000000000004869"));
        assert!(rx.receive_web_frame(0, frame));
        assert!(!rx.receive_web_frame(0, frame));
        assert!(rx.receive(CHARACTER - 1).is_none());
        let incoming = rx.receive(2 * CHARACTER).unwrap();
        assert_eq!((incoming.pin, incoming.baud), (18, 9600));
        assert_eq!(incoming.data, b"Hi");
    }
}
