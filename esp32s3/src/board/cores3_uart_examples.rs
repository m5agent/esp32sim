//! UART data-plane fixtures for the CoreS3 documentation examples.
use std::{collections::VecDeque, fmt::Write};

use esp_soc::{json::Json, uart::{UartInput, UartRoute}};

const ASR_BAUD: u32 = 115_200;
const ASR_RX: u8 = 1;
const ASR_CHAR_CYCLES: u64 = (crate::periph::CPU_HZ * 10).div_ceil(ASR_BAUD as u64);
const TRACE_LIMIT: usize = 64;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Kind {
    LaserTx, Midi, Synth, Asr,
}

impl Kind {
    pub fn key(self) -> &'static str {
        match self {
            Self::LaserTx => "laser-tx",
            Self::Midi => "midi-unit",
            Self::Synth => "synth-unit",
            Self::Asr => "asr-unit",
        }
    }

    fn route(self) -> (usize, u8, u32) {
        match self {
            Self::LaserTx => (1, 2, 9_600),
            Self::Midi => (1, 17, 31_250),
            Self::Synth => (1, 2, 31_250),
            Self::Asr => (2, 2, ASR_BAUD),
        }
    }
}

struct AsrFrame {
    bytes: [u8; 5],
    offset: usize,
    next_cycle: u64,
}

pub(super) struct UartExample {
    pub kind: Kind,
    tx_bytes: u64,
    tx_tail: VecDeque<u8>,
    rx_bytes: u64,
    asr_frame: Option<AsrFrame>,
}

impl UartExample {
    pub fn new(kind: Kind) -> Self {
        Self { kind, tx_bytes: 0, tx_tail: VecDeque::with_capacity(TRACE_LIMIT), rx_bytes: 0, asr_frame: None }
    }

    pub fn transmit(&mut self, route: UartRoute, byte: u8) {
        let (port, pin, baud) = self.kind.route();
        if route.port != port || !route.transmits_on(pin) || !route.matches_baud(baud) {
            return;
        }
        if self.tx_tail.len() == TRACE_LIMIT {
            self.tx_tail.pop_front();
        }
        self.tx_tail.push_back(byte);
        self.tx_bytes += 1;
    }

    pub fn asr_sample(&mut self, cycle: u64, sample: &str) -> bool {
        if self.kind != Kind::Asr || self.asr_frame.is_some() {
            return false;
        }
        let command = match sample {
            "hello" => 0x32,
            "up" => 0x01,
            _ => return false,
        };
        self.asr_frame = Some(AsrFrame {
            bytes: [0xaa, 0x55, command, 0x55, 0xaa],
            offset: 0,
            next_cycle: cycle.saturating_add(ASR_CHAR_CYCLES),
        });
        true
    }

    pub fn deadline(&self) -> Option<u64> {
        self.asr_frame.as_ref().map(|frame| frame.next_cycle)
    }

    pub fn receive(&mut self, cycle: u64) -> Option<UartInput> {
        let frame = self.asr_frame.as_mut()?;
        if cycle < frame.next_cycle {
            return None;
        }
        let available = (cycle - frame.next_cycle) / ASR_CHAR_CYCLES + 1;
        let count = available.min((frame.bytes.len() - frame.offset) as u64);
        let end = frame.offset + count as usize;
        let data = frame.bytes[frame.offset..end].to_vec();
        frame.offset = end;
        frame.next_cycle = frame.next_cycle.saturating_add(count * ASR_CHAR_CYCLES);
        if end == frame.bytes.len() {
            self.asr_frame = None;
        }
        self.rx_bytes += count;
        Some(UartInput::new(ASR_RX, ASR_BAUD, data))
    }

    pub fn state(&self) -> Json {
        let (port, pin, baud) = self.kind.route();
        let mut tail = String::with_capacity(self.tx_tail.len() * 2);
        for byte in &self.tx_tail {
            write!(tail, "{byte:02x}").expect("formatting into String");
        }
        Json::object([
            ("port", Json::Int(port as i64)),
            ("tx-pin", Json::Int(pin.into())),
            ("baud", Json::Int(baud.into())),
            ("tx-bytes", Json::counter(self.tx_bytes)),
            ("tx-tail-hex", Json::Str(tail)),
            ("rx-bytes", Json::counter(self.rx_bytes)),
        ])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tx_capture_matches_port_pin_and_baud_and_keeps_a_bounded_tail() {
        let mut fixture = UartExample::new(Kind::Midi);
        fixture.transmit(UartRoute::new(2, 1 << 17, Some(18), Some(31_250)), 0x90);
        fixture.transmit(UartRoute::new(1, 1 << 2, Some(18), Some(31_250)), 0x90);
        fixture.transmit(UartRoute::new(1, 1 << 17, Some(18), Some(9_600)), 0x90);
        assert_eq!(fixture.tx_bytes, 0);
        let route = UartRoute::new(1, 1 << 17, Some(18), Some(31_250));
        for byte in 0..100 {
            fixture.transmit(route, byte);
        }
        assert_eq!(fixture.tx_bytes, 100);
        assert_eq!(fixture.tx_tail, (36..100).collect::<VecDeque<u8>>());
    }

    #[test]
    fn asr_delivers_only_one_supported_frame_at_the_uart_line_rate() {
        let cycle = 12_345;
        let mut fixture = UartExample::new(Kind::Asr);
        assert!(!fixture.asr_sample(cycle, "arbitrary"));
        assert!(fixture.asr_sample(cycle, "hello"));
        assert!(!fixture.asr_sample(cycle, "up"));
        let first = cycle + ASR_CHAR_CYCLES;
        assert_eq!(fixture.deadline(), Some(first));
        assert!(fixture.receive(first - 1).is_none());
        let input = fixture.receive(first).unwrap();
        assert_eq!((input.pin, input.baud, input.data.as_slice()), (1, 115_200, &[0xaa][..]));
        assert_eq!(fixture.receive(first + 4 * ASR_CHAR_CYCLES).unwrap().data, [0x55, 0x32, 0x55, 0xaa]);
        assert_eq!(fixture.rx_bytes, 5);
        assert_eq!(fixture.deadline(), None);
        assert!(fixture.asr_sample(cycle, "up"));
        assert!(!UartExample::new(Kind::LaserTx).asr_sample(cycle, "hello"));
    }
}
