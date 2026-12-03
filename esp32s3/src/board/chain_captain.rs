//! Chain Captain C160 Chain UART and active-low button wiring.
use std::collections::VecDeque;

use esp_soc::{
    board::{BoardModel, VirtualCycle},
    devices::chain::{ChainBus, ChainInput},
    uart::{UartInput, UartRoute},
};

use crate::periph::CPU_HZ;

const BAUD: u32 = 115_200;
const CHAR_CYCLES: u64 = (CPU_HZ * 10).div_ceil(BAUD as u64);
const TX: u8 = 18;
const RX: u8 = 17;

pub struct ChainCaptain {
    chain: ChainBus,
    replies: VecDeque<(VirtualCycle, u8)>,
}

impl ChainCaptain {
    pub fn new() -> Self {
        Self {
            chain: ChainBus::new(vec![
                ChainInput::Encoder { count: 0, delta: 0, button: 0 },
                ChainInput::Joystick { x: 32768, y: 32768, button: 0 },
                ChainInput::Key(0),
                ChainInput::Angle(0),
                ChainInput::ToF(0),
            ]),
            replies: VecDeque::new(),
        }
    }
}

impl BoardModel for ChainCaptain {
    fn name(&self) -> &'static str { "m5stack-chain-captain" }
    fn uses_uart_pins(&self) -> bool { true }

    fn uart_tx(&mut self, cycle: VirtualCycle, route: UartRoute, byte: u8) {
        if !route.transmits_on(TX) || !route.matches_baud(BAUD) { return; }
        if let Some(reply) = self.chain.transmit(byte) {
            let mut ready = self.replies.back().map_or(cycle, |entry| entry.0.max(cycle));
            for byte in reply {
                ready = ready.saturating_add(CHAR_CYCLES);
                self.replies.push_back((ready, byte));
            }
        }
    }

    fn uart_rx(&mut self, cycle: VirtualCycle) -> Vec<UartInput> {
        let mut bytes = Vec::new();
        while self.replies.front().is_some_and(|(ready, _)| *ready <= cycle) {
            if let Some((_, byte)) = self.replies.pop_front() { bytes.push(byte); }
        }
        if bytes.is_empty() { Vec::new() } else { vec![UartInput::new(RX, BAUD, bytes)] }
    }

    fn next_deadline(&self) -> Option<VirtualCycle> { self.replies.front().map(|entry| entry.0) }

    fn input_levels(&self) -> Vec<(u8, bool)> { vec![(1, true), (4, true), (5, true)] }

    fn named_pin(&self, name: &str) -> Option<u8> {
        match name {
            "a" | "btn_a" | "btnA" => Some(1),
            "b" | "btn_b" | "btnB" => Some(4),
            "c" | "btn_c" | "btnC" => Some(5),
            _ => None,
        }
    }

    fn accepts_command(&self, verb: &str) -> bool { verb == "chain-input" }

    fn board_command(&mut self, _: VirtualCycle, verb: &str, args: &[&str]) -> bool {
        let ("chain-input", [index, values @ ..]) = (verb, args) else { return false };
        let Ok(index) = index.parse() else { return false };
        let input = match values {
            ["encoder", count, delta, button] => {
                let (Ok(count), Ok(delta), Ok(button)) = (count.parse(), delta.parse(), button.parse()) else { return false };
                ChainInput::Encoder { count, delta, button }
            }
            ["joystick", x, y, button] => {
                let (Ok(x), Ok(y), Ok(button)) = (x.parse(), y.parse(), button.parse()) else { return false };
                ChainInput::Joystick { x, y, button }
            }
            ["key", button] => {
                let Ok(button) = button.parse() else { return false };
                ChainInput::Key(button)
            }
            ["angle", value] => {
                let Ok(value @ 0..=4095) = value.parse() else { return false };
                ChainInput::Angle(value)
            }
            ["tof", mm] => {
                let Ok(mm) = mm.parse() else { return false };
                ChainInput::ToF(mm)
            }
            _ => return false,
        };
        self.chain.inject(index, input)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chain_reply_uses_captain_uart_route_and_virtual_time() {
        let mut board = ChainCaptain::new();
        let request = [0xaa, 0x55, 4, 0, 0xff, 0xfe, 0, 0xfd, 0x55, 0xaa];
        let wrong = UartRoute::new(1, 1 << 6, Some(RX), Some(BAUD));
        for byte in request { board.uart_tx(0, wrong, byte); }
        assert_eq!(board.next_deadline(), None);

        let route = UartRoute::new(2, 1 << TX, Some(RX), Some(BAUD));
        for byte in request { board.uart_tx(0, route, byte); }
        assert!(board.uart_rx(CHAR_CYCLES - 1).is_empty());
        let reply = board.uart_rx(CHAR_CYCLES * 10);
        assert_eq!(reply.len(), 1);
        assert_eq!(reply[0].pin, RX);
        assert_eq!(reply[0].baud, BAUD);
        assert_eq!(reply[0].data, [0xaa, 0x55, 4, 0, 0xff, 0xfe, 5, 2, 0x55, 0xaa]);
        assert_eq!(board.next_deadline(), None);
    }
}
