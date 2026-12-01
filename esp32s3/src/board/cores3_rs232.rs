//! Controlled RS232 input on the M-Bus RX pin used by the CoreS3 example.
use std::collections::VecDeque;

use esp_soc::{json::Json, uart::UartInput};

use crate::periph::CPU_HZ;

const RX: u8 = 10;
const BAUD: u32 = 115_200;
const CHARACTER_CYCLES: u64 = (CPU_HZ * 10).div_ceil(BAUD as u64);

#[derive(Default)]
pub(super) struct Rs232 {
    bytes: VecDeque<u8>,
    due: Option<u64>,
    delivered: u64,
}

impl Rs232 {
    pub fn deadline(&self) -> Option<u64> { self.due }

    pub fn queue(&mut self, cycle: u64, line: &str) -> bool {
        if line.is_empty() || line.len() > 64 || !self.bytes.is_empty()
            || !line.bytes().all(|byte| matches!(byte, b' '..=b'~'))
        {
            return false;
        }
        self.bytes.extend(line.bytes());
        self.bytes.extend(b"\r\n");
        self.due = Some(cycle.saturating_add(CHARACTER_CYCLES));
        true
    }

    pub fn receive(&mut self, cycle: u64) -> Option<UartInput> {
        let due = self.due.filter(|&due| cycle >= due)?;
        let count = (((cycle - due) / CHARACTER_CYCLES + 1) as usize).min(self.bytes.len());
        let bytes = self.bytes.drain(..count).collect();
        self.delivered += count as u64;
        self.due = (!self.bytes.is_empty()).then(|| due.saturating_add(count as u64 * CHARACTER_CYCLES));
        Some(UartInput::new(RX, BAUD, bytes))
    }

    pub fn state(&self) -> Json { Json::object([("delivered-bytes", Json::counter(self.delivered))]) }
}
