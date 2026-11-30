//! QRCode 13.2 Module. The M14 UART and PI4IOE5V6408 are wired separately.
use std::collections::VecDeque;

use esp_soc::{devices::pi4ioe5v6408::Pi4ioe5v6408, json::Json, uart::UartInput};

use crate::periph::CPU_HZ;

pub(super) const ADDRESS: u8 = 0x43;
// QRCodeModule and QRCodeM14 each swap the constructor's tx and rx.
pub(super) const TX_PIN: u8 = 17;
const RX_PIN: u8 = 18;
pub(super) const BAUD: u32 = 115_200;
const BYTE_CYCLES: u64 = (CPU_HZ * 10).div_ceil(BAUD as u64);
const POWER: u8 = 1;
const TRIG: u8 = 1 << 4;

#[derive(Default)]
pub(super) struct QrCodeModule {
    pub expander: Pi4ioe5v6408,
    powered: bool,
    trigger_low: bool,
    mode: Option<u8>,
    continuous: bool,
    pulse_armed: bool,
    command: Vec<u8>,
    output: VecDeque<u8>,
    next_byte: u64,
    writes: u64,
    reads: u64,
    presented: u64,
}

impl QrCodeModule {
    pub fn sync_pins(&mut self) {
        let powered = self.expander.driven_high() & POWER != 0;
        let trigger_low = self.expander.levels() & TRIG == 0;
        if self.powered && !powered {
            self.command.clear();
            self.output.clear();
            self.mode = None;
            self.continuous = false;
            self.pulse_armed = false;
        }
        if powered && self.powered && trigger_low && !self.trigger_low && self.mode == Some(4) {
            self.pulse_armed = true;
        }
        self.powered = powered;
        self.trigger_low = trigger_low;
    }

    pub fn transmit(&mut self, now: u64, byte: u8) {
        if !self.powered { return; }
        self.writes += 1;
        self.command.push(byte);
        let length = match self.command[0] {
            0x32 | 0x43 => 3,
            0x21 => 4,
            _ => { self.command.clear(); return; }
        };
        if self.command.len() < length { return; }
        let mut response = [0; 8];
        let len = match self.command.as_slice() {
            [0x43, 0x02, 0xc1] => {
                response = [0x44, 0x02, 0xc1, 0x00, 0x03, b'1', b'.', b'0'];
                8
            }
            [0x21, 0x61, 0x41, mode @ (1 | 2 | 4 | 5)] => {
                self.mode = Some(*mode);
                self.continuous = false;
                self.pulse_armed = false;
                response[..5].copy_from_slice(&[0x22, 0x61, 0x41, *mode, 0x00]);
                5
            }
            [0x21, 0x61, 0x44, 1..=3] => {
                response[..4].copy_from_slice(&[0x22, 0x61, 0x44, 0x00]);
                4
            }
            [0x32, 0x75, 0x01] => { self.continuous = true; 0 }
            [0x32, 0x75, 0x02] => {
                self.continuous = false;
                response[..5].copy_from_slice(&[0x33, 0x75, 0x02, 0x00, 0x00]);
                5
            }
            _ => 0,
        };
        self.command.clear();
        self.queue(now, &response[..len]);
    }

    fn queue(&mut self, now: u64, bytes: &[u8]) {
        if bytes.is_empty() || self.output.len() + bytes.len() > 128 { return; }
        if self.output.is_empty() { self.next_byte = now.saturating_add(BYTE_CYCLES); }
        self.output.extend(bytes);
    }

    /// Supply one decoded result at the scanner's data-plane boundary. The original
    /// driver still has to power, configure and trigger the module, then read UART.
    pub fn present(&mut self, now: u64, result: &str) -> bool {
        let scanning = match self.mode {
            Some(1) => self.continuous,
            Some(2 | 5) => true,
            Some(4) => self.pulse_armed,
            _ => false,
        };
        if !self.powered || !scanning || result.is_empty() || result.len() > 64
            || !result.bytes().all(|byte| (0x20..=0x7e).contains(&byte)) || !self.output.is_empty() {
            return false;
        }
        self.pulse_armed = false;
        self.presented += 1;
        self.queue(now, result.as_bytes());
        true
    }

    pub fn deadline(&self) -> Option<u64> { (!self.output.is_empty()).then_some(self.next_byte) }

    pub fn receive(&mut self, now: u64) -> Option<UartInput> {
        if self.output.is_empty() || now < self.next_byte { return None; }
        let count = ((now - self.next_byte) / BYTE_CYCLES + 1).min(self.output.len() as u64);
        let bytes = self.output.drain(..count as usize).collect();
        self.next_byte = self.next_byte.saturating_add(count * BYTE_CYCLES);
        self.reads += count;
        Some(UartInput::new(RX_PIN, BAUD, bytes))
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("powered", Json::Bool(self.powered)),
            ("trigger-mode", self.mode.map_or(Json::Null, |mode| Json::Int(mode.into()))),
            ("continuous", Json::Bool(self.continuous)),
            ("pulse-armed", Json::Bool(self.pulse_armed)),
            ("uart-written", Json::Int(self.writes as i64)),
            ("uart-delivered", Json::Int(self.reads as i64)),
            ("presented", Json::Int(self.presented as i64)),
        ])
    }
}

#[cfg(test)]
mod tests {
    use esp_periph::i2c::I2cDevice;

    use super::*;

    #[test]
    fn pulse_requires_power_and_a_trigger_edge() {
        let mut module = QrCodeModule::default();
        let register = |module: &mut QrCodeModule, address, value| {
            assert!(module.expander.start(false));
            assert!(module.expander.write(address));
            assert!(module.expander.write(value));
            module.sync_pins();
        };
        assert!(!module.present(0, "M5-QR"));
        register(&mut module, 3, POWER | TRIG);
        register(&mut module, 7, 0);
        register(&mut module, 5, POWER | TRIG);
        for byte in [0x21, 0x61, 0x41, 4] { module.transmit(0, byte); }
        assert!(module.receive(BYTE_CYCLES - 1).is_none());
        let ack = module.receive(BYTE_CYCLES * 5).expect("mode acknowledgement");
        assert_eq!(ack.data, [0x22, 0x61, 0x41, 4, 0]);
        assert_eq!((ack.pin, ack.baud), (RX_PIN, BAUD));
        assert!(!module.present(BYTE_CYCLES * 5, "M5-QR"));
        register(&mut module, 5, POWER);
        register(&mut module, 5, POWER | TRIG);
        assert!(module.present(BYTE_CYCLES * 5, "M5-QR"));
        assert_eq!(module.receive(BYTE_CYCLES * 10).unwrap().data, b"M5-QR");
        assert!(!module.present(BYTE_CYCLES * 11, "M5-QR"));
    }
}
