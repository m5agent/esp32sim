//! Port C UART fixture for the original UIFlow2 Finger Unit example.
//! The two fixture samples are synthetic identifiers.
use std::collections::{BTreeMap, VecDeque};

use esp_soc::{json::Json, uart::{UartInput, UartRoute}};

const BAUD: u32 = 19_200;
const FRAME: u8 = 0xf5;
const CHARACTER_CYCLES: u64 = (crate::periph::CPU_HZ * 10).div_ceil(BAUD as u64);
const SUCCESS: u8 = 0;
const NO_USER: u8 = 5;
const NO_SAMPLE: u8 = 8;
const RETRY: u8 = 9;

#[derive(Clone, Copy, PartialEq, Eq)]
struct Enrollment {
    sample: u8,
    user: u16,
    permission: u8,
}

#[derive(Default)]
pub(super) struct Finger {
    sample: Option<u8>,
    pending: Option<Enrollment>,
    users: BTreeMap<u16, Enrollment>,
    add_mode: u8,
    input: Vec<u8>,
    output: VecDeque<u8>,
    reply_at: Option<u64>,
    commands: u64,
    rejected: u64,
    matches: u64,
    misses: u64,
}

fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0, |sum, byte| sum ^ byte)
}

fn frame(body: &[u8]) -> Vec<u8> {
    let mut result = Vec::with_capacity(body.len() + 3);
    result.push(FRAME);
    result.extend_from_slice(body);
    result.extend([checksum(body), FRAME]);
    result
}

impl Finger {
    pub fn select_sample(&mut self, action: &str) -> bool {
        self.sample = match action {
            "sample-a" => Some(1),
            "sample-b" => Some(2),
            "release" => None,
            _ => return false,
        };
        true
    }

    pub fn transmit(&mut self, cycle: u64, route: UartRoute, byte: u8) {
        if route.port != 1 || !route.transmits_on(17) || !route.matches_baud(BAUD) {
            return;
        }
        if self.input.is_empty() && byte != FRAME { return; }
        self.input.push(byte);
        if self.input.len() < 8 { return; }
        let packet = std::mem::take(&mut self.input);
        if packet[7] != FRAME || packet[6] != checksum(&packet[1..6]) || self.reply_at.is_some() {
            self.rejected += 1;
            return;
        }
        self.commands += 1;
        let command = packet[1];
        let version = b"B1.10.00";
        let data = if command == 0x26 { [0, version.len() as u8, SUCCESS, 0] }
            else { self.command(command, [packet[2], packet[3], packet[4], packet[5]]) };
        self.output = frame(&[command, data[0], data[1], data[2], data[3]]).into();
        if command == 0x26 { self.output.extend(frame(version)); }
        self.reply_at = Some(cycle.saturating_add(2 * CHARACTER_CYCLES));
    }

    pub fn deadline(&self) -> Option<u64> { self.reply_at }

    pub fn receive(&mut self, cycle: u64) -> Option<UartInput> {
        let due = self.reply_at?;
        if cycle < due { return None; }
        let count = ((cycle - due) / CHARACTER_CYCLES + 1).min(self.output.len() as u64);
        let bytes = self.output.drain(..count as usize).collect();
        self.reply_at = (!self.output.is_empty()).then(|| due.saturating_add(count * CHARACTER_CYCLES));
        Some(UartInput::new(18, BAUD, bytes))
    }

    fn command(&mut self, command: u8, [hi, lo, value, _]: [u8; 4]) -> [u8; 4] {
        let user = u16::from_be_bytes([hi, lo]);
        let status = match command {
            0x05 => { self.users.clear(); self.pending = None; SUCCESS }
            0x09 => {
                let [hi, lo] = (self.users.len() as u16).to_be_bytes();
                return [hi, lo, SUCCESS, 0];
            }
            0x2d if value == 1 => return [0, self.add_mode, SUCCESS, 0],
            0x2d if lo <= 1 => { self.add_mode = lo; SUCCESS }
            0x01..=0x03 if (1..=3).contains(&value) => self.enroll(command, user, value),
            0x0c => {
                if let Some(enrollment) = self.sample.and_then(|sample| {
                    self.users.values().find(|enrollment| enrollment.sample == sample)
                }) {
                    let [hi, lo] = enrollment.user.to_be_bytes();
                    self.matches += 1;
                    return [hi, lo, enrollment.permission, 0];
                }
                self.misses += 1;
                if self.sample.is_some() { NO_USER } else { NO_SAMPLE }
            }
            _ => RETRY,
        };
        [0, 0, status, 0]
    }

    fn enroll(&mut self, step: u8, user: u16, permission: u8) -> u8 {
        let Some(sample) = self.sample else { return NO_SAMPLE; };
        let enrollment = Enrollment { sample, user, permission };
        match (step, self.pending) {
            (1, _) => self.pending = Some(enrollment),
            (2, Some(pending)) if pending == enrollment => {},
            (3, Some(pending)) if pending == enrollment => {
                self.users.insert(user, enrollment);
                self.pending = None;
            }
            _ => return RETRY,
        }
        SUCCESS
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("commands", Json::counter(self.commands)),
            ("rejected", Json::counter(self.rejected)),
            ("enrolled", Json::counter(self.users.len() as u64)),
            ("matches", Json::counter(self.matches)),
            ("misses", Json::counter(self.misses)),
        ])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn enrollment_requires_the_same_sample_and_match_returns_its_original_user() {
        let mut unit = Finger::default();
        let user = [0, 13, 2, 0];
        assert_eq!(unit.command(1, user)[2], NO_SAMPLE);
        assert!(unit.select_sample("sample-a"));
        assert_eq!(unit.command(1, user)[2], SUCCESS);
        assert!(unit.select_sample("sample-b"));
        assert_eq!(unit.command(2, user)[2], RETRY);
        assert!(unit.select_sample("sample-a"));
        assert_eq!(unit.command(2, user)[2], SUCCESS);
        assert_eq!(unit.command(3, user)[2], SUCCESS);
        assert_eq!(unit.command(0x09, [0;4]), [0, 1, SUCCESS, 0]);
        assert_eq!(unit.command(0x0c, [0;4]), user);
        assert!(unit.select_sample("sample-b"));
        assert_eq!(unit.command(0x0c, [0;4])[2], NO_USER);
        unit.command(5, [0;4]);
        assert_eq!(unit.command(0x09, [0;4]), [0, 0, SUCCESS, 0]);
    }
}
