//! The module's RUI3 AT protocol on CoreS3 M-Bus UART2, with an isolated
//! source for P2P frames. Field strength and signal ratio are fixture data.
use std::collections::VecDeque;
use std::fmt::Write;

use esp_soc::{json::Json, uart::{UartInput, UartRoute}};

use crate::periph::CPU_HZ;

const RX: u8 = 18;
const TX: u8 = 17;
const BAUD: u32 = 115_200;
const CHARACTER_CYCLES: u64 = (CPU_HZ * 10).div_ceil(BAUD as u64);
const OK: &str = "OK\r\n";
const ERROR: &str = "AT_PARAM_ERROR\r\n";

#[derive(Default)]
pub(super) struct Rui3Module {
    command: Vec<u8>,
    reply: VecDeque<u8>,
    reply_at: Option<u64>,
    listen_until: Option<u64>,
    p2p: bool,
    frequency_hz: u32,
    spreading_factor: u32,
    bandwidth: u32,
    code_rate: u32,
    preamble: u32,
    power: u32,
    commands: u64,
    receptions: u64,
    last_payload: String,
}

impl Rui3Module {
    pub fn deadline(&self) -> Option<u64> {
        self.reply_at.into_iter().chain(self.listen_until).min()
    }

    fn emit(&mut self, cycle: u64, text: &str) {
        if self.reply.len() + text.len() > 512 { return; }
        self.reply.extend(text.bytes());
        self.reply_at.get_or_insert(cycle.saturating_add(CHARACTER_CYCLES * 2));
    }

    pub fn transmit(&mut self, cycle: u64, route: UartRoute, byte: u8) {
        if route.port != 2 || !route.transmits_on(TX) || !route.matches_baud(BAUD) { return; }
        if byte != b'\n' {
            if self.command.len() < 128 { self.command.push(byte); }
            return;
        }

        let command = std::mem::take(&mut self.command);
        let Ok(cmd) = std::str::from_utf8(&command) else { return; };
        self.commands += 1;
        let reply = self.reply_to(cycle, cmd.trim_end_matches('\r'));
        self.emit(cycle, reply);
    }

    fn reply_to(&mut self, cycle: u64, cmd: &str) -> &'static str {
        match cmd {
            "AT" => return OK,
            "AT+SN=?" => return "AT+SN=SIM868\r\nOK\r\n",
            "AT+NWM=0" => { self.p2p = true; return OK; }
            _ => {}
        }

        let Some((name, argument)) = cmd.split_once('=') else { return ERROR; };
        let Ok(value) = argument.parse::<u32>() else { return ERROR; };
        if !self.p2p { return "AT_MODE_NO_SUPPORT\r\n"; }
        match name {
            "AT+PFREQ" if (850_000_000..=930_000_000).contains(&value) => self.frequency_hz = value,
            "AT+PSF" if (5..=12).contains(&value) => self.spreading_factor = value,
            "AT+PBW" if value <= 9 => self.bandwidth = value,
            "AT+PCR" if value <= 3 => self.code_rate = value,
            "AT+PPL" if (5..=65535).contains(&value) => self.preamble = value,
            "AT+PTP" if value <= 22 => self.power = value,
            "AT+PRECV" if value <= 65535 => {
                self.listen_until = (value != 0).then(|| cycle.saturating_add(u64::from(value) * CPU_HZ / 1000));
            }
            _ => return ERROR,
        }
        OK
    }

    pub fn present(&mut self, cycle: u64, payload: &str) -> bool {
        if self.frequency_hz != 868_000_000 || self.spreading_factor != 8
            || self.bandwidth != 0 || self.code_rate != 0 || self.preamble != 8
            || !self.listen_until.is_some_and(|deadline| cycle < deadline)
            || !(1..=64).contains(&payload.len())
            || !payload.bytes().all(|byte| matches!(byte, b' '..=b'~')) {
            return false;
        }
        self.listen_until = None;
        self.last_payload.clear();
        for byte in payload.bytes() {
            write!(self.last_payload, "{byte:02X}").expect("formatting into a string");
        }
        let event = format!("+EVT:RXP2P:-73:7:{}\r\n", self.last_payload);
        self.emit(cycle, &event);
        self.receptions += 1;
        true
    }

    pub fn receive(&mut self, cycle: u64) -> Option<UartInput> {
        if self.listen_until.is_some_and(|deadline| cycle >= deadline) {
            self.listen_until = None;
        }
        let at = self.reply_at?;
        if cycle < at { return None; }
        let count = (((cycle - at) / CHARACTER_CYCLES + 1) as usize).min(self.reply.len());
        let data = self.reply.drain(..count).collect();
        self.reply_at = (!self.reply.is_empty()).then(|| at.saturating_add(count as u64 * CHARACTER_CYCLES));
        Some(UartInput::new(RX, BAUD, data))
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("listening", Json::Bool(self.listen_until.is_some())),
            ("frequency-hz", Json::Int(self.frequency_hz.into())),
            ("spreading-factor", Json::Int(self.spreading_factor.into())),
            ("bandwidth", Json::Int(self.bandwidth.into())),
            ("code-rate", Json::Int(self.code_rate.into())),
            ("preamble", Json::Int(self.preamble.into())),
            ("power", Json::Int(self.power.into())),
            ("commands", Json::counter(self.commands)),
            ("received", Json::counter(self.receptions)),
            ("last-payload", Json::Str(self.last_payload.clone())),
        ])
    }
}
