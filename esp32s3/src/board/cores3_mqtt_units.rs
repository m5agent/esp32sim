//! CoreS3 MQTT Unit and MQTTPoE Unit AT interfaces over the routed UART.
use std::collections::VecDeque;

use esp_soc::{json::Json, uart::{UartInput, UartRoute}};

use crate::periph::CPU_HZ;

const RX: u8 = 18;
const TX: u8 = 17;
const BAUD: u32 = 9_600;
const BYTE_CYCLES: u64 = (CPU_HZ * 10).div_ceil(BAUD as u64);
const REPLY_LIMIT: usize = 512;

#[derive(Clone, Copy)]
pub(super) enum Kind {
    Mqtt,
    MqttPoe,
}

impl Kind {
    fn name(self) -> &'static str {
        match self {
            Self::Mqtt => "mqtt-unit",
            Self::MqttPoe => "mqttpoe-unit",
        }
    }
}

pub(super) struct MqttUnit {
    kind: Kind,
    line: Vec<u8>,
    line_overflow: bool,
    uart_reply: VecDeque<u8>,
    reply_at: Option<u64>,
    server: bool,
    subscribed: bool,
    saved_subscription: Option<bool>,
    listening: bool,
    commands: u64,
    publications: u64,
    delivered: u64,
}

impl MqttUnit {
    pub fn new(kind: Kind) -> Self {
        Self { kind, line: Vec::new(), line_overflow: false, uart_reply: VecDeque::new(),
            reply_at: None, server: false, subscribed: false, saved_subscription: None, listening: false,
            commands: 0, publications: 0, delivered: 0 }
    }

    pub fn name(&self) -> &'static str { self.kind.name() }

    pub fn deadline(&self) -> Option<u64> { self.reply_at }

    pub fn transmit(&mut self, cycle: u64, route: UartRoute, byte: u8) {
        if route.port != 1 || !route.transmits_on(TX) || !route.matches_baud(BAUD) {
            return;
        }
        if byte != b'\n' {
            if self.line.len() < 128 { self.line.push(byte); }
            else { self.line_overflow = true; }
            return;
        }
        let line = std::mem::take(&mut self.line);
        let overflow = std::mem::take(&mut self.line_overflow);
        self.commands = self.commands.saturating_add(1);
        let reply = if overflow { "+ERROR: 4\r\n" } else { self.handle_line(&line) };
        self.enqueue(cycle, reply.as_bytes());
    }

    fn handle_line(&mut self, line: &[u8]) -> &'static str {
        let line = line.strip_suffix(b"\r").unwrap_or(line);
        match line {
            b"AT" => "AT\r\nOK\r\n",
            b"AT+MQCLIENTID=\"m5-mqtt-xxx\"" => "+MQCLIENTID=OK\r\n",
            b"AT+MQSERVER=\"mqtt.m5stack.com\",1883" => {
                self.server = true;
                self.subscribed = false;
                self.listening = false;
                "+MQSERVER=OK\r\n"
            }
            b"AT+MQUSERPWD=\"\",\"\"" if self.server => "+MQUSERPWD=OK\r\n",
            b"AT+MQKEEP=120" if self.server => "+MQKEEP=OK\r\n",
            b"AT+MQSUBSCRIBE=1,1,\"SubTopic\",0" if self.server => {
                self.subscribed = true;
                "+MQSUBSCRIBE=OK\r\n"
            }
            b"AT+SAVE" if self.server => {
                self.saved_subscription = Some(self.subscribed);
                "+SAVE=OK\r\n"
            }
            b"AT+RESET" => {
                self.server = self.saved_subscription.is_some();
                self.subscribed = self.saved_subscription.unwrap_or(false);
                self.listening = self.subscribed;
                if self.listening { "+RESET=OK\r\n+MQCONNECT\r\n" } else { "+RESET=OK\r\n" }
            }
            b"AT+MQSTART" if self.server && self.subscribed => {
                self.listening = true;
                "+MQSTART=OK\r\n+MQCONNECT\r\n"
            }
            b"AT+MQSTOP" => {
                self.listening = false;
                "+MQSTOP=OK\r\n+MQUNCONNECT\r\n"
            }
            _ if line.starts_with(b"AT+MQSERVER=") => {
                self.server = false;
                self.subscribed = false;
                self.listening = false;
                "+ERROR: 4\r\n"
            }
            _ => "+ERROR: 4\r\n",
        }
    }

    fn enqueue(&mut self, cycle: u64, data: &[u8]) -> bool {
        if self.uart_reply.len() + data.len() > REPLY_LIMIT {
            return false;
        }
        self.uart_reply.extend(data);
        self.reply_at.get_or_insert(cycle.saturating_add(BYTE_CYCLES * 2));
        true
    }

    pub fn publish(&mut self, cycle: u64, payload: &str) -> bool {
        if !self.listening || payload.is_empty() || payload.len() > 64
            || !payload.bytes().all(|byte| matches!(byte, b' '..=b'~') && byte != b'"')
        {
            return false;
        }
        let line = format!("+MQRECV: \"SubTopic\",\"{payload}\"\r\n");
        if !self.enqueue(cycle, line.as_bytes()) {
            return false;
        }
        self.publications = self.publications.saturating_add(1);
        true
    }

    pub fn receive(&mut self, cycle: u64) -> Option<UartInput> {
        let at = self.reply_at.filter(|&at| cycle >= at)?;
        let count = (((cycle - at) / BYTE_CYCLES + 1) as usize).min(self.uart_reply.len());
        let bytes = self.uart_reply.drain(..count).collect();
        self.delivered = self.delivered.saturating_add(count as u64);
        self.reply_at = (!self.uart_reply.is_empty()).then(|| at.saturating_add(count as u64 * BYTE_CYCLES));
        Some(UartInput::new(RX, BAUD, bytes))
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("commands", Json::counter(self.commands)),
            ("mqtt-listening", Json::Bool(self.listening)),
            ("mqtt-publications", Json::counter(self.publications)),
            ("returned-bytes", Json::counter(self.delivered)),
        ])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reboot_uses_the_saved_subscription_and_auto_connects() {
        let mut unit = MqttUnit::new(Kind::MqttPoe);
        assert_eq!(unit.handle_line(b"AT+RESET"), "+RESET=OK\r\n");
        assert!(!unit.publish(0,"before"));
        unit.handle_line(br#"AT+MQSERVER="mqtt.m5stack.com",1883"#);
        unit.handle_line(br#"AT+MQSUBSCRIBE=1,1,"SubTopic",0"#);
        assert_eq!(unit.handle_line(b"AT+SAVE"), "+SAVE=OK\r\n");
        unit.handle_line(br#"AT+MQSERVER="unavailable.invalid",1883"#);
        assert!(!unit.publish(0,"unavailable"));
        assert_eq!(unit.handle_line(b"AT+RESET"), "+RESET=OK\r\n+MQCONNECT\r\n");
        assert!(unit.publish(0,"after"));
    }
}
