//! CoreS3 SIM7020 and SIM7028 UART interfaces with isolated HTTP and MQTT peers.
//! AT and socket framing follow the UIFlow2 v2.5.3 SIMCom drivers.
use std::collections::VecDeque;
use std::fmt::Write;

use esp_soc::{json::{Json, parse_json}, uart::{UartInput, UartRoute}};

use crate::periph::CPU_HZ;

const RX: u8 = 18;
const TX: u8 = 17;
const BAUD: u32 = 115_200;
const CHARACTER_CYCLES: u64 = (CPU_HZ * 10).div_ceil(BAUD as u64);
const HTTP_HOST: &str = "httpbin.org";
const HTTP_ADDRESS: &str = "192.0.2.80";
const MQTT_HOST: &str = "mqtt.m5stack.com";
const MQTT_ADDRESS: &str = "192.0.2.83";
const MQTT_TOPIC: &[u8] = b"testtopic/a";
const OK: &str = "OK\r\n";
const ERROR: &str = "ERROR\r\n";

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(super) enum Chip {
    #[default]
    Sim7020,
    Sim7028,
}

impl Chip {
    pub fn name(self) -> &'static str {
        match self {
            Self::Sim7020 => "sim7020",
            Self::Sim7028 => "sim7028",
        }
    }
}

enum Peer {
    Http,
    Mqtt(Mqtt),
}

struct Socket {
    peer: Peer,
    id: u8,
    pending_send: usize,
    request: Vec<u8>,
    response: VecDeque<u8>,
}

#[derive(Default)]
pub(super) struct Modem {
    pub chip: Chip,
    command: Vec<u8>,
    uart_reply: VecDeque<u8>,
    reply_at: Option<u64>,
    socket: Option<Socket>,
    rf_enabled: bool,
    commands: u64,
    requests: u64,
    rejected: u64,
    response_bytes: u64,
    mqtt_handshakes: u64,
    mqtt_subscriptions: u64,
    mqtt_publications: u64,
}

impl Modem {
    pub fn new(chip: Chip) -> Self { Self { chip, ..Self::default() } }

    pub fn publish(&mut self, message: &str) -> bool {
        let Some(Socket { peer: Peer::Mqtt(mqtt), response, .. }) = &mut self.socket else { return false; };
        if !mqtt.subscribed || message.is_empty() || message.len() > 64 || !message.bytes().all(|byte| matches!(byte, b' '..=b'~')) || response.len() > 1024 {
            return false;
        }
        response.extend([0x30, (2 + MQTT_TOPIC.len() + message.len()) as u8, 0, MQTT_TOPIC.len() as u8]);
        response.extend(MQTT_TOPIC);
        response.extend(message.bytes());
        self.mqtt_publications += 1;
        true
    }

    pub fn deadline(&self) -> Option<u64> { self.reply_at }

    pub fn transmit(&mut self, cycle: u64, route: UartRoute, byte: u8) {
        if !matches!(route.port, 1 | 2) || !route.transmits_on(TX) || !route.matches_baud(BAUD) { return; }
        let reply = if let Some(socket) = self.socket.as_mut().filter(|socket| socket.pending_send != 0) {
            socket.request.push(byte);
            socket.pending_send -= 1;
            if socket.pending_send != 0 { return; }
            let mut accepted = true;
            match &mut socket.peer {
                Peer::Http => {
                    if let Some(response) = http_response(&mut socket.request) {
                        self.requests += u64::from(response.starts_with("HTTP/1.1 200 "));
                        socket.response.extend(response.bytes());
                    }
                }
                Peer::Mqtt(mqtt) => {
                    let before = (mqtt.connected, mqtt.subscribed);
                    accepted = mqtt.consume(&mut socket.request, &mut socket.response);
                    self.mqtt_handshakes += u64::from(!before.0 && mqtt.connected);
                    self.mqtt_subscriptions += u64::from(!before.1 && mqtt.subscribed);
                }
            }
            match (self.chip, accepted) {
                (_, false) => "+CIPERROR: 4\r\n".into(),
                (Chip::Sim7020, true) => format!("{},SEND OK\r\n", socket.id),
                (Chip::Sim7028, true) => format!("+CIPSEND: {},0\r\n", socket.id),
            }
        } else {
            if byte != b'\n' {
                if self.command.len() < 256 { self.command.push(byte); }
                return;
            }
            let command = std::mem::take(&mut self.command);
            let Ok(command) = std::str::from_utf8(&command) else { return; };
            self.commands += 1;
            self.reply(command.trim_end_matches('\r'))
        };
        if self.uart_reply.len() + reply.len() <= 4096 {
            self.uart_reply.extend(reply.bytes());
            self.reply_at.get_or_insert(cycle.saturating_add(CHARACTER_CYCLES * 2));
        }
    }

    pub fn receive(&mut self, cycle: u64) -> Option<UartInput> {
        let at = self.reply_at?;
        if cycle < at { return None; }
        let available = ((cycle - at) / CHARACTER_CYCLES + 1) as usize;
        let count = available.min(self.uart_reply.len());
        let bytes = self.uart_reply.drain(..count).collect();
        self.reply_at = (!self.uart_reply.is_empty()).then(|| at.saturating_add(count as u64 * CHARACTER_CYCLES));
        Some(UartInput::new(RX, BAUD, bytes))
    }

    fn reply(&mut self, command: &str) -> String {
        let reply = match command {
            "AT" | "ATE0" => OK,
            "AT+CRESET" | "AT+CFUN=0" => { self.rf_enabled = false; self.socket = None; OK }
            "AT+CFUN=1" => { self.rf_enabled = true; OK }
            "AT+CPIN?" => "+CPIN: READY\r\nOK\r\n",
            "AT+CSQ" => "+CSQ: 20,0\r\nOK\r\n",
            "AT*MCGDEFCONT=\"IP\",\"cmnbiot\"" if !self.rf_enabled => OK,
            "AT+CREG?" if self.chip == Chip::Sim7028 => "+CREG: 0,1\r\nOK\r\n",
            "AT+CEREG?" if self.chip == Chip::Sim7028 => "+CEREG: 0,1\r\nOK\r\n",
            "AT+CPSI?" | "AT+NETOPEN" if self.chip == Chip::Sim7028 => OK,
            "AT+CGREG?" => "+CGREG: 0,1\r\nOK\r\n",
            "AT+CGATT?" => if self.rf_enabled { "+CGATT: 1\r\nOK\r\n" } else { "+CGATT: 0\r\nOK\r\n" },
            "AT+CGACT?" => "+CGACT: 1,1\r\nOK\r\n",
            "AT+COPS?" => "+COPS: 0,0,\"Virtual NB-IoT\",9\r\nOK\r\n",
            "AT+CGCONTRDP" | "AT+CGCONTRDP=" | "AT+CGCONTRDP=0" | "AT+CGCONTRDP=1" if self.rf_enabled =>
                "+CGCONTRDP: 1,5,\"CMNBIOT\",\"192.0.2.15.255.255.255.0\",\"192.0.2.1\",\"192.0.2.53\",\"\",\r\nOK\r\n",
            "AT+CIFSR" if self.rf_enabled => "\"192.0.2.15\"\r\n",
            "AT+CIPRXGET=1" | "AT+CIPMUX=1" | "AT+CSTT=\"CMNBIOT\"" | "AT+CIICR" => OK,
            "AT+CDNSGIP=httpbin.org" if self.rf_enabled =>
                return format!("+CDNSGIP: 1,\"{HTTP_HOST}\",\"{HTTP_ADDRESS}\"\r\n"),
            "AT+CDNSGIP=mqtt.m5stack.com" if self.rf_enabled =>
                return format!("+CDNSGIP: 1,\"{MQTT_HOST}\",\"{MQTT_ADDRESS}\"\r\n"),
            _ => return self.socket_command(command),
        };
        reply.into()
    }

    fn socket_command(&mut self, command: &str) -> String {
        let Some((name, args)) = command.split_once('=') else { return ERROR.into(); };
        let args: Vec<&str> = args.split(',').map(|arg| arg.trim_matches('"')).collect();
        match (name, args.as_slice()) {
            ("AT+CIPSTART" | "AT+CIPOPEN", [id, "TCP", address, port]) if self.rf_enabled => {
                let Ok(id @ (0 | 1)) = id.parse::<u8>() else { return ERROR.into(); };
                if self.socket.is_some() { return ERROR.into(); }
                let peer = match (*address, *port) {
                    (HTTP_ADDRESS, "80") => Peer::Http,
                    (MQTT_ADDRESS, "1883") => Peer::Mqtt(Mqtt::default()),
                    _ => { self.rejected += 1; return ERROR.into(); }
                };
                let response = match (self.chip, name) {
                    (Chip::Sim7020, "AT+CIPSTART") => format!("{id},CONNECT OK\r\n"),
                    (Chip::Sim7028, "AT+CIPOPEN") => format!("+CIPOPEN: {id},0\r\n"),
                    _ => return ERROR.into(),
                };
                self.socket = Some(Socket { peer, id, pending_send: 0, request: Vec::new(), response: VecDeque::new() });
                return response;
            }
            ("AT+CIPSTART" | "AT+CIPOPEN" | "AT+CDNSGIP", _) => {
                self.rejected += 1;
                return ERROR.into();
            }
            _ => {}
        }
        let Some(socket) = &mut self.socket else { return ERROR.into(); };
        let id_matches = |id: &str| id.parse::<u8>().ok() == Some(socket.id);
        match (name, args.as_slice()) {
            ("AT+CIPSEND", [id, len]) if id_matches(id) => {
                let Ok(len @ 1..=1500) = len.parse::<usize>() else { return ERROR.into(); };
                if socket.request.len() + len > 4096 || socket.response.len() > 2048 { return ERROR.into(); }
                socket.pending_send = len;
                ">".into()
            }
            ("AT+CIPRXGET", ["4", id]) if id_matches(id) => {
                format!("+CIPRXGET: 4,{id},{}\r\nOK\r\n", socket.response.len())
            }
            ("AT+CIPRXGET", ["3", id, len]) if id_matches(id) => {
                let Ok(count) = len.parse::<usize>() else { return ERROR.into(); };
                let count = count.min(socket.response.len());
                let mut response = format!("+CIPRXGET: 3,{id},{count},{}\r\n", socket.response.len() - count);
                if self.chip == Chip::Sim7028 { response.push_str("\r\n"); }
                for byte in socket.response.drain(..count) { let _ = write!(response, "{byte:02X}"); }
                self.response_bytes += count as u64;
                response.push_str("\r\nOK\r\n");
                response
            }
            ("AT+CIPCLOSE", [id]) if id_matches(id) => {
                self.socket = None;
                match self.chip {
                    Chip::Sim7020 => format!("{id},CLOSE OK\r\n"),
                    Chip::Sim7028 => format!("+CIPCLOSE: {id},0\r\n"),
                }
            }
            _ => ERROR.into(),
        }
    }

    pub fn state(&self) -> Json {
        let subscribed = matches!(&self.socket, Some(Socket { peer: Peer::Mqtt(mqtt), .. }) if mqtt.subscribed);
        Json::object([
            ("commands", Json::counter(self.commands)),
            ("http-requests", Json::counter(self.requests)),
            ("returned-bytes", Json::counter(self.response_bytes)),
            ("refused-destinations", Json::counter(self.rejected)),
            ("mqtt-handshakes", Json::counter(self.mqtt_handshakes)),
            ("mqtt-subscriptions", Json::counter(self.mqtt_subscriptions)),
            ("mqtt-listening", Json::Bool(subscribed)),
            ("mqtt-publications", Json::counter(self.mqtt_publications)),
        ])
    }
}

#[derive(Default)]
struct Mqtt {
    connected: bool,
    subscribed: bool,
}

impl Mqtt {
    fn consume(&mut self, input: &mut Vec<u8>, output: &mut VecDeque<u8>) -> bool {
        while let [header, size, ..] = input.as_slice() {
            let length = (*size & 0x7f) as usize;
            if *size >= 128 {
                input.clear();
                return false;
            }
            let end = 2 + length;
            let Some(body) = input.get(2..end) else { break; };
            match (*header, body) {
                (0x10, [0, 4, b'M', b'Q', b'T', b'T', 4, _, _, _, _, _, ..]) if !self.connected => {
                    self.connected = true;
                    output.extend([0x20, 2, 0, 0]);
                }
                (0x82, [hi, lo, 0, topic_len, topic @ .., 0]) if self.connected
                    && (*hi != 0 || *lo != 0) && *topic_len as usize == topic.len()
                    && topic == MQTT_TOPIC =>
                {
                    self.subscribed = true;
                    output.extend([0x90, 3, *hi, *lo, 0]);
                }
                (0xc0, []) if self.connected => output.extend([0xd0, 0]),
                (0xe0, []) if self.connected => {
                    self.connected = false;
                    self.subscribed = false;
                }
                _ => {
                    input.clear();
                    return false;
                }
            }
            input.drain(..end);
        }
        true
    }
}

fn http_response(request: &mut Vec<u8>) -> Option<String> {
    let text = std::str::from_utf8(request).ok()?;
    let (headers, body) = text.split_once("\r\n\r\n")?;
    let mut lines = headers.split("\r\n");
    let request_line = lines.next()?;
    let fields: Vec<_> = lines.filter_map(|line| line.split_once(':')).collect();
    let value = |name: &str| fields.iter().find(|(field, _)| field.eq_ignore_ascii_case(name)).map(|(_, value)| value.trim());
    let length = value("content-length")?.parse::<usize>().ok()?;
    if body.len() < length { return None; }
    let valid_host = matches!(value("host"), Some("httpbin.org" | "httpbin.org:80"));
    let valid_method = matches!(request_line, "POST /post HTTP/1.0" | "POST /post HTTP/1.1");
    let value = body.get(..length).and_then(|input| parse_json(input).ok());
    let (status, data) = match (valid_host, valid_method, value) {
        (true, true, Some(value)) => ("200 OK", Json::object([("json", value)])),
        _ => ("400 Bad Request", Json::object([("error", Json::Str("Unsupported fixture request".into()))])),
    };
    request.clear();
    let data = data.encode();
    Some(format!("HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{data}", data.len()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mqtt_waits_for_a_complete_subscription_and_refuses_other_topics() {
        let mut mqtt = Mqtt::default();
        let mut input = vec![0x10, 12, 0, 4, b'M', b'Q', b'T', b'T', 4, 2, 0, 0, 0, 0];
        let mut output = VecDeque::new();
        assert!(mqtt.consume(&mut input, &mut output));
        assert_eq!(output.drain(..).collect::<Vec<_>>(), [0x20, 2, 0, 0]);
        input.extend([0x82, 5 + MQTT_TOPIC.len() as u8, 0, 1, 0, MQTT_TOPIC.len() as u8]);
        input.extend(MQTT_TOPIC);
        assert!(mqtt.consume(&mut input, &mut output));
        assert!(!mqtt.subscribed && output.is_empty());
        input.push(0);
        assert!(mqtt.consume(&mut input, &mut output));
        assert!(mqtt.subscribed);
        assert_eq!(output.drain(..).collect::<Vec<_>>(), [0x90, 3, 0, 1, 0]);

        input.extend([0x82, 6, 0, 2, 0, 1, b'x', 0]);
        assert!(!mqtt.consume(&mut input, &mut output));
        assert!(input.is_empty() && output.is_empty());
    }
}
