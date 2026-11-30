//! Cardputer-ADV EXT bus pinout from UIFlow2 release/2.5.3
//! m5stack/libs/cap/{lora868,cc1101}.py.
use std::{cell::Cell, fmt::Write, io, rc::Rc};

use esp_soc::devices::radio_peer::{RadioPeer, CC1101, SX1262, SX1276};
use esp_soc::board::{BoardEdge, SpiPins};
use esp_soc::devices::{cc1101::Cc1101, st25r3916::St25r3916, sx1262::Sx1262, sx1276::Sx1276};
use esp_soc::json::Json;
use esp_soc::pins::PinRoutes;
use esp_soc::uart::UartInput;

use crate::periph::CPU_HZ;

const NFC_CS: u8 = 6;
const NFC_IRQ: u8 = 4;

struct RadioWiring {
    spi_clock: u8,
    spi_mosi: u8,
    spi_miso: u8,
    select: u8,
    reset_or_power: Option<u8>,
    signal_0: u8,
    signal_1: u8,
    other_selects: u64,
}

const ADV: RadioWiring = RadioWiring {
    spi_clock: 40, spi_mosi: 14, spi_miso: 39, select: 5,
    reset_or_power: Some(3), signal_0: 15, signal_1: NFC_IRQ, other_selects: 1 << 12,
};
const CORES3: RadioWiring = RadioWiring {
    spi_clock: 36, spi_mosi: 37, spi_miso: 35, select: 5,
    reset_or_power: None, signal_0: 7, signal_1: 10, other_selects: (1 << 3) | (1 << 4),
};

#[derive(Clone, Copy)]
pub(super) enum CoreS3Radio { Cc1101, LoRa868V12, LoRa1262, LoRa868Sx1276 }
const GPS_RX: u8 = 15;
const GPS_BAUD: u32 = 115_200;
const GPS_BYTE_CYCLES: u64 = (CPU_HZ * 10).div_ceil(GPS_BAUD as u64);
// M5IOE1 names its pins G1–G14; G1 is bit zero of the GPIO registers.
const MODULE_RESET: u16 = 1 << (2 - 1);
const MODULE_SWITCH: u16 = 1 << (3 - 1);
const MODULE_POWER: u16 = 1 << (5 - 1);
const US: u64 = CPU_HZ / 1_000_000;
const MS: u64 = CPU_HZ / 1_000;

enum Radio {
    LoRa(Box<Sx1262>),
    LoRa1276(Box<Sx1276>),
    SubGhz(Cc1101),
}

#[derive(Default)]
pub(super) struct WebRadioPeer {
    epoch: u64,
    frame_hex: String,
}

impl WebRadioPeer {
    fn reset(&mut self) {
        self.epoch = self.epoch.saturating_add(1);
        self.frame_hex.clear();
    }

    pub fn capture(&mut self, kind: u8, channel: [u8; 10], payload: &[u8]) {
        self.frame_hex.clear();
        for byte in std::iter::once(kind).chain(channel).chain(payload.iter().copied()) {
            write!(&mut self.frame_hex, "{byte:02x}").expect("formatting into a string");
        }
    }

    pub fn state(&self, sequence: u64, armed: bool) -> Json {
        Json::object([
            ("epoch", Json::counter(self.epoch)),
            ("armed", Json::Bool(armed)),
            ("sequence", Json::counter(sequence)),
            ("frameHex", Json::Str(self.frame_hex.clone())),
        ])
    }
}

pub(super) struct Cap {
    wiring: RadioWiring,
    expander: Option<Rc<Cell<u16>>>,
    name: &'static str,
    radio: Radio,
    nfc: Option<St25r3916>,
    peer: Option<RadioPeer>,
    web_peer: Option<WebRadioPeer>,
    gps: Option<(u64, std::vec::IntoIter<u8>)>,
    selected: u64,
    powered: bool,
    reset: bool,
    driven: u64,
    spi_bytes: u64,
    tx: u64,
    linked_tx: u64,
    rx: u64,
    gps_bytes: u64,
}

impl Cap {
    pub fn new(name: &str, ports: Option<(u16, u16)>) -> Result<Self, String> {
        let (name, radio, nfc) = match name {
            "lora1262" => ("lora1262", Radio::LoRa(Box::default()), None),
            "lora868" => ("lora868", Radio::LoRa(Box::default()), None),
            "cc1101" => ("cc1101", Radio::SubGhz(Cc1101::default()), Some(St25r3916::default())),
            _ => return Err(format!("--cap {name}: expected lora1262, lora868 or cc1101")),
        };
        let peer = ports.map(|ports| RadioPeer::connect(ports, US))
            .transpose().map_err(|err| format!("--cap-peer: {err}"))?;
        let mut cap = Self::attached(name, radio, nfc, ADV, peer);
        if cap.uses_uart() {
            cap.wiring.signal_0 = 6; // BUSY on ADV LoRa CAPs
            cap.wiring.signal_1 = 4; // DIO1
        }
        Ok(cap)
    }

    fn attached(name: &'static str, radio: Radio, nfc: Option<St25r3916>, wiring: RadioWiring, peer: Option<RadioPeer>) -> Self {
        Self { name, radio, nfc, peer, web_peer: None, gps: None, selected: 0,
            powered: wiring.reset_or_power.is_none(), wiring, expander: None, reset: false, driven: 0, spi_bytes: 0,
            tx: 0, linked_tx: 0, rx: 0, gps_bytes: 0 }
    }

    pub fn with_cores3_wiring(kind: CoreS3Radio, expander: Option<Rc<Cell<u16>>>) -> Self {
        // CoreS3 M-Bus routes from UIFlow2 v2.5.3 module/mbus.py and the
        // official CC1101 and LoRa868 V1.2 example's constructor pins.
        let (name, radio, wiring) = match kind {
            CoreS3Radio::Cc1101 => ("cc1101", Radio::SubGhz(Cc1101::default()), CORES3),
            CoreS3Radio::LoRa868V12 => ("lora868", Radio::LoRa(Box::default()), RadioWiring {
                select: 1, reset_or_power: Some(5), signal_0: 2, signal_1: 10, ..CORES3
            }),
            CoreS3Radio::LoRa868Sx1276 => ("lora868-sx1276", Radio::LoRa1276(Box::default()), RadioWiring {
                select: 0, reset_or_power: Some(5), signal_1: 10, ..CORES3
            }),
            CoreS3Radio::LoRa1262 => ("lora1262", Radio::LoRa(Box::default()), RadioWiring {
                select: 0, signal_0: 2, signal_1: 14, ..CORES3
            }),
        };
        let mut module = Self::attached(name, radio, None, wiring, None);
        module.expander = expander;
        module.enable_web_peer();
        module
    }
    pub fn enable_web_peer(&mut self) { self.web_peer = Some(WebRadioPeer::default()); }
    pub fn has_web_peer(&self) -> bool { self.web_peer.is_some() }
    pub fn uses_uart(&self) -> bool { matches!(self.radio, Radio::LoRa(_)) }
    fn has_lora_reset(&self) -> bool { matches!(self.radio, Radio::LoRa(_) | Radio::LoRa1276(_)) }
    fn active(&self) -> bool {
        let module_connected = self.expander.as_ref().is_none_or(|output| {
            output.get() & (MODULE_POWER | MODULE_SWITCH) == MODULE_POWER | MODULE_SWITCH
        });
        module_connected && if self.has_lora_reset() { !self.reset } else { self.powered }
    }
    fn set_lora_reset(&mut self, now: u64, reset: bool) {
        if reset == self.reset { return; }
        match &mut self.radio {
            Radio::LoRa(radio) => radio.reset(now),
            Radio::LoRa1276(radio) => **radio = Sx1276::default(),
            Radio::SubGhz(_) => {},
        }
        if let Some(peer) = &mut self.web_peer { peer.reset(); }
        self.reset = reset;
    }
    fn sync_expander(&mut self, now: u64) {
        if let Some(output) = &self.expander {
            let reset_or_off = output.get() & (MODULE_RESET | MODULE_POWER) != MODULE_RESET | MODULE_POWER;
            self.set_lora_reset(now, reset_or_off);
        }
    }
    pub fn gpio(&mut self, now: u64, routes: &PinRoutes<'_>) {
        let reset_or_power = self.wiring.reset_or_power.and_then(|pin| routes.software_pad_output(pin));
        let selected = [self.wiring.select, NFC_CS].into_iter().filter(|&pin| routes.software_pad_output(pin) == Some(false))
            .fold(0, |mask, pin| mask | 1 << pin);
        let deselected = self.selected & !selected;
        self.selected = selected;
        if self.expander.is_some() { self.sync_expander(now); }
        else if self.has_lora_reset() { self.set_lora_reset(now, reset_or_power == Some(false)); }
        match &mut self.radio {
            Radio::LoRa(radio) => {
                if !self.reset && deselected & (1 << self.wiring.select) != 0 { radio.deselect(now, US); }
            }
            Radio::LoRa1276(radio) => {
                if !self.reset && deselected & (1 << self.wiring.select) != 0 { radio.deselect(); }
            }
            Radio::SubGhz(radio) => {
                let power = self.wiring.reset_or_power.is_none() || reset_or_power == Some(true);
                if power != self.powered {
                    *radio = Cc1101::default();
                    if let Some(peer) = &mut self.web_peer { peer.reset(); }
                    if let Some(nfc) = &mut self.nfc { nfc.reset(); }
                }
                self.powered = power;
                if deselected & (1 << self.wiring.select) != 0 { radio.deselect(); }
                if deselected & (1 << NFC_CS) != 0 {
                    if let Some(nfc) = &mut self.nfc { nfc.deselect(); }
                }
            }
        }
    }
    pub fn spi(&mut self, now: u64, pins: SpiPins, tx: &[u8], rx_len: usize) -> Option<Vec<u8>> {
        let nfc_mask = if self.nfc.is_some() { 1 << NFC_CS } else { 0 };
        let sel = pins.cs & ((1 << self.wiring.select) | nfc_mask);
        if pins.sclk & (1 << self.wiring.spi_clock) == 0 || sel == 0 { return None; }
        let mut rx = vec![0xff; rx_len];
        self.sync_expander(now);
        if !self.active() || sel.count_ones() != 1 || pins.cs & self.wiring.other_selects != 0 { return Some(rx); }
        let clocked = tx.len().max(rx_len);
        self.spi_bytes += clocked as u64;
        for i in 0..clocked {
            let input = if pins.mosi & (1 << self.wiring.spi_mosi) != 0 { tx.get(i).copied().unwrap_or(0xff) } else { 0xff };
            let out = if sel == 1 << NFC_CS {
                self.nfc.as_mut().map_or(0xff, |nfc| nfc.exchange(input, now, US))
            } else {
                match &mut self.radio {
                    Radio::LoRa(radio) => radio.exchange(input),
                    Radio::LoRa1276(radio) => radio.exchange(input, now, MS),
                    Radio::SubGhz(radio) => radio.exchange(input, now, MS),
                }
            };
            if pins.miso == Some(self.wiring.spi_miso) {
                if let Some(byte) = rx.get_mut(i) { *byte = out; }
            }
        }
        // Hardware CS is released at the end of the hardware transfer. The
        // UIFlow2 drivers use software CS and can split commands across transfers.
        if self.selected & sel == 0 {
            match &mut self.radio {
                Radio::LoRa(radio) => radio.deselect(now, US),
                Radio::LoRa1276(radio) => radio.deselect(),
                Radio::SubGhz(radio) if sel == 1 << self.wiring.select => radio.deselect(),
                _ => if let Some(nfc) = &mut self.nfc { nfc.deselect(); },
            }
        }
        Some(rx)
    }
    fn air_channel(&self) -> (u8, [u8; 10]) {
        match &self.radio {
            Radio::LoRa(radio) => (SX1262, radio.channel()),
            Radio::LoRa1276(radio) => (SX1276, radio.channel()),
            Radio::SubGhz(radio) => (CC1101, radio.channel()),
        }
    }
    pub fn deadline(&self, now: u64) -> Option<u64> {
        let radio = match &self.radio {
            Radio::LoRa(radio) => radio.deadline(now),
            Radio::LoRa1276(radio) => radio.deadline(),
            Radio::SubGhz(radio) => radio.deadline(),
        };
        radio.into_iter().chain(self.nfc.as_ref().and_then(St25r3916::deadline))
            .chain(self.peer.as_ref().and_then(RadioPeer::deadline)).chain(self.gps.as_ref().map(|(due, _)| *due)).min()
    }
    pub fn advance(&mut self, now: u64) {
        self.sync_expander(now);
        if let Some(nfc) = &mut self.nfc { nfc.advance(now); }
        let tx = match &mut self.radio {
            Radio::LoRa(radio) => radio.advance(now),
            Radio::LoRa1276(radio) => radio.advance(now),
            Radio::SubGhz(radio) => radio.advance(now),
        };
        self.tx += u64::from(tx.is_some());
        if self.peer.is_none() && self.web_peer.is_none() { return; }
        let (kind, channel) = self.air_channel();
        if let (Some(peer), Some(payload)) = (&mut self.web_peer, &tx) {
            peer.capture(kind, channel, payload);
        }
        let active = self.active();
        let Some(peer) = &mut self.peer else { return; };
        if let Some(payload) = tx {
            self.linked_tx += u64::from(peer.transmit(now, kind, channel, &payload));
        }
        for frame in peer.advance(now) {
            let Some(data) = frame.matching(kind, channel).filter(|_| active) else { continue; };
            if match &mut self.radio {
                Radio::LoRa(radio) => radio.receive(data),
                Radio::LoRa1276(radio) => radio.receive(data),
                Radio::SubGhz(radio) => radio.receive(data),
            } { self.rx += 1; }
        }
    }
    pub fn web_state(&self) -> Option<Json> {
        let peer = self.web_peer.as_ref()?;
        let armed = self.active() && match &self.radio {
            Radio::LoRa(radio) => radio.receiver_armed(),
            Radio::LoRa1276(radio) => radio.receiver_armed(),
            Radio::SubGhz(radio) => radio.receiver_armed(),
        };
        Some(peer.state(self.tx, armed))
    }

    fn receive_web_frame(&mut self, hex: &str) -> bool {
        const HEADER: usize = 11;
        if self.web_peer.is_none() || !self.active() || !hex.is_ascii()
            || !(2 * HEADER..=2 * (HEADER + 255)).contains(&hex.len()) || !hex.len().is_multiple_of(2) {
            return false;
        }
        let bytes: Result<Vec<_>, _> = (0..hex.len()).step_by(2)
            .map(|offset| u8::from_str_radix(&hex[offset..offset+2], 16)).collect();
        let Ok(bytes) = bytes else { return false; };
        let (kind, channel) = self.air_channel();
        if bytes[0] != kind || bytes[1..HEADER] != channel { return false; }
        let data = &bytes[HEADER..];
        let received = match &mut self.radio {
            Radio::LoRa(radio) => radio.receive(data),
            Radio::LoRa1276(radio) => radio.receive(data),
            Radio::SubGhz(radio) => radio.receive(data),
        };
        self.rx += u64::from(received);
        received
    }

    pub fn finish_radio_peer(&mut self) -> io::Result<()> {
        self.peer.as_mut().map_or(Ok(()), RadioPeer::finish)
    }
    pub fn levels(&self, now: u64) -> impl Iterator<Item = (u8, bool)> {
        let (first, second) = match &self.radio {
            Radio::LoRa(radio) => (Some(self.reset || radio.busy(now)), radio.dio1()),
            Radio::LoRa1276(radio) => (None, !self.reset && radio.dio0()),
            Radio::SubGhz(radio) => (Some(self.powered && radio.gdo0()),
                self.powered && self.nfc.as_ref().map_or_else(|| radio.gdo2(), St25r3916::irq)),
        };
        [first.map(|level| (self.wiring.signal_0, level)), Some((self.wiring.signal_1, second))].into_iter().flatten()
    }
    pub fn edges(&mut self, now: u64, edges: &mut Vec<BoardEdge>) {
        for (pin, level) in self.levels(now) {
            let mask = 1 << pin;
            if (self.driven & mask != 0) != level {
                self.driven ^= mask;
                edges.push(BoardEdge { cycle: now, pin, level });
            }
        }
    }
    pub fn uart_rx(&mut self, now: u64) -> Vec<UartInput> {
        let Some((due, bytes)) = &mut self.gps else { return Vec::new(); };
        if now < *due { return Vec::new(); }
        let count = ((now - *due) / GPS_BYTE_CYCLES + 1).min(64) as usize;
        let data: Vec<_> = bytes.take(count).collect();
        *due = due.saturating_add(data.len() as u64 * GPS_BYTE_CYCLES);
        self.gps_bytes += data.len() as u64;
        if bytes.as_slice().is_empty() { self.gps = None; }
        vec![UartInput::new(GPS_RX, GPS_BAUD, data)]
    }
    pub fn command(&mut self, now: u64, verb: &str, args: &[&str]) -> bool {
        match (verb, args) {
            ("cap-radio-frame", [packet]) => self.receive_web_frame(packet),
            ("cap-gps", [sentence]) if self.uses_uart() && self.gps.is_none() &&
                sentence.starts_with('$') && sentence.is_ascii() && sentence.len() <= 128 => {
                let mut data = sentence.as_bytes().to_vec();
                data.extend(b"\r\n");
                self.gps = Some((now.saturating_add(GPS_BYTE_CYCLES), data.into_iter()));
                true
            }
            ("cap-tag", [uid]) => {
                let Some(nfc) = &mut self.nfc else { return false; };
                let mut bytes = Vec::new();
                if *uid != "none" {
                    if !uid.is_ascii() || !matches!(uid.len(), 8 | 14) || uid.starts_with("88") { return false; }
                    for i in (0..uid.len()).step_by(2) {
                        let Ok(byte) = u8::from_str_radix(&uid[i..i + 2], 16) else { return false; };
                        bytes.push(byte);
                    }
                }
                nfc.set_tag(bytes);
                true
            }
            _ => false,
        }
    }
    pub fn report(&self) -> String {
        format!("[emu] CAP {}: {} SPI bytes, {} TX ({} peer), {} RX, {} GPS UART bytes, {} NFC selections",
                self.name, self.spi_bytes, self.tx, self.linked_tx, self.rx, self.gps_bytes,
                self.nfc.as_ref().map_or(0, |nfc| nfc.uid_reads))
    }
}

#[cfg(test)]
mod module_io_tests {
    use super::*;
    use esp_periph::i2c::{m5::M5ioe1, I2cDevice};

    #[test]
    fn cores3_lora1262_follows_the_expanders_g2_g3_and_g5() {
        let output = Rc::new(Cell::new(0));
        let mut expander = M5ioe1::new(Default::default(), 0).with_outputs(output.clone());
        let mut module = Cap::with_cores3_wiring(CoreS3Radio::LoRa1262, Some(output));
        let mut write = |register, value| {
            assert!(expander.start(false));
            assert!(expander.write(register));
            assert!(expander.write(value));
            expander.stop();
        };

        module.advance(0);
        assert!(!module.active());
        write(0x13, 0xe9); // Push-pull on G2, G3 and G5.
        write(0x03, 0x16);
        write(0x05, 0x16);
        module.advance(US);
        assert!(module.active());
        write(0x05, 0x14);
        module.advance(2 * US);
        assert!(!module.active());
        write(0x05, 0x16);
        module.advance(3 * US);
        assert!(module.active());
        write(0x05, 0x06);
        module.advance(4 * US);
        assert!(!module.active());
    }
}
