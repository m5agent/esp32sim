//! CoreS3 Port B Units on GPIO8 (input) and GPIO9 (output).

use esp_soc::{devices::ws2812::Ws2812Chain, json::Json};

use crate::periph::CPU_HZ;

pub(super) const INPUT: u8 = 8;
const RF433T_MAX_SYMBOLS: usize = 1 + 8 * (64 + 3);
pub(super) const OUTPUT: u8 = 9;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Kind {
    Key,
    Fader,
    Flashlight,
    Watering,
    Grove2Grove,
    Rf433t,
}

impl Kind {
    pub fn has_adc(self) -> bool {
        matches!(self, Self::Fader | Self::Watering | Self::Grove2Grove)
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Key => "key-unit",
            Self::Fader => "fader-unit",
            Self::Flashlight => "flashlight-unit",
            Self::Watering => "watering-unit",
            Self::Grove2Grove => "grove2grove-unit",
            Self::Rf433t => "rf433t-unit",
        }
    }
}

pub(super) struct PortBUnit {
    pub kind: Kind,
    pub pressed: bool,
    chain: Option<Ws2812Chain>,
    flash_start: Option<u64>,
    flash_cycles: Option<u64>,
    flashes: u64,
    radio_frames: u64,
    radio_symbols: usize,
    radio_tick_hz: u32,
    radio_payload: Vec<u8>,
}

impl PortBUnit {
    pub fn new(kind: Kind) -> Self {
        let count = match kind {
            Kind::Key => 1,
            Kind::Fader => 14,
            Kind::Flashlight | Kind::Watering | Kind::Grove2Grove | Kind::Rf433t => 0,
        };
        Self {
            kind, pressed: false,
            chain: (count != 0).then(|| Ws2812Chain::new(count).with_gpio_clock(CPU_HZ as u32)),
            flash_start: None, flash_cycles: None, flashes: 0,
            radio_frames: 0, radio_symbols: 0, radio_tick_hz: 0, radio_payload: Vec::new(),
        }
    }

    pub fn gpio(&mut self, cycle: u64, level: Option<bool>) {
        if let Some(chain) = &mut self.chain {
            chain.gpio_drive(cycle, level.is_some(), level.unwrap_or(false));
        } else if level == Some(true) {
            self.flash_start.get_or_insert(cycle);
        } else if let Some(start) = self.flash_start.take() {
            self.flash_cycles = Some(cycle.saturating_sub(start));
            self.flashes = self.flashes.saturating_add(1);
        }
    }

    pub fn rmt_frame(&mut self, pin: u8, bits: &[bool]) {
        if let Some(chain) = self.chain.as_mut().filter(|_| pin == OUTPUT) {
            chain.from_bits(bits);
        }
    }

    pub fn rmt_symbol_capture_limit(&self) -> usize {
        if self.kind == Kind::Rf433t { RF433T_MAX_SYMBOLS } else { 0 }
    }

    pub fn rmt_symbols(&mut self, pin: u8, hz: u32, symbols: &[u32]) {
        if self.kind == Kind::Rf433t && pin == OUTPUT {
            self.radio_symbols = symbols.len();
            self.radio_tick_hz = hz;
            if let Some(payload) = decode_rf433t(hz, symbols) {
                self.radio_frames += 1;
                self.radio_payload = payload;
            }
        }
    }

    pub fn deadline(&self) -> Option<u64> {
        self.chain.as_ref().and_then(Ws2812Chain::gpio_deadline)
    }

    pub fn advance(&mut self, cycle: u64) {
        if let Some(chain) = &mut self.chain { chain.advance_gpio(cycle); }
    }

    pub fn state(&self) -> Json {
        if let Some(chain) = &self.chain {
            return Json::object([
                ("pressed", Json::Bool(self.pressed)),
                ("led-frames", Json::counter(chain.updates)),
                ("leds", Json::Arr(chain.leds.iter().map(|rgb| Json::register_bytes(*rgb)).collect())),
            ]);
        }
        if self.kind == Kind::Rf433t {
            return Json::object([
                ("gpio", Json::Int(OUTPUT.into())),
                ("frames", Json::counter(self.radio_frames)),
                ("symbols", Json::counter(self.radio_symbols as u64)),
                ("tick-hz", Json::Int(self.radio_tick_hz.into())),
                ("payload", Json::register_bytes(self.radio_payload.iter().copied())),
            ]);
        }
        if self.kind.has_adc() {
            return Json::object([("output-high", Json::Bool(self.flash_start.is_some()))]);
        }
        Json::object([
            ("output-high", Json::Bool(self.flash_start.is_some())),
            ("flashes", Json::counter(self.flashes)),
            ("last-high-us", self.flash_cycles.map_or(Json::Null, |cycles|
                Json::counter(cycles / (CPU_HZ / 1_000_000)))),
        ])
    }
}

fn decode_rf433t(hz: u32, words: &[u32]) -> Option<Vec<u8>> {
    if hz == 0 { return None; }
    let words = words.strip_suffix(&[0]).unwrap_or(words);
    let (&sync, data) = words.split_first()?;
    if !(24..RF433T_MAX_SYMBOLS).contains(&data.len()) || data.len() % 8 != 0 {
        return None;
    }
    let pulse = |word: u32| {
        if word & 0x8000_8000 != 0x0000_8000 { return None; }
        let us = |ticks: u64| (ticks * 1_000_000 + u64::from(hz) / 2) / u64::from(hz);
        Some((us(u64::from(word & 0x7fff)), us(u64::from((word >> 16) & 0x7fff))))
    };
    if pulse(sync) != Some((9_000, 4_500)) { return None; }
    let mut bytes = Vec::with_capacity(data.len() / 8);
    for octet in data.as_chunks::<8>().0 {
        let mut byte = 0;
        for &symbol in octet {
            let bit = match pulse(symbol)? {
                (500, 500) => 0,
                (500, 1500) => 1,
                _ => return None,
            };
            byte = (byte << 1) | bit;
        }
        bytes.push(byte);
    }
    let [0xaa, length, payload @ .., 0xa0] = bytes.as_slice() else { return None; };
    (usize::from(*length) == payload.len()).then(|| payload.to_vec())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rf433t_checks_sync_levels_length_and_tail() {
        let symbol = |high: u32, low: u32| high | 0x8000 | (low << 16);
        let mut words = vec![symbol(9000, 4500)];
        for byte in [0xaa, 3, 0, 0, 2, 0xa0] {
            words.extend((0..8).rev().map(|bit| symbol(500, if byte & (1 << bit) == 0 { 500 } else { 1500 })));
        }
        assert_eq!(decode_rf433t(1_000_000, &words), Some(vec![0, 0, 2]));
        words[48] = symbol(500, 1500);
        assert_eq!(decode_rf433t(1_000_000, &words), None);
        words[48] = symbol(500, 500);
        words[0] ^= 0x8000;
        assert_eq!(decode_rf433t(1_000_000, &words), None);
    }
}
