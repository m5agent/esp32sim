//! CoreS3 Port B Units on GPIO8 (input) and GPIO9 (output).

use esp_soc::{devices::ws2812::Ws2812Chain, json::Json};

use crate::periph::CPU_HZ;

pub(super) const INPUT: u8 = 8;
pub(super) const OUTPUT: u8 = 9;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Kind {
    Key,
    Fader,
    Flashlight,
    Watering,
    Grove2Grove,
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
}

impl PortBUnit {
    pub fn new(kind: Kind) -> Self {
        let count = match kind {
            Kind::Key => 1,
            Kind::Fader => 14,
            Kind::Flashlight | Kind::Watering | Kind::Grove2Grove => 0,
        };
        Self {
            kind, pressed: false,
            chain: (count != 0).then(|| Ws2812Chain::new(count).with_gpio_clock(CPU_HZ as u32)),
            flash_start: None, flash_cycles: None, flashes: 0,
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
