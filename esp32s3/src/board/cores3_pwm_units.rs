//! CoreS3 Grove PWM peripherals observe the LEDC signal routed to a pad.

use esp_soc::json::Json;

use crate::periph::CPU_HZ;

#[derive(Clone, Copy)]
pub(super) enum Kind {
    Servo180,
    Servo360,
    Catch,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Self::Servo180 => "servo180",
            Self::Servo360 => "servo360",
            Self::Catch => "catch-unit",
        }
    }

    fn pin(self) -> u8 {
        match self {
            Self::Servo180 | Self::Catch => 9, // Port B output.
            Self::Servo360 => 2, // Port A output.
        }
    }
}

pub(super) struct PwmUnit {
    pub kind: Kind,
    signal: Option<(f64, u32)>,
    last_active: Option<(f64, u32)>,
    active_since: Option<u64>,
    last_burst: Option<u64>,
    changes: u64,
}

impl PwmUnit {
    pub fn new(kind: Kind) -> Self {
        Self { kind, signal: None, last_active: None, active_since: None, last_burst: None, changes: 0 }
    }

    pub fn observe(&mut self, cycle: u64, pwm: &dyn Fn(u8) -> Option<(f64, u32)>) {
        let signal = pwm(self.kind.pin()).filter(|&(hz, duty)| hz.is_finite() && hz > 0.0 && duty != 0);
        if self.signal == signal {
            return;
        }
        self.signal = signal;
        self.changes = self.changes.saturating_add(1);
        if signal.is_some() {
            self.last_active = signal;
            self.active_since.get_or_insert(cycle);
        } else if let Some(since) = self.active_since.take() {
            self.last_burst = Some(cycle.saturating_sub(since));
        }
    }

    pub fn state(&self) -> Json {
        let frequency = |value: Option<(f64, u32)>| value.map_or(Json::Null, |(hz, _)| Json::Float(hz));
        let high_us = |value: Option<(f64, u32)>| value.map_or(Json::Null, |(hz, duty)|
            Json::Float(1_000_000.0 * f64::from(duty) / (65535.0 * hz)));
        Json::object([
            ("pin", Json::Int(self.kind.pin().into())),
            ("frequency-hz", frequency(self.signal)),
            ("high-time-us", high_us(self.signal)),
            ("last-frequency-hz", frequency(self.last_active)),
            ("last-high-time-us", high_us(self.last_active)),
            ("last-burst-ms", self.last_burst.map_or(Json::Null, |cycles| Json::Float(cycles as f64 * 1000.0 / CPU_HZ as f64))),
            ("changes", Json::counter(self.changes)),
        ])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn observation_tracks_the_routed_signal_and_virtual_burst() {
        let mut unit = PwmUnit::new(Kind::Servo180);
        unit.observe(0, &|_| Some((4000.0, 0)));
        unit.observe(100, &|pin| (pin == 9).then_some((4000.0, 32767)));
        unit.observe(100 + CPU_HZ / 20, &|_| None);
        assert_eq!(unit.changes, 2);
        assert_eq!(unit.last_active, Some((4000.0, 32767)));
        assert_eq!(unit.last_burst, Some(CPU_HZ / 20));
        assert!(unit.signal.is_none());
    }
}
