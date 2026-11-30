//! HX711 digital interface at the nominal 10-sample/s RATE setting.
use crate::json::Json;

pub struct Hx711 {
    conversion_cycles: u64,
    requested: i32,
    sample: i32,
    clock: bool,
    data: bool,
    pulses: u8,
    ready_at: Option<u64>,
    conversions: u64,
    last_sample: Option<i32>,
}

impl Hx711 {
    pub fn new(cpu_hz: u64) -> Self {
        Self {
            conversion_cycles: cpu_hz / 10,
            requested: 0,
            sample: 0,
            clock: false,
            data: false,
            pulses: 0,
            ready_at: None,
            conversions: 0,
            last_sample: None,
        }
    }

    pub fn set_sample(&mut self, raw: i32) -> bool {
        if !(-8_388_608..=8_388_607).contains(&raw) {
            return false;
        }
        self.requested = raw;
        true
    }

    pub fn data(&self) -> bool { self.data }

    pub fn deadline(&self) -> Option<u64> { self.ready_at }

    pub fn advance(&mut self, cycle: u64) -> Option<bool> {
        if self.ready_at.is_none_or(|due| cycle < due) { return None; }
        self.ready_at = None;
        self.pulses = 0;
        self.set_data(false)
    }

    pub fn clock(&mut self, cycle: u64, drive: Option<bool>) -> Option<bool> {
        let Some(clock) = drive else {
            self.clock = false;
            return None;
        };
        let rising = clock && !self.clock;
        self.clock = clock;
        if !rising { return None; }
        if self.pulses == 0 { self.sample = self.requested; }
        if self.pulses < 27 { self.pulses += 1; }
        match self.pulses {
            1..=24 => self.set_data((self.sample as u32 >> (24 - self.pulses)) & 1 != 0),
            25 if self.ready_at.is_none() => {
                self.conversions += 1;
                self.last_sample = Some(self.sample);
                self.ready_at = Some(cycle.saturating_add(self.conversion_cycles));
                self.set_data(true)
            }
            _ => None,
        }
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("raw-setpoint", Json::Int(self.requested.into())),
            ("last-transferred", self.last_sample.map_or(Json::Null, |raw| Json::Int(raw.into()))),
            ("conversions", Json::counter(self.conversions)),
            ("data-high", Json::Bool(self.data)),
        ])
    }

    fn set_data(&mut self, high: bool) -> Option<bool> {
        let changed = self.data != high;
        self.data = high;
        changed.then_some(high)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn serial_word_is_stable_and_ready_waits_for_the_next_conversion() {
        let mut adc = Hx711::new(240_000_000);
        assert!(!adc.data());
        assert!(adc.set_sample(-2));
        assert!(!adc.set_sample(8_388_608));
        let mut word = 0;
        for bit in 0..24 {
            adc.clock(bit * 480, Some(true));
            adc.clock(bit * 480 + 240, Some(false));
            word = word << 1 | u32::from(adc.data());
            if bit == 7 { assert!(adc.set_sample(50)); }
        }
        assert_eq!(word, 0xff_ff_fe);
        assert_eq!(adc.clock(24 * 480, Some(true)), Some(true));
        let due = adc.deadline().unwrap();
        assert_eq!(due - 24 * 480, 24_000_000);
        assert_eq!(adc.advance(due - 1), None);
        assert_eq!(adc.advance(due), Some(false));
        assert_eq!(adc.last_sample, Some(-2));
        assert_eq!(adc.pulses, 0);
    }
}
