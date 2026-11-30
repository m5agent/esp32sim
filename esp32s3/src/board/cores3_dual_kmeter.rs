//! CoreS3 MBUS fixture for the official UIFlow2 Dual Kmeter example.
//! Register map: m5stack/uiflow-micropython a61a294, m5stack/libs/module/dual_kmeter.py.
//! The example reads signed little-endian centi-Celsius and the data-ready register.

use esp_periph::i2c::I2cDevice;
use esp_soc::json::Json;

pub(super) struct DualKmeter {
    temperature: i32,
    snapshot: [u8; 4],
    register: u8,
    awaiting_register: bool,
    transactions: u64,
    read_bytes: u64,
}

impl Default for DualKmeter {
    fn default() -> Self {
        Self { temperature: 2350, snapshot: [0; 4], register: 0, awaiting_register: false, transactions: 0, read_bytes: 0 }
    }
}

impl DualKmeter {
    pub const ADDRESS: u8 = 0x11;

    pub fn set_temperature(&mut self, value: &str) -> bool {
        let Ok(sample) = value.parse::<i32>() else { return false; };
        if !(-20_000..=135_000).contains(&sample) { return false; }
        self.temperature = sample;
        true
    }

    pub fn state(&self) -> Json {
        Json::object([("temperature-centi-c", Json::Int(self.temperature.into())),
                      ("transactions", Json::counter(self.transactions)),
                      ("read-bytes", Json::counter(self.read_bytes))])
    }
}

impl I2cDevice for DualKmeter {
    fn start(&mut self, read: bool) -> bool {
        self.transactions += 1;
        self.awaiting_register = !read;
        if read { self.snapshot = self.temperature.to_le_bytes(); }
        true
    }

    fn write(&mut self, value: u8) -> bool {
        if !self.awaiting_register { return false; }
        self.awaiting_register = false;
        self.register = value;
        true
    }

    fn read(&mut self) -> u8 {
        let byte = match self.register {
            0..=3 => self.snapshot[usize::from(self.register)],
            0x30 => 0,
            _ => 0xff,
        };
        self.register = self.register.wrapping_add(1);
        self.read_bytes += 1;
        byte
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_repeated_start_latches_the_signed_sample_until_the_next_read() {
        let mut meter = DualKmeter::default();
        assert!(meter.set_temperature("-1234"));
        assert!(!meter.set_temperature("135001"));
        assert!(meter.start(false));
        assert!(meter.write(0));
        assert!(!meter.write(1));
        assert!(meter.start(true));
        assert!(meter.set_temperature("8765"));
        assert_eq!(i32::from_le_bytes(std::array::from_fn(|_| meter.read())), -1234);
        assert!(meter.start(false));
        assert!(meter.write(0));
        assert!(meter.start(true));
        assert_eq!(i32::from_le_bytes(std::array::from_fn(|_| meter.read())), 8765);
        assert!(meter.start(false));
        assert!(meter.write(0x30));
        assert!(meter.start(true));
        assert_eq!(meter.read(), 0);
    }
}
