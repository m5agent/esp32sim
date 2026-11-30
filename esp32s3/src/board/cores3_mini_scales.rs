//! Unit Mini Scales U177, measured through the CoreS3 Port A I²C controller.
use std::cell::RefCell;
use std::rc::Rc;

use esp_periph::i2c::{I2cDevice, Reg8Device};
use esp_soc::json::Json;

const ADC: usize = 0x00;
const WEIGHT: usize = 0x10;
const GAIN: usize = 0x40;
const RESET: usize = 0x50;
const AVERAGE: usize = 0x81;
const MAX_ADC: u32 = (1 << 24) - 1;
const INITIAL_ADC: u32 = 100_000;
const INITIAL_GAIN: f32 = 10.0;

/// Register formats follow UIFlow2's m5stack/libs/unit/miniscale.py.
/// The host supplies integer ADC samples. The modeled firmware converts them
/// to grams using the register written by the guest at the calibration step.
pub(super) struct MiniScales {
    device: Reg8Device,
    adc: u32,
    zero: u32,
    reads: u64,
}

impl Default for MiniScales {
    fn default() -> Self {
        let mut device = Reg8Device::new("Mini Scales U177", &[(0x20, 1), (0xfe, 4), (0xff, Self::ADDRESS)]);
        device.regs[GAIN..GAIN + 4].copy_from_slice(&INITIAL_GAIN.to_le_bytes());
        Self { device, adc: INITIAL_ADC, zero: INITIAL_ADC, reads: 0 }
    }
}

impl MiniScales {
    pub const ADDRESS: u8 = 0x26;

    pub fn sample(&mut self, adc: &str) -> bool {
        let Ok(adc) = adc.parse::<u32>() else { return false; };
        if adc > MAX_ADC { return false; }
        self.adc = adc;
        true
    }

    fn gain(&self) -> f32 {
        f32::from_le_bytes(self.device.regs[GAIN..GAIN + 4].try_into().unwrap())
    }

    fn weight(&self) -> f32 {
        let gain = self.gain();
        if !gain.is_finite() || gain.abs() < 0.001 { return 0.0; }
        (self.adc as f32 - self.zero as f32) / gain
    }

    fn sync(&mut self) {
        if self.device.regs[RESET] == 1 { self.zero = self.adc; }
        self.device.regs[RESET] = 0;
        let weight = self.weight();
        self.device.regs[ADC..ADC + 4].copy_from_slice(&self.adc.to_le_bytes());
        self.device.regs[WEIGHT..WEIGHT + 4].copy_from_slice(&weight.to_le_bytes());
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("adc", Json::Int(self.adc.into())),
            ("weight-mg", Json::Int((self.weight() * 1000.0).round() as i64)),
            ("gain-milli", Json::Int((self.gain() * 1000.0).round() as i64)),
            ("average", Json::Int(self.device.regs[AVERAGE].into())),
            ("read-bytes", Json::counter(self.reads)),
        ])
    }
}

pub(super) struct MiniScalesPort(pub Rc<RefCell<MiniScales>>);

impl I2cDevice for MiniScalesPort {
    fn pins(&self) -> Option<(u8, u8)> { Some((2, 1)) }
    fn start(&mut self, read: bool) -> bool {
        let mut unit = self.0.borrow_mut();
        if read { unit.sync(); }
        unit.device.start(read)
    }
    fn write(&mut self, byte: u8) -> bool { self.0.borrow_mut().device.write(byte) }
    fn read(&mut self) -> u8 {
        let mut unit = self.0.borrow_mut();
        unit.reads += 1;
        unit.device.read()
    }
    fn stop(&mut self) {
        let mut unit = self.0.borrow_mut();
        unit.sync();
        unit.device.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn calibration_register_changes_the_weight_response() {
        let unit = Rc::new(RefCell::new(MiniScales::default()));
        let mut port = MiniScalesPort(unit.clone());
        assert!(unit.borrow_mut().sample("102000"));
        assert!(!unit.borrow_mut().sample("16777216"));

        fn weight(port: &mut MiniScalesPort) -> f32 {
            port.start(false);
            port.write(WEIGHT as u8);
            port.start(true);
            let result = f32::from_le_bytes(std::array::from_fn(|_| port.read()));
            port.stop();
            result
        }
        assert_eq!(weight(&mut port), 200.0);

        port.start(false);
        port.write(GAIN as u8);
        for byte in 20.0_f32.to_le_bytes() { port.write(byte); }
        port.stop();
        assert_eq!(weight(&mut port), 100.0);

        port.start(false);
        port.write(RESET as u8);
        port.write(1);
        port.stop();
        assert_eq!(weight(&mut port), 0.0);
        assert_eq!(unit.borrow().reads, 12);
    }
}
