//! BME688 with deterministic synthetic calibration and compensated fixture inputs.

use esp_periph::i2c::I2cDevice;

const MEAS: usize = 0x1d;
const CTRL_MEAS: usize = 0x74;
const T1: u16 = 32768;
const T2: u16 = 16384;
const P1: u16 = 32768;
const H2: u16 = 1024;

pub(super) struct EnvPro {
    regs: [u8; 256],
    pointer: u8,
    selecting: bool,
    data_ready: bool,
    now: u64,
    converting_until: Option<u64>,
}

impl EnvPro {
    pub(super) fn parse(mut fields: std::str::Split<'_, char>) -> Option<Self> {
        let temp = bounded(fields.next()?, -40.0, 85.0)?;
        let humidity = bounded(fields.next()?, 0.0, 100.0)?;
        let pressure = bounded(fields.next()?, 30_000.0, 110_000.0)?;
        let gas = bounded(fields.next()?, 0.0, 10_000_000.0)?;
        let data_ready = fields.next()?.parse::<bool>().ok()?;
        if fields.next().is_some() {
            return None;
        }
        let mut regs = [0; 256];
        regs[0xd0] = 0x61;
        regs[0xf0] = 1;
        regs[0x8a..0x8c].copy_from_slice(&T2.to_le_bytes());
        regs[0x8e..0x90].copy_from_slice(&P1.to_le_bytes());
        regs[0xe9..0xeb].copy_from_slice(&T1.to_le_bytes());
        regs[0xe1] = (H2 >> 4) as u8;
        regs[MEAS] = if data_ready { 0x80 } else { 0 };
        let p = ((1_048_576.0 - pressure * f64::from(P1) / 6250.0).round() as u32) << 4;
        let t = ((temp * 5120.0 + f64::from(T1) * 16.0).round() as u32) << 4;
        let h = (humidity * 262144.0 / f64::from(H2)).round() as u16;
        regs[MEAS + 2..MEAS + 5].copy_from_slice(&p.to_be_bytes()[1..]);
        regs[MEAS + 5..MEAS + 8].copy_from_slice(&t.to_be_bytes()[1..]);
        regs[MEAS + 8..MEAS + 10].copy_from_slice(&h.to_be_bytes());
        let (adc, range) = encode_gas(gas);
        regs[MEAS + 15] = (adc >> 2) as u8;
        regs[MEAS + 16] = ((adc as u8 & 3) << 6) | 0x30 | range;
        Some(Self {
            regs,
            pointer: 0,
            selecting: true,
            data_ready,
            now: 0,
            converting_until: None,
        })
    }
}

fn bounded(value: &str, min: f64, max: f64) -> Option<f64> {
    value
        .parse::<f64>()
        .ok()
        .filter(|value| (min..=max).contains(value))
}

fn encode_gas(ohms: f64) -> (u16, u8) {
    (0..16)
        .map(|range| {
            let scale = 1_000_000.0 * f64::from(262_144 >> range);
            let adc = (((scale / ohms - 4096.0) / 3.0) + 512.0)
                .round()
                .clamp(0.0, 1023.0) as u16;
            let decoded = scale / (4096.0 + 3.0 * (f64::from(adc) - 512.0));
            (adc, range, (decoded - ohms).abs())
        })
        .min_by(|a, b| a.2.total_cmp(&b.2))
        .map(|(adc, range, _)| (adc, range))
        .unwrap()
}

impl I2cDevice for EnvPro {
    fn synchronize_time(&mut self, nanos: u64) {
        self.now = nanos;
        if self
            .converting_until
            .is_some_and(|deadline| nanos >= deadline)
        {
            self.converting_until = None;
            self.regs[CTRL_MEAS] &= !3;
            self.regs[MEAS + 1] = self.regs[MEAS + 1].wrapping_add(1);
            self.regs[MEAS] = if self.data_ready { 0x80 } else { 0 };
        }
    }

    fn start(&mut self, read: bool) -> bool {
        self.selecting = !read;
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        if self.selecting {
            self.pointer = byte;
            self.selecting = false;
            return true;
        }
        let register = usize::from(self.pointer);
        match register {
            0x50..=0x72 | 0x75 => self.regs[register] = byte,
            // The driver's burst from CTRL_GAS_1 spans this read-only byte.
            0x73 => {}
            CTRL_MEAS => {
                self.regs[register] = byte;
                self.converting_until =
                    (byte & 3 != 0).then(|| self.now.saturating_add(20_000_000));
            }
            0xe0 if byte == 0xb6 => {
                self.regs[0x50..=0x75].fill(0);
                self.regs[MEAS + 1] = 0;
                self.converting_until = None;
            }
            _ => return false,
        }
        self.pointer = self.pointer.wrapping_add(1);
        true
    }

    fn read(&mut self) -> u8 {
        let byte = self.regs[usize::from(self.pointer)];
        self.pointer = self.pointer.wrapping_add(1);
        byte
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sample_encodes_temperature_and_pressure_with_stock_scale() {
        assert!(EnvPro::parse("25,101,101325,100000,true".split(',')).is_none());
        let part = EnvPro::parse("-40,100,110000,100000,true".split(',')).unwrap();
        assert_eq!(part.regs[MEAS + 5..MEAS + 8], [0x4e, 0x00, 0]);
        assert_eq!(part.regs[MEAS + 8..MEAS + 10], 25600u16.to_be_bytes());
        assert_eq!(part.regs[MEAS], 0x80);
        let (adc, range) = encode_gas(100_000.0);
        assert!(
            (1_000_000.0 * f64::from(262_144 >> range) / (4096.0 + 3.0 * (f64::from(adc) - 512.0))
                - 1e5)
                .abs()
                < 50.0
        );
    }
}
