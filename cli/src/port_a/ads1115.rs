//! ADS1115 conversion and configuration words used by AMeter and VMeter.
pub(super) struct Ads1115 {
    input_mv: f64,
    registers: [u16; 4],
    pointer: usize,
    offset: usize,
    now: u64,
    ready_at: u64,
}

impl Ads1115 {
    pub(super) fn new(input_mv: f64, config: u16) -> Self {
        Self {
            input_mv, registers: [0, config, 0x8000, 0x7fff], pointer: 0, offset: 0, now: 0, ready_at: 0,
        }
    }

    pub(super) fn synchronize_time(&mut self, nanos: u64) {
        self.now = self.now.max(nanos);
    }

    pub(super) fn select(&mut self, pointer: u8) {
        self.pointer = usize::from(pointer & 3);
        self.begin_read();
    }

    pub(super) fn begin_read(&mut self) {
        self.offset = 0;
    }

    pub(super) fn write(&mut self, byte: u8) -> bool {
        if self.pointer == 0 || self.offset >= 2 {
            return false;
        }
        let word = &mut self.registers[self.pointer];
        let mut bytes = word.to_be_bytes();
        bytes[self.offset] = byte;
        *word = u16::from_be_bytes(bytes);
        self.offset += 1;
        if self.pointer == 1 && self.offset == 2 && *word & 0x8100 == 0x8100 {
            let rate = [8, 16, 32, 64, 128, 250, 475, 860][usize::from((*word >> 5) & 7)];
            self.ready_at = self.now.saturating_add(1_000_000_000u64.div_ceil(rate));
        }
        true
    }

    pub(super) fn read(&mut self) -> u8 {
        let word = match self.pointer {
            0 => {
                let gain = usize::from((self.registers[1] >> 9) & 7).min(5);
                let lsb_mv = [0.1875, 0.125, 0.0625, 0.03125, 0.015625, 0.0078125][gain];
                (self.input_mv / lsb_mv).round() as i16 as u16
            }
            1 => (self.registers[1] & 0x7fff) | (u16::from(self.now >= self.ready_at) << 15),
            pointer => self.registers[pointer],
        };
        let data = word.to_be_bytes().get(self.offset).copied().unwrap_or(0xff);
        self.offset = self.offset.saturating_add(1);
        data
    }
}

pub(super) fn calibration_eeprom() -> [u8; 256] {
    let mut registers = [0; 256];
    for (gain, slot) in registers[208..].as_chunks_mut::<8>().0.iter_mut().enumerate() {
        slot[..6].copy_from_slice(&[gain as u8, 3, 0xe8, 3, 0xe8, gain as u8]);
    }
    registers
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_is_big_endian_ready_and_changes_signed_conversion_gain() {
        let mut adc = Ads1115::new(-50.0, 0x8b80);
        adc.select(0);
        assert_eq!([adc.read(), adc.read()], (-6400i16).to_be_bytes());
        adc.select(1);
        assert!(adc.write(0x85) && adc.write(0x80));
        adc.begin_read();
        assert_eq!([adc.read(), adc.read()], [5, 0x80]);
        adc.synchronize_time(8_000_000);
        adc.begin_read();
        assert_eq!([adc.read(), adc.read()], [0x85, 0x80]);
        adc.select(0);
        assert_eq!([adc.read(), adc.read()], (-800i16).to_be_bytes());
        assert!(!adc.write(5));
    }

    #[test]
    fn each_gain_has_a_checksum_valid_calibration_record() {
        let bytes = calibration_eeprom();
        for (gain, record) in bytes[208..].as_chunks::<8>().0.iter().enumerate() {
            assert_eq!(usize::from(record[0]), gain);
            assert_eq!(record[..6].iter().fold(0, |crc, byte| crc ^ byte), 0);
        }
    }
}
