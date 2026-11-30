//! Digital completion of the C61 RF calibration operations that run at power-up.
//! The default medium is quiet, with no RF or packet transport. Register offsets and
//! completion semantics checked against the CoreMatrix QEMU feasibility oracle.
use esp_periph::RegRam;

const BASE: u32 = 0x600a_0000;
const IQ_CONTROL: u32 = 0x450;
const IQ_RESULT: u32 = 0x47c;
const TXDC_CONTROL: u32 = 0x418;
const DAC_CONTROL: u32 = 0x884;
const DAC_STATUS: u32 = 0x890;
const POWER_CONTROL: u32 = 0x808;
const POWER_STATUS: u32 = 0x80c;
const FREQ_CONTROL: u32 = 0x01c;
const FREQ_STATUS: u32 = 0x028;
const FREQ_DATA: u32 = 0x02c;
const MAC_RESET: u32 = 0x4ddc;
const CYCLES_PER_US: u64 = super::C61::CPU_HZ / 1_000_000;
use esp_soc::Soc;

#[derive(Default)]
pub(crate) struct RfStartup {
    rf: RegRam,
    dc: [[u16; 16]; 4],
    channel_table: Vec<u32>,
    mac_config: u32,
    mac_done_at: Option<u64>,
    iq_done_at: Option<u64>,
    detector_done_at: Option<u64>,
    dac_done_at: Option<u64>,
    power_done_at: Option<u64>,
    frequency_done_at: Option<u64>,
}

impl RfStartup {
    pub fn contains(addr: u32) -> bool {
        matches!(addr.wrapping_sub(BASE), 0x1c..=0x2c | 0x418..=0x41c | 0x44c..=0x47c | 0x808..=0x828 | 0x884..=0x890 | MAC_RESET)
    }

    pub fn read(&self, addr: u32, cycles: u64) -> u32 {
        let finished = |at: Option<u64>| at.is_some_and(|at| cycles >= at);
        let off = addr - BASE;
        let value = self.rf.read(off);
        match off {
            IQ_RESULT => u32::from(finished(self.iq_done_at)) << 16,
            TXDC_CONTROL if finished(self.detector_done_at) => {
                value | 1 << 22 | u32::from(self.dc[1][2] >= 256) << 29 | u32::from(self.dc[1][3] >= 256) << 28
            }
            DAC_STATUS => u32::from(self.dac_done_at.is_some_and(|at| cycles < at)) << 31,
            POWER_STATUS if self.power_done_at.is_none_or(|at| cycles >= at) => value | 7 << 14,
            FREQ_STATUS => u32::from(finished(self.frequency_done_at)) << 8,
            MAC_RESET => self.mac_config | u32::from(finished(self.mac_done_at)),
            _ => value,
        }
    }

    pub fn write(&mut self, addr: u32, value: u32, cycles: u64) {
        let off = addr - BASE;
        let old = self.rf.read(off);
        let rising = value & !old;
        let at = |us: u64| cycles.saturating_add(us * CYCLES_PER_US);
        let stored = match off {
            IQ_CONTROL => {
                if value & 3 != 3 { self.iq_done_at = None; }
                else if old & 3 != 3 {
                    let samples = u64::from((value >> 2) & 0x7fff) + 1;
                    self.iq_done_at = Some(cycles.saturating_add(samples * 4)); // 40 MHz estimator
                }
                value
            }
            TXDC_CONTROL => {
                if value & 3 != 3 { self.detector_done_at = None; }
                else if old & 3 != 3 { self.detector_done_at = Some(at(1)); }
                value & !((1 << 22) | (3 << 28))
            }
            DAC_CONTROL => {
                if rising & 2 != 0 {
                    let bank = ((value >> 15) & 3) as usize;
                    let index = ((value >> 2) & 15) as usize;
                    self.dc[bank][index] = ((value >> 6) & 0x1ff) as u16;
                    self.dac_done_at = Some(at(1));
                }
                value
            }
            POWER_CONTROL => {
                if value & 1 == 0 { self.power_done_at = None; }
                else if rising & 1 != 0 { self.power_done_at = Some(at(2)); }
                value
            }
            POWER_STATUS => value & !(7 << 14),
            FREQ_CONTROL => {
                if falling(old, value, 1 << 30) { self.frequency_done_at = None; }
                if rising & (1 << 18) != 0 {
                    if self.channel_table.is_empty() { self.channel_table.resize(1024, 0); }
                    self.channel_table[((value >> 7) & 0x3ff) as usize] = self.rf.read(FREQ_DATA);
                }
                if rising & (1 << 17) != 0 { self.frequency_done_at = Some(at(10)); }
                value
            }
            MAC_RESET => {
                self.mac_config = value & !3;
                if value & 2 != 0 { self.mac_done_at = Some(at(1)); }
                return;
            }
            IQ_RESULT | DAC_STATUS | FREQ_STATUS => return,
            _ => value,
        };
        self.rf.write(off, stored);
    }
}

fn falling(old: u32, value: u32, mask: u32) -> bool { (old & !value & mask) != 0 }
