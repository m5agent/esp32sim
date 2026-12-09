//! C6 watchdogs run on APB and RTC clock edges. MMIO updates and stage expiry
//! account for elapsed ticks, while the peripheral scheduler checks one deadline.
use esp_periph::rtc_cntl::RtcCntl;
use esp_periph::timg::{MainWatchdog, TimerGroupLayout};
use esp_periph::{Device, WriteEffect};

pub(crate) const APB_DIVIDER: u64 = 2;
pub(crate) const RTC_DIVIDER: u64 = 1067;
const LP_IRQ: u32 = 1 << 31;
const RTC_IRQ: u32 = 1 << 3;

pub(crate) struct Watchdogs {
    pub main: [MainWatchdog; 2],
    pub lp: LpWatchdog,
    pub apb_at: u64,
}

impl Watchdogs {
    pub fn new() -> Self {
        Self {
            main: std::array::from_fn(|group| MainWatchdog::new(group, TimerGroupLayout::C6)),
            lp: LpWatchdog {
                rtc: RtcCntl::with_wdt_base(0x98),
                rtc_at: 0,
                ena: 0,
            },
            apb_at: 0,
        }
    }

    pub fn deadline(&self, now: u64) -> u64 {
        let apb = self
            .main
            .iter()
            .filter_map(MainWatchdog::deadline)
            .map(|ticks| (self.apb_at + ticks) * APB_DIVIDER)
            .min();
        let lp = self
            .lp
            .rtc
            .wdt_deadline()
            .map(|ticks| (now / RTC_DIVIDER + ticks) * RTC_DIVIDER);
        apb.into_iter().chain(lp).min().unwrap_or(u64::MAX)
    }
}

/// ESP-IDF v5.5.5 soc/esp32c6/register/soc/lp_wdt_reg.h. The RTC stage
/// registers share the S3 encoding. C6 has one HP CPU and a separate LP core.
pub(crate) struct LpWatchdog {
    rtc: RtcCntl,
    rtc_at: u64,
    ena: u32,
}

impl LpWatchdog {
    fn raw(&self) -> u32 {
        (self.rtc.read(0x44) & RTC_IRQ) << 28
    }

    pub fn enabled_irq(&self) -> bool {
        self.ena & LP_IRQ != 0 && self.raw() != 0
    }

    pub fn advance(&mut self, rtc_ticks: u64) -> Option<u32> {
        self.rtc.wdt_tick_for_cpus(rtc_ticks - self.rtc_at, 1);
        self.rtc_at = rtc_ticks;
        if std::mem::take(&mut self.rtc.sw_reset) {
            Some(self.rtc.reset_cause)
        } else {
            None
        }
    }
}

impl Device for LpWatchdog {
    fn read(&mut self, off: u32) -> u32 {
        match off {
            0x00..=0x18 => self.rtc.read(0x98 + off),
            0x24 => self.raw(),
            0x28 => self.raw() & self.ena,
            0x2c => self.ena,
            _ => 0,
        }
    }

    fn write(&mut self, off: u32, value: u32) -> WriteEffect {
        match off {
            0x00..=0x18 => self.rtc.write(0x98 + off, value),
            0x24 | 0x30 => self.rtc.write(0x4c, (value >> 28) & RTC_IRQ),
            0x2c => self.ena = value & LP_IRQ,
            _ => {}
        }
        WriteEffect::NONE
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::periph::{src, Peripherals};

    const TG1: u32 = 0x6000_9000;
    const LP: u32 = 0x600b_1c00;
    const UNLOCK: u32 = 0x50d8_3aa1;

    #[test]
    fn mwdt_feed_and_clock_change_reschedule_the_exact_expiry() {
        let mut p = Peripherals::new([0; 6]);
        p.write32(TG1 + 0x64, UNLOCK);
        p.write32(TG1 + 0x4c, 1 << 16);
        p.write32(TG1 + 0x50, 10);
        p.write32(TG1 + 0x70, 2);
        p.write32(TG1 + 0x48, (1 << 31) | (1 << 29));
        assert!(!p.tick(11));
        p.write32(TG1 + 0x60, 0);
        assert!(!p.tick(16));
        p.write32(0x6009_6050, (1 << 22) | (1 << 20));
        assert!(!p.tick(10));
        assert!(p.tick(1));
        assert_ne!(
            p.source_status()[src::TG1_WDT / 32] & (1 << (src::TG1_WDT % 32)),
            0
        );
        p.write32(TG1 + 0x7c, 2);
        assert_eq!(
            p.source_status()[src::TG1_WDT / 32] & (1 << (src::TG1_WDT % 32)),
            0
        );
        assert!(!p.lpsys.sw_reset);
    }

    #[test]
    fn lp_app_enable_has_no_hp_reset_target() {
        let mut p = Peripherals::new([0; 6]);
        p.write32(LP + 0x18, UNLOCK);
        p.write32(LP + 0x04, 1);
        p.write32(LP, (1 << 31) | (2 << 28) | (1 << 10));
        assert_eq!(p.read32(LP) & (1 << 10), 1 << 10);
        p.tick(RTC_DIVIDER * 2);
        assert!(!p.lpsys.sw_reset);
    }

    #[test]
    fn lp_interrupt_and_hp_cpu_reset_use_the_same_armed_rtc_deadline() {
        let mut p = Peripherals::new([0; 6]);
        p.write32(LP + 0x18, UNLOCK);
        p.write32(LP + 0x04, 2);
        p.write32(LP + 0x08, 3);
        p.write32(LP + 0x2c, LP_IRQ);
        p.write32(LP, (1 << 31) | (1 << 28) | (2 << 25) | (1 << 11));
        assert!(!p.tick(RTC_DIVIDER * 4 - 1));
        assert!(p.tick(1));
        assert_eq!(p.read32(LP + 0x28), LP_IRQ);
        assert!(!p.lpsys.sw_reset);
        p.write32(LP + 0x30, LP_IRQ);
        assert_eq!(p.read32(LP + 0x24), 0);
        assert!(!p.tick(RTC_DIVIDER * 3 - 1));
        assert!(p.tick(1));
        assert!(p.lpsys.sw_reset);
        assert_eq!(p.read32(0x600b_0410) & 0x1f, 0x0d);
    }
}
