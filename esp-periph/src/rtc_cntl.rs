use crate::device::{Device, WriteEffect};
use crate::regram::RegRam;
use crate::timg::WatchdogReset;
use emu_core::ClockDomain;

// ------------------------------------------------------------------ RTC controller
/// Reset causes (RTC_CNTL_RESET_CAUSE_PROCPU), as the ROM prints them.
pub const RST_POWERON: u32 = 1; pub const RST_SW_SYS: u32 = 3; pub const RST_RTCWDT_SYS: u32 = 9; pub const RST_SW_CPU: u32 = 12;
pub const RST_RTCWDT_CPU: u32 = 13; pub const RST_RTCWDT_RTC: u32 = 16;
/// Per-CPU causes from ESP-IDF v5.5.5 soc/esp32s3/include/soc/reset_reasons.h.
pub fn cpu_reset_cause(cause: u32) -> bool {
    matches!(cause, 11 | RST_SW_CPU | RST_RTCWDT_CPU | 17)
}

pub fn reset_cause_name(c: u32) -> &'static str {
    match c { 1 => "POWERON", 3 => "RTC_SW_SYS_RESET", 5 => "DEEPSLEEP", 7 => "TG0WDT_SYS_RESET", 8 => "TG1WDT_SYS_RESET", 9 => "RTCWDT_SYS_RESET", 11 => "TG0WDT_CPU_RESET",
            12 => "RTC_SW_CPU_RESET", 13 => "RTCWDT_CPU_RESET", 15 => "RTCWDT_BROWN_OUT_RESET", 16 => "RTCWDT_RTC_RESET", 17 => "TG1WDT_CPU_RESET", 18 => "SUPER_WDT_RESET", _ => "?" }
}

/// RTC_CNTL: reset control, slow-clock time and the RTC watchdog.
/// WDTCONFIG0..WDTWPROTECT live at 0x98..0xb0 on S3 and 0x90..0xa8 on C3.
/// ESP-IDF v5.5.5 esp_restart_noos arms RWDT as a fallback, then pulses the software CPU resets.
pub struct RtcCntl { pub ram: RegRam, pub slow_ticks: u64, pub time_latch: u64, pub sw_reset: bool, pub reset_cause: u32,
                     pub cpu_reset_mask: u32, pub app_cpu_reset: bool,
                     wdt_base: u32, wdt_count: u64, wdt_stage: usize, wdt_unlocked: bool,
                     /// S3 only: the SENS block at +0x800 converts on SAR_MEAS1_START (see `sens_meas`); the chip refreshes
                     /// `now_cycles` before each access so a waveform source is sampled at the right emulated time.
                     pub sens_adc: bool, pub analog: crate::analog::AnalogInputs, pub now_cycles: u64 }
impl RtcCntl {
    pub fn preset_after_bootloader(&mut self) { self.ram.write(0xc0, 0xFFD7_0028); self.ram.write(0xc4, 0xFF0F_00F0); }
    pub fn request_reset(&mut self, cause: u32) {
        if !self.sw_reset {
            self.sw_reset = true;
            self.reset_cause = cause;
            self.cpu_reset_mask = 0;
        }
    }

    pub fn request_watchdog_reset(&mut self, reset: WatchdogReset) {
        if self.sw_reset {
            if cpu_reset_cause(self.reset_cause) && reset.cpu_mask & 2 != 0 && !self.app_cpu_reset {
                self.reset_app_cpu(reset.cause);
                self.cpu_reset_mask |= 2;
            }
            return;
        }
        if reset.cpu_mask & 2 != 0 {
            self.reset_app_cpu(reset.cause);
        }
        if reset.cpu_mask == 0 {
            self.request_reset(reset.cause);
        } else if reset.cpu_mask & 1 != 0 {
            self.request_reset(reset.cause);
            self.cpu_reset_mask = 1 | (u32::from(self.app_cpu_reset) << 1);
        }
    }

    fn reset_app_cpu(&mut self, cause: u32) {
        self.app_cpu_reset = true;
        self.latch_app_reset_cause(cause);
    }

    pub fn take_app_cpu_reset(&mut self) -> bool {
        // A simultaneous PRO reset delivers both pulses in Machine::reboot.
        if !self.app_cpu_reset || self.sw_reset {
            return false;
        }
        self.app_cpu_reset = false;
        true
    }

    pub fn latch_app_reset_cause(&mut self, cause: u32) {
        let prev = self.ram.read(0x38);
        self.ram
            .write(0x38, (prev & !(0x3f << 6)) | ((cause & 0x3f) << 6));
    }

    pub fn latch_reset_cause(&mut self, cause: u32, cpu_only: bool) {
        let prev = self.ram.read(0x38);
        let mask = if cpu_only { 0x3f } else { 0xfff };
        self.ram
            .write(0x38, (prev & !mask) | ((cause | cause << 6) & mask));
        self.reset_cause = cause;
        self.sw_reset = false;
        self.cpu_reset_mask = 0;
    }

    fn wdt_timeout(&self, stage: usize) -> u64 {
        let hold = self.ram.read(self.wdt_base + 4 + 4 * stage as u32);
        // ESP32-S3 TRM §13.2.2.2 and IDF v5.5.5 hal/esp32s3/include/hal/rwdt_ll.h:
        // the default EFUSE_WDT_DELAY_SEL=0 doubles stage 0. LP_WDT on C6 uses the same encoding.
        let doubled = stage == 0 && self.wdt_base == 0x98;
        (u64::from(hold) << u32::from(doubled)).max(1)
    }

    pub fn wdt_deadline(&self) -> Option<u64> {
        let conf = self.ram.read(self.wdt_base);
        if conf & (1 << 31) == 0 || conf & 0x7ff8_0000 == 0 || self.sw_reset {
            return None;
        }
        Some(
            self.wdt_timeout(self.wdt_stage)
                .saturating_sub(self.wdt_count),
        )
    }

    /// Advance the watchdog by RTC slow-clock ticks.
    pub fn wdt_tick(&mut self, ticks: u64) {
        self.wdt_tick_for_cpus(ticks, 3);
    }

    pub fn wdt_tick_for_cpus(&mut self, ticks: u64, cpus: u32) {
        let conf0 = self.ram.read(self.wdt_base);
        if conf0 & (1 << 31) == 0 || conf0 & 0x7ff8_0000 == 0 || self.sw_reset {
            return;
        }
        self.wdt_count = self.wdt_count.saturating_add(ticks);
        for _ in 0..4 {
            let timeout = self.wdt_timeout(self.wdt_stage);
            if self.wdt_count < timeout {
                return;
            }
            self.wdt_count -= timeout;
            let action = (conf0 >> (28 - 3 * self.wdt_stage)) & 7;
            self.wdt_stage = (self.wdt_stage + 1) % 4;
            match action {
                1 => { self.ram.write(0x44, self.ram.read(0x44) | (1 << 3)); }   // INT_RAW.WDT
                2 if self.wdt_base == 0x90 => self.request_reset(RST_RTCWDT_CPU), // C3
                2 => {
                    // RTC_CNTL_WDT_{PRO,APP}CPU_RESET_EN (ESP-IDF v5.5.5 rtc_cntl_reg.h).
                    let pro_bit = if self.wdt_base == 0x8c { 9 } else { 11 };
                    let mask = ((conf0 >> pro_bit & 1) | (conf0 >> (pro_bit - 2) & 2)) & cpus;
                    if mask != 0 {
                        self.request_watchdog_reset(WatchdogReset {
                            cause: RST_RTCWDT_CPU,
                            cpu_mask: mask,
                        });
                    }
                }
                3 => self.request_reset(RST_RTCWDT_SYS),
                4 => self.request_reset(RST_RTCWDT_RTC),
                _ => {}
            }
            if self.sw_reset {
                return;
            }
        }
        self.wdt_count %= (0..4).map(|stage| self.wdt_timeout(stage)).sum::<u64>();
        while self.wdt_count >= self.wdt_timeout(self.wdt_stage) {
            self.wdt_count -= self.wdt_timeout(self.wdt_stage);
            self.wdt_stage = (self.wdt_stage + 1) % 4;
        }
    }
    pub fn new() -> Self { let mut r = Self::with_wdt_base(0x98); r.sens_adc = true; r }
    pub fn new_c3() -> Self { Self::with_wdt_base(0x90) }
    pub fn with_wdt_base(wdt_base: u32) -> Self {
        let mut r = RtcCntl { ram: RegRam::new(), slow_ticks: 0, time_latch: 0, sw_reset: false, reset_cause: RST_POWERON, cpu_reset_mask: 0, app_cpu_reset: false, wdt_base, wdt_count: 0, wdt_stage: 0, wdt_unlocked: false,
                              sens_adc: false, analog: crate::analog::AnalogInputs::new(240_000_000), now_cycles: 0 };
        r.ram.write(0x38, 1 | (1 << 6));           // RESET_STATE: reset cause POWERON for both CPUs
        r.ram.write(0x74, 0);                        // CLK_CONF
        r
    }
    pub fn read(&self, off: u32) -> u32 {
        match off {
            0x48 if self.wdt_base != 0x8c => self.ram.read(0x44) & self.ram.read(0x40),
            0x10 => self.time_latch as u32, 0x14 => (self.time_latch >> 32) as u32,
            0xc => self.ram.read(off) | (1 << 30),  // TIME_UPDATE: valid
            0x1fc => 0x2007270,
            0x850 => (self.ram.read(off) & !0x1ff) | (1 << 8) | 0x80,   // SENS_SAR_TSENS_CTRL (SENS block at +0x800): TSENS_READY, raw ~ room temperature
            _ => self.ram.read(off),
        }
    }
    pub fn write(&mut self, off: u32, v: u32) {
        let wdt = self.wdt_base;
        match off {
            0x0 => {
                // RTC_CNTL_OPTIONS0, ESP-IDF v5.5.5 esp32/esp32s3 rtc_cntl_reg.h.
                let dual = self.wdt_base != 0x90;
                if v & (1 << 31) != 0 {
                    self.request_reset(RST_SW_SYS);
                } else {
                    let cpu_mask = (v >> 5 & 1) | (u32::from(dual && v & (1 << 4) != 0) << 1);
                    if cpu_mask != 0 {
                        self.request_watchdog_reset(WatchdogReset {
                            cause: RST_SW_CPU,
                            cpu_mask,
                        });
                    }
                }
                self.ram
                    .write(off, v & !((1 << 31) | (1 << 5) | (u32::from(dual) << 4)));
            }
            0x38 => self
                .ram
                .write(off, (v & !0xfff) | (self.ram.read(off) & 0xfff)),
            0x4c if self.wdt_base != 0x8c => self.ram.write(0x44, self.ram.read(0x44) & !v),
            0xc => { if v & (1 << 31) != 0 { self.time_latch = self.slow_ticks; } self.ram.write(off, v); }
            0x80c | 0x830 if self.sens_adc => self.sens_meas(off, v),
            _ if off == wdt + 0x18 => { self.wdt_unlocked = v == 0x50D8_3AA1; self.ram.write(off, v); }
            _ if (wdt..=wdt + 0x10).contains(&off) => { if self.wdt_unlocked { if off == wdt && (v ^ self.ram.read(wdt)) & (1 << 31) != 0 { self.wdt_count = 0; self.wdt_stage = 0; } self.ram.write(off, v); } }
            _ if off == wdt + 0x14 => { if self.wdt_unlocked { self.wdt_count = 0; self.wdt_stage = 0; } }   // WDTFEED
            _ => self.ram.write(off, v),
        }
    }
}

impl RtcCntl {
    /// The 12-bit ADC1 code a typical S3 gives for `volts` at `atten`: the inverse of the IDF 4.4
    /// calibration in `sar_adc` (the code whose calibrated reading is nearest), saturating at 4095, so
    /// analogReadMilliVolts() on the firmware reports the injected voltage to within a code.
    /// Noise, INL beyond Espressif's fitted curve and chip-to-chip spread are not modelled.
    pub fn s3_adc_code(volts: f32, atten: u32) -> u32 {
        crate::sar_adc::voltage_code(volts, atten, crate::sar_adc::Calibration::S3Adc1)
    }
    /// SENS_SAR_MEAS1_CTRL2 (IDF adc_ll_rtc_start_convert / _convert_is_done / _get_convert_value):
    /// EN_PAD [30:19] picks the ADC1 channel, START [17] rising runs one conversion, DONE [16]
    /// and DATA [15:0] carry the result. ADC1 channel n is GPIO n+1 on the S3; the channel's
    /// attenuation is SENS_SAR_ATTEN1 (+0x814) bits [2n+1:2n]. ADC2 uses CTRL2 +0x830,
    /// ATTEN2 +0x838 and GPIO n+11. Both convert instantaneously.
    fn sens_meas(&mut self, off: u32, v: u32) {
        let prev = self.ram.read(off);
        let out = crate::sar_adc::sens_oneshot(prev, v & !0xffff, || {
            let pads = (v >> 19) & 0xfff;
            let code = if pads == 0 { 0 } else {
                let ch = pads.trailing_zeros();
                let adc2 = off == 0x830;
                let atten = (self.ram.read(if adc2 { 0x838 } else { 0x814 }) >> (2 * ch)) & 3;
                if ch >= 10 { 0 } else {
                    self.analog.convert(ch as u8 + if adc2 { 11 } else { 1 }, self.now_cycles, |v| {
                        if adc2 { crate::sar_adc::voltage_code(v, atten, crate::sar_adc::Calibration::S3Adc2) }
                        else { Self::s3_adc_code(v, atten) }
                    })
                }
            };
            (1 << 16) | code
        });
        self.ram.write(off, out);
    }
}

impl Default for RtcCntl { fn default() -> Self { Self::new() } }

impl Device for RtcCntl {
    fn read(&mut self, off: u32) -> u32 { RtcCntl::read(self, off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { RtcCntl::write(self, off, v); WriteEffect::NONE }
    fn irq_sources(&self) -> u64 { u64::from(self.ram.read(0x44) & self.ram.read(0x40) & (1 << 3) != 0) }
    fn has_deadline(&self) -> bool {
        self.wdt_base == 0x90
    }
    fn next_deadline(&self) -> Option<u64> { self.wdt_deadline() }
    fn clock(&self) -> Option<ClockDomain> { Some(ClockDomain::RtcSlow) }
    fn tick(&mut self, ticks: u64) {
        self.slow_ticks += ticks;
        // The S3 and C6 schedule watchdog stages in their peripheral sets.
        if self.wdt_base == 0x90 {
            self.wdt_tick(ticks);
        }
    }
}
