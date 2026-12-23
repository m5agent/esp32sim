//! ESP32-S3 RTC sleep. Register fields follow ESP-IDF v5.4.2 soc/rtc.h,
//! rtc_cntl_reg.h, gpio_reg.h and rtc_io_reg.h.
use crate::bus::SocBus;
use crate::periph::CPU_HZ;

const GPIO_WAKE: u32 = 1 << 2;
const TIMER_WAKE: u32 = 1 << 3;
const TIMER_MASK: u64 = (1 << 48) - 1;
const DIGITAL_WRAP_POWER_DOWN: u32 = 1 << 31;
const LIGHT_SLEEP_REJECT_EN: u32 = 1 << 30;
const SLEEP_EN: u32 = 1 << 31;
const SLEEP_REJECT: u32 = 1 << 30;
const SLEEP_WAKEUP: u32 = 1 << 29;
const SLEEP_REJECT_RAW: u32 = 1 << 1;
const SLEEP_WAKEUP_RAW: u32 = 1;
const PIN_WAKEUP_ENABLE: u32 = 1 << 10;

pub(crate) struct RtcSleep {
    timer_target: Option<u64>,
    gpio_low: u64,
    gpio_high: u64,
    deep: bool,
}

impl RtcSleep {
    fn timer_remaining(&self, now: u64) -> Option<u64> {
        let relative = self.timer_target?.wrapping_sub(now) & TIMER_MASK;
        Some(if relative & (1 << 47) == 0 { relative } else { 0 })
    }

    fn gpio_asserted(&self, levels: u64) -> bool {
        (self.gpio_low & !levels) | (self.gpio_high & levels) != 0
    }

    fn active_sources(&self, now: u64, levels: u64) -> u32 {
        let timer = self.timer_remaining(now) == Some(0);
        let gpio = self.gpio_asserted(levels);
        (u32::from(timer) * TIMER_WAKE) | (u32::from(gpio) * GPIO_WAKE)
    }
}

impl SocBus {
    pub(crate) fn rtc_sleeping(&self) -> bool {
        self.rtc_sleep.is_some()
    }

    #[cold]
    pub(crate) fn write_rtc_sleep_state(&mut self, value: u32) {
        if value & (1 << 1) != 0 { // SLP_REJECT_CAUSE_CLR
            let rtc = &mut self.periph.rtc.ram;
            rtc.write(0x128, 0);
            rtc.write(0x18, value & !(1 << 1));
        }
        if value & SLEEP_EN != 0 { self.enter_rtc_sleep(); }
    }

    fn enter_rtc_sleep(&mut self) {
        let rtc = &self.periph.rtc.ram;
        let deep = rtc.read(0x90) & DIGITAL_WRAP_POWER_DOWN != 0;
        let wake = (rtc.read(0x3c) >> 15) & if deep { TIMER_WAKE } else { TIMER_WAKE | GPIO_WAKE };
        // Preserve the timer-only model's early return for requests we cannot service.
        if wake == 0 { return; }
        let reject_conf = rtc.read(0x68);
        let reject = if !deep && reject_conf & LIGHT_SLEEP_REJECT_EN != 0 {
            reject_conf >> 12 // SLEEP_REJECT_ENA
        } else {
            0
        };
        let mut sleep = RtcSleep {
            timer_target: (wake & TIMER_WAKE != 0).then(|| {
                u64::from(rtc.read(4)) | (u64::from(rtc.read(8) & 0xffff) << 32)
            }),
            gpio_low: 0,
            gpio_high: 0,
            deep,
        };
        if (wake | reject) & GPIO_WAKE != 0 {
            // gpio_wakeup_enable() programs GPIO_PINn and, for RTC pads 0..21,
            // RTC_GPIO_PINn. Both use WAKEUP_ENABLE[10] and INT_TYPE[9:7].
            for pin in (0..22).chain(26..self.periph.gpio.pins) {
                let gpio = self.periph.gpio.pin[pin as usize];
                let rtc_gpio = if pin < 22 { rtc.read(0x428 + 4 * u32::from(pin)) } else { 0 };
                for config in [gpio, rtc_gpio] {
                    if config & PIN_WAKEUP_ENABLE != 0 {
                        match (config >> 7) & 7 {
                            4 => sleep.gpio_low |= 1 << pin,
                            5 => sleep.gpio_high |= 1 << pin,
                            _ => {}
                        }
                    }
                }
            }
        }
        // IDF permits active wake sources to reject light sleep before clocks stop.
        if reject != 0 {
            let cause = sleep.active_sources(self.periph.rtc.slow_ticks, self.periph.gpio.input) & reject;
            if cause != 0 {
                self.finish_rtc_sleep(cause, SLEEP_REJECT, SLEEP_REJECT_RAW, 0x128);
                return;
            }
        }
        if wake & GPIO_WAKE == 0 {
            sleep.gpio_low = 0;
            sleep.gpio_high = 0;
        }
        let rtc = &mut self.periph.rtc.ram;
        rtc.write(0x18, rtc.read(0x18) & !(SLEEP_REJECT | SLEEP_WAKEUP));
        self.rtc_sleep = Some(sleep);
        self.irq_dirty = true;
        if self.debug.has("rtc-sleep") {
            let mode = if deep { "deep" } else { "light" };
            let source = sleep_source(wake);
            eprintln!("[rtc-sleep] enter {source} {mode} sleep t={:.6}s", self.cycles as f64 / CPU_HZ as f64);
        }
        self.check_rtc_wake();
    }

    pub(crate) fn rtc_timer_remaining(&self) -> Option<u64> {
        self.rtc_sleep.as_ref()?.timer_remaining(self.periph.rtc.slow_ticks)
    }

    pub(crate) fn check_rtc_wake(&mut self) {
        let Some(sleep) = &self.rtc_sleep else { return; };
        let cause = sleep.active_sources(self.periph.rtc.slow_ticks, self.periph.gpio.input);
        if cause == 0 { return; }
        if sleep.deep {
            // Deep sleep loses digital CPU state. The RTC reset keeps its
            // slow clock and retention RAM.
            self.periph.rtc.request_reset(5);
        }
        self.finish_rtc_sleep(cause, SLEEP_WAKEUP, SLEEP_WAKEUP_RAW, 0x130);
    }

    pub(crate) fn rtc_gpio_input_changed(&mut self) {
        if self.rtc_sleep.as_ref().is_some_and(|sleep| sleep.gpio_asserted(self.periph.gpio.input)) {
            // Charge time before the input to sleep, including ticks the
            // bus has deferred. With no pending cycles, sample the pin now.
            self.flush_ticks_unbudgeted();
            self.check_rtc_wake();
        }
    }

    fn finish_rtc_sleep(&mut self, cause: u32, state_bit: u32, raw_bit: u32, cause_reg: u32) {
        self.rtc_sleep = None;
        let rtc = &mut self.periph.rtc.ram;
        rtc.write(0x18, (rtc.read(0x18) & !(SLEEP_EN | SLEEP_REJECT | SLEEP_WAKEUP)) | state_bit);
        rtc.write(cause_reg, cause);
        rtc.write(0x44, rtc.read(0x44) | raw_bit);
        self.periph.refresh_rtc_irq();
        self.irq_dirty = true;
        if self.debug.has("rtc-sleep") {
            let event = if raw_bit == SLEEP_REJECT_RAW { "reject" } else { "wake" };
            eprintln!("[rtc-sleep] {} {event} t={:.6}s", sleep_source(cause), self.cycles as f64 / CPU_HZ as f64);
        }
    }
}

fn sleep_source(cause: u32) -> &'static str {
    match cause {
        GPIO_WAKE => "gpio",
        TIMER_WAKE => "timer",
        x if x == TIMER_WAKE | GPIO_WAKE => "timer+gpio",
        _ => "no-source",
    }
}
