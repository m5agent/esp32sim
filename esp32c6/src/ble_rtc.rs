//! BLE controller RTC at 0x600a_e000. Register sequences follow ESP-IDF v5.5.4's
//! C6 libble_app (hal_timer.c and the link-layer sleep synchronization routines).
//! Uses the controller's default 100 kHz main-XTAL-derived low-power clock.
use crate::periph::CPU_HZ;
use emu_core::ClockDomain;
use esp_periph::{Device, RegRam, WriteEffect};

const DIVIDER: u64 = CPU_HZ / 100_000;
const PERIOD: u32 = 1 << 24;
const MASK: u32 = PERIOD - 1;
const TICK: u32 = 1;
const OVERFLOW: u32 = 1 << 1;
const SYNC_COMPARE: u32 = 1 << 16;
const EXPIRY_COMPARE: u32 = 1 << 18;
const EVENTS: [(u32, u32); 4] = [
    (0x1c, SYNC_COMPARE),
    (0x24, EXPIRY_COMPARE),
    (0x28, OVERFLOW),
    (0x2c, TICK),
];

#[derive(Default)]
pub(crate) struct BleRtc {
    running: bool,
    counter: u32,
    phase: u64,
    events: u32,
    irq_enable: u32,
    event_enable: u32,
    sync_compare: u32,
    expiry_compare: u32,
    other: RegRam,
}

impl BleRtc {
    pub(crate) fn sync_delay(&self) -> Option<u64> {
        (self.running && self.event_enable & !self.events & SYNC_COMPARE != 0)
            .then(|| self.distance(self.sync_compare) * DIVIDER - self.phase)
    }

    fn distance(&self, value: u32) -> u64 {
        u64::from((value.wrapping_sub(self.counter).wrapping_sub(1) & MASK) + 1)
    }
}

impl Device for BleRtc {
    fn read(&mut self, off: u32) -> u32 {
        if let Some((_, bit)) = EVENTS.iter().find(|&&(offset, _)| offset == off) {
            return u32::from(self.events & bit != 0);
        }
        match off {
            0x10 | 0x14 => self.irq_enable,
            0x30 => self.events,
            0x34 => self.events & self.irq_enable,
            0x38..=0x40 => self.event_enable,
            0x44 => self.counter,
            0x58 => self.sync_compare,
            0x60 => self.expiry_compare,
            _ => self.other.read(off),
        }
    }

    fn write(&mut self, off: u32, value: u32) -> WriteEffect {
        if let Some((_, bit)) = EVENTS.iter().find(|&&(offset, _)| offset == off) {
            self.events = (self.events & !bit) | if value & 1 != 0 { *bit } else { 0 };
            return WriteEffect::NONE;
        }
        match off {
            0x00 if value & 1 != 0 => self.running = true,
            0x04 if value & 1 != 0 => self.running = false,
            0x08 if value & 1 != 0 => {
                self.counter = 0;
                self.phase = 0;
            }
            0x10 => self.irq_enable |= value,
            0x14 => self.irq_enable &= !value,
            0x30 => self.events &= !value,
            0x38 => self.event_enable = value,
            0x3c => self.event_enable |= value,
            0x40 => self.event_enable &= !value,
            0x58 => self.sync_compare = value & MASK,
            0x60 => self.expiry_compare = value & MASK,
            _ => self.other.write(off, value),
        }
        WriteEffect::NONE
    }

    fn irq_sources(&self) -> u64 {
        u64::from(self.events & self.irq_enable != 0)
    }

    fn clock(&self) -> Option<ClockDomain> {
        self.running.then_some(ClockDomain::Cpu)
    }

    fn tick(&mut self, cycles: u64) {
        let elapsed = self.phase + cycles;
        self.phase = elapsed % DIVIDER;
        let ticks = elapsed / DIVIDER;
        if ticks == 0 {
            return;
        }
        self.events |= (self.event_enable | self.irq_enable) & TICK;
        for (bit, value) in [
            (OVERFLOW, 0),
            (SYNC_COMPARE, self.sync_compare),
            (EXPIRY_COMPARE, self.expiry_compare),
        ] {
            if (self.event_enable | self.irq_enable) & bit != 0 && self.distance(value) <= ticks {
                self.events |= bit;
            }
        }
        self.counter = self.counter.wrapping_add(ticks as u32) & MASK;
    }

    fn has_deadline(&self) -> bool {
        self.running && self.irq_enable != 0
    }

    fn next_deadline(&self) -> Option<u64> {
        [
            (TICK, 1),
            (OVERFLOW, self.distance(0)),
            (SYNC_COMPARE, self.distance(self.sync_compare)),
            (EXPIRY_COMPARE, self.distance(self.expiry_compare)),
        ]
        .into_iter()
        .filter(|&(bit, _)| self.irq_enable & !self.events & bit != 0)
        .map(|(_, ticks)| ticks * DIVIDER - self.phase)
        .min()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn controller_sync_and_compare_follow_rtc_clock() {
        let mut rtc = BleRtc::default();
        assert_eq!(rtc.clock(), None);
        rtc.write(0, 1);
        rtc.write(0x3c, TICK);
        rtc.tick(DIVIDER - 1);
        assert_eq!(rtc.read(0x2c), 0);
        rtc.tick(1);
        assert_eq!(rtc.read(0x44), 1);
        assert_eq!(rtc.read(0x2c), 1);
        rtc.write(0x40, TICK);
        rtc.write(0x2c, 0);

        rtc.write(0x60, 4);
        rtc.write(0x10, EXPIRY_COMPARE);
        assert_eq!(rtc.next_deadline(), Some(3 * DIVIDER));
        rtc.tick(3 * DIVIDER - 1);
        assert_eq!(rtc.irq_sources(), 0);
        rtc.tick(1);
        assert_eq!(rtc.irq_sources(), 1);
        assert_eq!(rtc.read(0x34), EXPIRY_COMPARE);
        assert_eq!(rtc.read(0x24), 1);
        assert_eq!(rtc.read(0x2c), 0);
        rtc.write(0x24, 0);
        assert_eq!(rtc.irq_sources(), 0);
        rtc.write(4, 1);
        assert_eq!(rtc.clock(), None);
        assert_eq!(rtc.read(0x44), 4);
    }
}
