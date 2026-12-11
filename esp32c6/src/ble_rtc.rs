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
// Modem ETM register layout: IDF v5.5.5 ieee802154_reg.h. The BLE event
// and task IDs follow libble_app's r_ble_phy_sleep_related_etm_set.
const ETM_CHANNELS: u32 = 0x1000;
const ETM_ENABLE: u32 = 0x1004;
const ETM_DISABLE: u32 = 0x1008;
const ETM_FIRST_EVENT: u32 = 0x1018;
const ETM_LAST_TASK: u32 = 0x1114;
const RTC_TICK_EVENT: u32 = 48;
const RTC_SYNC_EVENT: u32 = 50;
const MAC_CLOCK_LOAD_TASK: u32 = 17;
const MAC_CLOCK_CAPTURE_TASK: u32 = 18;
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
    etm_channels: u32,
    etm_config: RegRam,
    capture_events: u32,
    load_events: u32,
    clock_edges: ClockEdges,
}

#[derive(Default)]
pub(crate) struct ClockEdges {
    // Age in CPU cycles at the end of the round, before the guest reads MMIO.
    pub(crate) capture: Option<u64>,
    pub(crate) load: Option<u64>,
}

impl BleRtc {
    pub(crate) fn take_clock_edges(&mut self) -> ClockEdges {
        std::mem::take(&mut self.clock_edges)
    }

    pub(crate) fn loads_mac_clock(&self) -> bool {
        self.load_events != 0
    }

    fn update_etm_routes(&mut self) {
        self.capture_events = 0;
        self.load_events = 0;
        let mut enabled = self.etm_channels;
        while enabled != 0 {
            let channel = enabled.trailing_zeros();
            enabled &= enabled - 1;
            let event_reg = ETM_FIRST_EVENT + channel * 8;
            let event = match self.etm_config.read(event_reg) {
                RTC_TICK_EVENT => TICK,
                RTC_SYNC_EVENT => SYNC_COMPARE,
                _ => continue,
            };
            match self.etm_config.read(event_reg + 4) {
                MAC_CLOCK_LOAD_TASK => self.load_events |= event,
                MAC_CLOCK_CAPTURE_TASK => self.capture_events |= event,
                _ => {}
            }
        }
    }

    fn raise_event(&mut self, bit: u32, age: u64) {
        // ETM receives the latched event transition. Clearing the guest's
        // event flag rearms the route even when the RTC counter keeps running.
        if self.event_enable & !self.events & bit != 0 {
            for (routes, edge) in [
                (self.capture_events, &mut self.clock_edges.capture),
                (self.load_events, &mut self.clock_edges.load),
            ] {
                if routes & bit != 0 {
                    *edge = Some(edge.map_or(age, |previous| previous.min(age)));
                }
            }
        }
        self.events |= bit;
    }

    fn deadline_events(&self) -> u32 {
        (self.irq_enable | (self.capture_events | self.load_events) & self.event_enable) & !self.events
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
            ETM_CHANNELS => self.etm_channels,
            ETM_ENABLE | ETM_DISABLE => 0,
            ETM_FIRST_EVENT..=ETM_LAST_TASK => self.etm_config.read(off),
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
            ETM_ENABLE => { self.etm_channels |= value; self.update_etm_routes(); }
            ETM_DISABLE => { self.etm_channels &= !value; self.update_etm_routes(); }
            ETM_FIRST_EVENT..=ETM_LAST_TASK => { self.etm_config.write(off, value); self.update_etm_routes(); }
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
        for (bit, distance) in [
            (TICK, 1),
            (OVERFLOW, self.distance(0)),
            (SYNC_COMPARE, self.distance(self.sync_compare)),
            (EXPIRY_COMPARE, self.distance(self.expiry_compare)),
        ] {
            if (self.event_enable | self.irq_enable) & bit != 0 && distance <= ticks {
                self.raise_event(bit, elapsed - distance * DIVIDER);
            }
        }
        self.counter = self.counter.wrapping_add(ticks as u32) & MASK;
    }

    fn has_deadline(&self) -> bool {
        self.running && self.deadline_events() != 0
    }

    fn next_deadline(&self) -> Option<u64> {
        [
            (TICK, 1),
            (OVERFLOW, self.distance(0)),
            (SYNC_COMPARE, self.distance(self.sync_compare)),
            (EXPIRY_COMPARE, self.distance(self.expiry_compare)),
        ]
        .into_iter()
        .filter(|&(bit, _)| self.deadline_events() & bit != 0)
        .map(|(_, ticks)| ticks * DIVIDER - self.phase)
        .min()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rtc_edges_are_routed_at_the_tick_and_compare_independently_of_irq() {
        let mut rtc = BleRtc::default();
        let channel = ETM_FIRST_EVENT + 3 * 8;
        rtc.write(channel, RTC_TICK_EVENT);
        rtc.write(channel + 4, MAC_CLOCK_CAPTURE_TASK);
        rtc.write(channel + 8, RTC_SYNC_EVENT);
        rtc.write(channel + 12, MAC_CLOCK_LOAD_TASK);
        rtc.write(ETM_ENABLE, (1 << 3) | (1 << 4));
        rtc.write(0x00, 1);
        rtc.write(0x3c, TICK | SYNC_COMPARE);
        rtc.write(0x58, 3);
        assert_eq!(rtc.next_deadline(), Some(DIVIDER));

        rtc.tick(DIVIDER * 4 + 5);
        let edges = rtc.take_clock_edges();
        assert_eq!(edges.capture, Some(DIVIDER * 3 + 5));
        assert_eq!(edges.load, Some(DIVIDER + 5));
        assert_eq!(rtc.irq_sources(), 0);
        rtc.tick(DIVIDER);
        assert_eq!(rtc.take_clock_edges().capture, None);

        rtc.write(0x2c, 0);
        rtc.write(ETM_DISABLE, 1 << 3);
        rtc.tick(DIVIDER);
        assert_eq!(rtc.take_clock_edges().capture, None);
    }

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
