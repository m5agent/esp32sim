//! Classic ESP32 controller clocks and unconnected events. RWBT registers are private.
//! Offsets, interrupt bits and wake/correction sequencing are inferred from the ESP32
//! ECO3 ROM (r_rwbt_sleep_enter/wakeup, r_ld_read_clock, r_rwbt_isr, r_rwble_isr) and the
//! classic esp-emulator QEMU models (patches 0198, 0200). No RF timing is implied.
use crate::periph::CPU_HZ;
use esp_periph::{Device, RegRam, WriteEffect};

const MASK: u32 = 0x00c;
const STATUS: u32 = 0x010;
const RAW: u32 = 0x014;
const ACK: u32 = 0x018;
const SLEEP: u32 = 0x030;
const TARGET: u32 = 0x034;
const DURATION: u32 = 0x038;
const FINE_CORR: u32 = 0x040;
const BASE_CORR: u32 = 0x044;
const GROSS: u32 = 0x0b4;
const FINE: u32 = 0x0b8;

const BLE: u32 = 0x200;
const ENABLE: u32 = 1 << 8;
// ECO3 r_ea_elt_cancel (0x400151dd) pulses control bit 28. r_rwbt_isr
// (0x40055541) dispatches IRQ 16 to r_ea_sw_isr to requeue displaced events.
const SW_TRIGGER: u32 = 1 << 28;
const SW_IRQ: u32 = 1 << 16;
const FRAME_IRQ: u32 = 1 << 14;
const END_IRQ: u32 = 1 << 3;
const SLOT_IRQ: u32 = 1 << 0;
const SLEEP_IRQ: u32 = 1 << 2;
const FINE_IRQ: u32 = 1 << 9;
const GROSS_IRQ: u32 = 1 << 10;
const SLEEP_ON: u32 = 1 << 2;
const CORRECT: u32 = 1 << 3;
const SOFT_WAKE: u32 = 1 << 4;
const ASLEEP: u32 = 1 << 15;
pub(crate) const HALF_SLOT: u64 = CPU_HZ / 3200;
pub(crate) const SLOT: u64 = 2 * HALF_SLOT;
const SLOT_MASK: u32 = (1 << 27) - 1;
const NEVER: u64 = u64::MAX;

/// Latch the LP clock on entry. The integer divider counts from zero.
/// ESP-IDF v5.5.5 components/soc/esp32/register/soc/dport_reg.h:1088-1138.
/// Only integer division is modeled. RTC slow / XTAL use this chip model's rates.
#[derive(Clone, Copy)]
struct LowPower {
    start: u64,
    hz: u64,
    divisor: u64,
}

impl LowPower {
    fn new(start: u64, div: u32, frac: u32) -> Option<Self> {
        if frac & 0xfff != 0 && frac & 0xfff000 != 0 { return None; }
        let hz = match (frac >> 24) & 15 {
            1 => CPU_HZ / 1600,
            2 => 8_000_000,
            4 => 40_000_000,
            8 => 32_768,
            _ => return None,
        };
        Some(Self { start, hz, divisor: u64::from(div & 0xfff) + 1 })
    }
    fn elapsed(self, now: u64) -> u32 {
        let ticks = u128::from(now - self.start) * u128::from(self.hz) / u128::from(CPU_HZ * self.divisor);
        ticks.min(u128::from(u32::MAX)) as u32
    }
    fn at(self, ticks: u32) -> u64 {
        let cycles = (u128::from(ticks) * u128::from(CPU_HZ * self.divisor)).div_ceil(u128::from(self.hz));
        self.start.saturating_add(cycles as u64)
    }
}

pub(crate) struct Rwbt {
    ram: RegRam,
    now: u64,
    link: u64,
    raw: u32,
    stopped: bool,
    sleeping: Option<LowPower>,
    pub(crate) div: u32,
    pub(crate) frac: u32,
    slots: bool,
    armed: u32,
    next: u64,
    scan_end: Option<u64>,
    ble_raw: u32,
    pub(crate) exchange: Option<usize>,
    pub(crate) advertising_data: Option<Vec<u8>>,
}

impl Default for Rwbt {
    fn default() -> Self {
        Self {
            ram: RegRam::new(), now: 0, link: 0, raw: 0, stopped: false, sleeping: None,
            div: 0, frac: 0, slots: false, armed: 0, next: NEVER, ble_raw: 0,
            scan_end: None, exchange: None, advertising_data: None,
        }
    }
}

impl Rwbt {
    pub(crate) fn link_cycles(&self) -> u64 { self.link }

    // The classic controller shares a 16-entry exchange table, indexed by the
    // low four slot bits. Inferred from ECO3 r_ld_fm_prog_push, r_lld_pdu_tx_prog
    // and IDF v5.5.5 controller writes. Consume only understood, bounded entries.
    pub(crate) fn service(&mut self, slot: usize, dram: &mut [u8], debug: bool) -> bool {
        // IDF v5.5.5 components/bt/include/esp32/include/esp_bt.h:26-36, SOC_MEM_BT_EM_START/END.
        let start = (0x3ffb_0000 - crate::bus::ROM_DRAM_LOW) as usize;
        let em = &mut dram[start..start + 0x7cd8];
        let entry = 4 * slot;
        let kind = em[entry] & 15;
        if kind == 0 { return false; }
        let word = |i: usize| u16::from_le_bytes([em[i], em[i + 1]]);
        let cs = usize::from(word(entry + 2));
        if cs < 64 || cs & 1 != 0 || cs + 32 > em.len() { return false; }
        match kind {
            2 if self.ram.read(BLE) & ENABLE != 0 => {
                // CS.TXDESCPTR -> legacy advertising PDU. AdvA (6 bytes) is
                // supplied separately by hardware and included in the header length.
                let desc = usize::from(word(cs + 22));
                if desc < 64 || desc & 1 != 0 || desc + 8 > em.len() { return false; }
                let pdu = em[desc + 2] & 15;
                let len = usize::from(em[desc + 3] & 63);
                let ptr = usize::from(word(desc + 4));
                if !matches!(pdu, 0 | 2 | 6) || !(6..=37).contains(&len) { return false; }
                let Some(data) = em.get(ptr..ptr + len - 6) else { return false };
                // Capture the transmitted bytes before the guest can reuse its
                // buffer. Keep only the most recent AD (31 bytes maximum).
                let tx = self.advertising_data.get_or_insert_with(Vec::new);
                tx.clear();
                tx.extend_from_slice(data);
                if debug {
                    let fields = esp_soc::ble::peer::advertising_fields(tx).into_iter()
                        .filter(|f| f.starts_with("service=")).collect::<Vec<_>>().join(" ");
                    eprintln!("[rwble] ADV type={pdu} len={len} {fields}");
                }
                self.ble_raw |= END_IRQ;
            }
            1 if matches!(em[cs] & 15, 5 | 9) => {
                // Page and inquiry scans expire without an incoming frame.
                let slots = word(cs + 26) & 0x7fff;
                if debug { eprintln!("[rwbt] scan mode={} slots={slots}", em[cs] & 15); }
                self.scan_end = Some((self.link / SLOT + u64::from(slots.max(1))).saturating_mul(SLOT));
            }
            _ => return false,
        }
        em[entry] &= !15;
        true
    }

    fn target_delay(link: u64, target: u32) -> u64 {
        let slot = (link / SLOT) as u32;
        let slots = target.wrapping_sub(slot) & SLOT_MASK;
        (u64::from(slots) * SLOT).saturating_sub(link % SLOT)
    }

    // Absolute deadlines in reference cycles, so short MMIO ticks do not lose phase.
    fn schedule(&mut self) {
        if self.stopped { return; }
        let mut delay = NEVER;
        if self.ram.read(0) & ENABLE != 0 || self.slots && self.raw & SLOT_IRQ == 0 {
            delay = SLOT - self.link % SLOT;
        }
        for (reg, bit, shift) in [(FINE, FINE_IRQ, 0), (GROSS, GROSS_IRQ, 4)] {
            if self.armed & bit != 0 {
                let d = Self::target_delay(self.link, self.ram.read(reg) << shift);
                if d == 0 {
                    self.raw |= bit;
                    self.armed &= !bit;
                } else {
                    delay = delay.min(d);
                }
            }
        }
        self.next = self.now.saturating_add(delay);
    }

    fn sleep_control(&mut self, v: u32) {
        let control = v & 0x8000_0007;
        if let Some(lp) = self.sleeping {
            self.ram.write(SLEEP, control | SLEEP_ON);
            if v & SOFT_WAKE != 0 {
                self.next = self.next.min(lp.at(lp.elapsed(self.now).saturating_add(1)));
            }
            return;
        }
        self.ram.write(SLEEP, control & !SLEEP_ON);
        if v & CORRECT != 0 && self.stopped {
            let base = self.ram.read(BASE_CORR);
            let fine = self.ram.read(FINE_CORR) & 0x3ff;
            if base & (1 << 31) != 0 {
                self.link = self.link.wrapping_add(u64::from(base & 0x0fff_ffff) * HALF_SLOT);
            }
            if (1..625).contains(&fine) {
                self.link = self.link.wrapping_add(u64::from(625 - fine) * (CPU_HZ / 1_000_000));
            }
            self.stopped = false;
            self.slots = true;
            self.schedule();
        }
        if control & SLEEP_ON == 0 || self.stopped { return; }
        if let Some(lp) = LowPower::new(self.now, self.div, self.frac) {
            self.stopped = true;
            self.sleeping = Some(lp);
            self.next = lp.at(self.ram.read(TARGET));
            self.ram.write(SLEEP, control);
        }
    }

    /// The wake interrupt starts the ROM's correction sequence. The link clock
    /// stays frozen until that sequence supplies the elapsed half-slots and phase.
    pub(crate) fn advance(&mut self, cycles: u64) -> bool {
        let old = self.link;
        self.now += cycles;
        if !self.stopped { self.link = self.link.wrapping_add(cycles); }
        if self.now < self.next { return false; }
        let before = self.irq_sources();
        if let Some(lp) = self.sleeping.take() {
            self.ram.write(DURATION, lp.elapsed(self.next));
            self.ram.write(SLEEP, self.ram.read(SLEEP) & !SLEEP_ON);
            self.next = NEVER;
            self.raw |= SLEEP_IRQ;
        } else {
            if self.scan_end.is_some_and(|end| self.link >= end) {
                self.scan_end = None;
                self.raw |= FRAME_IRQ;
            }
            if self.ram.read(0) & ENABLE != 0 && cycles >= SLOT - old % SLOT {
                self.exchange = Some((self.link / SLOT) as usize & 15);
            }
            if self.slots && cycles >= SLOT - old % SLOT { self.raw |= SLOT_IRQ; }
            for (reg, bit, shift) in [(FINE, FINE_IRQ, 0), (GROSS, GROSS_IRQ, 4)] {
                if self.armed & bit != 0 && Self::target_delay(old, self.ram.read(reg) << shift) <= cycles {
                    self.raw |= bit;
                    self.armed &= !bit;
                }
            }
            self.schedule();
        }
        before != self.irq_sources()
    }
}

impl Device for Rwbt {
    fn read(&mut self, off: u32) -> u32 {
        match off {
            0x210 => self.ble_raw & self.ram.read(BLE + MASK),
            0x214 => self.ble_raw,
            0x218 => 0,
            RAW => self.raw,
            STATUS => self.raw & self.ram.read(MASK),
            ACK => 0,
            SLEEP if self.sleeping.is_some() => self.ram.read(SLEEP) | ASLEEP,
            DURATION => self.sleeping.map_or_else(|| self.ram.read(DURATION), |lp| lp.elapsed(self.now)),
            _ => self.ram.read(off),
        }
    }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect {
        match off {
            0 => {
                if v & SW_TRIGGER != 0 { self.raw |= SW_IRQ; }
                self.ram.write(0, v & !SW_TRIGGER);
                if v & ENABLE == 0 { self.scan_end = None; }
                self.schedule();
            }
            0x210 | 0x214 => {}
            0x218 => self.ble_raw &= !v,
            STATUS | RAW | DURATION => {}
            ACK => { self.raw &= !v; self.schedule(); }
            SLEEP => self.sleep_control(v),
            TARGET if self.sleeping.is_some() => {}
            GROSS | FINE => {
                let (bit, shift) = if off == GROSS { (GROSS_IRQ, 4) } else { (FINE_IRQ, 0) };
                self.ram.write(off, v & (SLOT_MASK >> shift));
                self.armed |= bit;
                self.schedule();
            }
            _ => self.ram.write(off, v),
        }
        WriteEffect::NONE
    }
    fn irq_sources(&self) -> u64 {
        u64::from(self.raw & self.ram.read(MASK) != 0)
            | (u64::from(self.ble_raw & self.ram.read(BLE + MASK) != 0) << 1)
    }
    fn next_deadline(&self) -> Option<u64> { (self.next != NEVER).then(|| self.next.saturating_sub(self.now)) }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::periph::Peripherals;

    #[test]
    fn sleep_soft_wakeup_and_correction_drive_the_matrix() {
        let mut p = Peripherals::new([0; 6]);
        let bt = 0x3ff7_1000;
        p.write32(0x3ff0_011c, 5); // PRO ETS_RWBT_INTR_SOURCE
        p.write32(0x3ff0_0230, 11); // APP ETS_RWBT_INTR_SOURCE
        p.write32(0x3ff0_00d8, 1 << 26); // XTAL, 40 MHz / 80 = 500 kHz
        p.write32(0x3ff0_00d4, 79);
        p.tick(SLOT);
        p.write32(bt + TARGET, 100_000);
        p.write32(bt + MASK, SLEEP_IRQ);
        p.write32(bt + SLEEP, 0x8000_0007);
        assert_eq!(p.read32(bt + SLEEP), 0x8000_8007);
        p.tick(SLOT + 1);
        assert_eq!(p.read32(bt + DURATION), 312);
        p.write32(bt + SLEEP, 0x8000_8007 | SOFT_WAKE);
        assert_eq!(p.cycles_until_timer(), 239);
        p.tick(238);
        assert_eq!(p.cpu_lines(0), 0);
        assert!(p.tick(1));
        assert_eq!(p.cpu_lines(0), 1 << 5);
        assert_eq!(p.cpu_lines(1), 1 << 11);
        assert_eq!(p.read32(bt + SLEEP), 0x8000_0003);
        assert_eq!(p.read32(bt + DURATION), 313);
        p.write32(bt + 0x1c, 1 << 31);
        assert_eq!(p.read32(bt + 0x1c), 2, "link frozen until correction");
        p.write32(bt + BASE_CORR, (1 << 31) | 2);
        p.write32(bt + FINE_CORR, 624);
        p.write32(bt + SLEEP, CORRECT);
        p.write32(bt + 0x1c, 1 << 31);
        assert_eq!(p.read32(bt + 0x1c), 4);
        assert_eq!(p.read32(bt + 0x20), 623);
        p.write32(bt + ACK, SLEEP_IRQ);
        p.write32(bt + MASK, SLOT_IRQ);
        assert_eq!(p.cpu_lines(0), 0);
        p.tick(SLOT - 241);
        assert_eq!(p.cpu_lines(0), 0);
        assert!(p.tick(1));
        assert_eq!(p.cpu_lines(0), 1 << 5);
        p.write32(bt + ACK, SLOT_IRQ);
        assert_eq!(p.cpu_lines(1), 0);
    }

    #[test]
    fn natural_sleep_timeout_latches_clock_target_and_raw_event() {
        let mut bt = Rwbt { frac: 1 << 27, ..Rwbt::default() };
        bt.write(TARGET, 3);
        bt.write(SLEEP, SLEEP_ON);
        bt.write(TARGET, 1);
        bt.frac = 1 << 26;
        assert_eq!(bt.next_deadline(), Some(21_973));
        bt.advance(21_972);
        assert_eq!(bt.read(DURATION), 2);
        bt.advance(1_000_000);
        assert_eq!(bt.read(DURATION), 3);
        assert_eq!(bt.read(RAW), SLEEP_IRQ);
        assert_eq!(bt.read(STATUS), 0);
        bt.write(MASK, SLEEP_IRQ);
        assert_eq!(bt.read(STATUS), SLEEP_IRQ);
        bt.write(ACK, SLOT_IRQ);
        assert_eq!(bt.irq_sources(), 1);
        bt.write(ACK, SLEEP_IRQ);
        assert_eq!(bt.irq_sources(), 0);
    }

    #[test]
    fn fine_and_gross_cross_wrap_ack_and_rearm() {
        let mut bt = Rwbt::default();
        bt.advance((u64::from(SLOT_MASK) + 1) * SLOT - 100);
        bt.write(FINE, 1);
        bt.write(GROSS, 0);
        bt.write(MASK, FINE_IRQ | GROSS_IRQ);
        assert_eq!(bt.next_deadline(), Some(100));
        assert!(bt.advance(100));
        assert_eq!(bt.read(RAW), GROSS_IRQ);
        bt.write(ACK, GROSS_IRQ);
        assert_eq!(bt.next_deadline(), Some(SLOT));
        assert!(bt.advance(SLOT * 2));
        assert_eq!(bt.read(STATUS), FINE_IRQ);
        bt.write(ACK, FINE_IRQ);
        assert_eq!(bt.next_deadline(), None);
        bt.write(FINE, 2);
        assert_eq!(bt.read(STATUS), FINE_IRQ);
    }

    #[test]
    fn advertising_reads_guest_exchange_memory_only_at_the_scheduled_slot() {
        use crate::bus::SocBus;
        use emu_core::Bus;

        let mut b = SocBus::new(0, [0; 6]);
        let bt = 0x3ff7_1000;
        let em = 0x3ffb_0000;
        b.write32(0x3ff0_0120, 13).unwrap(); // PRO ETS_RWBLE_INTR_SOURCE
        b.write32(bt, ENABLE).unwrap();
        b.write32(bt + BLE, ENABLE).unwrap();
        b.write32(bt + BLE + MASK, END_IRQ).unwrap();
        // Slot 2, control structure, transmit descriptor, then an AD Flags field.
        b.write32(em + 8, 0x0100_0002).unwrap();
        b.write16(em + 0x116, 0x280).unwrap();
        b.write16(em + 0x282, 0x0900).unwrap();
        b.write16(em + 0x284, 0x500).unwrap();
        b.write32(em + 0x500, 0x0006_0102).unwrap();
        let slot = (SLOT / 6) as u32; // CPU still on 40 MHz XTAL
        b.tick(slot);
        assert_eq!(b.read32(bt + BLE + RAW).unwrap(), 0);
        assert_eq!(b.periph.ble_advertising_data(), None);
        b.tick(slot);
        assert_eq!(b.read32(em + 8).unwrap(), 0x0100_0000);
        b.write32(em + 0x500, 0).unwrap();
        assert_eq!(b.periph.ble_advertising_data(), Some([2, 1, 6].as_slice()));
        assert_eq!(b.read32(bt + BLE + STATUS).unwrap(), END_IRQ);
        assert_eq!(b.periph.cpu_lines(0), 1 << 13);
        b.write32(bt + BLE + ACK, END_IRQ).unwrap();
        assert_eq!(b.periph.cpu_lines(0), 0);

        // Bad control, descriptor and payload pointers must not complete an event.
        for (i, (cs, desc, data)) in [(0xfffe, 0x280, 0x500), (0x100, 0xfffe, 0x500),
                                     (0x100, 0x280, 0x7cd6)].into_iter().enumerate() {
            let at = em + 12 + 4 * i as u32;
            b.write32(at, cs << 16 | 2).unwrap();
            b.write16(em + 0x116, desc).unwrap();
            b.write16(em + 0x284, data).unwrap();
            b.tick(slot);
            assert_eq!(b.read32(bt + BLE + RAW).unwrap(), 0);
            assert_eq!(b.read32(at).unwrap(), cs << 16 | 2);
        }
    }

    #[test]
    fn scan_expires_and_displaced_events_can_request_software_interrupts() {
        use crate::bus::SocBus;
        use emu_core::Bus;

        let mut b = SocBus::new(0, [0; 6]);
        let bt = 0x3ff7_1000;
        let em = 0x3ffb_0000;
        b.write32(bt, ENABLE).unwrap();
        b.write32(bt + MASK, FRAME_IRQ | SW_IRQ).unwrap();
        b.write32(em + 4, 0x2100_0001).unwrap();
        b.write16(em + 0x2100, 9).unwrap();
        b.write16(em + 0x211a, 0x8002).unwrap();
        let slot = (SLOT / 6) as u32;
        b.tick(slot);
        b.tick(slot);
        assert_eq!(b.read32(bt + STATUS).unwrap(), 0);
        b.tick(slot);
        assert_eq!(b.read32(bt + STATUS).unwrap(), FRAME_IRQ);
        b.write32(bt, ENABLE | SW_TRIGGER).unwrap();
        assert_eq!(b.read32(bt).unwrap(), ENABLE);
        b.write32(bt + ACK, FRAME_IRQ).unwrap();
        assert_eq!(b.read32(bt + STATUS).unwrap(), SW_IRQ);
        b.write32(bt + ACK, SW_IRQ).unwrap();
        assert_eq!(b.read32(bt + STATUS).unwrap(), 0);
    }
}
