//! C6 BLE link-controller scheduler and legacy advertising transmit DMA.
//! The offsets are inferred from the C6 controller library in ESP-IDF v5.5.5
//! (`components/bt/controller/lib_esp32c6`); the C3 uses a different scheduler.
use crate::periph::CPU_HZ;
use esp_periph::{Device, RegRam, WriteEffect};

const CYCLES_PER_US: u64 = CPU_HZ / 1_000_000;

const START: u32 = 0x028;
const CLOCK_ENABLE: u32 = 0x030;
const INT_ENABLE: u32 = 0x304;
const INT_CLEAR: u32 = 0x308;
const INT_STATUS: u32 = 0x30c;
const INT2_CLEAR: u32 = 0x318;
const INT2_STATUS: u32 = 0x31c;
const PUBLIC_ADDR: u32 = 0x80c;
const NEXT_ENTRY: u32 = 0x8fc;
const CURRENT_ENTRY: u32 = 0x900;
const PREVIOUS_ENTRY: u32 = 0x904;
const ENTRY_LOCK: u32 = 0x90c;
const CLOCK_VALUE: u32 = 0x924;
const CLOCK_LOAD: u32 = 0x928;
const CLOCK_PRESET: u32 = 0x92c;

const REQUEST: u32 = 1 << 31;
// r_ble_lll_sched_update_cur_entry checks bit 29 after the busy bit. Until
// the current pointer is valid it treats the writeback pointer as current.
const CURRENT_VALID: u32 = 1 << 29;
const PTR_MASK: u32 = (1 << 20) - 1;
const EVENT_END: u32 = 1 << 21;
const ENTRY_RESULT: u32 = 40;
const ADV_ACCESS_ADDRESS: u32 = 0x8e89bed6;

#[derive(Default)]
pub(crate) struct BleMac {
    ram: RegRam,
    state: Option<Box<State>>,
}

#[derive(Default)]
struct State {
    observe: bool,
    now: u64,
    clock_base: u32,
    clock_at: u64,
    irq: u32,
    current: u32,
    previous: u32,
    deadline: Option<u64>,
    end: bool,
}

impl State {
    fn clock_value(&self, now: u64) -> u32 {
        self.clock_base
            .wrapping_add(((now - self.clock_at) / CYCLES_PER_US) as u32)
    }
}

struct Advertising<'a> {
    channel: u8,
    header: u8,
    addr: [u8; 6],
    data: &'a [u8],
}

fn word(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap())
}

// The C6 controller uses 20-bit byte pointers into its DMA SRAM region. Reject
// null, unaligned, and out-of-range pointers before following guest links.
fn dma(sram: &[u8], ptr: u32, len: usize) -> Option<&[u8]> {
    let offset = (ptr & PTR_MASK) as usize;
    if offset == 0 || offset & 3 != 0 {
        return None;
    }
    sram.get(offset..offset + len)
}

impl BleMac {
    pub(crate) fn enable(&mut self, observe: bool) {
        self.state = Some(Box::new(State {
            observe,
            ..State::default()
        }));
    }
    pub(crate) fn enabled(&self) -> bool {
        self.state.is_some()
    }
    pub(crate) fn observing(&self) -> bool {
        self.state.as_ref().is_some_and(|s| s.observe)
    }
    pub(crate) fn reset(&mut self, now: u64) {
        if let Some(s) = self.state.as_mut() {
            **s = State {
                observe: s.observe,
                now,
                clock_at: now,
                ..State::default()
            };
            self.ram = RegRam::new();
        }
    }
    pub(crate) fn set_now(&mut self, now: u64) {
        if let Some(s) = &mut self.state {
            s.now = now;
        }
    }
    pub(crate) fn deadline(&self) -> Option<u64> {
        let s = self.state.as_ref()?;
        if self.ram.read(ENTRY_LOCK) & REQUEST != 0 && !s.end {
            None
        } else {
            s.deadline
        }
    }

    fn advertising<'a>(&self, entry: &[u8], sram: &'a [u8]) -> Option<Advertising<'a>> {
        // r_ble_lll_adv_sched_first_pri_event: frequency code in [14:8].
        let channel = match (word(entry, 20) >> 8) & 0x7f {
            0 => 37,
            24 => 38,
            78 => 39,
            _ => return None,
        };
        // r_ble_lll_adv_alloc_sch_items inserts the link-state pointer at +4.
        // r_ble_lll_adv_reset_link_state uses its +0 for (TX buffer header + 4),
        // +36[25:24] for own address kind and +48 for the access address.
        let link = dma(sram, word(entry, 4), 52)?;
        if word(link, 48) != ADV_ACCESS_ADDRESS {
            return None;
        }
        let own_addr = (word(link, 36) >> 24) & 3;
        if own_addr > 1 {
            return None;
        }
        let tx = dma(sram, word(link, 0), 8)?;
        let packet = dma(sram, word(tx, 4), 18)?;
        // The legacy TX buffer holds the LL header and AD data; the hardware
        // inserts AdvA from the address registers (r_ble_phy_set_dev_address).
        let header = packet[16];
        let length = packet[17] as usize;
        if !matches!(header & 0xf, 0 | 2 | 6) || !(6..=37).contains(&length) {
            return None;
        }
        let data = &dma(sram, word(tx, 4), 18 + length - 6)?[18..];
        let reg = PUBLIC_ADDR + own_addr * 8;
        let mut addr = [0; 6];
        addr[..4].copy_from_slice(&self.ram.read(reg).to_le_bytes());
        addr[4..].copy_from_slice(&self.ram.read(reg + 4).to_le_bytes()[..2]);
        Some(Advertising {
            channel,
            header: (header & !(1 << 6)) | ((own_addr as u8) << 6),
            addr,
            data,
        })
    }

    /// Called on a scheduler deadline. Completion returns the SRAM writeback
    /// address and result. The bus commits the DMA write before presenting IRQ.
    pub(crate) fn service(&mut self, sram: &[u8], now: u64) -> Option<(u32, u32)> {
        let s = self.state.as_mut()?;
        s.now = now;
        s.deadline?;
        let Some(entry) = dma(sram, s.current, 52) else {
            s.current = 0;
            s.deadline = None;
            s.end = false;
            return None;
        };
        if s.end {
            s.previous = s.current;
            s.current = word(entry, 0) & PTR_MASK;
            s.end = false;
            s.deadline = (s.current != 0).then_some(now);
            s.irq |= EVENT_END;
            // The driver sets result bit 13 when rearming a schedule.
            // r_ble_lll_recycle_sch_in_task expects it cleared by writeback.
            // r_ble_lll_adv_recycle_sch_item treats bits 0/1/30/31 as errors.
            return Some((crate::bus::SRAM_LOW + s.previous + ENTRY_RESULT, 0));
        }

        // r_ble_lll_sched_resume_skipped_entry compares +8 with the 1-MHz
        // link-controller clock. Wrap comparisons use signed 32-bit deltas.
        let start = word(entry, 8).wrapping_sub(s.clock_value(now)) as i32;
        if start > 0 {
            s.deadline = Some(now + start as u64 * CYCLES_PER_US);
            return None;
        }

        let observe = s.observe;
        let packet = self.advertising(entry, sram);
        let s = self.state.as_mut().unwrap();
        let Some(packet) = packet else {
            // Leave an unsupported exchange uncompleted. The guest must
            // handle it via its normal timeout or controller-reset path.
            s.current = 0;
            s.deadline = None;
            return None;
        };
        // 1M PHY: preamble, access address, two-byte header and three-byte CRC.
        let airtime = (16 + packet.data.len()) as u64 * 8;
        let remaining = word(entry, 48).wrapping_sub(s.clock_value(now)) as i32;
        s.end = true;
        s.deadline = Some(now + airtime.max(remaining.max(0) as u64) * CYCLES_PER_US);
        if observe {
            let mut pdu = Vec::with_capacity(8 + packet.data.len());
            pdu.extend_from_slice(&[packet.header, (packet.data.len() + 6) as u8]);
            pdu.extend_from_slice(&packet.addr);
            pdu.extend_from_slice(packet.data);
            eprintln!(
                "[ble-observer] rx channel={} us={} aa={ADV_ACCESS_ADDRESS:08x} pdu={}",
                packet.channel,
                now / CYCLES_PER_US,
                esp_soc::ble::peer::hex(&pdu)
            );
        }
        None
    }
}

impl Device for BleMac {
    fn read(&mut self, off: u32) -> u32 {
        let Some(s) = &self.state else {
            return self.ram.read(off);
        };
        match off {
            START | INT_CLEAR | INT2_CLEAR | INT2_STATUS => 0,
            INT_STATUS => s.irq & self.ram.read(INT_ENABLE),
            CURRENT_ENTRY => {
                s.current
                    | if s.current != 0 {
                        REQUEST | CURRENT_VALID
                    } else {
                        0
                    }
            }
            PREVIOUS_ENTRY => s.previous,
            CLOCK_VALUE => s.clock_value(s.now),
            _ => self.ram.read(off),
        }
    }

    fn write(&mut self, off: u32, v: u32) -> WriteEffect {
        let Some(s) = &mut self.state else {
            self.ram.write(off, v);
            return WriteEffect::NONE;
        };
        match off {
            START if v & 1 != 0 && self.ram.read(CLOCK_ENABLE) & 1 != 0 => {
                if s.current == 0 {
                    s.current = self.ram.read(NEXT_ENTRY) & PTR_MASK;
                    // A fresh chain starts with both cursors on its head.
                    // The driver must retain that descriptor until the first
                    // writeback advances the current cursor.
                    s.previous = s.current;
                    s.deadline = (s.current != 0).then_some(s.now);
                }
            }
            CLOCK_ENABLE if v & 1 == 0 => {
                self.ram.write(off, v);
                s.current = 0;
                s.deadline = None;
                s.end = false;
            }
            INT_CLEAR => s.irq &= !v,
            CLOCK_LOAD => {
                if v & REQUEST != 0 {
                    s.clock_base = self.ram.read(CLOCK_PRESET);
                    s.clock_at = s.now;
                }
                self.ram.write(off, v & !REQUEST);
            }
            START | INT_STATUS | INT2_CLEAR | INT2_STATUS | CURRENT_ENTRY | PREVIOUS_ENTRY
            | CLOCK_VALUE => {}
            _ => self.ram.write(off, v),
        }
        WriteEffect::NONE
    }

    fn irq_sources(&self) -> u64 {
        u64::from(
            self.state
                .as_ref()
                .is_some_and(|s| s.irq & self.ram.read(INT_ENABLE) != 0),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn put(sram: &mut [u8], at: usize, value: u32) {
        sram[at..at + 4].copy_from_slice(&value.to_le_bytes());
    }

    #[test]
    fn tx_uses_guest_dma_address_channel_and_payload_and_raises_end_after_airtime() {
        let mut ram = vec![0; 0x500];
        put(&mut ram, 0x108, 100);
        put(&mut ram, 0x104, 0x200);
        put(&mut ram, 0x114, 24 << 8);
        put(&mut ram, 0x130, 500);
        put(&mut ram, 0x200, 0x304);
        put(&mut ram, 0x230, ADV_ACCESS_ADDRESS);
        put(&mut ram, 0x308, 0x400);
        ram[0x410..0x415].copy_from_slice(&[6, 9, 2, 1, 6]);

        let mut mac = BleMac::default();
        mac.enable(false);
        mac.write(PUBLIC_ADDR, 0x0403_0201);
        mac.write(PUBLIC_ADDR + 4, 0x0605);
        let ad = mac.advertising(&ram[0x100..0x134], &ram).unwrap();
        assert_eq!(
            (ad.channel, ad.header, ad.addr, ad.data),
            (38, 6, [1, 2, 3, 4, 5, 6], &[2, 1, 6][..])
        );

        mac.write(CLOCK_ENABLE, 1);
        mac.write(NEXT_ENTRY, 0x100);
        mac.write(INT_ENABLE, EVENT_END);
        mac.write(START, 1);
        assert_eq!(mac.read(CURRENT_ENTRY), REQUEST | CURRENT_VALID | 0x100);
        assert_eq!(mac.read(PREVIOUS_ENTRY), 0x100);
        assert_eq!(mac.service(&ram, 0), None);
        assert_eq!(mac.deadline(), Some(100 * CYCLES_PER_US));
        assert_eq!(mac.service(&ram, 100 * CYCLES_PER_US), None);
        assert_eq!(mac.irq_sources(), 0);
        assert_eq!(mac.deadline(), Some(500 * CYCLES_PER_US));
        assert_eq!(
            mac.service(&ram, 500 * CYCLES_PER_US),
            Some((crate::bus::SRAM_LOW + 0x128, 0))
        );
        assert_eq!(mac.read(CURRENT_ENTRY), 0);
        assert_eq!(mac.read(PREVIOUS_ENTRY), 0x100);
        assert_eq!(mac.read(INT_STATUS), EVENT_END);
        assert_eq!(mac.irq_sources(), 1);
        mac.write(INT_ENABLE, 0);
        assert_eq!(mac.irq_sources(), 0);
        mac.write(INT_ENABLE, EVENT_END);
        assert_eq!(mac.irq_sources(), 1);
        mac.write(INT_CLEAR, EVENT_END);
        assert_eq!(mac.irq_sources(), 0);
        assert_eq!(mac.read(INT_STATUS), 0);

        mac.write(NEXT_ENTRY, 0x180);
        mac.write(START, 1);
        assert_eq!(mac.read(CURRENT_ENTRY), REQUEST | CURRENT_VALID | 0x180);
        assert_eq!(mac.read(PREVIOUS_ENTRY), 0x180);
    }

    #[test]
    fn reset_cancels_tx_and_mac_clock_wraps_after_load() {
        let mut mac = BleMac::default();
        mac.enable(false);
        let now = 42 * CYCLES_PER_US;
        mac.set_now(now);
        mac.write(CLOCK_PRESET, u32::MAX - 1);
        mac.write(CLOCK_LOAD, REQUEST | 4);
        assert_eq!(mac.read(CLOCK_LOAD), 4);
        mac.set_now(now + 3 * CYCLES_PER_US);
        assert_eq!(mac.read(CLOCK_VALUE), 1);
        mac.write(CLOCK_ENABLE, 1);
        mac.write(NEXT_ENTRY, 0xffffc);
        mac.write(START, 1);
        assert!(mac.deadline().is_some());
        assert_eq!(mac.service(&[0; 512], now + 3 * CYCLES_PER_US), None);
        assert_eq!(mac.read(CURRENT_ENTRY), 0);
        assert_eq!(mac.irq_sources(), 0);
        mac.write(START, 1);
        mac.reset(now + 3 * CYCLES_PER_US);
        assert_eq!(mac.deadline(), None);
        assert_eq!(mac.read(CLOCK_VALUE), 0);
    }
}
