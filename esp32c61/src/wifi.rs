//! C61 STA MAC, mapped from ESP-IDF v5.5.5 esp32c61/libpp.a and the rev100 ROM.
use esp_periph::RegRam;
use esp_soc::wifi::StationLink;

pub(crate) const BASE: u32 = 0x600a_4000;
pub(crate) const END: u32 = BASE + 0x2000;
// hal_now / ic_update_sta_tsf
pub(crate) const TIME: u32 = 0x600a_d800;
// modem/reg_base.h and modem/modem_syscon_reg.h
pub(crate) const MODEM_RESET: u32 = 0x600a_9c10;
pub(crate) const RESET_MAC: u32 = 1 << 9;
// soc/interrupts.h, ETS_WIFI_MAC_INTR_SOURCE
pub(crate) const SOURCE: usize = 0;

const INIT: u32 = 0xddc; // hal_init, bit 1 requests reset and bit 0 reports ready
const INT_ENABLE: u32 = 0xc40;
const INT_STATUS: u32 = 0xc48; // hal_mac_interrupt_get_event
const INT_CLEAR: u32 = 0xc4c; // hal_mac_interrupt_clr_event
const TX_EVENT: u32 = 1 << 7;
const RX_EVENT: u32 = 1 << 14;
const RX_CONTROL: u32 = 0x080; // hal_mac_rx_enable and hal_mac_rx_set_dscr_reload
const RX_ENABLE: u32 = 1 << 31;
const RX_BASE: u32 = 0x084;
const RX_NEXT: u32 = 0x088;
const RX_LAST: u32 = 0x08c;
const RX_LAST_FULL: u32 = 0xc70; // hal_mac_rx_get_last_dscr
const TX_ERROR_CLEAR: u32 = 0xcac; // hal_mac_clr_txq_state
const TX_ERROR: u32 = 0xcb0;
const TX_DONE_CLEAR: u32 = 0xcb4;
const TX_DONE: u32 = 0xcb8; // hal_mac_get_txq_state
const TX_QUEUE_0: u32 = 0xd6c; // hal_mac_txq_enable, 11 queues, stride 16
const TX_START: u32 = 3 << 30;
const DESC_OFFSET: u32 = 0x000f_ffff;
pub(crate) const DMA_BASE: u32 = 0x4080_0000;
// wDev_AppendRxBlocks: bits 13:0 capacity, 27:14 length, bit 30 data, bit 31 owner.
pub(crate) const DESC_LEN: u32 = 0x3fff;
pub(crate) const DESC_OWNER: u32 = 1 << 31;
// get_sublen_offset + wDev_ProcessRxSucData: 56 bytes before the 8-byte
// length/status footer in the absence of channel estimates or aggregation.
pub(crate) const RX_HEADER: usize = 64;

#[derive(Default)]
pub(crate) struct WifiMac {
    ram: [RegRam; 2],
    ready_at: Option<u64>,
    events: u32,
    rx_next: u32,
    tx_done: u32,
    tx_error: u32,
    pub link: StationLink,
    pub tx_pending: Vec<(u8, u32)>,
    pub tx_dma: u64,
    pub irq_acks: u64,
}

impl WifiMac {
    pub fn reset(&mut self) {
        let old = std::mem::take(self);
        self.link = old.link.surviving_mac_reset();
        self.tx_dma = old.tx_dma;
        self.irq_acks = old.irq_acks;
    }

    pub fn read(&self, off: u32, cycles: u64) -> u32 {
        match off {
            INIT => self.ram[0].read(off) | u32::from(self.ready_at.is_some_and(|at| cycles >= at)),
            INT_STATUS => self.events & self.ram[0].read(INT_ENABLE),
            INT_CLEAR | TX_DONE_CLEAR | TX_ERROR_CLEAR => 0,
            RX_NEXT => self.rx_next,
            RX_LAST => self.link.last_rx_desc() & DESC_OFFSET,
            RX_LAST_FULL => self.link.last_rx_desc(),
            TX_DONE => self.tx_done,
            TX_ERROR => self.tx_error,
            _ => self.ram[(off >> 12) as usize].read(off),
        }
    }

    pub fn write(&mut self, off: u32, value: u32, cycles: u64, read_dma_word: impl FnOnce(u32) -> u32) {
        match off {
            INIT => {
                if value & 2 != 0 {
                    self.reset();
                    self.ready_at = Some(cycles.saturating_add(crate::bus::CYCLES_PER_US));
                }
                self.ram[0].write(off, value & !3);
            }
            INT_CLEAR => {
                if self.events & value & (TX_EVENT | RX_EVENT) != 0 { self.irq_acks += 1; }
                self.events &= !value;
            }
            RX_BASE => {
                self.ram[0].write(off, value);
                if self.rx_next == 0 { self.rx_next = value & DESC_OFFSET; }
            }
            RX_CONTROL => {
                if value & 1 != 0 && self.rx_next == 0 {
                    // rev100 ROM wDev_AppendRxBlocks links new buffers from the old tail
                    // before pulsing reload. RX_BASE can still point to a consumed buffer.
                    let last = self.link.last_rx_desc();
                    let next = if last == 0 { self.ram[0].read(RX_BASE) } else { read_dma_word(last + 8) };
                    self.rx_next = next & DESC_OFFSET;
                }
                self.ram[0].write(off, value & !1);
            }
            TX_DONE_CLEAR => self.tx_done &= !value,
            TX_ERROR_CLEAR => self.tx_error &= !value,
            INT_STATUS | RX_NEXT | RX_LAST | RX_LAST_FULL | TX_DONE | TX_ERROR => {}
            _ => {
                let ram = &mut self.ram[(off >> 12) as usize];
                let queue = TX_QUEUE_0.wrapping_sub(off);
                if queue < 11 * 16 && queue.is_multiple_of(16)
                    && value & TX_START == TX_START && ram.read(off) & TX_START != TX_START
                {
                    self.tx_pending.push(((queue / 16) as u8, DMA_BASE | (value & DESC_OFFSET)));
                }
                ram.write(off, value);
            }
        }
    }

    pub fn rx_descriptor(&self) -> Option<u32> {
        (self.rx_next != 0 && self.ram[0].read(RX_CONTROL) & RX_ENABLE != 0).then_some(DMA_BASE | self.rx_next)
    }

    pub fn rx_filled(&mut self, desc: u32, next: u32) {
        self.link.rx_delivered(desc);
        self.rx_next = next & DESC_OFFSET;
        self.events |= RX_EVENT;
    }

    pub fn tx_complete(&mut self, queue: u8, success: bool) {
        let off = TX_QUEUE_0 - u32::from(queue) * 16;
        self.ram[0].write(off, self.ram[0].read(off) & !TX_START);
        if success {
            self.tx_dma += 1;
            self.tx_done |= 1 << queue;
        } else {
            self.tx_error |= 1 << queue;
        }
        self.events |= TX_EVENT;
    }

    pub fn irq(&self) -> bool { self.events & self.ram[0].read(INT_ENABLE) != 0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sta_dma_start_receive_ack_and_reset() {
        let mut mac = WifiMac::default();
        let ap = esp_soc::wifi::ApConfig::parse("ssid=c61-test").unwrap();
        mac.link.attach_new(ap, None, &Default::default());
        let no_dma = |_| panic!("unexpected DMA read");
        mac.write(INIT, 2, 123, no_dma);
        assert_eq!(mac.read(INIT, 123) & 1, 0);
        assert_eq!(mac.read(INIT, 123 + crate::bus::CYCLES_PER_US) & 1, 1);
        assert!(mac.link.on_air());

        mac.write(RX_BASE, 0x100, 0, no_dma);
        assert_eq!(mac.rx_descriptor(), None);
        mac.write(RX_CONTROL, RX_ENABLE | 1, 0, no_dma);
        let desc = DMA_BASE | 0x100;
        assert_eq!(mac.rx_descriptor(), Some(desc));
        mac.rx_filled(desc, DMA_BASE | 0x200);
        assert_eq!(mac.read(RX_LAST_FULL, 0), desc);
        assert_eq!(mac.read(RX_NEXT, 0), 0x200);
        assert!(!mac.irq());
        mac.write(INT_ENABLE, RX_EVENT | TX_EVENT, 0, no_dma);
        assert!(mac.irq());

        mac.write(TX_QUEUE_0 - 2 * 16, TX_START | 0x320, 0, no_dma);
        assert_eq!(std::mem::take(&mut mac.tx_pending), [(2, DMA_BASE | 0x320)]);
        mac.tx_complete(2, true);
        assert_eq!(mac.read(TX_DONE, 0), 1 << 2);
        assert_eq!(mac.read(INT_STATUS, 0), RX_EVENT | TX_EVENT);
        mac.write(INT_CLEAR, RX_EVENT, 0, no_dma);
        assert_eq!(mac.read(INT_STATUS, 0), TX_EVENT);
        mac.write(TX_DONE_CLEAR, 1 << 2, 0, no_dma);
        assert_eq!(mac.read(TX_DONE, 0), 0);

        mac.reset();
        assert!(mac.link.on_air());
        assert_eq!(mac.rx_descriptor(), None);
        assert_eq!(mac.read(RX_LAST_FULL, 0), 0);
        assert!(!mac.irq());
    }
}
