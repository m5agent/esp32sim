//! The CoreS3 LAN Module on the M-Bus SPI2 pins used by UIFlow2's LANModule.

use esp_soc::{board::{BoardEdge, SpiPins}, json::Json, net::VirtualNet, pins::PinRoutes};

use crate::periph::CPU_HZ;
use super::w5500_macraw::W5500MacRaw;

// UIFlow2 v2.5.3 M-Bus mapping in m5stack/libs/module/mbus.py and original m5cores3_lan_module_example.py.
const CS: u8 = 1;
const RESET: u8 = 0;
pub(super) const IRQ: u8 = 10;
const SCLK: u8 = 36;
const MOSI: u8 = 37;
const MISO: u8 = 35;
const POLL_CYCLES: u64 = CPU_HZ / 1000;

pub struct LanModule {
    chip: W5500MacRaw,
    net: VirtualNet,
    irq_high: bool,
    reset_held: bool,
    next_poll: u64,
    spi_transactions: u64,
}

impl LanModule {
    pub fn new() -> Self {
        Self {
            chip: W5500MacRaw::new(true),
            net: VirtualNet::new(false),
            irq_high: true,
            reset_held: false,
            next_poll: 0,
            spi_transactions: 0,
        }
    }

    pub fn network(&mut self, cycle: u64) -> &mut VirtualNet {
        self.next_poll = cycle.saturating_add(POLL_CYCLES);
        &mut self.net
    }

    pub fn irq_high(&self) -> bool { !self.chip.irq_low() }

    pub fn reset(&mut self) {
        self.chip.reset();
        if let Some(nat) = &mut self.net.nat {
            nat.abort_all();
        }
    }

    pub fn gpio(&mut self, routes: &PinRoutes<'_>) {
        let held = routes.software_pad_output(RESET) == Some(false);
        if held && !self.reset_held {
            self.reset();
        }
        self.reset_held = held;
    }

    pub fn spi(&mut self, cycle: u64, host: u8, pins: SpiPins, tx: &[u8], rx_len: usize) -> Option<Vec<u8>> {
        if host != 2 || pins.cs & (1 << CS) == 0 || pins.sclk & (1 << SCLK) == 0 {
            return None;
        }
        if self.reset_held || pins.mosi & (1 << MOSI) == 0 {
            return Some(vec![0xff; rx_len]);
        }
        self.spi_transactions += 1;
        let (mut rx, sent) = self.chip.transfer(tx, rx_len);
        if pins.miso != Some(MISO) {
            rx.fill(0xff);
        }
        if let Some(frame) = sent {
            for response in self.net.handle(&frame, time_us(cycle)) {
                self.chip.receive(&response);
            }
        }
        Some(rx)
    }

    pub fn deadline(&self) -> Option<u64> { self.net.nat.as_ref().map(|_| self.next_poll) }

    pub fn advance(&mut self, cycle: u64) {
        if self.deadline().is_some_and(|deadline| cycle >= deadline) {
            self.next_poll = cycle.saturating_add(POLL_CYCLES);
            if !self.reset_held {
                for frame in self.net.poll(time_us(cycle)) {
                    self.chip.receive(&frame);
                }
            }
        }
    }

    pub fn interrupt_edge(&mut self, cycle: u64) -> Option<BoardEdge> {
        let high = self.irq_high();
        if high == self.irq_high {
            return None;
        }
        self.irq_high = high;
        Some(BoardEdge { cycle, pin: IRQ, level: high })
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("spi-transactions", Json::counter(self.spi_transactions)),
            ("tx-frames", Json::counter(self.chip.tx_frames)),
            ("rx-frames", Json::counter(self.chip.rx_frames)),
            ("dhcp-acks", Json::counter(self.net.dhcp_acks)),
            ("arp-replies", Json::counter(self.net.arp_replies)),
        ])
    }
}

fn time_us(cycle: u64) -> u64 { cycle / (CPU_HZ / 1_000_000) }

#[cfg(test)]
mod tests {
    use super::*;
    use esp_periph::gpspi::GpSpi;

    const COMMON: u8 = 0;
    const SOCKET: u8 = 1;
    const TX_BUFFER: u8 = 2;
    const RX_BUFFER: u8 = 3;
    const LAN_PINS: SpiPins = SpiPins { sclk: 1 << SCLK, mosi: 1 << MOSI, cs: 1 << CS, miso: Some(MISO) };

    fn spi(
        module: &mut LanModule, pins: SpiPins, block: u8, offset: u16, write: &[u8], read_len: usize,
    ) -> Vec<u8> {
        let mut spi = GpSpi::with_host(2);
        let read = read_len != 0;
        let user = (1 << 31) | (1 << 30) | if read { 1 << 28 } else { 1 << 27 };
        spi.write(0x10, user);
        spi.write(0x14, 7 << 27);
        spi.write(0x18, (15 << 28) | u32::from(offset.swap_bytes()));
        let control = block << 3 | if read { 0 } else { 4 };
        spi.write(0x04, u32::from(control) << 24);
        spi.write(0x1c, (read_len.max(write.len()) as u32 * 8) - 1);
        for (index, chunk) in write.chunks(4).enumerate() {
            let mut word = [0; 4];
            word[..chunk.len()].copy_from_slice(chunk);
            spi.write(0x98 + index as u32 * 4, u32::from_le_bytes(word));
        }
        spi.write(0, 1 << 24);
        let transfer = spi.take_transfer().unwrap();
        let rx = module.spi(1, 2, pins, &transfer.tx, transfer.rx_len).unwrap_or_else(|| vec![0xff; read_len]);
        spi.finish_transfer(transfer, &rx);
        (0..read_len).map(|i| spi.w[i / 4].to_le_bytes()[i % 4]).collect()
    }

    fn write(module: &mut LanModule, block: u8, offset: u16, data: &[u8]) {
        spi(module, LAN_PINS, block, offset, data, 0);
    }

    fn read(module: &mut LanModule, block: u8, offset: u16, count: usize) -> Vec<u8> {
        spi(module, LAN_PINS, block, offset, &[], count)
    }

    #[test]
    fn dhcp_packet_crosses_gpspi_and_returns_through_irq_and_macraw_fifo() {
        let mut module = LanModule::new();
        assert_eq!(read(&mut module, COMMON, 0x39, 1), [4]);
        let unrouted = SpiPins { cs: 1 << 4, ..LAN_PINS };
        assert_eq!(spi(&mut module, unrouted, COMMON, 0x39, &[], 1), [0xff]);
        let wrong_miso = SpiPins { miso: Some(34), ..LAN_PINS };
        assert_eq!(spi(&mut module, wrong_miso, COMMON, 0x39, &[], 1), [0xff]);
        write(&mut module, COMMON, 0x18, &[1]);
        write(&mut module, SOCKET, 0x2c, &[4]);
        write(&mut module, SOCKET, 0, &[0x84]);
        write(&mut module, SOCKET, 1, &[1]);

        let mut request = [0; 14 + 20 + 8 + 244];
        request[..6].fill(0xff);
        request[6..12].copy_from_slice(&[2, 0, 0, 0, 0, 1]);
        request[12..14].copy_from_slice(&0x0800u16.to_be_bytes());
        let ip = &mut request[14..];
        ip[0] = 0x45;
        ip[2..4].copy_from_slice(&272u16.to_be_bytes());
        ip[8] = 64;
        ip[9] = 17;
        ip[16..20].fill(0xff);
        let udp = &mut ip[20..];
        udp[..6].copy_from_slice(&[0, 68, 0, 67, 0, 252]);
        let dhcp = &mut udp[8..];
        dhcp[0..12].copy_from_slice(&[1, 1, 6, 0, 1, 2, 3, 4, 0, 0, 0x80, 0]);
        dhcp[236..].copy_from_slice(&[0x63, 0x82, 0x53, 0x63, 53, 1, 3, 255]);
        for (index, chunk) in request.chunks(64).enumerate() {
            write(&mut module, TX_BUFFER, (index * 64) as u16, chunk);
        }
        write(&mut module, SOCKET, 0x24, &(request.len() as u16).to_be_bytes());
        write(&mut module, SOCKET, 1, &[0x20]);

        let edge = module.interrupt_edge(2).unwrap();
        assert_eq!((edge.pin, edge.level), (IRQ, false));
        assert_eq!(module.net.dhcp_acks, 1);
        assert_eq!(read(&mut module, SOCKET, 0x26, 2), 344u16.to_be_bytes());
        assert_eq!(read(&mut module, RX_BUFFER, 0, 2), 344u16.to_be_bytes());
        assert_eq!(read(&mut module, RX_BUFFER, 42 + 2 + 4, 4), [1, 2, 3, 4]);
        assert_eq!(read(&mut module, RX_BUFFER, 42 + 2 + 240, 3), [53, 1, 5]);
        write(&mut module, SOCKET, 2, &[4]);
        assert!(module.interrupt_edge(3).unwrap().level);
        write(&mut module, SOCKET, 0x28, &344u16.to_be_bytes());
        write(&mut module, SOCKET, 1, &[0x40]);
        assert_eq!(read(&mut module, SOCKET, 0x26, 2), [0, 0]);
    }
}
