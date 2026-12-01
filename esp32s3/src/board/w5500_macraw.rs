//! W5500 SPI controller in socket 0 MACRAW mode, as used by the ESP-IDF Ethernet driver.

const COMMON: u8 = 0;
const SOCKET: u8 = 1;
const TX_BUFFER: u8 = 2;
const RX_BUFFER: u8 = 3;

const MODE: u16 = 0x00;
const INTERRUPT: u16 = 0x02;
const STATUS: u16 = 0x04;
const PHY_CONFIG: u16 = 0x2e;
const SOCKET_IRQ_MASK: u16 = 0x18;
const RX_BUFFER_SIZE: u16 = 0x1e;
const TX_BUFFER_SIZE: u16 = 0x1f;
const TX_FREE: u16 = 0x20;
const TX_READ: u16 = 0x22;
const TX_WRITE: u16 = 0x24;
const RX_PENDING: u16 = 0x26;
const RX_READ: u16 = 0x28;
const RX_WRITE: u16 = 0x2a;
const IRQ_MASK: u16 = 0x2c;
const IRQ_RX: u8 = 0x04;
const IRQ_TIMEOUT: u8 = 0x08;
const IRQ_SENT: u8 = 0x10;

const MACRAW: u8 = 0x04;
const MACRAW_OPEN: u8 = 0x42;
const MIN_FRAME: usize = 60;
const MAX_FRAME: usize = 1518;
const RAM: usize = 16 * 1024;

struct Ring {
    bytes: Vec<u8>,
    capacity: u16,
    read: u16,
    write: u16,
}

impl Ring {
    fn new() -> Self {
        Self { bytes: vec![0; RAM], capacity: 2048, read: 0, write: 0 }
    }

    fn clear(&mut self) {
        self.bytes.fill(0);
        self.capacity = 2048;
        self.read = 0;
        self.write = 0;
    }

    fn size(&self) -> u8 { (self.capacity / 1024) as u8 }

    fn resize(&mut self, kib: u8) {
        if matches!(kib, 0 | 1 | 2 | 4 | 8 | 16) {
            self.capacity = u16::from(kib) * 1024;
        }
    }

    fn pending(&self) -> u16 { self.write.wrapping_sub(self.read) }

    fn free(&self) -> u16 { self.capacity.saturating_sub(self.pending()) }

    fn offset(&self, ptr: u16) -> usize {
        usize::from(ptr & (self.capacity - 1))
    }

    fn byte(&self, ptr: u16) -> u8 {
        if self.capacity == 0 { 0xff } else { self.bytes[self.offset(ptr)] }
    }

    fn set_byte(&mut self, ptr: u16, byte: u8) {
        if self.capacity != 0 {
            let offset = self.offset(ptr);
            self.bytes[offset] = byte;
        }
    }

    fn copy_out(&self, ptr: u16, count: u16) -> Vec<u8> {
        (0..count).map(|offset| self.byte(ptr.wrapping_add(offset))).collect()
    }

    fn push(&mut self, data: &[u8]) {
        for &byte in data {
            self.set_byte(self.write, byte);
            self.write = self.write.wrapping_add(1);
        }
    }
}

pub struct W5500MacRaw {
    common: [u8; 0x3a],
    mode: u8,
    opened: bool,
    irq: u8,
    irq_mask: u8,
    rx: Ring,
    tx: Ring,
    rx_read_register: u16,
    cable_connected: bool,
    pub tx_frames: u64,
    pub rx_frames: u64,
}

impl W5500MacRaw {
    pub fn new(cable_connected: bool) -> Self {
        let mut chip = Self {
            common: [0; 0x3a], mode: 0, opened: false, irq: 0, irq_mask: 0xff,
            tx: Ring::new(), rx: Ring::new(), rx_read_register: 0, cable_connected,
            tx_frames: 0, rx_frames: 0,
        };
        chip.reset();
        chip
    }

    pub fn reset(&mut self) {
        self.common.fill(0);
        self.common[0x19..0x1b].copy_from_slice(&2000u16.to_be_bytes());
        self.common[0x1b] = 8;
        self.common[usize::from(PHY_CONFIG)] = 0xb8;
        self.mode = 0;
        self.opened = false;
        self.irq = 0;
        self.irq_mask = 0xff;
        self.tx.clear();
        self.rx.clear();
        self.rx_read_register = 0;
    }

    fn link(&self) -> bool {
        let phy = self.common[usize::from(PHY_CONFIG)];
        self.cable_connected && phy & 0x80 != 0 && phy & 0x78 != 0x70
    }

    pub fn irq_low(&self) -> bool {
        self.common[usize::from(SOCKET_IRQ_MASK)] & 1 != 0 && self.irq & self.irq_mask != 0
    }

    fn read(&self, block: u8, offset: u16) -> u8 {
        match (block, offset) {
            (COMMON, 0x17) => u8::from(self.irq != 0),
            (COMMON, 0x39) => 4,
            (COMMON, PHY_CONFIG) => self.common[usize::from(offset)] | if self.link() { 7 } else { 0 },
            (COMMON, _) => self.common.get(usize::from(offset)).copied().unwrap_or(0),
            (SOCKET, MODE) => self.mode,
            (SOCKET, INTERRUPT) => self.irq,
            (SOCKET, STATUS) if self.opened => MACRAW_OPEN,
            (SOCKET, RX_BUFFER_SIZE) => self.rx.size(),
            (SOCKET, TX_BUFFER_SIZE) => self.tx.size(),
            (SOCKET, TX_FREE..=0x21) => self.tx.free().to_be_bytes()[usize::from(offset - TX_FREE)],
            (SOCKET, TX_READ..=0x23) => self.tx.read.to_be_bytes()[usize::from(offset - TX_READ)],
            (SOCKET, TX_WRITE..=0x25) => self.tx.write.to_be_bytes()[usize::from(offset - TX_WRITE)],
            (SOCKET, RX_PENDING..=0x27) => self.rx.pending().to_be_bytes()[usize::from(offset - RX_PENDING)],
            (SOCKET, RX_READ..=0x29) => self.rx_read_register.to_be_bytes()[usize::from(offset - RX_READ)],
            (SOCKET, RX_WRITE..=0x2b) => self.rx.write.to_be_bytes()[usize::from(offset - RX_WRITE)],
            (SOCKET, IRQ_MASK) => self.irq_mask,
            (SOCKET, _) => 0,
            (TX_BUFFER, _) => self.tx.byte(offset),
            (RX_BUFFER, _) => self.rx.byte(offset),
            _ => 0xff,
        }
    }

    fn command(&mut self, command: u8) -> Option<Vec<u8>> {
        match command {
            1 if self.mode & 0x0f == MACRAW => {
                self.opened = true;
                self.irq = 0;
                self.tx.read = 0;
                self.tx.write = 0;
                self.rx.read = 0;
                self.rx.write = 0;
                self.rx_read_register = 0;
            }
            0x10 => {
                self.opened = false;
                self.irq = 0;
            }
            0x20 if self.opened => {
                let length = self.tx.pending();
                if self.link() && (14..=self.tx.capacity.min(MAX_FRAME as u16)).contains(&length) {
                    let frame = self.tx.copy_out(self.tx.read, length);
                    self.tx.read = self.tx.write;
                    self.irq |= IRQ_SENT;
                    self.tx_frames += 1;
                    return Some(frame);
                }
                self.irq |= IRQ_TIMEOUT;
            }
            0x40 if self.opened
                && self.rx_read_register.wrapping_sub(self.rx.read) <= self.rx.pending() => {
                self.rx.read = self.rx_read_register;
            }
            _ => {}
        }
        None
    }

    fn write(&mut self, block: u8, offset: u16, value: u8) -> Option<Vec<u8>> {
        match (block, offset) {
            (COMMON, MODE) if value & 0x80 != 0 => self.reset(),
            (COMMON, 0x17 | 0x39) => {}
            (COMMON, PHY_CONFIG) => self.common[usize::from(offset)] = value & 0xf8,
            (COMMON, _) => {
                if let Some(byte) = self.common.get_mut(usize::from(offset)) {
                    *byte = value;
                }
            }
            (SOCKET, MODE) => self.mode = value,
            (SOCKET, 1) => return self.command(value),
            (SOCKET, INTERRUPT) => self.irq &= !value,
            (SOCKET, IRQ_MASK) => self.irq_mask = value,
            (SOCKET, RX_BUFFER_SIZE) => self.rx.resize(value),
            (SOCKET, TX_BUFFER_SIZE) => self.tx.resize(value),
            (SOCKET, TX_WRITE..=0x25) => {
                let mut bytes = self.tx.write.to_be_bytes();
                bytes[usize::from(offset - TX_WRITE)] = value;
                self.tx.write = u16::from_be_bytes(bytes);
            }
            (SOCKET, RX_READ..=0x29) => {
                let mut bytes = self.rx_read_register.to_be_bytes();
                bytes[usize::from(offset - RX_READ)] = value;
                self.rx_read_register = u16::from_be_bytes(bytes);
            }
            (TX_BUFFER, _) => self.tx.set_byte(offset, value),
            _ => {}
        }
        None
    }

    /// Deliver an Ethernet frame from the fixture's restricted network.
    pub fn receive(&mut self, frame: &[u8]) -> bool {
        if !self.opened || !self.link() || !(14..=MAX_FRAME).contains(&frame.len()) {
            return false;
        }
        let dest = &frame[..6];
        if self.mode & 0x80 != 0 && dest != &self.common[9..15] && dest != [0xff; 6] {
            return false;
        }
        // Ethernet padding reaches the raw receive ring even when the
        // virtual network returned only the headers and payload (e.g. ARP).
        let padding = MIN_FRAME.saturating_sub(frame.len());
        let length = (frame.len() + padding + 2) as u16;
        if length > self.rx.free() {
            return false;
        }
        self.rx.push(&length.to_be_bytes());
        self.rx.push(frame);
        self.rx.push(&[0; MIN_FRAME][..padding]);
        self.rx_frames += 1;
        self.irq |= IRQ_RX;
        true
    }

    /// GP-SPI represents the 16-bit command and 8-bit address as a three-byte header.
    pub fn transfer(&mut self, tx: &[u8], rx_len: usize) -> (Vec<u8>, Option<Vec<u8>>) {
        let [high, low, control, data @ ..] = tx else { return (vec![0xff; rx_len], None) };
        let offset = u16::from_be_bytes([*high, *low]);
        let block = control >> 3;
        // ESP-IDF uses variable-length data phases for both registers and packet buffers.
        if control & 3 != 0 {
            return (vec![0xff; rx_len], None);
        }
        if control & 4 != 0 {
            let mut sent = None;
            for (index, &byte) in data.iter().enumerate() {
                if let Some(frame) = self.write(block, offset.wrapping_add(index as u16), byte) {
                    sent = Some(frame);
                }
            }
            (vec![0xff; rx_len], sent)
        } else {
            let result = (0..rx_len).map(|index| self.read(block, offset.wrapping_add(index as u16))).collect();
            (result, None)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn write(chip: &mut W5500MacRaw, block: u8, offset: u16, data: &[u8]) -> Option<Vec<u8>> {
        let mut transaction = offset.to_be_bytes().to_vec();
        transaction.push(block << 3 | 4);
        transaction.extend_from_slice(data);
        chip.transfer(&transaction, 0).1
    }

    fn read(chip: &mut W5500MacRaw, block: u8, offset: u16, count: usize) -> Vec<u8> {
        let [high, low] = offset.to_be_bytes();
        chip.transfer(&[high, low, block << 3], count).0
    }

    #[test]
    fn identity_phy_and_no_cable() {
        let mut chip = W5500MacRaw::new(false);
        assert_eq!(read(&mut chip, COMMON, 0x39, 1), [4]);
        assert_eq!(read(&mut chip, COMMON, PHY_CONFIG, 1), [0xb8]);
        write(&mut chip, SOCKET, MODE, &[MACRAW]);
        write(&mut chip, SOCKET, 1, &[1]);
        assert!(!chip.receive(&[0xff; 60]));
        write(&mut chip, TX_BUFFER, 0, &[0xff; 60]);
        write(&mut chip, SOCKET, TX_WRITE, &60u16.to_be_bytes());
        assert_eq!(write(&mut chip, SOCKET, 1, &[0x20]), None);
        assert_eq!(read(&mut chip, SOCKET, INTERRUPT, 1), [IRQ_TIMEOUT]);
    }

    #[test]
    fn driver_macraw_uses_tx_and_rx_rings_and_interrupts() {
        let mut chip = W5500MacRaw::new(true);
        let mac = [0x02, 1, 2, 3, 4, 5];
        assert_eq!(read(&mut chip, COMMON, PHY_CONFIG, 1), [0xbf]);
        write(&mut chip, COMMON, 9, &mac);
        write(&mut chip, COMMON, SOCKET_IRQ_MASK, &[1]);
        write(&mut chip, SOCKET, IRQ_MASK, &[IRQ_RX]);
        write(&mut chip, SOCKET, MODE, &[MACRAW | 0x80]);
        write(&mut chip, SOCKET, 1, &[1]);
        assert_eq!(read(&mut chip, SOCKET, STATUS, 1), [MACRAW_OPEN]);

        let mut frame = vec![0x55; 60];
        frame[..6].copy_from_slice(&mac);
        write(&mut chip, TX_BUFFER, 0, &frame);
        write(&mut chip, SOCKET, TX_WRITE, &60u16.to_be_bytes());
        assert_eq!(read(&mut chip, SOCKET, TX_FREE, 2), 1988u16.to_be_bytes());
        assert_eq!(write(&mut chip, SOCKET, 1, &[0x20]), Some(frame.clone()));
        assert_eq!(read(&mut chip, SOCKET, TX_FREE, 2), 2048u16.to_be_bytes());
        assert_eq!(read(&mut chip, SOCKET, INTERRUPT, 1), [IRQ_SENT]);
        assert!(!chip.irq_low());
        write(&mut chip, SOCKET, INTERRUPT, &[IRQ_SENT]);

        assert!(!chip.receive(&[0x33; 60]));
        assert!(chip.receive(&frame));
        assert!(chip.irq_low());
        assert_eq!(read(&mut chip, SOCKET, RX_PENDING, 2), 62u16.to_be_bytes());
        assert_eq!(read(&mut chip, RX_BUFFER, 0, 2), 62u16.to_be_bytes());
        assert_eq!(read(&mut chip, RX_BUFFER, 2, 60), frame);
        write(&mut chip, SOCKET, INTERRUPT, &[IRQ_RX]);
        assert!(!chip.irq_low());
        write(&mut chip, SOCKET, RX_READ, &62u16.to_be_bytes());
        assert_eq!(read(&mut chip, SOCKET, RX_PENDING, 2), 62u16.to_be_bytes());
        write(&mut chip, SOCKET, 1, &[0x40]);
        assert_eq!(read(&mut chip, SOCKET, RX_PENDING, 2), [0, 0]);
        assert_eq!((chip.tx_frames, chip.rx_frames), (1, 1));
    }

    #[test]
    fn receive_cursor_wraps_at_ram_end_and_pointer_rollover() {
        let mut chip = W5500MacRaw::new(true);
        write(&mut chip, SOCKET, MODE, &[MACRAW]);
        write(&mut chip, SOCKET, 1, &[1]);
        chip.rx.write = 65534;
        chip.rx.read = 65534;
        chip.rx_read_register = 65534;
        let frame = vec![0xff; 60];
        assert!(chip.receive(&frame));
        assert_eq!(read(&mut chip, SOCKET, RX_WRITE, 2), 60u16.to_be_bytes());
        assert_eq!(read(&mut chip, RX_BUFFER, 65534, 2), 62u16.to_be_bytes());
        assert_eq!(read(&mut chip, RX_BUFFER, 0, 60), frame);
        write(&mut chip, SOCKET, RX_READ, &61u16.to_be_bytes());
        write(&mut chip, SOCKET, 1, &[0x40]);
        assert_eq!(read(&mut chip, SOCKET, RX_PENDING, 2), 62u16.to_be_bytes());
        write(&mut chip, SOCKET, RX_READ, &60u16.to_be_bytes());
        write(&mut chip, SOCKET, 1, &[0x40]);
        assert_eq!(read(&mut chip, SOCKET, RX_PENDING, 2), [0, 0]);
    }

    #[test]
    fn receive_pads_short_ethernet_frames_to_wire_length() {
        let mut chip = W5500MacRaw::new(true);
        write(&mut chip, SOCKET, MODE, &[MACRAW]);
        write(&mut chip, SOCKET, 1, &[1]);
        let arp = [0x55; 42];
        assert!(chip.receive(&arp));
        assert_eq!(read(&mut chip, RX_BUFFER, 0, 2), 62u16.to_be_bytes());
        assert_eq!(read(&mut chip, RX_BUFFER, 2, 42), arp);
        assert_eq!(read(&mut chip, RX_BUFFER, 44, 18), [0; 18]);
    }
}
