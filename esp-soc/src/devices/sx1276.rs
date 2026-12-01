//! SX1276 LoRa-mode SPI registers, FIFO and DIO0 for a virtual packet link.
const FIFO: u8 = 0x00;
const MODE: u8 = 0x01;
const FRF: usize = 0x06;
const FIFO_POINTER: u8 = 0x0d;
const FIFO_TX_BASE: u8 = 0x0e;
const FIFO_RX_BASE: u8 = 0x0f;
const FIFO_RX_PACKET: u8 = 0x10;
const IRQ_MASK: u8 = 0x11;
const IRQ_FLAGS: u8 = 0x12;
const RX_BYTES: u8 = 0x13;
const MODEM1: usize = 0x1d;
const MODEM2: usize = 0x1e;
const PAYLOAD_LEN: u8 = 0x22;
const INVERT_IQ: usize = 0x33;
const SYNC_WORD: usize = 0x39;
const IMAGE_CAL: usize = 0x3b;
const DIO_MAP: u8 = 0x40;
const VERSION: u8 = 0x42;
const RX_DONE: u8 = 1 << 6;
const HEADER_VALID: u8 = 1 << 4;
const TX_DONE: u8 = 1 << 3;
const STANDBY: u8 = 1;
const TX: u8 = 3;
const RX_CONTINUOUS: u8 = 5;
const RX_SINGLE: u8 = 6;
const LORA: u8 = 1 << 7;
const MODE_MASK: u8 = 7;

pub struct Sx1276 {
    registers: [u8; 128],
    fifo: [u8; 256],
    rx_write_cursor: u8,
    command: Option<(u8, bool)>,
    tx_at: Option<u64>,
}

impl Default for Sx1276 {
    fn default() -> Self {
        let mut registers = [0; 128];
        registers[usize::from(MODE)] = STANDBY;
        registers[FRF..FRF+3].copy_from_slice(&[0x6c,0x80,0]);
        registers[usize::from(FIFO_TX_BASE)] = 0x80;
        registers[MODEM1] = 0x72;
        registers[MODEM2] = 0x74;
        registers[INVERT_IQ] = 0x27;
        registers[SYNC_WORD] = 0x12;
        registers[usize::from(VERSION)] = 0x12;
        Self { registers, fifo: [0; 256], rx_write_cursor: 0, command: None, tx_at: None }
    }
}

impl Sx1276 {
    fn register(&self, address: u8) -> u8 { self.registers[usize::from(address)] }

    pub fn deselect(&mut self) { self.command = None; }

    pub fn exchange(&mut self, byte: u8, now: u64, cycles_per_ms: u64) -> u8 {
        let Some((address, write)) = self.command else {
            self.command = Some((byte & 0x7f, byte & 0x80 != 0));
            return 0;
        };
        if address != FIFO { self.command = Some((address.wrapping_add(1) & 0x7f, write)); }
        if address == FIFO {
            let cursor = self.register(FIFO_POINTER);
            self.registers[usize::from(FIFO_POINTER)] = cursor.wrapping_add(1);
            let cell = &mut self.fifo[usize::from(cursor)];
            if write { *cell = byte; }
            return *cell;
        }
        if !write { return self.register(address); }
        match address {
            VERSION | RX_BYTES | FIFO_RX_PACKET => {},
            IRQ_FLAGS => self.registers[usize::from(IRQ_FLAGS)] &= !byte,
            FIFO_RX_BASE => {
                self.registers[usize::from(FIFO_RX_BASE)] = byte;
                self.rx_write_cursor = byte;
            }
            MODE => {
                let mode = byte & (LORA | MODE_MASK);
                if (mode == LORA | RX_CONTINUOUS || mode == LORA | RX_SINGLE)
                    && mode != self.register(MODE) & (LORA | MODE_MASK) {
                    self.rx_write_cursor = self.register(FIFO_RX_BASE);
                }
                self.registers[usize::from(MODE)] = byte;
                self.tx_at = (byte & (LORA | MODE_MASK) == LORA | TX)
                    .then(|| now.saturating_add(cycles_per_ms));
            }
            _ => {
                let calibration = usize::from(address) == IMAGE_CAL && self.register(MODE) & LORA == 0;
                self.registers[usize::from(address)] = if calibration { byte & !0x60 } else { byte };
            }
        }
        0
    }

    pub fn channel(&self) -> [u8; 10] {
        let mut key = [0; 10];
        key[..3].copy_from_slice(&self.registers[FRF..FRF+3]);
        key[3] = self.registers[MODEM1];
        key[4] = self.registers[MODEM2] & 0xf4;
        key[5] = self.registers[SYNC_WORD];
        key[6] = self.registers[INVERT_IQ] & 0x41;
        key
    }

    pub fn receiver_armed(&self) -> bool {
        self.register(MODE) & LORA != 0
            && matches!(self.register(MODE) & MODE_MASK, RX_CONTINUOUS | RX_SINGLE)
            && self.register(IRQ_FLAGS) & RX_DONE == 0
    }

    pub fn receive(&mut self, data: &[u8]) -> bool {
        if data.is_empty() || data.len() > 255 || !self.receiver_armed() { return false; }
        let cursor = self.rx_write_cursor;
        for (offset, byte) in data.iter().enumerate() {
            self.fifo[usize::from(cursor.wrapping_add(offset as u8))] = *byte;
        }
        self.rx_write_cursor = cursor.wrapping_add(data.len() as u8);
        self.registers[usize::from(FIFO_RX_PACKET)] = cursor;
        self.registers[usize::from(RX_BYTES)] = data.len() as u8;
        self.registers[0x19] = 32;
        self.registers[0x1a] = 110;
        self.registers[usize::from(IRQ_FLAGS)] |= RX_DONE | HEADER_VALID;
        if self.register(MODE) & MODE_MASK == RX_SINGLE { self.standby(); }
        true
    }

    fn standby(&mut self) { self.registers[usize::from(MODE)] = (self.register(MODE) & !MODE_MASK) | STANDBY; }

    pub fn dio0(&self) -> bool {
        let mask = match self.register(DIO_MAP) >> 6 {
            0 => RX_DONE,
            1 => TX_DONE,
            _ => 0,
        };
        self.register(IRQ_FLAGS) & !self.register(IRQ_MASK) & mask != 0
    }

    pub fn deadline(&self) -> Option<u64> { self.tx_at }

    pub fn advance(&mut self, now: u64) -> Option<Vec<u8>> {
        if self.tx_at? > now { return None; }
        self.tx_at = None;
        self.standby();
        self.registers[usize::from(IRQ_FLAGS)] |= TX_DONE;
        let start = self.register(FIFO_TX_BASE);
        let count = self.register(PAYLOAD_LEN);
        Some((0..count).map(|offset| self.fifo[usize::from(start.wrapping_add(offset))]).collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn receive_sets_irq_and_reads_wrapped_fifo_over_spi() {
        let mut model = Sx1276::default();
        for (reg, value) in [(MODE, LORA | RX_CONTINUOUS),(FIFO_RX_BASE, 255),(FIFO_POINTER, 255)] {
            model.exchange(reg | 0x80,0,1);
            model.exchange(value,0,1);
            model.deselect();
        }
        assert!(model.receiver_armed());
        assert!(model.receive(b"ABC"));
        assert!(!model.receiver_armed());
        assert!(model.dio0());
        model.exchange(FIFO,0,1);
        assert_eq!([model.exchange(0,0,1),model.exchange(0,0,1),model.exchange(0,0,1)],*b"ABC");
        model.deselect();
        model.exchange(IRQ_FLAGS | 0x80,0,1);
        model.exchange(0xff,0,1);
        assert!(!model.dio0());
        assert!(model.receiver_armed());
        model.deselect();
        assert!(model.receive(b"XY"));
        assert_eq!(model.register(FIFO_RX_PACKET), 2);
        model.exchange(FIFO,0,1);
        assert_eq!([model.exchange(0,0,1),model.exchange(0,0,1)],*b"XY");
    }
}
