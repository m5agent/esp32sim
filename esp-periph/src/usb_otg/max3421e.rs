//! MAX3421E host-mode SPI registers used by the M5Stack USB Module.
//! Register and transfer values follow the Analog Devices MAX3421E programming guide.

use std::collections::VecDeque;

use super::host::UsbDevice;

const RCVFIFO: usize = 1;
const SNDFIFO: usize = 2;
const SUDFIFO: usize = 4;
const RCVBC: usize = 6;
const SNDBC: usize = 7;
const USBIRQ: usize = 13;
const USBCTL: usize = 15;
const CPUCTL: usize = 16;
const REVISION: usize = 18;
const IOPINS1: usize = 20;
const IOPINS2: usize = 21;
const HIRQ: usize = 25;
const HIEN: usize = 26;
const MODE: usize = 27;
const PERADDR: usize = 28;
const HCTL: usize = 29;
const HXFR: usize = 30;
const HRSL: usize = 31;

const OSCILLATOR_READY: u8 = 1;
const CHIP_RESET: u8 = 0x20;
const BUS_RESET: u8 = 1;
const SOF_ENABLE: u8 = 8;
const RECEIVE_DATA: u8 = 0x04;
const CONNECT_CHANGE: u8 = 0x20;
const FRAME: u8 = 0x40;
const TRANSFER_DONE: u8 = 0x80;
const BUS_EVENT: u8 = 1;
const RESULT_NAK: u8 = 4;
const RESULT_STALL: u8 = 5;
const RESULT_TIMEOUT: u8 = 14;
const LINE_J: u8 = 0x80;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Max3421eFixture {
    Gpio,
    Mouse,
}

pub struct Max3421e {
    fixture: Max3421eFixture,
    device: Option<UsbDevice>,
    regs: [u8; 32],
    command: Option<(usize, bool)>,
    setup: Vec<u8>,
    transmit: Vec<u8>,
    receive: VecDeque<u8>,
    gpio_inputs: u8,
    reset_at: Option<u64>,
    frame_at: Option<u64>,
    frame_cycles: u64,
    transfer_result: u8,
    receive_toggle: bool,
    release_pending: bool,
    transfers: u64,
    reports: u64,
    spi_bytes: u64,
}

impl Max3421e {
    pub fn new(fixture: Max3421eFixture, cpu_hz: u64) -> Self {
        let mut regs = [0; 32];
        regs[USBIRQ] = OSCILLATOR_READY;
        regs[REVISION] = 0x13;
        Self {
            fixture, device: None, regs, command: None, setup: Vec::new(), transmit: Vec::new(),
            receive: VecDeque::new(), gpio_inputs: 0xff, reset_at: None, frame_at: None,
            frame_cycles: cpu_hz.div_ceil(1000).max(1), transfer_result: 0, receive_toggle: false, release_pending: false,
            transfers: 0, reports: 0, spi_bytes: 0,
        }
    }

    pub fn irq_low(&self) -> bool {
        self.regs[CPUCTL] & 1 != 0 && self.regs[HIRQ] & self.regs[HIEN] != 0
    }

    pub fn deadline(&self) -> Option<u64> {
        self.reset_at.into_iter().chain(self.frame_at).min()
    }

    pub fn advance(&mut self, cycle: u64) {
        if self.reset_at.is_some_and(|at| cycle >= at) {
            self.reset_at = None;
            self.regs[HCTL] &= !BUS_RESET;
            self.regs[HIRQ] |= BUS_EVENT;
            self.release_pending = false;
            if let Some(device) = &mut self.device { device.bus_reset(); }
        }
        if self.frame_at.is_some_and(|at| cycle >= at) {
            self.regs[HIRQ] |= FRAME;
            self.frame_at = Some(cycle.saturating_add(self.frame_cycles));
        }
    }

    pub fn set_connected(&mut self, connected: bool) -> bool {
        if self.fixture == Max3421eFixture::Gpio {
            return false;
        }
        if connected != self.device.is_some() {
            self.device = connected.then(UsbDevice::boot_mouse);
            self.release_pending = false;
            self.regs[HIRQ] |= CONNECT_CHANGE;
            self.receive.clear();
        }
        true
    }

    pub fn set_gpio_inputs(&mut self, bits: u8) -> bool {
        if self.fixture != Max3421eFixture::Gpio {
            return false;
        }
        self.gpio_inputs = bits;
        true
    }

    pub fn click_mouse(&mut self, button: u8, dx: i8, dy: i8) -> bool {
        let accepted = self.device.as_mut().is_some_and(|device|
            device.queue_hid_report(&[button, dx as u8, dy as u8, 0]));
        self.release_pending |= accepted;
        accepted
    }

    pub fn gpio_outputs(&self) -> u8 {
        (self.regs[IOPINS1] & 0x0f) | (self.regs[IOPINS2] & 0x0f) << 4
    }
    pub fn gpio_inputs(&self) -> u8 { self.gpio_inputs }
    pub fn connected(&self) -> bool { self.device.is_some() }
    pub fn configured(&self) -> bool { self.device.as_ref().is_some_and(UsbDevice::configured) }
    pub fn observed_transfers(&self) -> u64 { self.transfers }
    pub fn observed_reports(&self) -> u64 { self.reports }
    pub fn observed_spi_bytes(&self) -> u64 { self.spi_bytes }

    pub fn deselect(&mut self) {
        self.command = None;
    }

    pub fn exchange(&mut self, cycle: u64, byte: u8) -> u8 {
        self.spi_bytes = self.spi_bytes.saturating_add(1);
        let Some((reg, write)) = self.command else {
            self.command = Some((usize::from(byte >> 3), byte & 2 != 0));
            return self.regs[HIRQ];
        };
        if write {
            self.write(cycle, reg, byte);
            0
        } else {
            self.read(reg)
        }
    }

    fn read(&mut self, reg: usize) -> u8 {
        match reg {
            RCVFIFO => self.receive.pop_front().unwrap_or(0),
            RCVBC => self.receive.len() as u8,
            IOPINS1 => (self.gpio_inputs & 0x0f) << 4 | self.regs[IOPINS1],
            IOPINS2 => self.gpio_inputs & 0xf0 | self.regs[IOPINS2],
            HRSL => (if self.device.is_some() { LINE_J } else { 0 })
                | (if self.receive_toggle { 0x10 } else { 0 })
                | self.transfer_result,
            _ => self.regs[reg],
        }
    }

    fn write(&mut self, cycle: u64, reg: usize, byte: u8) {
        match reg {
            SNDFIFO => {
                if self.transmit.len() < 64 { self.transmit.push(byte); }
            }
            SUDFIFO => {
                if self.setup.len() == 8 { self.setup.clear(); }
                self.setup.push(byte);
            }
            IOPINS1 | IOPINS2 => self.regs[reg] = byte & 0x0f,
            HIRQ => {
                self.regs[HIRQ] &= !byte;
                if byte & RECEIVE_DATA != 0 { self.receive.clear(); }
            }
            USBCTL => {
                self.regs[USBCTL] = byte;
                if byte & CHIP_RESET != 0 {
                    self.regs[USBIRQ] &= !OSCILLATOR_READY;
                    self.regs[HIRQ] = 0;
                    self.reset_at = None;
                    self.frame_at = None;
                    self.setup.clear();
                    self.transmit.clear();
                    self.receive.clear();
                    self.release_pending = false;
                    if let Some(device) = &mut self.device { device.bus_reset(); }
                } else {
                    self.regs[USBIRQ] |= OSCILLATOR_READY;
                }
            }
            MODE => {
                self.regs[MODE] = byte;
                if byte & SOF_ENABLE != 0 {
                    self.frame_at.get_or_insert(cycle.saturating_add(self.frame_cycles));
                } else {
                    self.frame_at = None;
                    self.regs[HIRQ] &= !FRAME;
                }
            }
            HCTL => {
                self.regs[HCTL] = byte;
                if byte & BUS_RESET != 0 {
                    self.reset_at = Some(cycle.saturating_add(self.frame_cycles * 10));
                }
                if byte & 0x30 != 0 { self.receive_toggle = byte & 0x20 != 0; }
            }
            HXFR => {
                self.transfers = self.transfers.saturating_add(1);
                self.transfer_result = self.transfer(byte);
                self.regs[HIRQ] |= TRANSFER_DONE;
            }
            RCVFIFO | RCVBC | REVISION | HRSL => {},
            _ => self.regs[reg] = byte,
        }
    }

    fn transfer(&mut self, token: u8) -> u8 {
        let Some(device) = &mut self.device else { return RESULT_TIMEOUT; };
        if !device.at_address(self.regs[PERADDR] & 0x7f) { return RESULT_TIMEOUT; }
        let ep = token & 0x0f;
        let result = match token & 0xf0 {
            0x10 => device.output(ep, true, &std::mem::take(&mut self.setup)),
            0xa0 => device.output(ep, false, &[]),
            0x20 => {
                self.transmit.truncate(self.regs[SNDBC] as usize);
                device.output(ep, false, &std::mem::take(&mut self.transmit))
            }
            0x80 => device.input(ep, 0).map(|_| ()),
            0x00 => device.input(ep, 64).map(|packet| {
                self.receive = packet.into();
                self.regs[HIRQ] |= RECEIVE_DATA;
                self.receive_toggle = !self.receive_toggle;
                if ep == 1 {
                    self.reports = self.reports.saturating_add(1);
                    if std::mem::take(&mut self.release_pending) { device.queue_hid_report(&[0; 4]); }
                }
            }),
            _ => return RESULT_STALL,
        };
        match result {
            Ok(()) => 0,
            Err(0) => RESULT_NAK,
            Err(_) => RESULT_STALL,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn write(chip: &mut Max3421e, register: usize, data: &[u8]) {
        chip.exchange(0, (register as u8) << 3 | 2);
        for byte in data { chip.exchange(0, *byte); }
        chip.deselect();
    }

    fn read(chip: &mut Max3421e, register: usize, count: usize) -> Vec<u8> {
        chip.exchange(0, (register as u8) << 3);
        let result = (0..count).map(|_| chip.exchange(0, 0)).collect();
        chip.deselect();
        result
    }

    fn setup(chip: &mut Max3421e, packet: [u8; 8]) {
        write(chip, SUDFIFO, &packet);
        write(chip, HXFR, &[0x10]);
        assert_eq!(read(chip, HRSL, 1)[0] & 0x0f, 0);
    }

    #[test]
    fn spi_gpio_preserves_input_nibbles_and_reads_back_outputs() {
        let mut chip = Max3421e::new(Max3421eFixture::Gpio, 240_000_000);
        assert_eq!(read(&mut chip, REVISION, 1), [0x13]);
        assert!(chip.set_gpio_inputs(0xa5));
        write(&mut chip, IOPINS1, &[0xa3]);
        write(&mut chip, IOPINS2, &[0x05]);
        assert_eq!(read(&mut chip, IOPINS1, 1), [0x53]);
        assert_eq!(read(&mut chip, IOPINS2, 1), [0xa5]);
        assert_eq!(chip.gpio_outputs(), 0x53);
    }

    #[test]
    fn mouse_enumerates_and_moves_through_the_spi_receive_fifo() {
        let mut chip = Max3421e::new(Max3421eFixture::Mouse, 240_000_000);
        write(&mut chip, CPUCTL, &[1]);
        write(&mut chip, HIEN, &[CONNECT_CHANGE | TRANSFER_DONE]);
        write(&mut chip, HXFR, &[1]);
        assert_eq!(read(&mut chip, HRSL, 1), [RESULT_TIMEOUT]);
        assert!(!chip.click_mouse(1, -9, 5));
        write(&mut chip, HIRQ, &[TRANSFER_DONE]);
        assert!(chip.set_connected(true));
        assert!(chip.irq_low());
        write(&mut chip, HIRQ, &[CONNECT_CHANGE]);
        assert!(!chip.irq_low());
        setup(&mut chip, [0x80, 6, 0, 2, 0, 0, 34, 0]);
        write(&mut chip, HXFR, &[0x00]);
        assert_eq!(read(&mut chip, RCVBC, 1), [34]);
        let config = read(&mut chip, RCVFIFO, 34);
        assert_eq!(&config[13..17], &[1, 3, 1, 2]);
        write(&mut chip, HIRQ, &[RECEIVE_DATA]);
        setup(&mut chip, [0, 5, 1, 0, 0, 0, 0, 0]);
        write(&mut chip, HXFR, &[0x80]);
        write(&mut chip, PERADDR, &[1]);
        setup(&mut chip, [0, 9, 1, 0, 0, 0, 0, 0]);
        write(&mut chip, HXFR, &[0x80]);
        assert!(chip.configured());

        write(&mut chip, HXFR, &[1]);
        assert_eq!(read(&mut chip, HRSL, 1)[0] & 0x0f, RESULT_NAK);
        let movement = [1, 0xf7, 5, 0];
        assert!(chip.click_mouse(1, -9, 5));
        write(&mut chip, HXFR, &[1]);
        assert_eq!(read(&mut chip, RCVBC, 1), [4]);
        assert_eq!(read(&mut chip, RCVFIFO, 4), movement);
        write(&mut chip, HIRQ, &[RECEIVE_DATA]);
        write(&mut chip, HXFR, &[1]);
        assert_eq!(read(&mut chip, RCVBC, 1), [4]);
        assert_eq!(read(&mut chip, RCVFIFO, 4), [0; 4]);
        assert_eq!(chip.observed_reports(), 2);
        assert!(chip.set_connected(false));
        assert!(!chip.configured());
    }
}
