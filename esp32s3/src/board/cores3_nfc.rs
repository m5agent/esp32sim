//! CoreS3 Port A NFC Unit on the ST25R3916 I²C interface.
use std::{cell::RefCell, rc::Rc};

use esp_periph::i2c::I2cDevice;
use esp_soc::{devices::st25r3916::St25r3916, json::Json};

use crate::periph::CPU_HZ;

pub(super) const ADDRESS: u8 = 0x50;

pub(super) struct Nfc {
    chip: St25r3916,
    cycle: u64,
    present: bool,
}

impl Default for Nfc {
    fn default() -> Self {
        let mut chip = St25r3916::default();
        chip.set_tag(Vec::new());
        Self { chip, cycle: 0, present: false }
    }
}

impl Nfc {
    pub(super) fn advance(&mut self, cycle: u64) {
        self.cycle = cycle;
        self.chip.advance(cycle);
    }

    pub(super) fn deadline(&self) -> Option<u64> {
        self.chip.deadline()
    }

    pub(super) fn set_present(&mut self, present: bool) {
        if present == self.present { return; }
        self.present = present;
        let uid = if present { vec![0xf1, 0x25, 0x60, 0x72] } else { Vec::new() };
        self.chip.set_tag(uid);
    }

    pub(super) fn state(&self) -> Json {
        Json::object([
            ("tag-present", Json::Bool(self.present)),
            ("uid-reads", Json::counter(self.chip.uid_reads)),
        ])
    }

    fn exchange(&mut self, byte: u8) -> u8 {
        self.chip.exchange(byte, self.cycle, CPU_HZ / 1_000_000)
    }
}

pub fn external_nfc(tag_present: bool) -> Box<dyn I2cDevice> {
    let mut nfc = Nfc::default();
    nfc.set_present(tag_present);
    Box::new(NativePort(Port(Rc::new(RefCell::new(nfc)))))
}

struct NativePort(Port);

impl I2cDevice for NativePort {
    fn synchronize_time(&mut self, nanos: u64) {
        let cycle = (u128::from(nanos) * u128::from(CPU_HZ) / 1_000_000_000) as u64;
        self.0.0.borrow_mut().advance(cycle);
    }
    fn start(&mut self, read: bool) -> bool { self.0.start(read) }
    fn write(&mut self, byte: u8) -> bool { self.0.write(byte) }
    fn read(&mut self) -> u8 { self.0.read() }
}

pub(super) struct Port(pub Rc<RefCell<Nfc>>);

impl I2cDevice for Port {
    fn start(&mut self, read: bool) -> bool {
        if !read { self.0.borrow_mut().chip.deselect(); }
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        self.0.borrow_mut().exchange(byte);
        true
    }

    fn read(&mut self) -> u8 { self.0.borrow_mut().exchange(0) }
}
