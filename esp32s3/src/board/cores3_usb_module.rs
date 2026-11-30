//! CoreS3 M-Bus USB Module with its MAX3421E SPI and interrupt pins.

use esp_periph::usb_otg::{Max3421e, Max3421eFixture};
use esp_soc::{board::{BoardEdge, SpiPins}, json::Json, pins::PinRoutes};

use crate::periph::CPU_HZ;

const CS: u8 = 1;
pub(super) const IRQ: u8 = 10;
const SCLK: u8 = 36;
const MOSI: u8 = 37;
const MISO: u8 = 35;

pub(super) struct UsbModule {
    fixture: Max3421eFixture,
    pub chip: Max3421e,
    selected: bool,
    last_irq_high: bool,
}

impl UsbModule {
    pub fn new(fixture: Max3421eFixture) -> Self {
        Self { fixture, chip: Max3421e::new(fixture, CPU_HZ), selected: false, last_irq_high: true }
    }

    pub fn gpio(&mut self, routes: &PinRoutes<'_>) {
        let selected = routes.software_pad_output(CS) == Some(false);
        if self.selected && !selected { self.chip.deselect(); }
        self.selected = selected;
    }

    pub fn interrupt_edge(&mut self, cycle: u64) -> Option<BoardEdge> {
        let level = !self.chip.irq_low();
        if level == self.last_irq_high { return None; }
        self.last_irq_high = level;
        Some(BoardEdge { cycle, pin: IRQ, level })
    }

    pub fn spi(&mut self, cycle: u64, pins: SpiPins, tx: &[u8], rx_len: usize) -> Option<Vec<u8>> {
        if pins.sclk & (1 << SCLK) == 0 || pins.cs & (1 << CS) == 0 { return None; }
        if pins.cs & ((1 << 3) | (1 << 4)) != 0 { return Some(vec![0xff; rx_len]); }
        let mut response = vec![0xff; rx_len];
        for index in 0..tx.len().max(rx_len) {
            let byte = if pins.mosi & (1 << MOSI) != 0 { tx.get(index).copied().unwrap_or(0xff) } else { 0xff };
            let return_byte = self.chip.exchange(cycle, byte);
            if pins.miso == Some(MISO) {
                if let Some(port) = response.get_mut(index) { *port = return_byte; }
            }
        }
        if !self.selected { self.chip.deselect(); }
        Some(response)
    }

    pub fn input(&mut self, args: &[&str]) -> bool {
        match args {
            ["attach"] => self.chip.set_connected(true),
            ["detach"] => self.chip.set_connected(false),
            ["gpio", bits] => bits.parse().is_ok_and(|value| self.chip.set_gpio_inputs(value)),
            ["mouse", "left"] if self.fixture == Max3421eFixture::Mouse => self.chip.queue_report(&[1, 0xf7, 5, 0]),
            ["mouse", "right"] if self.fixture == Max3421eFixture::Mouse => self.chip.queue_report(&[2, 12, 0xfa, 0]),
            ["keyboard", "shift-a"] if self.fixture == Max3421eFixture::Keyboard => self.chip.queue_report(&[2, 0, 4, 0, 0, 0, 0, 0]),
            ["keyboard", "release"] if self.fixture == Max3421eFixture::Keyboard => self.chip.queue_report(&[0; 8]),
            _ => false,
        }
    }

    pub fn name(&self) -> &'static str {
        match self.fixture {
            Max3421eFixture::Gpio => "usb-module-gpio",
            Max3421eFixture::Mouse => "usb-module-mouse",
            Max3421eFixture::Keyboard => "usb-module-keyboard",
        }
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("connected", Json::Bool(self.chip.connected())),
            ("configured", Json::Bool(self.chip.configured())),
            ("gpio-in", Json::Int(self.chip.gpio_inputs().into())),
            ("gpio-out", Json::Int(self.chip.gpio_outputs().into())),
            ("spi-bytes", Json::counter(self.chip.observed_spi_bytes())),
            ("usb-transfers", Json::counter(self.chip.observed_transfers())),
            ("hid-reports", Json::counter(self.chip.observed_reports())),
        ])
    }
}
