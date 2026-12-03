//! M5Stack Unit C6L board wiring, SKU U201.

use std::{cell::RefCell, rc::Rc};

use esp_periph::i2c::I2cDevice;
use esp_soc::{
    BoardModel,
    board::{BoardEdge, SpiPins},
    devices::{pi4ioe5v6408::Pi4ioe5v6408, ssd1306::Ssd1306, sx1262::Sx1262},
    pins::PinRoutes,
};

const CYCLES_PER_US: u64 = crate::periph::CPU_HZ / 1_000_000;
const OLED_CS: u64 = 1 << 6;
const RADIO_CS_PIN: u8 = 23;
const RADIO_CS: u64 = 1 << RADIO_CS_PIN;

struct Expander(Rc<RefCell<Pi4ioe5v6408>>);

impl I2cDevice for Expander {
    fn pins(&self) -> Option<(u8, u8)> { Some((10, 8)) }
    fn start(&mut self, read: bool) -> bool { self.0.borrow_mut().start(read) }
    fn write(&mut self, byte: u8) -> bool { self.0.borrow_mut().write(byte) }
    fn read(&mut self) -> u8 { self.0.borrow_mut().read() }
    fn stop(&mut self) { self.0.borrow_mut().stop(); }
}

#[derive(Default)]
pub struct UnitC6l {
    oled: Ssd1306,
    oled_reset: bool,
    oled_data: bool,
    oled_transfers: u64,
    expander: Rc<RefCell<Pi4ioe5v6408>>,
    radio: Sx1262,
    radio_ready: bool,
    radio_selected: bool,
    key_release: Option<u64>,
    cycle: u64,
    levels: u64,
    edges: Vec<BoardEdge>,
}

impl UnitC6l {
    fn drive(&mut self, pin: u8, level: bool) {
        let bit = 1 << pin;
        if (self.levels & bit != 0) != level {
            self.levels ^= bit;
            self.edges.push(BoardEdge { cycle: self.cycle, pin, level });
        }
    }

    fn sync_pins(&mut self) {
        let (irq, radio_ready) = {
            let expander = self.expander.borrow();
            (expander.irq(), expander.driven_high() & (1 << 7) != 0)
        };
        if self.radio_ready != radio_ready {
            self.radio.reset(self.cycle);
            self.radio_ready = radio_ready;
        }
        self.drive(3, !irq);
        self.drive(7, self.radio_ready && self.radio.dio1());
        self.drive(19, !self.radio_ready || self.radio.busy(self.cycle));
    }
}

impl BoardModel for UnitC6l {
    fn name(&self) -> &'static str { "m5stack-unit-c6l" }

    fn input_levels(&self) -> Vec<(u8, bool)> { vec![(3, true), (7, false), (19, true)] }

    fn i2c_devices(&mut self) -> Vec<(u8, u8, Box<dyn I2cDevice>)> {
        self.expander.borrow_mut().set_input(0, Some(true));
        vec![(0, 0x43, Box::new(Expander(self.expander.clone())))]
    }

    fn observes_gpio_pads(&self) -> bool { true }

    fn gpio_waveform_at(&mut self, cycle: u64, routes: PinRoutes<'_>) {
        self.cycle = cycle;
        self.oled_data = routes.software_output(18) == Some(true);
        let reset = routes.software_output(15) == Some(false);
        if reset && !self.oled_reset {
            self.oled.reset();
        }
        self.oled_reset = reset;
        let selected = routes.software_output(RADIO_CS_PIN) == Some(false);
        if self.radio_selected && !selected {
            self.radio.deselect(cycle, CYCLES_PER_US);
        }
        self.radio_selected = selected;
        self.sync_pins();
    }

    fn advance_to(&mut self, cycle: u64) {
        self.cycle = cycle;
        self.radio.advance(cycle);
        if self.key_release.is_some_and(|deadline| cycle >= deadline) {
            self.key_release = None;
            self.expander.borrow_mut().set_input(0, Some(true));
        }
        self.sync_pins();
    }

    fn next_deadline(&self) -> Option<u64> {
        self.radio.deadline(self.cycle).into_iter().chain(self.key_release).min()
    }
    fn take_edges(&mut self) -> Vec<BoardEdge> { std::mem::take(&mut self.edges) }

    fn uses_spi_pins(&self) -> bool { true }

    fn spi_transfer_pins(&mut self, host: u8, pins: SpiPins, tx: &[u8], rx_len: usize) -> Vec<u8> {
        let mut rx = vec![0xff; rx_len];
        if host != 2 || pins.sclk & (1 << 20) == 0 || pins.mosi & (1 << 21) == 0 {
            return rx;
        }

        self.sync_pins();
        match pins.cs & (OLED_CS | RADIO_CS) {
            OLED_CS if !self.oled_reset => {
                self.oled.write(self.oled_data, tx);
                self.oled_transfers += u64::from(self.oled_data && !tx.is_empty());
            }
            RADIO_CS if self.radio_ready => {
                for index in 0..tx.len().max(rx_len) {
                    let value = self.radio.exchange(tx.get(index).copied().unwrap_or(0xff));
                    if pins.miso == Some(22) {
                        if let Some(byte) = rx.get_mut(index) { *byte = value; }
                    }
                }
                if !self.radio_selected {
                    self.radio.deselect(self.cycle, CYCLES_PER_US);
                }
            }
            _ => {}
        }
        rx
    }

    fn accepts_command(&self, verb: &str) -> bool { verb == "key" }

    fn board_command(&mut self, cycle: u64, verb: &str, args: &[&str]) -> bool {
        let (level, release) = match (verb, args) {
            ("key", ["A", "down"]) => (false, None),
            ("key", ["A", "up"]) => (true, None),
            ("key", ["A", "down", millis]) => {
                let Ok(millis @ 1..=10_000) = millis.parse::<u64>() else { return false; };
                (false, Some(cycle.saturating_add(millis * (crate::periph::CPU_HZ / 1000))))
            }
            _ => return false,
        };
        self.cycle = cycle;
        self.key_release = release;
        self.expander.borrow_mut().set_input(0, Some(level));
        self.sync_pins();
        true
    }

    fn display(&self) -> Option<(u32, u32, Vec<u16>, u64)> {
        Some((64, 48, self.oled.frame(64, 48, 32), self.oled.version()))
    }

    fn display_version(&self) -> u64 { self.oled.version() }
    fn display_frames(&self) -> u64 { self.oled_transfers }

    fn service_state(&self) -> Vec<(&'static str, esp_soc::json::Json)> {
        vec![("pi4ioe-43", self.expander.borrow().service_state())]
    }
}
