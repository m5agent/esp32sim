//! Original M5Paper, with IT8951 on the shared SD bus and a GT911 on I2C.
use std::{
    cell::{Cell, RefCell},
    rc::Rc,
    sync::{Arc, Mutex},
};

use esp_periph::{i2c::I2cDevice, sdmmc::{SdCard, SdMediaState, SpiSdCard}};
use esp_soc::{
    BoardModel,
    board::{BoardEdge, SpiPins},
    devices::{
        Bm8563, BM8563_ADDRESS,
        enviii::{Sample, Sht30, SHT30_ADDRESS},
        gt911::{Gt911, TouchState},
        it8951::{It8951, HEIGHT, WIDTH},
    },
    pins::PinRoutes,
};

const CLK: u8 = 14;
const MOSI: u8 = 12;
const MISO: u8 = 13;
const CS: u8 = 15;
const EPD_POWER: u8 = 23;
const EPD_READY: u8 = 27;
const TOUCH_IRQ: u8 = 36;
const CPU_HZ: u64 = crate::periph::CPU_HZ;
const SD: SpiPins = SpiPins { sclk: 1 << CLK, mosi: 1 << MOSI, miso: Some(MISO), cs: 1 << 4 };

#[derive(Clone)]
struct I2c(Rc<RefCell<dyn I2cDevice>>);

impl I2cDevice for I2c {
    fn pins(&self) -> Option<(u8, u8)> { Some((21, 22)) }
    fn start(&mut self, read: bool) -> bool { self.0.borrow_mut().start(read) }
    fn write(&mut self, byte: u8) -> bool { self.0.borrow_mut().write(byte) }
    fn read(&mut self) -> u8 { self.0.borrow_mut().read() }
    fn stop(&mut self) { self.0.borrow_mut().stop(); }
}

pub struct M5Paper {
    panel: It8951,
    devices: Vec<(u8, I2c)>,
    rtc: Rc<RefCell<Bm8563>>,
    touch: Arc<Mutex<TouchState>>,
    touch_pending: Rc<Cell<bool>>,
    sd: Option<SpiSdCard>,
    sd_selected: bool,
    cycle: u64,
    levels: u64,
    edges: Vec<BoardEdge>,
    power: bool,
    ready_when: Option<u64>,
    selected: bool,
    clock: bool,
    word: u16,
    bits: usize,
}

impl M5Paper {
    pub fn new() -> Self {
        let touch = Arc::new(Mutex::new(TouchState::default()));
        let touch_pending = Rc::new(Cell::new(false));
        let rtc = Rc::new(RefCell::new(Bm8563::new(CPU_HZ)));
        let sht = Sht30::new(Rc::new(Cell::new(Sample { temperature_c: 22.0, humidity_pct: 50.0 })));
        let devices = vec![
            (0x5d, I2c(Rc::new(RefCell::new(Gt911::new(touch.clone(), 540, 960)
                .with_pending(touch_pending.clone()))))),
            (SHT30_ADDRESS, I2c(Rc::new(RefCell::new(sht)))),
            (BM8563_ADDRESS, I2c(rtc.clone())),
        ];
        Self {
            panel: It8951::default(), devices, rtc, touch, touch_pending, sd: None,
            sd_selected: false, cycle: 0, levels: 1 << TOUCH_IRQ, edges: Vec::new(), power: false,
            ready_when: None, selected: false, clock: false, word: 0, bits: 0,
        }
    }

    fn drive(&mut self, pin: u8, level: bool) {
        let bit = 1 << pin;
        if (self.levels & bit != 0) != level {
            self.levels ^= bit;
            self.edges.push(BoardEdge { cycle: self.cycle, pin, level });
        }
    }

    fn exchange_bit(&mut self, input: bool) -> bool {
        let output = self.panel.read_bit(self.bits);
        self.word = (self.word << 1) | u16::from(input);
        self.bits += 1;
        if self.bits == 16 {
            self.panel.exchange(self.word);
            self.word = 0;
            self.bits = 0;
        }
        output
    }
}

impl BoardModel for M5Paper {
    fn name(&self) -> &'static str { "m5stack-m5paper" }

    fn input_levels(&self) -> Vec<(u8, bool)> {
        vec![(EPD_READY, false), (TOUCH_IRQ, true), (37, true), (38, true), (39, true)]
    }

    fn named_pin(&self, button: &str) -> Option<u8> {
        match button {
            "a" | "left" => Some(37),
            "b" | "push" => Some(38),
            "c" | "right" => Some(39),
            _ => None,
        }
    }

    fn i2c_devices(&mut self) -> Vec<(u8, u8, Box<dyn I2cDevice>)> {
        self.devices.iter().flat_map(|(address, device)| (0..2).map(move |bus| {
            (bus, *address, Box::new(device.clone()) as Box<dyn I2cDevice>)
        })).collect()
    }

    fn touch(&mut self, x: u16, y: u16, down: bool) {
        self.touch.lock().unwrap().update(y.min(539), 959 - x.min(959), down);
        self.touch_pending.set(true);
        self.drive(TOUCH_IRQ, false);
    }

    fn observes_gpio_pads(&self) -> bool { true }

    fn gpio_waveform_at(&mut self, cycle: u64, routes: PinRoutes<'_>) {
        self.cycle = cycle;
        let power = routes.software_output(EPD_POWER) == Some(true);
        if self.power != power {
            self.power = power;
            self.ready_when = power.then_some(cycle + CPU_HZ / 20);
            self.panel.reset();
            self.drive(EPD_READY, false);
        }
        let selected = routes.software_output(CS) == Some(false);
        if selected != self.selected {
            self.selected = selected;
            self.panel.cs_high();
            self.bits = 0;
            self.word = 0;
        }
        let sd_selected = routes.software_output(4) == Some(false);
        if self.sd_selected && !sd_selected {
            if let Some(card) = &mut self.sd { card.deselect(); }
        }
        self.sd_selected = sd_selected;
        let clk = routes.software_output(CLK) == Some(true);
        if selected && power {
            if !self.clock && clk {
                self.exchange_bit(routes.software_output(MOSI) == Some(true));
            }
            if !clk {
                self.drive(MISO, self.panel.read_bit(self.bits));
            }
        }
        self.clock = clk;
    }

    fn advance_to(&mut self, cycle: u64) {
        self.cycle = cycle;
        self.rtc.borrow_mut().advance_to(cycle);
        if self.ready_when.is_some_and(|ready| cycle >= ready) {
            self.ready_when = None;
            self.drive(EPD_READY, true);
        }
        self.drive(TOUCH_IRQ, !self.touch_pending.get());
    }

    fn next_deadline(&self) -> Option<u64> { self.ready_when }
    fn take_edges(&mut self) -> Vec<BoardEdge> { std::mem::take(&mut self.edges) }
    fn uses_spi_pins(&self) -> bool { true }

    fn spi_transfer_pins_bits(&mut self, _: u8, pins: SpiPins, tx: &[u8], rx_bits: usize) -> Vec<u8> {
        let rx_len = rx_bits.div_ceil(8);
        if pins.sclk & SD.sclk == 0 { return vec![0xff; rx_len]; }
        if pins.cs & (1 << CS) == 0 {
            let ns = (u128::from(self.cycle) * 1_000_000_000 / u128::from(CPU_HZ)) as u64;
            return self.sd.as_mut().and_then(|sd| pins.transfer_sd(SD, sd, tx, rx_len, ns))
                .unwrap_or_else(|| vec![0xff; rx_len]);
        }
        if !self.power { return vec![0xff; rx_len]; }

        let mut rx = vec![0xff; rx_len];
        let full_duplex = tx.len() * 8 == rx_bits;
        let output_start = if full_duplex { 0 } else { tx.len() * 8 };
        for clock in 0..(output_start + rx_bits).max(tx.len() * 8) {
            let input = pins.mosi & SD.mosi != 0 && tx.get(clock / 8)
                .is_some_and(|byte| (byte & (0x80 >> (clock & 7))) != 0);
            let output = self.exchange_bit(input);
            if pins.miso == Some(MISO) && clock >= output_start && clock - output_start < rx_bits {
                let bit = clock - output_start;
                if !output { rx[bit / 8] &= !(0x80 >> (bit & 7)); }
            }
        }
        if !self.selected { self.panel.cs_high(); }
        rx
    }

    fn has_spi_sd_slot(&self) -> bool { true }
    fn insert_spi_sd(&mut self, card: SdCard) { self.sd = Some(SpiSdCard::new(card)); }
    fn spi_sd_state(&self) -> Option<SdMediaState> { self.sd.as_ref().map(SpiSdCard::media_state) }
    fn set_spi_sd_present(&mut self, _: u64, present: bool) -> bool {
        self.sd.as_mut().is_some_and(|card| card.set_present(present))
    }

    fn display(&self) -> Option<(u32, u32, Vec<u16>, u64)> {
        Some((WIDTH as u32, HEIGHT as u32, self.panel.visible().to_vec(), self.panel.frames))
    }

    fn display_version(&self) -> u64 { self.panel.frames }
    fn display_frames(&self) -> u64 { self.panel.frames }

    fn report(&self) -> String {
        format!("[m5paper] it8951 commands={} pixels={} refreshes={}", self.panel.commands, self.panel.pixels, self.panel.frames)
    }
}
