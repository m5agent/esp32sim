//! PaperMono C153 and PaperColor C151. GPIO and buses follow the manufacturer
//! schematics and M5GFX 28d47949 / M5Unified 96576a14.

use std::{cell::{Cell, RefCell}, io, rc::Rc, sync::{Arc, Mutex}};
use esp_periph::{
    i2c::{I2cDevice, Reg8Device, m5::{M5ioe1, M5pm1, M5pm1State}},
    sdmmc::{SdCard, SpiSdCard},
};
use esp_soc::{
    board::{BoardEdge, BoardModel, I2sCodecs, SpiPins, VirtualCycle},
    devices::{
        bmi270::Bmi270, ed2208::Ed2208, es7210::Es7210, es8311::Es8311,
        ft5x06::{Ft5x06, Ft5x06Points}, imu_motion::ImuMotion, rx8130::Rx8130,
        sht40::Sht40, ssd1677::Ssd1677, st25r3916::St25r3916, sx1262::Sx1262,
        radio_peer::{RadioPeer, SX1262}, ws2812::Ws2812Chain,
    },
};
use super::{cardputer_adv_ir::NecReceiver, paper_i2c::PaperI2c};
use crate::periph::CPU_HZ;

const US: u64 = CPU_HZ / 1_000_000;
const MS: u64 = US * 1000;
const COLOR_SD: SpiPins = SpiPins { sclk: 1 << 15, mosi: 1 << 13, miso: Some(14), cs: 1 << 47 };
const LORA_CS: u64 = 1 << 41;
const COLOR_IR: u8 = 48;
// C153 U14 NRST and antenna switch use IOE1 package pins 10 and 2.
// M5IOE1.h exposes their zero-based latch bits as 9 and 1.
const LORA_RESET: u16 = 1 << 9;
const LORA_ANTENNA_TX: u16 = 1 << 1;
// The e-paper docs set M5IOE1 GPIO4 (zero-based latch bit 3) to enable NFC.
const NFC_POWER: u16 = 1 << 3;
const CHARGER_I2C: u16 = 1 << 10;

struct Microphone(Rc<RefCell<Es7210>>);
impl I2cDevice for Microphone {
    fn start(&mut self, read: bool) -> bool { self.0.borrow_mut().start(read) }
    fn write(&mut self, byte: u8) -> bool { self.0.borrow_mut().write(byte) }
    fn read(&mut self) -> u8 { self.0.borrow_mut().read() }
}

struct Clock(Rc<RefCell<Rx8130>>);
impl I2cDevice for Clock {
    fn start(&mut self, read: bool) -> bool { self.0.borrow_mut().start(read) }
    fn write(&mut self, byte: u8) -> bool { self.0.borrow_mut().write(byte) }
    fn read(&mut self) -> u8 { self.0.borrow_mut().read() }
}

struct PowerPort(Rc<RefCell<M5pm1>>);
impl I2cDevice for PowerPort {
    fn start(&mut self, read: bool) -> bool { self.0.borrow_mut().start(read) }
    fn write(&mut self, byte: u8) -> bool { self.0.borrow_mut().write(byte) }
    fn read(&mut self) -> u8 { self.0.borrow_mut().read() }
    fn stop(&mut self) { self.0.borrow_mut().stop(); }
}

struct TouchPort(Rc<RefCell<Ft5x06>>);
impl I2cDevice for TouchPort {
    fn start(&mut self, read: bool) -> bool { self.0.borrow_mut().start(read) }
    fn write(&mut self, byte: u8) -> bool { self.0.borrow_mut().write(byte) }
    fn read(&mut self) -> u8 { self.0.borrow_mut().read() }
}

struct InertialSensor(Rc<RefCell<Bmi270>>);
impl I2cDevice for InertialSensor {
    fn start(&mut self, read: bool) -> bool { self.0.borrow_mut().start(read) }
    fn write(&mut self, byte: u8) -> bool { self.0.borrow_mut().write(byte) }
    fn read(&mut self) -> u8 { self.0.borrow_mut().read() }
}

struct MonoCharger {
    outputs: Rc<Cell<u16>>,
    power: Arc<Mutex<M5pm1State>>,
    registers: Reg8Device,
}
impl I2cDevice for MonoCharger {
    fn start(&mut self, read: bool) -> bool {
        let power = self.power.lock().unwrap();
        if self.outputs.get() & CHARGER_I2C == 0 || power.vbus_mv <= 1000 { return false; }
        // M5Unified 0.3.0 reads bit 7 in 0xc7 to distinguish active charging.
        self.registers.regs[0xc7] = if power.charging { 0x82 } else { 0x45 };
        self.registers.start(read)
    }
    fn write(&mut self, byte: u8) -> bool { self.registers.write(byte) }
    fn read(&mut self) -> u8 { self.registers.read() }
}

struct NfcI2c {
    chip: Rc<RefCell<St25r3916>>,
    time: Rc<Cell<u64>>,
    outputs: Rc<Cell<u16>>,
}

impl I2cDevice for NfcI2c {
    fn start(&mut self, read: bool) -> bool {
        if !read { self.chip.borrow_mut().deselect(); }
        self.outputs.get() & NFC_POWER != 0
    }
    fn write(&mut self, byte: u8) -> bool {
        self.chip.borrow_mut().exchange(byte, self.time.get(), US);
        true
    }
    fn read(&mut self) -> u8 { self.chip.borrow_mut().exchange(0, self.time.get(), US) }
    fn stop(&mut self) { self.chip.borrow_mut().deselect(); }
}

struct RadioLink {
    chip: Sx1262,
    peer: Option<RadioPeer>,
    selected: bool,
    active: bool,
    tx: u64,
    rx: u64,
}

impl RadioLink {
    fn new(ports: Option<(u16, u16)>) -> io::Result<Self> {
        let peer = ports.map(|ports| RadioPeer::connect(ports, US)).transpose()?;
        Ok(Self { chip: Default::default(), peer, selected: false, active: false, tx: 0, rx: 0 })
    }

    fn advance(&mut self, now: u64, antenna_tx: bool) {
        let channel = self.chip.channel();
        if self.active {
            if let Some(data) = self.chip.advance(now) {
                self.tx += 1;
                if let Some(peer) = self.peer.as_mut().filter(|_| antenna_tx) {
                    peer.transmit(now, SX1262, channel, &data);
                }
            }
        }
        let Some(peer) = &mut self.peer else { return; };
        for frame in peer.advance(now) {
            if self.active && !antenna_tx && frame.matching(SX1262, channel)
                .is_some_and(|data| !data.is_empty() && self.chip.receive(data)) {
                self.rx += 1;
            }
        }
    }
}

enum Display { Mono(Ssd1677), Color(Ed2208) }

pub struct PaperSpi {
    display: Display,
    i2c: PaperI2c,
    pmic: Arc<Mutex<M5pm1State>>,
    pmic_device: Rc<RefCell<M5pm1>>,
    power_key_release: Option<VirtualCycle>,
    rtc: Rc<RefCell<Rx8130>>,
    expander: Rc<Cell<u16>>,
    touch: Ft5x06Points,
    touch_chip: Rc<RefCell<Ft5x06>>,
    imu: Arc<ImuMotion>,
    imu_chip: Rc<RefCell<Bmi270>>,
    env: Rc<Cell<[f32; 2]>>,
    measurements: Rc<Cell<u64>>,
    now: Rc<Cell<VirtualCycle>>,
    nfc: Rc<RefCell<St25r3916>>,
    radio: Option<RadioLink>,
    dac: Es8311,
    adc: Rc<RefCell<Es7210>>,
    leds: Ws2812Chain,
    ir: NecReceiver,
    mono_led: [[u8; 3]; 1],
    mono_led_changes: u64,
    sd: Option<Box<SpiSdCard>>,
    output: u64,
    soc_was_on: bool,
    sd_selected: bool,
    busy_level: bool,
    rtc_high: bool,
    pmic_irq_high: bool,
    nfc_level: bool,
    radio_levels: [bool; 2],
    edges: Vec<BoardEdge>,
}

impl PaperSpi {
    pub fn mono(ports: Option<(u16, u16)>) -> io::Result<Self> {
        let mut board = Self::new(Display::Mono(Ssd1677::new(MS)), (47, 48), false);
        board.radio = Some(RadioLink::new(ports)?);
        Ok(board)
    }

    pub fn color() -> Self { Self::new(Display::Color(Ed2208::new(MS)), (3, 2), true) }

    fn new(display: Display, pins: (u8, u8), busy_level: bool) -> Self {
        let now = Rc::new(Cell::new(0));
        let imu = Arc::new(ImuMotion::default());
        let touch = Ft5x06Points::default();
        let touch_chip = Rc::new(RefCell::new(Ft5x06::new(touch.clone())));
        let pmic = Arc::new(Mutex::new(M5pm1State::default()));
        let pmic_device = Rc::new(RefCell::new(M5pm1::new(pmic.clone())));
        Self {
            display, i2c: PaperI2c::new(pins),
            pmic, pmic_device, power_key_release: None, expander: Default::default(),
            touch, touch_chip, imu_chip: Rc::new(RefCell::new(Bmi270::new(imu.clone(), CPU_HZ).with_sampled_any_motion())), imu,
            env: Rc::new(Cell::new([23.0, 45.0])), measurements: Default::default(),
            rtc: Rc::new(RefCell::new(Rx8130::new(CPU_HZ))), now,
            nfc: Rc::new(RefCell::new(St25r3916::with_type2_capability_container())),
            radio: None, dac: Es8311::new(),
            adc: Rc::new(RefCell::new(Es7210::new())), leds: Ws2812Chain::new(2),
            ir: Default::default(),
            mono_led: [[0; 3]], mono_led_changes: 0,
            sd: None, output: 0, soc_was_on: true, sd_selected: false, busy_level, nfc_level: false,
            rtc_high: true, pmic_irq_high: true, radio_levels: [false; 2], edges: Vec::new(),
        }
    }

    fn mono_board(&self) -> bool { matches!(self.display, Display::Mono(_)) }
    fn rtc_pmic_pin(&self) -> u8 { if self.mono_board() { 0 } else { 2 } }

    fn display_deadline(&self) -> Option<u64> {
        match &self.display { Display::Mono(p) => p.deadline(), Display::Color(p) => p.deadline() }
    }

    fn update_edges(&mut self) {
        let cycle = self.now.get();
        let busy = self.display_deadline().is_some();
        let mono = self.mono_board();
        let busy_pin = if mono { 18 } else { 11 };
        let level = if mono { busy } else { !busy };
        Self::pin_change(&mut self.edges, cycle, busy_pin, &mut self.busy_level, level);
        if mono {
            Self::pin_change(&mut self.edges, cycle, 6, &mut self.nfc_level, self.nfc.borrow().irq());
            if let Some(radio) = &self.radio {
                Self::pin_change(&mut self.edges, cycle, 5, &mut self.radio_levels[0], radio.active && radio.chip.dio1());
                Self::pin_change(&mut self.edges, cycle, 21, &mut self.radio_levels[1], radio.active && radio.chip.busy(cycle));
            }
        }
    }

    fn pin_change(edges: &mut Vec<BoardEdge>, cycle: u64, pin: u8, old: &mut bool, new: bool) {
        if *old != new {
            *old = new;
            edges.push(BoardEdge { cycle, pin, level: new });
        }
    }
}

impl BoardModel for PaperSpi {
    fn name(&self) -> &'static str { if self.mono_board() { "m5stack-papermono" } else { "m5stack-papercolor" } }

    fn i2c_devices(&mut self) -> Vec<(u8, u8, Box<dyn I2cDevice>)> {
        self.i2c.reset();
        *self.pmic_device.borrow_mut() = M5pm1::with_power_timer(self.pmic.clone(), CPU_HZ)
            .with_wake_input(self.rtc_pmic_pin());
        self.i2c.attach(M5pm1::ADDRESS, PowerPort(self.pmic_device.clone()));
        self.i2c.attach(0x32, Clock(self.rtc.clone()));
        if self.mono_board() {
            self.i2c.attach(M5ioe1::ADDRESS, M5ioe1::new(Default::default(), 0)
                .with_revision(b'W').with_outputs(self.expander.clone()));
            self.i2c.attach(0x68, InertialSensor(self.imu_chip.clone()));
            self.touch_chip = Rc::new(RefCell::new(Ft5x06::new(self.touch.clone())));
            self.i2c.attach(0x38, TouchPort(self.touch_chip.clone()));
            self.i2c.attach(0x75, MonoCharger {
                outputs: self.expander.clone(), power: self.pmic.clone(), registers: Reg8Device::new("IP2315", &[]),
            });
            self.i2c.attach(0x50, NfcI2c { chip: self.nfc.clone(), time: self.now.clone(), outputs: self.expander.clone() });
        } else {
            self.i2c.attach(0x44, Sht40::new(self.env.clone(), self.now.clone(), MS, self.measurements.clone()));
            self.i2c.attach(0x18, self.dac.i2c_port());
            self.i2c.attach(0x40, Microphone(self.adc.clone()));
        }
        self.i2c.controller_devices()
    }

    fn input_levels(&self) -> Vec<(u8, bool)> {
        let mut pins = self.i2c.levels().to_vec();
        // G12/G13 are the SDMMC command/clock lines. With no powered card
        // they follow the SoC's pad pulls, including the driver's board probe.
        if self.mono_board() { pins.extend([(1, self.pmic_irq_high), (2, true), (3, true), (4, true), (5, false), (6, false), (18, self.busy_level), (21, false)]); }
        else { pins.extend([(1, true), (7, self.rtc_high), (9, true), (10, true), (11, self.busy_level)]); }
        pins
    }

    fn gpio_output_at(&mut self, cycle: VirtualCycle, _changes: &[(u8, bool)], enabled: u64, out: u64) {
        self.now.set(cycle);
        self.i2c.drive(cycle, enabled, out, &mut self.edges);
        let previous = std::mem::replace(&mut self.output, enabled & out);
        if let Display::Color(panel) = &mut self.display {
            if previous & (1 << 12) != 0 && self.output & (1 << 12) == 0 && enabled & (1 << 12) != 0 {
                panel.reset();
            }
            let select = enabled & !out & COLOR_SD.cs != 0;
            if self.sd_selected && !select {
                if let Some(card) = &mut self.sd { card.deselect(); }
            }
            self.sd_selected = select;
        }
        if let Some(radio) = &mut self.radio {
            let selected = enabled & !out & LORA_CS != 0;
            if radio.selected && !selected { radio.chip.deselect(cycle, US); }
            radio.selected = selected;
        }
        self.update_edges();
    }

    fn uses_spi_pins(&self) -> bool { true }
    fn observes_ledc(&self) -> bool { !self.mono_board() }
    fn ledc_output_at(&mut self, cycle: VirtualCycle, pwm: &dyn Fn(u8) -> Option<(f64, u32)>) {
        let carrier = pwm(COLOR_IR).is_some_and(|(hz, duty)| {
            (35_000.0..=41_000.0).contains(&hz) && (1..65535).contains(&duty)
        });
        self.ir.carrier(cycle, carrier);
    }

    fn has_spi_sd_slot(&self) -> bool { !self.mono_board() }
    fn reset_spi_sd_observation(&mut self) {
        if let Some(card) = self.sd.as_deref_mut() { card.reset_observation(); }
    }
    fn spi_sd_state(&self) -> Option<esp_periph::sdmmc::SdMediaState> { self.sd.as_deref().map(esp_periph::sdmmc::SpiSdCard::media_state) }
    fn set_spi_sd_present(&mut self, _cycle: VirtualCycle, present: bool) -> bool {
        self.sd.as_deref_mut().is_some_and(|card| card.set_present(present))
    }
    fn insert_spi_sd(&mut self, card: SdCard) { self.sd = Some(Box::new(SpiSdCard::new(card))); }
    fn spi_transfer_pins(&mut self, _host: u8, pins: SpiPins, tx: &[u8], rx_len: usize) -> Vec<u8> {
        let now = self.now.get();
        let matches_panel = |mosi: u8, cs: u8| pins.sclk & (1 << 15) != 0 && pins.mosi & (1u64 << mosi) != 0 && pins.cs & (1u64 << cs) != 0;
        if let Some(radio) = &mut self.radio {
            if radio.active && pins.sclk & (1 << 39) != 0 && pins.mosi & (1 << 38) != 0 && pins.cs & LORA_CS != 0 {
                let mut result = vec![0xff; rx_len];
                for i in 0..tx.len().max(rx_len) {
                    let byte = radio.chip.exchange(tx.get(i).copied().unwrap_or(0));
                    if pins.miso == Some(40) {
                        if let Some(dest) = result.get_mut(i) { *dest = byte; }
                    }
                }
                return result;
            }
        }
        let mut read = None;
        match &mut self.display {
            Display::Mono(panel) if matches_panel(14, 16) => panel.write(now, self.output & (1 << 17) != 0, tx),
            Display::Color(panel) if matches_panel(13, 44) => panel.write(now, self.output & (1 << 43) != 0, tx),
            Display::Color(_) if self.pmic.lock().unwrap().driven_high & (1 << 3) != 0 => {
                let ns = (u128::from(now) * 1_000_000_000 / u128::from(CPU_HZ)) as u64;
                read = self.sd.as_mut().and_then(|card| pins.transfer_sd(COLOR_SD, card, tx, rx_len, ns));
            }
            _ => {}
        }
        self.update_edges();
        read.unwrap_or_else(|| vec![0xff; rx_len])
    }

    fn touch_at(&mut self, cycle: VirtualCycle, x: u16, y: u16, down: bool) {
        if !self.mono_board() { return; }
        let mut points = self.touch.lock().unwrap();
        if points[0].is_some() != down {
            self.edges.push(BoardEdge { cycle, pin: 4, level: !down });
        }
        points[0] = down.then_some((x.min(479), y.min(799)));
    }

    fn next_deadline(&self) -> Option<u64> {
        self.display_deadline().into_iter()
            .chain(self.pmic.lock().unwrap().power_deadline())
            .chain(self.power_key_release)
            .chain(self.rtc.borrow().next_irq_check())
            .chain(self.nfc.borrow().deadline())
            .chain(self.radio.as_ref().and_then(|r| r.chip.deadline(self.now.get())))
            .chain(self.radio.as_ref().and_then(|r| r.peer.as_ref()).and_then(RadioPeer::deadline))
            .min()
    }
    fn set_imu_motion(&mut self, mode: u32) -> bool {
        if !self.mono_board() { return false; }
        self.imu.mode.store(mode, std::sync::atomic::Ordering::Relaxed);
        true
    }
    fn advance_to(&mut self, cycle: VirtualCycle) {
        self.now.set(cycle);
        if self.power_key_release.is_some_and(|release| cycle >= release) {
            self.power_key_release = None;
            self.pmic_device.borrow_mut().set_power_key_pressed(false);
        }
        let rtc_high = {
            let mut rtc = self.rtc.borrow_mut();
            rtc.advance(cycle);
            !rtc.irq()
        };
        let rtc_pin = self.rtc_pmic_pin();
        let mono = self.mono_board();
        let motion_level = if mono {
            self.imu.cycle.store(cycle, std::sync::atomic::Ordering::Relaxed);
            self.imu_chip.borrow_mut().motion_int1()
        } else { None };
        let soc_on = {
            let mut pmic = self.pmic.lock().unwrap();
            pmic.advance_power_timer(cycle);
            pmic.gpio_input(rtc_pin, rtc_high);
            if let Some(level) = motion_level { pmic.gpio_input(4, level); }
            if !mono {
                let card_detect = self.sd.as_deref().is_some_and(SpiSdCard::present) && pmic.driven_high & (1 << 4) != 0;
                pmic.gpio_input(1, !card_detect);
            }
            !pmic.power_off_requested
        };
        if mono {
            let pmic = self.pmic.lock().unwrap();
            let irq_high = !pmic.gpio_irq(1);
            let outputs = self.expander.get();
            let next_rgb = [pmic.led_enabled, outputs & (1 << 7) != 0, outputs & (1 << 8) != 0]
                .map(|high| u8::from(high) * 255);
            if next_rgb != self.mono_led[0] {
                self.mono_led[0] = next_rgb;
                self.mono_led_changes += 1;
            }
            Self::pin_change(&mut self.edges, cycle, 1, &mut self.pmic_irq_high, irq_high);
        } else {
            Self::pin_change(&mut self.edges, cycle, 7, &mut self.rtc_high, rtc_high);
        }
        if self.soc_was_on && !soc_on {
            match &mut self.display {
                Display::Mono(panel) => panel.power_loss(),
                Display::Color(panel) => panel.reset(),
            }
            self.nfc.borrow_mut().reset();
        }
        self.soc_was_on = soc_on;
        match &mut self.display { Display::Mono(p) => p.advance_to(cycle), Display::Color(p) => p.advance_to(cycle) }
        self.nfc.borrow_mut().advance(cycle);
        if let Some(radio) = &mut self.radio {
            let outputs = self.expander.get();
            let pmic = self.pmic.lock().unwrap();
            let active = !pmic.power_off_requested && pmic.driven_high & 4 != 0
                && outputs & LORA_RESET != 0;
            drop(pmic);
            if radio.active != active {
                radio.active = active;
                radio.chip.reset(cycle);
            }
            radio.advance(cycle, outputs & LORA_ANTENNA_TX != 0);
        }
        self.update_edges();
    }
    fn soc_powered(&self) -> Option<bool> { Some(!self.pmic.lock().unwrap().power_off_requested) }
    fn take_edges(&mut self) -> Vec<BoardEdge> { std::mem::take(&mut self.edges) }

    fn display(&self) -> Option<(u32, u32, Vec<u16>, u64)> {
        let (w, h, frame, updates) = match &self.display {
            Display::Mono(p) => (Ssd1677::WIDTH, Ssd1677::HEIGHT, &p.frame, p.refreshes),
            Display::Color(p) => (Ed2208::WIDTH, Ed2208::HEIGHT, &p.frame, p.refreshes),
        };
        Some((w as u32, h as u32, frame.clone(), updates))
    }
    fn display_version(&self) -> u64 {
        match &self.display { Display::Mono(p) => p.refreshes, Display::Color(p) => p.refreshes }
    }
    fn display_frames(&self) -> u64 { self.display_version() }
    fn rmt_frame(&mut self, pin: u8, bits: &[bool]) {
        if !self.mono_board() && pin == 21 { self.leds.from_bits(bits); }
    }
    fn leds(&self) -> Option<(&[[u8; 3]], u64)> {
        if self.mono_board() { Some((&self.mono_led, self.mono_led_changes)) }
        else { Some((&self.leds.leds, self.leds.updates)) }
    }
    fn i2s_buzzer_pin(&self) -> Option<u8> { self.mono_board().then_some(42) }
    fn i2s_buzzer_packed_stereo(&self) -> bool { self.mono_board() }
    fn i2s_codecs(&self) -> Option<I2sCodecs> {
        if self.mono_board() { return None; }
        let mut codecs = self.dac.i2s_codecs(0, 1, 40, 41, 38, 39);
        codecs.mck = Some(42);
        codecs.mic_lanes = self.adc.borrow().lanes();
        if self.output & (3u64 << 45) != 3u64 << 45 { codecs.speaker_gain = 0.0; }
        Some(codecs)
    }
    fn named_pin(&self, name: &str) -> Option<u8> {
        match (self.mono_board(), name) {
            (mono, "a" | "btn_a" | "button-a") => Some(if mono { 2 } else { 10 }),
            (mono, "b" | "btn_b" | "button-b") => Some(if mono { 3 } else { 9 }),
            (false, "c" | "btn_c" | "button-c") => Some(1),
            _ => None,
        }
    }
    fn accepts_command(&self, verb: &str) -> bool {
        match verb { "paper-tag" | "imu" => self.mono_board(), "sht40" => !self.mono_board(), "paper-battery" | "pwrkey" => true, _ => false }
    }
    fn board_command(&mut self, cycle: VirtualCycle, verb: &str, args: &[&str]) -> bool {
        match (verb, args) {
            ("pwrkey", [] | [_]) => {
                let duration = args.first().map_or(Ok(200), |ms| ms.parse::<u32>());
                let Ok(duration @ 1..) = duration else { return false; };
                if self.power_key_release.is_some() { return false; }
                self.power_key_release = Some(cycle.saturating_add(u64::from(duration) * MS));
                self.pmic_device.borrow_mut().set_power_key_pressed(true);
                true
            }
            ("paper-tag", [uid]) if self.mono_board() => {
                let tag = if *uid == "none" { Vec::new() } else {
                    if !uid.is_ascii() || !matches!(uid.len(), 8 | 14) || uid.starts_with("88") { return false; }
                    let tag = (0..uid.len()).step_by(2).map(|i| u8::from_str_radix(&uid[i..i + 2], 16)).collect::<Result<Vec<_>, _>>();
                    let Ok(tag) = tag else { return false; };
                    tag
                };
                self.nfc.borrow_mut().set_tag(tag);
                true
            }
            ("imu", args) if self.mono_board() => {
                let Ok(values) = args.iter().map(|value| value.parse::<f64>()).collect::<Result<Vec<_>, _>>() else { return false; };
                let &[ax, ay, az, gx, gy, gz] = values.as_slice() else { return false; };
                if !values.iter().all(|value| value.is_finite()) { return false; }
                self.imu_chip.borrow_mut().set_sample([ax, ay, az], [gx, gy, gz], None);
                true
            }
            ("paper-battery", [millivolts, charging, supply @ ..]) if supply.len() <= 1 => {
                let (Ok(mv), Ok(chg)) = (millivolts.parse::<u16>(), charging.parse::<u8>()) else { return false; };
                if !(2500..=4500).contains(&mv) || chg > 1 { return false; }
                let vbus = match supply.first() {
                    Some(value) => {
                        let Ok(value) = value.parse::<u16>() else { return false; };
                        if value > 5500 { return false; }
                        value
                    }
                    None => 5000 * u16::from(chg),
                };
                let mut pmic = self.pmic.lock().unwrap();
                pmic.battery_mv = mv;
                pmic.charging = chg != 0;
                pmic.vbus_mv = vbus;
                true
            }
            ("sht40", [temperature, humidity]) if !self.mono_board() => {
                let (Ok(t), Ok(h)) = (temperature.parse(), humidity.parse()) else { return false; };
                if !(-40.0..=125.0).contains(&t) || !(0.0..=100.0).contains(&h) { return false; }
                self.env.set([t, h]);
                true
            }
            _ => false,
        }
    }
    fn finish_radio_peer(&mut self) -> io::Result<()> {
        self.radio.as_mut().and_then(|r| r.peer.as_mut()).map_or(Ok(()), RadioPeer::finish)
    }
    fn set_service_property(&mut self, path: &str, property: &str, value: &str) -> bool {
        match path {
            "/board/imu" if self.mono_board() => self.imu_chip.borrow_mut().set_service_axis(property, value),
            "/board/pmic" => self.pmic.lock().unwrap().set_supply_fixture(property, value),
            "/board/rtc" if property == "unix-time" => self.rtc.borrow_mut().set_unix_time(value),
            "/board/charger" if self.mono_board() && property == "charging" => {
                self.pmic.lock().unwrap().set_supply_fixture(property, value)
            }
            "/board/sht40" if !self.mono_board() => {
                let [t, h] = self.env.get().map(|value| value.to_string());
                match property {
                    "temperature-c" => self.board_command(self.now.get(), "sht40", &[value, &h]),
                    "humidity-pct" => self.board_command(self.now.get(), "sht40", &[&t, value]),
                    _ => false,
                }
            }
            _ => false,
        }
    }

    fn service_state(&self) -> Vec<(&'static str, esp_soc::json::Json)> {
        use esp_soc::json::Json;
        let rtc = self.rtc.borrow();
        let pmic = self.pmic.lock().unwrap();
        let (bytes, refreshes) = match &self.display {
            Display::Mono(panel) => (panel.bytes_written, panel.refreshes),
            Display::Color(panel) => (panel.bytes_written, panel.refreshes),
        };
        let mut panel = vec![
            ("busy".into(), Json::Bool(self.display_deadline().is_some())),
            ("busy_until_cycle".into(), self.display_deadline().map_or(Json::Null, Json::counter)),
            ("bytes_written".into(), Json::counter(bytes)),
            ("refreshes".into(), Json::counter(refreshes)),
        ];
        if let Display::Mono(mono) = &self.display {
            panel.push(("update_control".into(), Json::Int(i64::from(mono.control()))));
            panel.push(("waveform_timing".into(), mono.waveform_timing().map_or(Json::Null, |bytes| Json::register_bytes(bytes.iter().copied()))));
        }
        let mut nodes = vec![
            ("panel/controller", Json::Obj(panel)),
            ("rtc", Json::object([("registers", Json::register_bytes(rtc.registers().iter().copied())),
                                 ("irq", Json::Bool(rtc.irq())), ("unix-time", Json::Int(rtc.unix_time()))])),
            ("pmic", Json::object([
                ("battery_mv", Json::Int(i64::from(pmic.battery_mv))),
                ("vbus_mv", Json::Int(i64::from(pmic.vbus_mv))),
                ("vbat-mv", Json::Int(pmic.battery_mv.into())),
                ("vin-mv", Json::Int(pmic.vbus_mv.into())),
                ("vinout-mv", Json::Int(pmic.vinout_mv.into())),
                ("temperature-c", Json::Int(pmic.temperature_c.into())),
                ("charging", Json::Bool(pmic.charging)),
                ("driven_high", Json::Int(i64::from(pmic.driven_high))),
                ("gpio-input-bits", Json::Int(pmic.gpio.input_levels().into())),
            ])),
        ];
        if self.mono_board() {
            let point = self.touch.lock().unwrap()[0];
            nodes.push(("touch", Json::object([
                ("report_reads", Json::counter(self.touch_chip.borrow().reads)),
                ("irq_pin", Json::Int(4)), ("irq_level", Json::Bool(point.is_none())),
                ("x", point.map_or(Json::Null, |(x, _)| Json::Int(i64::from(x)))),
                ("y", point.map_or(Json::Null, |(_, y)| Json::Int(i64::from(y)))),
            ])));
            nodes.push(("imu", self.imu_chip.borrow().service_state()));
            nodes.push(("charger", Json::object([("charging", Json::Bool(pmic.charging && pmic.vbus_mv > 1000))])));
        } else {
            let [temperature, humidity] = self.env.get();
            nodes.push(("sht40", Json::object([
                ("temperature-c", Json::Float(temperature.into())), ("humidity-pct", Json::Float(humidity.into())),
            ])));
        }
        nodes
    }
    fn report(&self) -> String {
        match &self.display {
            Display::Mono(p) => {
                let radio = self.radio.as_ref().unwrap();
                format!("[{}] SSD1677 refreshes={} bytes={} soft-i2c={} LoRa tx={} rx={} NFC selections={}",
                    self.name(), p.refreshes, p.bytes_written, self.i2c.transactions(), radio.tx, radio.rx, self.nfc.borrow().uid_reads)
            }
            Display::Color(p) => {
                let mut report = format!("[{}] ED2208 refreshes={} bytes={} soft-i2c={} SHT40 samples={} LED updates={}",
                    self.name(), p.refreshes, p.bytes_written, self.i2c.transactions(), self.measurements.get(), self.leds.updates);
                if self.ir.count != 0 {
                    report += &format!("\n[{}] GPIO48 NEC: {} frames", self.name(), self.ir.count);
                    for &(address, command) in &self.ir.recent {
                        report += &format!(" address=0x{address:04x}/command=0x{command:02x}");
                    }
                }
                report
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read_pmic(device: &mut dyn I2cDevice, register: u8) -> u8 {
        assert!(device.start(false));
        assert!(device.write(register));
        assert!(device.start(true));
        let value = device.read();
        device.stop();
        value
    }

    #[test]
    fn pmic_power_key_tracks_duration_and_latches_event_on_both_paper_boards() {
        for mut board in [PaperSpi::mono(None).unwrap(), PaperSpi::color()] {
            let (_, _, mut pmic) = board.i2c_devices().into_iter()
                .find(|(_, address, _)| *address == M5pm1::ADDRESS).unwrap();
            let start = 5 * MS;
            board.advance_to(start);
            assert!(!board.board_command(start, "pwrkey", &["0"]));
            assert!(!board.board_command(start, "pwrkey", &["invalid"]));
            assert_eq!(read_pmic(&mut *pmic, 0x48), 0);

            assert!(board.board_command(start, "pwrkey", &["25"]));
            assert!(!board.board_command(start, "pwrkey", &[]));
            assert_eq!(read_pmic(&mut *pmic, 0x48), 0x81);
            board.advance_to(start + 25 * MS - 1);
            assert_eq!(read_pmic(&mut *pmic, 0x48), 1);
            let release = start + 25 * MS;
            board.advance_to(release);
            assert_eq!(read_pmic(&mut *pmic, 0x48), 0);

            assert!(board.board_command(release, "pwrkey", &[]));
            assert_eq!(board.power_key_release, Some(release + 200 * MS));
            board.advance_to(release + 200 * MS);
            assert_eq!(read_pmic(&mut *pmic, 0x48), 0x80);
            assert_eq!(read_pmic(&mut *pmic, 0x48), 0);
        }
    }
}
