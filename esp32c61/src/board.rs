//! M5Stack C158 wiring. ESP GPIO0/1 share the HP I2C controller and M5GFX's software probe.
//! KEY1–3 terminate at M5PM1, whose open-drain IRQ is routed back to ESP GPIO2.
use crate::{Soc, C61};
use esp_periph::i2c::{I2cDevice, m5::{M5ioe1, M5pm1, M5pm1State}};
use esp_periph::sdmmc::{SdCard, SdMediaState, SpiSdCard};
use esp_soc::{
    board::{BoardEdge, SpiPins, VirtualCycle}, devices::{bmi270::Bmi270, i2c_wiring::I2cWiring, imu_motion::ImuMotion},
    json::Json, pins::PinRoutes, BoardModel,
};
use std::{cell::{Cell, RefCell}, rc::Rc, sync::{Arc, Mutex, atomic::Ordering}};

const SDA: u8 = 0;
const SCL: u8 = 1;
const PM1_IRQ: u8 = 2;
const MATRIX_RAIL: u16 = 1 << 3;
const SD: SpiPins = SpiPins { sclk: 1 << 25, mosi: 1 << 27, miso: Some(26), cs: 1 << 28 };
const SD_DETECT: u8 = 9; // M5IOE1 IO10, active low when media is seated
const BUZZER_RAIL: u16 = 1 << 1;
const BUZZER_PWM_PIN: u16 = 1 << 10; // M5IOE1 IO11
const AUDIO_RATE: u32 = 24_000;
const MATRIX_ADDRESS: u8 = 0x72;

pub struct CoreMatrix {
    bus: I2cWiring,
    pm1: Rc<RefCell<M5pm1>>,
    power: Arc<Mutex<M5pm1State>>,
    ioe: Rc<RefCell<M5ioe1>>,
    outputs: Rc<Cell<u16>>,
    imu: Rc<RefCell<Bmi270>>,
    motion: Arc<ImuMotion>,
    matrix: Rc<RefCell<Matrix>>,
    power_release: Option<VirtualCycle>,
    soc_was_on: bool,
    cycle: VirtualCycle,
    irq_high: bool,
    sd: Option<SpiSdCard>,
    sd_cs_low: bool,
    pcm: Vec<i16>,
    phase: u32,
}

impl CoreMatrix {
    pub fn new() -> Self {
        let power = Arc::new(Mutex::new(M5pm1State::default()));
        {
            let mut state = power.lock().unwrap();
            state.vbus_mv = 5000;
            for pin in 0..3 { state.gpio_input(pin, true); }
        }
        let pm1 = Rc::new(RefCell::new(M5pm1::with_power_timer(power.clone(), C61::CPU_HZ)));
        let outputs = Rc::new(Cell::new(0));
        let ioe = Rc::new(RefCell::new(M5ioe1::new(Arc::default(), 0xc158).with_outputs(outputs.clone())));
        let motion = Arc::new(ImuMotion::default());
        let imu = Rc::new(RefCell::new(Bmi270::new(motion.clone(), C61::CPU_HZ).with_any_motion()));
        let matrix = Rc::new(RefCell::new(Matrix::new(outputs.clone())));
        let bus = I2cWiring::new((SDA, SCL), vec![
            (M5pm1::ADDRESS, pm1.clone()), (M5ioe1::ADDRESS, ioe.clone()),
            (0x68, imu.clone()), (MATRIX_ADDRESS, matrix.clone()),
        ]);
        Self { bus, pm1, power, ioe, outputs, imu, motion, matrix, power_release: None, soc_was_on: true, cycle: 0, irq_high: true, sd: None, sd_cs_low: false, pcm: Vec::new(), phase: 0 }
    }
    fn buzzer(&self) -> Option<(u16, u16)> {
        let ioe = self.ioe.borrow();
        (self.outputs.get() & BUZZER_RAIL != 0 && ioe.output_enabled(BUZZER_PWM_PIN)).then(|| ioe.pwm(2)).flatten()
    }

    fn advance_audio(&mut self, cycle: VirtualCycle) {
        let samples_at = |t| t * u64::from(AUDIO_RATE) / C61::CPU_HZ;
        let count = samples_at(cycle).saturating_sub(samples_at(self.cycle)) as usize;
        if let Some((hz, duty)) = self.buzzer() {
            for _ in 0..count {
                self.phase = (self.phase + u32::from(hz)) % AUDIO_RATE;
                self.pcm.push(if self.phase * 4096 < u32::from(duty) * AUDIO_RATE { 8192 } else { -8192 });
            }
        } else if !self.pcm.is_empty() {
            self.pcm.resize(self.pcm.len() + count, 0);
        }
    }
    fn card_detect(&mut self) {
        self.ioe.borrow_mut().set_input(SD_DETECT, !self.sd.as_ref().is_some_and(SpiSdCard::present));
    }
}

impl Default for CoreMatrix { fn default() -> Self { Self::new() } }

impl BoardModel for CoreMatrix {
    fn name(&self) -> &'static str { "m5stack-corematrix" }
    fn i2c_devices(&mut self) -> Vec<(u8, u8, Box<dyn I2cDevice>)> { self.bus.port(0).collect() }
    fn observes_gpio_pads(&self) -> bool { true }
    fn open_drain_readback(&self) -> bool { true }
    fn gpio_waveform_at(&mut self, cycle: VirtualCycle, routes: PinRoutes<'_>) { self.bus.sync(cycle, &routes); }
    fn input_levels(&self) -> Vec<(u8, bool)> {
        self.bus.levels().chain([(PM1_IRQ, self.irq_high)]).collect()
    }
    fn next_deadline(&self) -> Option<VirtualCycle> {
        self.power_release.into_iter().chain(self.power.lock().unwrap().power_deadline())
            .chain(self.imu.borrow().motion_deadline()).min()
    }
    fn advance_to(&mut self, cycle: VirtualCycle) {
        self.advance_audio(cycle);
        self.cycle = cycle;
        self.motion.cycle.store(cycle, Ordering::Relaxed);
        if self.power_release.is_some_and(|due| cycle >= due) {
            self.pm1.borrow_mut().set_power_key_pressed(false);
            self.power_release = None;
        }
        let motion_irq = {
            let mut imu = self.imu.borrow_mut();
            imu.advance_motion(cycle);
            imu.int1_drive().unwrap_or(false)
        };
        let soc_on = {
            let mut power = self.power.lock().unwrap();
            power.advance_power_timer(cycle);
            power.gpio_input(4, motion_irq);
            !power.power_off_requested
        };
        if self.soc_was_on && !soc_on {
            self.outputs.set(0);
            *self.ioe.borrow_mut() = M5ioe1::new(Arc::default(), 0xc158).with_outputs(self.outputs.clone());
            self.card_detect();
            if let Some(card) = &mut self.sd { card.deselect(); }
        }
        self.soc_was_on = soc_on;
        self.matrix.borrow_mut().sync_power();
    }
    fn soc_powered(&self) -> Option<bool> { Some(!self.power.lock().unwrap().power_off_requested) }
    fn take_edges(&mut self) -> Vec<BoardEdge> {
        let mut edges = self.bus.edges();
        let high = !self.pm1.borrow().drives_irq(3);
        if self.irq_high != high {
            self.irq_high = high;
            edges.push(BoardEdge { cycle: self.cycle, pin: PM1_IRQ, level: high });
        }
        edges
    }
    fn gpio_output_at(&mut self, _: VirtualCycle, _: &[(u8, bool)], enabled: u64, output: u64) {
        let cs_low = enabled & SD.cs != 0 && output & SD.cs == 0;
        if self.sd_cs_low && !cs_low {
            if let Some(card) = &mut self.sd { card.deselect(); }
        }
        self.sd_cs_low = cs_low;
    }
    fn has_spi_sd_slot(&self) -> bool { true }
    fn insert_spi_sd(&mut self, card: SdCard) { self.sd = Some(SpiSdCard::new(card)); self.card_detect(); }
    fn set_spi_sd_present(&mut self, _: VirtualCycle, present: bool) -> bool {
        let changed = self.sd.as_mut().is_some_and(|card| card.set_present(present));
        self.card_detect();
        changed
    }
    fn spi_sd_state(&self) -> Option<SdMediaState> { self.sd.as_ref().map(SpiSdCard::media_state) }
    fn spi_transfer_pins(&mut self, _: u8, pins: SpiPins, tx: &[u8], rx_len: usize) -> Vec<u8> {
        if let Some(card) = &mut self.sd {
            if self.outputs.get() & 1 != 0 {
                let ns = (u128::from(self.cycle) * 1_000_000_000 / u128::from(C61::CPU_HZ)) as u64;
                if let Some(rx) = pins.transfer_sd(SD, card, tx, rx_len, ns) { return rx; }
            } else {
                card.deselect();
            }
        }
        vec![0xff; rx_len]
    }
    fn board_audio(&self) -> (&[i16], u32) { (&self.pcm, AUDIO_RATE) }
    fn display(&self) -> Option<(u32, u32, Vec<u16>, u64)> {
        let m = self.matrix.borrow();
        let level = if m.power && m.system && m.enabled && m.mode_16com { (255 * (m.duty as u16 + 1) / 16) as u8 } else { 0 };
        let v = u16::from(level);
        let color = (v >> 3) << 11 | (v >> 2) << 5 | v >> 3;
        let pixels = (0..256).map(|i| {
            let bit = (i % 8) ^ 4; // M5GFX Panel_TM1680::display packs A3–A0 in the upper half
            if m.ram[i / 8] & (1 << bit) != 0 { color } else { 0 }
        }).collect();
        Some((16, 16, pixels, m.version))
    }
    fn display_version(&self) -> u64 { self.matrix.borrow().version }
    fn report(&self) -> String {
        let m = self.matrix.borrow();
        format!("[emu] CoreMatrix: {} software I2C frames, IOE1 outputs {:#06x}, {} matrix writes",
            self.bus.transactions(), self.outputs.get(), m.frames)
    }
    fn display_frames(&self) -> u64 { self.matrix.borrow().frames }
    fn set_imu_motion(&mut self, mode: u32) -> bool {
        if mode > 1 { return false; }
        self.motion.mode.store(mode, Ordering::Relaxed);
        true
    }
    fn imu_motion(&self) -> u32 { self.motion.mode.load(Ordering::Relaxed) }
    fn accepts_command(&self, verb: &str) -> bool { matches!(verb, "key-edge" | "pwrkey" | "imu") }
    fn board_command(&mut self, cycle: VirtualCycle, verb: &str, args: &[&str]) -> bool {
        match (verb, args) {
            ("key-edge", [key, down]) => {
                let pin = match *key { "a" | "A" => 0, "b" | "B" => 1, "c" | "C" => 2, _ => return false };
                let high = match *down { "0" | "false" | "up" => true, "1" | "true" | "down" => false, _ => return false };
                self.power.lock().unwrap().gpio_input(pin, high);
            }
            ("pwrkey", [ms]) => {
                let Ok(ms @ 1..=30000) = ms.parse::<u64>() else { return false };
                self.pm1.borrow_mut().set_power_key_pressed(true);
                self.power_release = Some(cycle.saturating_add(ms * (C61::CPU_HZ / 1000)));
            }
            ("imu", [ax, ay, az, gx, gy, gz]) => {
                let values = [ax, ay, az, gx, gy, gz].map(|s| s.parse::<f64>().ok().filter(|x| x.is_finite()));
                let [Some(ax), Some(ay), Some(az), Some(gx), Some(gy), Some(gz)] = values else { return false };
                // M5Unified IMU_Class: board X=+Y, Y=-X, Z=+Z.
                self.imu.borrow_mut().set_sample([-ay, ax, az], [-gy, gx, gz], None);
            }
            _ => return false,
        }
        true
    }
    fn set_service_property(&mut self, path: &str, property: &str, value: &str) -> bool {
        match path {
            "/board/pmic" => self.power.lock().unwrap().set_supply_fixture(property, value),
            "/board/ioe1" => self.ioe.borrow_mut().set_fixture(property, value),
            "/board/imu" => self.imu.borrow_mut().set_service_axis(property, value),
            _ => false,
        }
    }
    fn service_state(&self) -> Vec<(&'static str, Json)> {
        let m = self.matrix.borrow();
        let power = self.power.lock().unwrap();
        vec![
            ("matrix", Json::object([("powered", Json::Bool(m.power)), ("frames", Json::counter(m.frames))])),
            ("pmic", Json::object([("gpio_input_bits", Json::counter(u64::from(power.gpio.input_levels()))), ("irq", Json::Bool(!self.irq_high)), ("soc_powered", Json::Bool(!power.power_off_requested))])),
            ("ioe1", Json::object([("outputs", Json::counter(self.outputs.get().into()))])),
            ("imu", self.imu.borrow().service_state()),
        ]
    }
}

/// TM1680 serial commands and display RAM. UIFlow2 and Arduino writes route through the same I2C device
/// as the power-on GPIO probe. See M5GFX Panel_TM1680::{getInitCommands,display}.
struct Matrix {
    outputs: Rc<Cell<u16>>,
    ram: [u8; 128],
    power: bool,
    system: bool,
    enabled: bool,
    mode_16com: bool,
    duty: u8,
    address: Option<u8>,
    modified: bool,
    version: u64,
    frames: u64,
}

impl Matrix {
    fn new(outputs: Rc<Cell<u16>>) -> Self {
        Self { outputs, ram: [0; 128], power: false, system: false, enabled: false, mode_16com: false,
            duty: 0, address: None, modified: false, version: 0, frames: 0 }
    }
    fn sync_power(&mut self) {
        let power = self.outputs.get() & MATRIX_RAIL != 0;
        if self.power == power { return; }
        self.power = power;
        self.version = self.version.wrapping_add(1);
        if !power {
            self.ram.fill(0);
            self.system = false;
            self.enabled = false;
            self.mode_16com = false;
            self.duty = 0;
        }
    }
}

impl I2cDevice for Matrix {
    fn start(&mut self, read: bool) -> bool {
        self.sync_power();
        self.address = None;
        self.power && !read
    }
    fn write(&mut self, byte: u8) -> bool {
        if let Some(a) = self.address {
            self.ram[a as usize] = byte;
            self.address = Some(a.wrapping_add(1) & 0x7f);
            self.modified = true;
        } else if byte < 0x80 {
            self.address = Some(byte);
        } else {
            match byte {
                0x80 => self.system = false, 0x81 => self.system = true,
                0x82 => self.enabled = false, 0x83 => self.enabled = true,
                0xa4 => self.mode_16com = true,
                0xb0..=0xbf => self.duty = byte & 15,
                _ => return true,
            }
            self.version = self.version.wrapping_add(1);
        }
        true
    }
    fn read(&mut self) -> u8 { 0xff }
    fn stop(&mut self) {
        if std::mem::take(&mut self.modified) {
            self.frames = self.frames.wrapping_add(1);
            self.version = self.version.wrapping_add(1);
        }
    }
}
