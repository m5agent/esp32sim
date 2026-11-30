//! Deterministic samples for the CoreS3 Port A ENV family examples.
use std::cell::{Cell, RefCell};
use std::rc::Rc;

use esp_periph::i2c::I2cDevice;
use esp_soc::devices::{
    bmp280::Bmp280,
    enviii::{QMP6988_ADDRESS, Qmp6988, SHT30_ADDRESS, Sample, Sht30},
};
use esp_soc::json::Json;

#[derive(Clone, Copy)]
pub(super) enum EnvKind {
    Env,
    EnvIii,
    EnvPro,
}

type Sensor = Rc<RefCell<dyn I2cDevice>>;

pub(super) struct Env {
    kind: EnvKind,
    sample: Rc<Cell<Sample>>,
    sensors: Vec<(u8, Sensor)>,
    completed_reads: Rc<Cell<u64>>,
}

impl Env {
    pub fn new(kind: EnvKind) -> Self {
        let sample = Rc::new(Cell::new(Sample { temperature_c: 25.5, humidity_pct: 48.5 }));
        let mut sensors: Vec<(u8, Sensor)> = Vec::new();
        if matches!(kind, EnvKind::EnvPro) {
            sensors.push((0x77, Rc::new(RefCell::new(Bme688::new(sample.clone())))));
        } else {
            sensors.push((SHT30_ADDRESS, Rc::new(RefCell::new(Sht30::new(sample.clone())))));
            sensors.push((QMP6988_ADDRESS, Rc::new(RefCell::new(Qmp6988::default()))));
            if matches!(kind, EnvKind::Env) {
                sensors.push((0x5c, Rc::new(RefCell::new(Dht12::new(sample.clone())))));
                sensors.push((0x76, Rc::new(RefCell::new(Bmp280::new()))));
            }
        }
        Self { kind, sample, sensors, completed_reads: Rc::new(Cell::new(0)) }
    }

    pub fn ports(&self) -> impl Iterator<Item = (u8, Box<dyn I2cDevice>)> + '_ {
        self.sensors.iter().map(|(address, device)| {
            let port = Port { device: device.clone(), completed_reads: self.completed_reads.clone() };
            (*address, Box::new(port) as Box<dyn I2cDevice>)
        })
    }

    pub fn set_sample(&mut self, temperature: &str, humidity: &str) -> bool {
        let (Ok(temperature), Ok(humidity)) = (temperature.parse::<i32>(), humidity.parse::<i32>()) else { return false; };
        // The originals exercise positive temperature and full humidity range; this
        // also keeps the legacy DHT12 driver's unsigned whole-byte decoding in range.
        if !(0..=6000).contains(&temperature) || !(0..=10000).contains(&humidity) { return false; }
        self.sample.set(Sample { temperature_c: temperature as f32 / 100.0, humidity_pct: humidity as f32 / 100.0 });
        true
    }

    pub fn state(&self) -> Json {
        let sample = self.sample.get();
        Json::object([
            ("profile", Json::Str(match self.kind { EnvKind::Env => "env-family", EnvKind::EnvIii => "env-iii", EnvKind::EnvPro => "env-pro" }.into())),
            ("temperature-centic", Json::Int((sample.temperature_c * 100.0).round() as i64)),
            ("humidity-centipct", Json::Int((sample.humidity_pct * 100.0).round() as i64)),
            ("read-bytes", Json::counter(self.completed_reads.get())),
        ])
    }
}

struct Port {
    device: Sensor,
    completed_reads: Rc<Cell<u64>>,
}

impl I2cDevice for Port {
    fn pins(&self) -> Option<(u8, u8)> { Some((2, 1)) }
    fn start(&mut self, read: bool) -> bool { self.device.borrow_mut().start(read) }
    fn write(&mut self, byte: u8) -> bool { self.device.borrow_mut().write(byte) }
    fn read(&mut self) -> u8 {
        self.completed_reads.set(self.completed_reads.get() + 1);
        self.device.borrow_mut().read()
    }
    fn stop(&mut self) { self.device.borrow_mut().stop(); }
}

/// The DHT12 provides a five-byte, checksum-protected reading from register zero.
struct Dht12 {
    sample: Rc<Cell<Sample>>,
    cursor: usize,
    reply: [u8; 5],
}

impl Dht12 {
    fn new(sample: Rc<Cell<Sample>>) -> Self { Self { sample, cursor: 0, reply: [0; 5] } }

    fn measure(&mut self) {
        let sample = self.sample.get();
        let humidity = (sample.humidity_pct * 10.0).round() as u16;
        let temperature = (sample.temperature_c * 10.0).round() as u16;
        let data = [(humidity / 10) as u8, (humidity % 10) as u8,
                    (temperature / 10) as u8, (temperature % 10) as u8];
        self.reply[..4].copy_from_slice(&data);
        self.reply[4] = data.into_iter().fold(0, u8::wrapping_add);
    }
}

impl I2cDevice for Dht12 {
    fn start(&mut self, read: bool) -> bool {
        if read { self.measure(); }
        true
    }
    fn write(&mut self, register: u8) -> bool {
        self.cursor = usize::from(register);
        true
    }
    fn read(&mut self) -> u8 {
        let byte = self.reply.get(self.cursor).copied().unwrap_or(0xff);
        self.cursor = self.cursor.saturating_add(1);
        byte
    }
}

/// BME688 register layout exercised by the pinned UIFlow2 BME68X_I2C driver.
/// The synthetic calibration leaves only T1/T2, P1 and H2 nonzero. This makes
/// the ADC conversion invertible while the guest runs the normal compensation.
struct Bme688 {
    sample: Rc<Cell<Sample>>,
    first: bool,
    address: u8,
    regs: [u8; 256],
}

impl Bme688 {
    const T1: u16 = 25_000;
    const T2: u16 = 30_000;
    const P1: u16 = 32_768;
    const H2: u16 = 1_024;

    fn new(sample: Rc<Cell<Sample>>) -> Self {
        let mut sensor = Self { sample, first: true, address: 0, regs: [0; 256] };
        sensor.reset();
        sensor
    }

    fn reset(&mut self) {
        self.regs.fill(0);
        self.regs[0xd0] = 0x61;
        self.regs[0xf0] = 1;
        self.regs[0x8a..=0x8b].copy_from_slice(&Self::T2.to_le_bytes());
        self.regs[0x8e..=0x8f].copy_from_slice(&Self::P1.to_le_bytes());
        self.regs[0xe1] = (Self::H2 >> 4) as u8;
        self.regs[0xe2] = ((Self::H2 & 0xf) << 4) as u8;
        self.regs[0xe9..=0xea].copy_from_slice(&Self::T1.to_le_bytes());
    }

    fn measure(&mut self) {
        let sample = self.sample.get();
        let t = f64::from(sample.temperature_c) * 5120.0 / f64::from(Self::T2) * 16_384.0 + f64::from(Self::T1) * 16.0;
        let p = 1_048_576.0 - 100_500.0 * f64::from(Self::P1) / 6250.0;
        let humidity = (f64::from(sample.humidity_pct) * 262_144.0 / f64::from(Self::H2)).round() as u16;
        self.regs[0x1d] = 0x80;
        self.regs[0x1e] = self.regs[0x1e].wrapping_add(1);
        self.regs[0x1f..=0x21].copy_from_slice(&Self::adc_bytes(p));
        self.regs[0x22..=0x24].copy_from_slice(&Self::adc_bytes(t));
        self.regs[0x25..=0x26].copy_from_slice(&humidity.to_be_bytes());
    }

    fn adc_bytes(value: f64) -> [u8; 3] {
        let [_, high, mid, low] = ((value.round() as u32) << 4).to_be_bytes();
        [high, mid, low]
    }
}

impl I2cDevice for Bme688 {
    fn start(&mut self, read: bool) -> bool { self.first = !read; true }
    fn write(&mut self, byte: u8) -> bool {
        if self.first { self.address = byte; self.first = false; return true; }
        let address = self.address;
        self.address = self.address.wrapping_add(1);
        match address {
            0xe0 if byte == 0xb6 => self.reset(),
            0x74 => {
                if byte & 3 == 1 { self.measure(); }
                self.regs[0x74] = byte & !3; // forced conversion returns to sleep
            }
            0x50..=0x75 => self.regs[usize::from(address)] = byte,
            _ => {}
        }
        true
    }
    fn read(&mut self) -> u8 {
        let address = self.address;
        self.address = self.address.wrapping_add(1);
        let value = self.regs[usize::from(address)];
        if address == 0x2d { self.regs[0x1d] &= !0x80; }
        value
    }
}
