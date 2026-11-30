//! Port A Unit DoF6, DoF9, DoF10 and BMM350. The original guest drivers read
//! BMI270, direct BMM350 and SPL06-001 registers at their separate addresses.
use std::cell::RefCell;
use std::rc::Rc;

use esp_periph::i2c::{I2cDevice, Reg8Device};
use esp_soc::devices::Bmi270;
use esp_soc::json::Json;

use crate::periph::CPU_HZ;

const BMI270_ADDRESS: u8 = 0x68;
const BMM350_ADDRESS: u8 = 0x14;
const SPL06_ADDRESS: u8 = 0x76;

#[derive(Clone, Copy)]
pub(super) enum Kind { Six, Nine, Ten, Magnetometer }

struct PortState<D> {
    device: D,
    reads: u64,
}

type SharedPort<D> = Rc<RefCell<PortState<D>>>;

fn shared<D>(device: D) -> SharedPort<D> {
    Rc::new(RefCell::new(PortState { device, reads: 0 }))
}

struct PortA<D>(SharedPort<D>);

impl<D: I2cDevice> I2cDevice for PortA<D> {
    fn pins(&self) -> Option<(u8, u8)> { Some((2, 1)) }
    fn start(&mut self, read: bool) -> bool { self.0.borrow_mut().device.start(read) }
    fn write(&mut self, byte: u8) -> bool { self.0.borrow_mut().device.write(byte) }
    fn read(&mut self) -> u8 {
        let mut port = self.0.borrow_mut();
        port.reads += 1;
        port.device.read()
    }
    fn stop(&mut self) { self.0.borrow_mut().device.stop(); }
}

struct Bmm350 {
    regs: Reg8Device,
    selected: Option<u8>,
    dummy: u8,
}

impl Bmm350 {
    fn new() -> Self {
        Self { regs: Reg8Device::new("BMM350", &[(0x00, 0x33)]), selected: None, dummy: 0 }
    }
    fn sample(&mut self, field: [i32; 3]) {
        let raw = [field[0], field[1], field[2], 51_454];
        for (target, value) in self.regs.regs[0x31..0x3d].as_chunks_mut::<3>().0.iter_mut().zip(raw) {
            target.copy_from_slice(&value.to_le_bytes()[..3]);
        }
    }
}

impl I2cDevice for Bmm350 {
    fn start(&mut self, read: bool) -> bool {
        if read { self.dummy = 2; } else { self.selected = None; }
        self.regs.start(read)
    }
    fn write(&mut self, byte: u8) -> bool {
        match self.selected {
            None => self.selected = Some(byte),
            Some(register) => {
                self.selected = Some(register.wrapping_add(1));
                if register == 0x50 {
                    // The fixture uses zero OTP compensation words, exposed only
                    // after a valid direct OTP read command from the driver.
                    self.regs.regs[0x55] = u8::from(byte & 0xe0 == 0x20);
                }
            }
        }
        self.regs.write(byte)
    }
    fn read(&mut self) -> u8 {
        if self.dummy != 0 { self.dummy -= 1; return 0; }
        self.regs.read()
    }
}

fn pressure_device() -> Reg8Device {
    // SPL06 c0=50, c1=0, c00=100000 and c10=100000. The raw pressure
    // samples below are encoded for the driver's documented 8x oversampling.
    Reg8Device::new("SPL06-001", &[(0x0d, 0x10), (0x10, 3), (0x11, 0x20),
        (0x13, 0x18), (0x14, 0x6a), (0x15, 0x01), (0x16, 0x86), (0x17, 0xa0)])
}

pub(super) struct DofUnit {
    motion: Option<SharedPort<Bmi270>>,
    field: Option<SharedPort<Bmm350>>,
    pressure: Option<SharedPort<Reg8Device>>,
    sample: &'static str,
}

impl DofUnit {
    pub fn new(kind: Kind) -> Self {
        let mut unit = Self {
            motion: (!matches!(kind, Kind::Magnetometer)).then(|| shared(Bmi270::new(Default::default(), CPU_HZ))),
            field: (!matches!(kind, Kind::Six)).then(|| shared(Bmm350::new())),
            pressure: matches!(kind, Kind::Ten).then(|| shared(pressure_device())),
            sample: "a",
        };
        unit.set_sample("a");
        unit
    }

    pub fn ports(&self) -> Vec<(u8, Box<dyn I2cDevice>)> {
        let mut ports: Vec<(u8, Box<dyn I2cDevice>)> = Vec::new();
        if let Some(sensor) = &self.motion { ports.push((BMI270_ADDRESS, Box::new(PortA(sensor.clone())))); }
        if let Some(sensor) = &self.field { ports.push((BMM350_ADDRESS, Box::new(PortA(sensor.clone())))); }
        if let Some(sensor) = &self.pressure { ports.push((SPL06_ADDRESS, Box::new(PortA(sensor.clone())))); }
        ports
    }

    pub fn set_sample(&mut self, sample: &str) -> bool {
        let (key, accel, field, pressure_pa) = match sample {
            "a" => ("a", [0.6, 0.0, 0.8], [6000, 1000, -1800], 101_325),
            "b" => ("b", [0.0, -0.6, 0.8], [1000, 6000, 2100], 89_000),
            _ => return false,
        };
        if let Some(sensor) = &self.motion { sensor.borrow_mut().device.set_sample(accel, [0.0; 3], None); }
        if let Some(sensor) = &self.field { sensor.borrow_mut().device.sample(field); }
        if let Some(sensor) = &self.pressure {
            let mut sensor = sensor.borrow_mut();
            let raw = ((i64::from(pressure_pa) - 100_000) * 7_864_320 / 100_000) as i32;
            sensor.device.regs[..3].copy_from_slice(&raw.to_be_bytes()[1..]);
        }
        self.sample = key;
        true
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("sample", Json::Str(self.sample.into())),
            ("bmi270-reads", Json::counter(self.motion.as_ref().map_or(0, |port| port.borrow().reads))),
            ("bmm350-reads", Json::counter(self.field.as_ref().map_or(0, |port| port.borrow().reads))),
            ("spl06-reads", Json::counter(self.pressure.as_ref().map_or(0, |port| port.borrow().reads))),
        ])
    }
}
