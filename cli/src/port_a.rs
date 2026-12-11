//! Native I2C Unit peers and Port A channel routing.
mod drive_ac;
mod late_units;
mod legacy;
mod id;
mod roller;
mod controls;
mod pbhub;
mod ads1115;
mod qrcode;
mod analog;
mod scales;
mod motion;
mod thermal;
mod tvoc;
mod rfid;
mod io_registers;
mod ranging;
mod scd;
mod tmos;
mod analog_stream;
mod small_i2c;
mod cardkb;
mod env_pro;
mod environment;
mod heart;
mod misc;

use esp_periph::i2c::{AddressSegment, I2cDevice};
use esp_soc::devices::bmi270::Bmi270;
use std::{cell::{Cell, RefCell}, collections::HashMap, rc::Rc};

type WiredUnit = ((u8, u8), Unit);

pub fn parse_bus(specs: &[String], max_pin: u8) -> Result<Vec<WiredUnit>, &'static str> {
    let mut occupied: HashMap<_, u8> = HashMap::new();
    let mut muxes: HashMap<_, Rc<Cell<u8>>> = HashMap::new();
    let mut units = Vec::with_capacity(specs.len());
    let mut channels = Vec::with_capacity(specs.len());
    for spec in specs {
        let mut fields = spec.splitn(3, ',');
        let mut pin = || fields.next()?.parse::<u8>().ok().filter(|pin| *pin <= max_pin);
        let sda = pin().ok_or("invalid --i2c-unit SDA pin")?;
        let scl = pin().ok_or("invalid --i2c-unit SCL pin")?;
        if sda == scl {
            return Err("--i2c-unit SDA and SCL must differ");
        }
        let fixture = fields.next().ok_or("missing --i2c-unit fixture")?;
        let (channel, fixture) = if let Some(child) = fixture.strip_prefix("channel=") {
            let (channel, fixture) = child.split_once(',').ok_or("missing PaHub child fixture")?;
            let channel: u8 = channel.parse().ok().filter(|channel| *channel < 6)
                .ok_or("PaHub channel must be 0 through 5")?;
            (Some(channel), fixture)
        } else {
            (None, fixture)
        };
        let pins = (sda, scl);
        let peers = if let Some((kind @ ("ameter" | "vmeter"), fields)) = fixture.split_once(',') {
            Unit::parse_meter(kind, fields).ok_or("invalid ADS1115 meter fixture")?
        } else if let Some((kind @ ("env" | "env-ii" | "env-iii" | "env-iv" | "bps" | "mini-bps-v11"), fields)) = fixture.split_once(',') {
            environment::parse(kind, fields.split(',')).ok_or("invalid environment sensor fixture")?
                .into_iter().map(|(address, model)| Unit::from_peripheral(address, model)).collect()
        } else if let Some(fields) = fixture.strip_prefix("mini-imu-pro,") {
            motion::imu_pro(fields.split(',')).ok_or("invalid Mini IMU Pro fixture")?
                .into_iter().map(|(address, model)| Unit::from_peripheral(address, model)).collect()
        } else if let Some((kind @ ("dof6" | "dof9" | "dof10"), fields)) = fixture.split_once(',') {
            Unit::parse_dof(kind, fields).ok_or("invalid DoF fixture")?
        } else {
            vec![Unit::parse(fixture).ok_or("invalid --i2c-unit fixture")?]
        };
        for unit in peers {
            // Root peers and the PaHub controller share the upstream bus, so a
            // channel child cannot reuse an upstream address: the TCA9548A does
            // not isolate the hub from the downstream bus while a channel is
            // open, and both devices would answer. The DIP switch 0x70..0x77
            // exists to move the hub away from such a device.
            let mask = channel.map_or(0xff, |channel| 1 << channel);
            let entry = occupied.entry((pins, unit.address)).or_default();
            if *entry & mask != 0 {
                if channel.is_some() && *entry != 0 {
                    return Err("PaHub child address conflicts with the hub upstream address; change the hub DIP address");
                }
                return Err("duplicate --i2c-unit address on the same bus");
            }
            *entry |= mask;
            if let MuxLink::Hub { control } = &unit.mux {
                if channel.is_some() || muxes.insert(pins, control.clone()).is_some() {
                    return Err("only one root PaHub can be attached per bus");
                }
            }
            units.push((pins, unit));
            channels.push(channel);
        }
    }
    for ((pins, unit), channel) in units.iter_mut().zip(channels) {
        if let Some(channel) = channel {
            let control = muxes.get(pins).ok_or("PaHub children require a root PaHub")?;
            unit.mux = MuxLink::Child { control: control.clone(), channel };
        }
    }
    Ok(units)
}

enum MuxLink {
    None,
    Hub { control: Rc<Cell<u8>> },
    Child { control: Rc<Cell<u8>>, channel: u8 },
}

struct Ina226 {
    voltage: f64,
    current: f64,
    shunt: f64,
    config: u16,
    calibration: u16,
    mask: u16,
    alert: u16,
    offset: u8,
    high: u8,
}

impl Ina226 {
    fn read(&mut self, register: u8) -> u8 {
        let lsb = 0.00512 / (f64::from(self.calibration) * self.shunt);
        let signed = |value: f64| value.round() as i16 as u16;
        let word = match register {
            0 => self.config,
            1 => signed(self.current * self.shunt / 2.5e-6),
            2 => (self.voltage / 0.00125).round().clamp(0.0, 32767.0) as u16,
            3 => signed(self.voltage * self.current / (25.0 * lsb)),
            4 => signed(self.current / lsb),
            5 => self.calibration,
            6 => self.mask,
            7 => self.alert,
            0xfe => 0x5449,
            0xff => 0x2260,
            _ => 0,
        };
        let val = word.to_be_bytes().get(usize::from(self.offset)).copied().unwrap_or(0);
        self.offset = self.offset.saturating_add(1);
        val
    }

    fn write(&mut self, register: u8, byte: u8) -> bool {
        if !matches!(register, 0 | 5..=7) {
            return false;
        }
        match self.offset {
            0 => self.high = byte,
            1 => {
                let word = u16::from_be_bytes([self.high, byte]);
                match register {
                    0 if word & 0x8000 != 0 => {
                        self.config = 0x4127;
                        self.calibration = 0;
                        self.mask = 0;
                        self.alert = 0;
                    }
                    0 => self.config = word,
                    5 => self.calibration = word,
                    6 => self.mask = word,
                    7 => self.alert = word,
                    _ => return false,
                }
            }
            _ => return false,
        }
        self.offset += 1;
        true
    }
}

struct Keyboard {
    next_key: Option<u8>,
    first_poll: bool,
    register_selected: bool,
}

pub struct Unit {
    address: u8,
    mux: MuxLink,
    bmi: Option<Rc<RefCell<Bmi270>>>,
    spl06: Option<f64>,
    ina226: Option<Ina226>,
    servos8: bool,
    drive_ac: Option<drive_ac::Kind>,
    control: Option<controls::Control>,
    angle8: bool,
    keyboard: Option<Keyboard>,
    byte_unit: bool,
    thermal_median: Option<f64>,
    thermal_offset: u16,
    ncir: Option<legacy::Ncir>,
    id: Option<id::Id>,
    dummy_bytes: u8,
    dummy_remaining: u8,
    registers: [u8; 256],
    pointer: u8,
    selecting: bool,
}

impl Unit {
    fn from_peripheral(address: u8, model: Box<dyn I2cDevice>) -> Self {
        Self {
            address, mux: MuxLink::None, bmi: None, spl06: None, ina226: None,
            servos8: false, drive_ac: None, control: Some(controls::Control::Peripheral(model)),
            angle8: false, keyboard: None, byte_unit: false, thermal_median: None,
            thermal_offset: 0, ncir: None, id: None, dummy_bytes: 0,
            dummy_remaining: 0, registers: [0; 256], pointer: 0, selecting: false,
        }
    }

    fn parse_meter(kind: &str, value: &str) -> Option<Vec<Self>> {
        let value: f64 = value.parse().ok()?;
        let (address, eeprom, input_mv, config, limit) = if kind == "ameter" {
            (0x48, 0x51, -value * 50.0, 0x8b80, 4.0)
        } else {
            (0x49, 0x53, -value * 15.918958, 0x8580, 36.0)
        };
        if !(-limit..=limit).contains(&value) {
            return None;
        }
        let build = |address, model, registers| Self {
            address, mux: MuxLink::None, bmi: None, spl06: None, ina226: None,
            servos8: false, drive_ac: None, control: Some(model), angle8: false,
            keyboard: None, byte_unit: false, thermal_median: None,
            thermal_offset: 0, ncir: None, id: None, dummy_bytes: 0,
            dummy_remaining: 0, registers, pointer: 0, selecting: false,
        };
        let mut regs = [0; 256];
        regs[0xff] = address;
        Some(vec![
            build(address, controls::Control::Ads1115(ads1115::Ads1115::new(input_mv, config)), regs),
            build(eeprom, controls::Control::ReadOnly, ads1115::calibration_eeprom()),
        ])
    }

    pub fn parse(spec: &str) -> Option<Self> {
        let mut fields = spec.split(',');
        let kind = fields.next()?;
        if matches!(kind, "encoder" | "scroll" | "dds" | "acssr" | "kmeter-iso-v11") {
            let model = misc::Device::parse(kind, fields)?;
            return Some(Self::from_peripheral(model.address(0), Box::new(model)));
        }
        if matches!(kind, "cardkb" | "cardkb-original") {
            return Some(Self::from_peripheral(0x5f, Box::new(cardkb::CardKb::parse(fields)?)));
        }
        if kind == "thermal" {
            return Some(Self::from_peripheral(0x33, Box::new(thermal::Thermal::parse(fields)?)));
        }
        if kind == "env-pro" {
            return Some(Self::from_peripheral(0x77, Box::new(env_pro::EnvPro::parse(fields)?)));
        }
        if matches!(kind, "adc" | "adc-v11" | "ultrasonic-i2c" | "dac2" | "gesture") {
            let (address, model) = small_i2c::SmallDevice::parse(kind, fields)?;
            return Some(Self::from_peripheral(address, Box::new(model)));
        }
        if kind == "tvoc" {
            return Some(Self::from_peripheral(0x58, Box::new(tvoc::Tvoc::parse(fields)?)));
        }
        if kind == "rfid" {
            return Some(Self::from_peripheral(0x28, Box::new(rfid::parse(fields)?)));
        }
        if matches!(kind, "glass" | "glass2" | "lcd" | "mini-oled" | "oled") {
            let (address, model) = esp32s3::board::external_display(kind, fields)?;
            return Some(Self::from_peripheral(address, model));
        }
        if matches!(kind, "color" | "extio" | "extio2" | "servo8-hat" | "dcssr") {
            let (address, model) = io_registers::IoRegisters::parse(kind, fields)?;
            return Some(Self::from_peripheral(address, Box::new(model)));
        }
        if matches!(kind, "dac" | "dlight") {
            let (address, model) = analog_stream::AnalogStream::parse(kind, fields)?;
            return Some(Self::from_peripheral(address, Box::new(model)));
        }
        if matches!(kind, "tof" | "mini-tof-90" | "tof4m") {
            return Some(Self::from_peripheral(0x29, Box::new(ranging::Ranging::parse(kind, fields)?)));
        }
        if matches!(kind, "co2" | "co2l") {
            return Some(Self::from_peripheral(0x62, Box::new(scd::Scd::parse(kind, fields)?)));
        }
        if kind == "tmos-pir" {
            return Some(Self::from_peripheral(0x5a, Box::new(tmos::Tmos::parse(fields)?)));
        }
        if kind == "nfc" {
            let present = match fields.next() {
                None => false,
                Some("true") => true,
                Some("false") => false,
                Some(_) => return None,
            };
            if fields.next().is_some() {
                return None;
            }
            return Some(Self::from_peripheral(0x50, esp32s3::board::external_nfc(present)));
        }
        if kind == "rfid2" {
            return Some(Self::from_peripheral(0x28, Box::new(rfid::parse_v2(fields)?)));
        }
        if kind == "heart" {
            return Some(Self::from_peripheral(0x57, Box::new(heart::Heart::parse(fields)?)));
        }
        if kind == "mini-imu" {
            return Some(Self::from_peripheral(0x68, Box::new(motion::imu(fields)?)));
        }
        if matches!(kind, "8angle" | "cardkb2") {
            return Self::parse_input_unit(kind, fields);
        }
        if matches!(kind, "roller485" | "roller485-lite" | "rollercan" | "rollercan-lite" | "step16" | "timerpwr" | "pbhub" | "pbhub-v11" | "8encoder" | "extencoder" | "8servos" | "rtc" | "qrcode" | "hbridge" | "hbridge-v11" | "mq" | "ain4-20ma" | "accel" | "weight-i2c" | "scales" | "mini-scales") {
            let (model, address, registers) = controls::Control::parse(kind, fields)?;
            return Some(Self {
                address, mux: MuxLink::None, bmi: None, spl06: None,
                ina226: None, servos8: false, drive_ac: None, control: Some(model),
                angle8: false, keyboard: None, byte_unit: false, thermal_median: None,
                thermal_offset: 0, ncir: None, id: None, dummy_bytes: 0,
                dummy_remaining: 0, registers, pointer: 0, selecting: false,
            });
        }
        if matches!(kind, "bldc-driver" | "ac-measure" | "encoder-motor-driver" | "encoder4-motor-driver" | "digi-clock" | "kmeter") {
            let (model, address, registers) = drive_ac::Kind::parse(kind, fields)?;
            return Some(Self { address, mux: MuxLink::None, bmi: None, spl06: None, ina226: None,
                               servos8: false, drive_ac: Some(model), control: None, angle8: false, keyboard: None, byte_unit: false,
                               thermal_median: None, thermal_offset: 0, ncir: None, id: None, dummy_bytes: 0,
                               dummy_remaining: 0, registers, pointer: 0, selecting: false });
        }
        if matches!(kind, "ina226-1a" | "ina226-10a") {
            let voltage = fields.next()?.parse::<f64>().ok().filter(|n| n.is_finite())?;
            let current = fields.next()?.parse::<f64>().ok().filter(|n| n.is_finite())?;
            if fields.next().is_some() {
                return None;
            }
            let (shunt, calibration) = if kind == "ina226-1a" { (0.08, 0x0800) } else { (0.005, 0x0c80) };
            let ina226 = Ina226 { voltage, current, shunt, config: 0x4127, calibration, mask: 0, alert: 0, offset: 0, high: 0 };
            return Some(Self { address: 0x41, mux: MuxLink::None, bmi: None, spl06: None, ina226: Some(ina226),
                       servos8: false, drive_ac: None, control: None, angle8: false, keyboard: None, byte_unit: false, thermal_median: None, thermal_offset: 0, ncir: None, id: None,
                       dummy_bytes: 0, dummy_remaining: 0, registers: [0; 256], pointer: 0, selecting: false });
        }
        if kind == "8servos2-i2c" {
            return Self::parse_servos8(fields);
        }
        if kind == "pahub" {
            let address = fields.next()?.parse::<u8>().ok().filter(|addr| (0x70..=0x77).contains(addr))?;
            let mask = fields.next()?.parse::<u8>().ok()?;
            if fields.next().is_some() {
                return None;
            }
            return Some(Self { address, mux: MuxLink::Hub { control: Rc::new(Cell::new(mask & 0x3f)) },
                               bmi: None, spl06: None, ina226: None, servos8: false, drive_ac: None, control: None, angle8: false, keyboard: None, byte_unit: false, thermal_median: None, thermal_offset: 0, ncir: None, id: None,
                               dummy_bytes: 0, dummy_remaining: 0, registers: [0; 256], pointer: 0, selecting: false });
        }
        if kind == "bmm350" {
            return Self::parse_bmm350(fields);
        }
        if kind == "thermal2" {
            return Self::parse_thermal2(fields);
        }
        if matches!(kind, "bytebutton" | "byteswitch") {
            return Self::parse_byte_unit(kind, fields);
        }
        if kind == "unit-id" && fields.next().is_none() {
            return Some(Self {
                address: 0x35, mux: MuxLink::None, bmi: None, spl06: None, ina226: None,
                servos8: false, drive_ac: None, control: None, angle8: false, keyboard: None,
                byte_unit: false, thermal_median: None, thermal_offset: 0, ncir: None,
                id: Some(id::Id::default()), dummy_bytes: 0, dummy_remaining: 0,
                registers: [0; 256], pointer: 0, selecting: false,
            });
        }
        if matches!(kind, "joystick" | "joystick-v11" | "ncir") {
            let mut registers = [0; 256];
            let (address, ncir) = match kind {
                "ncir" => (0x5a, Some(legacy::Ncir::parse(&mut fields)?)),
                _ => {
                    for cell in &mut registers[0x52..=0x54] {
                        *cell = fields.next()?.parse().ok()?;
                    }
                    if registers[0x54] > 1 {
                        return None;
                    }
                    (0x52, None)
                }
            };
            if fields.next().is_some() {
                return None;
            }
            return Some(Self {
                address, mux: MuxLink::None, bmi: None, spl06: None, ina226: None,
                servos8: false, drive_ac: None, control: None, angle8: false, keyboard: None,
                byte_unit: false, thermal_median: None, thermal_offset: 0, ncir, id: None,
                dummy_bytes: 0, dummy_remaining: 0, registers, pointer: 0, selecting: false,
            });
        }
        let first = fields.next()?.parse::<i16>().ok()?.to_le_bytes();
        let second = fields.next()?.parse::<i16>().ok()?.to_le_bytes();
        let released = u8::from(!fields.next()?.parse::<bool>().ok()?);
        if fields.next().is_some() {
            return None;
        }
        let mut registers = [0; 256];
        registers[0..2].copy_from_slice(&first);
        registers[0xfe] = 1;
        let address = match kind {
            "joystick2" => {
                let x = i16::from_le_bytes(first);
                let y = i16::from_le_bytes(second);
                if !(-4096..=4096).contains(&x) || !(-4096..=4096).contains(&y) {
                    return None;
                }
                registers[0..2].copy_from_slice(&Self::joystick2_raw(x).to_le_bytes());
                registers[2..4].copy_from_slice(&Self::joystick2_raw(y).to_le_bytes());
                registers[0x40..0x48].copy_from_slice(&Self::joystick2_default_mapping());
                registers[0x48..0x50].copy_from_slice(&Self::joystick2_default_mapping());
                registers[0x50..0x52].copy_from_slice(&x.to_le_bytes());
                registers[0x52..0x54].copy_from_slice(&y.to_le_bytes());
                registers[0x20] = released;
                0x63
            }
            "ncir2" => {
                registers[0x10..0x12].fill(0xff);
                registers[0x70] = released;
                registers[0x90..0x92].copy_from_slice(&second);
                0x5a
            }
            "4relay" if first == [0; 2] && second == [0; 2] && released == 1 => 0x26,
            _ => return None,
        };
        registers[0xff] = address;
        Some(Self { address, mux: MuxLink::None, bmi: None, spl06: None, ina226: None, servos8: false, drive_ac: None, control: None, angle8: false, keyboard: None, byte_unit: false, thermal_median: None, thermal_offset: 0, ncir: None, id: None, dummy_bytes: 0, dummy_remaining: 0, registers, pointer: 0, selecting: false })
    }

    // Joystick2 reports unsigned raw ADC values at 0x00..0x03 and the mapped
    // -4096..4096 position at 0x50..0x53. The fixture input is the position;
    // derive raw from it so the driver's mapping path stays coherent.
    fn joystick2_raw(position: i16) -> u16 {
        (32768i32 + i32::from(position) * 8).clamp(0, 65535) as u16
    }

    fn joystick2_default_mapping() -> [u8; 8] {
        let mut mapping = [0u8; 8];
        for (index, value) in [0u16, 0x7fff, 0x8000, 0xffff].into_iter().enumerate() {
            mapping[index * 2..index * 2 + 2].copy_from_slice(&value.to_le_bytes());
        }
        mapping
    }

    fn update_joystick2(registers: &mut [u8; 256]) {
        let mapping = |base: usize| -> [u16; 4] {
            std::array::from_fn(|index| {
                let offset = base + index * 2;
                u16::from_le_bytes([registers[offset], registers[offset + 1]])
            })
        };
        let mut positions = [0i16; 2];
        for (axis, (raw_base, map_base)) in [(0usize, 0x40usize), (2, 0x48)].into_iter().enumerate() {
            let raw = u16::from_le_bytes([registers[raw_base], registers[raw_base + 1]]);
            positions[axis] = Self::joystick2_map(raw, mapping(map_base));
        }
        for (axis, position) in positions.into_iter().enumerate() {
            let base = 0x50 + axis * 2;
            registers[base..base + 2].copy_from_slice(&position.to_le_bytes());
        }
    }

    fn joystick2_map(raw: u16, mapping: [u16; 4]) -> i16 {
        let [negative_min, negative_max, positive_min, positive_max] = mapping;
        let raw = i32::from(raw);
        let (low, high) = (i32::from(negative_min), i32::from(negative_max));
        if raw <= low {
            return -4096;
        }
        if raw < high {
            let span = high - low;
            return if span <= 0 { -4096 } else {
                (-4096.0 * f64::from(high - raw) / f64::from(span)).round() as i16
            };
        }
        let (low, high) = (i32::from(positive_min), i32::from(positive_max));
        if raw <= low {
            return 0;
        }
        if raw < high {
            let span = high - low;
            return if span <= 0 { 0 } else {
                ((f64::from(raw - low) * 4096.0) / f64::from(span)).round() as i16
            };
        }
        4096
    }

    // U191/U192 share the UIFlow2 bytebutton.py register interface.
    fn parse_byte_unit(kind: &str, mut fields: std::str::Split<'_, char>) -> Option<Self> {
        let bitmap = fields.next()?.parse::<u8>().ok()?;
        let brightness = fields.next()?.parse::<u8>().ok()?;
        let mode = fields.next()?.parse::<u8>().ok().filter(|mode| *mode <= 1)?;
        let irq = u8::from(fields.next()?.parse::<bool>().ok()?);
        let rgb = fields.next()?;
        if fields.next().is_some() || (!rgb.is_empty() && (rgb.len() != 54 || !rgb.is_ascii())) {
            return None;
        }
        let address = if kind == "bytebutton" { 0x47 } else { 0x46 };
        let mut registers = [0; 256];
        registers[0] = bitmap;
        for channel in 0..8 {
            registers[0x60 + channel] = (bitmap >> channel) & 1;
        }
        registers[0x10..=0x18].fill(brightness);
        registers[0x19] = mode;
        for channel in 0..9 {
            let base = 0x20 + channel / 4 * 0x10 + channel % 4 * 4;
            for component in 0..3 {
                let offset = (channel * 3 + component) * 2;
                if !rgb.is_empty() {
                    registers[base + 2 - component] = u8::from_str_radix(&rgb[offset..offset + 2], 16).ok()?;
                }
            }
        }
        registers[0xf1] = irq;
        registers[0xfe] = 1;
        registers[0xff] = address;
        Some(Self { address, mux: MuxLink::None, bmi: None, spl06: None, ina226: None, servos8: false, drive_ac: None, control: None, angle8: false, keyboard: None, byte_unit: true, thermal_median: None, thermal_offset: 0, ncir: None, id: None, dummy_bytes: 0, dummy_remaining: 0, registers, pointer: 0, selecting: false })
    }

    fn parse_input_unit(kind: &str, mut fields: std::str::Split<'_, char>) -> Option<Self> {
        let mut registers = [0; 256];
        let (address, angle8, keyboard) = if kind == "8angle" {
            for channel in 0..8 {
                let value = fields.next()?.parse::<u16>().ok().filter(|value| *value <= 4095)?;
                registers[channel * 2..channel * 2 + 2].copy_from_slice(&value.to_le_bytes());
            }
            for register in &mut registers[0x10..0x18] {
                *register = fields.next()?.parse().ok()?;
            }
            registers[0x20] = u8::from(fields.next()?.parse::<bool>().ok()?);
            (0x43, true, None)
        } else {
            let key = fields.next()?.parse().ok()?;
            registers[0xf1] = 1;
            (0x5f, false, Some(Keyboard { next_key: Some(key), first_poll: true, register_selected: false }))
        };
        if fields.next().is_some() {
            return None;
        }
        registers[0xfe] = 1;
        registers[0xff] = address;
        Some(Self { address, mux: MuxLink::None, bmi: None, spl06: None, ina226: None,
                    servos8: false, drive_ac: None, control: None, angle8, keyboard, byte_unit: false, thermal_median: None,
                    thermal_offset: 0, ncir: None, id: None, dummy_bytes: 0, dummy_remaining: 0, registers,
                    pointer: 0, selecting: false })
    }

    fn parse_servos8(mut fields: std::str::Split<'_, char>) -> Option<Self> {
        let rotary = fields.next()?.parse::<u8>().ok().filter(|value| *value <= 15)?;
        let mut registers = [0; 256];
        registers[0xd0] = 50;
        registers[0xd2] = 50;
        for channel in 0..12u8 { registers[0xe0 + usize::from(channel)] = 0x10 + channel; }
        for (base, len) in [(0x00, 8), (0x50, 8), (0x40, 16), (0x80, 64), (0x70, 8), (0xd0, 4), (0xe0, 12), (0x20, 8)] {
            let hex = fields.next()?;
            if !hex.is_empty() {
                if hex.len() != len * 2 || !hex.is_ascii() { return None; }
                for index in 0..len {
                    registers[base + index] = u8::from_str_radix(&hex[index * 2..index * 2 + 2], 16).ok()?;
                }
            }
        }
        for base in [0xf0, 0xf2, 0xf4, 0xf6] {
            let value = fields.next()?.parse::<u16>().ok()?;
            registers[base..base + 2].copy_from_slice(&value.to_le_bytes());
        }
        registers[0xfe] = fields.next()?.parse::<u8>().ok()?;
        if fields.next().is_some() { return None; }
        let address = 0x25 + rotary;
        registers[0xff] = address;
        Some(Self { address, mux: MuxLink::None, bmi: None, spl06: None, ina226: None, servos8: true, drive_ac: None, control: None, angle8: false, keyboard: None,
                    byte_unit: false, thermal_median: None, thermal_offset: 0, ncir: None, id: None, dummy_bytes: 0,
                    dummy_remaining: 0, registers, pointer: 0, selecting: false })
    }

    fn parse_dof(kind: &str, spec: &str) -> Option<Vec<Self>> {
        let mut fields = spec.split(',');
        let mut number = || fields.next()?.parse::<f64>().ok().filter(|value| value.is_finite());
        let accel = [number()?, number()?, number()?];
        let gyro = [number()?, number()?, number()?];
        let temperature = number()?;
        let pressure = number()?;
        let address = fields.next().map(str::parse::<u8>).transpose().ok()?.unwrap_or(0x68);
        if !matches!(address, 0x68 | 0x69) {
            return None;
        }
        let magnetic = fields.collect::<Vec<_>>().join(",");

        let mut bmi = Bmi270::new(Default::default(), 1_000_000_000);
        bmi.set_sample(accel, gyro, None);
        bmi.set_temperature(temperature);
        let bmi = Rc::new(RefCell::new(bmi));
        let mut peers = Vec::with_capacity(4);
        peers.push(Self { address, mux: MuxLink::None, bmi: Some(bmi), spl06: None, ina226: None, servos8: false, drive_ac: None, control: None, angle8: false, keyboard: None,
                byte_unit: false, thermal_median: None, thermal_offset: 0, ncir: None, id: None, dummy_bytes: 0,
                dummy_remaining: 0, registers: [0; 256], pointer: 0, selecting: false });
        if kind != "dof6" {
            let fixture = if magnetic.is_empty() { "0,0,0,25" } else { &magnetic };
            peers.push(Self::parse_bmm350(fixture.split(','))?);
        } else if !magnetic.is_empty() {
            return None;
        }
        if kind == "dof10" {
            peers.push(Self::make_spl06(pressure, temperature));
        }
        Some(peers)
    }

    // The v2.5.5 driver expects SPL06 coefficient packing at 0x76. A constant
    // pressure coefficient and a unit temperature slope provide stable fixture samples.
    fn make_spl06(pressure: f64, temperature: f64) -> Self {
        let mut registers = [0; 256];
        registers[0x0d] = 0x10;
        registers[0x08] = 0xc0;
        let temp = (temperature * 2.0).round() as i32;
        registers[0x10] = (temp >> 4) as u8;
        registers[0x11] = (temp << 4) as u8;
        registers[0x12] = 1;
        let pressure = pressure.round() as i32;
        registers[0x13] = (pressure >> 12) as u8;
        registers[0x14] = (pressure >> 4) as u8;
        registers[0x15] = (pressure << 4) as u8;
        Self {
            address: 0x76, mux: MuxLink::None, bmi: None, spl06: Some(temperature - f64::from(temp) / 2.0), ina226: None, servos8: false, drive_ac: None, control: None, angle8: false, keyboard: None,
            byte_unit: false, thermal_median: None, thermal_offset: 0, ncir: None, id: None, dummy_bytes: 0,
            dummy_remaining: 0, registers, pointer: 0, selecting: false,
        }
    }

    // U231 BMM350 follows the Bosch I2C two-dummy-byte convention.
    fn parse_bmm350(mut fields: std::str::Split<'_, char>) -> Option<Self> {
        let mut number = || fields.next()?.parse::<f64>().ok().filter(|value| value.is_finite());
        let x = number()?;
        let y = number()?;
        let z = number()?;
        let temperature = number()?;
        if fields.next().is_some() {
            return None;
        }

        let mut registers = [0; 256];
        registers[0] = 0x33;
        registers[0x55] = 1; // OTP command done; calibration memory contains zero words.
        for (channel, value) in [x / 0.007069979, y / 0.007069979, z / 0.007174964,
                                  (temperature + 25.49) / 0.000981282].into_iter().enumerate() {
            let raw = value.round().clamp(-8_388_608.0, 8_388_607.0) as i32;
            let base = 0x31 + channel * 3;
            registers[base..base + 3].copy_from_slice(&raw.to_le_bytes()[..3]);
        }
        Some(Self { address: 0x14, mux: MuxLink::None, bmi: None, spl06: None, ina226: None, servos8: false, drive_ac: None, control: None, angle8: false, keyboard: None, byte_unit: false, thermal_median: None, thermal_offset: 0, ncir: None, id: None,
                    dummy_bytes: 2, dummy_remaining: 0, registers, pointer: 0, selecting: false })
    }

    // U149 Thermal2's MCU register window and packed samples (QEMU patch 0142).
    fn parse_thermal2(mut fields: std::str::Split<'_, char>) -> Option<Self> {
        fn temperature(fields: &mut std::str::Split<'_, char>) -> Option<f64> {
            fields.next()?.parse::<f64>().ok().filter(|value| value.is_finite())
        }
        let median = temperature(&mut fields)?;
        let average = temperature(&mut fields)?;
        let differential = temperature(&mut fields)?;
        let most_diff_x = fields.next()?.parse::<u8>().ok().filter(|x| *x <= 31)?;
        let most_diff_y = fields.next()?.parse::<u8>().ok().filter(|y| *y <= 23)?;
        let lowest = temperature(&mut fields)?;
        let lowest_x = fields.next()?.parse::<u8>().ok().filter(|x| *x <= 31)?;
        let lowest_y = fields.next()?.parse::<u8>().ok().filter(|y| *y <= 23)?;
        let highest = temperature(&mut fields)?;
        let highest_x = fields.next()?.parse::<u8>().ok().filter(|x| *x <= 31)?;
        let highest_y = fields.next()?.parse::<u8>().ok().filter(|y| *y <= 23)?;
        let button = u8::from(fields.next()?.parse::<bool>().ok()?);
        let alarm = fields.next()?.parse::<u8>().ok()?;
        let refresh = fields.next()?.parse::<u8>().ok().filter(|rate| *rate <= 7)?;
        if fields.next().is_some() {
            return None;
        }

        let address = 0x32;
        let mut registers = [0; 256];
        registers[0] = button;
        registers[1] = alarm;
        registers[4..10].copy_from_slice(&[0x40, 0x64, 1, 0, address, !address]);
        registers[0x0b] = refresh;
        // M5_Thermal2.h temperature_reg_t: 0x70 median, 0x72 average,
        // 0x74 most-different, 0x78 lowest and 0x7C highest; each temperature
        // is a 2-byte raw=(C+64)*128 followed by X and Y position bytes.
        for (index, value) in [(0x70, median + 64.0), (0x72, average + 64.0),
                               (0x74, differential + 64.0), (0x78, lowest + 64.0),
                               (0x7c, highest + 64.0)] {
            let raw = (value * 128.0).round() as u16;
            registers[index..index + 2].copy_from_slice(&raw.to_le_bytes());
        }
        registers[0x76] = most_diff_x;
        registers[0x77] = most_diff_y;
        registers[0x7a] = lowest_x;
        registers[0x7b] = lowest_y;
        registers[0x7e] = highest_x;
        registers[0x7f] = highest_y;
        Some(Self { address, mux: MuxLink::None, bmi: None, spl06: None, ina226: None, servos8: false, drive_ac: None, control: None, angle8: false, keyboard: None, byte_unit: false, thermal_median: Some(median), thermal_offset: 0, ncir: None, id: None, dummy_bytes: 0, dummy_remaining: 0,
                    registers, pointer: 0, selecting: false })
    }

    fn read_thermal2(&mut self, median: f64) -> u8 {
        let register = u16::from(self.pointer).saturating_add(self.thermal_offset);
        self.thermal_offset = self.thermal_offset.saturating_add(1);
        match register {
            0x00..=0x7f => self.registers[register as usize],
            0x80..=0x37f => {
                let offset = register - 0x80;
                let temperature = median + f64::from(offset / 2 % 32) * 0.25;
                let raw = ((temperature + 64.0) * 128.0).round() as u16;
                raw.to_le_bytes()[usize::from(offset % 2)]
            }
            _ => 0xff,
        }
    }

    fn write_byte_unit(&mut self, register: u8, byte: u8) {
        match register {
            0x10..=0x18 => self.registers[register as usize] = byte,
            0x19 | 0x20..=0x42 => self.registers[register as usize] = byte,
            0xf1 => self.registers[0xf1] = u8::from(byte != 0),
            0xff if (0x08..=0x77).contains(&byte) => {
                self.address = byte;
                self.registers[0xff] = byte;
            }
            _ => {}
        }
    }

    pub fn attach<'a, const N: usize>(
        self,
        pins: (u8, u8),
        controllers: impl IntoIterator<Item = &'a mut esp_periph::i2c::I2c<N>>,
    )
    where
        esp_periph::i2c::I2c<N>: Attach,
    {
        let address = self.address;
        let shared = Rc::new(RefCell::new(self));
        for controller in controllers {
            controller.attach_unit(address, Peer { pins, shared: shared.clone() });
        }
    }
}

pub trait Attach {
    fn attach_unit(&mut self, addr: u8, peer: Peer);
}

macro_rules! controller {
    ($slots:literal) => {
        impl Attach for esp_periph::i2c::I2c<$slots> {
            fn attach_unit(&mut self, addr: u8, peer: Peer) {
                if matches!(peer.shared.borrow().mux, MuxLink::Child { .. }) {
                    self.attach_parallel(addr, Box::new(peer));
                } else {
                    self.attach(addr, Box::new(peer));
                }
            }
        }
    };
}
controller!(8);
controller!(16);

pub struct Peer {
    pins: (u8, u8),
    shared: Rc<RefCell<Unit>>,
}

impl I2cDevice for Peer {
    fn address_segment(&self) -> AddressSegment {
        match self.shared.borrow().mux {
            MuxLink::Child { channel, .. } => AddressSegment::Channel(channel),
            MuxLink::Hub { .. } => AddressSegment::Mux,
            MuxLink::None => AddressSegment::Upstream,
        }
    }

    fn address(&self, _configured: u8) -> u8 { self.shared.borrow().address }

    fn synchronize_time(&mut self, nanos: u64) {
        match &mut self.shared.borrow_mut().control {
            Some(controls::Control::Rtc(rtc)) => rtc.advance_to(nanos),
            Some(controls::Control::Peripheral(model)) => model.synchronize_time(nanos),
            Some(controls::Control::Ads1115(adc)) => adc.synchronize_time(nanos),
            _ => {}
        }
    }

    fn pins(&self) -> Option<(u8, u8)> { Some(self.pins) }

    fn start(&mut self, read: bool) -> bool {
        let mut unit = self.shared.borrow_mut();
        if let MuxLink::Child { channel, control } = &unit.mux {
            if control.get() & (1 << channel) == 0 {
                return false;
            }
        }
        match &mut unit.control {
            Some(controls::Control::Rtc(rtc)) => return rtc.start(read),
            Some(controls::Control::Peripheral(model)) => return model.start(read),
            Some(controls::Control::QrCode(qr)) => {
                let result = qr.start(read);
                return result;
            }
            _ => {}
        }
        if read {
            if let Some(controls::Control::Ads1115(adc)) = &mut unit.control {
                adc.begin_read();
            }
        }
        if let Some(id) = &mut unit.id {
            id.start(read);
            return true;
        }
        if let Some(ina) = &mut unit.ina226 {
            ina.offset = 0;
        }
        if let Some(bmi) = &unit.bmi {
            return bmi.borrow_mut().start(read);
        }
        if let Some(offset) = unit.spl06 {
            const SCALE: [f64; 8] = [524288.0, 1572864.0, 3670016.0, 7864320.0, 253952.0, 516096.0, 1040384.0, 2088960.0];
            let raw = (offset * SCALE[usize::from(unit.registers[7] & 7)]).round() as i32;
            unit.registers[3..6].copy_from_slice(&raw.to_be_bytes()[1..]);
        }
        if read {
            if let Some(keyboard) = &mut unit.keyboard {
                let direct = !keyboard.register_selected;
                keyboard.register_selected = false;
                if direct {
                    // The stock legacy driver polls zero while draining startup input.
                    // Schedule the fixture key for the following poll.
                    let value = if keyboard.first_poll { 0 } else { keyboard.next_key.take().unwrap_or(0) };
                    keyboard.first_poll = false;
                    unit.pointer = 0;
                    unit.registers[0] = value;
                }
            }
        }
        unit.selecting = !read;
        unit.thermal_offset = 0;
        unit.dummy_remaining = unit.dummy_bytes;
        true
    }

    fn requested_address(&self, byte: u8) -> Option<u8> {
        let unit = self.shared.borrow();
        match &unit.control {
            Some(controls::Control::QrCode(qr)) => return qr.requested_address(byte),
            Some(controls::Control::Peripheral(model)) => return model.requested_address(byte),
            _ => {}
        }
        if let Some(model) = unit.drive_ac {
            return (!unit.selecting)
                .then(|| model.requested_address(&unit.registers, unit.pointer, byte))
                .flatten();
        }
        if unit.selecting || unit.pointer != 0xff {
            return None;
        }
        let writable = (unit.servos8 && (0x25..=0x34).contains(&byte))
            || unit.control.as_ref().is_some_and(|model| model.requested_address(byte))
            || ((unit.angle8 || unit.keyboard.is_some()) && (1..=0x77).contains(&byte));
        writable.then_some(byte)
    }

    fn write(&mut self, byte: u8) -> bool {
        let mut unit = self.shared.borrow_mut();
        let address = unit.address;
        match &mut unit.control {
            Some(controls::Control::Rtc(rtc)) => return rtc.write(byte),
            Some(controls::Control::Peripheral(model)) => {
                let result = model.write(byte);
                unit.address = model.address(address);
                return result;
            }
            Some(controls::Control::QrCode(qr)) => {
                let result = qr.write(byte);
                unit.address = qr.address(0x21);
                return result;
            }
            _ => {}
        }
        if let Some(id) = &mut unit.id {
            return id.write(byte);
        }
        if let Some(bmi) = &unit.bmi {
            return bmi.borrow_mut().write(byte);
        }
        if let MuxLink::Hub { control } = &unit.mux {
            control.set(byte & 0x3f);
            return true;
        }
        if unit.selecting {
            unit.pointer = byte;
            if let Some(model) = &mut unit.control {
                model.select(byte);
            }
            if let Some(keyboard) = &mut unit.keyboard {
                keyboard.register_selected = true;
            }
            unit.selecting = false;
            return true;
        }
        if unit.ncir.is_some() {
            return false;
        }
        let register = unit.pointer;
        if let Some(ina) = &mut unit.ina226 {
            return ina.write(register, byte);
        }
        if unit.angle8 || unit.keyboard.is_some() {
            match register {
                0x30..=0x53 if unit.angle8 => unit.registers[register as usize] = byte,
                0xf0 if unit.keyboard.is_some() => {}
                0xff if (1..=0x77).contains(&byte) => {
                    unit.address = byte;
                    unit.registers[0xff] = byte;
                }
                _ => return false,
            }
            unit.pointer = register.wrapping_add(1);
            return true;
        }
        if unit.control.is_some() {
            let Unit { control, registers, .. } = &mut *unit;
            if !control.as_mut().unwrap().write(registers, register, byte) {
                return false;
            }
            unit.address = unit.registers[0xff];
            unit.pointer = register.wrapping_add(1);
            return true;
        }
        if let Some(model) = unit.drive_ac {
            let ack = model.write(&mut unit.registers, register, byte);
            if ack {
                unit.address = unit.registers[0xff];
                unit.pointer = register.wrapping_add(1);
            }
            return ack;
        }
        if unit.servos8 {
            if register < 0xd4 {
                unit.registers[register as usize] = byte;
            } else if register == 0xff && (0x25..=0x34).contains(&byte) {
                unit.address = byte;
                unit.registers[0xff] = byte;
            }
            unit.pointer = register.wrapping_add(1);
            return true;
        }
        if unit.spl06.is_some() {
            match register {
                0x06 | 0x07 | 0x09 => unit.registers[register as usize] = byte,
                0x08 => unit.registers[0x08] = 0xf0 | (byte & 7),
                0x0c if byte == 0x89 => unit.registers[0x06..0x0a].copy_from_slice(&[0, 0, 0xc0, 0]),
                _ => {}
            }
            unit.pointer = register.wrapping_add(1);
            return true;
        }
        if unit.dummy_bytes != 0 {
            if matches!(register, 0x04..=0x06 | 0x50 | 0x7e) {
                unit.registers[register as usize] = byte;
            }
            unit.pointer = register.wrapping_add(1);
            return true;
        }
        if unit.thermal_median.is_some() {
            match register {
                0x00 | 0x6e => unit.registers[register as usize] &= !byte,
                0x0a..=0x0c | 0x10..=0x17 | 0x20..=0x27 | 0x30..=0x37 => {
                    unit.registers[register as usize] = byte;
                }
                _ => {}
            }
            unit.pointer = register.wrapping_add(1);
            return true;
        }
        if unit.byte_unit {
            unit.write_byte_unit(register, byte);
            unit.pointer = register.wrapping_add(1);
            return true;
        }
        let joystick2 = unit.address == 0x63;
        let writable = match unit.address {
            0x26 => matches!(register, 0x10 | 0x11),
            0x63 => matches!(register, 0x00..=0x03 | 0x30..=0x32 | 0x40..=0x4f)
                || register == 0xff && (0x08..=0x77).contains(&byte),
            0x5a => matches!(register, 0x10..=0x11 | 0x20..=0x23 | 0x30..=0x35 |
                0x40..=0x53 | 0x60..=0x62 | 0x80),
            _ => false,
        };
        if writable {
            unit.registers[register as usize] = byte;
            if register == 0xff {
                unit.address = byte;
            }
            if joystick2 && matches!(register, 0x00..=0x03 | 0x40..=0x4f) {
                Unit::update_joystick2(&mut unit.registers);
            }
            unit.pointer = register.wrapping_add(1);
        }
        writable
    }

    fn read(&mut self) -> u8 {
        let mut unit = self.shared.borrow_mut();
        match &mut unit.control {
            Some(controls::Control::Rtc(rtc)) => return rtc.read(),
            Some(controls::Control::Peripheral(model)) => return model.read(),
            Some(controls::Control::QrCode(qr)) => {
                let result = qr.read();
                return result;
            }
            _ => {}
        }
        if let Some(id) = &mut unit.id {
            return id.read();
        }
        let pointer = unit.pointer;
        if let Some(ncir) = &unit.ncir {
            let value = ncir.read(pointer, unit.thermal_offset);
            unit.thermal_offset = unit.thermal_offset.saturating_add(1);
            return value;
        }
        if let Some(ina) = &mut unit.ina226 {
            return ina.read(pointer);
        }
        if let Some(bmi) = &unit.bmi {
            return bmi.borrow_mut().read();
        }
        if let MuxLink::Hub { control } = &unit.mux {
            return control.get();
        }
        if unit.dummy_remaining != 0 {
            unit.dummy_remaining -= 1;
            return 0;
        }
        if let Some(median) = unit.thermal_median {
            return unit.read_thermal2(median);
        }
        let Unit { control, registers, .. } = &mut *unit;
        let value = match control {
            Some(model) => model.read(registers, pointer),
            None => registers[usize::from(pointer)],
        };
        unit.pointer = unit.pointer.wrapping_add(1);
        value
    }

    fn stop(&mut self) {
        if let Some(controls::Control::Peripheral(model)) = &mut self.shared.borrow_mut().control {
            model.stop();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::parse_bus;

    #[test]
    fn pahub_child_cannot_reuse_the_hub_upstream_address() {
        let bus = [
            "2,1,pahub,112,0".to_string(),
            "2,1,channel=3,env-iii,27.25,63.4,99700".to_string(),
        ];
        assert!(super::parse_bus(&bus, 48).is_err());
        let root = [
            "2,1,pahub,112,0".to_string(),
            "2,1,env-iii,27.25,63.4,99700".to_string(),
        ];
        assert!(super::parse_bus(&root, 48).is_err());
        // Equal child addresses are isolated across channels, not on one.
        let two_channels = [
            "2,1,pahub,112,0".to_string(),
            "2,1,channel=0,joystick2,128,128,false".to_string(),
            "2,1,channel=1,joystick2,64,64,false".to_string(),
        ];
        assert!(super::parse_bus(&two_channels, 48).is_ok());
        let same_channel = [
            "2,1,pahub,112,0".to_string(),
            "2,1,channel=2,joystick2,128,128,false".to_string(),
            "2,1,channel=2,joystick2,64,64,false".to_string(),
        ];
        assert!(super::parse_bus(&same_channel, 48).is_err());
    }

    #[test]
    fn thermal2_separates_differential_temperature_from_position() {
        let unit = super::Unit::parse("thermal2,31.5,30.25,1.5,7,11,20.0,3,17,42.5,29,2,false,0,4").unwrap();
        let raw = u16::from_le_bytes([unit.registers[0x74], unit.registers[0x75]]);
        assert_eq!(raw, ((1.5 + 64.0) * 128.0f64) as u16);
        assert_eq!((unit.registers[0x76], unit.registers[0x77]), (7, 11));
        assert_eq!(u16::from_le_bytes([unit.registers[0x78], unit.registers[0x79]]),
                   ((20.0 + 64.0) * 128.0f64) as u16);
        assert_eq!((unit.registers[0x7a], unit.registers[0x7b]), (3, 17));
        assert_eq!(u16::from_le_bytes([unit.registers[0x7c], unit.registers[0x7d]]),
                   ((42.5 + 64.0) * 128.0f64) as u16);
        assert_eq!((unit.registers[0x7e], unit.registers[0x7f]), (29, 2));
        assert_eq!(unit.registers[0x70..0x72], (((31.5 + 64.0) * 128.0f64).round() as u16).to_le_bytes());
        assert!(super::Unit::parse("thermal2,25,25,0,32,0,25,0,0,25,0,0,false,0,4").is_none());
        assert!(super::Unit::parse("thermal2,25,25,0,0,24,25,0,0,25,0,0,false,0,4").is_none());
        assert!(super::Unit::parse("thermal2,25,25,0,0,0,25,32,0,25,0,0,false,0,4").is_none());
    }

    #[test]
    fn joystick2_derives_raw_adc_and_maps_positions() {
        let unit = super::Unit::parse("joystick2,1234,2345,false").unwrap();
        assert_eq!(u16::from_le_bytes([unit.registers[0], unit.registers[1]]), 42_640);
        assert_eq!(u16::from_le_bytes([unit.registers[2], unit.registers[3]]), 51_528);
        assert_eq!(i16::from_le_bytes([unit.registers[0x50], unit.registers[0x51]]), 1234);
        assert_eq!(i16::from_le_bytes([unit.registers[0x52], unit.registers[0x53]]), 2345);
        assert_eq!(super::Unit::joystick2_map(42_640, [0, 0x7fff, 0x8000, 0xffff]), 1234);
        assert_eq!(super::Unit::joystick2_map(32_768, [0, 0x7fff, 0x8000, 0xffff]), 0);
        assert_eq!(super::Unit::joystick2_map(100, [0, 1000, 60_000, 65_535]), -3686);
        assert!(super::Unit::parse("joystick2,5000,0,false").is_none());
    }

    #[test]
    fn nfc_accepts_an_optional_tag_and_uses_the_stock_address() {
        assert_eq!(super::Unit::parse("nfc").unwrap().address, 0x50);
        assert_eq!(super::Unit::parse("nfc,true").unwrap().address, 0x50);
        assert_eq!(super::Unit::parse("nfc,false").unwrap().address, 0x50);
        assert!(super::Unit::parse("nfc,unexpected").is_none());
        assert!(super::Unit::parse("nfc,true,extra").is_none());
    }

    #[test]
    fn rtc_and_meter_eeprom_share_address_only_when_channels_are_selected() {
        use super::{I2cDevice, Peer, Rc, RefCell};
        let fixtures = [
            "2,1,pahub,112,0".to_owned(),
            "2,1,channel=0,rtc,1704067200,true".to_owned(),
            "2,1,channel=1,ameter,1.25".to_owned(),
        ];
        let peers = parse_bus(&fixtures, 48).unwrap();
        let mut rtc = None;
        let mut eeprom = None;
        let mut hub = None;
        for (pins, unit) in peers {
            let address = unit.address;
            let peer = Peer { pins, shared: Rc::new(RefCell::new(unit)) };
            match address {
                0x70 => hub = Some(peer),
                0x51 if rtc.is_none() => rtc = Some(peer),
                0x51 => eeprom = Some(peer),
                _ => {}
            }
        }
        let (mut hub, mut rtc, mut eeprom) = (hub.unwrap(), rtc.unwrap(), eeprom.unwrap());
        assert!(hub.start(false));
        assert!(hub.write(2));
        assert!(!rtc.start_address(0x51, 0x51, true));
        assert!(eeprom.start_address(0x51, 0x51, false));
        assert!(eeprom.write(248));
        assert!(eeprom.start_address(0x51, 0x51, true));
        assert_eq!([eeprom.read(), eeprom.read(), eeprom.read()], [5, 3, 0xe8]);
    }

    #[test]
    fn accepts_distinct_addresses_on_a_shared_bus() {
        let specs = ["2,1,joystick2,1234,2345,true".into(), "2,1,4relay,0,0,false".into()];
        let units = parse_bus(&specs, 48).expect("distinct addresses");
        assert_eq!(units[0].0, (2, 1));
        assert_eq!(units[0].1.address, 0x63);
        assert_eq!(units[1].1.address, 0x26);
    }

    #[test]
    fn accepts_equal_addresses_on_separate_pahub_channels() {
        let specs = [
            "2,1,pahub,112,0".into(),
            "2,1,channel=0,joystick2,100,200,false".into(),
            "2,1,channel=1,joystick2,300,400,false".into(),
        ];
        assert!(parse_bus(&specs, 48).is_ok());
        let reordered = [specs[1].clone(), specs[2].clone(), specs[0].clone()];
        assert!(parse_bus(&reordered, 48).is_ok());
        assert!(parse_bus(&specs[1..], 48).is_err());
        let mut conflict = specs.to_vec();
        conflict.push(specs[1].clone());
        assert!(parse_bus(&conflict, 48).is_err());
    }

    #[test]
    fn controller_reads_each_peer_on_the_shared_bus() {
        use esp_periph::{device::Device, i2c::{I2c, INT_NACK, INT_TRANS_COMPLETE}};

        let specs = ["2,1,joystick2,1234,2345,true".into(), "2,1,4relay,0,0,false".into()];
        let mut controllers = [I2c::new()];
        for (pins, unit) in parse_bus(&specs, 48).unwrap() {
            unit.attach(pins, &mut controllers);
        }
        let bus = &mut controllers[0];
        bus.set_pins(Some((2, 1)));
        for (address, expected) in [(0x63, 0x90), (0x26, 0x00)] {
            bus.write(0x24, u32::MAX);
            for byte in [address << 1, 0, (address << 1) | 1] {
                bus.write(0x1c, byte);
            }
            let commands = [
                6 << 11,                    // START
                (1 << 11) | (1 << 8) | 2,  // address and register
                6 << 11,                    // repeated START
                (1 << 11) | (1 << 8) | 1,  // read address
                (3 << 11) | (1 << 10) | 1, // read one byte with NACK
                2 << 11,                    // STOP
            ];
            for (slot, command) in commands.into_iter().enumerate() {
                bus.write(0x58 + 4 * slot as u32, command);
            }
            bus.write(0x04, 1 << 5);
            bus.tick(100_000);
            assert_eq!(bus.int_raw & (INT_NACK | INT_TRANS_COMPLETE), INT_TRANS_COMPLETE);
            assert_eq!(bus.read(0x1c), expected);
        }
    }

    #[test]
    fn controller_nacks_servos8_renumbering_to_an_occupied_address() {
        use esp_periph::{device::Device, i2c::{I2c, INT_NACK, INT_TRANS_COMPLETE}};

        let specs = [
            "2,1,8servos2-i2c,0,,,,,,,,,3300,5000,12000,10,1".into(),
            "2,1,4relay,0,0,false".into(),
        ];
        let mut controllers = [I2c::new()];
        for (pins, unit) in parse_bus(&specs, 48).unwrap() {
            unit.attach(pins, &mut controllers);
        }
        let bus = &mut controllers[0];
        bus.set_pins(Some((2, 1)));
        for (target, expected) in [(0x26, INT_NACK | INT_TRANS_COMPLETE), (0x27, INT_TRANS_COMPLETE)] {
            bus.write(0x24, u32::MAX);
            for byte in [0x25 << 1, 0xff, target] {
                bus.write(0x1c, byte);
            }
            bus.write(0x58, 6 << 11);
            bus.write(0x5c, (1 << 11) | (1 << 8) | 3);
            bus.write(0x60, 2 << 11);
            bus.write(0x04, 1 << 5);
            bus.tick(100_000);
            assert_eq!(bus.int_raw & (INT_NACK | INT_TRANS_COMPLETE), expected);
        }
    }

    #[test]
    fn controller_nacks_encoder_motor_renumbering_to_an_occupied_address() {
        use esp_periph::{device::Device, i2c::{I2c, INT_NACK, INT_TRANS_COMPLETE}};

        let specs = ["2,1,encoder-motor-driver".into(), "2,1,digi-clock".into()];
        let mut controllers = [I2c::new()];
        for (pins, unit) in parse_bus(&specs, 48).unwrap() {
            unit.attach(pins, &mut controllers);
        }
        let bus = &mut controllers[0];
        bus.set_pins(Some((2, 1)));
        for (target, expected) in [(0x30, INT_NACK | INT_TRANS_COMPLETE), (0x2e, INT_TRANS_COMPLETE)] {
            bus.write(0x24, u32::MAX);
            for byte in [0x2f << 1, 0xff, target] {
                bus.write(0x1c, byte);
            }
            bus.write(0x58, 6 << 11);
            bus.write(0x5c, (1 << 11) | (1 << 8) | 3);
            bus.write(0x60, 2 << 11);
            bus.write(0x04, 1 << 5);
            bus.tick(100_000);
            assert_eq!(bus.int_raw & (INT_NACK | INT_TRANS_COMPLETE), expected);
        }
    }

    #[test]
    fn controller_nacks_kmeter_renumbering_to_an_occupied_address() {
        use esp_periph::{device::Device, i2c::{I2c, INT_NACK, INT_TRANS_COMPLETE}};

        let specs = ["2,1,kmeter,25,25".into(), "2,1,digi-clock".into()];
        let mut controllers = [I2c::new()];
        for (pins, unit) in parse_bus(&specs, 48).unwrap() {
            unit.attach(pins, &mut controllers);
        }
        let bus = &mut controllers[0];
        bus.set_pins(Some((2, 1)));
        for (target, expected) in [(0x30u8, INT_NACK | INT_TRANS_COMPLETE), (0x67, INT_TRANS_COMPLETE)] {
            bus.write(0x24, u32::MAX);
            for byte in [0x66 << 1, 8, target, !target] {
                bus.write(0x1c, u32::from(byte));
            }
            bus.write(0x58, 6 << 11);
            bus.write(0x5c, (1 << 11) | (1 << 8) | 4);
            bus.write(0x60, 2 << 11);
            bus.write(0x04, 1 << 5);
            bus.tick(100_000);
            assert_eq!(bus.int_raw & (INT_NACK | INT_TRANS_COMPLETE), expected);
        }
    }

    #[test]
    fn rejects_duplicate_addresses_and_invalid_pins() {
        let fixture = String::from("2,1,4relay,0,0,false");
        assert!(parse_bus(&[fixture.clone(), fixture], 48).is_err());
        for spec in ["2,2,4relay,0,0,false", "49,1,4relay,0,0,false"] {
            assert!(parse_bus(&[spec.into()], 48).is_err());
        }
    }
}
