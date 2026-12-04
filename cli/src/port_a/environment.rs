use std::{cell::Cell, rc::Rc};

use esp_periph::i2c::I2cDevice;
use esp_soc::devices::{
    bmp280::Bmp280,
    enviii::{Qmp6988, Sample, Sht30},
    sht40::Sht40,
};

type Peripheral = (u8, Box<dyn I2cDevice>);

pub(super) fn parse(name: &str, mut fields: std::str::Split<'_, char>) -> Option<Vec<Peripheral>> {
    let maximum = match name {
        "env" => 60.0,
        "env-ii" | "env-iv" => 125.0,
        "env-iii" => 120.0,
        "mini-bps-v11" => 80.0,
        _ => 85.0,
    };
    let temperature = bounded(fields.next()?, -40.0, maximum)?;
    let humidity = if matches!(name, "bps" | "mini-bps-v11") {
        0.0
    } else {
        bounded(fields.next()?, 0.0, 100.0)?
    };
    let pressure = bounded(fields.next()?, 30_000.0, 110_000.0)?;
    if fields.next().is_some() {
        return None;
    }
    let mut peers: Vec<Peripheral> = Vec::with_capacity(2);
    match name {
        "env" => peers.push((0x5c, Box::new(Dht12::new(temperature, humidity)))),
        "env-ii" | "env-iii" => {
            let sample = Rc::new(Cell::new(Sample {
                temperature_c: temperature as f32,
                humidity_pct: humidity as f32,
            }));
            peers.push((0x44, Box::new(Sht30::new(sample))));
        }
        "env-iv" => {
            let clock = Rc::new(Cell::new(0));
            let sample = Rc::new(Cell::new([temperature as f32, humidity as f32]));
            let sensor = Sht40::new(sample, clock.clone(), 1_000_000, Default::default());
            peers.push((0x44, Box::new(TimedSht40 { clock, sensor })));
        }
        "bps" | "mini-bps-v11" => {}
        _ => return None,
    }
    if matches!(name, "env-iii" | "mini-bps-v11") {
        let mut model = Qmp6988::default();
        model.set_sample(temperature, pressure);
        peers.push((0x70, Box::new(model)));
    } else {
        let mut model = Bmp280::new();
        if !model.set_temperature_c(temperature.min(85.0)) || !model.set_pressure_pa(pressure) {
            return None;
        }
        peers.push((0x76, Box::new(model)));
    }
    Some(peers)
}

fn bounded(value: &str, min: f64, max: f64) -> Option<f64> {
    value
        .parse::<f64>()
        .ok()
        .filter(|value| (min..=max).contains(value))
}

struct TimedSht40 {
    sensor: Sht40,
    clock: Rc<Cell<u64>>,
}

impl I2cDevice for TimedSht40 {
    fn synchronize_time(&mut self, nanos: u64) {
        self.clock.set(nanos);
    }
    fn start(&mut self, read: bool) -> bool {
        self.sensor.start(read)
    }
    fn write(&mut self, byte: u8) -> bool {
        self.sensor.write(byte)
    }
    fn read(&mut self) -> u8 {
        self.sensor.read()
    }
}

struct Dht12 {
    frame: [u8; 5],
    select: bool,
    offset: u8,
}

impl Dht12 {
    fn new(temperature: f64, humidity: f64) -> Self {
        let t = (temperature.abs() * 10.0).round() as u16;
        let h = (humidity * 10.0).round() as u16;
        let mut frame = [
            (h / 10) as u8,
            (h % 10) as u8,
            (t / 10) as u8,
            (t % 10) as u8,
            0,
        ];
        if temperature < 0.0 {
            frame[3] |= 0x80;
        }
        frame[4] = frame[..4].iter().copied().fold(0, u8::wrapping_add);
        Self {
            frame,
            select: false,
            offset: 0,
        }
    }
}

impl I2cDevice for Dht12 {
    fn start(&mut self, read: bool) -> bool {
        self.select = !read;
        true
    }
    fn write(&mut self, byte: u8) -> bool {
        if !self.select || byte >= 5 {
            return false;
        }
        self.offset = byte;
        self.select = false;
        true
    }
    fn read(&mut self) -> u8 {
        let data = self
            .frame
            .get(usize::from(self.offset))
            .copied()
            .unwrap_or(0xff);
        self.offset = self.offset.saturating_add(1);
        data
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layouts_and_signed_dht12_are_preserved() {
        let samples = [
            ("env", "25,60,100000", vec![0x5c, 0x76]),
            ("env-ii", "25,60,100000", vec![0x44, 0x76]),
            ("env-iii", "25,60,100000", vec![0x44, 0x70]),
            ("env-iv", "25,60,100000", vec![0x44, 0x76]),
            ("bps", "25,100000", vec![0x76]),
            ("mini-bps-v11", "25,100000", vec![0x70]),
        ];
        for (name, fixture, addresses) in samples {
            assert_eq!(
                parse(name, fixture.split(','))
                    .unwrap()
                    .into_iter()
                    .map(|peer| peer.0)
                    .collect::<Vec<_>>(),
                addresses
            );
        }
        assert_eq!(Dht12::new(-5.3, 63.2).frame, [63, 2, 5, 0x83, 201]);
    }
}
