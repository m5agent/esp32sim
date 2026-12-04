use esp_periph::i2c::I2cDevice;
use esp_soc::devices::{
    bmi270::Bmi270,
    bmm150::{Bmm150, Bmm150Trim},
    bmp280::Bmp280,
    mpu6886::Mpu6886,
};

pub(super) fn imu(mut fields: std::str::Split<'_, char>) -> Option<Mpu6886> {
    let mut sample = [0.0; 6];
    for (axis, limit) in sample
        .iter_mut()
        .zip([16.0, 16.0, 16.0, 2000.0, 2000.0, 2000.0])
    {
        *axis = bounded(&mut fields, -limit, limit)?;
    }
    let temperature = bounded(&mut fields, -40.0, 85.0)?;
    let accel = scale_bits(fields.next()?, [2, 4, 8, 16])?;
    let gyro = scale_bits(fields.next()?, [250, 500, 1000, 2000])?;
    if fields.next().is_some() {
        return None;
    }
    let mut imu = Mpu6886::default();
    imu.set_sample(sample);
    imu.set_temperature_raw(((temperature - 25.0) * 326.8).round() as i16);
    imu.start(false);
    imu.write(0x1b);
    imu.write(gyro);
    imu.write(accel);
    Some(imu)
}

type Peripheral = (u8, Box<dyn I2cDevice>);

pub(super) fn imu_pro(mut fields: std::str::Split<'_, char>) -> Option<[Peripheral; 2]> {
    let mut axes = [[0.0; 3]; 3];
    for (values, limit) in axes.iter_mut().zip([16.0, 2000.0, 2000.0]) {
        for value in values {
            *value = bounded(&mut fields, -limit, limit)?;
        }
    }
    let temperature = bounded(&mut fields, -40.0, 85.0)?;
    let pressure = bounded(&mut fields, 30_000.0, 110_000.0)?;
    if fields.next().is_some() {
        return None;
    }
    // These factory trim values are in the range where both signed and unsigned
    // decoding agree. UIFlow2 v2.5.5 treats the trim bytes as unsigned.
    let trim = Bmm150Trim {
        x2: 3,
        y2: 3,
        xy2: 3,
        ..Default::default()
    };
    let mut mag = Bmm150::new(trim);
    mag.field = axes[2];
    let mut imu = Bmi270::new(Default::default(), 1_000_000_000).with_aux_bmm150(mag);
    imu.set_sample(axes[0], axes[1], None);
    imu.set_temperature(temperature);
    let mut pressure_sensor = Bmp280::new();
    assert!(pressure_sensor.set_temperature_c(temperature));
    assert!(pressure_sensor.set_pressure_pa(pressure));
    Some([(0x68, Box::new(imu)), (0x76, Box::new(pressure_sensor))])
}

fn scale_bits(value: &str, choices: [u16; 4]) -> Option<u8> {
    let value: u16 = value.parse().ok()?;
    choices
        .iter()
        .position(|choice| *choice == value)
        .map(|index| (index as u8) << 3)
}

fn bounded(fields: &mut std::str::Split<'_, char>, min: f64, max: f64) -> Option<f64> {
    fields
        .next()?
        .parse::<f64>()
        .ok()
        .filter(|value| (min..=max).contains(value))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn imu_parser_preserves_chip_identity_and_fixture_ranges() {
        let mut device = imu("-0.5,0,1,1,0,0,25,4,500".split(',')).unwrap();
        device.start(false);
        device.write(0x1b);
        device.start(true);
        assert_eq!([device.read(), device.read()], [8, 8]);
        device.start(false);
        device.write(0x75);
        device.start(true);
        assert_eq!(device.read(), 0x19);
        assert!(imu("0,0,1,0,0,0,25,3,500".split(',')).is_none());
    }

    #[test]
    fn pro_counts_only_the_two_externally_addressable_devices() {
        let [(imu, _), (pressure, _)] =
            imu_pro("0,0,1,0,0,0,20,0,-40,25,101325".split(',')).unwrap();
        assert_eq!((imu, pressure), (0x68, 0x76));
    }
}
