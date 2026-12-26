//! A Bosch BMI270 6-axis IMU on I2C (0x68 with SDO low, 0x69 with SDO high), as the Bosch
//! BMI270 Sensor API (bmi2.c / bmi270.c, `bmi270_init`) and Espressif's `bmi270_sensor`
//! component drive it. Register numbers and reset values from the datasheet
//! (BST-BMI270-DS000, section 5 "Register description"); the handshake from section 4.4
//! ("Initialization"):
//!
//! - `bmi2_sec_init` reads CHIP_ID (0x00, 0x24), soft-resets with CMD 0x7E = 0xB6 (all
//!   registers back to their reset values, the feature engine unloaded), and reads CHIP_ID again.
//! - `write_config_file` turns advanced power save off (PWR_CONF 0x7C bit 0), writes
//!   INIT_CTRL 0x59 = 0, then uploads the 8 KiB configuration file in bursts: INIT_ADDR_0/1
//!   (0x5B/0x5C) take the word offset of the chunk (bits 3:0 and 11:4), the chunk is written to
//!   INIT_DATA 0x5E (which does not advance the register pointer). INIT_CTRL = 1 starts the
//!   feature engine; after up to 20 ms INTERNAL_STATUS 0x21 bits 3:0 read 0x1 "init OK"
//!   (0x2 "init_err" when the file was incomplete). The driver checks exactly that value.
//! - The feature engine's configuration pages (FEAT_PAGE 0x2F selects a page of 16 bytes at
//!   0x30-0x3F) are kept as plain memory, which is all `bmi270_init` and the sensor-config calls
//!   need for register configuration. The optional any-motion output uses page 1.
//! - ACC_CONF 0x40 / ACC_RANGE 0x41 / GYR_CONF 0x42 / GYR_RANGE 0x43 and PWR_CTRL 0x7D
//!   (aux bit 0, gyr bit 1, acc bit 2, temp bit 3) are kept. Data registers 0x0C-0x11 (accel x,
//!   y, z) and 0x12-0x17 (gyro x, y, z) are little-endian two's complement in the configured
//!   range, zero for a disabled sensor; STATUS 0x03 has drdy_acc (bit 7), drdy_gyr (bit 6) for
//!   an enabled sensor and cmd_rdy (bit 4). SENSORTIME 0x18-0x1A counts 39.0625 us; TEMPERATURE
//!   0x22/0x23 is 1/512 K per LSB around 23 C (we report 25 C).
//!
//! The device is at rest, face up: accel (0, 0, +1 g), gyro 0. With the shared scripted motion
//! (`ImuMotion` mode 1) the handling script is played in the board's screen frame instead.
use std::collections::VecDeque;
use std::sync::atomic::Ordering::Relaxed;
use std::sync::Arc;
use esp_periph::i2c::I2cDevice;
use super::bmm150::Bmm150;
use super::imu_motion::{motion_script_screen, ImuMotion};

/// SDO high, as on the ESP-Mosaico.
pub const BMI270_ADDRESS: u8 = 0x69;
pub const BMI270_CHIP_ID: u8 = 0x24;
/// Size of the configuration file the Bosch API uploads (`bmi270_config_file`).
pub const BMI270_CONFIG_SIZE: usize = 8192;

const CHIP_ID: usize = 0x00;
const STATUS: usize = 0x03;
const DATA_AUX: usize = 0x04;
const DATA_ACC: usize = 0x0c;
const SENSORTIME: usize = 0x18;
const INT_STATUS_0: usize = 0x1c;
const INT_STATUS_1: usize = 0x1d;
const INTERNAL_STATUS: usize = 0x21;
const TEMPERATURE: usize = 0x22;
const FIFO_LENGTH: usize = 0x24;
const FIFO_DATA: u8 = 0x26;
const FIFO_DOWNS: usize = 0x45;
const FIFO_CONFIG_0: usize = 0x48;
const FIFO_CONFIG_1: usize = 0x49;
const FEAT_PAGE: u8 = 0x2f;
const FEATURES: u8 = 0x30;
const ACC_CONF: usize = 0x40;
const ACC_RANGE: usize = 0x41;
const GYR_CONF: usize = 0x42;
const GYR_RANGE: usize = 0x43;
const AUX_DEV_ID: usize = 0x4b;
const AUX_IF_CONF: usize = 0x4c;
const AUX_RD_ADDR: usize = 0x4d;
const AUX_WR_ADDR: usize = 0x4e;
const AUX_WR_DATA: usize = 0x4f;
const INT1_IO_CTRL: usize = 0x53;
const INT1_MAP_FEAT: usize = 0x56;
const INT_MAP_DATA: usize = 0x58;
const ANY_MOTION: u8 = 0x40;
const INIT_CTRL: u8 = 0x59;
const INIT_ADDR_0: usize = 0x5b;
const INIT_ADDR_1: usize = 0x5c;
const INIT_DATA: u8 = 0x5e;
const IF_CONF: usize = 0x6b;
const PWR_CONF: usize = 0x7c;
const PWR_CTRL: usize = 0x7d;
const CMD: u8 = 0x7e;

struct AuxBmm150 { mag: Bmm150 }

#[derive(Default)]
struct AnyMotion {
    reference: Option<[f64; 3]>,
    samples_above_threshold: u16,
    next_sample: u64,
}

// BST-BMI270-DS000 §4.7. Headerless XYZ only. Keep whole frames until the last
// byte is read: the host can restart a partial burst and get the same frame.
const FIFO_FRAMES: usize = 2048 / 6;
#[derive(Default)]
struct AccelFifo {
    frames: VecDeque<[u8; 6]>,
    offset: usize,
    cycle: u64,
    phase: u128,
    conversions: u64,
    reading: bool,
    overread: bool,
}

impl AccelFifo {
    fn read(&mut self) -> u8 {
        self.overread |= self.frames.is_empty();
        let byte = match self.frames.front().filter(|_| !self.overread) {
            Some(frame) => frame[self.offset],
            None => [0, 0x80][self.offset % 2], // headerless overread
        };
        self.offset += 1;
        if self.offset == 6 {
            if !self.overread { self.frames.pop_front(); }
            self.offset = 0;
        }
        byte
    }
}

pub struct Bmi270 {
    fifo: AccelFifo,
    regs: [u8; 256],
    /// Feature engine memory: 8 pages of 16 bytes behind 0x30-0x3F.
    pages: [[u8; 16]; 8],
    /// The configuration file as uploaded, by byte offset.
    config: Vec<u8>,
    config_bytes: usize,
    ptr: u8,
    first: bool,
    motion: Arc<ImuMotion>,
    aux: Option<Box<AuxBmm150>>,
    sampled_motion: Option<AnyMotion>,
    sample: Option<([f64; 3], [f64; 3])>,
    temperature_raw: i16,
    /// Rate of `motion.cycle` (ticks per second of guest time).
    clock_hz: u64,
    pub resets: u32,
    /// Any-motion timer is enabled only on boards wired to INT1.
    any_motion: bool,
    motion_at: Option<u64>,
    pulse_end: Option<u64>,
}

impl Bmi270 {
    pub fn new(motion: Arc<ImuMotion>, clock_hz: u64) -> Self {
        let mut d = Bmi270 { fifo: AccelFifo::default(), regs: [0; 256], pages: [[0; 16]; 8], config: vec![0; BMI270_CONFIG_SIZE], config_bytes: 0,
                             ptr: 0, first: true, motion, aux: None, sampled_motion: None, sample: None, temperature_raw: 2 * 512, clock_hz, resets: 0, any_motion: false, motion_at: None, pulse_end: None };
        d.reset();
        d
    }
    /// Attach a BMM150 strapped to AUX address 0x10 and expose the data-ready interrupt status.
    pub fn with_aux_bmm150(mut self, mag: Bmm150) -> Self {
        self.aux = Some(Box::new(AuxBmm150 { mag }));
        self.regs[AUX_DEV_ID] = 0x20;
        self
    }
    pub fn with_sampled_any_motion(mut self) -> Self {
        self.sampled_motion = Some(AnyMotion::default());
        self
    }
    /// Enable the Bosch standard-image any-motion feature (bmi270.c page 1, 0x0c).
    pub fn with_any_motion(mut self) -> Self { self.any_motion = true; self }
    fn any_motion_enabled(&self) -> bool {
        self.any_motion && self.initialized() && self.pages[1][15] & 0x80 != 0 && self.regs[PWR_CTRL] & 4 != 0
    }
    pub fn motion_deadline(&self) -> Option<u64> { self.motion_at.into_iter().chain(self.pulse_end).min() }
    pub fn advance_motion(&mut self, cycle: u64) {
        if self.pulse_end.is_some_and(|at| at <= cycle) {
            self.regs[0x1c] &= !0x40;
            self.pulse_end = None;
        }
        if self.motion_at.is_some_and(|at| at <= cycle) {
            self.motion_at = None;
            if self.any_motion_enabled() {
                self.regs[0x1c] |= 0x40;
                if self.regs[0x55] & 1 == 0 { self.pulse_end = Some(cycle.saturating_add(self.clock_hz / 400)); }
            }
        }
    }
    /// INT1_IO_CTRL uses output enable, polarity and open-drain selection.
    pub fn int1_drive(&self) -> Option<bool> {
        let config = self.regs[0x53];
        if config & 8 == 0 { return None; }
        let active = self.any_motion_enabled() && self.regs[0x1c] & self.regs[0x56] & 0x40 != 0;
        let high = active == (config & 2 != 0);
        (config & 4 == 0 || !high).then_some(high)
    }
    /// Override the next conversion in sensor axes (g, dps, and optionally uT).
    pub fn set_sample(&mut self, accel: [f64; 3], gyro: [f64; 3], mag: Option<[f64; 3]>) {
        if self.any_motion_enabled() {
            let config = self.pages[1];
            let duration = u16::from_le_bytes([config[12], config[13]]);
            let threshold = u16::from_le_bytes([config[14], config[15]]) & 0x07ff;
            let previous = self.sample.map_or([0.0, 0.0, 1.0], |sample| sample.0);
            if (0..3).any(|axis| duration & (0x2000 << axis) != 0
                && (accel[axis] - previous[axis]).abs() > f64::from(threshold) / 2048.0) {
                let delay = self.clock_hz / 50 * u64::from((duration & 0x1fff).max(1));
                self.motion_at = Some(self.motion.cycle.load(Relaxed).saturating_add(delay));
            }
        }
        self.advance_fifo();
        self.sample = Some((accel, gyro));
        if let Some(field) = mag { self.set_mag_field(field); }
    }
    /// Set the temperature reported by the IMU.
    pub fn set_temperature(&mut self, celsius: f64) {
        self.temperature_raw = ((celsius - 23.0) * 512.0).round().clamp(-32_767.0, 32_767.0) as i16;
    }

    /// Override the field at the magnetometer on the auxiliary bus.
    pub fn set_mag_field(&mut self, field: [f64; 3]) {
        if let Some(aux) = &mut self.aux { aux.mag.field = field; }
    }
    /// Reset values, datasheet section 5.2.
    fn reset(&mut self) {
        self.regs = [0; 256];
        self.regs[CHIP_ID] = BMI270_CHIP_ID;
        self.regs[STATUS] = 0x10;           // cmd_rdy
        self.regs[FIFO_DOWNS] = 0x88;
        self.regs[FIFO_CONFIG_0] = 0x02;
        self.regs[FIFO_CONFIG_1] = 0x10;
        self.flush_fifo();
        self.fifo.conversions = 0;
        self.regs[ACC_CONF] = 0xa8;         // acc_odr 100 Hz, acc_bwp normal, perf mode
        self.regs[ACC_RANGE] = 0x02;        // +-8 g
        self.regs[GYR_CONF] = 0xa9;         // gyr_odr 200 Hz
        if self.aux.is_some() { self.regs[AUX_DEV_ID] = 0x20; }
        self.regs[AUX_IF_CONF] = 0x83;
        self.regs[PWR_CONF] = 0x03;         // adv_power_save, fifo_self_wake_up
        self.pages = [[0; 16]; 8];
        self.motion_at = None;
        self.pulse_end = None;
        if let Some(motion) = &mut self.sampled_motion { *motion = AnyMotion::default(); }
        self.config_bytes = 0;
    }
    pub fn service_state(&self) -> crate::json::Json {
        use crate::json::Json;
        let (accel, gyro) = self.current_sample();
        let vec3 = |sample: [f64; 3]| Json::Arr(sample.into_iter().map(Json::Float).collect());
        Json::object([("initialized", Json::Bool(self.initialized())),
                      ("accel_g", vec3(accel)), ("gyro_dps", vec3(gyro)),
                      ("accel-x", Json::Float(accel[0])), ("accel-y", Json::Float(accel[1])),
                      ("accel-z", Json::Float(accel[2])), ("gyro-x", Json::Float(gyro[0])),
                      ("gyro-y", Json::Float(gyro[1])), ("gyro-z", Json::Float(gyro[2]))])
    }

    pub fn set_service_axis(&mut self, property: &str, value: &str) -> bool {
        let Some((kind, axis)) = property.split_once('-') else { return false; };
        let (mut accel, mut gyro) = self.current_sample();
        let applied = match kind {
            "accel" => super::imu_motion::set_axis(&mut accel, axis, value, 32.0),
            "gyro" => super::imu_motion::set_axis(&mut gyro, axis, value, 4000.0),
            "mag" => return self.aux.as_mut().is_some_and(|aux| {
                super::imu_motion::set_axis(&mut aux.mag.field, axis, value, 2000.0)
            }),
            _ => false,
        };
        if applied { self.set_sample(accel, gyro, None); }
        applied
    }

    pub fn magnetometer_state(&self) -> Option<crate::json::Json> {
        use crate::json::Json;
        let [x, y, z] = self.aux.as_ref()?.mag.measured_field();
        Some(Json::object([("mag-x", Json::Float(x)), ("mag-y", Json::Float(y)), ("mag-z", Json::Float(z))]))
    }

    pub fn initialized(&self) -> bool { self.regs[INTERNAL_STATUS] & 0x0f == 0x01 }
    fn seconds(&self) -> f64 { self.motion.cycle.load(Relaxed) as f64 / self.clock_hz as f64 }
    fn current_sample(&self) -> ([f64; 3], [f64; 3]) {
        self.sample_at(self.seconds())
    }
    fn sample_at(&self, seconds: f64) -> ([f64; 3], [f64; 3]) {
        self.sample.unwrap_or_else(|| {
            if self.motion.mode.load(Relaxed) != 0 { motion_script_screen(seconds) }
            else { ([0.0, 0.0, 1.0], [0.0; 3]) }
        })
    }

    /// Advance the BST-BMI270-DS000 §4.8.2 any-motion feature and read INT1.
    pub fn motion_int1(&mut self) -> Option<bool> {
        let active_high = self.regs[INT1_IO_CTRL] & 2 != 0;
        let now = self.motion.cycle.load(Relaxed);
        let [lo, hi, threshold_lo, threshold_hi] = self.pages[1][12..16].try_into().unwrap();
        let enabled = threshold_hi & 0x80 != 0 && hi & 0xe0 != 0 && self.regs[PWR_CTRL] & 4 != 0;
        let motion = self.sampled_motion.as_mut()?;
        if !enabled {
            *motion = AnyMotion::default();
            self.regs[INT_STATUS_0] &= !ANY_MOTION;
        } else if now >= motion.next_sample {
            motion.next_sample = now.saturating_add(self.clock_hz / 50);
            let accel = self.current_sample().0;
            let motion = self.sampled_motion.as_mut()?;
            let threshold = f64::from(u16::from_le_bytes([threshold_lo, threshold_hi]) & 0x7ff) / 2048.0;
            let duration = (u16::from_le_bytes([lo, hi]) & 0x1fff).max(1);
            let reference = *motion.reference.get_or_insert(accel);
            let exceeds = (0..3).any(|axis| hi & (0x20 << axis) != 0 && (accel[axis] - reference[axis]).abs() > threshold);
            if !exceeds {
                motion.samples_above_threshold = 0;
                self.regs[INT_STATUS_0] &= !ANY_MOTION;
            } else {
                motion.samples_above_threshold = motion.samples_above_threshold.saturating_add(1);
                if motion.samples_above_threshold >= duration {
                    self.regs[INT_STATUS_0] |= ANY_MOTION;
                    motion.reference = Some(accel);
                }
            }
        }
        if self.regs[INT1_IO_CTRL] & 8 != 0 {
            let detected = self.regs[INT_STATUS_0] & self.regs[INT1_MAP_FEAT] & ANY_MOTION != 0;
            Some(detected == active_high)
        } else {
            None
        }
    }

    fn flush_fifo(&mut self) {
        self.fifo.frames.clear();
        self.fifo.phase = 0;
        self.fifo.cycle = self.motion.cycle.load(Relaxed);
    }

    fn fifo_period(&self) -> Option<u128> {
        if self.regs[FIFO_CONFIG_1] & 0xf0 != 0x40 || self.regs[PWR_CTRL] & 4 == 0 { return None; }
        let downs = self.regs[FIFO_DOWNS];
        let odr = if downs & 0x80 != 0 { self.regs[ACC_CONF] & 15 } else { 12 }; // pre-filter: 1600 Hz
        if !(1..=12).contains(&odr) { return None; }
        Some(u128::from(self.clock_hz.max(1)) << (12 - odr + ((downs >> 4) & 7)))
    }

    // Account for guest time on reads and *before* changes of input/configuration.
    // Work is bounded by the FIFO depth, even across a long gap between reads.
    fn advance_fifo(&mut self) {
        let now = self.motion.cycle.load(Relaxed);
        let elapsed = now.saturating_sub(self.fifo.cycle);
        self.fifo.cycle = now;
        let Some(period) = self.fifo_period() else { return; };
        self.fifo.phase += u128::from(elapsed) * 1600;
        let due = self.fifo.phase / period;
        self.fifo.phase %= period;
        let stream = self.regs[FIFO_CONFIG_0] & 1 == 0;
        let stop = !stream || self.fifo.reading;
        let room = if stop { FIFO_FRAMES - self.fifo.frames.len() } else { FIFO_FRAMES };
        let count = due.min(room as u128);
        // A streaming reader owns the tail until STOP. Drop new frames
        // rather than splicing two conversions together during a slow read.
        if self.fifo.reading && stream && count < due { self.regs[2] |= 0x40; }
        let first = if stop { 0 } else { due - count };
        for index in first..first + count {
            let age = self.fifo.phase + (due - 1 - index) * period;
            let at = (u128::from(now) * 1600).saturating_sub(age);
            let mut accel = self.sample_at(at as f64 / (1600.0 * self.clock_hz.max(1) as f64)).0;
            self.fifo_noise(&mut accel, self.fifo.conversions.wrapping_add(index as u64));
            let frame = self.accel_bytes(accel);
            if self.fifo.frames.len() == FIFO_FRAMES { self.fifo.frames.pop_front(); }
            self.fifo.frames.push_back(frame);
        }
        self.fifo.conversions = self.fifo.conversions.wrapping_add(due as u64);
    }

    // BST-BMI270-DS000 table 8: typical normal-filter RMS noise in mg at
    // 12.5..1600 Hz. Use the ±8 g figures as an approximation across ranges.
    // Index by conversion, not read, so polling and discarded frames cannot
    // perturb subsequent samples. No spectral or analog fidelity is implied.
    fn fifo_noise(&self, accel: &mut [f64; 3], conversion: u64) {
        let conf = self.regs[ACC_CONF];
        if conf & 0x70 != 0x20 || self.regs[FIFO_DOWNS] & 0x80 == 0 { return; }
        let rms = [0.38, 0.53, 0.75, 1.06, 1.51, 2.13, 2.96, 4.35];
        let Some(mg) = rms.get(usize::from((conf & 15).wrapping_sub(5))) else { return; };
        let mut seed = conversion;
        for value in accel {
            // SplitMix64. Three centered uniform variates sum to an RMS of 0.5.
            seed = seed.wrapping_add(0x9e37_79b9_7f4a_7c15);
            let mut x = seed;
            x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
            x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
            x ^= x >> 31;
            let sum = (x & 65535) + (x >> 16 & 65535) + (x >> 32 & 65535);
            *value += (sum as f64 - 1.5 * 65535.0) * mg / (32768.0 * 1000.0);
        }
    }

    fn accel_bytes(&self, accel: [f64; 3]) -> [u8; 6] {
        let scale = f64::from(16384u32 >> (self.regs[ACC_RANGE] & 3));
        let mut bytes = [0; 6];
        for (pair, value) in bytes.as_chunks_mut::<2>().0.iter_mut().zip(accel) {
            pair.copy_from_slice(&((value * scale).round() as i16).to_le_bytes());
        }
        bytes
    }

    /// Sample the outputs, sensortime and status for a read.
    fn latch(&mut self) {
        let (accel, gyro) = self.current_sample();
        let pwr = self.regs[PWR_CTRL];
        // ACC_RANGE bits 1:0: +-2/4/8/16 g -> 16384 >> range LSB/g; GYR_RANGE bits 2:0:
        // +-2000/1000/500/250/125 dps -> 16.4 << range LSB/dps (datasheet 5.2, ACC_RANGE/GYR_RANGE).
        self.advance_fifo();
        self.fifo.offset = 0;
        self.fifo.overread = false;
        let len = (self.fifo.frames.len() * 6) as u16;
        self.regs[FIFO_LENGTH..FIFO_LENGTH + 2].copy_from_slice(&len.to_le_bytes());
        let bytes = if pwr & 4 != 0 { self.accel_bytes(accel) } else { [0; 6] };
        self.regs[DATA_ACC..DATA_ACC + 6].copy_from_slice(&bytes);
        let gyr_lsb = 16.384 * f64::from(1u32 << (self.regs[GYR_RANGE] & 7).min(4));
        let q = |v: f64| { let r = if v < 0.0 { v - 0.5 } else { v + 0.5 }; (r.clamp(-32768.0, 32767.0) as i32 as i16).to_le_bytes() };
        for axis in 0..3 {
            let g = if pwr & 2 != 0 { q(gyro[axis] * gyr_lsb) } else { [0; 2] };
            self.regs[DATA_ACC + 6 + 2 * axis..DATA_ACC + 8 + 2 * axis].copy_from_slice(&g);
        }
        self.regs[STATUS] = 0x10 | if pwr & 4 != 0 { 0x80 } else { 0 } | if pwr & 2 != 0 { 0x40 } else { 0 };
        if let Some(aux) = &mut self.aux {
            // BST-BMI270-DS000 sections 4.9/4.10: data mode mirrors an AUX burst, with DATA_6
            // bit 0 indicating ready. This on-demand model completes each conversion at read
            // start. M5Unified 0.3.0 polls INT_STATUS_1, then reads AUX, accel and gyro together.
            let conf = self.regs[AUX_IF_CONF];
            if self.regs[IF_CONF] & 0x20 != 0 && conf & 0x80 == 0 && pwr & 1 != 0 {
                let ready = self.regs[AUX_DEV_ID] >> 1 == 0x10;
                Self::aux_read(&mut self.regs, &mut aux.mag, ready, conf & 3);
                if self.regs[DATA_AUX + 6] & 1 != 0 { self.regs[STATUS] |= 0x20; }
            }
        }
        self.regs[INT_STATUS_1] = if self.regs[INT_MAP_DATA] & 0x44 != 0 { self.regs[STATUS] & 0xe0 } else { 0 };
        let ticks = (self.seconds() * 25600.0) as u32;  // 39.0625 us per LSB
        self.regs[SENSORTIME..SENSORTIME + 3].copy_from_slice(&ticks.to_le_bytes()[..3]);
        // 0x0000 is 23 C, 1/512 K per LSB; 0x8000 means invalid (temperature sensor off).
        let temp: i16 = if pwr & 0x0e != 0 { self.temperature_raw } else { i16::MIN };
        self.regs[TEMPERATURE..TEMPERATURE + 2].copy_from_slice(&temp.to_le_bytes());
    }
    fn aux_read(regs: &mut [u8; 256], mag: &mut Bmm150, addressed: bool, burst: u8) {
        let len = [1, 2, 6, 8][usize::from(burst)];
        let reg = regs[AUX_RD_ADDR];
        let data = &mut regs[DATA_AUX..DATA_ACC];
        data.fill(0);
        if addressed {
            mag.start(false);
            mag.write(reg);
            mag.start(true);
            for byte in &mut data[..len] { *byte = mag.read(); }
            mag.stop();
        }
    }
    fn aux_manual(&mut self, reg: usize) {
        let Some(aux) = &mut self.aux else { return; };
        let conf = self.regs[AUX_IF_CONF];
        if self.regs[IF_CONF] & 0x20 == 0 || self.regs[PWR_CONF] & 1 != 0 || conf & 0x80 == 0 { return; }
        let addressed = self.regs[AUX_DEV_ID] >> 1 == 0x10;
        // BST-BMI270-DS000 section 4.10.4: writing the address triggers the manual transaction.
        // The downstream operation completes synchronously, so STATUS.aux_busy is already clear.
        if reg == AUX_RD_ADDR {
            Self::aux_read(&mut self.regs, &mut aux.mag, addressed, conf >> 2 & 3);
        } else if addressed {
            aux.mag.start(false);
            aux.mag.write(self.regs[AUX_WR_ADDR]);
            aux.mag.write(self.regs[AUX_WR_DATA]);
            aux.mag.stop();
        }
    }
    fn store(&mut self, b: u8) {
        let page = (self.regs[FEAT_PAGE as usize] & 7) as usize;
        match self.ptr {
            CMD => match b {
                0xb0 => { self.advance_fifo(); self.flush_fifo(); }
                0xb6 => { self.reset(); self.resets += 1; }
                _ => {}
            },
            INIT_DATA => {
                // Word offset from INIT_ADDR, then advance it like the sensor does.
                let word = usize::from(self.regs[INIT_ADDR_0] & 0x0f) | usize::from(self.regs[INIT_ADDR_1]) << 4;
                let at = 2 * word + self.config_bytes % 2;
                if at < self.config.len() { self.config[at] = b; }
                self.config_bytes += 1;
                if self.config_bytes.is_multiple_of(2) {
                    let next = word + 1;
                    self.regs[INIT_ADDR_0] = (next & 0x0f) as u8;
                    self.regs[INIT_ADDR_1] = (next >> 4) as u8;
                }
                return;
            }
            INIT_CTRL => {
                self.regs[INIT_CTRL as usize] = b;
                if b & 1 != 0 {
                    // The whole file must be there for the feature engine to start.
                    let ok = self.config_bytes >= BMI270_CONFIG_SIZE;
                    self.regs[INTERNAL_STATUS] = if ok { 0x01 } else { 0x02 };
                    if ok && (self.any_motion || self.sampled_motion.is_some()) {
                        // Standard feature defaults: XYZ enabled, 5 samples at 50 Hz,
                        // threshold 0xaa/2048 g. Feature enable remains clear.
                        self.pages[1][12..].copy_from_slice(&[5, 0xe0, 0xaa, 0]);
                    }
                }
            }
            r @ FEATURES..=0x3f => self.pages[page][usize::from(r - FEATURES)] = b,
            // Read-only: chip id, error, status, data, sensortime, events, internal status, temperature.
            0x00..=FIFO_DATA => {}
            r if matches!(usize::from(r), ACC_CONF | ACC_RANGE | PWR_CTRL | FIFO_DOWNS | FIFO_CONFIG_0 | FIFO_CONFIG_1) => {
                let reg = usize::from(r);
                self.advance_fifo();
                let period = self.fifo_period();
                if reg == FIFO_CONFIG_1 && (self.regs[reg] ^ b) & 0xf0 != 0 { self.flush_fifo(); }
                self.regs[reg] = b;
                if period != self.fifo_period() { self.fifo.phase = 0; }
            }
            r => {
                let reg = usize::from(r);
                self.regs[reg] = b;
                if matches!(reg, AUX_RD_ADDR | AUX_WR_ADDR) { self.aux_manual(reg); }
            }
        }
        self.ptr = self.ptr.wrapping_add(1);
    }
}

impl I2cDevice for Bmi270 {
    fn start(&mut self, read: bool) -> bool {
        self.stop(); // repeated START ends the previous burst
        if read { self.latch(); } else { self.first = true; }
        true
    }
    fn stop(&mut self) {
        if self.fifo.reading {
            self.advance_fifo();
            self.fifo.reading = false;
        }
    }
    fn write(&mut self, b: u8) -> bool {
        if self.first {
            self.ptr = b;
            self.first = false;
            // INIT_DATA bursts restart at the word INIT_ADDR names.
            if b == INIT_DATA { self.config_bytes &= !1; }
        } else { self.store(b); }
        true
    }
    fn read(&mut self) -> u8 {
        let v = match self.ptr {
            0x02 => {
                let errors = self.regs[2];
                self.regs[2] &= !0x40;
                errors
            }
            FIFO_DATA if self.regs[FIFO_CONFIG_1] & 0xf0 == 0x40 => {
                self.fifo.reading = true;
                if matches!(self.fifo.offset, 0 | 5) { self.advance_fifo(); }
                return self.fifo.read();
            }
            0x1c if self.any_motion && self.regs[0x55] & 1 != 0 => {
                let value = self.regs[0x1c];
                self.regs[0x1c] &= !0x40;
                value
            }
            r @ FEATURES..=0x3f => self.pages[(self.regs[FEAT_PAGE as usize] & 7) as usize][usize::from(r - FEATURES)],
            INIT_DATA => {
                // Reads of INIT_DATA return the uploaded file from INIT_ADDR on.
                let word = usize::from(self.regs[INIT_ADDR_0] & 0x0f) | usize::from(self.regs[INIT_ADDR_1]) << 4;
                return self.config.get(2 * word).copied().unwrap_or(0);
            }
            r => self.regs[usize::from(r)],
        };
        self.ptr = self.ptr.wrapping_add(1);
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn wr(d: &mut Bmi270, reg: u8, data: &[u8]) { d.start(true); d.start(false); d.write(reg); for &b in data { d.write(b); } d.stop(); }
    fn rd(d: &mut Bmi270, reg: u8, n: usize) -> Vec<u8> { d.start(false); d.write(reg); d.start(true); let v = (0..n).map(|_| d.read()).collect(); d.stop(); v }
    fn init(d: &mut Bmi270) {
        wr(d, CMD, &[0xb6]);
        wr(d, PWR_CONF as u8, &[0x02]);
        wr(d, INIT_CTRL, &[0]);
        for chunk in (0..BMI270_CONFIG_SIZE).step_by(32) {
            let word = chunk / 2;
            wr(d, INIT_ADDR_0 as u8, &[(word & 0x0f) as u8, (word >> 4) as u8]);
            wr(d, INIT_DATA, &(0..32).map(|i| (chunk + i) as u8).collect::<Vec<_>>());
        }
        wr(d, INIT_CTRL, &[1]);
    }

    fn streaming() -> Bmi270 {
        let mut d = Bmi270::new(Arc::default(), 1_000_000);
        wr(&mut d, 0x7c, &[0, 4]);
        wr(&mut d, 0x40, &[0xac, 1]);
        wr(&mut d, 0x45, &[0x80]);
        wr(&mut d, 0x48, &[0, 0x40]);
        wr(&mut d, CMD, &[0xb0]);
        d
    }

    #[test]
    fn accel_fifo_guest_time_frames_and_bursts() {
        let mut d = streaming();
        wr(&mut d, 0x40, &[0x9c]); // outside normal filter, exact conversion codes
        d.motion.cycle.store(624, Relaxed);
        assert_eq!(rd(&mut d, 0x24, 2), [0, 0]);
        d.motion.cycle.store(625, Relaxed);
        d.set_sample([-0.25, 0.5, 1.25], [0.0; 3], None);
        d.motion.cycle.store(1250, Relaxed);
        assert_eq!(rd(&mut d, 0x24, 5), [12, 0, 0, 0, 0]);
        assert_eq!(rd(&mut d, 0x24, 2), [12, 0], "partial frame remains");
        assert_eq!(rd(&mut d, 0x26, 6), [0, 0, 0, 0, 0, 32]);
        assert_eq!(rd(&mut d, 0x24, 2), [6, 0]);
        assert_eq!(rd(&mut d, 0x26, 10), [0, 248, 0, 16, 0, 40, 0, 128, 0, 128]);
        assert_eq!(rd(&mut d, 0x24, 2), [0, 0]);
    }

    #[test]
    fn normal_filter_noise_tracks_the_input_and_is_independent_of_polling() {
        let mut d = streaming();
        let mut slow = streaming();
        let input = [-0.25, 0.0, 1.0];
        for device in [&mut d, &mut slow] { device.set_sample(input, [0.0; 3], None); }
        let mut mean = [0.0; 3];
        let mut energy = [0.0; 3];
        for n in 1..=1600 {
            d.motion.cycle.store(n * 625, Relaxed);
            let bytes = rd(&mut d, 0x26, 6);
            for (axis, &pair) in bytes.as_chunks::<2>().0.iter().enumerate() {
                let noise = f64::from(i16::from_le_bytes(pair)) / 8192.0 - input[axis];
                mean[axis] += noise;
                energy[axis] += noise * noise;
            }
            if n == 1600 {
                slow.motion.cycle.store(1_000_000, Relaxed);
                let retained = rd(&mut slow, 0x26, FIFO_FRAMES * 6);
                assert_eq!(bytes, retained[retained.len() - 6..]);
            }
        }
        for axis in 0..3 {
            assert!((mean[axis] / 1600.0).abs() < 0.0005);
            assert!(((energy[axis] / 1600.0).sqrt() - 0.00435).abs() < 0.0004);
        }
    }

    #[test]
    fn accel_fifo_odr_downsampling_and_flush() {
        let mut d = streaming();
        wr(&mut d, 0x40, &[0xa8]); // 100 Hz
        wr(&mut d, 0x45, &[0xa0]); // filtered, divide by four
        d.motion.cycle.store(39_999, Relaxed);
        assert_eq!(rd(&mut d, 0x24, 2), [0, 0]);
        d.motion.cycle.store(40_000, Relaxed);
        wr(&mut d, 0x45, &[0x10]); // pre-filter, divide 1600 Hz by two
        d.motion.cycle.store(50_000, Relaxed);
        assert_eq!(rd(&mut d, 0x24, 2), [54, 0]);
        wr(&mut d, CMD, &[0xb0]);
        assert_eq!(rd(&mut d, 0x24, 2), [0, 0]);
        wr(&mut d, 0x7d, &[0]);
        d.motion.cycle.store(100_000, Relaxed);
        assert_eq!(rd(&mut d, 0x24, 2), [0, 0]);
        wr(&mut d, 0x7d, &[4]);
        d.motion.cycle.store(101_250, Relaxed);
        assert_eq!(rd(&mut d, 0x24, 2), [6, 0]);
        wr(&mut d, 0x49, &[0x50]); // change frame format
        assert_eq!(rd(&mut d, 0x24, 2), [0, 0]);
        wr(&mut d, CMD, &[0xb6]);
        assert_eq!(rd(&mut d, 0x48, 2), [2, 16]);
    }

    #[test]
    fn fifo_flush_without_a_preceding_read_counts_the_same_conversions() {
        let mut a = streaming();
        let mut b = streaming();
        a.motion.cycle.store(10_000, Relaxed);
        b.motion.cycle.store(10_000, Relaxed);
        assert_eq!(rd(&mut a, 0x24, 2), [96, 0]);
        for d in [&mut a, &mut b] {
            d.start(false); d.write(CMD); d.write(0xb0); d.stop();
            d.motion.cycle.store(10_625, Relaxed);
        }
        assert_eq!(rd(&mut a, 0x26, 6), rd(&mut b, 0x26, 6));
    }

    #[test]
    fn fifo_slow_stream_read_protects_tail_and_reports_lost_input_once() {
        let mut d = streaming();
        wr(&mut d, 0x40, &[0x9c]);
        d.motion.cycle.store(625, Relaxed);
        d.set_sample([1.0, 0.0, 0.0], [0.0; 3], None);
        d.start(false); d.write(0x26); d.start(true);
        assert_eq!(d.read(), 0);
        d.motion.cycle.store(250_000, Relaxed);
        assert_eq!((0..5).map(|_| d.read()).collect::<Vec<_>>(), [0, 0, 0, 0, 32]);
        d.stop();
        assert_eq!(rd(&mut d, 2, 1), [0x40]);
        assert_eq!(rd(&mut d, 2, 1), [0]);
        assert_eq!(rd(&mut d, 0x26, 6), [0, 32, 0, 0, 0, 0]);
    }

    #[test]
    fn accel_fifo_full_retains_complete_oldest_or_newest_frames() {
        for stop in [0, 1] {
            let mut d = streaming();
            wr(&mut d, 0x40, &[0x9c]);
            wr(&mut d, 0x48, &[stop]);
            d.motion.cycle.store(625, Relaxed);
            d.set_sample([1.0, 0.0, 0.0], [0.0; 3], None);
            d.motion.cycle.store(u64::MAX, Relaxed);
            assert_eq!(rd(&mut d, 0x24, 2), [0xfe, 7]);
            let first = if stop == 0 { [0, 32, 0, 0, 0, 0] } else { [0, 0, 0, 0, 0, 32] };
            assert_eq!(rd(&mut d, 0x26, 6), first);
            assert_eq!(rd(&mut d, 0x26, 6), [0, 32, 0, 0, 0, 0]);
        }
    }

    #[test]
    fn chip_id_and_reset_values() {
        let mut d = Bmi270::new(Arc::default(), 1_000_000_000);
        assert_eq!(rd(&mut d, 0x00, 1), [0x24]);
        assert_eq!(rd(&mut d, 0x40, 4), [0xa8, 0x02, 0xa9, 0x00]);
        assert_eq!(rd(&mut d, 0x7c, 2), [0x03, 0x00]);
    }

    #[test]
    fn init_handshake_needs_the_whole_config_file() {
        let mut d = Bmi270::new(Arc::default(), 1_000_000_000);
        wr(&mut d, INIT_CTRL, &[0]);
        wr(&mut d, INIT_DATA, &[0; 64]);
        wr(&mut d, INIT_CTRL, &[1]);
        assert_eq!(rd(&mut d, 0x21, 1)[0] & 0x0f, 0x02, "partial file: init_err");
        init(&mut d);
        assert_eq!(rd(&mut d, 0x21, 1)[0] & 0x0f, 0x01, "message: init OK");
        assert_eq!(d.config[0x1234], 0x34, "the file lands at INIT_ADDR offsets");
        wr(&mut d, INIT_ADDR_0 as u8, &[0x0a, 0x09]);   // word 0x9a -> byte 0x134
        assert_eq!(rd(&mut d, INIT_DATA, 1), [0x34]);
        wr(&mut d, CMD, &[0xb6]);
        assert_eq!(rd(&mut d, 0x21, 1), [0], "soft reset unloads the feature engine");
        assert_eq!(d.resets, 2);
    }

    #[test]
    fn feature_pages() {
        let mut d = Bmi270::new(Arc::default(), 1_000_000_000);
        wr(&mut d, FEAT_PAGE, &[1]);
        wr(&mut d, 0x30, &[0x11, 0x22]);
        wr(&mut d, FEAT_PAGE, &[2]);
        assert_eq!(rd(&mut d, 0x30, 2), [0, 0]);
        wr(&mut d, FEAT_PAGE, &[1]);
        assert_eq!(rd(&mut d, 0x30, 2), [0x11, 0x22]);
    }

    #[test]
    fn data_registers_follow_power_and_range() {
        let motion = Arc::new(ImuMotion::default());
        let mut d = Bmi270::new(motion.clone(), 1_000_000_000);
        init(&mut d);
        assert_eq!(rd(&mut d, 0x0c, 12), [0; 12], "sensors off");
        assert_eq!(rd(&mut d, 0x03, 1), [0x10]);
        wr(&mut d, PWR_CTRL as u8, &[0x0e]);
        wr(&mut d, ACC_RANGE as u8, &[0x00]);           // +-2 g
        assert_eq!(rd(&mut d, 0x03, 1), [0xd0]);
        let v = rd(&mut d, 0x0c, 12);
        assert_eq!(v, [0, 0, 0, 0, 0x00, 0x40, 0, 0, 0, 0, 0, 0], "+1 g on z at 16384 LSB/g, gyro 0");
        wr(&mut d, ACC_RANGE as u8, &[0x02]);           // +-8 g
        assert_eq!(rd(&mut d, 0x10, 2), [0x00, 0x10]);
        assert_eq!(rd(&mut d, 0x22, 2), 1024i16.to_le_bytes());
        motion.cycle.store(2_000_000_000, Relaxed);
        assert_eq!(rd(&mut d, 0x18, 3), [0x00, 0xc8, 0x00], "2 s at 39.0625 us per LSB");
        motion.mode.store(1, Relaxed);
        motion.cycle.store(6_500_000_000, Relaxed);
        let tilted = rd(&mut d, 0x0c, 6);
        assert_ne!(tilted, [0, 0, 0, 0, 0x00, 0x10], "the shared script moves the board");
    }

    #[test]
    fn m5unified_combined_read_without_aux_sensor() {
        let mut d = Bmi270::new(Arc::default(), 1_000_000_000);
        init(&mut d);
        // M5Unified 0.3.0 BMI270_Class::begin probes the optional magnetometer
        // even on ADV. A missing AUX response leaves accel and gyro enabled.
        for (reg, val) in [(INT_MAP_DATA, 0xff), (IF_CONF, 0x20), (PWR_CONF, 0),
            (PWR_CTRL, 0x0e), (AUX_IF_CONF, 0x80), (AUX_DEV_ID, 0x20),
            (AUX_WR_DATA, 0x83), (AUX_WR_ADDR, 0x4b), (AUX_RD_ADDR, 0x40)] {
            wr(&mut d, reg as u8, &[val]);
        }
        assert_eq!(rd(&mut d, DATA_AUX as u8, 1), [0]);
        assert_eq!(rd(&mut d, INT_STATUS_1 as u8, 1), [0xc0]);
        d.set_sample([0.5, -0.25, 1.0], [125.0, -250.0, 0.0], None);
        let data = rd(&mut d, DATA_AUX as u8, 20);
        let expected: Vec<u8> = [0i16, 0, 0, 0, 2048, -1024, 4096, 2048, -4096, 0]
            .into_iter().flat_map(i16::to_le_bytes).collect();
        assert_eq!(data, expected);
    }

    #[test]
    fn m5unified_aux_setup_and_combined_data_read() {
        let mut d = Bmi270::new(Arc::default(), 1_000_000_000).with_aux_bmm150(Bmm150::new(Default::default()));
        init(&mut d);
        wr(&mut d, IF_CONF as u8, &[0x20]);
        wr(&mut d, PWR_CTRL as u8, &[0x0e]);
        wr(&mut d, AUX_IF_CONF as u8, &[0x80]);
        wr(&mut d, AUX_RD_ADDR as u8, &[0x40]);
        assert_eq!(rd(&mut d, DATA_AUX as u8, 1), [0], "BMM150 starts suspended");
        wr(&mut d, AUX_WR_DATA as u8, &[0x83]);
        wr(&mut d, AUX_WR_ADDR as u8, &[0x4b]);
        wr(&mut d, AUX_RD_ADDR as u8, &[0x40]);
        assert_eq!(rd(&mut d, DATA_AUX as u8, 1), [0x32]);

        wr(&mut d, AUX_DEV_ID as u8, &[0x22]);
        wr(&mut d, AUX_RD_ADDR as u8, &[0x40]);
        assert_eq!(rd(&mut d, DATA_AUX as u8, 1), [0], "a different AUX address does not select the BMM150");
        wr(&mut d, AUX_DEV_ID as u8, &[0x20]);
        wr(&mut d, AUX_IF_CONF as u8, &[0x84]);
        wr(&mut d, AUX_RD_ADDR as u8, &[0x6c]);
        assert_eq!(rd(&mut d, DATA_AUX as u8, 2), 6926u16.to_le_bytes(), "manual burst reaches the trim registers");

        wr(&mut d, AUX_WR_DATA as u8, &[0x38]);
        wr(&mut d, AUX_WR_ADDR as u8, &[0x4c]);
        wr(&mut d, AUX_IF_CONF as u8, &[0x4f]);
        wr(&mut d, AUX_RD_ADDR as u8, &[0x42]);
        wr(&mut d, PWR_CTRL as u8, &[0x0f]);
        assert_eq!(rd(&mut d, INT_STATUS_1 as u8, 1), [0], "data-ready interrupt is unmapped");
        wr(&mut d, INT_MAP_DATA as u8, &[0xff]);
        assert_eq!(rd(&mut d, INT_STATUS_1 as u8, 1), [0xe0]);

        d.set_sample([0.5, -0.25, 1.0], [125.0, -250.0, 0.0], Some([20.0, -10.0, 30.0]));
        let words = |bytes: Vec<u8>| bytes.as_chunks::<2>().0.iter().copied().map(i16::from_le_bytes).collect::<Vec<_>>();
        let burst = words(rd(&mut d, DATA_AUX as u8, 20));
        assert_eq!(&burst[..4], &[66 << 3, -33 << 3, 86 << 1, 6926 << 2 | 1]);
        assert_eq!(&burst[4..], &[2048, -1024, 4096, 2048, -4096, 0]);
        d.set_sample([0.0; 3], [0.0; 3], None);
        let next = words(rd(&mut d, DATA_AUX as u8, 20));
        assert_eq!(&next[..4], &burst[..4], "six-value input preserves the magnetic field");
        assert_eq!(&next[4..], &[0; 6]);
        wr(&mut d, PWR_CTRL as u8, &[0x0e]);
        assert_eq!(rd(&mut d, INT_STATUS_1 as u8, 1), [0xc0]);
    }
}
