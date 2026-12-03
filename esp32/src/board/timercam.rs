//! M5Stack TimerCamera U082. SCCB, DVP and RTC pinout follows TimerCam-arduino.

use std::{cell::{Cell, RefCell}, rc::Rc, sync::Arc};

use esp_periph::i2c::I2cDevice;
use esp_soc::{
    BoardModel,
    board::BoardEdge,
    camera::Ov3660,
    devices::{BM8563_ADDRESS, Bm8563},
    json::Json,
    picture::{Jpeg, JpegError, Picture},
};

use super::aithinker::{FRAME_CYCLES, VSYNC_CYCLES};

const RESET: u8 = 15;
const VSYNC: u8 = 22;
const XCLK: u8 = 27;

#[derive(Clone)]
struct PinnedDevice {
    device: Rc<RefCell<dyn I2cDevice>>,
    pins: (u8, u8),
    reset: Rc<Cell<bool>>,
}

impl I2cDevice for PinnedDevice {
    fn pins(&self) -> Option<(u8, u8)> { Some(self.pins) }
    fn start(&mut self, read: bool) -> bool { !self.reset.get() && self.device.borrow_mut().start(read) }
    fn write(&mut self, byte: u8) -> bool { self.device.borrow_mut().write(byte) }
    fn read(&mut self) -> u8 { self.device.borrow_mut().read() }
    fn stop(&mut self) { self.device.borrow_mut().stop(); }
}

pub struct TimerCamera {
    sensor: Rc<RefCell<Ov3660>>,
    rtc: Rc<RefCell<Bm8563>>,
    reset: Rc<Cell<bool>>,
    next: Option<u64>,
    frame_start: Option<u64>,
    vsync: bool,
    edges: Vec<BoardEdge>,
    frames_claimed: u64,
    led: [[u8; 3]; 1],
    led_version: u64,
}

impl Default for TimerCamera {
    fn default() -> Self {
        Self {
            sensor: Rc::default(), rtc: Rc::new(RefCell::new(Bm8563::new(crate::periph::CPU_HZ))),
            reset: Rc::default(), next: None, frame_start: None, vsync: false,
            edges: Vec::new(), frames_claimed: 0, led: [[0; 3]], led_version: 0,
        }
    }
}

impl TimerCamera {
    fn live(&self, clock: &dyn Fn(u8) -> Option<(f64, u32)>) -> bool {
        !self.reset.get() && self.sensor.borrow().streaming()
            && clock(XCLK).is_some_and(|(hz, duty)| hz.is_finite() && hz > 0.0 && (1..65535).contains(&duty))
    }
}

impl BoardModel for TimerCamera {
    fn name(&self) -> &'static str { "m5stack-timercamera" }

    fn input_levels(&self) -> Vec<(u8, bool)> { vec![(VSYNC, false)] }
    fn next_deadline(&self) -> Option<u64> { self.next }
    fn take_edges(&mut self) -> Vec<BoardEdge> { std::mem::take(&mut self.edges) }

    fn camera_dvp_pins(&self) -> Option<[u8; 11]> {
        Some([32, 35, 34, 5, 39, 18, 36, 19, 21, 26, VSYNC])
    }

    fn camera_frame_start(&mut self, claim: bool) -> Option<u64> {
        if !claim { return self.frame_start; }
        let edge = self.frame_start.take();
        self.frames_claimed += u64::from(edge.is_some());
        edge
    }

    fn invalidate_camera_frame_start(&mut self) { self.frame_start = None; }

    fn gpio_output_at(&mut self, _: u64, _: &[(u8, bool)], enabled: u64, output: u64) {
        let reset = enabled & (1 << RESET) != 0 && output & (1 << RESET) == 0;
        if reset && !self.reset.get() {
            self.sensor.borrow_mut().reset();
        }
        self.reset.set(reset);
        let led = if enabled & output & (1 << 2) != 0 { [0, 0, 255] } else { [0; 3] };
        if self.led[0] != led {
            self.led[0] = led;
            self.led_version += 1;
        }
    }

    fn leds(&self) -> Option<(&[[u8; 3]], u64)> { Some((&self.led, self.led_version)) }

    fn advance_inputs_with_clock(&mut self, cycle: u64, clock: &dyn Fn(u8) -> Option<(f64, u32)>) {
        self.rtc.borrow_mut().advance_to(cycle);
        if !self.live(clock) {
            self.next = None;
            self.frame_start = None;
            if self.vsync {
                self.vsync = false;
                self.edges.push(BoardEdge { cycle, pin: VSYNC, level: false });
            }
            return;
        }
        if self.next.is_none() { self.next = cycle.checked_add(FRAME_CYCLES); }
        while let Some(edge) = self.next.filter(|at| *at <= cycle) {
            self.vsync = !self.vsync;
            if !self.vsync { self.frame_start = Some(edge); }
            self.edges.push(BoardEdge { cycle: edge, pin: VSYNC, level: self.vsync });
            let length = if self.vsync { VSYNC_CYCLES } else { FRAME_CYCLES - VSYNC_CYCLES };
            self.next = edge.checked_add(length);
        }
    }

    fn i2c_devices(&mut self) -> Vec<(u8, u8, Box<dyn I2cDevice>)> {
        let sensor = PinnedDevice { device: self.sensor.clone(), pins: (25, 23), reset: self.reset.clone() };
        let rtc = PinnedDevice { device: self.rtc.clone(), pins: (12, 14), reset: Rc::default() };
        (0..2).flat_map(|bus| [
            (bus, Ov3660::ADDRESS, Box::new(sensor.clone()) as Box<dyn I2cDevice>),
            (bus, BM8563_ADDRESS, Box::new(rtc.clone()) as Box<dyn I2cDevice>),
        ]).collect()
    }

    fn set_camera_picture(&mut self, image: Picture) -> Result<(), &'static str> {
        self.sensor.borrow_mut().set_camera_picture(image)
    }

    fn set_camera_jpeg(&mut self, image: Jpeg) -> Result<(), JpegError> {
        self.sensor.borrow_mut().set_camera_jpeg(image)
    }

    fn camera_preview(&self, width: u32, height: u32) -> Option<Vec<u8>> {
        self.sensor.borrow().camera_preview(width, height)
    }

    fn camera_frame_with_clock(&mut self, clock: &dyn Fn(u8) -> Option<(f64, u32)>) -> Option<(u32, u32, Arc<Vec<u8>>)> {
        self.live(clock).then(|| self.sensor.borrow_mut().camera_frame()).flatten()
    }

    fn camera_frame_is_jpeg(&self) -> bool { self.sensor.borrow().jpeg_enabled() }

    fn service_state(&self) -> Vec<(&'static str, Json)> {
        let sensor = self.sensor.borrow();
        let (width, height) = sensor.size();
        vec![("ov3660", Json::object([
            ("width", Json::Int(i64::from(width))),
            ("height", Json::Int(i64::from(height))),
            ("jpeg", Json::Bool(sensor.jpeg_enabled())),
            ("frames-claimed", Json::counter(self.frames_claimed)),
        ]))]
    }
}
