//! Core P4X wiring from M5CoreP4X-UserDemo's m5_corep4_pinmap.h and M5GFX's
//! board_detect/m5/generated/esp32p4_board_data.hpp.
use esp_periph::i2c::{I2cDevice, Reg8Device, m5::{M5ioe1, M5pm1}};
use esp_soc::board::{BoardEdge, VirtualCycle};
use esp_soc::devices::{es7210::Es7210, es8311::Es8311, rx8130::Rx8130, soft_i2c::{SoftI2c, SoftOp}};
use esp_soc::BoardModel;
use std::{cell::RefCell, rc::Rc, sync::{Arc, Mutex}};

const SDA: u8 = 11;
const SCL: u8 = 9;
const PM1_IRQ: u8 = 0;
const TOUCH_IRQ: u8 = 1;
// Hynitron CST3530 V1.0 §9.6 specifies edge notification for valid reports.
// Pulse width and move coalescing window are model timings, in virtual cycles.
const TOUCH_PULSE: VirtualCycle = crate::periph::CPU_HZ / 10_000;
const TOUCH_MOVE_GRACE: VirtualCycle = 30 * crate::periph::CPU_HZ / 1000;
const BACKLIGHT_PWM: usize = 0;
// M5IOE1.h maps physical P1..P14 to register bits 0..13.
const TOUCH_RESET: u16 = 1 << 7;
const LCD_POWER: u16 = 1 << 9;
const LCD_RESET: u16 = 1 << 10;
const SIZE: u32 = 480;

#[derive(Clone)]
struct Port(Rc<RefCell<dyn I2cDevice>>);
impl Port {
    fn new(device: impl I2cDevice + 'static) -> Self { Self(Rc::new(RefCell::new(device))) }
}
impl I2cDevice for Port {
    fn pins(&self) -> Option<(u8, u8)> { Some((SDA, SCL)) }
    fn start(&mut self, read: bool) -> bool { self.0.borrow_mut().start(read) }
    fn write(&mut self, byte: u8) -> bool { self.0.borrow_mut().write(byte) }
    fn read(&mut self) -> u8 { self.0.borrow_mut().read() }
    fn stop(&mut self) { self.0.borrow_mut().stop(); }
}

/// The guest polls CTRL3_C.SW_RESET in M5Unified's LSM6DS3TRC minimum
/// initialization. The remaining control registers retain their written values.
struct Lsm6ds3trc {
    registers: Reg8Device,
    pointer: Option<u8>,
}
impl Lsm6ds3trc {
    fn new() -> Self {
        Self { registers: Reg8Device::new("lsm6ds3tr-c", &[(0x0f, 0x6a), (0x12, 0x04)]), pointer: None }
    }
}
impl I2cDevice for Lsm6ds3trc {
    fn start(&mut self, read: bool) -> bool {
        if !read { self.pointer = None; }
        self.registers.start(read)
    }
    fn write(&mut self, byte: u8) -> bool {
        let Some(pointer) = self.pointer else {
            self.pointer = Some(byte);
            return self.registers.write(byte);
        };
        if pointer == 0x12 && byte & 1 != 0 {
            self.registers.regs = Self::new().registers.regs;
            self.pointer = Some(0x13);
            return self.registers.write(0x04);
        }
        self.pointer = Some(pointer.wrapping_add(1));
        let ack = self.registers.write(byte);
        if matches!(pointer, 0x10 | 0x11) {
            // LSM6DS3TR-C datasheet: CTRL1_XL/CTRL2_G ODR, STATUS_REG XLDA/GDA
            // and OUTZ_H_XL. A stationary sensor continuously supplies the same sample.
            let r = &mut self.registers.regs;
            let accel_on = r[0x10] >> 4 != 0;
            let gyro_on = r[0x11] >> 4 != 0;
            r[0x1e] = u8::from(accel_on) | (u8::from(gyro_on) << 1);
            r[0x2d] = if accel_on { [0x40, 0x08, 0x20, 0x10][(r[0x10] >> 2 & 3) as usize] } else { 0 };
        }
        ack
    }
    fn read(&mut self) -> u8 { self.registers.read() }
}

#[derive(Default)]
struct TouchInput {
    cycle: VirtualCycle,
    pulse_end: VirtualCycle,
    last_read: VirtualCycle,
    notified: u64,
    contact_changed: bool,
    points: [Option<(u16, u16)>; 5],
    sequence: u64,
    acknowledged: u64,
}

/// CST3530 normal-mode commands from Touch_CSTxxx.inl and the UserDemo's
/// esp_lcd_touch_cst3xx.c. Keep the report latched across split FIFO reads.
struct Cst3530 {
    input: Rc<RefCell<TouchInput>>,
    ioe: Rc<RefCell<M5ioe1>>,
    command: u32,
    command_bytes: usize,
    offset: usize,
    report_sequence: u64,
    report: [u8; 50],
}
impl Cst3530 {
    fn reset(&mut self) {
        *self.input.borrow_mut() = TouchInput::default();
        self.command = 0;
        self.command_bytes = 0;
        self.offset = 0;
        self.report_sequence = 0;
        self.report.fill(0);
    }
}
impl I2cDevice for Cst3530 {
    fn start(&mut self, read: bool) -> bool {
        if !self.ioe.borrow().outputs_high(TOUCH_RESET, TOUCH_RESET) { return false; }
        if !read {
            self.command = 0;
            self.command_bytes = 0;
        }
        true
    }
    fn write(&mut self, byte: u8) -> bool {
        if self.command_bytes == 4 { return false; }
        self.command = (self.command << 8) | u32::from(byte);
        self.command_bytes += 1;
        if self.command_bytes == 4 {
            self.offset = 0;
            self.report.fill(0);
            match self.command {
                0xd00002ab => {
                    let mut input = self.input.borrow_mut();
                    input.acknowledged = self.report_sequence;
                    if input.sequence == self.report_sequence { input.contact_changed = false; }
                }
                0xd0070000 => {
                    let mut input = self.input.borrow_mut();
                    input.last_read = input.cycle;
                    self.report_sequence = input.sequence;
                    for (index, &(x, y)) in input.points.iter().flatten().enumerate() {
                        let [xl, xh] = x.to_le_bytes();
                        let [yl, yh] = y.to_le_bytes();
                        let at = 4 + index * 5;
                        self.report[at..at + 5].copy_from_slice(&[xl, yl, 1, (yh << 4) | xh, 0x10]);
                        self.report[3] += 1;
                    }
                }
                0xd0030000 => {
                    self.report[0..2].copy_from_slice(&0x3530u16.to_le_bytes());
                    self.report[28..30].copy_from_slice(&(SIZE as u16).to_le_bytes());
                    self.report[30..32].copy_from_slice(&(SIZE as u16).to_le_bytes());
                    self.report[32..35].copy_from_slice(&[1, 1, 1]);
                }
                _ => {}
            }
        }
        true
    }
    fn read(&mut self) -> u8 {
        let value = self.report.get(self.offset).copied().unwrap_or(0);
        self.offset = self.offset.saturating_add(1);
        value
    }
}

pub(crate) struct CoreP4x {
    bus: Vec<(u8, Port)>,
    soft: SoftI2c,
    touch: Rc<RefCell<TouchInput>>,
    cst: Rc<RefCell<Cst3530>>,
    edges: Vec<BoardEdge>,
    released: Vec<u8>,
    touch_irq: bool,
    pm1_irq: bool,
    pm1: Rc<RefCell<M5pm1>>,
    ioe: Rc<RefCell<M5ioe1>>,
    rtc: Rc<RefCell<Rx8130>>,
    rtc_irq: bool,
    screen: Vec<u16>,
    sleeping: bool,
    on: bool,
    visible: bool,
    frames: u64,
    version: u64,
}
impl CoreP4x {
    pub(crate) fn new() -> Self {
        let touch = Rc::new(RefCell::new(TouchInput::default()));
        let pm1 = Rc::new(RefCell::new(M5pm1::new(Arc::new(Mutex::new(Default::default())))));
        // UserDemo M5IOE1 address resolution on Core P4X accepts revision W.
        let ioe = Rc::new(RefCell::new(M5ioe1::new(Arc::new(Mutex::new(Default::default())), 0x0157)
            .with_revision(b'W')));
        let rtc = Rc::new(RefCell::new(Rx8130::new(crate::periph::CPU_HZ)));
        let cst = Rc::new(RefCell::new(Cst3530 { input: touch.clone(), ioe: ioe.clone(), command: 0,
                           command_bytes: 0, offset: 0, report_sequence: 0, report: [0; 50] }));
        let bus = vec![
            (M5pm1::ADDRESS, Port(pm1.clone())),
            (M5ioe1::ADDRESS, Port(ioe.clone())),
            (0x58, Port(cst.clone())),
            (Rx8130::ADDRESS, Port(rtc.clone())),
            (0x6a, Port::new(Lsm6ds3trc::new())),
            (Es8311::ADDRESS, Port::new(Es8311::new())),
            (Es7210::ADDRESS, Port::new(Es7210::new())),
        ];
        Self { bus, soft: SoftI2c::idle(), touch, cst, edges: Vec::new(), released: Vec::new(),
               touch_irq: true, pm1_irq: true, pm1, ioe, rtc, rtc_irq: false, screen: Vec::new(), sleeping: true, on: false, visible: false,
               frames: 0, version: 0 }
    }

    fn panel_ready(&self) -> bool {
        self.ioe.borrow().outputs_high(LCD_POWER | LCD_RESET, LCD_RESET)
    }

    fn update_visibility(&mut self) {
        // M5IOE1 PWM1 drives PYG9 when enabled. The UserDemo programs the
        // channel directly without setting the GPIO latch on that pin.
        let backlight = self.ioe.borrow().pwm(BACKLIGHT_PWM).is_some();
        let visible = self.panel_ready() && self.on && !self.sleeping && backlight;
        self.version += u64::from(visible != self.visible);
        self.visible = visible;
    }

    fn contact(&mut self, cycle: VirtualCycle, id: usize, x: u16, y: u16, down: bool) -> bool {
        let mut input = self.touch.borrow_mut();
        let cycle = cycle.max(input.cycle);
        let Some(&previous) = input.points.get(id) else { return false; };
        let next = down.then_some((x.min(SIZE as u16 - 1), y.min(SIZE as u16 - 1)));
        if previous == next { return true; }
        input.contact_changed |= previous.is_some() != down;
        input.points[id] = next;
        input.sequence = input.sequence.wrapping_add(1);
        drop(input);
        self.advance_to(cycle);
        true
    }
}

impl BoardModel for CoreP4x {
    fn name(&self) -> &'static str { "m5stack-corep4x" }
    fn observes_gpio_pads(&self) -> bool { true }
    fn gpio_output_at(&mut self, cycle: VirtualCycle, _: &[(u8, bool)], enabled: u64, output: u64) {
        let high = |pin| enabled & (1u64 << pin) == 0 || output & (1u64 << pin) != 0;
        let (scl, sda) = (high(SCL), high(SDA));
        let before = self.soft.pull_low;
        let mut transfer = |operation| {
            let address = match operation {
                SoftOp::Start(address, _) | SoftOp::Write(address, _) |
                SoftOp::Read(address) | SoftOp::Stop(address) => address,
                SoftOp::Sync => return 0,
            };
            let Some((_, device)) = self.bus.iter_mut().find(|(a, _)| *a == address) else {
                return if matches!(operation, SoftOp::Read(_)) { 0xff } else { 0 };
            };
            match operation {
                SoftOp::Start(_, read) => u8::from(device.start(read)),
                SoftOp::Write(_, byte) => u8::from(device.write(byte)),
                SoftOp::Read(_) => device.read(),
                SoftOp::Stop(_) => { device.stop(); 0 }
                SoftOp::Sync => 0,
            }
        };
        if scl != self.soft.scl { self.soft.levels(scl, self.soft.sda, &mut transfer); }
        if sda != self.soft.sda { self.soft.levels(scl, sda, &mut transfer); }
        match (before, self.soft.pull_low) {
            (false, true) => self.edges.push(BoardEdge { cycle, pin: SDA, level: false }),
            (true, false) => self.released.push(SDA),
            _ => {}
        }
    }
    fn i2c_devices(&mut self) -> Vec<(u8, u8, Box<dyn I2cDevice>)> {
        self.soft = SoftI2c::idle();
        self.released.push(SDA);
        self.bus.iter().flat_map(|(address, device)| [0, 1].map(|bus|
            (bus, *address, Box::new(device.clone()) as Box<dyn I2cDevice>))).collect()
    }
    fn input_levels(&self) -> Vec<(u8, bool)> { vec![(PM1_IRQ, self.pm1_irq), (TOUCH_IRQ, self.touch_irq)] }
    fn next_deadline(&self) -> Option<VirtualCycle> {
        let input = self.touch.borrow();
        if !self.touch_irq { return Some(input.pulse_end); }
        (input.sequence != input.acknowledged && input.sequence != input.notified).then(|| {
            if input.contact_changed { input.cycle.saturating_add(1) }
            else { input.last_read.saturating_add(TOUCH_MOVE_GRACE) }
        })
    }
    fn advance_to(&mut self, cycle: VirtualCycle) {
        let reset = !self.ioe.borrow().outputs_high(TOUCH_RESET, TOUCH_RESET);
        if reset { self.cst.borrow_mut().reset(); }
        let high = {
            let mut input = self.touch.borrow_mut();
            input.cycle = cycle;
            // A host already reading the controller can consume the latest move
            // directly. Notify an edge-driven host if it stops reading. Send
            // contact transitions immediately, including a zero-point release.
            if self.touch_irq && input.sequence != input.acknowledged
                && input.sequence != input.notified
                && (input.contact_changed || cycle.saturating_sub(input.last_read) >= TOUCH_MOVE_GRACE)
            {
                input.notified = input.sequence;
                input.contact_changed = false;
                input.pulse_end = cycle.saturating_add(TOUCH_PULSE);
            }
            reset || cycle >= input.pulse_end
        };
        let rtc_irq = {
            let mut rtc = self.rtc.borrow_mut();
            rtc.advance(cycle);
            rtc.irq()
        };
        if rtc_irq != self.rtc_irq {
            self.rtc_irq = rtc_irq;
            self.pm1.borrow_mut().gpio_input(4, !rtc_irq);
        }
        let pm1_high = !self.pm1.borrow().drives_irq(2);
        if pm1_high != self.pm1_irq {
            self.pm1_irq = pm1_high;
            self.edges.push(BoardEdge { cycle, pin: PM1_IRQ, level: pm1_high });
        }
        if high != self.touch_irq {
            self.touch_irq = high;
            self.edges.push(BoardEdge { cycle, pin: TOUCH_IRQ, level: high });
        }
        if !self.panel_ready() { self.on = false; self.sleeping = true; }
        self.update_visibility();
    }
    fn take_edges(&mut self) -> Vec<BoardEdge> { std::mem::take(&mut self.edges) }
    fn released_inputs(&mut self) -> Vec<u8> { std::mem::take(&mut self.released) }
    fn touch_at(&mut self, cycle: VirtualCycle, x: u16, y: u16, down: bool) { self.contact(cycle, 0, x, y, down); }
    fn touch(&mut self, x: u16, y: u16, down: bool) { self.touch_at(0, x, y, down); }
    fn accepts_command(&self, verb: &str) -> bool { verb == "contact" }
    fn board_command(&mut self, cycle: VirtualCycle, verb: &str, args: &[&str]) -> bool {
        let ("contact", [id, x, y, down]) = (verb, args) else { return false; };
        let (Ok(id), Ok(x), Ok(y)) = (id.parse(), x.parse(), y.parse()) else { return false; };
        match *down {
            "down" | "1" => self.contact(cycle, id, x, y, true),
            "up" | "0" => self.contact(cycle, id, x, y, false),
            _ => false,
        }
    }
    fn dsi_write(&mut self, channel: u8, dtype: u8, data: &[u8]) {
        if !self.panel_ready() || channel != 0 || !matches!(dtype, 0x05 | 0x15 | 0x39 | 0x13 | 0x23 | 0x29) { return; }
        match data {
            [0x01] => { self.sleeping = true; self.on = false; }
            [0x10] => self.sleeping = true,
            [0x11] => self.sleeping = false,
            [0x28] => self.on = false,
            [0x29] => self.on = true,
            _ => {}
        }
        self.update_visibility();
    }
    fn dsi_read(&mut self, channel: u8, _: u8, request: &[u8], len: usize) -> Vec<u8> {
        if !self.panel_ready() || channel != 0 { return Vec::new(); }
        let mut data = vec![0; len];
        if let ([0x0a], Some(status)) = (request, data.first_mut()) {
            *status = 0x08 | (u8::from(!self.sleeping) << 4) | (u8::from(self.on) << 2);
        }
        data
    }
    fn dsi_frame(&mut self, w: u32, h: u32, bpp: usize, data: &[u8]) {
        if (w, h) != (SIZE, SIZE) || !matches!(bpp, 2 | 3) || data.len() != (SIZE * SIZE) as usize * bpp { return; }
        let mut changed = self.screen.is_empty();
        self.screen.resize((SIZE * SIZE) as usize, 0);
        for (pixel, bytes) in self.screen.iter_mut().zip(data.chunks_exact(bpp)) {
            let value = if bpp == 2 { u16::from_le_bytes([bytes[0], bytes[1]]) }
                        else { (u16::from(bytes[2] & 0xf8) << 8) | (u16::from(bytes[1] & 0xfc) << 3) | u16::from(bytes[0] >> 3) };
            changed |= value != *pixel;
            *pixel = value;
        }
        self.frames += 1;
        self.version += u64::from(changed);
    }
    fn display(&self) -> Option<(u32, u32, Vec<u16>, u64)> {
        if self.screen.is_empty() { return None; }
        // The ST7102 is mounted upside down. Expose the installed orientation;
        // the CST3530 coordinates already follow the board-facing axes.
        let pixels = if self.visible { self.screen.iter().rev().copied().collect() } else { vec![0; self.screen.len()] };
        Some((SIZE, SIZE, pixels, self.version))
    }
    fn display_frames(&self) -> u64 { self.frames }
    fn display_version(&self) -> u64 { self.version }
    fn report(&self) -> String {
        format!("[emu] Core P4X: DSI scans={} panel_ready={} visible={} software I2C transactions={} backlight PWM={:?}",
                self.frames, self.panel_ready(), self.visible, self.soft.transactions, self.ioe.borrow().pwm(BACKLIGHT_PWM))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn write(device: &mut Port, bytes: &[u8]) {
        assert!(device.start(false));
        for &byte in bytes { assert!(device.write(byte)); }
        device.stop();
    }

    #[test]
    fn cst3530_split_report_and_acknowledge() {
        let mut board = CoreP4x::new();
        let mut ioe = Port(board.ioe.clone());
        let mut touch = board.bus.iter().find(|(address, _)| *address == 0x58).unwrap().1.clone();
        assert!(!touch.start(false));
        write(&mut ioe, &[0x03, 0x80]);
        write(&mut ioe, &[0x05, 0x80]);
        assert!(board.contact(1, 0, 300, 479, true));
        assert!(board.contact(2, 1, 20, 30, true));
        assert!(!board.touch_irq);
        write(&mut touch, &[0xd0, 0x07, 0, 0]);
        assert!(touch.start(true));
        assert_eq!(std::array::from_fn::<_, 9, _>(|_| touch.read()), [0, 0, 0, 2, 44, 223, 1, 0x11, 0x10]);
        touch.stop();
        assert!(touch.start(true));
        assert_eq!(std::array::from_fn::<_, 5, _>(|_| touch.read()), [20, 30, 1, 0, 0x10]);
        touch.stop();
        assert!(board.contact(3, 1, 20, 30, false));
        write(&mut touch, &[0xd0, 0, 2, 0xab]);
        board.advance_to(1 + TOUCH_PULSE);
        assert!(board.touch_irq, "first pulse ends independently of ACK");
        board.advance_to(2 + TOUCH_PULSE);
        assert!(!board.touch_irq, "ACK of the old report must not consume the release");
        write(&mut touch, &[0xd0, 0x07, 0, 0]);
        assert!(touch.start(true));
        assert_eq!(std::array::from_fn::<_, 4, _>(|_| touch.read()), [0, 0, 0, 1]);
        touch.stop();
        write(&mut touch, &[0xd0, 0, 2, 0xab]);
        board.advance_to(2 + 2 * TOUCH_PULSE);
        assert!(board.touch_irq);
    }

    #[test]
    fn indexed_contact_command_validates_and_releases_slots() {
        let mut board = CoreP4x::new();
        let mut ioe = Port(board.ioe.clone());
        write(&mut ioe, &[0x03, 0x80]);
        write(&mut ioe, &[0x05, 0x80]);
        for args in [["5", "20", "30", "1"], ["-1", "20", "30", "1"],
                     ["4", "65536", "30", "1"], ["4", "20", "30", "true"]] {
            assert!(!board.board_command(1, "contact", &args));
        }
        assert_eq!(board.touch.borrow().points, [None; 5]);
        assert!(board.board_command(1, "contact", &["4", "20", "30", "1"]));
        assert!(board.board_command(2, "contact", &["0", "10", "15", "1"]));
        assert!(board.board_command(3, "contact", &["4", "20", "30", "0"]));
        assert_eq!(board.touch.borrow().points, [Some((10, 15)), None, None, None, None]);
        write(&mut ioe, &[0x03, 0]);
        board.advance_to(4);
        assert_eq!(board.touch.borrow().points, [None; 5]);
    }

    #[test]
    fn cst3530_reset_discards_split_report() {
        let mut board = CoreP4x::new();
        let mut ioe = Port(board.ioe.clone());
        let mut touch = Port(board.cst.clone());
        write(&mut ioe, &[0x03, 0x80]);
        write(&mut ioe, &[0x05, 0x80]);
        for id in 0..5 { assert!(board.contact(1, id, 20, 30, true)); }
        write(&mut touch, &[0xd0, 0x07, 0, 0]);
        assert!(touch.start(true));
        assert_eq!(std::array::from_fn::<_, 9, _>(|_| touch.read()), [0, 0, 0, 5, 20, 30, 1, 0, 0x10]);
        touch.stop();

        write(&mut ioe, &[0x03, 0]);
        board.advance_to(2);
        assert!(!touch.start(true));
        assert!(board.touch_irq);
        assert_eq!(board.next_deadline(), None);
        write(&mut ioe, &[0x03, 0x80]);
        assert!(touch.start(true));
        assert_eq!(std::array::from_fn::<_, 25, _>(|_| touch.read()), [0; 25]);
        assert_eq!(board.cst.borrow().report_sequence, 0);
        assert_eq!(board.cst.borrow().offset, 25);
    }

    #[test]
    fn cst3530_deadlines_with_both_harts_in_wfi() {
        use crate::soc::{machine_rev, RevGe3, RESET_VECTOR};
        use esp_soc::SocBus;

        let board = CoreP4x::new();
        let mut ioe = Port(board.ioe.clone());
        let mut touch = Port(board.cst.clone());
        write(&mut ioe, &[0x03, 0x80]);
        write(&mut ioe, &[0x05, 0x80]);

        let mut m = machine_rev::<RevGe3>([0; 6], 0x1000);
        m.bus.board = Box::new(board);
        m.bus.attach_board_devices();
        m.bus.load_bytes(RESET_VECTOR, &0x1050_0073u32.to_le_bytes()).unwrap(); // wfi
        let clk = m.bus.periph.read32(0x500e_6014);
        m.bus.periph.write32(0x500e_6014, clk | 1 << 4);
        m.bus.periph.write32(0x500e_60c0, 0);

        m.max_cycles = 100;
        m.run(u64::MAX);
        assert!(m.cores.iter().all(|core| core.waiting));
        assert!(m.cores.iter().all(|core| core.pc == RESET_VECTOR + 4));

        let press = m.bus.cycles();
        m.bus.board().touch_at(press, 20, 30, true);
        write(&mut touch, &[0xd0, 0x07, 0, 0]);
        write(&mut touch, &[0xd0, 0, 2, 0xab]);
        assert_eq!(m.bus.next_deadline(), Some(TOUCH_PULSE));
        m.max_cycles = press + TOUCH_PULSE;
        m.run(u64::MAX);
        assert!(m.bus.periph.gpio.g.level(TOUCH_IRQ));

        let now = m.bus.cycles();
        m.bus.board().touch_at(now, 40, 50, true);
        // GPIO_PIN1: falling edge (INT_TYPE=2), interrupt 0 enabled.
        m.bus.periph.gpio.g.write(0x78, (2 << 7) | (1 << 13));
        let due = press + TOUCH_MOVE_GRACE;
        assert_eq!(m.bus.next_deadline(), Some(due - now));
        m.max_cycles = due - 1;
        m.run(u64::MAX);
        assert!(!m.bus.periph.gpio.g.irq());
        m.max_cycles = due;
        m.run(u64::MAX);
        assert!(m.bus.periph.gpio.g.irq());
        assert!(!m.bus.periph.gpio.g.level(TOUCH_IRQ));
        assert_eq!(m.bus.next_deadline(), Some(TOUCH_PULSE));
        m.max_cycles = due + TOUCH_PULSE - 1;
        m.run(u64::MAX);
        assert!(!m.bus.periph.gpio.g.level(TOUCH_IRQ));
        m.max_cycles += 1;
        m.run(u64::MAX);
        assert!(m.bus.periph.gpio.g.level(TOUCH_IRQ));
        assert!(m.cores.iter().all(|core| core.pc == RESET_VECTOR + 4));
    }

    #[test]
    fn st7102_scanout_requires_power_reset_and_backlight() {
        let mut board = CoreP4x::new();
        let mut ioe = Port(board.ioe.clone());
        write(&mut ioe, &[0x14, 0x3c]); // reset stays open-drain with pull-up
        write(&mut ioe, &[0x04, 0x07]);
        write(&mut ioe, &[0x06, 0x07]);
        board.dsi_write(0, 0x05, &[0x11]);
        board.dsi_write(0, 0x05, &[0x29]);
        assert_eq!(board.dsi_read(0, 0x06, &[0x0a], 1), [0x1c]);
        let mut frame = vec![0; 480 * 480 * 2];
        let end = frame.len();
        frame[end - 2..].copy_from_slice(&[0x1f, 0]);
        board.dsi_frame(480, 480, 2, &frame);
        assert_eq!(board.display().unwrap().2[0], 0);
        write(&mut ioe, &[0x25, 0xe8, 0x03]);
        write(&mut ioe, &[0x1b, 0xff, 0x8f]);
        board.advance_to(1);
        assert_eq!(board.display().unwrap().2[0], 0x001f);
        write(&mut ioe, &[0x06, 0x03]);
        board.advance_to(2);
        assert_eq!(board.display().unwrap().2[0], 0);
    }
}
