//! PaperDIY K159-B and PaperS3 C139. Wiring from the schematics and the
//! M5GFX 28d47949 board descriptions. Display source: M5GFX Bus_EPD.inl.

use std::{cell::{Cell, RefCell}, collections::VecDeque, rc::Rc, sync::{Arc, Mutex}};
use esp_periph::{i2c::{I2cDevice, m5::{M5pm1, M5pm1State}}, sdmmc::{SdCard, SpiSdCard}};
use esp_soc::{
    board::{BoardEdge, BoardModel, LcdI80Pins, LcdRgbLevels, LcdRgbPins, SpiPins, VirtualCycle},
    devices::{bm8563::Bm8563, bmi270::Bmi270, et047tc1::Et047tc1,
              gt911::{Gt911, TouchState}, imu_motion::ImuMotion},
};
use super::paper_i2c::PaperI2c;
use crate::periph::CPU_HZ;

const DATA: [u8; 8] = [6, 14, 7, 12, 9, 11, 8, 10];
const BOOST: u64 = 1 << 46;
const OE: u64 = 1 << 45;
const SPV: u64 = 1 << 17;
const SPH: u64 = 1 << 13;
const CKV: u64 = 1 << 18;
const LE: u64 = 1 << 15;
// Includes guest-side waveform preparation between the erase and draw scans.
// The driver's explicit inter-pass wait is 230 us.
const PANEL_IDLE_CYCLES: VirtualCycle = CPU_HZ / 10;
const PANEL_TERMINAL_CYCLES: VirtualCycle = CPU_HZ * 3 / 1000;
const PANEL_MAX_LATENCY_CYCLES: VirtualCycle = CPU_HZ / 4;
const SD: SpiPins = SpiPins { sclk: 1 << 39, mosi: 1 << 38, miso: Some(40), cs: 1 << 47 };

struct Clock(Rc<RefCell<Bm8563>>);
impl I2cDevice for Clock {
    fn start(&mut self, read: bool) -> bool { self.0.borrow_mut().start(read) }
    fn write(&mut self, byte: u8) -> bool { self.0.borrow_mut().write(byte) }
    fn read(&mut self) -> u8 { self.0.borrow_mut().read() }
}

#[derive(Default)]
struct RgbGate {
    clocks: VecDeque<VirtualCycle>,
    armed: bool,
    latch_high: bool,
    source_enabled: bool,
    staged: bool,
}

pub struct PaperParallel {
    diy: bool,
    i2c: PaperI2c,
    panel: Et047tc1,
    pmic: Arc<Mutex<M5pm1State>>,
    touch: Arc<Mutex<TouchState>>,
    touch_pending: Rc<Cell<bool>>,
    touch_high: bool,
    rtc: Rc<RefCell<Bm8563>>,
    imu: Arc<ImuMotion>,
    sd: Option<Box<SpiSdCard>>,
    cycle: VirtualCycle,
    output: u64,
    sd_selected: bool,
    panel_on: bool,
    rgb_gate: RgbGate,
    padded_rows: u8,
    row_latched: bool,
    panel_dwell: Option<VirtualCycle>,
    panel_idle: Option<VirtualCycle>,
    panel_terminal: Option<VirtualCycle>,
    panel_last_publish: Option<VirtualCycle>,
    panel_max_gap: VirtualCycle,
    edges: Vec<BoardEdge>,
}

impl PaperParallel {
    pub fn new(diy: bool) -> Self {
        Self {
            diy, i2c: PaperI2c::new((41, 42)), panel: Default::default(),
            pmic: Default::default(), touch: Default::default(),
            touch_pending: Default::default(), touch_high: true,
            rtc: Rc::new(RefCell::new(Bm8563::new(CPU_HZ))),
            imu: Default::default(), sd: None, cycle: 0, output: 0,
            sd_selected: false, panel_on: false, rgb_gate: Default::default(), padded_rows: 0, row_latched: false, panel_dwell: None, panel_idle: None, panel_terminal: None, panel_last_publish: None, panel_max_gap: 0, edges: Vec::new(),
        }
    }

    fn sync_panel_power(&mut self) {
        let power = if self.diy {
            let pmic = self.pmic.lock().unwrap();
            !pmic.power_off_requested && pmic.driven_high & 4 != 0
        } else {
            self.output & OE != 0
        };
        let on = power && self.output & BOOST != 0;
        if self.panel_on && !on {
            self.reset_rgb_gate();
            self.panel_dwell = None;
            self.clear_panel_publication();
            let version = self.panel.version;
            self.panel.power_off();
            if self.panel.version != version { self.panel_last_publish = Some(self.cycle); }
        }
        self.panel_on = on;
    }

    fn reset_rgb_gate(&mut self) {
        if self.rgb_gate.staged { self.panel.shift(&[]); }
        self.rgb_gate.clocks.clear();
        self.rgb_gate.armed = false;
        self.rgb_gate.staged = false;
    }

    fn latch_panel_at(&mut self, cycle: VirtualCycle) {
        self.panel_dwell = None;
        let discharge = self.panel.pipeline_discharge_id();
        let version = self.panel.version;
        self.panel.latch();
        self.row_latched = true;
        self.arm_panel_idle(cycle);
        self.notice_panel_discharge(discharge, cycle, true);
        if self.panel.version != version { self.panel_last_publish = Some(cycle); }
    }

    fn gate_clock_rise(&mut self, cycle: VirtualCycle) {
        if !self.panel_on { return; }
        if self.output & SPV == 0 {
            self.rgb_gate.armed = true;
        } else if self.rgb_gate.armed {
            // A few gate clocks precede DE and follow the last physical row.
            // Two queued edges suffice to detect an extra step between latches.
            if self.rgb_gate.clocks.len() == 2 { self.rgb_gate.clocks.pop_front(); }
            self.rgb_gate.clocks.push_back(cycle);
        }
    }

    fn clear_panel_publication(&mut self) {
        self.panel_idle = None;
        self.panel_terminal = None;
    }

    fn arm_panel_idle(&mut self, cycle: VirtualCycle) {
        if !self.panel.pipeline_has_activity() { return; }
        self.panel_idle = Some(cycle.saturating_add(PANEL_IDLE_CYCLES));
        self.panel_last_publish.get_or_insert(cycle);
    }

    fn notice_panel_discharge(&mut self, id: u64, cycle: VirtualCycle, allow_terminal: bool) {
        if self.panel.pipeline_discharge_id() == id { return; }
        self.arm_panel_idle(cycle);
        if allow_terminal && self.panel.pipeline_terminal_candidate() {
            self.panel_terminal = Some(cycle.saturating_add(PANEL_TERMINAL_CYCLES));
        }
        self.publish_if_overdue(self.cycle);
    }

    fn publication_deadline(&self) -> Option<VirtualCycle> {
        self.panel_last_publish.filter(|_| self.panel.pipeline_candidate_pending())
            .map(|last| last.saturating_add(PANEL_MAX_LATENCY_CYCLES))
    }

    fn publish_if_overdue(&mut self, cycle: VirtualCycle) {
        if self.publication_deadline().is_some_and(|deadline| cycle >= deadline) {
            self.publish_panel_candidate(cycle);
        }
    }

    fn publish_panel_candidate(&mut self, cycle: VirtualCycle) {
        let version = self.panel.version;
        self.panel.publish_pipeline_candidate();
        if self.panel.version != version { self.panel_last_publish = Some(cycle); }
    }

    fn sync_touch_irq(&mut self) {
        let high = !self.touch_pending.get();
        if high != self.touch_high {
            self.touch_high = high;
            self.edges.push(BoardEdge { cycle: self.cycle, pin: 48, level: high });
        }
    }
}

impl BoardModel for PaperParallel {
    fn name(&self) -> &'static str { if self.diy { "m5stack-paperdiy" } else { "m5stack-papers3" } }

    fn i2s_buzzer_pin(&self) -> Option<u8> { (!self.diy).then_some(21) }
    fn i2s_buzzer_packed_stereo(&self) -> bool { !self.diy }

    fn i2c_devices(&mut self) -> Vec<(u8, u8, Box<dyn I2cDevice>)> {
        self.i2c.reset();
        if self.diy {
            self.output = 0;
            self.panel_on = false;
            self.i2c.attach(M5pm1::ADDRESS, M5pm1::with_power_timer(self.pmic.clone(), CPU_HZ));
        } else {
            self.i2c.attach(0x51, Clock(self.rtc.clone()));
            self.i2c.attach(0x5d, Gt911::new(self.touch.clone(), 540, 960).with_pending(self.touch_pending.clone()));
            self.i2c.attach(0x68, Bmi270::new(self.imu.clone(), CPU_HZ));
        }
        self.i2c.controller_devices()
    }

    fn gpio_output_at(&mut self, cycle: VirtualCycle, _changes: &[(u8, bool)], enabled: u64, output: u64) {
        self.cycle = cycle;
        let previous = std::mem::replace(&mut self.output, enabled & output);
        self.i2c.drive(cycle, enabled, output, &mut self.edges);
        let selected = enabled & !output & SD.cs != 0;
        if self.sd_selected && !selected {
            if let Some(card) = &mut self.sd { card.deselect(); }
        }
        self.sd_selected = selected;
        self.sync_panel_power();
        if self.panel_on && previous & SPV != 0 && self.output & SPV == 0 {
            self.panel_dwell = None;
            self.panel_terminal = None;
            self.padded_rows = 0;
            self.reset_rgb_gate();
            self.row_latched = true;
            // Measure the previous row before completing an inferred
            // discharge. That completion can re-arm the idle timer.
            if let Some(deadline) = self.panel_idle {
                let last_row = deadline.saturating_sub(PANEL_IDLE_CYCLES);
                self.panel_max_gap = self.panel_max_gap.max(cycle.saturating_sub(last_row));
                self.panel_idle = Some(cycle.saturating_add(PANEL_IDLE_CYCLES));
            }
            let discharge = self.panel.pipeline_discharge_id();
            self.panel.start_scan();
            self.notice_panel_discharge(discharge, cycle, false);
        }
        if previous & CKV == 0 && self.output & CKV != 0 { self.gate_clock_rise(cycle); }
        if self.panel_on && previous & LE == 0 && self.output & LE != 0 {
            self.latch_panel_at(cycle);
        }
    }

    fn uses_lcd_rgb_pins(&self) -> bool { true }
    fn rmt_clock_pin(&self) -> Option<u8> { Some(18) }
    fn rmt_clock_rise(&mut self, cycle: VirtualCycle) { self.gate_clock_rise(cycle); }

    fn lcd_rgb_levels(&mut self, cycle: VirtualCycle, pins: &LcdRgbPins, levels: LcdRgbLevels) {
        // HSYNC drives XLE; the positive edge latches the *previous* DE interval.
        self.rgb_gate.source_enabled = pins.de & SPH != 0 && !levels.de;
        let high = pins.hsync & LE != 0 && levels.hsync;
        let rising = !std::mem::replace(&mut self.rgb_gate.latch_high, high) && high;
        if !rising || !self.panel_on || !self.rgb_gate.armed { return; }
        let mut clocks = 0;
        while self.rgb_gate.clocks.front().is_some_and(|&edge| edge <= cycle) {
            self.rgb_gate.clocks.pop_front();
            clocks += 1;
        }
        if self.rgb_gate.staged {
            if clocks == 1 {
                self.latch_panel_at(cycle);
                self.rgb_gate.staged = false;
            } else {
                self.reset_rgb_gate();
            }
        }
    }

    fn lcd_rgb_line(&mut self, _cycle: VirtualCycle, pins: &LcdRgbPins, width: u8, samples: &[u8]) {
        if !self.panel_on || !self.rgb_gate.armed || self.output & SPV == 0 { return; }
        if width != 8 || pins.pclk & (1 << 16) == 0 || !self.rgb_gate.source_enabled || pins.hsync & LE == 0
            || !matches!(samples.len(), 240 | 241) || self.rgb_gate.staged
        {
            self.reset_rgb_gate();
            return;
        }

        // EPDiy init_bus_gpio uses the upper 8 matrix selectors on S3 RGB,
        // while a conventional 8-bit RGB setup uses the low bank. Decode a
        // fully routed bank in physical pin order, including EPDiy's reversed
        // 2-bit lane pairs. The leading dummy sample is not source data.
        let mut source_bits = [0; 8];
        let wired = pins.data.as_chunks::<8>().0.iter().any(|bank| {
            DATA.iter().zip(&mut source_bits).all(|(&pin, bit)| {
                bank.iter().position(|&mask| mask & (1 << pin) != 0).is_some_and(|index| {
                    *bit = index;
                    true
                })
            })
        });
        if !wired {
            self.reset_rgb_gate();
            return;
        }
        let mut packed = [0; 240];
        let payload = &samples[samples.len() - packed.len()..];
        for (physical, &sample) in packed.iter_mut().zip(payload) {
            for (out_bit, &in_bit) in source_bits.iter().enumerate() {
                *physical |= ((sample >> in_bit) & 1) << out_bit;
            }
        }
        self.panel.enable_pipelined_scan();
        self.panel.shift(&packed);
        self.rgb_gate.staged = true;
    }

    fn lcd_i80_data(&mut self, pins: LcdI80Pins, bytes: &[u8]) {
        if self.panel_on && self.output & (LE | CKV) == CKV && pins.width == 8
            && pins.write & (1 << 16) != 0
            && (pins.select & SPH != 0 || (!self.diy && pins.dc & SPH != 0))
            && DATA.iter().enumerate().all(|(signal, pin)| pins.data[signal] & (1 << pin) != 0)
        {
            // A repeated padded DMA without LE replaces the staged source
            // row. It neither advances the scan nor restarts qualification.
            let row_latched = std::mem::take(&mut self.row_latched);
            self.panel.shift(bytes);
            // The FastEPD waveform sends 240 source bytes plus 16
            // padding bytes. Require matching DMA rows separated by LE;
            // SPV timing and steady-state LE/DMA ordering alone are shared
            // with the legacy path and can be stretched by guest scheduling.
            if bytes.len() == 256 {
                if row_latched { self.padded_rows = self.padded_rows.saturating_add(1); }
                if self.padded_rows >= 4 {
                    self.panel.enable_pipelined_scan();
                    self.arm_panel_idle(self.cycle);
                }
            } else {
                self.padded_rows = 0;
            }
            // Compatibility assumption pending a hardware last-row trace:
            // the last DMA row remains driven at SPV, rail loss, or dwell.
            // A normal LE edge cancels the deadline.
            if self.panel.has_pipeline_tail() {
                self.panel_dwell = Some(self.cycle.saturating_add(CPU_HZ / 500));
            }
        }
    }

    fn uses_spi_pins(&self) -> bool { true }
    fn has_spi_sd_slot(&self) -> bool { true }
    fn reset_spi_sd_observation(&mut self) {
        if let Some(card) = self.sd.as_deref_mut() { card.reset_observation(); }
    }
    fn spi_sd_state(&self) -> Option<esp_periph::sdmmc::SdMediaState> {
        self.sd.as_deref().map(SpiSdCard::media_state)
    }
    fn set_spi_sd_present(&mut self, cycle: VirtualCycle, present: bool) -> bool {
        let Some(card) = self.sd.as_deref_mut() else { return false };
        if self.diy && card.present() != present {
            self.edges.push(BoardEdge { cycle, pin: 48, level: !present });
        }
        card.set_present(present)
    }
    fn insert_spi_sd(&mut self, card: SdCard) {
        self.sd = Some(Box::new(SpiSdCard::new(card)));
        if self.diy { self.edges.push(BoardEdge { cycle: self.cycle, pin: 48, level: false }); }
    }
    fn spi_transfer_pins(&mut self, _host: u8, pins: SpiPins, tx: &[u8], rx_len: usize) -> Vec<u8> {
        let now_ns = (u128::from(self.cycle) * 1_000_000_000 / u128::from(CPU_HZ)) as u64;
        self.sd.as_mut().and_then(|card| pins.transfer_sd(SD, card, tx, rx_len, now_ns))
            .unwrap_or_else(|| vec![0xff; rx_len])
    }

    fn display(&self) -> Option<(u32, u32, Vec<u16>, u64)> {
        Some((Et047tc1::WIDTH, Et047tc1::HEIGHT, self.panel.frame.clone(), self.panel.version))
    }
    fn display_version(&self) -> u64 { self.panel.version }
    fn display_frames(&self) -> u64 { self.panel.frames }

    fn input_levels(&self) -> Vec<(u8, bool)> {
        let mut levels = self.i2c.levels().to_vec();
        if self.diy { levels.extend([(3, true), (4, true), (48, !self.sd.as_deref().is_some_and(SpiSdCard::present))]); }
        else { levels.extend([(4, true), (48, self.touch_high)]); }
        levels
    }
    fn default_analog_inputs(&self) -> &'static [(u8, f32)] {
        if self.diy { &[] } else { &[(3, 2.0)] }
    }
    fn named_pin(&self, name: &str) -> Option<u8> {
        match (self.diy, name) {
            (true, "a" | "btn_a" | "button-a") => Some(4),
            (true, "b" | "btn_b" | "button-b") => Some(3),
            _ => None,
        }
    }
    fn touch(&mut self, x: u16, y: u16, down: bool) {
        if !self.diy {
            self.touch.lock().unwrap().update(x.min(539), y.min(959), down);
            self.touch_pending.set(true);
            self.sync_touch_irq();
        }
    }
    fn touch_irq(&self) -> Option<(u8, bool)> { (!self.diy).then_some((48, self.touch_high)) }
    fn set_imu_motion(&mut self, mode: u32) -> bool {
        if self.diy { return false; }
        self.imu.mode.store(mode, std::sync::atomic::Ordering::Relaxed);
        true
    }
    fn take_edges(&mut self) -> Vec<BoardEdge> { std::mem::take(&mut self.edges) }
    fn soc_powered(&self) -> Option<bool> {
        self.diy.then(|| !self.pmic.lock().unwrap().power_off_requested)
    }
    fn next_deadline(&self) -> Option<VirtualCycle> {
        let pmic = self.diy.then(|| self.pmic.lock().unwrap().power_deadline()).flatten();
        [self.panel_dwell, self.panel_idle, self.panel_terminal, self.publication_deadline(), pmic]
            .into_iter().flatten().min()
    }
    fn advance_to(&mut self, cycle: VirtualCycle) {
        self.cycle = cycle;
        if self.diy {
            self.pmic.lock().unwrap().advance_power_timer(cycle);
            self.sync_panel_power();
        }
        if let Some(deadline) = self.panel_dwell.filter(|&deadline| cycle >= deadline) {
            self.panel_dwell = None;
            let discharge = self.panel.pipeline_discharge_id();
            self.panel.finish_pipeline_scan();
            self.notice_panel_discharge(discharge, deadline.saturating_sub(CPU_HZ / 500), true);
        }
        if self.panel_terminal.is_some_and(|deadline| cycle >= deadline) {
            self.panel_terminal = None;
            self.publish_panel_candidate(cycle);
        }
        self.publish_if_overdue(cycle);
        if self.panel_idle.is_some_and(|deadline| cycle >= deadline) {
            self.panel_idle = None;
            let version = self.panel.version;
            self.panel.settle_pipeline_refresh();
            if self.panel.version != version { self.panel_last_publish = Some(cycle); }
        }
        if !self.diy {
            self.imu.cycle.store(cycle, std::sync::atomic::Ordering::Relaxed);
            self.rtc.borrow_mut().advance_to(cycle);
            self.sync_touch_irq();
        }
    }
    fn service_state(&self) -> Vec<(&'static str, esp_soc::json::Json)> {
        use esp_soc::json::Json;
        vec![("panel/controller", Json::object([
            ("scan-frames", Json::counter(self.panel.scans)),
            ("completed-refreshes", Json::counter(self.panel.frames)),
            ("latched-lines", Json::counter(self.panel.latched_lines)),
            ("max-intra-burst-gap-us", Json::counter(self.panel_max_gap / (CPU_HZ / 1_000_000))),
        ]))]
    }

    fn report(&self) -> String {
        format!("[{}] ET047TC1 scans={} refreshes={} powered={} soft-i2c={}",
            self.name(), self.panel.scans, self.panel.frames, self.panel_on, self.i2c.transactions())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn drive(board: &mut PaperParallel, cycle: VirtualCycle, pins: u64) {
        board.gpio_output_at(cycle, &[], u64::MAX, pins);
    }

    fn scan(board: &mut PaperParallel, setup_us: u64, cycle: VirtualCycle, last_row: u8) -> VirtualCycle {
        let power = OE | BOOST;
        drive(board, cycle, power | SPV | CKV);
        drive(board, cycle + 1, power | CKV);
        let setup = setup_us * (CPU_HZ / 1_000_000);
        drive(board, cycle + 1 + setup, power);
        let mut time = cycle + setup + 2;
        drive(board, time, power | CKV);
        drive(board, time + 1, power | SPV | CKV);
        for _ in 0..2 {
            drive(board, time + 2, power | SPV);
            drive(board, time + 3, power | SPV | CKV);
            time += 2;
        }
        time += 4;
        let pins = LcdI80Pins {
            data: std::array::from_fn(|i| DATA.get(i).map_or(0, |pin| 1 << pin)),
            write: 1 << 16, select: SPH, dc: 0, width: 8,
        };
        for row in 0..540 {
            drive(board, time, power | SPV | CKV);
            let mut data = [0; 256];
            if row == 539 { data[..240].fill(last_row); }
            let len = if setup_us == 10 { 256 } else { 248 };
            board.lcd_i80_data(pins, &data[..len]);
            time += 1;
            if row != 539 {
                drive(board, time, power | SPV);
                drive(board, time + 1, power | SPV | LE);
                drive(board, time + 2, power | SPV);
                time += 3;
            }
        }
        time
    }

    #[test]
    fn delayed_legacy_final_latch_remains_pending() {
        let mut board = PaperParallel::new(false);
        let end = scan(&mut board, 1, 0, 0x55);
        assert_eq!(board.next_deadline(), None);
        let late = end + CPU_HZ / 100;
        board.advance_to(late);
        assert_eq!(board.panel.scans, 0);
        drive(&mut board, late, OE | BOOST | SPV);
        drive(&mut board, late + 1, OE | BOOST | SPV | LE);
        assert_eq!(board.panel.latched_lines, 540);
        assert_eq!(board.panel.scans, 1);
        assert_eq!(board.panel.version, 0);
        drive(&mut board, late + 2, 0);
        assert_eq!(board.panel.frame[0], 0);
    }

    #[test]
    fn pipelined_last_row_reaches_the_frame_through_board_dwell() {
        for diy in [false, true] {
            let mut board = PaperParallel::new(diy);
            if diy { board.pmic.lock().unwrap().driven_high = 4; }
            let end = scan(&mut board, 10, 0, 0x55);
            let dwell = board.next_deadline().expect("pipelined final row dwell");
            board.advance_to(dwell);
            assert_eq!(board.panel.latched_lines, 539);
            assert_eq!(board.panel.scans, 1);
            assert_eq!(board.panel.version, 0);
            scan(&mut board, 10, dwell.max(end) + 1, 0);
            board.advance_to(board.next_deadline().expect("neutral final row dwell"));
            assert_eq!(board.panel.version, 0);
            board.advance_to(board.next_deadline().expect("refresh idle deadline"));
            assert_eq!(board.panel.latched_lines, 1078);
            assert_eq!(board.panel.version, 1);
            assert_eq!(board.panel.frame[0], 0xad55);
            assert_eq!(board.panel.frame[1], 0xffff);
        }
    }
    #[test]
    fn legacy_preamble_jitter_can_steal_delayed_final_le() {
        let mut board = PaperParallel::new(false);
        let end = scan(&mut board, 6, 0, 0x55);
        let late = end + CPU_HZ / 100;
        board.advance_to(late);
        let scans_before_le = board.panel.scans;
        drive(&mut board, late, OE | BOOST | SPV);
        drive(&mut board, late + 1, OE | BOOST | SPV | LE);
        drive(&mut board, late + 2, 0);
        assert_eq!((scans_before_le, board.panel.latched_lines, board.panel.frame[0]), (0, 540, 0));
    }

}

#[cfg(test)]
#[path = "paper_parallel/review/board-audit.rs"]
mod review_board_audit;
#[cfg(test)]
#[path = "paper_parallel/review/smooth-audit.rs"]
mod review_smooth_audit;
