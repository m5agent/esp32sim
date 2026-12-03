//! Chain Captain C160 Chain UART and active-low button wiring.
use std::{cell::{Cell, RefCell}, collections::VecDeque, rc::Rc, sync::Arc};

use esp_periph::i2c::{I2cDevice, m5::{M5ioe1, M5pm1}};

use esp_soc::{
    board::{BoardEdge, BoardModel, I2sCodecs, SpiPins, VirtualCycle},
    devices::{Bmi270, DcsPanel, chain::{ChainBus, ChainInput}, es8311::Es8311,
        imu_motion::ImuMotion, rx8130::Rx8130},
    pins::PinRoutes,
    uart::{UartInput, UartRoute},
};

use crate::periph::CPU_HZ;
use super::{i2c_wiring::I2cWiring, pm1_wiring::{Pm1Wiring, imu_sample}, spi_lcd::{LcdPins, SpiLcd}};

const BAUD: u32 = 115_200;
const CHAR_CYCLES: u64 = (CPU_HZ * 10).div_ceil(BAUD as u64);
const TX: u8 = 18;
const RX: u8 = 17;

const TFT_RESET: u16 = 1 << 0;
const BOOST: u16 = 1 << 3;
const AUDIO: u16 = 1 << 4;
const TFT_POWER: u16 = 1 << 11;

pub struct ChainCaptain {
    lcd: SpiLcd,
    lcd_active: bool,
    power: Pm1Wiring,
    ioe: Rc<RefCell<M5ioe1>>,
    outputs: Rc<Cell<u16>>,
    bus: I2cWiring,
    imu: Rc<RefCell<Bmi270>>,
    rtc: Rc<RefCell<Rx8130>>,
    codec: Es8311,
    chain: ChainBus,
    replies: VecDeque<(VirtualCycle, u8)>,
}

impl ChainCaptain {
    pub fn new() -> Self {
        let power = Pm1Wiring::new(2);
        let outputs = Rc::new(Cell::new(0));
        let ioe = Rc::new(RefCell::new(
            M5ioe1::new(Default::default(), 0).with_revision(b'W').with_outputs(outputs.clone()),
        ));
        let rtc = Rc::new(RefCell::new(Rx8130::new(CPU_HZ)));
        let imu = Rc::new(RefCell::new(Bmi270::new(Arc::new(ImuMotion::default()), CPU_HZ)));
        let codec = Es8311::new();
        let bus = I2cWiring::new((3, 2), vec![
            (M5pm1::ADDRESS, power.pmic.clone()),
            (0x4f, ioe.clone()),
            (Rx8130::ADDRESS, rtc.clone()),
            (0x68, imu.clone()),
            (Es8311::ADDRESS, Rc::new(RefCell::new(codec.i2c_port()))),
        ]);
        let pins = LcdPins { clk: 15, data: 16, dc: 46, cs: 45, rst: 63 };
        Self {
            lcd: SpiLcd::new(pins, DcsPanel::new(240, 320), [0x98, 0x53, 0]),
            lcd_active: false, power, ioe, outputs, bus, imu, rtc, codec,
            chain: ChainBus::new(vec![
                ChainInput::Encoder { count: 0, delta: 0, button: 0 },
                ChainInput::Joystick { x: 32768, y: 32768, button: 0 },
                ChainInput::Key(0),
                ChainInput::Angle(0),
                ChainInput::ToF(0),
            ]),
            replies: VecDeque::new(),
        }
    }
    fn sync_display(&mut self) {
        let enabled = self.power.powered() && self.outputs.get() & (TFT_RESET | TFT_POWER) == TFT_RESET | TFT_POWER;
        if self.lcd_active && !enabled { self.lcd.power_loss(); }
        self.lcd_active = enabled;
        self.lcd.set_backlight(enabled && self.ioe.borrow().pwm(2).is_some());
    }

    fn chain_powered(&self) -> bool {
        self.power.powered() && self.outputs.get() & BOOST != 0 && self.power.pmic.borrow().driven_high() & 8 != 0
    }
}

impl BoardModel for ChainCaptain {
    fn name(&self) -> &'static str { "m5stack-chain-captain" }
    fn uses_uart_pins(&self) -> bool { true }

    fn observes_gpio_pads(&self) -> bool { true }
    fn gpio_waveform_at(&mut self, cycle: VirtualCycle, routes: PinRoutes<'_>) {
        self.bus.sync(cycle, &routes);
        self.sync_display();
        if self.lcd_active { self.lcd.routes(cycle, &routes); }
    }
    fn uses_spi_pins(&self) -> bool { true }
    fn spi_transfer_pins(&mut self, host: u8, pins: SpiPins, tx: &[u8], rx_len: usize) -> Vec<u8> {
        self.sync_display();
        if self.lcd_active { self.lcd.transfer(host, pins, tx, rx_len) } else { vec![0xff; rx_len] }
    }
    fn i2c_devices(&mut self) -> Vec<(u8, u8, Box<dyn I2cDevice>)> { self.bus.ports() }
    fn take_edges(&mut self) -> Vec<BoardEdge> {
        let mut edges = self.bus.edges();
        edges.extend(self.lcd.edges());
        edges
    }
    fn released_inputs(&mut self) -> Vec<u8> { self.lcd.released().into_iter().collect() }
    fn display(&self) -> Option<(u32, u32, Vec<u16>, u64)> {
        let frame = if self.lcd_active && self.lcd.visible() {
            self.lcd.lcd.gram[..240 * 240].iter().rev().map(|&pixel| {
                if self.lcd.lcd.inverted { !pixel } else { pixel }
            }).collect()
        } else { vec![0; 240 * 240] };
        Some((240, 240, frame, self.lcd.version()))
    }
    fn service_state(&self) -> Vec<(&'static str, esp_soc::json::Json)> {
        use esp_soc::json::Json;
        let ioe = self.ioe.borrow();
        let duty = |channel| Json::Int(ioe.pwm(channel).map_or(0, |(_, duty)| i64::from(duty)));
        vec![
            ("/board/pmic", self.power.service_state(None)),
            ("/board/chain", Json::object([
                ("powered", Json::Bool(self.chain_powered())),
                ("enumerations", Json::Int(self.chain.enumerations() as i64)),
                ("type-reads", Json::Int(self.chain.type_reads() as i64)),
                ("encoder-reads", Json::Int(self.chain.encoder_reads() as i64)),
            ])),
            ("/board/rgb", Json::object([("red", duty(3)), ("green", duty(1)), ("blue", duty(0))])),
        ]
    }
    fn display_version(&self) -> u64 { self.lcd.version() }
    fn display_frames(&self) -> u64 { self.lcd.lcd.frames }
    fn i2s_codecs(&self) -> Option<I2sCodecs> {
        let mut codec = self.codec.i2s_codecs(0, 0, 38, 41, 42, 39);
        codec.mck = Some(40);
        if self.outputs.get() & AUDIO == 0 { codec.speaker_gain = 0.0; }
        Some(codec)
    }
    fn soc_powered(&self) -> Option<bool> { Some(self.power.powered()) }
    fn advance_to(&mut self, cycle: VirtualCycle) {
        self.imu.borrow_mut().advance_motion(cycle);
        let mut rtc = self.rtc.borrow_mut();
        rtc.advance(cycle);
        let mut pmic = self.power.pmic.borrow_mut();
        pmic.advance(cycle);
        pmic.gpio_input(2, !rtc.irq());
        drop(rtc);
        drop(pmic);
        self.sync_display();
        if !self.chain_powered() {
            self.replies.clear();
            self.chain.reset_receiver();
        }
    }

    fn uart_tx(&mut self, cycle: VirtualCycle, route: UartRoute, byte: u8) {
        if !self.chain_powered() || !route.transmits_on(TX) || !route.matches_baud(BAUD) { return; }
        if let Some(reply) = self.chain.transmit(byte) {
            let mut ready = self.replies.back().map_or(cycle, |entry| entry.0.max(cycle));
            for byte in reply {
                ready = ready.saturating_add(CHAR_CYCLES);
                self.replies.push_back((ready, byte));
            }
        }
    }

    fn uart_rx(&mut self, cycle: VirtualCycle) -> Vec<UartInput> {
        let mut bytes = Vec::new();
        while self.replies.front().is_some_and(|(ready, _)| *ready <= cycle) {
            if let Some((_, byte)) = self.replies.pop_front() { bytes.push(byte); }
        }
        if bytes.is_empty() { Vec::new() } else { vec![UartInput::new(RX, BAUD, bytes)] }
    }

    fn next_deadline(&self) -> Option<VirtualCycle> { self.replies.front().map(|entry| entry.0) }

    fn input_levels(&self) -> Vec<(u8, bool)> { [(1, true), (4, true), (5, true)].into_iter().chain(self.bus.levels()).collect() }

    fn named_pin(&self, name: &str) -> Option<u8> {
        match name {
            "a" | "btn_a" | "btnA" => Some(1),
            "b" | "btn_b" | "btnB" => Some(4),
            "c" | "btn_c" | "btnC" => Some(5),
            _ => None,
        }
    }

    fn accepts_command(&self, verb: &str) -> bool { verb == "chain-input" || verb == "imu" || Pm1Wiring::accepts(verb) }

    fn board_command(&mut self, _: VirtualCycle, verb: &str, args: &[&str]) -> bool {
        if verb == "imu" { return imu_sample(&mut self.imu.borrow_mut(), args); }
        if Pm1Wiring::accepts(verb) { return self.power.command(verb, args); }
        let ("chain-input", [index, values @ ..]) = (verb, args) else { return false };
        let Ok(index) = index.parse() else { return false };
        let input = match values {
            ["encoder", count, delta, button] => {
                let (Ok(count), Ok(delta), Ok(button)) = (count.parse(), delta.parse(), button.parse()) else { return false };
                ChainInput::Encoder { count, delta, button }
            }
            ["joystick", x, y, button] => {
                let (Ok(x), Ok(y), Ok(button)) = (x.parse(), y.parse(), button.parse()) else { return false };
                ChainInput::Joystick { x, y, button }
            }
            ["key", button] => {
                let Ok(button) = button.parse() else { return false };
                ChainInput::Key(button)
            }
            ["angle", value] => {
                let Ok(value @ 0..=4095) = value.parse() else { return false };
                ChainInput::Angle(value)
            }
            ["tof", mm] => {
                let Ok(mm) = mm.parse() else { return false };
                ChainInput::ToF(mm)
            }
            _ => return false,
        };
        self.chain.inject(index, input)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chain_reply_uses_captain_uart_route_and_virtual_time() {
        let mut board = ChainCaptain::new();
        let request = [0xaa, 0x55, 4, 0, 0xff, 0xfe, 0, 0xfd, 0x55, 0xaa];
        let wrong = UartRoute::new(1, 1 << 6, Some(RX), Some(BAUD));
        for byte in request { board.uart_tx(0, wrong, byte); }
        assert_eq!(board.next_deadline(), None);

        board.outputs.set(BOOST);
        let mut pmic = board.power.pmic.borrow_mut();
        // PM1 GPIO3 output mode and output latch, exercised in the PM1 tests.
        for (register, value) in [(0x10, 8), (0x11, 8), (0x13, 0)] {
            pmic.start(false);
            pmic.write(register);
            pmic.write(value);
        }
        drop(pmic);
        let route = UartRoute::new(2, 1 << TX, Some(RX), Some(BAUD));
        for byte in request { board.uart_tx(0, route, byte); }
        assert!(board.uart_rx(CHAR_CYCLES - 1).is_empty());
        let reply = board.uart_rx(CHAR_CYCLES * 10);
        assert_eq!(reply.len(), 1);
        assert_eq!(reply[0].pin, RX);
        assert_eq!(reply[0].baud, BAUD);
        assert_eq!(reply[0].data, [0xaa, 0x55, 4, 0, 0xff, 0xfe, 5, 2, 0x55, 0xaa]);
        assert_eq!(board.next_deadline(), None);
    }
}
