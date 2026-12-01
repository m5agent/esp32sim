//! M5Stack CoreS3 (K128): ESP32-S3 with 16 MB flash and 8 MB PSRAM, an ILI9342C 320x240 IPS
//! panel on SPI2 and a shared internal I2C bus carrying the power, IO, touch and sensor chips.
//!
//! Wiring, from M5GFX 0.3.0 `board_detect/m5/generated/esp32s3_board_data.hpp` (namespace
//! `cores3`) and M5Unified 0.3.0 `M5Unified.inl`:
//!
//! - LCD: SCLK 36, MOSI 37, CS 3 (software GPIO), D/C 35. GPIO 35 doubles as MISO: M5GFX's
//!   `Panel_M5StackCoreS3_T::cs_control` routes it to the GPIO output (D/C) while CS is low and
//!   releases it to FSPIQ while CS is high. LCD reset is AW9523 P1_1; backlight is AXP2101 DLDO1.
//! - microSD shares SCLK/MOSI/MISO with CS 4, powered by AXP2101 ALDO4. TF_SW -> AW9523 P0_4.
//! - Internal I2C: SDA 12, SCL 11 (M5GFX probes it on I2C_NUM_1; M5Unified's `In_I2C` may take
//!   either controller, so the devices answer on both when routed to these pins).
//!   0x34 AXP2101, 0x58 AW9523B, 0x38 FT6336U (FT5x06 register set), 0x69 BMI270 (+BMM150 on its
//!   AUX bus), 0x51 BM8563, 0x23 LTR553, 0x36 AW88298, 0x40 ES7210, 0x21 GC0308 (SCCB).
//! - Touch INT -> AW9523 P1_2 -> AW9523 INTN -> GPIO 21 (active low). M5GFX only reads the touch
//!   controller while GPIO 21 is low and clears INTN by reading AW9523 input registers 0x00/0x01.
use super::cardputer_adv_cap::{Cap, CoreS3Radio};
use super::cores3_audio_module::{self, AudioModule};
use super::cores3_dual_kmeter::DualKmeter;
use super::cores3_dof::{self, DofUnit};
use super::cores3_e220::E220;
use super::cores3_env::{Env, EnvKind};
use super::cores3_faces::{self, Faces, FacesKind};
use super::cores3_8servos::{self, Servos8, Servos8Port};
use super::cores3_mini_scales::{MiniScales, MiniScalesPort};
use super::cores3_pwm_units::{self, PwmUnit};
use super::cores3_port_b_units::{self, PortBUnit};
use super::cores3_qrcode::{self, QrCodeModule};
use super::cores3_cardkb;
use super::cores3_finger::Finger;
use super::cores3_fingerprint2::Fingerprint2;
use super::cores3_uart_examples::{self, UartExample};
use super::cores3_nfc::{self, Nfc};
use super::cores3_port_a_units::{self, PortAUnit};
use super::cores3_lcd_unit::{self, LcdUnit};
use super::cores3_display_module::{self, DisplayModule};
use super::cores3_oled_units::{self, OledUnit};
use super::cores3_thermal::{self, Thermal};
use super::cores3_drive_modules::{self, DriveModule};
use super::cores3_usb_module::{self, UsbModule};
use super::cores3_uhf_rfid::UhfRfid;
use super::cores3_zigbee::Zigbee;
use super::cores3_lan_module::{self, LanModule};
use super::cores3_unit_examples::{Relay, Ultrasonic, UltrasonicPort, RELAY_PIN, ULTRASONIC_ADDRESS};
use super::{soft_i2c::{SoftI2c, SoftOp}, stackchan::{StackChan, IR_RX, IR_TX}};
use super::{cores3_instruments::{self, Instrument}, cores3_modbus, cores3_rs232::Rs232, cores3_rui3::Rui3Module};
use super::cores3_mqtt_units::{self, MqttUnit};
use super::cores3_nbiot::{self, Modem};
use super::cores3_gateway_h2::{self, Gateway};
use super::module_llm::{self, ModuleLlm};
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::Arc;

use esp_periph::i2c::I2cDevice;
use esp_periph::sdmmc::{SdCard, SpiSdCard};
use esp_soc::board::{BoardEdge, BoardModel, I2sCodecs, SpiPins, VirtualCycle};
use esp_soc::camera::Gc0308;
use esp_soc::devices::hx711::Hx711;
use esp_soc::picture::Picture;
use esp_soc::devices::aw9523::Aw9523;
use esp_soc::devices::{aw88298::Aw88298, es7210::Es7210};
use esp_soc::devices::{Axp2101, Bm8563, Bmi270, Bmm150, DcsPanel, Ft5x06, Ft5x06Points, Ltr553, AXP2101_ADDRESS, BM8563_ADDRESS, BMI270_ADDRESS, FT5X06_ADDRESS, LTR553_ADDRESS};
use esp_soc::devices::imu_motion::ImuMotion;

pub const PIN_CORES3_I2C_SDA: u8 = 12;
pub const PIN_CORES3_I2C_SCL: u8 = 11;
pub const PIN_CORES3_LCD_CS: u8 = 3;
pub const PIN_CORES3_LCD_DC: u8 = 35;
pub const PIN_CORES3_SD_CS: u8 = 4;
pub const PIN_CORES3_I2C_INT: u8 = 21;
const PIN_SPI_SCLK: u8 = 36;
const PIN_SPI_MOSI: u8 = 37;

pub const CORES3_LCD_W: usize = 320;
pub const CORES3_LCD_H: usize = 240;

// ILI9342C V1.02, §8.2.3 (RDDIDIF). M5GFX 9bcedf4e's CoreS3 probe clocks the
// serial dummy bit separately, then checks ID1 == 0xe3; ID2 and ID3 are unused.
const LCD_RDDID: u8 = 0x04;
const LCD_ID: [u8; 3] = [0xe3, 0, 0];

const AW_TF_SW: u16 = 1 << 4;
const AW_LCD_RST: u16 = 1 << 9;
const AW_TOUCH_INT: u16 = 1 << 10;

/// Everything on the internal bus plus the panel, behind one lock so that the expander's
/// LCD reset and touch interrupt act on the devices they are wired to.
pub struct Cores3Hw {
    pub panel: DcsPanel,
    pub aw9523: Aw9523,
    pub touch: Ft5x06,
    camera: Gc0308,
    pub pmic: Axp2101,
    pub rtc: Bm8563,
    backlight: bool,
    pub points: Ft5x06Points,
    bmi270: Bmi270,
    ltr553: Ltr553,
    amp: Aw88298,
    mic: Es7210,
    pub others: Vec<(u8, Box<dyn I2cDevice>)>,
    dual_kmeter: Option<DualKmeter>,
    qrcode: Option<QrCodeModule>,
    audio_module: Option<AudioModule>,
    faces: Option<Faces>,
    sd: Option<Box<SpiSdCard>>,
    lcd_in_reset: bool,
    lcd_id_offset: Option<usize>,
    pub panel_version: u64,
}

impl Cores3Hw {
    fn sync(&mut self) {
        if let Some(qrcode) = &mut self.qrcode { qrcode.sync_pins(); }
        // CoreS3 K128 schematic v1.0: AW_RST is driven by AW9523 P0_2.
        self.amp.set_reset_released(self.aw9523.outputs() & !self.aw9523.directions() & (1 << 2) != 0);
        let backlight = self.pmic.backlight_on();
        if backlight != self.backlight { self.panel_version += 1; self.backlight = backlight; }
        let in_reset = ((self.aw9523.outputs() | self.aw9523.directions()) & AW_LCD_RST) == 0;
        if in_reset && !self.lcd_in_reset {
            self.panel.reset(); self.panel_version += 1; self.lcd_id_offset = None;
        }
        self.lcd_in_reset = in_reset;
        let touched = self.points.lock().expect("CoreS3 touch mutex poisoned").iter().any(Option::is_some);
        let ext = self.aw9523.external;
        self.aw9523.external = if touched { ext & !AW_TOUCH_INT } else { ext | AW_TOUCH_INT };
    }
    // Sch_M5_CoreS3_v1.0 sheets 1 and 5 connect ALDO4 to VDD_3V3_SD.
    // M5Unified 0.3.0 Power_Class.inl enables ALDO4 (0x90 bit 3) and sets it to 3.3 V
    // (0x95 = 28) for the TF socket. The voltage register uses 100 mV steps from 500 mV.
    fn sd_powered(&self) -> bool { self.pmic.powered() && self.pmic.reg(0x90) & 0x08 != 0 && (22..=30).contains(&(self.pmic.reg(0x95) & 0x1f)) }

    fn write_i2c(&mut self, address: u8, data: u8) -> bool {
        if address == AXP2101_ADDRESS && self.sd.is_some() {
            let powered = self.sd_powered();
            let ack = self.pmic.write(data);
            if powered && !self.sd_powered() {
                if let Some(sd) = &mut self.sd { sd.power_off(); }
            }
            return ack;
        }
        self.device(address).is_some_and(|device| device.write(data))
    }

    fn device(&mut self, address: u8) -> Option<&mut dyn I2cDevice> {
        match address {
            Aw9523::ADDRESS => Some(&mut self.aw9523),
            FT5X06_ADDRESS => Some(&mut self.touch),
            BMI270_ADDRESS => Some(&mut self.bmi270),
            LTR553_ADDRESS => Some(&mut self.ltr553),
            Gc0308::ADDRESS => Some(&mut self.camera),
            Aw88298::ADDRESS => Some(&mut self.amp),
            Es7210::ADDRESS => Some(&mut self.mic),
            AXP2101_ADDRESS => Some(&mut self.pmic),
            BM8563_ADDRESS => Some(&mut self.rtc),
            DualKmeter::ADDRESS => self.dual_kmeter.as_mut().map(|meter| meter as &mut dyn I2cDevice),
            cores3_audio_module::DAC_ADDRESS if self.audio_module.is_some() =>
                self.audio_module.as_mut().map(|module| &mut module.codec as &mut dyn I2cDevice),
            cores3_audio_module::EXPANDER_ADDRESS if self.audio_module.is_some() =>
                self.audio_module.as_mut().map(|module| &mut module.expander as &mut dyn I2cDevice),
            cores3_qrcode::ADDRESS if self.qrcode.is_some() =>
                self.qrcode.as_mut().map(|module| &mut module.expander as &mut dyn I2cDevice),
            cores3_faces::ADDRESS if self.faces.is_some() =>
                self.faces.as_mut().map(|module| module as &mut dyn I2cDevice),
            a => self.others.iter_mut().find(|(o, _)| *o == a).map(|(_, d)| &mut **d as &mut dyn I2cDevice),
        }
    }
}

/// One address on the shared internal bus, attached to a controller with the CoreS3's pins.
struct Port { hw: Rc<RefCell<Cores3Hw>>, address: u8 }

impl Port {
    fn with<R>(&self, f: impl FnOnce(&mut dyn I2cDevice) -> R) -> R {
        let mut hw = self.hw.borrow_mut();
        let r = f(hw.device(self.address).expect("CoreS3 port names an attached device"));
        hw.sync();
        r
    }
}

impl I2cDevice for Port {
    fn pins(&self) -> Option<(u8, u8)> { Some((PIN_CORES3_I2C_SDA, PIN_CORES3_I2C_SCL)) }
    fn start(&mut self, read: bool) -> bool { self.with(|d| d.start(read)) }
    fn write(&mut self, b: u8) -> bool {
        let mut hw = self.hw.borrow_mut();
        let ack = hw.write_i2c(self.address, b);
        hw.sync();
        ack
    }
    fn read(&mut self) -> u8 { self.with(|d| d.read()) }
    fn stop(&mut self) { self.with(|d| d.stop()) }
}

pub struct Cores3 {
    pub hw: Rc<RefCell<Cores3Hw>>,
    soft: SoftI2c,
    sda_release: bool,
    pub imu: Arc<ImuMotion>,
    lcd_cs_low: bool,
    sd_cs_low: bool,
    cycle: VirtualCycle,
    faces_irq: bool,
    int_level: bool,
    powered: bool,
    edges: Vec<BoardEdge>,
    pub gpio_events: u64,
    pub spi_bytes: u64,
    stackchan: Option<StackChan>,
    module_llm: Option<Box<ModuleLlm>>,
    ultrasonic: Option<Rc<RefCell<Ultrasonic>>>,
    mini_scales: Option<Rc<RefCell<MiniScales>>>,
    servos8: Option<Rc<RefCell<Servos8>>>,
    relay: Option<Relay>,
    env: Option<Env>,
    modbus: Option<Box<cores3_modbus::Peer>>,
    rui3: Option<Box<Rui3Module>>,
    espnow_fixture: bool,
    gateway_h2: Option<Box<Gateway>>,
    dof: Option<DofUnit>,
    mbus_radio: Option<Box<Cap>>,
    port_a_unit: Option<Rc<RefCell<PortAUnit>>>,
    oled_unit: Option<Rc<RefCell<OledUnit>>>,
    lcd_unit: Option<Rc<RefCell<LcdUnit>>>,
    display_module: Option<Box<DisplayModule>>,
    usb_module: Option<Box<UsbModule>>,
    lan_module: Option<Box<LanModule>>,
    pwm_unit: Option<PwmUnit>,
    drive_module: Option<Rc<RefCell<DriveModule>>>,
    port_b_unit: Option<PortBUnit>,
    thermal: Option<Rc<RefCell<Thermal>>>,
    nfc: Option<Rc<RefCell<Nfc>>>,
    instrument: Option<Rc<RefCell<Instrument>>>,
    rs232: Option<Box<Rs232>>,
    mqtt_unit: Option<Box<MqttUnit>>,
    nbiot: Option<Box<Modem>>,
    weight_unit: Option<Hx711>,
    zigbee: Option<Zigbee>,
    uhf_rfid: Option<UhfRfid>,
    e220: Option<Box<E220>>,
    hall_magnet: Option<bool>,
    pdm_unit: bool,
    cardkb: Option<Rc<RefCell<cores3_cardkb::CardKb>>>,
    finger: Option<Box<Finger>>,
    fingerprint2: Option<Box<Fingerprint2>>,
    uart_example: Option<UartExample>,
}

impl Default for Cores3 { fn default() -> Self { Self::new() } }

impl Cores3 {
    pub fn new() -> Self {
        let imu: Arc<ImuMotion> = Default::default();
        let points: Ft5x06Points = Default::default();
        let others: Vec<(u8, Box<dyn I2cDevice>)> = vec![
        ];
        let hw = Cores3Hw {
            panel: DcsPanel::new(CORES3_LCD_W, CORES3_LCD_H), aw9523: Aw9523::new(), touch: Ft5x06::new(points.clone()),
            bmi270: Bmi270::new(imu.clone(), crate::periph::CPU_HZ).with_aux_bmm150(Bmm150::new(Default::default())),
            ltr553: Ltr553::new(),
            points, others, dual_kmeter: None, qrcode: None, audio_module: None, faces: None, camera: Gc0308::default(), amp: Aw88298::new(), mic: Es7210::new(), pmic: Axp2101::new(crate::periph::CPU_HZ), rtc: Bm8563::new(crate::periph::CPU_HZ), backlight: false,
            lcd_in_reset: true, lcd_id_offset: None, panel_version: 0, sd: None,
        };
        Cores3 { hw: Rc::new(RefCell::new(hw)), soft: SoftI2c::idle(), sda_release: false, imu, lcd_cs_low: false, sd_cs_low: false, cycle: 0, faces_irq: true, int_level: true, powered: true,
                 edges: Vec::new(), gpio_events: 0, spi_bytes: 0, stackchan: None, module_llm: None, ultrasonic: None, mini_scales: None, servos8: None, relay: None, env: None, modbus: None, rui3: None, espnow_fixture: false, gateway_h2: None, nbiot: None, dof: None, mbus_radio: None, e220: None, port_a_unit: None, oled_unit: None, lcd_unit: None, display_module: None, usb_module: None, lan_module: None, pwm_unit: None, drive_module: None, port_b_unit: None, thermal: None, nfc: None, instrument: None, rs232: None, mqtt_unit: None, weight_unit: None, zigbee: None, uhf_rfid: None, hall_magnet: None, pdm_unit: false, cardkb: None, finger: None, fingerprint2: None, uart_example: None }
    }

    pub(super) fn with_ultrasonic(mut self) -> Self {
        self.ultrasonic = Some(Rc::default());
        self
    }

    pub(super) fn with_env(mut self, kind: EnvKind) -> Self {
        self.env = Some(Env::new(kind));
        self
    }

    pub(super) fn with_port_a_unit(mut self, kind: cores3_port_a_units::Kind) -> Self {
        self.port_a_unit = Some(Rc::new(RefCell::new(PortAUnit::new(kind))));
        self
    }

    pub(super) fn with_display_module(mut self) -> Self {
        self.display_module = Some(Box::default());
        self
    }

    pub(super) fn with_lcd_unit(mut self) -> Self {
        self.lcd_unit = Some(Rc::new(RefCell::new(LcdUnit::default())));
        self
    }

    pub(super) fn with_pdm_unit(mut self) -> Self {
        self.pdm_unit = true;
        self
    }

    pub(super) fn with_oled_unit(mut self, kind: cores3_oled_units::Kind) -> Self {
        self.oled_unit = Some(Rc::new(RefCell::new(OledUnit::new(kind))));
        self
    }

    pub(super) fn with_hall_effect(mut self) -> Self {
        self.hall_magnet = Some(false);
        self.edges.push(BoardEdge { cycle: self.cycle, pin: 8, level: true });
        self
    }
    pub(super) fn with_e220(mut self) -> Self {
        self.e220 = Some(Box::default());
        self
    }

    pub(super) fn with_port_b_unit(mut self, kind: cores3_port_b_units::Kind) -> Self {
        self.port_b_unit = Some(PortBUnit::new(kind));
        self
    }
    pub(super) fn with_thermal(mut self) -> Self {
        self.thermal = Some(Rc::default());
        self
    }

    pub(super) fn with_nfc(mut self) -> Self {
        self.nfc = Some(Rc::default());
        self
    }

    pub(super) fn with_weight_unit(mut self) -> Self {
        self.weight_unit = Some(Hx711::new(crate::periph::CPU_HZ));
        self
    }
    pub(super) fn with_uhf_rfid(mut self) -> Self {
        self.uhf_rfid = Some(UhfRfid::default());
        self
    }

    pub(super) fn with_zigbee(mut self, uart: u8) -> Self {
        self.zigbee = Some(Zigbee::new(uart));
        self
    }

    pub(super) fn with_pwm_unit(mut self, kind: cores3_pwm_units::Kind) -> Self {
        self.pwm_unit = Some(PwmUnit::new(kind));
        self
    }

    pub(super) fn with_dof(mut self, kind: cores3_dof::Kind) -> Self {
        self.dof = Some(DofUnit::new(kind));
        self
    }
    pub(super) fn with_lan_module(mut self) -> Self {
        self.lan_module = Some(Box::new(LanModule::new()));
        self
    }

    pub(super) fn with_usb_module(mut self, fixture: esp_periph::usb_otg::Max3421eFixture) -> Self {
        self.usb_module = Some(Box::new(UsbModule::new(fixture)));
        self
    }

    pub(super) fn with_drive_module(mut self, kind: cores3_drive_modules::Kind) -> Self {
        let module = Rc::new(RefCell::new(DriveModule::new(kind)));
        self.hw.borrow_mut().others.push((kind.address(), Box::new(cores3_drive_modules::Port::new(module.clone()))));
        self.drive_module = Some(module);
        self
    }

    pub(super) fn with_mbus_radio(mut self, kind: CoreS3Radio) -> Self {
        let expander = matches!(kind, CoreS3Radio::LoRa1262).then(|| {
            let outputs = Rc::new(std::cell::Cell::new(0));
            let chip = esp_periph::i2c::m5::M5ioe1::new(Default::default(), 0).with_outputs(outputs.clone());
            self.hw.borrow_mut().others.push((0x74, Box::new(chip)));
            outputs
        });
        self.mbus_radio = Some(Box::new(Cap::with_cores3_wiring(kind, expander)));
        self
    }
    pub(super) fn with_instrument(mut self, kind: cores3_instruments::Kind) -> Self {
        self.instrument = Some(Rc::new(RefCell::new(Instrument::new(kind))));
        self
    }
    pub(super) fn with_rs232(mut self) -> Self {
        self.rs232 = Some(Box::default());
        self
    }
    pub(super) fn with_mqtt_unit(mut self, kind: cores3_mqtt_units::Kind) -> Self {
        self.mqtt_unit = Some(Box::new(MqttUnit::new(kind)));
        self
    }
    pub(super) fn with_nbiot(mut self, chip: cores3_nbiot::Chip) -> Self {
        self.nbiot = Some(Box::new(Modem::new(chip)));
        self
    }

    pub(super) fn with_espnow_fixture(mut self) -> Self {
        self.espnow_fixture = true;
        self
    }
    pub(super) fn with_gateway_h2(mut self, kind: cores3_gateway_h2::Kind) -> Self {
        self.gateway_h2 = Some(Box::new(Gateway::new(kind)));
        self
    }
    pub(super) fn with_rui3(mut self) -> Self {
        self.rui3 = Some(Box::default());
        self
    }
    pub(super) fn with_modbus(mut self, role: cores3_modbus::Role) -> Self {
        self.modbus = Some(Box::new(cores3_modbus::Peer::new(role)));
        self
    }

    pub(super) fn with_relay(mut self) -> Self {
        self.relay = Some(Relay::default());
        self
    }

    pub(super) fn with_cardkb(mut self) -> Self {
        self.cardkb = Some(Rc::default());
        self
    }

    pub(super) fn with_finger(mut self) -> Self {
        self.finger = Some(Box::default());
        self
    }

    pub(super) fn with_fingerprint2(mut self) -> Self {
        self.fingerprint2 = Some(Box::default());
        self
    }

    pub(super) fn with_uart_example(mut self, kind: cores3_uart_examples::Kind) -> Self {
        self.uart_example = Some(UartExample::new(kind));
        self
    }

    pub fn stackchan() -> Self {
        let mut board = Self::new();
        let base = StackChan::new();
        board.hw.borrow_mut().others.extend(base.ports());
        board.stackchan = Some(base);
        board
    }

    pub fn with_dual_kmeter(self) -> Self {
        self.hw.borrow_mut().dual_kmeter = Some(DualKmeter::default());
        self
    }

    pub(super) fn with_servos8(mut self) -> Self {
        self.servos8 = Some(Rc::default());
        self
    }
    pub(super) fn with_mini_scales(mut self) -> Self {
        self.mini_scales = Some(Rc::default());
        self
    }
    pub(super) fn with_audio_module(self) -> Self {
        self.hw.borrow_mut().audio_module = Some(AudioModule::default());
        self
    }

    pub(super) fn with_qrcode_module(self) -> Self {
        self.hw.borrow_mut().qrcode = Some(QrCodeModule::default());
        self
    }

    pub(super) fn with_faces(mut self, kind: FacesKind) -> Self {
        self.hw.borrow_mut().faces = Some(Faces::new(kind));
        self.edges.push(BoardEdge { cycle: 0, pin: cores3_faces::IRQ_PIN, level: true });
        self
    }

    fn addresses(&self) -> Vec<u8> {
        let hw = self.hw.borrow_mut();
        let mut v = vec![Aw9523::ADDRESS, FT5X06_ADDRESS, BMI270_ADDRESS, LTR553_ADDRESS, AXP2101_ADDRESS, BM8563_ADDRESS, Gc0308::ADDRESS, Aw88298::ADDRESS, Es7210::ADDRESS];
        if hw.dual_kmeter.is_some() { v.push(DualKmeter::ADDRESS); }
        if hw.qrcode.is_some() { v.push(cores3_qrcode::ADDRESS); }
        if hw.faces.is_some() { v.push(cores3_faces::ADDRESS); }
        if hw.audio_module.is_some() {
            v.extend([cores3_audio_module::DAC_ADDRESS, cores3_audio_module::EXPANDER_ADDRESS]);
        }
        v.extend(hw.others.iter().map(|(a, _)| *a));
        v
    }

    /// Master levels on the internal bus changed: run the slave and update its SDA drive.
    fn soft_i2c(&mut self, scl: bool, sda: bool) {
        let before = self.soft.pull_low;
        self.soft.levels(scl, sda, |op| {
            let mut hw = self.hw.borrow_mut();
            match op {
                SoftOp::Start(addr, read) => hw.device(addr).is_some_and(|d| d.start(read)) as u8,
                SoftOp::Write(addr, byte) => hw.write_i2c(addr, byte) as u8,
                SoftOp::Read(addr) => hw.device(addr).map_or(0xff, |d| d.read()),
                SoftOp::Stop(addr) => { if let Some(d) = hw.device(addr) { d.stop(); } 0 }
                SoftOp::Sync => { hw.sync(); 0 }
            }
        });
        if self.soft.pull_low != before {
            if self.soft.pull_low { self.edges.push(BoardEdge { cycle: self.cycle, pin: PIN_CORES3_I2C_SDA, level: false }); self.sda_release = false; }
            else { self.sda_release = true; }
        }
    }
    fn update_int(&mut self) {
        let low = self.hw.borrow_mut().aw9523.intn_low();
        if self.int_level == low {
            self.int_level = !low;
            self.edges.push(BoardEdge { cycle: self.cycle, pin: PIN_CORES3_I2C_INT, level: self.int_level });
        }
    }

    /// The fixed landscape glass shows GRAM in chassis coordinates. ILI9342C v1.00 §8.2.29
    /// MX/MY/MV transform writes in DcsPanel; do not rotate the framebuffer again for MV.
    /// Red and blue are exchanged unless MADCTL.BGR is set
    /// (M5GFX sets it), inverted unless INVON (the IPS glass is normally white; M5GFX's CoreS3
    /// panel configuration has `invert = true`), black while asleep, off or in reset.
    pub fn visible(hw: &Cores3Hw) -> Vec<u16> {
        let p = &hw.panel;
        let blank = !p.on || p.sleeping || hw.lcd_in_reset || !hw.pmic.backlight_on();
        let exchange = p.madctl & 0x08 == 0;
        p.gram.iter().map(|&px| {
            if blank { return 0; }
            let mut px = if p.inverted { px } else { !px };
            if exchange { px = (px & 0x07e0) | ((px & 0xf800) >> 11) | ((px & 0x001f) << 11); }
            px
        }).collect()
    }
}

impl BoardModel for Cores3 {
    fn name(&self) -> &'static str {
        if self.stackchan.is_some() { "m5stack-stackchan" } else { "m5stack-cores3" }
    }
    fn uses_uart_pins(&self) -> bool { self.stackchan.is_some() || self.module_llm.is_some() || self.finger.is_some() || self.fingerprint2.is_some() || self.uart_example.is_some() || self.modbus.is_some() || self.rui3.is_some() || self.rs232.is_some() || self.mqtt_unit.is_some() || self.nbiot.is_some() || self.zigbee.is_some() || self.uhf_rfid.is_some() || self.e220.is_some() || self.gateway_h2.is_some() || self.hw.borrow().qrcode.is_some() }
    fn uart_tx(&mut self, cycle: u64, route: esp_soc::uart::UartRoute, byte: u8) {
        if matches!(route.port, 1 | 2) && route.transmits_on(cores3_qrcode::TX_PIN) && route.matches_baud(cores3_qrcode::BAUD) {
            if let Some(module) = &mut self.hw.borrow_mut().qrcode { module.transmit(cycle, byte); }
        }
        if let Some(peer) = &mut self.modbus { peer.transmit(cycle, route, byte); }
        if let Some(peer) = &mut self.rui3 { peer.transmit(cycle, route, byte); }
        if let Some(unit) = &mut self.mqtt_unit { unit.transmit(cycle, route, byte); }
        if let Some(modem) = &mut self.nbiot { modem.transmit(cycle, route, byte); }
        if let Some(sensor) = &mut self.finger { sensor.transmit(cycle, route, byte); }
        if let Some(peer) = &mut self.zigbee { peer.transmit(cycle, route, byte); }
        if let Some(reader) = &mut self.uhf_rfid { reader.transmit(cycle, route, byte); }
        if let Some(peer) = &mut self.e220 { peer.transmit(cycle, route, byte); }
        if let Some(gateway) = &mut self.gateway_h2 { gateway.transmit(cycle, route, byte); }
        if let Some(sensor) = &mut self.fingerprint2 { sensor.transmit(cycle, route, byte); }
        if let Some(unit) = &mut self.uart_example { unit.transmit(route, byte); }
        if let Some(base) = &mut self.stackchan { base.uart_tx(cycle, route, byte); }
        if let Some(module) = &mut self.module_llm {
            if route.port == 2 && route.transmits_on(module_llm::TX_PIN) && route.matches_baud(module_llm::BAUD) {
                module.transmit(cycle, byte);
            }
        }
    }
    fn uart_rx(&mut self, cycle: u64) -> Vec<esp_soc::uart::UartInput> {
        if let Some(module) = &mut self.hw.borrow_mut().qrcode { return module.receive(cycle).into_iter().collect(); }
        if let Some(peer) = &mut self.modbus { return peer.receive(cycle).into_iter().collect(); }
        if let Some(peer) = &mut self.rui3 { return peer.receive(cycle).into_iter().collect(); }
        if let Some(peer) = &mut self.rs232 { return peer.receive(cycle).into_iter().collect(); }
        if let Some(unit) = &mut self.mqtt_unit { return unit.receive(cycle).into_iter().collect(); }
        if let Some(modem) = &mut self.nbiot { return modem.receive(cycle).into_iter().collect(); }
        if let Some(sensor) = &mut self.finger { return sensor.receive(cycle).into_iter().collect(); }
        if let Some(peer) = &mut self.zigbee { return peer.receive(cycle).into_iter().collect(); }
        if let Some(reader) = &mut self.uhf_rfid { return reader.receive(cycle).into_iter().collect(); }
        if let Some(peer) = &mut self.e220 { return peer.receive(cycle).into_iter().collect(); }
        if let Some(gateway) = &mut self.gateway_h2 { return gateway.receive(cycle).into_iter().collect(); }
        if let Some(sensor) = &mut self.fingerprint2 { return sensor.receive(cycle).into_iter().collect(); }
        if let Some(unit) = &mut self.uart_example { return unit.receive(cycle).into_iter().collect(); }
        if let Some(module) = &mut self.module_llm { return module.receive(cycle).into_iter().collect(); }
        self.stackchan.as_mut().map_or_else(Vec::new, |base| base.uart_rx(cycle))
    }
    fn observes_gpio_pads(&self) -> bool { self.mbus_radio.is_some() || self.usb_module.is_some() || self.port_b_unit.is_some() || self.weight_unit.is_some() || self.lan_module.is_some() || self.display_module.is_some() }
    fn gpio_waveform_at(&mut self, cycle: VirtualCycle, routes: esp_soc::pins::PinRoutes<'_>) {
        if let Some(radio) = &mut self.mbus_radio { radio.gpio(cycle, &routes); }
        if let Some(module) = &mut self.usb_module { module.gpio(&routes); }
        if let Some(module) = &mut self.lan_module { module.gpio(&routes); }
        if let Some(display) = &mut self.display_module {
            display.gpio(routes.software_pad_output(cores3_display_module::CS));
        }
        if let Some(unit) = &mut self.port_b_unit {
            unit.gpio(cycle, routes.software_pad_output(cores3_port_b_units::OUTPUT));
        }
        if let Some(level) = self.weight_unit.as_mut().and_then(|unit|
            unit.clock(cycle, routes.software_pad_output(cores3_port_b_units::OUTPUT))) {
            self.edges.push(BoardEdge { cycle, pin: cores3_port_b_units::INPUT, level });
        }
    }
    fn rmt_frame(&mut self, pin: u8, bits: &[bool]) {
        if let Some(unit) = &mut self.port_b_unit { unit.rmt_frame(pin, bits); }
    }
    fn rmt_symbol_capture_limit(&self) -> usize {
        self.port_b_unit.as_ref().map_or(0, PortBUnit::rmt_symbol_capture_limit)
    }
    fn rmt_symbols(&mut self, pin: u8, hz: u32, symbols: &[u32]) {
        if let Some(unit) = &mut self.port_b_unit { unit.rmt_symbols(pin, hz, symbols); }
    }
    fn observes_ledc(&self) -> bool { self.stackchan.is_some() || self.pwm_unit.is_some() }
    fn ledc_output_at(&mut self, cycle: u64, pwm: &dyn Fn(u8) -> Option<(f64, u32)>) {
        if let Some(unit) = &mut self.pwm_unit { unit.observe(cycle, pwm); }
        if let Some(level) = self.stackchan.as_mut().and_then(|base| base.pwm_ir(cycle, pwm(IR_TX))) {
            self.edges.push(BoardEdge { cycle, pin: IR_RX, level });
        }
    }
    fn leds(&self) -> Option<(&[[u8; 3]], u64)> { self.stackchan.as_ref().map(StackChan::leds) }
    fn servo_observation(&self) -> Option<([f64; 2], u64)> { self.stackchan.as_ref().and_then(StackChan::servo_observation) }
    fn gpio_changes(&mut self, changes: &[(u8, bool)]) {
        let mut hw = self.hw.borrow_mut();
        for &(pin, level) in changes {
            self.gpio_events += 1;
            match pin {
                PIN_CORES3_LCD_CS => {
                    self.lcd_cs_low = !level;
                    if level {
                        hw.lcd_id_offset = None;
                        hw.panel.end_gram_read();
                    }
                }
                PIN_CORES3_LCD_DC => hw.panel.dc = level,
                _ => {}
            }
        }
    }
    fn gpio_output_at(&mut self, cycle: VirtualCycle, changes: &[(u8, bool)], enabled: u64, output: u64) {
        if cycle > self.cycle { self.cycle = cycle; }
        if !changes.is_empty() { self.gpio_changes(changes); }
        let level = |pin: u8| enabled >> pin & 1 == 0 || output >> pin & 1 != 0;
        let (scl, sda) = (level(PIN_CORES3_I2C_SCL), level(PIN_CORES3_I2C_SDA));
        if let Some(relay) = &mut self.relay {
            relay.drive(enabled & output & (1 << RELAY_PIN) != 0);
        }
        let ir = enabled & (1 << IR_TX) != 0 && output & (1 << IR_TX) != 0;
        if let Some(level) = self.stackchan.as_mut().and_then(|base| base.gpio_ir(cycle, ir)) {
            self.edges.push(BoardEdge { cycle, pin: IR_RX, level });
        }
        let sd_cs_low = !level(PIN_CORES3_SD_CS);
        if self.sd_cs_low && !sd_cs_low {
            if let Some(sd) = &mut self.hw.borrow_mut().sd { sd.deselect(); }
        }
        self.sd_cs_low = sd_cs_low;
        // SDA and SCL never change in the same register write of a bit-banged master; if they do,
        // take SCL first so a data change is not seen as a start or stop.
        if scl != self.soft.scl { let s = self.soft.sda; self.soft_i2c(scl, s); }
        if sda != self.soft.sda { self.soft_i2c(scl, sda); }
    }
    fn released_inputs(&mut self) -> Vec<u8> { if std::mem::take(&mut self.sda_release) { vec![PIN_CORES3_I2C_SDA] } else { Vec::new() } }
    fn gpio_events(&self) -> u64 { self.gpio_events }
    fn uses_spi_pins(&self) -> bool { true }
    fn has_spi_sd_slot(&self) -> bool { true }
    fn reset_spi_sd_observation(&mut self) {
        if let Some(card) = self.hw.borrow_mut().sd.as_deref_mut() { card.reset_observation(); }
    }
    fn spi_sd_state(&self) -> Option<esp_periph::sdmmc::SdMediaState> {
        self.hw.borrow().sd.as_deref().map(SpiSdCard::media_state)
    }
    fn set_spi_sd_present(&mut self, _cycle: VirtualCycle, present: bool) -> bool {
        let mut hw = self.hw.borrow_mut();
        let Some(card) = hw.sd.as_deref_mut() else { return false };
        card.set_present(present);
        if present { hw.aw9523.external &= !AW_TF_SW; }
        else { hw.aw9523.external |= AW_TF_SW; }
        true
    }
    fn insert_spi_sd(&mut self, card: SdCard) {
        let mut hw = self.hw.borrow_mut();
        hw.sd = Some(Box::new(SpiSdCard::new(card)));
        // TF_SW has a pull-up and closes to ground on insertion (schematic sheet 5).
        hw.aw9523.external &= !AW_TF_SW;
    }
    fn spi_transfer_pins(&mut self, host: u8, pins: SpiPins, tx: &[u8], rx_len: usize) -> Vec<u8> {
        let mut rx = vec![0xff; rx_len];
        if !matches!(host, 2 | 3) { return rx; }
        if let Some(result) = self.lan_module.as_mut().and_then(|module| module.spi(self.cycle, host, pins, tx, rx_len)) {
            return result;
        }
        if let Some(result) = self.usb_module.as_mut().and_then(|module| module.spi(self.cycle, pins, tx, rx_len)) {
            return result;
        }
        if let Some(result) = self.mbus_radio.as_mut().and_then(|radio| radio.spi(self.cycle, pins, tx, rx_len)) {
            return result;
        }
        if let Some(result) = self.display_module.as_mut().and_then(|display| display.spi(pins, tx, rx_len)) {
            return result;
        }
        let mut hw = self.hw.borrow_mut();
        // Keep the existing SPI2 software-CS path on the board without SD.
        // ESP-IDF's StackChan LCD uses SPI3 with a matrix-routed hardware CS.
        let legacy_lcd = host == 2 && hw.sd.is_none();
        if !legacy_lcd && pins.sclk & (1 << PIN_SPI_SCLK) == 0 { return rx; }
        let has_mosi = legacy_lcd || pins.mosi & (1 << PIN_SPI_MOSI) != 0;
        let lcd_selected = if legacy_lcd { self.lcd_cs_low } else { pins.cs & (1 << PIN_CORES3_LCD_CS) != 0 };
        if lcd_selected {
            hw.sync();
            if !hw.lcd_in_reset {
                if has_mosi {
                    self.spi_bytes += tx.len() as u64;
                    if !hw.panel.dc {
                        if let Some(&command) = tx.last() { hw.lcd_id_offset = (command == LCD_RDDID).then_some(0); }
                    }
                    let before = hw.panel.pixels_written;
                    for &b in tx { hw.panel.byte(b); }
                    if hw.panel.pixels_written != before { hw.panel_version += 1; }
                }
                if hw.panel.dc && (legacy_lcd || pins.miso == Some(PIN_SPI_MOSI)) && rx_len != 0 {
                    if let Some(offset) = &mut hw.lcd_id_offset {
                        rx.fill(0);
                        let rest = &LCD_ID[*offset..];
                        let n = rest.len().min(rx_len);
                        rx[..n].copy_from_slice(&rest[..n]);
                        *offset += n;
                    } else {
                        hw.panel.read_ili9342c_gram(&mut rx);
                    }
                }
            }
        }
        let powered = hw.sd_powered();
        if let Some(sd) = &mut hw.sd {
            if pins.cs & (1 << PIN_CORES3_SD_CS) == 0 { sd.deselect(); }
            else if powered {
                let miso = pins.miso == Some(PIN_CORES3_LCD_DC) && !lcd_selected;
                let now_ns = (u128::from(self.cycle) * 1_000_000_000 / u128::from(crate::periph::CPU_HZ)).min(u128::from(u64::MAX)) as u64;
                for i in 0..tx.len().max(rx_len) {
                    let mosi = if has_mosi { tx.get(i).copied().unwrap_or(0xff) } else { 0xff };
                    let out = sd.exchange(mosi, now_ns);
                    if miso {
                        if let Some(b) = rx.get_mut(i) { *b = out; }
                    }
                }
            }
        }
        rx
    }
    fn i2c_devices(&mut self) -> Vec<(u8, u8, Box<dyn I2cDevice>)> {
        let mut v: Vec<(u8, u8, Box<dyn I2cDevice>)> = Vec::new();
        for address in self.addresses() {
            for bus in 0..2 { v.push((bus, address, Box::new(Port { hw: self.hw.clone(), address }))); }
        }
        if let Some(sensor) = &self.ultrasonic {
            for bus in 0..2 { v.push((bus, ULTRASONIC_ADDRESS, Box::new(UltrasonicPort(sensor.clone())))); }
        }
        if let Some(env) = &self.env {
            for bus in 0..2 {
                v.extend(env.ports().map(|(address, device)| (bus, address, device)));
            }
        }
        if let Some(unit) = &self.port_a_unit {
            let address = unit.borrow().kind.address();
            for bus in 0..2 {
                v.push((bus, address, Box::new(cores3_port_a_units::Port::new(unit.clone()))));
            }
        }
        if let Some(unit) = &self.oled_unit {
            let address = unit.borrow().kind.address();
            for bus in 0..2 {
                v.push((bus, address, Box::new(cores3_oled_units::Port::new(unit.clone()))));
            }
        }
        if let Some(display) = &self.display_module {
            v.push((1, cores3_display_module::ADDRESS, Box::new(display.port())));
        }
        if let Some(unit) = &self.lcd_unit {
            for bus in 0..2 {
                v.push((bus, cores3_lcd_unit::ADDRESS, Box::new(cores3_lcd_unit::Port::new(unit.clone()))));
            }
        }
        if let Some(unit) = &self.thermal {
            for bus in 0..2 {
                v.push((bus, cores3_thermal::ADDRESS, Box::new(cores3_thermal::Port::new(unit.clone()))));
            }
        }
        if let Some(nfc) = &self.nfc {
            for bus in 0..2 {
                v.push((bus, cores3_nfc::ADDRESS, Box::new(cores3_nfc::Port(nfc.clone()))));
            }
        }
        if let Some(keyboard) = &self.cardkb {
            v.push((0, cores3_cardkb::ADDRESS, Box::new(cores3_cardkb::Port(keyboard.clone()))));
        }
        if let Some(unit) = &self.instrument {
            let address = unit.borrow().kind.address();
            for bus in 0..2 { v.push((bus, address, Box::new(cores3_instruments::Port(unit.clone())))); }
        }
        if let Some(unit) = &self.mini_scales {
            for bus in 0..2 { v.push((bus, MiniScales::ADDRESS, Box::new(MiniScalesPort(unit.clone())))); }
        }
        if let Some(unit) = &self.servos8 {
            for bus in 0..2 { v.push((bus, cores3_8servos::ADDRESS, Box::new(Servos8Port(unit.clone())))); }
        }
        if let Some(unit) = &self.dof {
            for bus in 0..2 { v.extend(unit.ports().into_iter().map(|(address, device)| (bus, address, device))); }
        }
        v
    }
    fn pdm_mic(&self) -> Option<(u8, u8)> { self.pdm_unit.then_some((1, 2)) }
    fn i2s_codecs(&self) -> Option<I2sCodecs> {
        let hw = self.hw.borrow();
        if let Some(audio) = &hw.audio_module { return Some(audio.i2s()); }
        // CoreS3 K128 schematic v1.0 and M5Unified 0.3.0 CoreS3 mic_cfg/spk_cfg.
        Some(I2sCodecs { port: 1, mic_port: usize::from(!self.pdm_unit), bck: 34, ws: 33, mck: Some(0), dout: 13, din: 14,
                         speaker_gain: hw.amp.gain(), mic_lanes: hw.mic.lanes() })
    }
    fn display(&self) -> Option<(u32, u32, Vec<u16>, u64)> {
        let hw = self.hw.borrow_mut();
        Some((CORES3_LCD_W as u32, CORES3_LCD_H as u32, Self::visible(&hw), hw.panel_version))
    }
    fn display_version(&self) -> u64 { self.hw.borrow_mut().panel_version }
    fn display_module_frame(&self) -> esp_soc::json::Json {
        self.display_module.as_deref().map_or(esp_soc::json::Json::Null, DisplayModule::frame)
    }
    fn display_frames(&self) -> u64 { self.hw.borrow_mut().panel.frames }
    fn gram(&self) -> Option<(Vec<u16>, usize, usize)> {
        let hw = self.hw.borrow_mut();
        Some((hw.panel.gram.clone(), hw.panel.cols, hw.panel.rows))
    }
    fn set_imu_motion(&mut self, mode: u32) -> bool { self.imu.mode.store(mode, std::sync::atomic::Ordering::Relaxed); true }
    fn imu_motion(&self) -> u32 { self.imu.mode.load(std::sync::atomic::Ordering::Relaxed) }
    fn input_levels(&self) -> Vec<(u8, bool)> {
        let mut levels = vec![(PIN_CORES3_I2C_INT, self.int_level)];
        if let Some(unit) = self.port_b_unit.as_ref().filter(|unit| unit.kind == cores3_port_b_units::Kind::Key) {
            levels.push((cores3_port_b_units::INPUT, !unit.pressed));
        }
        if let Some(unit) = &self.weight_unit { levels.push((cores3_port_b_units::INPUT, unit.data())); }
        if let Some(radio) = &self.mbus_radio { levels.extend(radio.levels(self.cycle)); }
        if let Some(module) = &self.usb_module { levels.push((cores3_usb_module::IRQ, !module.chip.irq_low())); }
        if let Some(module) = &self.lan_module { levels.push((cores3_lan_module::IRQ, module.irq_high())); }
        if self.stackchan.is_some() { levels.extend([(IR_RX, true), (10, true), (9, true)]); }
        levels
    }
    fn touch(&mut self, x: u16, y: u16, down: bool) {
        {
            let mut hw = self.hw.borrow_mut();
            hw.points.lock().expect("CoreS3 touch mutex poisoned")[0] =
                down.then_some((x.min(CORES3_LCD_W as u16 - 1), y.min(CORES3_LCD_H as u16 - 1)));
            hw.sync();
        }
        self.update_int();
    }
    fn soc_powered(&self) -> Option<bool> { Some(self.hw.borrow().pmic.powered()) }
    fn next_deadline(&self) -> Option<VirtualCycle> {
        let hw = self.hw.borrow();
        hw.rtc.next_deadline().into_iter().chain(hw.pmic.next_deadline())
            .chain(self.stackchan.as_ref().and_then(StackChan::deadline))
            .chain(hw.qrcode.as_ref().and_then(QrCodeModule::deadline))
            .chain(self.module_llm.as_ref().and_then(|module| module.deadline()))
            .chain(self.modbus.as_ref().and_then(|peer| peer.deadline()))
            .chain(self.rui3.as_ref().and_then(|peer| peer.deadline()))
            .chain(self.rs232.as_deref().and_then(Rs232::deadline))
            .chain(self.gateway_h2.as_deref().and_then(Gateway::deadline))
            .chain(self.mbus_radio.as_ref().and_then(|radio| radio.deadline(self.cycle)))
            .chain(self.usb_module.as_ref().and_then(|module| module.chip.deadline()))
            .chain(self.lan_module.as_ref().and_then(|module| module.deadline()))
            .chain(self.port_b_unit.as_ref().and_then(PortBUnit::deadline))
            .chain(self.thermal.as_ref().and_then(|sensor| sensor.borrow().deadline()))
            .chain(self.nfc.as_ref().and_then(|nfc| nfc.borrow().deadline()))
            .chain(self.uart_example.as_ref().and_then(UartExample::deadline))
            .chain(self.mqtt_unit.as_deref().and_then(MqttUnit::deadline))
            .chain(self.nbiot.as_deref().and_then(Modem::deadline))
            .chain(self.finger.as_deref().and_then(Finger::deadline))
            .chain(self.weight_unit.as_ref().and_then(Hx711::deadline))
            .chain(self.zigbee.as_ref().and_then(Zigbee::deadline))
            .chain(self.uhf_rfid.as_ref().and_then(UhfRfid::deadline))
            .chain(self.e220.as_ref().and_then(|peer| peer.deadline()))
            .chain(self.fingerprint2.as_ref().and_then(|sensor| sensor.deadline())).min()
    }
    fn advance_to(&mut self, cycle: VirtualCycle) {
        self.cycle = self.cycle.max(cycle);
        if let Some(unit) = &self.instrument { unit.borrow_mut().advance(self.cycle); }
        if let Some(radio) = &mut self.mbus_radio { radio.advance(self.cycle); }
        if let Some(module) = &mut self.usb_module { module.chip.advance(self.cycle); }
        if let Some(module) = &mut self.lan_module { module.advance(self.cycle); }
        if let Some(unit) = &mut self.port_b_unit { unit.advance(self.cycle); }
        if let Some(unit) = &self.thermal { unit.borrow_mut().advance(self.cycle); }
        if let Some(nfc) = &self.nfc { nfc.borrow_mut().advance(self.cycle); }
        if let Some(level) = self.weight_unit.as_mut().and_then(|unit| unit.advance(self.cycle)) {
            self.edges.push(BoardEdge { cycle: self.cycle, pin: cores3_port_b_units::INPUT, level });
        }
        if let Some(peer) = &mut self.e220 { peer.advance(self.cycle); }
        let mut hw = self.hw.borrow_mut();
        if let Some(base) = &mut self.stackchan {
            base.advance(self.cycle);
            base.advance_ir_input(self.cycle, &mut self.edges);
        }
        if let Some(sensor) = &self.ultrasonic { sensor.borrow_mut().advance(self.cycle); }
        hw.rtc.advance_to(self.cycle);
        hw.pmic.advance_to(self.cycle);
        // CoreS3 schematic v1.0: BM8563 INT pulls down the AXP_WAKEUP net at AXP2101 IRQ.
        let rtc_irq = hw.rtc.irq_low();
        hw.pmic.set_irq_input(rtc_irq);
        let powered = hw.pmic.powered();
        if self.powered && !powered {
            hw.aw9523.reset();
            if let Some(module) = &mut self.lan_module { module.reset(); }
            if let Some(module) = &mut hw.qrcode { *module = QrCodeModule::default(); }
            if let Some(faces) = &mut hw.faces { faces.reset(); }
            if let Some(module) = &mut hw.audio_module { *module = AudioModule::default(); }
            hw.panel.reset();
            hw.panel.gram.fill(0);
            let transactions = self.soft.transactions;
            self.soft = SoftI2c::idle();
            self.soft.transactions = transactions;
            self.sda_release = true;
            hw.panel_version += 1;
            hw.sync();
        }
        self.powered = powered;
        drop(hw);
        self.update_int();
    }
    fn accepts_command(&self, verb: &str) -> bool {
        matches!(verb, "pwrkey" | "battery" | "imu" | "als")
            || (self.espnow_fixture && verb == "espnow-peer")
            || (self.stackchan.is_none() && self.rui3.is_none() && verb == "module-llm")
            || (self.rui3.is_some() && matches!(verb, "rui3-payload" | "unit-example-state"))
            || (self.instrument.is_some() && matches!(verb, "instrument-sample" | "unit-example-state"))
            || (self.rs232.is_some() && matches!(verb, "rs232-line" | "unit-example-state"))
            || (self.gateway_h2.is_some() && matches!(verb, "gateway-h2-join" | "unit-example-state"))
            || ((self.pwm_unit.is_some() || self.display_module.is_some()) && verb == "unit-example-state")
            || (self.thermal.is_some() && matches!(verb, "unit-example-state" | "thermal-scene"))
            || (self.nfc.is_some() && matches!(verb, "unit-example-value" | "unit-example-state"))
            || (self.weight_unit.is_some() && matches!(verb, "unit-example-state" | "weight-unit-sample"))
            || ((self.zigbee.is_some() || self.uhf_rfid.is_some()) && verb == "unit-example-state")
            || self.port_b_unit.as_ref().is_some_and(|unit| verb == "unit-example-state" || match unit.kind {
                cores3_port_b_units::Kind::Key => verb == "port-b-key",
                kind => kind.has_adc() && verb == "port-b-adc",
            })
            || (self.e220.is_some() && matches!(verb, "cap-radio-state" | "cap-radio-frame"))
            || (self.dof.is_some() && matches!(verb, "dof-sample" | "unit-example-state"))
            || (self.usb_module.is_some() && matches!(verb, "usb-module-input" | "unit-example-state"))
            || (self.lan_module.is_some() && verb == "unit-example-state")
            || (self.drive_module.is_some() && matches!(verb, "drive-module-sample" | "unit-example-state"))
            || (self.mbus_radio.is_some() && matches!(verb, "cap-radio-state" | "cap-radio-frame"))
            || (self.port_a_unit.is_some() && matches!(verb, "unit-example-value" | "unit-example-state"))
            || ((self.oled_unit.is_some() || self.lcd_unit.is_some()) && verb == "unit-example-state")
            || (self.mqtt_unit.is_some() && matches!(verb, "unit-example-state" | "mqtt-unit-message"))
            || (self.nbiot.is_some() && matches!(verb, "unit-example-state" | "nbiot-mqtt-message"))
            || (self.hall_magnet.is_some() && matches!(verb, "hall-magnet" | "unit-example-state"))
            || (self.ultrasonic.is_some() && verb == "ultrasonic-distance")
            || ((self.ultrasonic.is_some() || self.relay.is_some()) && verb == "unit-example-state")
            || (self.mini_scales.is_some() && matches!(verb, "mini-scales-adc" | "unit-example-state"))
            || (self.servos8.is_some() && verb == "unit-example-state")
            || (verb == "dual-kmeter-temperature" && self.hw.borrow().dual_kmeter.is_some())
            || (matches!(verb, "qrcode-module-result" | "unit-example-state") && self.hw.borrow().qrcode.is_some())
            || (matches!(verb, "faces-input" | "unit-example-state") && self.hw.borrow().faces.is_some())
            || (verb == "unit-example-state" && self.hw.borrow().audio_module.is_some())
            || (matches!(verb, "env-sample" | "unit-example-state") && self.env.is_some())
            || (matches!(verb, "rtu-peer" | "unit-example-state") && self.modbus.is_some())
            || (matches!(verb, "cardkb-key" | "unit-example-state") && self.cardkb.is_some())
            || (matches!(verb, "finger-input" | "unit-example-state") && self.finger.is_some())
            || (matches!(verb, "fingerprint2-input" | "unit-example-state") && self.fingerprint2.is_some())
            || self.uart_example.as_ref().is_some_and(|unit|
                verb == "unit-example-state" || (verb == "uart-example-sample" && matches!(unit.kind, cores3_uart_examples::Kind::Asr | cores3_uart_examples::Kind::Ecg)))
            || (self.stackchan.is_some() && StackChan::accepts_command(verb))
    }
    fn board_command(&mut self, cycle: VirtualCycle, verb: &str, args: &[&str]) -> bool {
        if let ("cap-radio-frame", Some(radio)) = (verb, &mut self.mbus_radio) {
            return radio.command(cycle, verb, args);
        }
        self.advance_to(cycle);
        if verb == "module-llm" && self.stackchan.is_none() && self.rui3.is_none() {
            return match args {
                ["attach"] => { self.module_llm.get_or_insert_with(Default::default); true }
                ["detach"] => { self.module_llm = None; true }
                ["utterance", fixture] => self.module_llm.as_mut().is_some_and(|module| module.utterance(cycle, fixture)),
                _ => false,
            };
        }
        if StackChan::accepts_command(verb) {
            return self.stackchan.as_mut().is_some_and(|base| base.command(verb, args));
        }
        let mut hw = self.hw.borrow_mut();
        let flag = |s: &str| match s { "0" => Some(false), "1" => Some(true), _ => None };
        match (verb, args) {
            ("env-sample", [temperature, humidity]) => self.env.as_mut().is_some_and(|env| env.set_sample(temperature, humidity)),
            ("faces-input", args) => hw.faces.as_mut().is_some_and(|module| module.input(args)),
            ("mini-scales-adc", [value]) => self.mini_scales.as_ref().is_some_and(|unit| unit.borrow_mut().sample(value)),
            ("qrcode-module-result", [payload]) => hw.qrcode.as_mut().is_some_and(|module| module.present(cycle, payload)),
            ("unit-example-value", ["nfc-unit", present @ ("0" | "1")]) => {
                self.nfc.as_ref().is_some_and(|nfc| {
                    nfc.borrow_mut().set_present(*present == "1");
                    true
                })
            }
            ("unit-example-value", [name, value]) => self.port_a_unit.as_ref()
                .is_some_and(|unit| unit.borrow_mut().set_value(name, value)),
            ("port-b-key", ["press" | "release"]) => {
                let Some(unit) = self.port_b_unit.as_mut().filter(|unit| unit.kind == cores3_port_b_units::Kind::Key) else {
                    return false;
                };
                let pressed = args[0] == "press";
                if unit.pressed != pressed {
                    unit.pressed = pressed;
                    self.edges.push(BoardEdge { cycle, pin: cores3_port_b_units::INPUT, level: !pressed });
                }
                true
            }
            ("hall-magnet", ["present" | "remove"]) => {
                let Some(previous) = &mut self.hall_magnet else { return false; };
                let present = args[0] == "present";
                if *previous != present {
                    *previous = present;
                    self.edges.push(BoardEdge { cycle, pin: 8, level: !present });
                }
                true
            }
            ("drive-module-sample", args) => self.drive_module.as_ref().is_some_and(|module| module.borrow_mut().sample(args)),
            ("usb-module-input", args) => self.usb_module.as_mut().is_some_and(|module| module.input(args)),
            ("thermal-scene", [scene]) => self.thermal.as_ref().is_some_and(|sensor| sensor.borrow_mut().set_scene(scene)),
            ("weight-unit-sample", [raw]) => self.weight_unit.as_mut()
                .is_some_and(|unit| raw.parse().is_ok_and(|sample| unit.set_sample(sample))),
            ("cap-radio-frame", [frame]) => self.e220.as_mut().is_some_and(|peer| peer.receive_web_frame(cycle, frame)),
            ("dof-sample", [sample]) => self.dof.as_mut().is_some_and(|unit| unit.set_sample(sample)),
            ("instrument-sample", [sample]) => self.instrument.as_ref()
                .is_some_and(|unit| unit.borrow_mut().sample(sample)),
            ("rs232-line", [line]) => self.rs232.as_mut().is_some_and(|peer| peer.queue(cycle, line)),
            ("mqtt-unit-message", [message]) => self.mqtt_unit.as_mut().is_some_and(|unit| unit.publish(cycle, message)),
            ("nbiot-mqtt-message", [message]) => self.nbiot.as_mut().is_some_and(|modem| modem.publish(message)),
            ("gateway-h2-join", []) => self.gateway_h2.as_mut().is_some_and(|gateway| gateway.join(cycle)),
            ("rui3-payload", [payload]) => self.rui3.as_mut().is_some_and(|peer| peer.present(cycle, payload)),
            ("rtu-peer", [action]) => self.modbus.as_mut().is_some_and(|peer| match *action {
                "attach" | "detach" => { peer.attach(*action == "attach"); true }
                _ => peer.request(action, cycle),
            }),
            ("cardkb-key", [key]) => self.cardkb.as_ref().is_some_and(|keyboard| keyboard.borrow_mut().queue(key)),
            ("finger-input", [action]) => self.finger.as_mut().is_some_and(|sensor| sensor.select_sample(action)),
            ("fingerprint2-input", [action]) => self.fingerprint2.as_mut().is_some_and(|sensor| sensor.input(action)),
            ("uart-example-sample", [sample]) => self.uart_example.as_mut().is_some_and(|unit| unit.sample(cycle, sample)),
            ("ultrasonic-distance", [value]) => self.ultrasonic.as_mut().is_some_and(|sensor| sensor.borrow_mut().set_distance(value)),
            ("dual-kmeter-temperature", [value]) => hw.dual_kmeter.as_mut().is_some_and(|meter| meter.set_temperature(value)),
            ("pwrkey", [ms]) => ms.parse().is_ok_and(|ms| hw.pmic.press_key(ms)),
            ("battery", [mv, percent, charging] | [mv, percent, charging, _]) => {
                let (Ok(mv), Ok(percent), Some(charging)) = (mv.parse(), percent.parse(), flag(charging)) else { return false; };
                if mv > 0x3fff || percent > 100 { return false; }
                if let Some(vbus) = args.get(3) {
                    let Some(vbus) = flag(vbus) else { return false; };
                    hw.pmic.set_vbus_mv(if vbus { 5000 } else { 0 });
                }
                hw.pmic.set_battery(mv, percent, charging);
                true
            }
            ("imu", args) if matches!(args.len(), 6 | 9) => {
                let mut xyz = [0.0; 9];
                for (dst, arg) in xyz.iter_mut().zip(args) {
                    let Ok(value) = arg.parse::<f64>() else { return false; };
                    if !value.is_finite() { return false; }
                    *dst = value;
                }
                let [ax, ay, az, gx, gy, gz, mx, my, mz] = xyz;
                // Script values use board axes. M5Unified 0.3.0 IMU_Class.inl inverts
                // the BMM150's Y/Z on CoreS3; the accel/gyro axes are already aligned.
                let mag = (args.len() == 9).then_some([mx, -my, -mz]);
                hw.bmi270.set_sample([ax, ay, az], [gx, gy, gz], mag);
                true
            }
            ("als", [ch0, ch1, ps]) => {
                let (Ok(ch0), Ok(ch1), Ok(ps)) = (ch0.parse(), ch1.parse(), ps.parse()) else { return false; };
                hw.ltr553.set_sample(ch0, ch1, ps);
                true
            }
            _ => false,
        }
    }
    fn wired_network(&mut self, cycle: VirtualCycle) -> Option<&mut esp_soc::net::VirtualNet> {
        self.lan_module.as_mut().map(|module| module.network(cycle))
    }
    fn take_edges(&mut self) -> Vec<BoardEdge> {
        self.edges.extend(self.lan_module.as_mut().and_then(|module| module.interrupt_edge(self.cycle)));
        if let Some(radio) = &mut self.mbus_radio { radio.edges(self.cycle, &mut self.edges); }
        self.edges.extend(self.usb_module.as_mut().and_then(|module| module.interrupt_edge(self.cycle)));
        if let Some(level) = self.hw.borrow().faces.as_ref().map(Faces::irq_high).filter(|level| *level != self.faces_irq) {
            self.faces_irq = level;
            self.edges.push(BoardEdge { cycle: self.cycle, pin: cores3_faces::IRQ_PIN, level });
        }
        std::mem::take(&mut self.edges)
    }
    fn set_camera_picture(&mut self, picture: Picture) -> Result<(), &'static str> { self.hw.borrow_mut().camera.set_camera_picture(picture) }
    fn camera_preview(&self, w: u32, h: u32) -> Option<Vec<u8>> { self.hw.borrow().camera.camera_preview(w, h) }
    fn camera_frame(&mut self) -> Option<(u32, u32, Arc<Vec<u8>>)> { self.hw.borrow_mut().camera.camera_frame() }
    // M5GFX 0.3.0 board data and M5CoreS3 examples/Basic/camera/camera.ino.
    // The board supplies XCLK independently (pin_xclk = -1 in the sketch).
    fn camera_dvp_pins(&self) -> Option<[u8; 11]> { Some([39, 40, 41, 42, 15, 16, 48, 47, 45, 38, 46]) }
    fn named_pin(&self, name: &str) -> Option<u8> {
        // Legacy m5stackchan panel key injection drives GPIO10 (A) and GPIO9 (B).
        self.stackchan.as_ref()?;
        match name { "a" => Some(10), "b" => Some(9), _ => None }
    }
    fn set_service_property(&mut self, path: &str, property: &str, value: &str) -> bool {
        let mut hw = self.hw.borrow_mut();
        match (path, property) {
            ("/board/imu" | "/board/magnetometer", _) => hw.bmi270.set_service_axis(property, value),
            ("/board/pmic", _) => hw.pmic.set_supply_property(property, value),
            ("/board/dual-kmeter", "temperature-centi-c") =>
                hw.dual_kmeter.as_mut().is_some_and(|meter| meter.set_temperature(value)),
            ("/board/rtc", "unix-time") => hw.rtc.set_unix_time(value),
            ("/board/ltr553", _) => hw.ltr553.set_service_property(property, value),
            ("/board/aw9523", "input-bits") => match value.parse() {
                Ok(bits) => { hw.aw9523.external = bits; true }
                Err(_) => false,
            },
            _ => self.stackchan.as_mut().is_some_and(|base| base.set_service_property(path, property, value)),
        }
    }

    fn service_state(&self) -> Vec<(&'static str, esp_soc::json::Json)> {
        use esp_soc::json::Json;
        let hw = self.hw.borrow();
        let mut pmic = hw.pmic.supply_state().to_vec();
        pmic.push(("registers", Json::register_bytes((0..=255).map(|register| hw.pmic.reg(register)))));
        let mut nodes = vec![
            ("pmic", Json::Obj(pmic.into_iter().map(|(key, value)| (key.into(), value)).collect())),
            ("rtc", Json::object([("registers", Json::register_bytes(hw.rtc.registers().iter().copied())),
                                 ("unix-time", Json::Int(hw.rtc.unix_time()))])),
            ("imu", hw.bmi270.service_state()),
            ("touch", Json::object([("report_reads", Json::counter(hw.touch.reads))])),
            ("panel/controller", Json::object([("pixels_written", Json::counter(hw.panel.pixels_written)),
                                              ("backlight", Json::Bool(hw.backlight)), ("reset", Json::Bool(hw.lcd_in_reset))])),
        ];
        if let Some(meter) = &hw.dual_kmeter { nodes.push(("dual-kmeter", meter.state())); }
        if let Some(module) = &hw.qrcode { nodes.push(("qrcode-module", module.state())); }
        if let Some(module) = &hw.faces { nodes.push(("faces-module", module.state())); }
        if let Some(sensor) = &self.ultrasonic { nodes.push(("ultrasonic-i2c", sensor.borrow().state())); }
        if let Some(unit) = &self.mini_scales { nodes.push(("mini-scales", unit.borrow().state())); }
        if let Some(unit) = &self.servos8 { nodes.push(("8servos", unit.borrow().state())); }
        if let Some(relay) = &self.relay { nodes.push(("relay", relay.state())); }
        if let Some(env) = &self.env { nodes.push(("env", env.state())); }
        if let Some(peer) = &self.modbus { nodes.push(("modbus-rtu", peer.state())); }
        if let Some(peer) = &self.rui3 { nodes.push(("rui3-module", peer.state())); }
        if let Some(unit) = &self.instrument {
            let unit = unit.borrow();
            nodes.push((unit.kind.name(), unit.state()));
        }
        if let Some(peer) = &self.rs232 { nodes.push(("rs232-module", peer.state())); }
        if let Some(gateway) = &self.gateway_h2 { nodes.push((gateway.kind.name(), gateway.state())); }
        if let Some(unit) = &self.dof { nodes.push(("dof", unit.state())); }
        if let Some(module) = &self.usb_module { nodes.push((module.name(), module.state())); }
        if let Some(module) = &self.lan_module { nodes.push(("lan-module", module.state())); }
        if let Some(unit) = &self.pwm_unit { nodes.push((unit.kind.name(), unit.state())); }
        if let Some(module) = &self.drive_module {
            let module = module.borrow();
            nodes.push((module.kind.name(), module.state()));
        }
        if let Some(unit) = &self.port_b_unit { nodes.push((unit.kind.name(), unit.state())); }
        if let Some(unit) = &self.thermal { nodes.push(("thermal-unit", unit.borrow().state())); }
        if let Some(nfc) = &self.nfc { nodes.push(("nfc-unit", nfc.borrow().state())); }
        if let Some(unit) = &self.weight_unit { nodes.push(("weight-unit", unit.state())); }
        if let Some(peer) = &self.zigbee { nodes.push((peer.name(), peer.state())); }
        if let Some(reader) = &self.uhf_rfid { nodes.push(("uhf-rfid-unit", reader.state())); }
        if let Some(state) = self.mbus_radio.as_ref().and_then(|radio| radio.web_state()) { nodes.push(("cap-radio", state)); }
        if let Some(unit) = &self.port_a_unit {
            let unit = unit.borrow();
            nodes.push((unit.kind.name(), unit.state()));
        }
        if let Some(unit) = &self.oled_unit {
            let unit = unit.borrow();
            nodes.push((unit.kind.name(), unit.state()));
        }
        if let Some(unit) = &self.lcd_unit { nodes.push(("lcd-unit", unit.borrow().state())); }
        if let Some(unit) = &self.mqtt_unit { nodes.push((unit.name(), unit.state())); }
        if let Some(display) = &self.display_module {
            nodes.push(("display-module", display.counters()));
        }
        if let Some(modem) = &self.nbiot { nodes.push((modem.chip.name(), modem.state())); }
        if let Some(peer) = &self.e220 { nodes.push(("cap-radio", peer.web_state())); }
        if let Some(present) = self.hall_magnet {
            nodes.push(("hall-effect", Json::object([("output-high", Json::Bool(!present))])));
        }
        if let Some(keyboard) = &self.cardkb { nodes.push(("cardkb", keyboard.borrow().state())); }
        if let Some(sensor) = &self.finger { nodes.push(("finger-unit", sensor.state())); }
        if let Some(sensor) = &self.fingerprint2 { nodes.push(("fingerprint2", sensor.state())); }
        if let Some(unit) = &self.uart_example { nodes.push((unit.kind.key(), unit.state())); }
        if let Some(module) = &hw.audio_module { nodes.push(("audio-module", module.state())); }
        if let Some(base) = &self.stackchan {
            nodes.extend(base.service_state());
            if let Some(mag) = hw.bmi270.magnetometer_state() { nodes.push(("magnetometer", mag)); }
            nodes.push(("ltr553", hw.ltr553.service_state()));
            nodes.push(("aw9523", Json::object([("input-bits", Json::Int(hw.aw9523.external.into()))])));
        }
        if let Some(module) = &self.module_llm { nodes.push(("module-llm", module.state())); }
        nodes
    }
    fn report(&self) -> String {
        let hw = self.hw.borrow_mut();
        let p = &hw.panel;
        let mut report = format!("[emu] cores3: soft-i2c {} transactions; {} RAMWR, {} pixels, madctl={:#x} colmod={:#x} inverted={} on={} sleeping={} lcd_reset={} bbox={:?}; spi {} bytes; aw9523 out={:#06x} dir={:#06x}; gpio events {}",
                self.soft.transactions, p.frames, p.pixels_written, p.madctl, p.colmod, p.inverted, p.on, p.sleeping, hw.lcd_in_reset, p.bbox(), self.spi_bytes,
                hw.aw9523.outputs(), u16::from_le_bytes([hw.aw9523.regs[4], hw.aw9523.regs[5]]), self.gpio_events);
        report += &format!("\n[emu] cores3 power: powered={} backlight_mv={} off_cause={:#04x} off_cycle={:?} on_cause={:#04x} on_cycle={:?}; rtc control2={:#04x} timer_expiry_cycle={:?}",
                hw.pmic.powered(), hw.pmic.backlight_mv(), hw.pmic.off_cause(), hw.pmic.last_off, hw.pmic.on_cause(), hw.pmic.last_on,
                hw.rtc.control2(), hw.rtc.last_timer_expiry);
        if let Some(sd) = &hw.sd { report += &format!("\n{}; ALDO4 {}", sd.report(), if hw.sd_powered() { "on" } else { "off" }); }
        if let Some(base) = &self.stackchan { report += &format!("\n{}", base.report()); }
        report
    }
}

#[cfg(test)]
mod sd_tests {
    use super::*;
    use esp_periph::sdmmc::MemStore;

    fn power(pmic: &mut dyn I2cDevice, enabled: bool) {
        assert!(pmic.start(false) && pmic.write(0x95) && pmic.write(28));
        pmic.stop();
        assert!(pmic.start(false) && pmic.write(0x90) && pmic.write(u8::from(enabled) << 3));
        pmic.stop();
    }

    #[test]
    fn tf_socket_needs_power_cs_and_routed_pins() {
        let mut board = Cores3::new();
        let pins = SpiPins { sclk: 1 << PIN_SPI_SCLK, mosi: 1 << PIN_SPI_MOSI, miso: Some(PIN_CORES3_LCD_DC), cs: 1 << PIN_CORES3_SD_CS };
        let cmd0 = [0x40, 0, 0, 0, 0, 0x95];
        let exchange = |b: &mut Cores3, pins, tx: &[u8], rx| b.spi_transfer_pins(2, pins, tx, rx);
        assert_eq!(exchange(&mut board, pins, &[], 2), [0xff; 2]);
        assert_ne!(board.hw.borrow().aw9523.inputs() & AW_TF_SW, 0);

        board.insert_spi_sd(SdCard::new(Box::new(MemStore(vec![0; 512 << 10]))).unwrap());
        assert_eq!(board.hw.borrow().aw9523.inputs() & AW_TF_SW, 0);
        let mut pmic = board.i2c_devices().into_iter().find(|&(bus, addr, _)| bus == 0 && addr == AXP2101_ADDRESS).unwrap().2;
        exchange(&mut board, pins, &cmd0, 0);
        assert_eq!(exchange(&mut board, pins, &[], 2), [0xff; 2]);

        power(&mut *pmic, true);
        for unrouted in [SpiPins { cs: 0, ..pins }, SpiPins { sclk: 0, ..pins }, SpiPins { mosi: 0, ..pins }] {
            exchange(&mut board, unrouted, &cmd0, 0);
            assert_eq!(exchange(&mut board, pins, &[], 2), [0xff; 2]);
        }
        exchange(&mut board, SpiPins { miso: None, ..pins }, &cmd0, 0);
        assert_eq!(exchange(&mut board, pins, &[], 2), [0xff, 1]);
        exchange(&mut board, pins, &cmd0, 0);
        assert_eq!(exchange(&mut board, SpiPins { miso: Some(34), ..pins }, &[], 2), [0xff; 2]);
        assert_eq!(exchange(&mut board, pins, &[], 2), [0xff; 2]);

        board.gpio_output_at(1, &[], pins.cs, 0);
        exchange(&mut board, pins, &cmd0[..3], 0);
        board.gpio_output_at(2, &[], pins.cs, pins.cs);
        board.gpio_output_at(3, &[], pins.cs, 0);
        exchange(&mut board, pins, &cmd0, 0);
        assert_eq!(exchange(&mut board, pins, &[], 2), [0xff, 1]);

        power(&mut *pmic, false);
        power(&mut *pmic, true);
        exchange(&mut board, pins, &[0x7a, 0, 0, 0, 0, 1], 0); // CMD58 before CMD0
        assert_eq!(exchange(&mut board, pins, &[], 2), [0xff; 2]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ramrd_returns_window_pixels_over_split_spi_reads() {
        for host in [2, 3] {
            let mut board = Cores3::new();
            let write = SpiPins { sclk: 1 << PIN_SPI_SCLK, mosi: 1 << PIN_SPI_MOSI,
                cs: 1 << PIN_CORES3_LCD_CS, miso: None };
            let read = SpiPins { mosi: 0, miso: Some(PIN_SPI_MOSI), ..write };
            board.gpio_changes(&[(PIN_CORES3_LCD_CS, false)]);
            let command = |board: &mut Cores3, cmd, data: &[u8]| {
                board.gpio_changes(&[(PIN_CORES3_LCD_DC, false)]);
                board.spi_transfer_pins(host, write, &[cmd], 0);
                board.gpio_changes(&[(PIN_CORES3_LCD_DC, true)]);
                board.spi_transfer_pins(host, write, data, 0);
            };
            command(&mut board, 0x36, &[0xe8]);
            command(&mut board, 0x2a, &[0, 2, 0, 3]);
            command(&mut board, 0x2b, &[0, 1, 0, 1]);
            command(&mut board, 0x2c, &[0xa9, 0x5d, 0x07, 0xe0]);
            command(&mut board, 0x2e, &[]);
            if host == 3 {
                assert_eq!(board.spi_transfer_pins(host, SpiPins { miso: None, ..read }, &[], 1), [0xff]);
            }
            assert_eq!(board.spi_transfer_pins(host, read, &[], 2), [0, 0xa8]);
            assert_eq!(board.spi_transfer_pins(host, read, &[], 4), [0x28, 0xe8, 0, 0xfc]);
            assert_eq!(board.spi_transfer_pins(host, read, &[], 1), [0]);
            assert_eq!(board.hw.borrow().panel.pixels_written, 2);
            board.gpio_changes(&[(PIN_CORES3_LCD_CS, true)]);
            assert_eq!(board.spi_transfer_pins(host, read, &[], 2), [0xff; 2]);
        }
    }

    #[test]
    fn rddid_is_readable_across_spi_phases_until_deselect() {
        for host in [2, 3] {
            let mut board = Cores3::new();
            let write = SpiPins { sclk: 1 << PIN_SPI_SCLK, mosi: 1 << PIN_SPI_MOSI,
                cs: 1 << PIN_CORES3_LCD_CS, miso: None };
            let read = SpiPins { mosi: 0, miso: Some(PIN_SPI_MOSI), ..write };
            board.gpio_changes(&[(PIN_CORES3_LCD_CS, false), (PIN_CORES3_LCD_DC, false)]);
            board.spi_transfer_pins(host, write, &[0x04], 0);
            board.gpio_changes(&[(PIN_CORES3_LCD_DC, true)]);
            if host == 3 {
                assert_eq!(board.spi_transfer_pins(host, SpiPins { cs: 0, ..read }, &[], 4), [0xff; 4]);
                assert_eq!(board.spi_transfer_pins(host, SpiPins { miso: None, ..read }, &[], 4), [0xff; 4]);
            }
            assert_eq!(board.spi_transfer_pins(host, read, &[], 1), [0xe3]);
            assert_eq!(board.spi_transfer_pins(host, read, &[], 3), [0; 3]);
            board.gpio_changes(&[(PIN_CORES3_LCD_CS, true)]);
            assert_eq!(board.spi_transfer_pins(host, read, &[], 4), [0xff; 4]);
        }
    }
}
