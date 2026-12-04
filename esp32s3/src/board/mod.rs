//! Boards around the ESP32-S3. The SoC model emits generic events (GPIO edges, RMT symbol
//! streams, SPI bytes, LCD_CAM frames, I2S samples); a `BoardModel` interprets them as the
//! devices wired to the pins. One file per board; the device models they share (DCS panels,
//! WS2812 chains, bit-banged SPI) live in `esp_soc::devices`.
//!
//! - `Atech14` — the Atech 14-port motherboard with the Knob, Light Grid and TFT modules
//! - `WaveshareCam` — ESP32-S3-CAM-OV5640
//! - `WaveshareLcd4b` — ESP32-S3-Touch-LCD-4B
//! - `WaveshareAmoled18V2` — ESP32-S3-Touch-AMOLED-1.8 V2
//! - `StopWatch` — M5Stack StopWatch
//! - `Cores3` — M5Stack CoreS3
//! - `NoBoard` — a bare module: nothing on the pins (any ESP32-S3 firmware, console only)
pub use esp_soc::board::{Board, BoardEdge, BoardModel, NoBoard, VirtualCycle};

mod external_display;
pub use external_display::external_display;
mod atom_s3;
mod atom_s3_panel;
mod atom_s3_camera;
pub mod atech14;
mod cardputer;
mod cardputer_keys;
pub mod cardputer_adv;
mod cardputer_adv_ir;
mod cardputer_adv_cap;
pub mod cores3;
mod cores3_audio_module;
mod cores3_dual_kmeter;
mod cores3_dof;
mod cores3_e220;
mod cores3_env;
mod cores3_faces;
mod cores3_8servos;
mod cores3_mini_scales;
mod cores3_pwm_units;
mod cores3_port_b_units;
mod cores3_thermal;
mod cores3_nfc;
pub use cores3_nfc::external_nfc;
mod cores3_uhf_rfid;
mod cores3_zigbee;
mod cores3_qrcode;
mod cores3_modbus;
mod cores3_rui3;
mod cores3_instruments;
mod cores3_rs232;
mod cores3_gateway_h2;
mod cores3_port_a_units;
mod cores3_lcd_unit;
mod cores3_display_module;
mod cores3_oled_units;
mod cores3_mqtt_units;
mod cores3_nbiot;
mod cores3_unit_examples;
mod cores3_drive_modules;
mod cores3_usb_module;
mod cores3_lan_module;
mod w5500_macraw;
mod module_llm;
mod dial;
mod i2c_wiring;
mod pm1_wiring;
mod sticks3;
use esp_soc::devices::soft_i2c;
mod spi_lcd;

mod paper_i2c;
mod paper_parallel;
mod paper_spi;
pub use paper_spi::PaperSpi;
pub mod stopwatch;
mod stamplc;
mod stamplc_modbus;
mod cores3_cardkb;
mod cores3_finger;
mod cores3_fingerprint2;
mod cores3_uart_examples;
mod stackchan;
mod chain_captain;
pub mod waveshare_amoled18;
pub mod waveshare_cam;
pub mod waveshare_lcd4b;

pub use atech14::*;
pub use cardputer_adv::*;
pub use cores3::*;
pub use stopwatch::*;
pub use waveshare_amoled18::*;
pub use waveshare_cam::*;
pub use waveshare_lcd4b::*;

/// Board by name: `atech14` (default), `none`, `stopwatch` or a supported Waveshare board.
pub fn make_board(name: &str) -> Option<Board> {
    use atom_s3::{AtomBoard, AtomS3};
    let atoms = [AtomBoard::Lite, AtomBoard::S3, AtomBoard::S3Gc9107, AtomBoard::U, AtomBoard::R,
                 AtomBoard::RGc9107, AtomBoard::Voice, AtomBoard::Cam, AtomBoard::M12];
    if let Some(board) = atoms.into_iter().find(|board| board.name() == name) {
        return Some(Box::new(AtomS3::new(board)));
    }
    match name {
        "atech14" | "atech" => Some(Box::new(Atech14::new())),
        "none" | "bare" => Some(Box::new(NoBoard)),
        "sticks3" | "m5stack-sticks3" => Some(Box::new(sticks3::StickS3::new())),
        "paperdiy" | "m5stack-paperdiy" => Some(Box::new(paper_parallel::PaperParallel::new(true))),
        "papers3" | "m5stack-papers3" => Some(Box::new(paper_parallel::PaperParallel::new(false))),
        "papermono" | "m5stack-papermono" => Some(Box::new(PaperSpi::mono(None).ok()?)),
        "papercolor" | "m5stack-papercolor" => Some(Box::new(PaperSpi::color())),
        "stopwatch" | "m5stack-stopwatch" => Some(Box::new(StopWatch::new())),
        "cardputer" | "m5stack-cardputer" => Some(Box::new(cardputer::Cardputer::new())),
        "cardputer-adv" | "m5stack-cardputer-adv" => Some(Box::new(CardputerAdv::new())),
        "m5stack-cardputer-adv+cc1101" => Some(Box::new(CardputerAdv::new().with_web_cap("cc1101").ok()?)),
        "m5stack-cardputer-adv+lora1262" => Some(Box::new(CardputerAdv::new().with_web_cap("lora1262").ok()?)),
        "m5stack-cardputer-adv+lora868" => Some(Box::new(CardputerAdv::new().with_web_cap("lora868").ok()?)),
        "dial" | "m5stack-dial" => Some(Box::new(dial::Dial::new())),
        "stackchan" | "m5stack-stackchan" => Some(Box::new(Cores3::stackchan())),
        "chain-captain" | "m5stack-chain-captain" => Some(Box::new(chain_captain::ChainCaptain::new())),
        "stamplc" | "m5stack-stamplc" => Some(Box::new(stamplc::StamPlc::new())),
        "cores3" | "m5stack-cores3" => Some(Box::new(Cores3::new())),
        "m5stack-cores3+cardkb" => Some(Box::new(Cores3::new().with_cardkb())),
        "m5stack-cores3+dual-kmeter" => Some(Box::new(Cores3::new().with_dual_kmeter())),
        "m5stack-cores3+acssr-rtu" => Some(Box::new(Cores3::new().with_modbus(cores3_modbus::Role::Acssr))),
        "m5stack-cores3+byteswitch" => Some(Box::new(Cores3::new().with_port_a_unit(cores3_port_a_units::Kind::ByteSwitch))),
        "m5stack-cores3+step16" => Some(Box::new(Cores3::new().with_port_a_unit(cores3_port_a_units::Kind::Step16))),
        "m5stack-cores3+ncir2" => Some(Box::new(Cores3::new().with_port_a_unit(cores3_port_a_units::Kind::Ncir2))),
        "m5stack-cores3+bldc-driver" => Some(Box::new(Cores3::new().with_port_a_unit(cores3_port_a_units::Kind::BldcDriver))),
        "m5stack-cores3+hbridge" => Some(Box::new(Cores3::new().with_port_a_unit(cores3_port_a_units::Kind::Hbridge))),
        "m5stack-cores3+glass" => Some(Box::new(Cores3::new().with_oled_unit(cores3_oled_units::Kind::Glass))),
        "m5stack-cores3+glass2" => Some(Box::new(Cores3::new().with_oled_unit(cores3_oled_units::Kind::Glass2))),
        "m5stack-cores3+mini-oled" => Some(Box::new(Cores3::new().with_oled_unit(cores3_oled_units::Kind::MiniOled))),
        "m5stack-cores3+display-module" => Some(Box::new(Cores3::new().with_display_module())),
        "m5stack-cores3+lcd-unit" => Some(Box::new(Cores3::new().with_lcd_unit())),
        "m5stack-cores3+oled" => Some(Box::new(Cores3::new().with_oled_unit(cores3_oled_units::Kind::Oled))),
        "m5stack-cores3+hall-effect" => Some(Box::new(Cores3::new().with_hall_effect())),
        "m5stack-cores3+module-16340" => Some(Box::new(Cores3::new().with_instrument(cores3_instruments::Kind::Battery))),
        "m5stack-cores3+pps-module" => Some(Box::new(Cores3::new().with_instrument(cores3_instruments::Kind::Pps))),
        "m5stack-cores3+rs232-module" => Some(Box::new(Cores3::new().with_rs232())),
        "m5stack-cores3+espnow-echo" => Some(Box::new(Cores3::new().with_espnow_fixture())),
        "m5stack-cores3+gateway-h2-unit" => Some(Box::new(Cores3::new().with_gateway_h2(cores3_gateway_h2::Kind::Unit))),
        "m5stack-cores3+gateway-h2-module" => Some(Box::new(Cores3::new().with_gateway_h2(cores3_gateway_h2::Kind::Module))),
        "m5stack-cores3+rui3-module" => Some(Box::new(Cores3::new().with_rui3())),
        "m5stack-cores3+e220-433" => Some(Box::new(Cores3::new().with_e220())),
        "m5stack-cores3+dof6" => Some(Box::new(Cores3::new().with_dof(cores3_dof::Kind::Six))),
        "m5stack-cores3+dof9" => Some(Box::new(Cores3::new().with_dof(cores3_dof::Kind::Nine))),
        "m5stack-cores3+dof10" => Some(Box::new(Cores3::new().with_dof(cores3_dof::Kind::Ten))),
        "m5stack-cores3+bmm350" => Some(Box::new(Cores3::new().with_dof(cores3_dof::Kind::Magnetometer))),
        "m5stack-cores3+cc1101" => Some(Box::new(Cores3::new().with_mbus_radio(cardputer_adv_cap::CoreS3Radio::Cc1101))),
        "m5stack-cores3+lora868-sx1276" => Some(Box::new(Cores3::new().with_mbus_radio(cardputer_adv_cap::CoreS3Radio::LoRa868Sx1276))),
        "m5stack-cores3+lora868-v12" => Some(Box::new(Cores3::new().with_mbus_radio(cardputer_adv_cap::CoreS3Radio::LoRa868V12))),
        "m5stack-cores3+lora1262" => Some(Box::new(Cores3::new().with_mbus_radio(cardputer_adv_cap::CoreS3Radio::LoRa1262))),
        "m5stack-cores3+dc-motor-module" => Some(Box::new(Cores3::new().with_drive_module(cores3_drive_modules::Kind::DcMotor))),
        "m5stack-cores3+fan-module" => Some(Box::new(Cores3::new().with_drive_module(cores3_drive_modules::Kind::Fan))),
        "m5stack-cores3+lan-module" => Some(Box::new(Cores3::new().with_lan_module())),
        "m5stack-cores3+usb-module-gpio" => Some(Box::new(Cores3::new().with_usb_module(esp_periph::usb_otg::Max3421eFixture::Gpio))),
        "m5stack-cores3+usb-module-mouse" => Some(Box::new(Cores3::new().with_usb_module(esp_periph::usb_otg::Max3421eFixture::Mouse))),
        "m5stack-cores3+key-unit" => Some(Box::new(Cores3::new().with_port_b_unit(cores3_port_b_units::Kind::Key))),
        "m5stack-cores3+fader-unit" => Some(Box::new(Cores3::new().with_port_b_unit(cores3_port_b_units::Kind::Fader))),
        "m5stack-cores3+nfc-unit" => Some(Box::new(Cores3::new().with_nfc())),
        "m5stack-cores3+flashlight-unit" => Some(Box::new(Cores3::new().with_port_b_unit(cores3_port_b_units::Kind::Flashlight))),
        "m5stack-cores3+rf433t-unit" => Some(Box::new(Cores3::new().with_port_b_unit(cores3_port_b_units::Kind::Rf433t))),
        "m5stack-cores3+watering-unit" => Some(Box::new(Cores3::new().with_port_b_unit(cores3_port_b_units::Kind::Watering))),
        "m5stack-cores3+grove2grove-unit" => Some(Box::new(Cores3::new().with_port_b_unit(cores3_port_b_units::Kind::Grove2Grove))),
        "m5stack-cores3+catch-unit" => Some(Box::new(Cores3::new().with_pwm_unit(cores3_pwm_units::Kind::Catch))),
        "m5stack-cores3+thermal-unit" => Some(Box::new(Cores3::new().with_thermal())),
        "m5stack-cores3+uhf-rfid-unit" => Some(Box::new(Cores3::new().with_uhf_rfid())),
        "m5stack-cores3+weight-unit" => Some(Box::new(Cores3::new().with_weight_unit())),
        "m5stack-cores3+zigbee-unit" => Some(Box::new(Cores3::new().with_zigbee(1))),
        "m5stack-cores3+zigbee-module" => Some(Box::new(Cores3::new().with_zigbee(2))),
        "m5stack-cores3+servo180" => Some(Box::new(Cores3::new().with_pwm_unit(cores3_pwm_units::Kind::Servo180))),
        "m5stack-cores3+servo360" => Some(Box::new(Cores3::new().with_pwm_unit(cores3_pwm_units::Kind::Servo360))),
        "m5stack-cores3+mqtt-unit" => Some(Box::new(Cores3::new().with_mqtt_unit(cores3_mqtt_units::Kind::Mqtt))),
        "m5stack-cores3+mqttpoe-unit" => Some(Box::new(Cores3::new().with_mqtt_unit(cores3_mqtt_units::Kind::MqttPoe))),
        "m5stack-cores3+sim7020" => Some(Box::new(Cores3::new().with_nbiot(cores3_nbiot::Chip::Sim7020))),
        "m5stack-cores3+sim7028" => Some(Box::new(Cores3::new().with_nbiot(cores3_nbiot::Chip::Sim7028))),
        "m5stack-cores3+modbus-rtu-master" => Some(Box::new(Cores3::new().with_modbus(cores3_modbus::Role::GuestMaster))),
        "m5stack-cores3+modbus-rtu-slave" => Some(Box::new(Cores3::new().with_modbus(cores3_modbus::Role::GuestSlave))),
        "m5stack-cores3+finger-unit" => Some(Box::new(Cores3::new().with_finger())),
        "m5stack-cores3+fingerprint2" => Some(Box::new(Cores3::new().with_fingerprint2())),
        "m5stack-cores3+laser-tx" => Some(Box::new(Cores3::new().with_uart_example(cores3_uart_examples::Kind::LaserTx))),
        "m5stack-cores3+midi-unit" => Some(Box::new(Cores3::new().with_uart_example(cores3_uart_examples::Kind::Midi))),
        "m5stack-cores3+synth-unit" => Some(Box::new(Cores3::new().with_uart_example(cores3_uart_examples::Kind::Synth))),
        "m5stack-cores3+ecg-module" => Some(Box::new(Cores3::new().with_uart_example(cores3_uart_examples::Kind::Ecg))),
        "m5stack-cores3+asr-unit" => Some(Box::new(Cores3::new().with_uart_example(cores3_uart_examples::Kind::Asr))),
        "m5stack-cores3+ultrasonic-i2c" => Some(Box::new(Cores3::new().with_ultrasonic())),
        "m5stack-cores3+relay" => Some(Box::new(Cores3::new().with_relay())),
        "m5stack-cores3+8servos" => Some(Box::new(Cores3::new().with_servos8())),
        "m5stack-cores3+mini-scales" => Some(Box::new(Cores3::new().with_mini_scales())),
        "m5stack-cores3+qrcode-module" => Some(Box::new(Cores3::new().with_qrcode_module())),
        "m5stack-cores3+pdm-unit" => Some(Box::new(Cores3::new().with_pdm_unit())),
        "m5stack-cores3+audio-module" => Some(Box::new(Cores3::new().with_audio_module())),
        "m5stack-cores3+env-pro" => Some(Box::new(Cores3::new().with_env(cores3_env::EnvKind::EnvPro))),
        "m5stack-cores3+env-iii" => Some(Box::new(Cores3::new().with_env(cores3_env::EnvKind::EnvIii))),
        "m5stack-cores3+faces-calculator" => Some(Box::new(Cores3::new().with_faces(cores3_faces::FacesKind::Calculator))),
        "m5stack-cores3+faces-keyboard" => Some(Box::new(Cores3::new().with_faces(cores3_faces::FacesKind::Keyboard))),
        "m5stack-cores3+faces-gamepad" => Some(Box::new(Cores3::new().with_faces(cores3_faces::FacesKind::Gamepad))),
        "waveshare-cam" | "waveshare" => Some(Box::new(WaveshareCam::new())),
        "waveshare-lcd4b" | "lcd4b" => Some(Box::new(WaveshareLcd4b::new())),
        "waveshare-amoled18-v2" | "amoled18-v2" => Some(Box::new(WaveshareAmoled18V2::new())),
        _ => None,
    }
}
