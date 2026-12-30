//! Boards around the SoC. The SoC model emits generic events (GPIO edges, RMT symbol streams,
//! SPI bytes, LCD frames, camera requests); a `BoardModel` interprets them as the devices wired to
//! the pins and offers what the UI and the scripts need back.
use esp_periph::i2c::I2cDevice;

pub type VirtualCycle = u64;

pub struct RmtOutput<'a> {
    pub end_cycle: VirtualCycle,
    pub cycles_per_tick: u64,
    pub config: u32,
    pub carrier: u32,
    pub invert: bool,
    pub symbols: &'a [u32],
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BoardEdge {
    pub cycle: VirtualCycle,
    pub pin: u8,
    pub level: bool,
}

/// Physical routes for a single-lane SPI transaction. Output masks allow mirrored routes.
/// `cs` contains asserted active-low hardware selects and low, enabled software GPIO selects.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct SpiPins {
    pub sclk: u64,
    pub mosi: u64,
    pub miso: Option<u8>,
    pub cs: u64,
}

impl SpiPins {
    /// Clock a selected SPI SD socket. Return None when the clock is unrouted or
    /// CS is high so the board can try other devices on the same controller.
    /// The board must also call deselect on CS rising edges between transactions.
    pub fn transfer_sd(self, socket: SpiPins, card: &mut esp_periph::sdmmc::SpiSdCard,
                       tx: &[u8], rx_len: usize, now_ns: u64) -> Option<Vec<u8>> {
        if self.sclk & socket.sclk == 0 { return None; }
        if self.cs & socket.cs == 0 { card.deselect(); return None; }
        let mut rx = vec![0xff; rx_len];
        let miso = self.miso.is_some() && self.miso == socket.miso;
        let mosi = self.mosi & socket.mosi != 0;
        for i in 0..tx.len().max(rx_len) {
            let input = if mosi { tx.get(i).copied().unwrap_or(0xff) } else { 0xff };
            let output = card.exchange(input, now_ns);
            if miso {
                if let Some(byte) = rx.get_mut(i) { *byte = output; }
            }
        }
        Some(rx)
    }
}

/// LCD_CAM I80 outputs after GPIO matrix routing. Each signal is a GPIO mask.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct LcdI80Pins {
    pub data: [u64; 16],
    pub write: u64,
    pub select: u64,
    pub dc: u64,
    pub width: u8,
}

/// LCD_CAM RGB outputs after GPIO matrix routing. A mask can contain mirrored pads.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct LcdRgbPins {
    pub data: [u64; 16],
    pub pclk: u64,
    pub hsync: u64,
    pub vsync: u64,
    pub de: u64,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct LcdRgbLevels {
    pub hsync: bool,
    pub vsync: bool,
    pub de: bool,
}

/// I2S transducers wired to the same clock pins. PCM levels are digital.
pub struct I2sCodecs {
    pub port: usize, // TX controller
    pub mic_port: usize, // Preferred RX controller for host PCM input
    pub bck: u8, pub ws: u8, pub mck: Option<u8>, pub dout: u8, pub din: u8,
    pub speaker_gain: f32,
    pub mic_lanes: [bool; 2],
}

/// What a board does with the SoC's pin-level activity.
pub trait BoardModel {
    fn name(&self) -> &'static str;
    /// GPIO output level changes, in order.
    fn gpio_changes(&mut self, _changes: &[(u8, bool)]) {}
    /// Output changes at the SoC bus cycle. The drive masks also expose output-enable
    /// transitions (including releasing a low pin), needed by open-drain pulse protocols.
    /// Called immediately after a GPIO output/enable write on chips with pin transport.
    fn gpio_output_at(&mut self, _cycle: VirtualCycle, changes: &[(u8, bool)], _enabled: u64, _output: u64) {
        if !changes.is_empty() { self.gpio_changes(changes); }
    }
    /// A completed RMT transmission, decoded to bits by the peripheral model, with the pin the
    /// GPIO matrix has that channel routed to. Drivers that take a fresh channel per refresh
    /// (the Arduino NeoPixel one does) make the channel meaningless; the pin names the strip.
    fn rmt_frame(&mut self, _pin: u8, _bits: &[bool]) {}
    /// Bytes a GP-SPI master (`host` = 2 or 3) shifted out on MOSI.
    fn spi_tx(&mut self, _host: u8, _data: &[u8]) {}
    /// One complete GP-SPI transaction. The default preserves transmit-only boards and models an
    /// unattached MISO line.
    fn spi_transfer(&mut self, host: u8, tx: &[u8], rx_len: usize) -> Vec<u8> {
        self.spi_tx(host, tx);
        vec![0xff; rx_len]
    }
    /// Opt in to physical SPI routes. Fixed boards avoid route decoding.
    fn uses_spi_pins(&self) -> bool { false }
    /// Pin-aware boards select their devices using these routes and return MISO bytes.
    /// The default preserves the controller-based callback.
    fn spi_transfer_pins(&mut self, host: u8, _pins: SpiPins, tx: &[u8], rx_len: usize) -> Vec<u8> {
        self.spi_transfer(host, tx, rx_len)
    }
    /// Board-wired SPI card socket, if present. Other boards use the SoC's SDMMC slots.
    fn has_spi_sd_slot(&self) -> bool { false }
    fn insert_spi_sd(&mut self, _card: esp_periph::sdmmc::SdCard) {}
    /// Host observations of modeled devices, with canonical paths relative to /board.
    fn service_state(&self) -> Vec<(&'static str, crate::json::Json)> { Vec::new() }
    fn set_service_property(&mut self, _path: &str, _property: &str, _value: &str) -> bool { false }
    /// Enable a deterministic advancing camera fixture on boards that have one.
    fn set_camera_auto_increment(&mut self, _enabled: bool) -> bool { false }
    fn reset_spi_sd_observation(&mut self) {}
    fn spi_sd_state(&self) -> Option<esp_periph::sdmmc::SdMediaState> { None }
    fn set_spi_sd_present(&mut self, _cycle: VirtualCycle, _present: bool) -> bool { false }
    /// Opt in to UART route decoding and receive polling. Cached by `attach_board_devices`.
    fn uses_uart_pins(&self) -> bool { false }
    /// A completed UART byte, with the routing and baud at the FIFO write. Console output is
    /// independent. Inverted signals and bit-level serial timing are not modelled here.
    fn uart_tx(&mut self, _cycle: VirtualCycle, _route: crate::uart::UartRoute, _byte: u8) {}
    /// Completed device-to-chip bytes to deliver at the next device tick. Pin numbers name
    /// chip GPIOs. The callback receives the current bus cycle for pacing. Unrouted input is dropped; a baud mismatch raises UART FRM_ERR.
    /// A board that names a `next_deadline` must count the replies it holds back in it: an idle machine
    /// skips to that cycle, and asks for no input before.
    fn uart_rx(&mut self, _cycle: VirtualCycle) -> Vec<crate::uart::UartInput> { Vec::new() }
    fn gpio_events(&self) -> u64 { 0 }
    /// Devices on the I2C buses: (bus, 7-bit address, device).
    /// A board peer must report its physical (SDA, SCL) pair through
    /// `I2cDevice::pins`, so a controller routed to another board net never
    /// selects it. Two peers may then share an address on different nets.
    fn i2c_devices(&mut self) -> Vec<(u8, u8, Box<dyn I2cDevice>)> { Vec::new() }
    /// Default ADC pad voltages. Host-provided voltage or raw inputs override them.
    fn default_analog_inputs(&self) -> &'static [(u8, f32)] { &[] }
    /// Board-wired I2S codecs, with the current I2C-controlled signal gates.
    fn i2s_codecs(&self) -> Option<I2sCodecs> { None }
    fn i2s_tdm_mic_lanes(&self) -> Option<[bool; 4]> { None }
    /// One-bit delta-sigma speaker wired to an I2S data-out pad.
    fn i2s_buzzer_pin(&self) -> Option<u8> { None }
    /// The buzzer's 32-bit duty samples span two 16-bit DMA slots.
    fn i2s_buzzer_packed_stereo(&self) -> bool { false }
    /// Give the board's camera a picture to look at (RGB888).
    fn set_camera_picture(&mut self, _p: crate::picture::Picture) -> Result<(), &'static str> { Err("no camera on this board") }
    /// Next camera frame in the sensor's register-selected wire format, with its size.
    /// Boards requiring an external clock use `camera_frame_with_clock` instead.
    fn camera_frame(&mut self) -> Option<(u32, u32, std::sync::Arc<Vec<u8>>)> { None }

    /// Small RGB preview of what the camera is looking at (for the UI), if a picture is loaded.
    fn camera_preview(&self, _w: u32, _h: u32) -> Option<Vec<u8>> { None }
    /// A complete frame from the LCD_CAM RGB interface (RGB565 little-endian, `w`x`h`).
    fn lcd_frame(&mut self, _w: u32, _h: u32, _rgb565: &[u8]) {}
    /// Opt in to RGB scan timing and parallel bus data at the physical pads.
    fn uses_lcd_rgb_pins(&self) -> bool { false }
    fn lcd_rgb_levels(&mut self, _cycle: VirtualCycle, _pins: &LcdRgbPins, _levels: LcdRgbLevels) {}
    /// One active DE interval, packed as 8-bit samples or little-endian 16-bit samples.
    fn lcd_rgb_line(&mut self, _cycle: VirtualCycle, _pins: &LcdRgbPins, _width: u8, _samples: &[u8]) {}
    /// GPIO on which this board observes the rising edges of a routed RMT clock.
    fn rmt_clock_pin(&self) -> Option<u8> { None }
    fn rmt_clock_rise(&mut self, _cycle: VirtualCycle) {}
    /// MIPI-DSI generic or DCS command carried over the board's DSI lanes.
    fn dsi_write(&mut self, _channel: u8, _dtype: u8, _data: &[u8]) {}
    /// The panel's payload, to be read through the host's RX FIFO.
    fn dsi_read(&mut self, _channel: u8, _dtype: u8, _request: &[u8], _len: usize) -> Vec<u8> { Vec::new() }
    /// A frame transferred through the DSI video bridge. Pixels occupy 2 or 3 bytes.
    fn dsi_frame(&mut self, _w: u32, _h: u32, _bpp: usize, _data: &[u8]) {}
    /// The board's display for the UI/PNG: (width, height, RGB565 pixels, change counter).
    fn display(&self) -> Option<(u32, u32, Vec<u16>, u64)> { None }
    /// Completed display frames (for the UI's statistics line).
    fn display_frames(&self) -> u64 { 0 }
    /// Rotation in degrees for presenting a portrait application. The display pixels
    /// themselves always remain in the board's glass coordinates.
    fn display_rotation(&self) -> i8 { 0 }
    /// On-demand frame from the optional HDMI Display Module.
    fn display_module_frame(&self) -> crate::json::Json { crate::json::Json::Null }
    /// Cheap change counter of the display (`display().3` without building the frame).
    fn display_version(&self) -> u64 { 0 }
    /// Prefer waiting one push interval for a quiet pixel stream. The UI still publishes on
    /// the next opportunity during continuous changes so animation cannot starve.
    fn display_quiet_push(&self) -> bool { false }
    /// Page pushes (display, audio, input poll) per emulated second. A panel that is drawn on
    /// interactively wants more than the default; one that rescans a large frame does not.
    fn display_push_hz(&self) -> u64 { 50 }
    /// Opt in to interactive host publication before execution. Returns false if unsupported.
    fn set_smooth_display(&mut self, _on: bool) -> bool { false }
    /// Select a scripted IMU motion (0 = still) before execution. Returns false if unsupported.
    fn set_imu_motion(&mut self, _mode: u32) -> bool { false }
    /// The scripted IMU motion selected by `set_imu_motion` (0 when unsupported).
    fn imu_motion(&self) -> u32 { 0 }
    /// Raw display memory for a debug PNG: (pixels, columns, rows).
    fn gram(&self) -> Option<(Vec<u16>, usize, usize)> { None }
    /// LED ring / strip: colours and a change counter.
    fn leds(&self) -> Option<(&[[u8; 3]], u64)> { None }
    /// Addressable LED modules besides `leds()`, each with the port it sits in and a change
    /// counter: (id, colours, updates). The UI draws one square grid per entry.
    fn led_grids(&self) -> Vec<(&'static str, &[[u8; 3]], u64)> { Vec::new() }
    /// Touch input from the UI (panel coordinates).
    fn touch(&mut self, _x: u16, _y: u16, _down: bool) {}
    /// Touch input observed at a specific bus horizon. Untimed boards use the ordinary input path.
    fn touch_at(&mut self, _cycle: VirtualCycle, x: u16, y: u16, down: bool) { self.touch(x, y, down); }
    /// The (pin, level) a touch controller's interrupt line takes after the last `touch` call, for
    /// boards whose controller pulls an input low while touched (CYD: XPT2046 T_IRQ on GPIO 36).
    fn touch_irq(&self) -> Option<(u8, bool)> { None }
    /// Resolve a released open-drain GPIO through the modeled pad pulls.
    fn open_drain_readback(&self) -> bool { false }
    /// Current board-driven GPIO input levels, used to reconnect a persistent board after reset.
    fn input_levels(&self) -> Vec<(u8, bool)> { Vec::new() }
    /// GPIO pins the board pulls low (bit n = GPIO n), so an undriven pad reads low there rather
    /// than high: a motor or LED driver whose gate has a pull-down. Chips that resolve undriven
    /// pads for the board (the S31) use it.
    fn pull_downs(&self) -> u64 { 0 }
    /// Whether GPIO edge polling is needed. Cached by `attach_board_devices`.
    fn uses_gpio_edges(&self) -> bool { true }
    /// Use instruction-sized, unmodeled quanta for GPIO pulse decoding, overriding timing models.
    fn uses_gpio_waveform(&self) -> bool { false }
    /// Earliest autonomous transition strictly after the board's current cycle.
    fn next_deadline(&self) -> Option<VirtualCycle> { None }
    /// Advance monotonically through every board transition due by `cycle`.
    fn advance_to(&mut self, _cycle: VirtualCycle) {}
    /// Host GPIO drives to release after advancing the board.
    fn released_inputs(&mut self) -> Vec<u8> { Vec::new() }
    /// GPIO edges due by the last advance, including synchronous output responses.
    /// GPIO reads drain these even without elapsed cycles; retain future edges until due.
    fn take_edges(&mut self) -> Vec<BoardEdge> { Vec::new() }
    /// A pin by the name scripts and the UI use (`btn1`, `sw`, ...).
    fn named_pin(&self, _name: &str) -> Option<u8> { None }
    /// The rotary encoder's (CLK, DT) pins, if there is one.
    fn encoder(&self) -> Option<(u8, u8)> { None }
    /// Present StackChan joint angles and UART transaction count, once the guest drives the servos.
    fn servo_observation(&self) -> Option<([f64; 2], u64)> { None }
    /// Lines for the end-of-run report.
    fn report(&self) -> String { String::new() }
    /// Opt-in software drive after GPIO/IO_MUX writes and board attachment (including reset).
    /// Unlike raw latch changes, this observes route, mux and enable-only transitions.
    /// `uses_gpio_waveform` enables this callback as well as instruction-sized scheduling.
    /// Peripheral-generated waveforms remain on their existing callbacks.
    fn gpio_waveform_at(&mut self, _cycle: VirtualCycle, _routes: crate::pins::PinRoutes<'_>) {}
    /// Lazy physical clock query; called by the capture adapter, never polled per tick.
    /// The callback returns routed PWM frequency and duty (0..=65535) at a GPIO.
    /// Appended to preserve the existing board vtable's hot-call offsets.
    fn camera_frame_with_clock(&mut self, _clock: &dyn Fn(u8) -> Option<(f64, u32)>) -> Option<(u32, u32, std::sync::Arc<Vec<u8>>)> { self.camera_frame() }
    /// Advance scheduled inputs, querying a physical clock only on boards that need it.
    /// This replaces the existing advance call, not an additional producer poll.
    fn advance_inputs_with_clock(&mut self, cycle: VirtualCycle, _clock: &dyn Fn(u8) -> Option<(f64, u32)>) { self.advance_to(cycle); }
    /// Parallel camera wiring: D0..D7, PCLK, HREF, VSYNC. None on camera-free boards.
    fn camera_dvp_pins(&self) -> Option<[u8; 11]> { None }
    /// Most recent unclaimed scheduled camera falling edge, never a forced-low edge.
    /// Claiming prevents restart from replaying the same physical frame.
    fn camera_frame_start(&mut self, _claim: bool) -> Option<VirtualCycle> { None }
    /// Physical route changes invalidate the fresh-frame opportunity.
    fn invalidate_camera_frame_start(&mut self) {}
    /// Give the board's camera already-encoded baseline JPEG, delivered verbatim while the
    /// sensor outputs JPEG. Refusal (malformed, wrong size) keeps the previous input.
    fn set_camera_jpeg(&mut self, _jpeg: crate::picture::Jpeg) -> Result<(), crate::picture::JpegError> { Err(crate::picture::JpegError::Unsupported) }
    /// Whether `camera_frame_with_clock` currently returns one whole JPEG file (its length
    /// is the file's) rather than `w`x`h` raw pixels. Queried only by capture adapters.
    fn camera_frame_is_jpeg(&self) -> bool { false }
    /// A frame from a CSI-2 sensor, including the data type used by the receiver.
    fn csi_frame(&mut self) -> Option<crate::camera::CsiFrame> { None }

    /// A board-specific host input from an action script line `<t> <verb> <args...>` the generic
    /// parser does not know (a PMIC key, injected sensor values). Called at the scripted time with
    /// the board's current bus cycle; false = not this board's verb. `accepts_command` is asked at
    /// parse time so an unknown verb stays a script error.
    fn board_command(&mut self, _cycle: VirtualCycle, _verb: &str, _args: &[&str]) -> bool { false }
    fn accepts_command(&self, _verb: &str) -> bool { false }
    /// SoC supply from an external PMIC. None for boards without a switched supply.
    fn soc_powered(&self) -> Option<bool> { None }
    /// Observe software pad routing without requesting instruction-sized GPIO timing.
    fn observes_gpio_pads(&self) -> bool { self.uses_gpio_waveform() }
    /// Observe routed LEDC PWM frequency and duty after the peripheral advances.
    fn observes_ledc(&self) -> bool { false }
    fn ledc_output_at(&mut self, _cycle: VirtualCycle, _pwm: &dyn Fn(u8) -> Option<(f64, u32)>) {}
    /// Physical PDM microphone pins (clock, data). PCM enters after the
    /// controller's PDM decimator only while the guest selects this route.
    fn pdm_mic(&self) -> Option<(u8, u8)> { None }
    /// SPI physical receive length before byte rounding, for slaves with
    /// a sub-byte dummy phase. The receive buffer still contains whole bytes.
    fn spi_transfer_pins_bits(&mut self, host: u8, pins: SpiPins, tx: &[u8], rx_bits: usize) -> Vec<u8> {
        self.spi_transfer_pins(host, pins, tx, rx_bits.div_ceil(8))
    }
    /// GPIO that receives the camera master clock, if required for parallel capture.
    fn camera_xclk_pin(&self) -> Option<u8> { None }
    fn i2s_buzzer_audio(&mut self, _rate: u32, _samples: &mut [i16]) {}
    /// Samples emitted by a board-owned oscillator, such as an I2C expander's PWM.
    fn board_audio(&self) -> (&[i16], u32) { (&[], 0) }
    /// Maximum number of consumed RMT symbols retained for this board per transfer.
    /// Zero keeps the default single-block view.
    fn rmt_symbol_capture_limit(&self) -> usize { 0 }
    /// Observe a completed RMT transfer routed to this pin.
    fn rmt_symbols(&mut self, _pin: u8, _tick_hz: u32, _symbols: &[u32]) {}
    /// Observe the timing and carrier of a completed single-block RMT transfer.
    fn rmt_output_at(&mut self, _pin: u8, _output: RmtOutput<'_>) {}
    /// Completed LCD_CAM I80 data phase, in physical bus byte order.
    fn lcd_i80_data(&mut self, _pins: LcdI80Pins, _data: &[u8]) {}
    /// Piezo element wired straight to a serialized single-bit I2S stream.
    fn i2s_bitstream_pin(&self) -> Option<u8> { None }
    /// Flush the final paired-radio transmissions and report transport failures.
    fn finish_radio_peer(&mut self) -> std::io::Result<()> { Ok(()) }
    /// Network behind an explicitly attached SPI Ethernet controller.
    fn wired_network(&mut self, _cycle: VirtualCycle) -> Option<&mut crate::net::VirtualNet> { None }
}

pub type Board = Box<dyn BoardModel>;

/// A bare module: nothing on the pins, console only.
pub struct NoBoard;
impl BoardModel for NoBoard {
    fn name(&self) -> &'static str { "none" }
    fn uses_gpio_edges(&self) -> bool { false }
}

#[cfg(test)]
mod tests {
    use super::*;
    use esp_periph::sdmmc::{MemStore, SdCard, SpiSdCard};

    #[test]
    fn dedicated_sd_pins_route_commands_and_release_miso() {
        let sd = SpiPins { sclk: 1 << 40, mosi: 1 << 14, miso: Some(39), cs: 1 << 12 };
        let mut card = SpiSdCard::new(SdCard::new(Box::new(MemStore(vec![0; 1 << 20]))).unwrap());
        let cmd0 = [0x40, 0, 0, 0, 0, 0x95];
        let lcd = SpiPins { sclk: 1 << 36, ..sd };
        assert_eq!(lcd.transfer_sd(sd, &mut card, &cmd0, 0, 0), None);
        let wrong_mosi = SpiPins { mosi: 0, ..sd };
        assert_eq!(wrong_mosi.transfer_sd(sd, &mut card, &cmd0, 8, 0).unwrap(), [0xff; 8]);
        assert_eq!(sd.transfer_sd(sd, &mut card, &cmd0[..3], 0, 0).unwrap(), []);
        let deselected = SpiPins { sclk: sd.sclk | lcd.sclk, cs: 1 << 37, ..sd };
        assert_eq!(deselected.transfer_sd(sd, &mut card, &[], 1, 0), None);
        assert_eq!(sd.transfer_sd(sd, &mut card, &cmd0[3..], 8, 0).unwrap(), [0xff; 8]);
        let wrong_miso = SpiPins { miso: Some(38), ..sd };
        assert_eq!(wrong_miso.transfer_sd(sd, &mut card, &cmd0, 6, 0).unwrap(), [0xff; 6]);
        assert!(sd.transfer_sd(sd, &mut card, &[], 8, 0).unwrap().contains(&1), "CMD0 R1 idle");
    }
}
