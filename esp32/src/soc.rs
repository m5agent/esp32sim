use crate::bus::SocBus;
use crate::periph::{self, Peripherals};
use esp_periph::Misc;
use esp_soc::{BoardModel, CoreState, Soc};
use xtensa_lx7::state::ps;
use xtensa_lx7::Cpu;

pub struct Esp32;
pub type Machine = esp_soc::Machine<Esp32>;
pub fn machine(mac: [u8; 6], flash_size: usize) -> Machine {
    let mut m = Machine::new(mac, SocBus::new(flash_size, mac));
    m.set_debug(&esp_soc::DebugFlags::from_env());
    m
}

impl Soc for Esp32 {
    type Core = Cpu;
    type Bus = SocBus;
    const NAME: &'static str = "esp32";
    const BOOTLOADER_OFFSET: usize = 0x1000;
    const ROM_ELF: &'static str = "esp32_rev300_rom.elf";
    const CPU_HZ: u64 = periph::CPU_HZ;
    const CORES: usize = 2;
    const IDLE_CHUNK: u64 = 512;
    const ROM_DATA_TABLE: &'static [&'static str] = &["_data_start"];
    fn function_hooks(bus: &SocBus) -> &[u32] { &bus.ble.hooks }
    fn function_hook(core: &mut Cpu, bus: &mut SocBus) -> bool { crate::ble::intercept(core, bus) }
    fn new_core(i: usize) -> Cpu {
        let mut c = Cpu::new(if i == 0 { 0xcdcd } else { 0xabab });
        c.lx6 = true;
        c.configid = [0xC2BC_FFFE, 0x1CC5_FE96];
        c
    }
    fn reset_core(c: &mut Cpu, _i: usize) { c.reset(); }
    #[inline]
    fn reset_core_with_bus(c: &mut Cpu, bus: &mut SocBus, i: usize) {
        Self::reset_core(c, i);
        if bus.deep_sleep {
            c.waiting = true;
            c.intenable = 0;
            c.interrupt = 0;
        }
        // Reset erases external levels and edge history. The release write may have
        // been presented in the previous round, before the scheduler performs reset.
        bus.irq_dirty = true;
    }
    fn boot_core(c: &mut Cpu, entry: u32) {
        c.reset();
        c.pc = entry;
        c.ps = ps::WOE | ps::UM;
        c.vecbase = 0x4000_0000;
        c.set_ar(1, 0x3ffe_0000);
    }
    fn irqs(bus: &SocBus, out: &mut [u32]) {
        bus.periph.all_cpu_lines(out);
    }
    fn peripheral_event(bus: &SocBus, cores: &mut [Cpu]) {
        if bus.deep_sleep {
            // The digital domain loses CPU state; park its snapshots using the existing
            // idle path. Only an RTC wake/system reset may release them, never a digital
            // interrupt (including an already latched NMI or local CCOMPARE timer).
            for core in cores {
                core.waiting = true;
                core.intenable = 0;
                core.interrupt = 0;
            }
        }
    }
    const CORE0_CAN_HOLD: bool = true;

    fn core_state(bus: &SocBus, core: usize) -> CoreState {
        if bus.light_sleep { return CoreState::Held; }
        if core == 0 {
            CoreState::Running
        } else {
            let (clock, reset, stall) = bus.periph.dport.core1_control();
            if reset { CoreState::Reset } else if clock && !stall { CoreState::Running } else { CoreState::Held }
        }
    }
}

impl esp_soc::SocBus for SocBus {
    fn set_psram_size(&mut self, bytes: usize) -> Result<(), String> { self.configure_psram(bytes) }
    fn enable_ble(&mut self, elf: &esp_soc::elf::Elf) -> Result<(), String> {
        self.ble.enable(&elf.by_name, elf.symbol_sizes.get("esp_bt_controller_init").copied().unwrap_or(0), &<Self as esp_soc::ble::vhci::VhciBus>::abi())
    }
    fn ble_enabled(&self) -> bool { !self.ble.hooks.is_empty() }
    fn ble_pending_commands(&self) -> usize { self.ble.session.pending_commands() }
    fn ble_command(&mut self, command: &str) -> Result<(), String> { self.ble.command(command, self.cycles, periph::CPU_HZ) }
    fn ble_keep_log(&mut self) { self.ble.lines.keep(); }
    fn ble_log_take(&mut self) -> Option<String> { self.ble.lines.take() }
    fn ble_nearby(&mut self, list: Vec<esp_soc::ble::peer::Nearby>) -> Result<(), String> { self.ble.set_nearby(list, self.cycles, periph::CPU_HZ) }
    fn set_net_tap(&mut self, tap: esp_soc::netcap::NetTap) -> Result<(), String> {
        self.periph.wifi.link.set_tap(tap);
        Ok(())
    }
    fn add_wifi_ap(&mut self, cfg: esp_soc::wifi::ApConfig) -> Result<(), String> {
        self.periph.wifi.link.add_ap(cfg, &self.debug)
    }
    fn attach_wifi_station(&mut self, cfg: esp_soc::wifi::sta::StaConfig) -> Result<(), String> {
        let log = self.debug.has("wifi-frames");
        self.periph.wifi.link.attach_station(esp_soc::wifi::sta::VirtualSta::new(cfg, log))
    }
    fn wifi_link(&self) -> Option<&esp_soc::wifi::StationLink> { Some(&self.periph.wifi.link) }
    fn wifi_link_mut(&mut self) -> Option<&mut esp_soc::wifi::StationLink> { Some(&mut self.periph.wifi.link) }
    fn attach_wifi(&mut self, cfg: esp_soc::wifi::ApConfig, nat: Option<esp_soc::nat::Nat>) -> Result<(), String> {
        self.periph.wifi.link.attach_new(cfg, nat, &self.debug);
        Ok(())
    }
    fn wifi_nearby(&mut self, list: Vec<esp_soc::wifi::BeaconAp>) -> Result<Vec<(esp_soc::wifi::BeaconAp, &'static str)>, String> { self.periph.wifi.link.set_beacons(list).ok_or_else(|| "no virtual access point".to_string()) }
    fn attach_nat(&mut self, nat: Option<esp_soc::nat::Nat>, local_ntp: bool) -> Result<(), String> { self.periph.wifi.link.set_nat(nat, local_ntp) }
    fn set_ethernet_relay(&mut self, enabled: bool) -> Result<(), String> {
        self.periph.wifi.link.set_relay(enabled);
        Ok(())
    }
    fn take_ethernet_frames(&mut self) -> Vec<Vec<u8>> { self.periph.wifi.link.take_relay_frames() }
    fn receive_ethernet_frame(&mut self, frame: &[u8]) -> Result<(), String> {
        self.periph.wifi.link.receive_relay_frame(frame)
    }
    fn cycles(&self) -> u64 {
        self.cycles
    }
    fn cpu_cycles_for_bus(&self, cycles: u64) -> u64 {
        cycles.saturating_mul(2).saturating_sub(self.clock_half).div_ceil(self.periph.cpu_scale_half())
    }
    fn has_board_power(&self) -> bool { self.board_power.is_some() }
    fn soc_power_off(&self) -> bool { self.board_power == Some(false) }
    fn next_deadline(&self) -> Option<u64> {
        if self.soc_power_off() {
            return self.board.next_deadline().map(|at| self.cpu_cycles_for_bus(at.saturating_sub(self.cycles)).max(1));
        }
        // A held UART interrupt is released by re-derivations: an idle core advances one cycle per round meanwhile.
        // Tested before timer collection, so the common case pays one compare and no extra `chain` (the idle loop asks every round).
        if self.ena_hold != 0 { return Some(1); }
        let timer = match self.periph.cycles_until_timer() {
            u32::MAX => None,
            n => Some(self.cpu_cycles_for_bus(u64::from(n)).max(1)),
        };
        let uart = self.periph.uart_input_deadline().map(|n| self.cpu_cycles_for_bus(n).max(1));
        let timer = timer.into_iter().chain(uart).min();
        if !self.pins_active { return timer; }
        timer.into_iter().chain(self.board.next_deadline().map(|n| self.cpu_cycles_for_bus(n.saturating_sub(self.cycles)).max(1))).min()
    }
    /// EX274. `next_deadline` covers the timer groups, LEDC, RMT, queued UART input and
    /// board deadlines. Light and deep sleep, VHCI callbacks, untimed UART input and the
    /// remaining devices without deadlines keep the normal chunk while they run.
    /// `cycles_until_timer` saturates at `u32::MAX` bus cycles and reads that as no timer, so the
    /// skip stays below it.
    fn idle_skip_limit(&self) -> u64 {
        if self.deep_sleep || self.light_sleep || self.ble_enabled() || self.periph.untimed_activity() { return 0; }
        if self.pins_active && self.board.uses_uart_pins() && self.board.next_deadline().is_none() { return 0; }
        self.cpu_cycles_for_bus(u64::from(u32::MAX >> 1))
    }
    fn irq_dirty(&mut self) -> &mut bool {
        &mut self.irq_dirty
    }
    fn refresh_irq(&mut self) -> bool {
        // A newly enabled UART interrupt (`ENA_HOLD`): keep the lines dirty, so the next step ends (after one
        // instruction in the interpreter, at the next load, store or block end in the native JIT) and re-derives them,
        // until the held bits are released.
        if self.ena_hold != 0 {
            self.ena_hold -= 1;
            if self.ena_hold == 0 { for u in &mut self.periph.uart { u.release(); } } else { self.irq_dirty = true; }
        }
        true
    }
    fn misc(&mut self) -> &mut Misc {
        &mut self.periph.misc
    }
    fn load_bytes(&mut self, addr: u32, data: &[u8]) -> Result<(), String> {
        SocBus::load_bytes(self, addr, data)
    }
    fn revalidate_flash_egress(&mut self) { self.periph.wifi.link.revalidate_flash_egress(&self.flash); }
    fn flash_contents(&self) -> &[u8] { &self.flash }
    fn write_flash(&mut self, offset: usize, data: &[u8]) -> Result<(), String> {
        SocBus::write_flash(self, offset, data)
    }
    fn boot_app(&mut self, _app_off: usize) -> Result<u32, String> {
        Err("boot from ROM on the classic ESP32".into())
    }
    fn reboot(&mut self, mac: [u8; 6]) -> u32 {
        self.revalidate_flash_egress();
        self.deep_sleep = false;
        self.light_sleep = false;
        let cause = self.periph.rtc.0.reset_cause;
        if esp_periph::rtc_cntl::cpu_reset_cause(cause) {
            if self.periph.rtc.0.cpu_reset_mask & 2 != 0 {
                self.periph.rtc.0.app_cpu_reset = false;
            }
            self.periph.rtc.0.latch_reset_cause(cause, true);
            self.irq_dirty = true;
            return cause;
        }
        self.ena_hold = 0; // The system reset below replaces the UARTs, unlike a CPU-only reset.
        self.invalidate_psram_mmu();
        if cause == esp_periph::RST_POWERON {
            self.psram.fill(0);
            self.rtc_fast.fill(0);
            self.rtc_slow.fill(0);
        }
        self.ble.restore_flash(&mut self.flash);
        self.ble.reset();
        let mut old = std::mem::replace(&mut self.periph, Peripherals::new(mac));
        for port in 0..2 { self.periph.i2s[port].inner.keep_rx_input(&mut old.i2s[port].inner); }
        self.periph.restore_rtc_analog(old.adc);
        self.periph.gpio.restore_inputs(&old.gpio);
        self.periph.spi0.0.jedec = old.spi0.0.jedec;
        self.periph.spi1.0.jedec = old.spi1.0.jedec;
        self.periph.efuse = old.efuse;
        self.periph.wifi.link = old.wifi.link.surviving_reboot();
        self.periph.wifi.log = old.wifi.log;
        self.periph.misc.log_unknown = old.misc.log_unknown;
        self.periph.gpio.gpio.strap = old.gpio.gpio.strap;
        if !matches!(cause, esp_periph::RST_POWERON | esp_periph::RST_RTCWDT_RTC) {
            self.periph.rtc = old.rtc;
        }
        self.periph.rtc.0.app_cpu_reset = false;
        self.periph.rtc.0.latch_reset_cause(cause, false);
        self.attach_board_devices();
        for area in self.debug.iter() {
            esp_periph::Dispatch::debug(&mut self.periph, area, true);
        }
        self.periph.misc.log_all = self.debug.has("mmio");
        cause
    }
    fn sw_reset(&self) -> bool {
        self.periph.rtc.0.sw_reset
    }
    fn request_reset(&mut self, cause: u32) {
        self.periph.rtc.0.request_reset(cause);
    }
    fn cpu_reset_mask(&self) -> u32 {
        let rtc = &self.periph.rtc.0;
        if esp_periph::rtc_cntl::cpu_reset_cause(rtc.reset_cause) {
            rtc.cpu_reset_mask | 1
        } else {
            0
        }
    }
    fn take_app_cpu_reset(&mut self) -> bool {
        self.periph.rtc.0.take_app_cpu_reset()
    }
    fn reset_cause(&self) -> u32 {
        self.periph.rtc.0.reset_cause
    }
    fn last_fault(&self) -> Option<(u32, bool)> {
        self.last_fault
    }
    fn console_take(&mut self) -> [Vec<u8>; 4] {
        [
            Vec::new(),
            std::mem::take(&mut self.periph.uart[0].tx_out),
            std::mem::take(&mut self.periph.uart[1].tx_out),
            std::mem::take(&mut self.periph.uart[2].tx_out),
        ]
    }
    fn serial_input(&mut self, data: &[u8]) {
        self.periph.uart[0].host_input(data);
        self.irq_dirty = true;
    }
    fn uart_input(&mut self, n: usize, data: &[u8]) {
        if let Some(u) = self.periph.uart.get_mut(n) {
            u.host_input(data);
            self.irq_dirty = true;
        }
    }
    fn gpio_release_input(&mut self, pin: u8) {
        self.periph.gpio.release_input(pin);
        self.periph.sync_rmt_inputs();
        self.ext0_wake();
        self.irq_dirty = true;
    }
    fn uart_link_input(&mut self, n: usize, data: &[u8]) -> Option<usize> { Some(self.periph.uart.get_mut(n)?.link_input(data)) }
    fn gpio_state(&self, pin: u8) -> Option<esp_soc::GpioState> {
        // IDF v5.5.4 soc_caps.h:182 excludes 24 and 28–31. GPIO20 is only
        // bonded on PICO-V3-02, not the D0WD model; GPIO23 (VSPI MOSI) is valid.
        if pin >= 40 || pin == 20 || pin == 24 || (28..=31).contains(&pin) { return None; }
        let gpio = &self.periph.gpio;
        let mux = gpio.mux(pin as usize);
        Some(esp_soc::GpioState::new( gpio.gpio.out & (1 << pin) != 0,
            gpio.gpio.enable & (1 << pin) != 0,
            pin < 34 && mux & (1 << 8) != 0, pin < 34 && mux & (1 << 7) != 0))
    }
    fn touch_input(&mut self, x: u16, y: u16, down: bool) {
        self.board.touch(x, y, down);
        if let Some((pin, level)) = self.board.touch_irq() { self.gpio_set_input(pin, level); }
    }
    fn gpio_set_input(&mut self, pin: u8, level: bool) {
        self.periph.gpio.set_input(pin, level);
        self.periph.sync_rmt_inputs();
        self.ext0_wake();
        self.irq_dirty = true;
        if let Some(ev) = &mut self.gpio_events {
            ev.push((self.cycles, pin, level));
        }
    }
    fn gpio_input(&self) -> u64 {
        self.periph.gpio.gpio.input
    }
    fn adc_set_raw(&mut self, pin: u8, raw: u16) -> bool { crate::adc::valid_pin(pin) && self.periph.adc.analog.set_raw(pin, raw) }
    fn adc_observation(&self, pin: u8) -> Option<esp_periph::AdcObservation> { crate::adc::valid_pin(pin).then(|| self.periph.adc.analog.observation(pin)) }
    fn analog_set(&mut self, pin: u8, src: esp_periph::AnalogSource) { self.periph.adc.analog.set(pin, src); }
    fn set_touch_input(&mut self, pin: u8, touched: bool) { self.periph.adc.set_touch_input(pin, touched); }
    fn has_touch_pad(&self, pin: u8) -> bool { crate::adc::touch_pin(pin) }
    fn pwm_output(&self, pin: u8) -> Option<(f64, u32)> {
        self.periph.pwm_output(pin as u32)
    }
    fn observe_gpio(&mut self, on: bool) {
        self.gpio_events = on.then(Vec::new);
    }
    fn take_gpio_events(&mut self) -> Vec<(u64, u8, bool)> {
        self.gpio_events
            .as_mut()
            .map(std::mem::take)
            .unwrap_or_default()
    }
    fn board_command(&mut self, verb: &str, args: &[&str]) -> bool {
        let accepted = self.board.board_command(self.cycles, verb, args);
        if accepted && self.board_power.is_some() {
            // A command can restore power while the SoC has no pending device deadline.
            // Deliver the transition before the scheduler skips the remainder of the run.
            self.deliver_board_inputs();
        }
        accepted
    }
    fn board(&mut self) -> &mut dyn BoardModel {
        &mut *self.board
    }
    fn board_ref(&self) -> &dyn BoardModel {
        &*self.board
    }
    fn pcm_sources(&self) -> Option<&esp_periph::i2s::PcmSources> { self.periph.i2s[0].inner.pcm_bank_ref() }
    /// Classic ticks peripherals inline (no deferred ticks), so the bank syncs to the bus clock directly.
    fn attach_pcm_sources(&mut self) -> Option<&mut esp_periph::i2s::PcmSources> {
        Some(esp_soc::soc::attach_pcm_sources(self.periph.i2s[0].inner.pcm_bank(), self.cycles, periph::CPU_HZ))
    }
    fn i2s_input(&mut self, port: usize) -> Option<&mut esp_periph::i2s::PcmInput> {
        self.periph.i2s.get_mut(port).map(|i| i.inner.rx_input())
    }
    fn audio(&self) -> (&[i16], u32) {
        let port = self.board.i2s_codecs().map_or_else(
            || usize::from(self.periph.i2s[1].inner.frames_out > self.periph.i2s[0].inner.frames_out),
            |codec| codec.port);
        let output = &self.periph.i2s[port].inner;
        (&output.pcm, output.sample_rate)
    }
    fn attach_sd_card(&mut self, image: Box<dyn esp_periph::sdmmc::SdStore>, config: esp_periph::sdmmc::SdCardConfig) -> Result<String, String> {
        if !self.board.has_spi_sd_slot() { return Err("this classic ESP32 board has no SPI SD socket".into()); }
        if config.timed_bus { return Err("classic SPI SD does not decode the clock for timed transfers".into()); }
        let card = esp_periph::sdmmc::SdCard::with_config(image, config)?;
        let description = format!("{}, {} blocks in the board's SPI socket", card.describe(), card.blocks());
        self.board.insert_spi_sd(card);
        Ok(description)
    }
    fn irq_sources_of(&self, core: usize, line: u32) -> Vec<usize> {
        (0..periph::NUM_SOURCES)
            .filter(|&source| self.periph.dport.map[core][source] == line)
            .collect()
    }
    fn set_debug(&mut self, f: &esp_soc::DebugFlags) {
        self.debug = f.clone();
        for area in f.iter() {
            esp_periph::Dispatch::debug(&mut self.periph, area, true);
        }
        self.periph.misc.log_all = f.has("mmio");
    }
    fn set_flash_size(&mut self, bytes: usize) {
        self.periph.wifi.link.flash_written(0, self.flash.len());
        self.flash = vec![0xff; bytes];
        #[cfg(not(target_arch = "wasm32"))]
        self.publish_flash();
        let cap = bytes.trailing_zeros() as u8;
        self.periph.spi0.0.jedec[2] = cap;
        self.periph.spi1.0.jedec[2] = cap;
    }
    fn set_strap(&mut self, v: u32) {
        self.periph.gpio.gpio.strap = v;
    }
    fn set_reset_cause(&mut self, cause: u32) {
        self.periph.rtc.0.ram.write(0x38, cause | cause << 6);
        self.periph.rtc.0.reset_cause = cause;
    }
    fn report(&self) -> String {
        let mut lines = Vec::new();
        for (pin, millivolts) in self.periph.adc.dac_outputs() { lines.push(format!("[dac] GPIO{pin}: {millivolts} mV")); }
        for (index, spi) in self.periph.spi.iter().enumerate() {
            if spi.transfers != 0 {
                lines.push(format!("[emu] spi{}: {} transfers", index + 2, spi.transfers));
            }
        }
        if self.periph.rmt.tx_count != 0 {
            lines.push(format!("[emu] rmt: {} transmissions", self.periph.rmt.tx_count));
        }
        let wifi = self.periph.wifi.link.report();
        if !wifi.is_empty() { lines.push(wifi); }
        let board = self.board.report();
        if !board.is_empty() { lines.push(board); }
        lines.join("\n")
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn direct_app_boot_requires_rom() {
        let mut bus = super::SocBus::new(4 << 20, [0; 6]);
        assert_eq!(esp_soc::SocBus::boot_app(&mut bus, 0x10000),
            Err("boot from ROM on the classic ESP32".into()));
    }
}
