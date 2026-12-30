//! The ESP32-S3 as a `Soc`: two LX7 cores on `bus::SocBus`, and the questions the machine asks
//! its bus (console, reset, app boot, board, audio, interrupt routing).
use crate::bus::{SocBus, DBUS_HIGH, DBUS_LOW, IBUS_HIGH, IBUS_LOW, MMU_ENTRIES, MMU_INVALID, SRC_FLASH};
use crate::periph::{self, NUM_SOURCES};
use esp_periph::Misc;
use esp_soc::{BoardModel, CoreState, Soc};
use xtensa_lx7::state::ps;
use xtensa_lx7::Cpu;

pub struct S3;
pub type Machine = esp_soc::Machine<S3>;

/// A machine with the default 8 MB flash / 2 MB PSRAM and no board (`bus.board` selects one).
pub fn machine(mac: [u8; 6]) -> Machine { let mut m = Machine::new(mac, SocBus::new(8 << 20, 2 << 20, mac)); m.set_debug(&esp_soc::DebugFlags::from_env()); m }

impl Soc for S3 {
    type Core = Cpu;
    type Bus = SocBus;
    const NAME: &'static str = "esp32s3";
    const ROM_ELF: &'static str = "esp32s3_rev0_rom.elf";
    const CPU_HZ: u64 = periph::CPU_HZ;
    const CORES: usize = 2;
    const IDLE_CHUNK: u64 = 64 * 8;
    const ROM_DATA_TABLE: &'static [&'static str] = &["_data_start"];
    fn new_core(i: usize) -> Cpu { Cpu::new(if i == 0 { 0xCDCD } else { 0xABAB }) }
    fn new_core_with_bus(i: usize, bus: &SocBus) -> Cpu {
        let mut core = Self::new_core(i);
        core.fetch_cache = bus.fetch_cache.clone();
        core
    }
    fn function_hooks(bus: &SocBus) -> &[u32] { &bus.ble.hooks }
    fn function_hook(core: &mut Cpu, bus: &mut SocBus) -> bool { crate::ble::intercept(core, bus) }
    fn reset_core(c: &mut Cpu, i: usize) { Cpu::reset(c); if i == 1 { c.prid = 0xABAB; } }
    #[inline]
    fn reset_core_with_bus(c: &mut Cpu, bus: &mut SocBus, i: usize) {
        Self::reset_core(c, i);
        // Reset clears external levels and edge history even if no source changed.
        // Force the existing routing refresh past its unchanged-source filter once.
        bus.irq_dirty = true;
        bus.periph.intmatrix_dirty = true;
    }
    fn boot_core(c: &mut Cpu, entry: u32) {
        Cpu::reset(c);
        c.pc = entry;
        c.ps = ps::WOE | ps::UM;      // windows enabled, user vector; INTLEVEL 0
        c.vecbase = 0x4000_0000;
        c.set_ar(1, 0x3FCE_B000);     // bootloader stack (in DRAM, app treats as free)
        c.set_ar(0, 0);
    }
    fn irqs(bus: &SocBus, out: &mut [u32]) { let (l0, l1) = bus.periph.cpu_lines_both(); out[0] = l0; out[1] = l1; }
    /// RTC light sleep pauses both digital cores.
    const CORE0_CAN_HOLD: bool = true;

    /// Outside light sleep, SYSTEM_CORE_1_CONTROL_0 controls core 1's clock gate,
    /// reset, and run-stall state.
    fn core_state(bus: &SocBus, core: usize) -> CoreState {
        if bus.rtc_sleeping() { return CoreState::Held; }
        if core == 0 { return CoreState::Running; }
        let (clk, reset, stall) = bus.periph.core1_control();
        if reset { CoreState::Reset } else if clk && !stall { CoreState::Running } else { CoreState::Held }
    }
}

impl esp_soc::SocBus for SocBus {
    fn enable_ble(&mut self, elf: &esp_soc::elf::Elf) -> Result<(), String> {
        if self.periph.ble_lc.enabled() { return Err("HCI BLE and full BLE are mutually exclusive".into()); }
        self.ble.enable(&elf.by_name, elf.symbol_sizes.get("esp_bt_controller_init").copied().unwrap_or(0), &<Self as esp_soc::ble::vhci::VhciBus>::abi())
    }
    fn enable_ble_full(&mut self, observe: bool) -> Result<(), String> {
        if !self.ble.hooks.is_empty() { return Err("HCI BLE and full BLE are mutually exclusive".into()); }
        self.flush_ticks();
        if !self.periph.ble_lc.enabled() { self.periph.ble_lc.enable(); }
        self.periph.ble_lc.observe(observe);
        esp_periph::Dispatch::refresh_optional(&mut self.periph, periph::BLE_LC_BLOCK);
        self.refresh_tick_budget();
        Ok(())
    }
    fn ble_enabled(&self) -> bool { self.periph.ble_lc.enabled() || !self.ble.hooks.is_empty() }
    fn ble_pending_commands(&self) -> usize { self.periph.ble_lc.pending_commands() + self.ble.session.pending_commands() }
    fn ble_command(&mut self, command: &str) -> Result<(), String> {
        if self.periph.ble_lc.enabled() { return self.periph.ble_lc.command(command); }
        self.ble.command(command, self.cycles, periph::CPU_HZ)
    }
    fn ble_link_observation(&self) -> Option<esp_soc::json::Json> { self.periph.ble_lc.status() }
    fn ble_keep_log(&mut self) { self.ble.lines.keep(); }
    fn ble_log_take(&mut self) -> Option<String> { self.ble.lines.take() }
    fn ble_nearby(&mut self, list: Vec<esp_soc::ble::peer::Nearby>) -> Result<(), String> { self.ble.set_nearby(list, self.cycles, periph::CPU_HZ) }
    fn set_net_tap(&mut self, tap: esp_soc::netcap::NetTap) -> Result<(), String> {
        self.periph.wifi.link.set_tap(tap);
        Ok(())
    }
    fn add_wifi_ap(&mut self, cfg: esp_soc::wifi::ApConfig) -> Result<(), String> {
        self.flush_ticks();
        self.periph.wifi.link.add_ap(cfg, &self.debug)
    }
    fn wifi_link(&self) -> Option<&esp_soc::wifi::StationLink> { Some(&self.periph.wifi.link) }
    fn wifi_link_mut(&mut self) -> Option<&mut esp_soc::wifi::StationLink> { Some(&mut self.periph.wifi.link) }
    fn attach_wifi(&mut self, cfg: esp_soc::wifi::ApConfig, nat: Option<esp_soc::nat::Nat>) -> Result<(), String> {
        self.flush_ticks();
        self.periph.wifi.link.attach_new(cfg, nat, &self.debug);
        self.refresh_tick_budget();
        Ok(())
    }
    fn attach_wifi_station(&mut self, cfg: esp_soc::wifi::sta::StaConfig) -> Result<(), String> {
        self.flush_ticks();
        let log = self.debug.has("wifi-frames");
        self.periph.wifi.link.attach_station(esp_soc::wifi::sta::VirtualSta::new(cfg, log))?;
        self.refresh_tick_budget();
        Ok(())
    }
    fn wifi_nearby(&mut self, list: Vec<esp_soc::wifi::BeaconAp>) -> Result<Vec<(esp_soc::wifi::BeaconAp, &'static str)>, String> { self.periph.wifi.link.set_beacons(list).ok_or_else(|| "no virtual access point".to_string()) }
    fn attach_nat(&mut self, nat: Option<esp_soc::nat::Nat>, local_ntp: bool) -> Result<(), String> {
        self.flush_ticks();
        if let Some(net) = self.board.wired_network(self.cycles) {
            if let Some(old) = &mut net.nat { old.abort_all(); }
            net.nat = nat;
            net.local_ntp = local_ntp;
            self.refresh_tick_budget();
            return Ok(());
        }
        self.periph.wifi.link.set_nat(nat, local_ntp)
    }
    fn set_ethernet_relay(&mut self, enabled: bool) -> Result<(), String> {
        self.flush_ticks();
        self.periph.wifi.link.set_relay(enabled);
        Ok(())
    }
    fn take_ethernet_frames(&mut self) -> Vec<Vec<u8>> {
        self.flush_ticks();
        self.periph.wifi.link.take_relay_frames()
    }
    fn receive_ethernet_frame(&mut self, frame: &[u8]) -> Result<(), String> {
        self.flush_ticks();
        self.periph.wifi.link.receive_relay_frame(frame)
    }
    fn cycles(&self) -> u64 { self.cycles }
    fn next_deadline(&self) -> Option<u64> { Some(SocBus::next_deadline(self)) }
    fn irq_dirty(&mut self) -> &mut bool { &mut self.irq_dirty }
    // Only the WASM JIT helpers currently stop before deferred device accesses.
    // `ESP32SIM_VQ_NATIVE` opts a native run in; it is only sound with `--no-jit`.
    fn can_defer(&self) -> bool { cfg!(target_arch = "wasm32") || std::env::var_os("ESP32SIM_VQ_NATIVE").is_some() }
    fn set_defer(&mut self, on: bool) { self.defer_mmio = on; self.mmio_deferred = false; }
    fn take_deferred(&mut self) -> bool { std::mem::take(&mut self.mmio_deferred) }
    fn refresh_irq(&mut self) -> bool {
        // Inputs are sampled at refresh boundaries. Clearing and reasserting a source
        // between samples cannot create a second edge at the CPU.
        let dirty = self.periph.lines_dirty() || self.periph.intmatrix_dirty;
        self.periph.intmatrix_dirty = false;
        dirty
    }
    fn flush_ticks(&mut self) { SocBus::flush_ticks(self) }
    fn touch_input(&mut self, x: u16, y: u16, down: bool) {
        self.board.touch_at(self.cycles, x, y, down);
        if let Some((pin, level)) = self.board.touch_irq() { self.gpio_set_input(pin, level); }
        if self.board.next_deadline().is_some() { self.refresh_tick_budget(); }
    }
    fn board_command(&mut self, verb: &str, args: &[&str]) -> bool {
        self.flush_ticks();
        let ok = if verb == "espnow-peer" && self.board.accepts_command(verb) {
            match args {
                ["attach" | "detach"] => {
                    self.periph.wifi.link.set_espnow_echo(args[0] == "attach");
                    true
                }
                _ => false,
            }
        } else {
            self.board.board_command(self.cycles, verb, args)
        };
        if ok && verb == "module-llm" { self.uart_pins = self.board.uses_uart_pins(); }
        self.refresh_tick_budget();
        ok
    }
    fn misc(&mut self) -> &mut Misc { &mut self.periph.misc }
    fn load_bytes(&mut self, addr: u32, data: &[u8]) -> Result<(), String> { SocBus::load_bytes(self, addr, data) }
    fn revalidate_flash_egress(&mut self) { self.periph.wifi.link.revalidate_flash_egress(&self.flash); }
    fn flash_contents(&self) -> &[u8] { &self.flash }
    fn write_flash(&mut self, offset: usize, data: &[u8]) -> Result<(), String> {
        let target = self.flash.get_mut(offset..).and_then(|tail| tail.get_mut(..data.len()))
            .ok_or("flash image too large")?;
        target.copy_from_slice(data);
        self.note_written(SRC_FLASH, offset, data.len());
        Ok(())
    }
    /// Copy IRAM/DRAM segments, map IROM/DROM through the MMU, as the 2nd-stage bootloader would.
    fn boot_app(&mut self, app_off: usize) -> Result<u32, String> {
        let image = self.flash.get(app_off..).ok_or("app offset beyond flash")?;
        let img = esp_soc::image::parse(image)?;
        self.periph.system.preset_after_bootloader();
        self.periph.rtc.preset_after_bootloader();
        for s in &img.segments {
            let start = app_off + s.file_off as usize;
            let end = start + s.len as usize;
            if end > self.flash.len() { return Err("segment beyond flash".into()); }
            let flash_mapped = (DBUS_LOW..DBUS_HIGH).contains(&s.load_addr) || (IBUS_LOW..IBUS_HIGH).contains(&s.load_addr);
            if flash_mapped {
                // esptool aligns segments so vaddr and flash offset agree modulo 64 KiB
                if (s.load_addr & 0xffff) != (start as u32 & 0xffff) { return Err(format!("segment {:#x} not page-aligned with flash offset {:#x}", s.load_addr, start)); }
                let window_end = if s.load_addr < DBUS_HIGH { DBUS_HIGH } else { IBUS_HIGH };
                if !s.load_addr.checked_add(s.len).is_some_and(|end| end <= window_end) {
                    return Err("segment beyond the flash window".into());
                }
                let first_page = (start as u32) >> 16;
                let npages = ((s.load_addr & 0xffff) + s.len + 0xffff) >> 16;
                for i in 0..npages {
                    let vpage = (((s.load_addr & 0x1FF_FFFF) >> 16) + i) as usize;
                    self.mmu[vpage] = first_page + i;
                }
                self.invalidate_tlb();
            } else {
                let data = self.flash[start..end].to_vec();
                SocBus::load_bytes(self, s.load_addr, &data)?;
            }
        }
        Ok(img.entry)
    }
    fn set_reset_cause(&mut self, c: u32) {
        self.periph.rtc.latch_reset_cause(c, false);
    }
    fn request_reset(&mut self, cause: u32) {
        self.periph.rtc.request_reset(cause);
    }
    fn cpu_reset_mask(&self) -> u32 {
        if esp_periph::rtc_cntl::cpu_reset_cause(self.periph.rtc.reset_cause) {
            self.periph.rtc.cpu_reset_mask | 1
        } else {
            0
        }
    }
    fn take_app_cpu_reset(&mut self) -> bool {
        self.periph.rtc.take_app_cpu_reset()
    }

    /// See ESP32-S3 TRM §7.1: CPU, digital core and RTC reset are distinct. Internal SRAM
    /// (including RTC SRAM) survives all three. Only a chip power cycle clears the backing memory.
    fn reboot(&mut self, mac: [u8; 6]) -> u32 {
        self.revalidate_flash_egress();
        self.flush_ticks();
        let cause = self.periph.rtc.reset_cause;
        if esp_periph::rtc_cntl::cpu_reset_cause(cause) {
            if self.periph.rtc.cpu_reset_mask & 2 != 0 {
                self.periph.rtc.app_cpu_reset = false;
            }
            self.periph.rtc.latch_reset_cause(cause, true);
            self.periph.schedule_watchdogs();
            self.refresh_tick_budget();
            self.irq_dirty = true;
            return cause;
        }
        self.ble.restore_flash(&mut self.flash);
        self.ble.reset();
        self.rtc_sleep = None;
        self.cancel_spi2_timing();
        // A host reset that asks for Power-On Reset is a power cycle: the RTC domain and the
        // internal SRAM lose their contents (ESP32-S3 TRM §7.1, "Reset" domains; Table 7.1-1
        // reset sources). Only the CPU/digital-core resets above keep them.
        let cold = std::mem::take(&mut self.power_on_reset) || cause == esp_periph::RST_POWERON;
        if cold {
            self.sram.fill(0);
            self.psram.fill(0);
            self.rtc_fast.fill(0);
            self.rtc_slow.fill(0);
        }
        let mut old = std::mem::replace(&mut self.periph, periph::Peripherals::new(mac));
        let sd_base = old.sd_cycle_base + old.clock_cycles();
        let p = &mut self.periph;
        if !cold && cause != esp_periph::RST_RTCWDT_RTC {
            p.retain_rtc(&mut old);
        } else {
            p.rtc.analog = old.rtc.analog;
        }
        // The host AP and network survive a guest reboot; only the MAC and relay queues reset.
        p.wifi.link = old.wifi.link.surviving_reboot();
        if old.ble_lc.enabled() {
            p.ble_lc.enable();
            p.ble_lc.observe(old.ble_lc.observing());
            p.ble_lc.keep_host(&mut old.ble_lc);
            esp_periph::Dispatch::refresh_optional(p, periph::BLE_LC_BLOCK);
        }
        // Host camera cadence and logging survive; guest capture state resets.
        p.lcd_cam.frame_cycles = old.lcd_cam.frame_cycles;
        p.efuse = old.efuse;
        p.i2s0.keep_rx_input(&mut old.i2s0); p.i2s1.keep_rx_input(&mut old.i2s1);
        p.gpio.restore_external(&old.gpio);
        p.gpio.strap = old.gpio.strap;
        p.misc.log_unknown = old.misc.log_unknown;
        p.spi0.jedec = old.spi0.jedec; p.spi1.jedec = old.spi1.jedec;   // the flash chip is not reset: its ID keeps the --flash-mb capacity
        // Nor is the octal flash (it stays in its OPI mode until the ROM
        // resets it) or the PSRAM (MR2 is read-only and keeps its density).
        p.spi0.octal_flash = old.spi0.octal_flash; p.spi1.octal_flash = old.spi1.octal_flash; p.spi1.flash_cr2 = old.spi1.flash_cr2;
        p.spi0.psram_mr[2] = old.spi0.psram_mr[2]; p.spi1.psram_mr[2] = old.spi1.psram_mr[2];
        p.rtc.app_cpu_reset = false;
        p.rtc.analog.set_stream_clock_offset(self.cycles); // ticks flushed; the new peripheral clock starts at zero
        p.rtc.latch_reset_cause(cause, false);
        p.schedule_watchdogs();
        p.usb.connected = old.usb.connected;            // the host side of the USB cable is not reset
        // The card keeps its power and its state; IDF's init resets it with CMD0. The USB-OTG
        // cable stays plugged in; the host sees the reset core's pull-up go.
        p.sdmmc.devices = std::mem::take(&mut old.sdmmc.devices); p.sdmmc.stats = old.sdmmc.stats; p.sd_cycle_base = sd_base;
        if let Some(link) = old.usb_otg.link.take() { p.usb_otg.stats = old.usb_otg.stats; p.usb_otg.reattach(old.usb_otg.now, link); }
        if p.usb_phy_to_otg() { p.route_usb_phy(); }    // RTC_CNTL_USB_CONF survives the reset, and with it the PHY's owner
        esp_periph::Dispatch::refresh_optional(p, periph::USB_OTG_BLOCK);
        p.i2s0.pcm = old.i2s0.pcm; p.i2s0.frames_out = old.i2s0.frames_out; p.i2s1.pcm = old.i2s1.pcm; p.i2s1.frames_out = old.i2s1.frames_out;   // keep the captured audio continuous
        self.mmu = [MMU_INVALID; MMU_ENTRIES];
        self.reset_cache_heap();
        self.invalidate_tlb();
        self.reset_approximate_cache();
        self.attach_board_devices();
        self.refresh_tick_budget();
        self.irq_dirty = true;
        for area in self.debug.iter() { esp_periph::Dispatch::debug(&mut self.periph, area, true); }
        self.periph.misc.log_all = self.debug.has("mmio");
        cause
    }
    fn sw_reset(&self) -> bool { self.periph.rtc.sw_reset }
    fn has_board_power(&self) -> bool { self.has_board_power() }
    fn soc_power_off(&self) -> bool { self.board_power_off() }
    fn reset_cause(&self) -> u32 { self.periph.rtc.reset_cause }
    fn last_fault(&self) -> Option<(u32, bool)> { self.last_fault }
    fn console_take(&mut self) -> [Vec<u8>; 4] {
        [std::mem::take(&mut self.periph.usb.tx_out), std::mem::take(&mut self.periph.uart[0].tx_out), std::mem::take(&mut self.periph.uart[1].tx_out), std::mem::take(&mut self.periph.uart[2].tx_out)]
    }
    fn serial_input(&mut self, data: &[u8]) {
        let before = self.periph.usb.irq();
        self.periph.usb.host_input(data);
        self.irq_dirty |= before != self.periph.usb.irq();
    }
    fn uart_input(&mut self, n: usize, data: &[u8]) {
        let Some(u) = self.periph.uart.get_mut(n) else { return };
        let before = u.irq();
        u.host_input_queued(data);   // paced by the bus tick (`pace_uart_input`)
        self.irq_dirty |= before != u.irq();
        self.uart_busy = true;
        self.refresh_tick_budget();
    }
    fn uart_link_input(&mut self, n: usize, data: &[u8]) -> Option<usize> {
        self.flush_ticks();   // cycles before these bytes must not count towards their byte time
        let taken = self.periph.uart.get_mut(n)?.link_input(data);
        self.uart_busy = true;
        self.refresh_tick_budget();
        Some(taken)
    }
    fn analog_set(&mut self, pin: u8, src: esp_periph::AnalogSource) {
        let offset = self.peripheral_clock_offset();
        self.periph.rtc.analog.set(pin, src);
        self.periph.rtc.analog.set_stream_clock_offset(offset);
    }
    fn adc_set_raw(&mut self, pin: u8, raw: u16) -> bool { (1..=20).contains(&pin) && self.periph.rtc.analog.set_raw(pin, raw) }
    fn adc_observation(&self, pin: u8) -> Option<esp_periph::AdcObservation> {
        ((1..=20).contains(&pin)).then(|| self.periph.rtc.analog.observation(pin))
    }
    fn gpio_release_input(&mut self, pin: u8) {
        if esp_soc::gpio::release_and_report(&mut self.periph.gpio, &mut self.gpio_events, self.cycles, pin) {
            self.irq_dirty = true;
            self.rtc_gpio_input_changed();
        }
        self.refresh_tick_budget();
    }
    fn gpio_set_input(&mut self, pin: u8, level: bool) {
        if let Some(ev) = &mut self.gpio_events { ev.push((self.cycles, pin, level)); }
        if self.periph.gpio.set_input(pin, level) {
            self.irq_dirty = true;
            self.rtc_gpio_input_changed();
        }
        // Host edges queue PCNT work without going through the MMIO refresh hook.
        // Recompute the threshold without dropping cycles already pending.
        self.refresh_tick_budget();
    }
    fn set_flash_size(&mut self, bytes: usize) {
        self.periph.wifi.link.flash_written(0, self.flash.len());
        self.flash = vec![0xff; bytes];
        let cap = esp_periph::flash_jedec(self.periph.spi1.octal_flash, bytes)[2]; self.periph.spi1.jedec[2] = cap; self.periph.spi0.jedec[2] = cap;   // octal capacity codes
        self.rebuild_page_table();
    }
    /// The array, and the octal PSRAM's MR2 density with it (ESP-IDF sizes the
    /// PSRAM from MR2 alone).
    fn set_psram_size(&mut self, bytes: usize) -> Result<(), String> {
        self.psram = vec![0; bytes];
        self.periph.spi0.set_psram_size(bytes); self.periph.spi1.set_psram_size(bytes);
        self.rebuild_page_table();
        Ok(())
    }
    fn set_strap(&mut self, v: u32) { self.periph.gpio.strap = v; }
    fn report(&self) -> String {
        let p = &self.periph;
        let mut s = format!("[emu] i2s frames out: {} (i2s0 @ {} Hz) {} (i2s1 @ {} Hz)\n", p.i2s0.frames_out, p.i2s0.sample_rate, p.i2s1.frames_out, p.i2s1.sample_rate);
        { let r = self.board.report(); if !r.is_empty() { s += &r; s += "\n"; } }
        { let w = p.wifi.link.report(); if !w.is_empty() { s += &w; s += "\n"; } }
        { let (a, sh, r) = (&p.aes, &p.sha, &p.rsa);
          if a.blocks + sh.blocks + r.ops > 0 { s += &format!("[emu] crypto: {} AES blocks, {} SHA blocks, {} RSA/MPI operations\n", a.blocks, sh.blocks, r.ops); } }
        if p.lcd_cam.lcd_frames > 0 { s += &format!("[emu] lcd: {} RGB frames\n", p.lcd_cam.lcd_frames); }
        if p.lcd_cam.frames + p.lcd_cam.dropped > 0 { s += &format!("[emu] camera: {} VSYNCs, {} frames with dropped data\n", p.lcd_cam.frames, p.lcd_cam.dropped); }
        if p.rmt.tx_count > 0 { s += &format!("[emu] rmt tx {}\n", p.rmt.tx_count); }
        let sd = &p.sdmmc.stats;
        if !p.sdmmc.devices.is_empty() || sd.commands > 0 {
            s += &format!("[sdmmc] {} commands ({} unanswered), {} bytes read, {} written\n", sd.commands, sd.timeouts, sd.bytes_read, sd.bytes_written);
        }
        if let Some(l) = &p.usb_otg.link {
            let (d, k) = (&p.usb_otg.stats, &l.stats);
            s += &format!("[usb] {} SETUPs, {} IN packets ({} bytes), {} OUT packets ({} bytes), {} NAKs, {} STALLs; host: {} transfers, {} bus resets, {} data PID errors; core: {} DMA faults, {} FIFO size errors\n",
                          d.setups, d.packets_in, d.bytes_in, d.packets_out, d.bytes_out, d.naks, d.stalls, k.transfers, k.resets, k.toggle_errors, d.dma_faults, d.fifo_errors);
        }
        s.trim_end().to_string()
    }
    fn set_debug(&mut self, f: &esp_soc::DebugFlags) {
        self.debug = f.clone();
        for area in f.iter() { esp_periph::Dispatch::debug(&mut self.periph, area, true); }
        self.periph.misc.log_all = f.has("mmio");
    }
    fn observe_gpio(&mut self, on: bool) { self.gpio_events = if on { Some(Vec::new()) } else { None }; }
    fn take_gpio_events(&mut self) -> Vec<(u64, u8, bool)> { self.gpio_events.as_mut().map(std::mem::take).unwrap_or_default() }
    fn gpio_input(&self) -> u64 { self.periph.gpio.input }
    fn rmt_tx_counts(&self, channel: usize) -> Option<[u64; 3]> {
        let tx = self.periph.rmt.ch.get(channel)?;
        Some([tx.tx_symbols, tx.tx_completions, tx.tx_errors])
    }

    fn gpio_state(&self, pin: u8) -> Option<esp_soc::GpioState> {
        if pin > 48 || (22..=25).contains(&pin) { return None; }
        let mux = self.periph.io_mux.read(4 + u32::from(pin) * 4);
        Some(esp_soc::GpioState::new(
            self.periph.gpio.out & (1u64 << pin) != 0,
            self.periph.gpio.enable & (1u64 << pin) != 0,
            mux & (1 << 8) != 0,
            mux & (1 << 7) != 0,
        ))
    }
    fn pwm_output(&self, pin: u8) -> Option<(f64, u32)> { self.periph.ledc.output(&self.periph.gpio, pin).or_else(|| self.periph.mcpwm.iter().find_map(|pwm| pwm.output(&self.periph.gpio, pin))) }

    fn board(&mut self) -> &mut dyn BoardModel { &mut *self.board }
    fn board_ref(&self) -> &dyn BoardModel { &*self.board }
    fn i2s_input(&mut self, port: usize) -> Option<&mut esp_periph::i2s::PcmInput> { match port { 0 => Some(self.periph.i2s0.rx_input()), 1 => Some(self.periph.i2s1.rx_input()), _ => None } }
    fn pcm_sources(&self) -> Option<&esp_periph::i2s::PcmSources> { self.periph.i2s0.pcm_bank_ref() }
    fn attach_pcm_sources(&mut self) -> Option<&mut esp_periph::i2s::PcmSources> {
        self.flush_ticks();
        Some(esp_soc::soc::attach_pcm_sources(self.periph.i2s0.pcm_bank(), self.cycles, periph::CPU_HZ))
    }
    fn audio(&self) -> (&[i16], u32) { let a = self.periph.audio(); (&a.pcm, a.sample_rate) }
    fn camera_frames(&self) -> u64 { self.periph.lcd_cam.frames }
    fn irq_sources_of(&self, core: usize, line: u32) -> Vec<usize> { (0..NUM_SOURCES).filter(|&s| self.periph.intmatrix.map[core][s] == line).collect() }
    /// The card answers on the slot whose clock the firmware routes to a pad (`Peripherals::sd_routes`).
    /// The SD bus takes no time: the S3's SDMMC clock tree is not decoded, so `--sd-timing` is refused.
    fn sd_state(&self) -> Option<esp_periph::sdmmc::SdMediaState> {
        self.periph.sdmmc.media_state().or_else(|| self.board.spi_sd_state())
    }
    fn set_sd_present(&mut self, present: bool) -> bool {
        self.flush_ticks();
        let spi = self.board.set_spi_sd_present(self.cycles, present);
        let native = self.periph.sdmmc.set_media_present(present);
        spi || native
    }
    fn attach_sd_card(&mut self, image: Box<dyn esp_periph::sdmmc::SdStore>, config: esp_periph::sdmmc::SdCardConfig) -> Result<String, String> {
        if config.timed_bus { return Err("a timed SD bus needs the SDMMC clock tree, which the ESP32-S3 model does not decode".into()); }
        let mut card = esp_periph::sdmmc::SdCard::with_config(image, config)?;
        if self.board.has_spi_sd_slot() {
            let what = format!("{}, {} blocks ({}), serial {:08x}, programming {} us, in the board's SPI socket",
                               card.describe(), card.blocks(), if card.sdxc() { "SDXC" } else { "SDHC" }, card.serial(), card.config.prg_ns / 1000);
            self.board.insert_spi_sd(card);
            return Ok(what);
        }
        let what = format!("{}, {} blocks ({}), serial {:08x}, programming {} us, on the pins the firmware routes a slot's clock to", card.describe(), card.blocks(),
                           if card.sdxc() { "SDXC" } else { "SDHC" }, card.serial(), card.config.prg_ns / 1000);
        esp_periph::sdmmc::SdDevice::set_log(&mut card, self.periph.sdmmc.logging());
        self.periph.sdmmc.devices.clear();
        self.periph.sdmmc.attach(Box::new(card));
        Ok(what)
    }
    /// The host on the other end of the full-speed USB-OTG port. It sees the core only while the
    /// internal PHY is the core's (`Peripherals::route_usb_phy`).
    fn attach_usb_host(&mut self, timing: esp_periph::usb_otg::UsbTiming) -> Result<(), String> {
        self.flush_ticks();
        let now = self.cycles;
        let mut link = esp_periph::usb_otg::UsbLink::new(timing, periph::CPU_HZ, now);
        link.log = self.periph.usb_otg.logging();
        self.periph.route_usb_phy();
        self.periph.usb_otg.attach(now, link);
        self.usb_host = true;
        esp_periph::Dispatch::refresh_optional(&mut self.periph, periph::USB_OTG_BLOCK);
        self.refresh_tick_budget();
        self.irq_dirty = true;
        Ok(())
    }
    fn usb_link(&mut self) -> Option<&mut esp_periph::usb_otg::UsbLink> { self.expire_tick_budget(); self.periph.usb_otg.link.as_deref_mut() }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matrix_routes_sampled_edges_and_nmi_to_machine_cores() {
        for irq in [10, 14, 22, 28, 30] {
            let mut m = Machine::new([0; 6], SocBus::new(8 << 20, 2 << 20, [0; 6]));
            m.bus.periph.intmatrix.map[0][periph::SRC_FROM_CPU0] = irq;
            m.bus.periph.intmatrix_dirty = true;
            m.cores[0].ps = if irq == 14 { ps::EXCM | 15 } else { 0 };
            m.cores[0].intenable = if irq == 14 { 0 } else { 1 << irq };
            m.sync_irq();
            m.bus.periph.system.write(0x30, 1);
            m.sync_irq();
            assert_ne!(m.cores[0].check_interrupts_pending() & (1 << irq), 0);
            assert!(m.cores[0].check_interrupts().is_some());
            // Acknowledgment while the source remains high cannot manufacture another edge.
            m.cores[0].interrupt &= !(1 << irq);
            m.sync_irq();
            assert_eq!(m.cores[0].interrupt & (1 << irq), 0);
            m.bus.periph.system.write(0x30, 0);
            m.sync_irq();
            m.bus.periph.system.write(0x30, 1);
            m.sync_irq();
            assert_ne!(m.cores[0].interrupt & (1 << irq), 0);
        }
    }

    #[test]
    fn primary_core_is_not_controlled_by_core_one_reset_registers() {
        let bus = SocBus::new(8 << 20, 2 << 20, [0; 6]);
        assert_eq!(S3::core_state(&bus, 0), CoreState::Running);
        assert_eq!(S3::core_state(&bus, 1), CoreState::Held);
    }
}
