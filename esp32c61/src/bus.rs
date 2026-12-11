use crate::{periph::{Peripherals, CLIC, GPSPI2, SPI0, SPI1}, rf_startup::RfStartup, wifi};
use esp_soc::{pins::ChipPins, wifi::RX_DESC_HAS_DATA, BoardModel, DebugFlags, Soc};
use emu_core::bus::{Bus, Fault, PREV_PAGE_BYTES, VPAGE_SHIFT};
use std::{ops::Range, sync::atomic::{AtomicU32, Ordering}};

// ESP-IDF v5.5.5 soc/esp32c61/include/soc/{soc,ext_mem_defs}.h.
pub(crate) const ROM: Range<u32> = 0x4000_0000..0x4004_0000;
const SRAM: Range<u32> = 0x4080_0000..0x4085_0000;
const XIP: Range<u32> = 0x4200_0000..0x4400_0000;
const MMIO: Range<u32> = 0x6000_0000..0x6010_0000;
pub(crate) const CYCLES_PER_US: u64 = crate::C61::CPU_HZ / 1_000_000;
pub(crate) const PINS: ChipPins = ChipPins { valid: (1 << 30) - 1, input_select: 0x100, output_mask: 0x3ff };
const MMU_ENTRIES: usize = 512;
const MMU_VALID: u32 = 1 << 10;
const MMU_PSRAM: u32 = 1 << 9;
const MMU_PAGE: u32 = 0x1ff;
const ROM_CODE: usize = ((SRAM.end - SRAM.start) >> VPAGE_SHIFT) as usize;
const FLASH_CODE: usize = ROM_CODE + 1;
const PSRAM_CODE: usize = FLASH_CODE + 1;
static CODE_EPOCH: AtomicU32 = AtomicU32::new(0);

pub struct SocBus {
    rom: Vec<u8>,
    sram: Vec<u8>,
    flash: Vec<u8>,
    psram: Vec<u8>,
    mmu: [u32; MMU_ENTRIES],
    mmu_index: u32,
    mmu_power: u32,
    code_ver: Vec<u32>,
    pub(crate) periph: Peripherals,
    pub(crate) irq_dirty: bool,
    rf: RfStartup,
    cycles: u64,
    last_fault: Option<(u32, bool)>,
    board: esp_soc::Board,
    board_power: Option<bool>,
    debug: DebugFlags,
    gpio_events: Option<Vec<(u64, u8, bool)>>,
}

impl SocBus {
    pub fn new(mac: [u8; 6], flash_bytes: usize, psram_bytes: usize) -> Self {
        Self {
            rom: vec![0; ROM.len()], sram: vec![0; SRAM.len()], flash: vec![0xff; flash_bytes], psram: vec![0; psram_bytes],
            mmu: [0; MMU_ENTRIES], mmu_index: 0, mmu_power: 0,
            code_ver: vec![CODE_EPOCH.fetch_add(1 << 20, Ordering::Relaxed); PSRAM_CODE + 1],
            periph: Peripherals::new(mac, flash_bytes, psram_bytes), irq_dirty: true,
            rf: RfStartup::default(), cycles: 0, last_fault: None, board: Box::new(esp_soc::NoBoard), debug: DebugFlags::default(),
            gpio_events: None, board_power: None,
        }
    }

    pub fn attach_board(&mut self, board: esp_soc::Board) {
        self.board = board;
        self.board_power = self.board.soc_powered();
        self.connect_board();
    }

    fn connect_board(&mut self) {
        self.periph.gpio.set_open_drain_readback(self.board.open_drain_readback());
        self.periph.hp_i2c.clear_devices();
        for (_, addr, device) in self.board.i2c_devices() { self.periph.hp_i2c.attach(addr, device); }
        for (pin, level) in self.board.input_levels() { self.periph.gpio.set_input(pin, level); }
        self.irq_dirty = true;
    }

    fn board_edges(&mut self) {
        self.irq_dirty |= esp_soc::gpio::deliver_board_inputs(&mut *self.board, &mut self.periph.gpio, &mut self.gpio_events, self.cycles);
        if self.board_power.is_some() {
            let power = self.board.soc_powered();
            if self.board_power == Some(false) && power == Some(true) {
                self.periph.reset = Some(1); // RESET_REASON_CHIP_POWER_ON
                self.irq_dirty = true;
            }
            self.board_power = power;
        }
    }

    fn page_shift(&self) -> u32 { 16 - ((self.mmu_power >> 3) & 3) }

    fn xip_page(&self, addr: u32) -> Option<(u32, usize)> {
        let shift = self.page_shift();
        let offset = addr.checked_sub(XIP.start)?;
        let entry = *self.mmu.get((offset >> shift) as usize)?;
        (entry & MMU_VALID != 0).then_some((entry, (((entry & MMU_PAGE) << shift) | (offset & ((1 << shift) - 1))) as usize))
    }

    fn read_mem(&self, addr: u32) -> Option<u8> {
        if SRAM.contains(&addr) { return self.sram.get((addr - SRAM.start) as usize).copied(); }
        if ROM.contains(&addr) { return self.rom.get((addr - ROM.start) as usize).copied(); }
        let (entry, off) = self.xip_page(addr)?;
        if entry & MMU_PSRAM != 0 { self.psram.get(off).copied() } else { self.flash.get(off).copied() }
    }

    fn read_memory<const N: usize>(&mut self, addr: u32) -> Result<[u8; N], Fault> {
        let mut buf = [0; N];
        if let Some(bytes) = addr.checked_sub(SRAM.start).and_then(|off| self.sram.get(off as usize..off as usize + N)) {
            buf.copy_from_slice(bytes);
            return Ok(buf);
        }
        if let Some(bytes) = addr.checked_sub(ROM.start).and_then(|off| self.rom.get(off as usize..off as usize + N)) {
            buf.copy_from_slice(bytes);
            return Ok(buf);
        }
        for (i, b) in buf.iter_mut().enumerate() {
            let a = addr.wrapping_add(i as u32);
            let Some(value) = self.read_mem(a) else { self.last_fault = Some((a, false)); return Err(Fault::Unmapped); };
            *b = value;
        }
        Ok(buf)
    }

    fn write_memory(&mut self, addr: u32, data: &[u8]) -> Result<(), Fault> {
        if SRAM.contains(&addr) {
            let off = (addr - SRAM.start) as usize;
            if let Some(bytes) = self.sram.get_mut(off..off + data.len()) {
                bytes.copy_from_slice(data);
                let first = ((off as u32).saturating_sub(PREV_PAGE_BYTES) >> VPAGE_SHIFT) as usize;
                let last = (off + data.len() - 1) >> VPAGE_SHIFT;
                for v in &mut self.code_ver[first..=last] { *v = v.wrapping_add(1); }
                return Ok(());
            }
        }
        for (i, &byte) in data.iter().enumerate() {
            let a = addr.wrapping_add(i as u32);
            if let Some((entry, offset)) = self.xip_page(a) {
                if entry & MMU_PSRAM == 0 { self.last_fault = Some((a, true)); return Err(Fault::Prohibited); }
                if let Some(p) = self.psram.get_mut(offset) {
                    *p = byte;
                    self.code_ver[PSRAM_CODE] = self.code_ver[PSRAM_CODE].wrapping_add(1);
                    continue;
                }
            }
            self.last_fault = Some((a, true));
            return Err(if ROM.contains(&a) { Fault::Prohibited } else { Fault::Unmapped });
        }
        Ok(())
    }

    fn bump_xip(&mut self) {
        for v in &mut self.code_ver[FLASH_CODE..=PSRAM_CODE] { *v = v.wrapping_add(1); }
    }

    fn dma_read(sram: &[u8], addr: u32, len: usize) -> Option<&[u8]> {
        let off = addr.checked_sub(SRAM.start)? as usize;
        sram.get(off..off.checked_add(len)?)
    }

    fn dma_word(sram: &[u8], addr: u32) -> u32 {
        Self::dma_read(sram, addr, 4).map_or(0, |word| u32::from_le_bytes(word.try_into().unwrap()))
    }

    fn dma_write(&mut self, addr: u32, bytes: &[u8]) -> bool {
        Self::dma_read(&self.sram, addr, bytes.len()).is_some() && self.write_memory(addr, bytes).is_ok()
    }

    fn wifi_tx(&mut self, now_us: u64) {
        // The TX descriptor contains the length and address of the packet. A ROM
        // TX packet has an 8-byte control header, whose low 14 bits are the frame length.
        const TX_HEADER: usize = 8;
        for (queue, desc) in std::mem::take(&mut self.periph.wifi.tx_pending) {
            let control = Self::dma_word(&self.sram, desc);
            let pkt = Self::dma_word(&self.sram, desc + 4);
            let size = ((control >> 14) & wifi::DESC_LEN) as usize;
            let len = (Self::dma_word(&self.sram, pkt) & wifi::DESC_LEN) as usize;
            let frame = Self::dma_read(&self.sram, pkt, size)
                .and_then(|p| p.get(TX_HEADER..TX_HEADER + len)).filter(|f| f.len() >= 10)
                .map(<[u8]>::to_vec);
            let mac = &mut self.periph.wifi;
            mac.tx_complete(queue, frame.is_some());
            if let Some(frame) = frame {
                if self.debug.has("wifi-frames") { eprintln!("[c61 wifi] TX DMA queue {queue} {}", esp_soc::wifi::describe(&frame)); }
                mac.link.station_tx(&frame, now_us);
            } else if self.debug.has("wifi-frames") {
                eprintln!("[c61 wifi] TX malformed queue {queue} descriptor {control:#010x}, DMA length {size}, frame length {len}");
            }
        }
    }

    fn wifi_rx(&mut self, now_us: u64) {
        let link = &self.periph.wifi.link;
        if link.nothing_due(now_us) { return; }
        let busy = Self::dma_word(&self.sram, link.last_rx_desc()) & RX_DESC_HAS_DATA != 0;
        let Some(frame) = self.periph.wifi.link.next_rx(now_us, busy) else { return };
        let Some(desc) = self.periph.wifi.rx_descriptor() else { self.periph.wifi.link.drop_rx_unarmed(); return };
        let control = Self::dma_word(&self.sram, desc);
        let buf = Self::dma_word(&self.sram, desc + 4);
        let next = Self::dma_word(&self.sram, desc + 8);
        let total = wifi::RX_HEADER + frame.len() + 4;
        if control & (wifi::DESC_OWNER | RX_DESC_HAS_DATA) != wifi::DESC_OWNER || total > (control & wifi::DESC_LEN) as usize {
            self.periph.wifi.link.drop_rx();
            return;
        }
        let link = &self.periph.wifi.link;
        let mut words = [0u32; wifi::RX_HEADER / 4];
        words[0] = u32::from(link.rx_meta(&frame).1 as u8) | link.rx_match(&frame);
        words[3] = now_us as u32;
        words[14] = (frame.len() + 4) as u32;
        let mut packet: Vec<u8> = words.into_iter().flat_map(u32::to_le_bytes).collect();
        packet.extend_from_slice(&frame);
        packet.extend_from_slice(&esp_soc::wifi::fcs(&frame).to_le_bytes());
        let filled = (control & !(wifi::DESC_LEN << 14)) | (total as u32) << 14 | RX_DESC_HAS_DATA;
        if self.dma_write(buf, &packet) && self.dma_write(desc, &filled.to_le_bytes()) {
            self.periph.wifi.rx_filled(desc, next);
            if self.debug.has("wifi-frames") { eprintln!("[c61 wifi] RX DMA {}", esp_soc::wifi::describe(&frame)); }
        } else {
            self.periph.wifi.link.drop_rx();
        }
    }

    fn is_mmio(addr: u32) -> bool { MMIO.contains(&addr) || (CLIC..CLIC + 0x2000).contains(&addr) }

    fn note_mmio(&mut self, addr: u32, v: u32, write: bool) {
        let m = &mut self.periph.misc;
        if let Some(log) = &mut m.mmio_log { log.push((m.cur_pc, addr, v, write)); }
        if m.log_all { eprintln!("[c61 mmio] pc={:#010x} {} {addr:#010x} {v:#010x}", m.cur_pc, if write { "W" } else { "R" }); }
    }

    fn mmio_read(&mut self, addr: u32) -> u32 {
        if matches!(addr, 0x6009_1064 | 0x6009_1074) { self.board_edges(); }
        let v = match addr {
            // spi_mem_c_reg.h (MSPI0 item data, index and MMU power controls).
            0x6000_237c => self.mmu[self.mmu_index as usize],
            0x6000_2380 => self.mmu_index,
            0x6000_2384 => self.mmu_power,
            wifi::TIME => (self.cycles / CYCLES_PER_US) as u32,
            wifi::BASE..wifi::END => self.periph.wifi.read(addr - wifi::BASE, self.cycles),
            _ if RfStartup::contains(addr) => self.rf.read(addr, self.cycles),
            _ => self.periph.read(addr),
        };
        self.irq_dirty |= matches!(addr, 0x6000_0000 | 0x6000_1000 | 0x6000_6000 | 0x6000_f000);
        self.note_mmio(addr, v, false);
        v
    }

    fn mmio_write(&mut self, addr: u32, v: u32, lanes: u32) {
        self.note_mmio(addr, v, true);
        match addr {
            0x6000_237c => {
                self.mmu[self.mmu_index as usize] = v & 0xfff;
                self.bump_xip();
            }
            0x6000_2380 => self.mmu_index = v & MMU_PAGE,
            0x6000_2384 => { self.mmu_power = v; self.bump_xip(); }
            _ if matches!(addr & !0xfff, SPI0 | SPI1) => {
                let spi = &mut self.periph.spi[usize::from(addr & !0xfff == SPI1)];
                if spi.write(addr & 0xfff, v) {
                    spi.execute(&mut self.flash, &mut self.psram);
                    let dirty = !spi.dirty.is_empty();
                    for (mem, off, len) in spi.dirty.drain(..) {
                        if mem == esp_periph::DirtyMem::Flash { self.periph.wifi.link.flash_written(off, len); }
                    }
                    if dirty { self.bump_xip(); }
                }
            }
            wifi::BASE..wifi::END => {
                let off = addr - wifi::BASE;
                let sram = &self.sram;
                self.periph.wifi.write(off, v, self.cycles, |addr| Self::dma_word(sram, addr));
                self.irq_dirty = true;
            }
            wifi::MODEM_RESET => {
                if v & wifi::RESET_MAC != 0 && self.periph.read(addr) & wifi::RESET_MAC == 0 {
                    self.periph.wifi.reset();
                    self.irq_dirty = true;
                }
                self.periph.write(addr, v, lanes);
            }
            _ if RfStartup::contains(addr) => self.rf.write(addr, v, self.cycles),
            _ => self.periph.write(addr, v, lanes),
        }
        if (0x6009_0000..0x6009_2000).contains(&addr) && self.board.observes_gpio_pads() {
            self.board.gpio_waveform_at(self.cycles, PINS.routes(&self.periph.gpio, &self.periph.mux));
            let changes = &self.periph.gpio.changes;
            self.board.gpio_output_at(self.cycles, changes, self.periph.gpio.enable, self.periph.gpio.out);
            self.periph.gpio.changes.clear();
            self.board_edges();
        } else if addr & !0xfff == 0x6000_4000 {
            self.board_edges();
        }
        if addr & !0xfff == GPSPI2 {
            if let Some(transfer) = self.periph.spi2.take_transfer() {
                // C61 gpio_sig_map.h: CLK, Q, D, CS0..5. The C158 slot uses matrix routes.
                let pins = PINS.routes(&self.periph.gpio, &self.periph.mux)
                    .spi_pins(&self.periph.spi2, [64, 65, 66, 69, 102, 103, 104, 105, 106], 256, &[]);
                let rx = self.board.spi_transfer_pins(2, pins, &transfer.tx, transfer.rx_len);
                self.periph.spi2.finish_transfer(transfer, &rx);
            }
        }
        self.irq_dirty |= self.periph.affects_irq(addr);
    }

    fn read<const N: usize>(&mut self, addr: u32) -> Result<[u8; N], Fault> {
        if !Self::is_mmio(addr) { return self.read_memory(addr); }
        let at = (addr & 3) as usize;
        if at + N > 4 { return Err(Fault::Misaligned); }
        let mut data = [0; N];
        data.copy_from_slice(&self.mmio_read(addr & !3).to_le_bytes()[at..at + N]);
        Ok(data)
    }

    fn write(&mut self, addr: u32, data: &[u8]) -> Result<(), Fault> {
        if !Self::is_mmio(addr) { return self.write_memory(addr, data); }
        let at = (addr & 3) as usize;
        if at + data.len() > 4 { return Err(Fault::Misaligned); }
        let lanes = ((1 << data.len()) - 1) << at;
        let base = addr & !3;
        let mut bytes = if data.len() == 4 || (CLIC..CLIC + 0x2000).contains(&addr) { [0; 4] } else { self.mmio_read(base).to_le_bytes() };
        bytes[at..at + data.len()].copy_from_slice(data);
        self.mmio_write(base, u32::from_le_bytes(bytes), lanes);
        Ok(())
    }
}

impl Bus for SocBus {
    fn read8(&mut self, a: u32) -> Result<u8, Fault> { Ok(self.read::<1>(a)?[0]) }
    fn read16(&mut self, a: u32) -> Result<u16, Fault> { self.read(a).map(u16::from_le_bytes) }
    fn read32(&mut self, a: u32) -> Result<u32, Fault> { self.read(a).map(u32::from_le_bytes) }
    fn write8(&mut self, a: u32, v: u8) -> Result<(), Fault> { self.write(a, &[v]) }
    fn write16(&mut self, a: u32, v: u16) -> Result<(), Fault> { self.write(a, &v.to_le_bytes()) }
    fn write32(&mut self, a: u32, v: u32) -> Result<(), Fault> { self.write(a, &v.to_le_bytes()) }
    fn fetch(&mut self, pc: u32) -> Result<[u8; 4], Fault> {
        self.fetch_ahead(pc).ok_or_else(|| { self.last_fault = Some((pc, false)); Fault::Unmapped })
    }
    fn fetch_ahead(&mut self, pc: u32) -> Option<[u8; 4]> {
        let low = self.read_mem(pc)?;
        let high = self.read_mem(pc.wrapping_add(1))?;
        Some([low, high, self.read_mem(pc.wrapping_add(2)).unwrap_or(0), self.read_mem(pc.wrapping_add(3)).unwrap_or(0)])
    }
    fn code_page(&mut self, pc: u32) -> u32 {
        if SRAM.contains(&pc) { (pc - SRAM.start) >> VPAGE_SHIFT }
        else if ROM.contains(&pc) { ROM_CODE as u32 }
        else if self.xip_page(pc).is_some_and(|(entry, _)| entry & MMU_PSRAM != 0) { PSRAM_CODE as u32 }
        else { FLASH_CODE as u32 }
    }
    fn note_code_page(&mut self, _: u32) {}
    fn block_break(&self) -> bool { self.irq_dirty }

    fn page_versions(&self) -> &[u32] { &self.code_ver }
    fn note_pc(&mut self, pc: u32) { self.periph.misc.cur_pc = pc; }
    fn tick(&mut self, cycles: u32) -> u32 {
        let before = self.cycles;
        self.cycles += u64::from(cycles);
        self.periph.tick(before, self.cycles);
        let now_us = self.cycles / CYCLES_PER_US;
        if !self.periph.wifi.tx_pending.is_empty() { self.wifi_tx(now_us); }
        if self.periph.wifi.link.on_air() {
            self.wifi_rx(now_us);
            self.periph.wifi.link.net_step(now_us);
        }
        self.board.advance_to(self.cycles);
        self.board_edges();
        self.irq_dirty = true;
        cycles
    }
}

impl esp_soc::SocBus for SocBus {
    fn wifi_link(&self) -> Option<&esp_soc::wifi::StationLink> { Some(&self.periph.wifi.link) }
    fn wifi_link_mut(&mut self) -> Option<&mut esp_soc::wifi::StationLink> { Some(&mut self.periph.wifi.link) }
    fn attach_wifi(&mut self, cfg: esp_soc::wifi::ApConfig, nat: Option<esp_soc::nat::Nat>) -> Result<(), String> {
        self.periph.wifi.link.attach_new(cfg, nat, &self.debug);
        Ok(())
    }
    fn add_wifi_ap(&mut self, cfg: esp_soc::wifi::ApConfig) -> Result<(), String> {
        self.periph.wifi.link.add_ap(cfg, &self.debug)
    }
    fn set_net_tap(&mut self, tap: esp_soc::netcap::NetTap) -> Result<(), String> {
        self.periph.wifi.link.set_tap(tap);
        Ok(())
    }
    fn revalidate_flash_egress(&mut self) { self.periph.wifi.link.revalidate_flash_egress(&self.flash); }
    fn audio(&self) -> (&[i16], u32) { self.board.board_audio() }
    fn attach_sd_card(&mut self, image: Box<dyn esp_periph::sdmmc::SdStore>, config: esp_periph::sdmmc::SdCardConfig) -> Result<String, String> {
        if config.timed_bus || !self.board.has_spi_sd_slot() { return Err("C61 supports the CoreMatrix SPI SD slot without timed SDMMC".into()); }
        let card = esp_periph::sdmmc::SdCard::with_config(image, config)?;
        let description = format!("{}, {} blocks, in the CoreMatrix SPI socket", card.describe(), card.blocks());
        self.board.insert_spi_sd(card);
        Ok(description)
    }
    fn irq_sources_of(&self, _: usize, line: u32) -> Vec<usize> { self.periph.irq_sources_of(line) }
    fn set_flash_size(&mut self, bytes: usize) {
        self.flash = vec![0xff; bytes];
        for spi in &mut self.periph.spi { spi.jedec = esp_periph::flash_jedec(false, bytes); }
        self.bump_xip();
    }
    fn cycles(&self) -> u64 { self.cycles }
    fn next_deadline(&self) -> Option<u64> {
        let i2c = esp_periph::Device::next_deadline(&self.periph.hp_i2c);
        i2c.into_iter().chain(self.board.next_deadline().map(|due| due.saturating_sub(self.cycles))).min()
    }
    fn irq_dirty(&mut self) -> &mut bool { &mut self.irq_dirty }
    fn refresh_irq(&mut self) -> bool { self.periph.refresh(); true }
    fn misc(&mut self) -> &mut esp_periph::Misc { &mut self.periph.misc }

    fn load_bytes(&mut self, addr: u32, data: &[u8]) -> Result<(), String> {
        if data.is_empty() { return Ok(()); }
        if ROM.contains(&addr) {
            let off = (addr - ROM.start) as usize;
            let end = off.checked_add(data.len()).ok_or("ROM segment length overflow")?;
            self.rom.get_mut(off..end).ok_or("segment beyond C61 ROM")?.copy_from_slice(data);
            self.code_ver[ROM_CODE] = self.code_ver[ROM_CODE].wrapping_add(1);
            return Ok(());
        }
        let end = u32::try_from(data.len()).ok().and_then(|n| addr.checked_add(n));
        if !SRAM.contains(&addr) || end.is_none_or(|end| end > SRAM.end) { return Err(format!("unmapped segment at {addr:#x}")); }
        self.write_memory(addr, data).map_err(|err| format!("load {addr:#x}: {err:?}"))
    }

    fn flash_contents(&self) -> &[u8] { &self.flash }
    fn write_flash(&mut self, offset: usize, data: &[u8]) -> Result<(), String> {
        let end = offset.checked_add(data.len()).ok_or("Flash write overflow")?;
        self.flash.get_mut(offset..end).ok_or("write exceeds C61 Flash")?.copy_from_slice(data);
        self.periph.wifi.link.flash_written(offset, data.len());
        self.bump_xip();
        Ok(())
    }

    fn boot_app(&mut self, app_off: usize) -> Result<u32, String> {
        let image = self.flash.get(app_off..).ok_or("app offset beyond Flash")?;
        let img = esp_soc::image::parse(image)?;
        let shift = self.page_shift();
        let mask = (1 << shift) - 1;
        for seg in img.segments {
            let start = app_off + seg.file_off as usize;
            let end = start + seg.len as usize;
            let data = self.flash.get(start..end).ok_or("app segment exceeds Flash")?;
            if XIP.contains(&seg.load_addr) {
                let va = seg.load_addr - XIP.start;
                if va & mask != start as u32 & mask { return Err("app segment is not MMU-page aligned".into()); }
                let last = va.checked_add(seg.len).filter(|&end| end <= (MMU_ENTRIES as u32) << shift).ok_or("app segment exceeds MMU aperture")?;
                for (i, page) in (va >> shift..last.div_ceil(1 << shift)).enumerate() {
                    self.mmu[page as usize] = MMU_VALID | ((start as u32 >> shift) + i as u32);
                }
                self.bump_xip();
            } else {
                let copy = data.to_vec();
                self.load_bytes(seg.load_addr, &copy)?;
            }
        }
        Ok(img.entry)
    }

    fn reboot(&mut self, mac: [u8; 6]) -> u32 {
        self.revalidate_flash_egress();
        let old = std::mem::replace(&mut self.periph, Peripherals::new(mac, self.flash.len(), self.psram.len()));
        self.periph.efuse = old.efuse;
        self.periph.gpio.restore_external(&old.gpio);
        self.periph.gpio.strap = old.gpio.strap;
        self.periph.usb.connected = old.usb.connected;
        self.periph.reset_cause = old.reset.unwrap_or(old.reset_cause);
        self.periph.wifi.link = old.wifi.link.surviving_reboot();
        self.rf = RfStartup::default();
        self.mmu.fill(0);
        self.mmu_index = 0;
        self.mmu_power = 0;
        self.bump_xip();
        self.irq_dirty = true;
        self.connect_board();
        self.set_debug(&self.debug.clone());
        self.periph.reset_cause
    }
    fn sw_reset(&self) -> bool { self.periph.reset.is_some() }
    fn has_board_power(&self) -> bool { self.board_power.is_some() }
    fn soc_power_off(&self) -> bool { self.board_power == Some(false) }
    fn request_reset(&mut self, cause: u32) { self.periph.reset = Some(cause); }
    fn reset_cause(&self) -> u32 { self.periph.reset_cause }
    fn last_fault(&self) -> Option<(u32, bool)> { self.last_fault }
    fn console_take(&mut self) -> [Vec<u8>; 4] {
        let [a, b, c] = &mut self.periph.uart;
        [std::mem::take(&mut self.periph.usb.tx_out), std::mem::take(&mut a.tx_out), std::mem::take(&mut b.tx_out), std::mem::take(&mut c.tx_out)]
    }
    fn serial_input(&mut self, data: &[u8]) { self.periph.usb.host_input(data); self.irq_dirty = true; }
    fn uart_input(&mut self, n: usize, data: &[u8]) {
        if let Some(uart) = self.periph.uart.get_mut(n) { uart.host_input(data); self.irq_dirty = true; }
    }
    fn gpio_set_input(&mut self, pin: u8, level: bool) {
        self.irq_dirty |= self.periph.gpio.set_input(pin, level);
        if let Some(events) = &mut self.gpio_events { events.push((self.cycles, pin, level)); }
    }
    fn gpio_input(&self) -> u64 { self.periph.gpio.input }
    fn observe_gpio(&mut self, on: bool) { self.gpio_events = on.then(Vec::new); }
    fn take_gpio_events(&mut self) -> Vec<(u64, u8, bool)> { self.gpio_events.as_mut().map(std::mem::take).unwrap_or_default() }
    fn board_command(&mut self, verb: &str, args: &[&str]) -> bool {
        let ok = self.board.board_command(self.cycles, verb, args);
        self.board_edges();
        ok
    }
    fn report(&self) -> String {
        let mac = &self.periph.wifi;
        format!("{}; wifi_mac tx_dma={} rx_dma={} irq_acks={}", self.board.report(),
            mac.tx_dma, mac.link.rx_frames(), mac.irq_acks)
    }
    fn board(&mut self) -> &mut dyn BoardModel { &mut *self.board }
    fn board_ref(&self) -> &dyn BoardModel { &*self.board }
    fn set_debug(&mut self, f: &DebugFlags) {
        self.debug = f.clone();
        self.periph.misc.log_all = f.has("mmio");
        self.periph.usb.dbg = f.has("usb");
        esp_periph::Device::debug(&mut self.periph.hp_i2c, f.has("i2c"));
        for spi in &mut self.periph.spi { spi.log = f.has("spi"); }
    }
    fn set_strap(&mut self, v: u32) { self.periph.gpio.strap = v; }
    fn set_reset_cause(&mut self, v: u32) { self.periph.reset_cause = v; }
}

#[cfg(test)]
mod tests {
    use super::*;
    use esp_soc::SocBus as _;

    #[test]
    fn wifi_rx_reload_follows_the_appended_tail_link() {
        let mut bus = SocBus::new([0; 6], 4 * 1024 * 1024, 0);
        let rx_control = wifi::BASE + 0x80;
        let rx_base = wifi::BASE + 0x84;
        let rx_next = wifi::BASE + 0x88;
        let enable = 1 << 31;
        let tail = wifi::DMA_BASE + 0x100;
        let new_head = wifi::DMA_BASE + 0x200;

        bus.write32(rx_base, tail).unwrap();
        bus.write32(rx_control, enable).unwrap();
        bus.periph.wifi.rx_filled(tail, 0);
        bus.write32(rx_control, enable | 1).unwrap();
        assert_eq!(bus.read32(rx_next).unwrap(), 0);

        bus.write32(tail + 8, new_head).unwrap();
        bus.write32(rx_control, enable | 1).unwrap();
        assert_eq!(bus.read32(rx_next).unwrap(), 0x200);
        assert_eq!(bus.periph.wifi.rx_descriptor(), Some(new_head));
    }

    #[test]
    fn lp_aon_software_reset_uses_the_register_address_and_trigger_bit() {
        let mac = [0; 6];
        let mut bus = SocBus::new(mac, 4 * 1024 * 1024, 0);

        bus.write32(0x600b_1034, 1 << 28).unwrap();
        bus.write32(0x600b_1038, 1 << 31).unwrap();
        assert!(!bus.sw_reset());

        bus.write32(0x600b_1034, 1 << 31).unwrap();
        assert!(bus.sw_reset());
        assert_eq!(bus.reboot(mac), 3);
        assert!(!bus.sw_reset());

        bus.write32(0x600b_1038, 1 << 28).unwrap();
        assert!(bus.sw_reset());
        assert_eq!(bus.reboot(mac), 12);
        assert!(!bus.sw_reset());
    }

    #[test]
    fn pm1_can_hold_c61_off_and_restart_it_with_a_power_key() {
        let mac = [0; 6];
        let mut bus = SocBus::new(mac, 4 * 1024 * 1024, 0);
        bus.attach_board(Box::new(crate::board::CoreMatrix::new()));
        let (_, _, mut pm1) = bus.board.i2c_devices().into_iter()
            .find(|&(_, address, _)| address == esp_periph::i2c::m5::M5pm1::ADDRESS).unwrap();

        assert!(pm1.start(false));
        assert!(pm1.write(0x0c));
        assert!(pm1.write(0xa1));
        pm1.stop();
        bus.tick(1);

        assert!(bus.soc_power_off());
        assert!(!bus.sw_reset());
        assert!(bus.board_command("pwrkey", &["100"]));
        assert!(!bus.soc_power_off());
        assert!(bus.sw_reset());
        assert_eq!(bus.reboot(mac), 1);
        assert!(!bus.sw_reset());
    }
}
