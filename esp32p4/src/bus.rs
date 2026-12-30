//! ESP32-P4 memory map (IDF v5.5.3 components/soc/esp32p4/include/soc/soc.h and ext_mem_defs.h).
//!
//! L2MEM (768 KB at 0x4FF00000) holds code and data; the 128 KB mask ROM sits at 0x4FC00000, the
//! 8 KB TCM at 0x30100000, the LP ROM and LP RAM at 0x50100000 / 0x50108000. Flash
//! (0x40000000) and PSRAM (0x48000000) are 64 MB windows, each behind its own 1024-entry MMU of
//! 64 KB pages, programmed through the item index / content registers of the flash controller
//! (SPI_MEM_C) and of the PSRAM controller (SPI_MEM_S). Each of these has a non-cacheable alias
//! at +0x4000_0000 (SOC_NON_CACHEABLE_OFFSET); caches are not modelled, so both views are one.
//!
//! The bus versions the code it fetches (`Bus::page_versions`, laid out at `CODE_PAGES`), so the
//! cores run decoded blocks and their JIT (EX265, EX269).

use crate::periph::Peripherals;
use riscv_rv32::bus::{Bus, Fault};

pub const ROM_LOW: u32 = 0x4FC0_0000;
pub const ROM_HIGH: u32 = 0x4FC2_0000;
pub const L2MEM_LOW: u32 = 0x4FF0_0000;
pub const L2MEM_HIGH: u32 = 0x4FFC_0000;
pub const TCM_LOW: u32 = 0x3010_0000;
pub const TCM_HIGH: u32 = 0x3010_2000;
pub const LP_ROM_LOW: u32 = 0x5010_0000;
pub const LP_ROM_HIGH: u32 = 0x5010_4000;
pub const LP_RAM_LOW: u32 = 0x5010_8000;
pub const LP_RAM_HIGH: u32 = 0x5011_0000;
pub const FLASH_LOW: u32 = 0x4000_0000;
pub const FLASH_HIGH: u32 = 0x4400_0000;
pub const PSRAM_LOW: u32 = 0x4800_0000;
pub const PSRAM_HIGH: u32 = 0x4C00_0000;
pub const UNCACHED_OFFSET: u32 = 0x4000_0000;
pub const MMU_ENTRIES: usize = 1024;
pub const MMU_PAGE_SHIFT: u32 = 16;
/// Flash MMU entry: page in bits 10:0, VALID bit 12 (SENSITIVE bit 13 marks encrypted pages).
pub const MMU_FLASH_VALID: u32 = 1 << 12;
pub const MMU_FLASH_PAGE_MASK: u32 = 0x7ff;
/// PSRAM MMU entry: page in bits 9:0, ACCESS_PSRAM bit 10, VALID bit 11.
pub const MMU_PSRAM_VALID: u32 = 1 << 11;
pub const MMU_PSRAM_PAGE_MASK: u32 = 0x3ff;
/// The controllers the MMUs are reached through, and their item registers
/// (register/hw_ver1/soc/spi_mem_c_reg.h:2627-2654, spi_mem_s_reg.h).
pub const FLASH_SPI0: u32 = 0x5008_C000;
pub const PSRAM_MSPI0: u32 = 0x5008_E000;
pub const SPI_MMU_ITEM_CONTENT: u32 = 0x37c;
pub const SPI_MMU_ITEM_INDEX: u32 = 0x380;
/// Both cores' CLIC blocks (include/soc/clic_reg.h).
pub const CLIC_LOW: u32 = 0x2080_0000;
pub const CLIC_HIGH: u32 = 0x2082_0000;

/// Which MMU an item register belongs to.
#[derive(Clone, Copy)]
enum Mmu { Flash, Psram }

const CODE_PAGE_SHIFT: u32 = emu_core::bus::VPAGE_SHIFT;
const L2_CODE: usize = 0;
const TCM_CODE: usize = L2_CODE + ((L2MEM_HIGH - L2MEM_LOW) >> CODE_PAGE_SHIFT) as usize;
const LP_CODE: usize = TCM_CODE + ((TCM_HIGH - TCM_LOW) >> CODE_PAGE_SHIFT) as usize;
const ROM_CODE: usize = LP_CODE + ((LP_RAM_HIGH - LP_RAM_LOW) >> CODE_PAGE_SHIFT) as usize;
const FLASH_CODE: usize = ROM_CODE + 1;
const PSRAM_CODE: usize = FLASH_CODE + MMU_ENTRIES;
/// Decoded-code versions (`Bus::page_versions`, EX265), one array for both cores: one counter
/// per 256-byte page of L2MEM, TCM and LP RAM, one for both mask ROMs, one per 64 KB page of the
/// flash window (its MMU entry; the uncached alias shares it), then one per 256-byte physical
/// page of PSRAM (every virtual address of a page, through either alias, has one version), which
/// `SocBus::resize_psram` adds to these. Memory map: IDF v5.5.4
/// components/soc/esp32p4/include/soc/soc.h:152-182, the same for every revision; MMU entries:
/// ext_mem_defs.h:57-78.
const CODE_PAGES: usize = PSRAM_CODE;
/// Every bus starts its versions where no earlier bus's can still be.
static CODE_EPOCH: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
/// The code versions of `n` bytes written at offset `off` of the memory whose versions start at
/// `code`: its pages, and the page before when the write reaches into the first three bytes of
/// one (a four-byte instruction there starts on that page). Indices past the array have no
/// version: `code_page` never gives one out.
#[inline(always)]
fn bump(ver: &mut [u32], code: usize, off: usize, n: usize) {
    let first = code + (off.saturating_sub(emu_core::bus::PREV_PAGE_BYTES as usize) >> CODE_PAGE_SHIFT);
    let last = (code + ((off + n.max(1) - 1) >> CODE_PAGE_SHIFT)).min(ver.len() - 1);
    if let Some(pages) = ver.get_mut(first..=last) { for v in pages { *v = v.wrapping_add(1); } }
}
/// The flash array changed at `n` bytes from `off`: the version of every flash-window page whose
/// MMU entry maps them, or the three bytes before (`fetch` reads an instruction's bytes on from
/// where its first one is, so one ending a 64 KB page reads the next flash page).
fn bump_flash(ver: &mut [u32], mmu: &[u32; MMU_ENTRIES], off: usize, n: usize) {
    let (lo, hi) = (off.saturating_sub(emu_core::bus::PREV_PAGE_BYTES as usize), off + n.max(1));
    for (page, &e) in mmu.iter().enumerate() {
        let at = ((e & MMU_FLASH_PAGE_MASK) as usize) << MMU_PAGE_SHIFT;
        if e & MMU_FLASH_VALID != 0 && at < hi && lo < at + (1 << MMU_PAGE_SHIFT) { ver[FLASH_CODE + page] = ver[FLASH_CODE + page].wrapping_add(1); }
    }
}

/// What the SDMMC host's IDMAC and the USB-OTG core's DMA reach: L2MEM and PSRAM
/// (SOC_SDMMC_PSRAM_DMA_CAPABLE, SOC_PSRAM_DMA_CAPABLE, IDF v5.5.3 include/soc/soc_caps.h;
/// components/usb/hcd_dwc.c:50, the USB-DWC's DMA reaching external RAM on the P4), at
/// their cached or uncached addresses. Caches are not modelled, so a DMA access sees what the
/// cores wrote. A write moves the code versions of what it wrote (`ver`).
pub(crate) struct DmaView<'a> { l2mem: &'a mut [u8], psram: &'a mut [u8], mmu: &'a [u32; MMU_ENTRIES], ver: &'a mut [u32] }
/// HP UART0–4 and LP UART FIFO registers (IDF v5.5.4 components/soc/esp32p4/register/soc/reg_base.h).
const UART_FIFOS: [u32; 6] = [0x500c_a000, 0x500c_b000, 0x500c_c000, 0x500c_d000, 0x500c_e000, 0x5012_1000];

impl DmaView<'_> {
    /// Preflight a contiguous guest destination, including every PSRAM MMU page.
    pub(crate) fn contains_destination(&mut self, mut addr: u32, mut size: usize) -> bool {
        while size != 0 {
            let Ok((span, _, _)) = self.span(addr) else { return false; };
            let bytes = span.len().min(size);
            let Some(next) = addr.checked_add(bytes as u32) else { return false; };
            addr = next;
            size -= bytes;
        }
        true
    }

    /// The memory at `addr` and how many bytes of it are contiguous there, with where its code
    /// versions start and its offset in that memory.
    fn span(&mut self, addr: u32) -> Result<(&mut [u8], usize, usize), Fault> {
        let a = if (0x8000_0000..0x9000_0000).contains(&addr) { addr - UNCACHED_OFFSET } else { addr };
        match a {
            L2MEM_LOW..=0x4FFB_FFFF => { let o = (a - L2MEM_LOW) as usize; Ok((&mut self.l2mem[o..], L2_CODE, o)) }
            PSRAM_LOW..=0x4BFF_FFFF => {
                let entry = self.mmu[((a - PSRAM_LOW) >> MMU_PAGE_SHIFT) as usize];
                if entry & MMU_PSRAM_VALID == 0 { return Err(Fault::Unmapped); }
                let off = (((entry & MMU_PSRAM_PAGE_MASK) as usize) << MMU_PAGE_SHIFT) | (a & 0xffff) as usize;
                let page_end = (off | 0xffff) + 1;
                self.psram.get_mut(off..page_end.min(self.psram.len())).filter(|s| !s.is_empty()).map(|s| (s, PSRAM_CODE, off)).ok_or(Fault::Unmapped)
            }
            _ => Err(Fault::Unmapped),
        }
    }
}
impl esp_periph::sdmmc::SdmmcMemory for DmaView<'_> {
    fn read(&mut self, mut addr: u32, mut buf: &mut [u8]) -> Result<(), Fault> {
        while !buf.is_empty() {
            let (s, _, _) = self.span(addr)?;
            let n = s.len().min(buf.len());
            buf[..n].copy_from_slice(&s[..n]);
            buf = &mut buf[n..];
            addr = addr.wrapping_add(n as u32);
        }
        Ok(())
    }
    /// A write that faults part-way has still changed, and versioned, the spans before the fault.
    fn write(&mut self, mut addr: u32, mut data: &[u8]) -> Result<(), Fault> {
        while !data.is_empty() {
            let (s, code, off) = self.span(addr)?;
            let n = s.len().min(data.len());
            s[..n].copy_from_slice(&data[..n]);
            bump(self.ver, code, off, n);
            data = &data[n..];
            addr = addr.wrapping_add(n as u32);
        }
        Ok(())
    }
}

// The shared GDMA receive walk uses the CPU Bus interface. Supply only DMA-visible memory.
impl Bus for DmaView<'_> {
    fn read8(&mut self, addr: u32) -> Result<u8, Fault> {
        let mut bytes = [0; 1]; esp_periph::sdmmc::SdmmcMemory::read(self, addr, &mut bytes)?; Ok(bytes[0])
    }
    fn read16(&mut self, addr: u32) -> Result<u16, Fault> {
        let mut bytes = [0; 2]; esp_periph::sdmmc::SdmmcMemory::read(self, addr, &mut bytes)?; Ok(u16::from_le_bytes(bytes))
    }
    fn read32(&mut self, addr: u32) -> Result<u32, Fault> {
        let mut bytes = [0; 4]; esp_periph::sdmmc::SdmmcMemory::read(self, addr, &mut bytes)?; Ok(u32::from_le_bytes(bytes))
    }
    fn write8(&mut self, addr: u32, v: u8) -> Result<(), Fault> { esp_periph::sdmmc::SdmmcMemory::write(self, addr, &[v]) }
    fn write16(&mut self, addr: u32, v: u16) -> Result<(), Fault> { esp_periph::sdmmc::SdmmcMemory::write(self, addr, &v.to_le_bytes()) }
    fn write32(&mut self, addr: u32, v: u32) -> Result<(), Fault> { esp_periph::sdmmc::SdmmcMemory::write(self, addr, &v.to_le_bytes()) }
    fn fetch(&mut self, addr: u32) -> Result<[u8; 4], Fault> { self.read32(addr).map(u32::to_le_bytes) }
    fn note_code_page(&mut self, _index: u32) {}
}

/// An AXI-GDMA OUT channel's view of memory: descriptors and buffers in L2MEM or PSRAM.
struct AxiOut<'a> { mem: DmaView<'a>, channel: &'a mut esp_periph::gdma::GdmaOutCh }
impl esp_periph::gdma::OutMemory for AxiOut<'_> {
    fn out_channel(&mut self) -> &mut esp_periph::gdma::GdmaOutCh { self.channel }
    fn word(&mut self, address: u32) -> Result<u32, Fault> {
        let mut b = [0u8; 4];
        esp_periph::sdmmc::SdmmcMemory::read(&mut self.mem, address, &mut b)?;
        Ok(u32::from_le_bytes(b))
    }
    fn append(&mut self, address: u32, count: usize, out: &mut Vec<u8>) -> Result<(), (u32, Fault)> {
        let start = out.len();
        out.resize(start + count, 0);
        esp_periph::sdmmc::SdmmcMemory::read(&mut self.mem, address, &mut out[start..]).map_err(|f| { out.truncate(start); (address, f) })
    }
    fn writeback(&mut self, address: u32, value: u32) -> Result<(), Fault> {
        esp_periph::sdmmc::SdmmcMemory::write(&mut self.mem, address, &value.to_le_bytes())
    }
}

pub struct SocBus {
    pub rom: Vec<u8>,
    pub l2mem: Vec<u8>,
    pub tcm: Vec<u8>,
    pub lp_rom: Vec<u8>,
    pub lp_ram: Vec<u8>,
    pub flash: Vec<u8>,
    pub psram: Vec<u8>,
    /// Changing these or the memories above from outside the guest needs `invalidate_code`.
    pub mmu_flash: Box<[u32; MMU_ENTRIES]>,
    pub mmu_psram: Box<[u32; MMU_ENTRIES]>,
    /// `Bus::page_versions` (`CODE_PAGES`); it only grows, as the JIT's code requires
    code_ver: Vec<u32>,
    pub mmu_flash_index: u32,
    pub mmu_psram_index: u32,
    pub periph: Peripherals,
    /// wafer version the efuses report, kept across a reset
    pub wafer: (u32, u32),
    pub board: esp_soc::Board,
    pub(crate) board_deadlines: bool,
    pub(crate) board_power: Option<bool>,
    pub(crate) cold_reboot: bool,
    pub cycles: u64,
    pub last_fault: Option<(u32, bool)>,
    /// a peripheral write may have moved an interrupt line: re-derive before the next instruction
    pub irq_dirty: bool,
    /// A UART interrupt enable was written: its level is presented after the delivery latency (see `periph_write`).
    ena_latency: esp_periph::uart::EnaLatency,
    /// Host input is queued on a UART or an INT_ENA latency is pending: the only time the tick and the idle
    /// deadline look at the UARTs, so an ordinary run pays one flag test for them.
    pub(crate) uart_busy: bool,
    pub gpio_events: Option<Vec<(u64, u8, bool)>>,
    pub debug: esp_soc::DebugFlags,
    /// the core the machine is running, for the core-local CLIC window (`Soc::select_core`)
    pub cur_core: usize,
    /// each hart's LR reservation (the word); a store by the other hart to it breaks it
    pub reservation: [Option<u32>; 2],
    /// the core whose store requested the pending software reset, and that store's PC
    pub reset_request: Option<(usize, u32)>,
    /// where each core was when the reset took effect (`SocBus::note_core_pcs`)
    pub core_pcs: [u32; 2],
    pub flash_egress: Option<esp_soc::net::flash_watch::FlashWatch>,
    /// Route host-side BLE commands to the C6 radio over the existing co-simulation.
    pub(crate) hosted_ble: Option<std::rc::Rc<std::cell::RefCell<crate::coproc::Coproc>>>,
    pub(crate) hosted_radio: Option<std::rc::Weak<std::cell::RefCell<crate::coproc::Coproc>>>,
}

impl SocBus {
    pub fn new(flash_size: usize, mac: [u8; 6], wafer: (u32, u32)) -> Self {
        SocBus {
            rom: vec![0; (ROM_HIGH - ROM_LOW) as usize], l2mem: vec![0; (L2MEM_HIGH - L2MEM_LOW) as usize], tcm: vec![0; (TCM_HIGH - TCM_LOW) as usize],
            lp_rom: vec![0; (LP_ROM_HIGH - LP_ROM_LOW) as usize], lp_ram: vec![0; (LP_RAM_HIGH - LP_RAM_LOW) as usize],
            flash: vec![0xff; flash_size], psram: Vec::new(),
            mmu_flash: Box::new([0; MMU_ENTRIES]), mmu_psram: Box::new([0; MMU_ENTRIES]), mmu_flash_index: 0, mmu_psram_index: 0,
            code_ver: vec![CODE_EPOCH.fetch_add(1 << 20, std::sync::atomic::Ordering::Relaxed); CODE_PAGES],
            periph: Peripherals::new(mac, wafer), wafer, board: Box::new(esp_soc::NoBoard), board_deadlines: false, board_power: None, cold_reboot: false,
            cycles: 0, last_fault: None, irq_dirty: true, ena_latency: Default::default(), uart_busy: false, gpio_events: None, debug: Default::default(), cur_core: 0, reservation: [None; 2], reset_request: None, core_pcs: [0; 2], flash_egress: None,
            hosted_ble: None,
            hosted_radio: None,
        }
    }

    /// Resolve to (buffer, offset, where the code versions of a writable buffer start). The flash
    /// and PSRAM windows go through their MMUs.
    #[inline(always)]
    fn resolve(&mut self, addr: u32) -> Option<(&mut Vec<u8>, usize, Option<usize>)> {
        let a = if (0x8000_0000..0x9000_0000).contains(&addr) { addr - UNCACHED_OFFSET } else { addr };
        match a {
            L2MEM_LOW..=0x4FFB_FFFF => Some((&mut self.l2mem, (a - L2MEM_LOW) as usize, Some(L2_CODE))),
            FLASH_LOW..=0x43FF_FFFF => {
                let entry = self.mmu_flash[((a - FLASH_LOW) >> MMU_PAGE_SHIFT) as usize];
                if entry & MMU_FLASH_VALID == 0 { return None; }
                let off = (((entry & MMU_FLASH_PAGE_MASK) as usize) << MMU_PAGE_SHIFT) | (a & 0xffff) as usize;
                if off < self.flash.len() { Some((&mut self.flash, off, None)) } else { None }
            }
            PSRAM_LOW..=0x4BFF_FFFF => {
                let off = self.psram_phys(a)?;
                Some((&mut self.psram, off, Some(PSRAM_CODE)))
            }
            ROM_LOW..=0x4FC1_FFFF => Some((&mut self.rom, (a - ROM_LOW) as usize, None)),
            TCM_LOW..=0x3010_1FFF => Some((&mut self.tcm, (a - TCM_LOW) as usize, Some(TCM_CODE))),
            LP_RAM_LOW..=0x5010_FFFF => Some((&mut self.lp_ram, (a - LP_RAM_LOW) as usize, Some(LP_CODE))),
            LP_ROM_LOW..=0x5010_3FFF => Some((&mut self.lp_rom, (a - LP_ROM_LOW) as usize, None)),
            _ => None,
        }
    }

    /// The PSRAM offset a (cached) PSRAM-window address maps to, if it is mapped and backed.
    #[inline(always)]
    fn psram_phys(&self, a: u32) -> Option<usize> {
        let entry = self.mmu_psram[((a - PSRAM_LOW) >> MMU_PAGE_SHIFT) as usize];
        if entry & MMU_PSRAM_VALID == 0 { return None; }
        let off = (((entry & MMU_PSRAM_PAGE_MASK) as usize) << MMU_PAGE_SHIFT) | (a & 0xffff) as usize;
        (off < self.psram.len()).then_some(off)
    }

    /// Decoded code may no longer match anything: after loading or changing memory, the MMUs or
    /// the memory sizes from outside the guest's own accesses.
    pub fn invalidate_code(&mut self) { for v in &mut self.code_ver { *v = v.wrapping_add(1); } }

    /// `bytes` of PSRAM (0 = none), zeroed, with a code version per page. The versions never
    /// shrink: compiled code reads them without a bounds check.
    pub(crate) fn resize_psram(&mut self, bytes: usize) {
        self.psram = vec![0; bytes];
        let pages = CODE_PAGES + bytes.div_ceil(1 << CODE_PAGE_SHIFT);
        if pages > self.code_ver.len() { let epoch = self.code_ver[0]; self.code_ver.resize(pages, epoch); }
        self.invalidate_code();
    }

    /// The bytes `fetch` reads at `pc`, or `None` where it faults.
    #[inline(always)]
    fn fetch_bytes(&mut self, pc: u32) -> Option<[u8; 4]> {
        match self.resolve(pc) {
            Some((b, o, _)) if o < b.len() => {
                let mut r = [0u8; 4];
                for (i, x) in r.iter_mut().enumerate() { if let Some(&v) = b.get(o + i) { *x = v; } }
                Some(r)
            }
            _ => None,
        }
    }

    /// A CPU store of `v` at `addr` to memory, moving the code versions of what it wrote.
    #[inline(always)]
    fn store<const N: usize>(&mut self, addr: u32, v: [u8; N]) -> Result<(), Fault> {
        self.break_reservation(addr);
        match self.resolve(addr) {
            Some((b, o, Some(code))) if o + N <= b.len() => { b[o..o + N].copy_from_slice(&v); bump(&mut self.code_ver, code, o, N); Ok(()) }
            _ => { self.last_fault = Some((addr, true)); Err(Fault::Prohibited) }
        }
    }

    /// The CPU-subsystem window (CLIC, debug), the CPU peripherals (cache, ASSIST_DEBUG) and the
    /// HP and LP peripherals; the LP ROM and RAM between the last two are memory.
    #[inline]
    fn is_periph(addr: u32) -> bool {
        match addr >> 28 {
            0x2 => true,
            0x3 => (0x3FF0_0000..0x3FF2_0000).contains(&addr),
            0x5 => addr < 0x5010_0000 || (0x5011_0000..0x5013_0000).contains(&addr),
            _ => false,
        }
    }

    fn mmu_reg(a: u32) -> Option<(Mmu, u32)> {
        let o = a & 0xfff;
        if o != SPI_MMU_ITEM_CONTENT && o != SPI_MMU_ITEM_INDEX { return None; }
        match a & !0xfff { FLASH_SPI0 => Some((Mmu::Flash, o)), PSRAM_MSPI0 => Some((Mmu::Psram, o)), _ => None }
    }

    fn mmu_read(&self, m: Mmu, o: u32) -> u32 {
        match (m, o) {
            (Mmu::Flash, SPI_MMU_ITEM_INDEX) => self.mmu_flash_index,
            (Mmu::Flash, _) => self.mmu_flash[self.mmu_flash_index as usize % MMU_ENTRIES],
            (Mmu::Psram, SPI_MMU_ITEM_INDEX) => self.mmu_psram_index,
            (Mmu::Psram, _) => self.mmu_psram[self.mmu_psram_index as usize % MMU_ENTRIES],
        }
    }

    /// An entry that changes moves the code versions of what the window showed through it: the
    /// flash page's version, or those of the PSRAM page it mapped (the code versioned there was
    /// fetched through this entry).
    fn mmu_write(&mut self, m: Mmu, o: u32, v: u32) {
        match (m, o) {
            (Mmu::Flash, SPI_MMU_ITEM_INDEX) => self.mmu_flash_index = v & 0x3ff,
            (Mmu::Flash, _) => {
                let i = self.mmu_flash_index as usize % MMU_ENTRIES;
                if self.mmu_flash[i] != v & 0x3fff { self.mmu_flash[i] = v & 0x3fff; self.code_ver[FLASH_CODE + i] = self.code_ver[FLASH_CODE + i].wrapping_add(1); }
            }
            (Mmu::Psram, SPI_MMU_ITEM_INDEX) => self.mmu_psram_index = v & 0x3ff,
            (Mmu::Psram, _) => {
                let i = self.mmu_psram_index as usize % MMU_ENTRIES;
                let old = std::mem::replace(&mut self.mmu_psram[i], v & 0x1fff);
                if old != v & 0x1fff && old & MMU_PSRAM_VALID != 0 { bump(&mut self.code_ver, PSRAM_CODE, ((old & MMU_PSRAM_PAGE_MASK) as usize) << MMU_PAGE_SHIFT, 1 << MMU_PAGE_SHIFT); }
            }
        }
    }

    /// The CLIC window is per core: the running core's own block at 0x20800000, the other core's
    /// at 0x20810000 (include/soc/interrupt_reg.h, INTERRUPT_CURRENT/OTHER_CORE_INT_THRESH_REG).
    #[inline]
    fn clic_view(&self, a: u32) -> u32 { if self.cur_core == 1 && (CLIC_LOW..CLIC_HIGH).contains(&a) { a ^ 0x1_0000 } else { a } }

    fn periph_read(&mut self, addr: u32, size: u32) -> u32 {
        let a = self.clic_view(addr & !3);
        let uart = UART_FIFOS.iter().position(|&f| f == a);
        let before = uart.map(|i| self.periph.uart[i].irq());
        let dsi_irq = if a >> 12 == crate::dsi::HOST_BLOCK && matches!(a & 0xfff, 0x70 | 0xc0) {
            Some(self.periph.dsi.host_irq())
        } else { None };
        let w = match Self::mmu_reg(a) { Some((m, o)) => self.mmu_read(m, o), None => self.periph.read32(a) };
        // RXFIFO_FULL follows the FIFO level (`Uart::read`): the mask ROM's shared UART handler reads one FIFO and never
        // clears the interrupt, so a falling level must reach the CPU.
        if let (Some(i), Some(before)) = (uart, before) { self.irq_dirty |= self.periph.uart[i].irq() != before; }
        if let Some(before) = dsi_irq { self.irq_dirty |= before != self.periph.dsi.host_irq(); }
        // A STATUS read can raise the SDMMC's busy-clear interrupt.
        if a >> 12 == 0x50083 && self.periph.sdmmc.take_read_irq() { self.irq_dirty = true; }
        match size { 1 => (w >> ((addr & 3) * 8)) & 0xff, 2 => (w >> ((addr & 2) * 8)) & 0xffff, _ => w }
    }

    fn periph_write(&mut self, addr: u32, v: u32, size: u32) {
        let a = self.clic_view(addr & !3);
        let merge = |old: u32| match size {
            4 => v,
            1 => { let sh = (addr & 3) * 8; (old & !(0xff << sh)) | ((v & 0xff) << sh) }
            _ => { let sh = (addr & 2) * 8; (old & !(0xffff << sh)) | ((v & 0xffff) << sh) }
        };
        if let Some((m, o)) = Self::mmu_reg(a) { let old = self.mmu_read(m, o); self.mmu_write(m, o, merge(old)); return; }
        // The CLIC's control words are four byte registers: a byte write touches its own only.
        if (CLIC_LOW..CLIC_HIGH).contains(&a) {
            let lanes = match size { 4 => 0xf, 1 => 1 << (addr & 3), _ => 3 << (addr & 2) };
            self.periph.clic.write_lanes(a - CLIC_LOW, merge(0), lanes);
            self.irq_dirty = true;
            return;
        }
        // Skip the read half of sub-word stores to FIFOs and read-to-clear DSI status.
        let v = if size == 4 { v } else if UART_FIFOS.contains(&a) || matches!(a, 0x500a_0070 | 0x500a_00c0) { merge(0) }
                else { merge(self.periph.read32(a)) };
        let ena_port = UART_FIFOS.iter().position(|&f| f + 0xc == a);
        let old_ena = ena_port.map_or(0, |i| self.periph.uart[i].int_ena);
        let resetting = self.periph.lp.sw_reset;
        self.periph.write32(a, v);
        if a == crate::periph::PMU_SLEEP_REQ && self.board_power.is_some() { self.periph.request_deep_sleep(v); }
        match a >> 12 {
            crate::dsi::HOST_BLOCK => {
                self.periph.dsi.deliver(&mut *self.board, self.cycles);
                self.schedule_dsi();
            }
            crate::dw_dma::BLOCK => self.schedule_dsi(),
            crate::csi::BLOCK => self.periph.csi.schedule(self.cycles),
            0x500e6 if matches!(a & 0xfff, 0x18 | 0xc0) => self.periph.csi.schedule(self.cycles),
            esp_periph::jpeg::BLOCK if self.periph.jpeg.pending() => self.run_jpeg(),
            // IDF v5.4.1/v5.5.4 soc/reg_base.h, DR_REG_PPA_BASE / DR_REG_DMA2D_BASE.
            0x50088 if self.periph.jpeg.pending() => {
                self.run_jpeg();
                self.run_dma2d();
            }
            0x50087 | 0x50088 => self.run_dma2d(),
            // AES can be triggered before or after the two AXI-GDMA links start.
            0x5008a => {
                if self.periph.aes.dma_pending { self.run_aes_dma(); }
                if self.periph.sha.engine.dma_pending { self.run_sha_dma(); }
            }
            0x50090 if self.periph.aes.dma_pending => self.run_aes_dma(),
            0x50091 if self.periph.sha.engine.dma_pending => self.run_sha_dma(),
            _ => {}
        }
        // the store that asks for a software reset is where ASSIST_DEBUG finds this core
        if !resetting && self.periph.lp.sw_reset { self.reset_request = Some((self.cur_core, self.periph.misc.cur_pc)); }
        if self.periph.spi_exec { self.run_spi(); }
        if self.periph.psram_exec { self.run_psram(); }
        if self.periph.sdmmc.pending() { self.run_sdmmc(); }
        // A GP-SPI transfer reaches the board now, after the GPIO edges before it (a panel's D/C
        // line is a GPIO the driver sets right before each transaction).
        if self.periph.spi2.dma_tx_pending.is_some() { self.spi2_dma_tx(); }
        let pads = a >> 12 == 0x500e0 && matches!(a & 0xfff, 0x04..=0x18 | 0x20..=0x34) && self.board.observes_gpio_pads();
        if pads || self.periph.spi2.has_pending_transfer() || !self.periph.gpio.g.changes.is_empty() {
            self.deliver_board_events(pads);
        }
        // Interrupt delivery has latency on silicon. The mask ROM's uart_buff_switch enables a UART's interrupt just before
        // it stores which UART its handler serves; an immediate interrupt runs the handler for the previous one.
        // Only newly enabled sources wait (`EnaLatency::on_write`); a mask takes effect at once.
        match ena_port {
            Some(i) => { if self.ena_latency.on_write(old_ena, self.periph.uart[i].int_ena) { self.irq_dirty = true; } else { self.uart_busy = true; } }
            None => self.irq_dirty = true,
        }
        // A write that enables the receive timeout while bytes wait starts its count (`Uart::needs_time`).
        if let Some(i) = UART_FIFOS.iter().position(|&f| f == a & !0xfff) { if self.periph.uart[i].needs_time() { self.uart_busy = true; } }
    }

    #[cold]
    fn run_jpeg(&mut self) {
        let mut memory = DmaView { l2mem: &mut self.l2mem, psram: &mut self.psram, mmu: &self.mmu_psram, ver: &mut self.code_ver };
        self.periph.dma2d.service_jpeg(&mut self.periph.jpeg, &mut memory);
        esp_periph::Dispatch::refresh_optional(&mut self.periph, esp_periph::jpeg::BLOCK);
    }

    #[cold]
    fn run_dma2d(&mut self) {
        let mut memory = DmaView { l2mem: &mut self.l2mem, psram: &mut self.psram, mmu: &self.mmu_psram, ver: &mut self.code_ver };
        let refused = self.periph.dma2d.service(&mut self.periph.ppa, &mut memory);
        if self.periph.dma2d.dbg || self.periph.ppa.dbg {
            for r in refused { eprintln!("[graphics] {} +{:#05x}: unsupported configuration", if r.ppa { "PPA" } else { "DMA2D" }, r.off); }
        }
    }

    fn schedule_dsi(&mut self) {
        let dma = &mut self.periph.dw_dma;
        if !dma.dsi_active() || self.periph.dsi.video().is_none() { dma.due = None; }
        else if dma.due.is_none() { dma.due = Some(self.cycles.saturating_add(crate::periph::CPU_HZ / 60)); }
    }

    #[cold]
    fn scan_dsi(&mut self) {
        let dma = &mut self.periph.dw_dma;
        dma.due = None;
        let Some((w, h, bpp)) = self.periph.dsi.video() else { return };
        let mut memory = DmaView { l2mem: &mut self.l2mem, psram: &mut self.psram, mmu: &self.mmu_psram, ver: &mut self.code_ver };
        if dma.scan(&mut memory, w as usize * h as usize * bpp) {
            if self.board.observes_ledc() {
                let (ledc, gpio) = (&self.periph.ledc, &self.periph.gpio.g);
                self.board.ledc_output_at(self.cycles, &|pin| ledc.output(gpio, pin));
            }
            self.board.dsi_frame(w, h, bpp, &dma.bytes);
            self.periph.dsi.vsync();
        }
        self.irq_dirty = true;
    }

    #[cold]
    fn capture_csi(&mut self) {
        let csi = &mut self.periph.csi;
        csi.schedule(self.cycles);
        let Some(frame) = self.board.csi_frame() else { return };
        let payload = self.periph.isp.process(&frame);
        if let Some(fifo) = csi.fifo(&frame, payload) {
            let bytes = fifo.bytes.len();
            let mut memory = DmaView { l2mem: &mut self.l2mem, psram: &mut self.psram, mmu: &self.mmu_psram, ver: &mut self.code_ver };
            let received = self.periph.dw_dma.capture(&mut memory, fifo);
            csi.complete(received, &frame, bytes);
        }
        esp_periph::Dispatch::refresh_optional(&mut self.periph, crate::isp::BLOCK);
        self.irq_dirty = true;
    }

    /// The board's I2C devices on I2C1 (bus 0 of `BoardModel::i2c_devices`).
    pub fn attach_board_devices(&mut self) {
        self.board_power = self.board.soc_powered();
        self.board_deadlines = self.board.name() == "m5stack-corep4x";
        if self.board_deadlines {
            // Factory USB_PHY_SEL: IDF v6.1 esp32p4/esp_efuse_table_v3.0.csv,
            // BLK0 bit 57, exposed by hw_ver3/soc/efuse_reg.h at 0x30 bit 25.
            let repeat_data0 = self.periph.efuse.read(0x30);
            self.periph.efuse.write(0x30, repeat_data0 | (1 << 25));
        }
        // Original Tab5 models the 4.00a HS identity measured on P4 in TinyUSB
        // 0.21.0~2 dwc2_info.py and required by ESP-IDF 858a988d usb_dwc_hal.c.
        if matches!(self.board.name(), "m5stack-tab5" | "m5stack-tab5-st7123" | "m5stack-tab5-auto") && self.wafer.0 < 3 {
            self.periph.usb_otg.cfg.gsnpsid = 0x4f54_400a;
        }
        for (bus, address, device) in self.board.i2c_devices() {
            match bus {
                0 => self.periph.i2c1.attach(address, device),
                1 => self.periph.i2c0.attach(address, device),
                _ => {}
            }
        }
        for (pin, level) in self.board.input_levels() { self.irq_dirty |= self.periph.gpio.g.set_input(pin, level); }
    }

    /// I2S TX through AHB-GDMA, paced by the frame rate (IDF v5.5.4 soc/gdma_channel.h:
    /// I2S0 trigger 3, I2S1 trigger 4). The frames
    /// due since the last call are taken from the OUT chain, a descriptor at a time, each one
    /// written back to the CPU when AUTO_WRBACK is set, with OUT_DONE, OUT_EOF on a SUC_EOF one and
    /// OUT_TOTAL_EOF when that one ends the chain, as the S3's pump does (esp32s3/src/bus/dma.rs).
    /// Descriptors are read through the shared `DescriptorWalk`, with its step budget. The
    /// first slot of each frame goes to the audio sink. IDF's I2S driver keeps a ring of
    /// descriptors, so the stream runs as long as it refills them.
    fn i2s_tx(&mut self, port: u32, cycles: u64) {
        let i = if port == 0 { &mut self.periph.i2s0 } else { &mut self.periph.i2s1 };
        let (frames, bpf, sample_bytes) = (i.frames_due(cycles), i.bytes_per_frame as usize, i.sample_bytes());
        if frames == 0 || bpf == 0 { return; }
        let Some(ch) = self.periph.ahb_dma.gdma.out_channel_for(3 + port) else { return };
        let mut need = frames as usize * bpf;
        // the bytes of every descriptor taken, so a frame split between two stays whole
        let mut stream: Vec<u8> = Vec::with_capacity(need);
        let mut mem = DmaView { l2mem: &mut self.l2mem, psram: &mut self.psram, mmu: &self.mmu_psram, ver: &mut self.code_ver };
        let mut walk = esp_periph::gdma::DescriptorWalk::new(esp_periph::gdma::GDMA_DESCRIPTOR_STEP_BUDGET);
        loop {
            if need == 0 { break; }
            let c = self.periph.ahb_dma.gdma.out[ch];
            if !c.running || c.desc == 0 { break; }
            let read = walk.read_with(c.desc, |a| { let mut b = [0u8; 4]; esp_periph::sdmmc::SdmmcMemory::read(&mut mem, a, &mut b).map(|_| u32::from_le_bytes(b)) });
            let (dw0, d) = match read {
                Ok(read) => read,
                Err(esp_periph::gdma::DmaDescriptorFault::StepBudgetExceeded { .. }) => break,   // the rest at the next call
                Err(_) => { let c = &mut self.periph.ahb_dma.gdma.out[ch]; c.running = false; c.int_raw |= 1 << 2; break; }   // OUT_DSCR_ERR
            };
            let (buf, next) = (d.buf, d.next);
            let remaining = d.length.saturating_sub(c.buf_pos) as usize;
            if remaining == 0 {
                if c.conf0 & (1 << 2) != 0 { let _ = esp_periph::sdmmc::SdmmcMemory::write(&mut mem, c.desc, &(dw0 & !(1 << 31)).to_le_bytes()); }   // AUTO_WRBACK: owner -> CPU
                let c = &mut self.periph.ahb_dma.gdma.out[ch];
                c.int_raw |= 1 << 0;                                                    // OUT_DONE
                if dw0 & (1 << 30) != 0 { c.int_raw |= 1 << 1; c.eof_desc = c.desc; }   // OUT_EOF
                if next == 0 { c.running = false; c.desc = 0; if d.eof { c.int_raw |= 1 << 3; } break; }   // OUT_TOTAL_EOF
                c.desc = next; c.buf_pos = 0;
                continue;
            }
            let take = remaining.min(need);
            let start = stream.len();
            stream.resize(start + take, 0);
            if esp_periph::sdmmc::SdmmcMemory::read(&mut mem, buf.wrapping_add(c.buf_pos), &mut stream[start..]).is_err() {
                stream.truncate(start);
                let c = &mut self.periph.ahb_dma.gdma.out[ch]; c.running = false; c.int_raw |= 1 << 2; break;
            }
            self.periph.ahb_dma.gdma.out[ch].buf_pos += take as u32;
            need -= take;
        }
        self.irq_dirty = true;
        // a frame cut short by the chain's end, an error or the step budget is dropped
        // ESP-IDF v5.4.2/v5.5.4 gpio_sig_map.h: I2S0 BCK/MCLK/WS/SD = 25..28, I2S1 = 31..34.
        let signal = 25 + port * 6;
        let connected = self.board.i2s_codecs().is_none_or(|codec| {
            let gpio = &self.periph.gpio;
            codec.speaker_gain > 0.0 && gpio.out_signal(codec.bck) == signal && gpio.out_signal(codec.ws) == signal + 2 &&
                gpio.out_signal(codec.dout) == signal + 3 && codec.mck.is_none_or(|pin| gpio.out_signal(pin) == signal + 1)
        });
        let decode = |sample: &[u8]| {
            if !connected { 0 }
            else if sample_bytes == 1 { (sample[0] as i8 as i16) << 8 }
            else { i16::from_le_bytes([sample[sample_bytes - 2], sample[sample_bytes - 1]]) }
        };
        let slots = i.stereo_slots();
        if let Some(stereo) = &mut i.stereo_pcm {
            // The service retains at most 16 MiB of PCM for one lease.
            const MAX_STEREO_FRAMES: usize = 16 * 1024 * 1024 / 4;
            let remaining = MAX_STEREO_FRAMES.saturating_sub(stereo.len() / 2);
            stereo.extend(stream.chunks_exact(bpf).take(remaining).flat_map(|frame| slots.map(|slot| {
                slot.and_then(|index| frame.chunks_exact(sample_bytes).nth(index)).map_or(0, decode)
            })));
        }
        let samples: Vec<i16> = stream.chunks_exact(bpf).map(decode).collect();
        if !samples.is_empty() { i.frames_out += samples.len() as u64; i.pcm.extend_from_slice(&samples); }
    }

    fn i2s0_rx(&mut self, cycles: u64) {
        let Some(ch) = self.periph.ahb_dma.gdma.in_channel_for(3) else { return };
        // IDF v5.5.4 gpio_sig_map.h I2S0 RX data = 28, RX master BCK/WS = 29/30.
        let gpio = &self.periph.gpio;
        let clock = if self.periph.i2s0.rx_slave() { [25, 27] } else { [29, 30] };
        let codec = self.board.i2s_codecs();
        let routed = codec.as_ref().is_none_or(|codec| {
            gpio.g.func_in_sel[28] & 0xbf == 0x80 | u32::from(codec.din) &&
                gpio.out_signal(codec.bck) == clock[0] && gpio.out_signal(codec.ws) == clock[1] &&
                codec.mck.is_none_or(|pin| gpio.out_signal(pin) == 26)
        });
        let i2s = &mut self.periph.i2s0;
        let bytes = if let Some(lanes) = self.board.i2s_tdm_mic_lanes() {
            i2s.receive_tdm(cycles, if routed { lanes } else { [false; 4] })
        } else {
            let lanes = if routed { codec.map_or([true; 2], |codec| codec.mic_lanes) } else { [false; 2] };
            let signals = esp_periph::i2s::RxSignals { data: 28, clock: clock.map(|id| id as usize), input_select_bit: 7, output_mask: 0x1ff };
            i2s.receive_with_lanes((cycles, self.cycles), false, &gpio.g, signals, None, lanes)
        };
        if !bytes.is_empty() {
            let eof = i2s.read(0x64) & 0xfff;
            let mut mem = DmaView { l2mem: &mut self.l2mem, psram: &mut self.psram, mmu: &self.mmu_psram, ver: &mut self.code_ver };
            self.periph.ahb_dma.gdma.inp[ch].receive(&mut mem, &bytes, Some(eof), false, |_| false, &mut self.irq_dirty);
            i2s.bytes_in += bytes.len() as u64;
        }
        i2s.recycle_rx_buffer(bytes);
    }

    /// GPSPI2's transmit DMA through the AXI-GDMA (trigger 1): one finite gather per transaction,
    /// the channel stopping after it with OUT_TOTAL_EOF, or OUT_DSCR_ERR on a descriptor fault
    /// (the transfer then completes with what was gathered, as on the C6).
    fn spi2_dma_tx(&mut self) {
        let Some(bits) = self.periph.spi2.dma_tx_pending else { return };
        let Some(ch) = self.periph.axi_dma.gdma.out_channel_for(1) else { return };   // not started yet: the round's end retries
        let mut data = Vec::with_capacity((bits as usize).div_ceil(8));
        let mut memory = AxiOut { mem: DmaView { l2mem: &mut self.l2mem, psram: &mut self.psram, mmu: &self.mmu_psram, ver: &mut self.code_ver }, channel: &mut self.periph.axi_dma.gdma.out[ch] };
        let result = esp_periph::gdma::gather_out(&mut memory, (bits as usize).div_ceil(8), &mut data);
        let c = &mut self.periph.axi_dma.gdma.out[ch];
        c.running = false; c.buf_pos = 0;
        match result { Ok(next) => { c.desc = next; c.int_raw |= 1 << 3; } Err(_) => c.int_raw |= 1 << 2 }
        self.periph.spi2.complete_dma_tx(&data);
        self.irq_dirty = true;
    }

    /// AES0 uses AXI-GDMA trigger 4 (ESP-IDF v5.5.5 ESP32-P4 soc/gdma_channel.h).
    /// Gather through the OUT link and publish the result through the IN link.
    fn run_aes_dma(&mut self) {
        const AES0: u32 = 4;
        let dma = &mut self.periph.axi_dma.gdma;
        let (Some(tx), Some(rx)) = (dma.out_channel_for(AES0), dma.in_channel_for(AES0)) else { return; };
        let aes = &mut self.periph.aes;
        aes.dma_pending = false;
        let length = (aes.num_blocks as usize).saturating_mul(16);
        let view = DmaView { l2mem: &mut self.l2mem, psram: &mut self.psram, mmu: &self.mmu_psram, ver: &mut self.code_ver };
        let mut memory = AxiOut { mem: view, channel: &mut dma.out[tx] };
        let mut input = Vec::new();
        let next = esp_periph::gdma::gather_out(&mut memory, length, &mut input);
        let tx = &mut memory.channel;
        tx.running = false;
        tx.buf_pos = 0;
        let Some(next) = next.ok().filter(|_| !input.is_empty() && input.len() == length) else {
            tx.int_raw |= 1 << 2; // OUT_DSCR_ERR
            aes.state = 0;
            return;
        };
        tx.desc = next;
        tx.int_raw |= 1 << 3; // OUT_TOTAL_EOF
        let output = aes.transform_blocks(&input);
        if dma.inp[rx].receive(&mut memory.mem, &output, Some(output.len() as u32), false, Self::is_periph, &mut self.irq_dirty) {
            aes.state = 2;
            aes.int_raw |= 1;
        } else {
            aes.state = 0;
        }
    }

    /// SHA0 consumes AXI-GDMA OUT trigger 5 (ESP-IDF v5.5.5 ESP32-P4 soc/gdma_channel.h).
    fn run_sha_dma(&mut self) {
        const SHA0: u32 = 5;
        let dma = &mut self.periph.axi_dma.gdma;
        let Some(tx) = dma.out_channel_for(SHA0) else { return; };
        let sha = &mut self.periph.sha;
        let length = sha.engine.block_num as usize * sha.engine.block_bytes();
        let view = DmaView { l2mem: &mut self.l2mem, psram: &mut self.psram, mmu: &self.mmu_psram, ver: &mut self.code_ver };
        let mut memory = AxiOut { mem: view, channel: &mut dma.out[tx] };
        let mut input = Vec::with_capacity(length);
        let next = esp_periph::gdma::gather_out(&mut memory, length, &mut input);
        let tx = &mut memory.channel;
        tx.running = false;
        tx.buf_pos = 0;
        let completed = match next {
            Ok(next) if input.len() == length => {
                tx.desc = next;
                tx.int_raw |= 1 << 3; // OUT_TOTAL_EOF
                Some(input.as_slice())
            }
            _ => { tx.int_raw |= 1 << 2; None } // OUT_DSCR_ERR
        };
        sha.finish_dma(completed);
    }

    /// GPIO edges, then a finished GP-SPI transaction, to the board.
    fn deliver_board_events(&mut self, pads: bool) {
        let changes = std::mem::take(&mut self.periph.gpio.g.changes);
        if !changes.is_empty() {
            if let Some(ev) = &mut self.gpio_events { for &(pin, level) in &changes { ev.push((self.cycles, pin, level)); } }
        }
        if pads || !changes.is_empty() {
            self.board.gpio_output_at(self.cycles, &changes, self.periph.gpio.g.enable, self.periph.gpio.g.out);
            if pads {
                self.irq_dirty |= esp_soc::gpio::drain_board_inputs(&mut *self.board, &mut self.periph.gpio.g, &mut self.gpio_events, self.cycles);
            }
        }
        if let Some(transfer) = self.periph.spi2.take_transfer() {
            let rx = if self.board.uses_spi_pins() {
                let gpio = &self.periph.gpio;
                // IDF v5.5.4 gpio_sig_map.h: SPI2_CK/D/Q = 53/55/54.
                let pins = esp_soc::board::SpiPins {
                    sclk: u64::from(gpio.out_signal(43) == 53) << 43,
                    mosi: u64::from(gpio.out_signal(44) == 55) << 44,
                    miso: (gpio.g.func_in_sel[54] & 0xbf == 0x80 | 39).then_some(39),
                    cs: u64::from(gpio.drive(42) == Some(false)) << 42,
                };
                self.board.spi_transfer_pins(2, pins, &transfer.tx, transfer.rx_len)
            } else { self.board.spi_transfer(2, &transfer.tx, transfer.rx_len) };
            self.periph.spi2.finish_transfer(transfer, &rx);
            self.irq_dirty = true;
        }
    }

    /// Carry out the SDMMC command or IDMAC resume the last write started, on the slots'
    /// current pin routing.
    fn run_sdmmc(&mut self) {
        self.periph.sdmmc.route = self.periph.sd_routes();
        let mut dma = DmaView { l2mem: &mut self.l2mem, psram: &mut self.psram, mmu: &self.mmu_psram, ver: &mut self.code_ver };
        self.periph.sdmmc.run(&mut dma);
        if self.periph.has_sdio { self.sync_sdio(); }
    }

    /// An SDIO function's DAT1 after a command or at the co-simulation's slice end.
    #[cold]
    #[inline(never)]
    pub fn sync_sdio(&mut self) {
        if self.periph.sync_sdio() { self.irq_dirty = true; }
    }

    /// Put an SDIO function on the bus at `pins` (the co-processor at `periph::SdPins::HOSTED`).
    pub fn attach_sdio(&mut self, pins: crate::periph::SdPins, dev: Box<dyn esp_periph::sdmmc::SdDevice>) {
        self.periph.attach_sd(pins, dev);
        self.sync_sdio();
    }

    /// Let the USB host on the cable carry out what is due, its transactions moving data through
    /// the core's DMA.
    fn run_usb(&mut self) {
        let mut dma = DmaView { l2mem: &mut self.l2mem, psram: &mut self.psram, mmu: &self.mmu_psram, ver: &mut self.code_ver };
        self.periph.usb_otg.run(&mut dma);
        esp_periph::Dispatch::refresh_optional(&mut self.periph, crate::periph::USB_OTG_BLOCK);
        self.irq_dirty = true;
    }

    /// Execute a pending SPI1 command against the flash image.
    fn run_spi(&mut self) {
        self.periph.spi_exec = false;
        self.periph.spi1.execute(&mut self.flash, &mut []);
        for &(_, off, n) in &self.periph.spi1.dirty {
            if let Some(watch) = &self.flash_egress { watch.written(off, n); }
            bump_flash(&mut self.code_ver, &self.mmu_flash, off, n);
        }
        self.periph.spi1.dirty.clear();
    }

    /// Execute a pending PSRAM controller command against the PSRAM array.
    fn run_psram(&mut self) {
        self.periph.psram_exec = false;
        self.periph.psram1.execute(&mut [], &mut self.psram);
        for &(_, off, n) in &self.periph.psram1.dirty { bump(&mut self.code_ver, PSRAM_CODE, off, n); }
        self.periph.psram1.dirty.clear();
    }

    /// The device deadline `timer` (CPU cycles, `u32::MAX` for none) or a timed SD bus's next event.
    #[cold]
    #[inline(never)]
    pub(crate) fn timed_sd_deadline(&self, timer: u32) -> Option<u64> {
        let mut c = timer as u64;
        if let Some(t) = self.periph.sdmmc.next_event_ns() {
            let ns = t.saturating_sub(self.periph.now_ns());
            c = c.min((ns as u128 * crate::periph::CPU_HZ as u128).div_ceil(1_000_000_000) as u64);
        }
        if c >= u32::MAX as u64 { None } else { Some(c.max(1)) }
    }

    /// Write straight into flash (image loaders, not the guest).
    pub fn write_flash(&mut self, offset: usize, data: &[u8]) -> Result<(), String> {
        self.invalidate_code();
        let target = self.flash.get_mut(offset..).and_then(|tail| tail.get_mut(..data.len())).ok_or("flash image too large")?;
        target.copy_from_slice(data);
        if let Some(watch) = &self.flash_egress { watch.written(offset, data.len()); }
        Ok(())
    }

    pub fn load_bytes(&mut self, addr: u32, data: &[u8]) -> Result<(), String> {
        self.invalidate_code();
        // The mask ROM ELF links its .eh_frame at the flash window; nothing ever reads it.
        if (FLASH_LOW..FLASH_HIGH).contains(&addr) { return Ok(()); }
        for (i, b) in data.iter().enumerate() {
            let a = addr.wrapping_add(i as u32);
            match self.resolve(a) {
                Some((buf, off, code)) if off < buf.len() => {
                    buf[off] = *b;
                    // A loader can address a read-only region through an uncached alias.
                    if code.is_none() && (FLASH_LOW..FLASH_HIGH).contains(&a.wrapping_sub(UNCACHED_OFFSET)) {
                        if let Some(watch) = &self.flash_egress { watch.written(off, 1); }
                    }
                }
                _ => return Err(format!("load: address {:#010x} not mapped", a)),
            }
        }
        Ok(())
    }


    /// Release host bytes queued by `uart_input` at the line rate. The P4's UART clock select lives in HP_SYS_CLKRST,
    /// which this model does not decode; the rate comes from CLKDIV with the 40 MHz XTAL source the ROM and the esptool
    /// stub run the UART on (`baud`'s source select 3), so it follows esptool's baud change.
    #[cold]
    #[inline(never)]
    fn pace_uart_input(&mut self, cycles: u32) {
        let bauds = self.periph.uart.each_ref().map(|u| u.baud(3 << 20, 0));
        self.irq_dirty |= esp_periph::uart::pace_input(self.periph.uart.iter_mut().zip(bauds), cycles as u64, crate::periph::CPU_HZ);
        self.uart_busy = self.ena_latency.pending() || self.periph.uart.iter().any(|u| u.needs_time());
    }
    /// Cycles an idle core may skip before queued UART input, a receive timeout or a pending INT_ENA level is due.
    #[cold]
    #[inline(never)]
    pub(crate) fn uart_deadline(&self) -> Option<u64> {
        if !self.uart_busy { return None; }
        let input = if self.periph.uart.iter().any(|u| u.needs_time()) {
            esp_periph::uart::input_deadline(self.periph.uart.iter().map(|u| (u, u.baud(3 << 20, 0))), crate::periph::CPU_HZ)
        } else { None };
        input.into_iter().chain(self.ena_latency.deadline()).min()
    }

    /// GPIO input edges reach the pulse counter; its interrupt is cached like any optional device's.
    #[cold]
    #[inline(never)]
    fn pcnt_edges(&mut self) {
        let before = self.periph.pcnt.irq();
        self.periph.pcnt.matrix_edges(&mut self.periph.gpio.g);
        if before != self.periph.pcnt.irq() { esp_periph::Dispatch::refresh_optional(&mut self.periph, 0x500c9); self.irq_dirty = true; }
    }

    fn devices(&mut self, cycles: u32) {
        if self.periph.spi_exec { self.run_spi(); }
        // board time first, its input edges after the peripherals (as the S3 bus does)
        let edges = self.board.uses_gpio_edges();
        if edges { self.board.advance_to(self.cycles); }
        if let Some(previous) = self.board_power {
            let powered = self.board.soc_powered().unwrap_or(true);
            self.board_power = Some(powered);
            if !powered { return; }
            if !previous {
                self.cold_reboot = true;
                self.periph.lp.reset_cause = esp_periph::RST_POWERON;
                self.periph.lp.sw_reset = true;
                self.irq_dirty = true;
                return;
            }
        }
        self.periph.tick(cycles as u64);
        if self.periph.lp.sleeping {
            self.periph.lp.wake_from_timer();
            return;
        }
        if self.uart_busy { self.pace_uart_input(cycles); }
        if !self.periph.gpio.g.input_changes.is_empty() { self.pcnt_edges(); }
        if edges { self.irq_dirty |= esp_soc::gpio::drain_board_inputs(&mut *self.board, &mut self.periph.gpio.g, &mut self.gpio_events, self.cycles); }
        if self.periph.spi2.dma_tx_pending.is_some() { self.spi2_dma_tx(); }
        if self.periph.spi2.has_pending_transfer() || !self.periph.gpio.g.changes.is_empty() { self.deliver_board_events(false); }
        if self.periph.dw_dma.due.is_some_and(|due| due <= self.cycles) { self.scan_dsi(); }
        if self.periph.csi.due.is_some_and(|due| due <= self.cycles) { self.capture_csi(); }
        self.irq_dirty |= self.periph.dsi.advance(&mut *self.board, self.cycles);
        if self.periph.i2s0.poll_active() {
            self.i2s_tx(0, cycles as u64);
            if self.periph.i2s0.rx_running() { self.i2s0_rx(cycles as u64); }
        }
        if self.periph.i2s1.poll_active() { self.i2s_tx(1, cycles as u64); }
        if self.periph.usb_otg.pending() { self.run_usb(); }
        if self.periph.sdmmc.timed { self.sd_time(); }
    }

    /// A timed SD bus raises what has come due.
    #[cold]
    #[inline(never)]
    fn sd_time(&mut self) {
        let now = self.periph.now_ns();
        if self.periph.sdmmc.next_event_ns().is_some_and(|t| t <= now) && self.periph.sdmmc.advance(now) { self.irq_dirty = true; }
    }
}

macro_rules! rd {
    ($self:ident, $addr:expr, $n:expr, $conv:expr) => {{
        let addr = $addr;
        match $self.resolve(addr) {
            Some((b, o, _)) if b.len().saturating_sub(o) >= $n => Ok($conv(&b[o..o + $n])),
            _ => { $self.last_fault = Some((addr, false)); Err(Fault::Unmapped) }
        }
    }};
}

impl SocBus {
    /// A store by the running hart breaks the other hart's reservation of the same word.
    #[inline(always)]
    fn break_reservation(&mut self, addr: u32) {
        let other = &mut self.reservation[self.cur_core ^ 1];
        if *other == Some(addr & !3) { *other = None; }
    }
}

impl Bus for SocBus {
    fn note_code_page(&mut self, _vidx: u32) {} // Every write that can change code moves its version.
    #[inline(always)]
    fn page_versions(&self) -> &[u32] { &self.code_ver }
    /// `CODE_PAGES`; `u32::MAX` (no version) outside the memories `fetch` reads and for a PSRAM
    /// address its MMU does not map. A flash-window pc has its MMU page's version, a PSRAM one
    /// its physical page's under the current mapping.
    fn code_page(&mut self, pc: u32) -> u32 {
        let a = if (0x8000_0000..0x9000_0000).contains(&pc) { pc - UNCACHED_OFFSET } else { pc };
        let page = |low: u32| ((a - low) >> CODE_PAGE_SHIFT) as usize;
        let i = match a {
            L2MEM_LOW..=0x4FFB_FFFF => L2_CODE + page(L2MEM_LOW),
            FLASH_LOW..=0x43FF_FFFF => FLASH_CODE + ((a - FLASH_LOW) >> MMU_PAGE_SHIFT) as usize,
            PSRAM_LOW..=0x4BFF_FFFF => match self.psram_phys(a) { Some(off) => PSRAM_CODE + (off >> CODE_PAGE_SHIFT), None => return u32::MAX },
            ROM_LOW..=0x4FC1_FFFF | LP_ROM_LOW..=0x5010_3FFF => ROM_CODE,
            TCM_LOW..=0x3010_1FFF => TCM_CODE + page(TCM_LOW),
            LP_RAM_LOW..=0x5010_FFFF => LP_CODE + page(LP_RAM_LOW),
            _ => return u32::MAX,
        };
        if i < self.code_ver.len() { i as u32 } else { u32::MAX }
    }
    /// `fetch` without its fault record.
    #[inline(always)]
    fn fetch_ahead(&mut self, pc: u32) -> Option<[u8; 4]> { self.fetch_bytes(pc) }
    fn reserve(&mut self, addr: u32) { self.reservation[self.cur_core] = Some(addr & !3); }
    fn reservation_held(&mut self, addr: u32) -> bool { self.reservation[self.cur_core].take() == Some(addr & !3) }
    fn read8(&mut self, addr: u32) -> Result<u8, Fault> {
        if Self::is_periph(addr) { return Ok(self.periph_read(addr, 1) as u8); }
        rd!(self, addr, 1, |b: &[u8]| b[0])
    }
    fn read16(&mut self, addr: u32) -> Result<u16, Fault> {
        if Self::is_periph(addr) { return Ok(self.periph_read(addr, 2) as u16); }
        rd!(self, addr, 2, |b: &[u8]| u16::from_le_bytes(b.try_into().unwrap()))
    }
    fn read32(&mut self, addr: u32) -> Result<u32, Fault> {
        if Self::is_periph(addr) { return Ok(self.periph_read(addr, 4)); }
        rd!(self, addr, 4, |b: &[u8]| u32::from_le_bytes(b.try_into().unwrap()))
    }
    fn write8(&mut self, addr: u32, v: u8) -> Result<(), Fault> {
        if Self::is_periph(addr) { self.periph_write(addr, v as u32, 1); return Ok(()); }
        self.store(addr, [v])
    }
    fn write16(&mut self, addr: u32, v: u16) -> Result<(), Fault> {
        if Self::is_periph(addr) { self.periph_write(addr, v as u32, 2); return Ok(()); }
        self.store(addr, v.to_le_bytes())
    }
    fn write32(&mut self, addr: u32, v: u32) -> Result<(), Fault> {
        if Self::is_periph(addr) { self.periph_write(addr, v, 4); return Ok(()); }
        self.store(addr, v.to_le_bytes())
    }
    fn fetch(&mut self, pc: u32) -> Result<[u8; 4], Fault> {
        match self.fetch_bytes(pc) { Some(r) => Ok(r), None => { self.last_fault = Some((pc, false)); Err(Fault::Unmapped) } }
    }
    fn tick(&mut self, cycles: u32) -> u32 {
        self.cycles += cycles as u64;
        if self.uart_busy && self.ena_latency.tick(cycles as u64) { self.irq_dirty = true; }
        self.devices(cycles);
        1
    }
    #[inline(always)]
    fn note_pc(&mut self, pc: u32) { self.periph.misc.cur_pc = pc; }
    #[inline(always)]
    fn block_break(&self) -> bool { self.irq_dirty }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dsi_generic_read_bta_fifo_and_lp_rx_timeout() {
        // ESP-IDF v5.5.5 soc/esp32p4/register/hw_ver1/soc/mipi_dsi_host_reg.h.
        const HOST: u32 = 0x500a_0000;
        const CMD: u32 = HOST + 0x6c;
        const PAYLOAD: u32 = HOST + 0x70;
        const STATUS: u32 = HOST + 0x74;
        const INT_ST1: u32 = HOST + 0xc0;
        const INT_MSK1: u32 = HOST + 0xc8;
        const CMD_FULL: u32 = 1 << 1;
        const RX_EMPTY: u32 = 1 << 4;
        const RD_BUSY: u32 = 1 << 6;
        const LP_TIMEOUT: u32 = 1 << 1;
        const CMD_WRITE_ERR: u32 = 1 << 8;
        const RX_UNDERFLOW: u32 = 1 << 11;

        let mut bus = SocBus::new(0x1000, [0; 6], (0, 0));
        bus.board = Box::new(crate::tab5::Tab5::new(crate::tab5::Panel::St7123));
        bus.write32(HOST + 0x04, 1).unwrap();
        bus.write32(HOST + 0x08, 13 << 8).unwrap(); // 10 MHz timeout clock on Tab5
        bus.write32(HOST + 0x78, 8).unwrap(); // 8 timeout clocks, or 288 CPU cycles
        bus.write32(CMD, 0x0237).unwrap(); // VC0, maximum return length 2
        bus.write32(CMD, 0xf414).unwrap(); // generic read with one argument

        // BTA disabled: issuing a read does not populate the controller's RX FIFO.
        bus.tick(300);
        assert_eq!(bus.read32(STATUS).unwrap() & (RD_BUSY | RX_EMPTY), RX_EMPTY);
        assert_eq!(bus.read32(INT_ST1).unwrap(), 0);

        bus.write32(HOST + 0x2c, 4).unwrap(); // BTA
        bus.write32(CMD, 0xf414).unwrap();
        assert_eq!(bus.read32(STATUS).unwrap() & (RD_BUSY | RX_EMPTY), RD_BUSY | RX_EMPTY);
        bus.write32(CMD, 0x0a06).unwrap(); // queue DCS power mode during turnaround
        assert_ne!(bus.read32(STATUS).unwrap() & CMD_FULL, 0);
        bus.write32(CMD, 0xf414).unwrap(); // full command FIFO
        assert_eq!(bus.read32(INT_ST1).unwrap(), CMD_WRITE_ERR);
        bus.tick(36);
        assert_eq!(bus.read32(STATUS).unwrap() & (CMD_FULL | RD_BUSY | RX_EMPTY), RD_BUSY);
        bus.tick(36);
        assert_eq!(bus.read32(STATUS).unwrap() & (RD_BUSY | RX_EMPTY), 0);
        assert_eq!(bus.read32(PAYLOAD).unwrap(), 0x2371);
        assert_eq!(bus.read32(STATUS).unwrap() & RX_EMPTY, 0);
        assert_eq!(bus.read32(PAYLOAD).unwrap(), 0x08);
        assert_ne!(bus.read32(STATUS).unwrap() & RX_EMPTY, 0);
        assert_eq!(bus.read32(PAYLOAD).unwrap(), 0);
        assert_eq!(bus.read32(INT_ST1).unwrap(), RX_UNDERFLOW);
        assert_eq!(bus.read32(INT_ST1).unwrap(), 0);

        // An unmatched GEN_VCID_RX drops the reply. The LP timer expires
        // with an empty FIFO and a host interrupt independent of the bridge.
        bus.write32(HOST + 0x30, 1).unwrap();
        bus.write32(CMD, 0xf414).unwrap();
        bus.tick(287);
        assert_eq!(bus.read32(STATUS).unwrap() & (RD_BUSY | RX_EMPTY), RD_BUSY | RX_EMPTY);
        assert_eq!(bus.read32(INT_ST1).unwrap(), 0);
        bus.tick(1);
        assert_eq!(bus.read32(STATUS).unwrap() & (RD_BUSY | RX_EMPTY), RX_EMPTY);
        assert_ne!(bus.periph.source_status()[2] & (1 << (crate::periph::src::DSI_HOST - 64)), 0);
        // INT_ST1 is read-only; byte and half-word stores cannot acknowledge the interrupt.
        bus.write8(INT_ST1, 0).unwrap();
        bus.write16(INT_ST1 + 2, 0).unwrap();
        assert_ne!(bus.periph.source_status()[2] & (1 << (crate::periph::src::DSI_HOST - 64)), 0);
        bus.write32(INT_MSK1, LP_TIMEOUT).unwrap();
        assert_eq!(bus.periph.source_status()[2] & (1 << (crate::periph::src::DSI_HOST - 64)), 0);
        assert_eq!(bus.read32(INT_ST1).unwrap(), LP_TIMEOUT);
        assert_eq!(bus.read32(INT_ST1).unwrap(), 0);

        bus.write32(HOST + 0x30, 0).unwrap();
        bus.write32(CMD, 0xf414).unwrap();
        bus.tick(36);
        assert_eq!(bus.read32(PAYLOAD).unwrap(), 0x2371);
        assert_eq!(bus.read32(INT_ST1).unwrap(), 0);

        // Explicit zero disables the LP timer. Reset discards that pending read.
        bus.write32(HOST + 0x78, 0).unwrap();
        bus.write32(CMD, 0xf454).unwrap(); // VC1, no panel
        bus.tick(300);
        assert_eq!(bus.read32(STATUS).unwrap() & (RD_BUSY | RX_EMPTY), RD_BUSY | RX_EMPTY);
        assert_eq!(bus.read32(INT_ST1).unwrap(), 0);
        bus.write32(HOST + 0x04, 0).unwrap();
        assert_eq!(bus.read32(STATUS).unwrap() & (RD_BUSY | RX_EMPTY), RX_EMPTY);
    }

    #[test]
    fn rev3_dma2d_rx2_status_is_independent_of_routing_and_resets() {
        // IDF v6.1 hw_ver3 dma2d_reg.h and interrupt_core{0,1}_reg.h.
        const TX0: u32 = 0x5008_8000;
        const RX2: u32 = TX0 + 0x700;
        const MATRIX: u32 = 0x500d_6000;
        const RX2_STATUS: u32 = 1 << 5;
        let mut bus = SocBus::new(0x1000, [0; 6], (3, 0));
        let assert_rx2 = |bus: &mut SocBus| {
            // Feed valid TX data to a CPU-owned RX descriptor with CHECK_OWNER set.
            let tx_desc = 0x4ff0_1000;
            let rx_desc = 0x4ff0_1040;
            for (i, word) in [0xc001_0004, 0, 0, 0x4ff0_2000, 0].into_iter().enumerate() {
                bus.write32(tx_desc + i as u32 * 4, word).unwrap();
            }
            for (i, word) in [4, 0, 0, 0x4ff0_3000, 0].into_iter().enumerate() {
                bus.write32(rx_desc + i as u32 * 4, word).unwrap();
            }
            for (addr, value) in [(RX2, 0x11), (RX2 + 8, 1 << 3), (RX2 + 0x20, rx_desc), (RX2 + 0x1c, 1 << 22),
                                  (TX0 + 0x38, 4), (TX0 + 0x20, tx_desc), (TX0 + 0x1c, 1 << 21)] {
                bus.periph.write32(addr, value);
            }
            bus.run_dma2d();
        };
        let check_status = |bus: &mut SocBus, expected| {
            for core in [0, 0x800] {
                assert_eq!(bus.periph.read32(MATRIX + core + 0x220), expected);
            }
        };
        check_status(&mut bus, 0);
        assert_rx2(&mut bus);
        check_status(&mut bus, RX2_STATUS);
        for core in [0, 0x800] {
            bus.periph.write32(MATRIX + core + 0x214, 19);
            bus.periph.refresh_lines();
            check_status(&mut bus, RX2_STATUS);
            bus.periph.write32(MATRIX + core + 0x214, 0);
            bus.periph.refresh_lines();
            check_status(&mut bus, RX2_STATUS);
        }
        bus.periph.write32(RX2 + 0x10, 1 << 3);
        check_status(&mut bus, 0);
        assert_rx2(&mut bus);
        check_status(&mut bus, RX2_STATUS);
        esp_soc::SocBus::reboot(&mut bus, [0; 6]);
        check_status(&mut bus, 0);
    }

    #[test]
    fn p4_aes_dma_waits_for_both_links_and_writes_ciphertext() {
        const AES: u32 = 0x5009_0000;
        const IN: u32 = 0x5008_a000;
        const OUT: u32 = IN + 0x138;
        let mut bus = SocBus::new(0x1000, [0; 6], (1, 0));
        let (source, destination, tx_desc, rx_desc) = (0x4ff0_1000, 0x4ff0_1100, 0x4ff0_1200, 0x4ff0_1300);
        // FIPS-197 AES-128 example with DMA's little-endian word order.
        let key = [0x0302_0100, 0x0706_0504, 0x0b0a_0908, 0x0f0e_0d0c];
        let input = [0x3322_1100, 0x7766_5544, 0xbbaa_9988, 0xffee_ddcc];
        for i in 0..4 {
            let offset = 4 * i as u32;
            bus.write32(AES + offset, key[i]).unwrap();
            bus.write32(source + offset, input[i]).unwrap();
        }
        for (address, words) in [(tx_desc, [0xc001_0010, source, 0]), (rx_desc, [0x8000_0010, destination, 0])] {
            for (i, word) in words.into_iter().enumerate() { bus.write32(address + 4 * i as u32, word).unwrap(); }
        }
        bus.write32(AES + 0x90, 1).unwrap();
        bus.write32(AES + 0x98, 1).unwrap();
        bus.write32(AES + 0xb0, 1).unwrap();
        bus.write32(AES + 0x48, 1).unwrap();
        assert_eq!(bus.read32(AES + 0x4c), Ok(1));
        bus.write32(OUT + 0x44, 4).unwrap();
        bus.write32(OUT + 0x24, tx_desc).unwrap();
        bus.write32(OUT + 0x20, 1 << 1).unwrap();
        assert_eq!(bus.read32(AES + 0x4c), Ok(1));
        bus.write32(IN + 0x44, 4).unwrap();
        bus.write32(IN + 0x24, rx_desc).unwrap();
        bus.write32(IN + 0x20, 1 << 2).unwrap();
        assert_eq!(bus.read32(AES + 0x4c), Ok(2));
        assert_eq!([0, 4, 8, 12].map(|offset| bus.read32(destination + offset).unwrap()),
                   [0xd8e0_c469, 0x3004_7b6a, 0x80b7_cdd8, 0x5ac5_b470]);
        assert_eq!(bus.read32(rx_desc), Ok(0x4001_0010));
        assert_ne!(bus.read32(IN).unwrap() & 2, 0);
        assert!(bus.periph.aes.irq());
        bus.write32(AES + 0xac, 1).unwrap();
        bus.write32(AES + 0xb8, 1).unwrap();
        assert_eq!(bus.read32(AES + 0x4c), Ok(0));
        assert!(!bus.periph.aes.irq());
    }

    #[test]
    fn p4_sha_dma_gathers_psram_descriptors_and_continues_the_digest() {
        const SHA: u32 = 0x5009_1000;
        const OUT: u32 = 0x5008_a138;
        const DESC: u32 = 0x4ff0_1000;
        const CPU_ID: u32 = 25;
        let mut bus = SocBus::new(0x1000, [0; 6], (1, 0));
        // ESP-IDF v5.5.5 soc/interrupt_core0_reg.h: SHA_INT_MAP is at +0x118.
        bus.write32(0x500d_6118, CPU_ID).unwrap();
        bus.write32(0x2080_1000 + 4 * CPU_ID, 1 << 8 | 1 << 29).unwrap();
        bus.psram = vec![0; 0x10000];
        bus.write32(PSRAM_MSPI0 + SPI_MMU_ITEM_INDEX, 0).unwrap();
        bus.write32(PSRAM_MSPI0 + SPI_MMU_ITEM_CONTENT, MMU_PSRAM_VALID | 1 << 10).unwrap();

        let input = [0x5au8; 64];
        let mut padded = [0; 128];
        padded[..64].copy_from_slice(&input);
        padded[64] = 0x80;
        padded[126..].copy_from_slice(&512u16.to_be_bytes());
        for (offset, word) in padded.as_chunks::<4>().0.iter().enumerate() {
            bus.write32(PSRAM_LOW + offset as u32 * 4, u32::from_le_bytes(*word)).unwrap();
        }
        for (offset, words) in [
            (0, [0x8002_0020, PSRAM_LOW, DESC + 16]),
            (16, [0xc002_0020, PSRAM_LOW + 32, 0]),
            (32, [0xc004_0040, PSRAM_LOW + 64, 0]),
        ] {
            for (i, word) in words.into_iter().enumerate() {
                bus.write32(DESC + offset + 4 * i as u32, word).unwrap();
            }
        }
        bus.write32(SHA + 0x0c, 1).unwrap();
        bus.write32(SHA + 0x1c, 0).unwrap();
        assert_eq!(bus.read32(SHA + 0x18), Ok(0));
        bus.write32(SHA + 0x20, 1 << 31).unwrap();
        assert_eq!(bus.read32(SHA + 0x18), Ok(0));
        bus.write32(SHA + 0x1c, 1).unwrap();
        assert_eq!(bus.read32(SHA + 0x18), Ok(1));
        bus.write32(OUT + 0x44, 5).unwrap();
        bus.write32(OUT + 0x24, DESC).unwrap();
        bus.write32(OUT + 0x20, 2).unwrap();
        assert_eq!(bus.read32(SHA + 0x18), Ok(0));
        assert_eq!(bus.read32(OUT), Ok(0xb)); // OUT_DONE, OUT_EOF, OUT_TOTAL_EOF
        bus.periph.refresh_lines();
        assert_eq!(bus.periph.clic.core[0].candidate(), None); // masked
        bus.write32(SHA + 0x28, 1).unwrap();
        assert_eq!(bus.read32(SHA + 0x28), Ok(1));
        bus.periph.refresh_lines();
        assert_eq!(bus.periph.clic.core[0].candidate(), Some((CPU_ID as usize, 0x3f)));
        assert_eq!(bus.periph.sources_of(0, CPU_ID), [crate::periph::src::SHA]);
        bus.write32(SHA + 0x24, 0).unwrap();
        bus.periph.refresh_lines();
        assert!(bus.periph.clic.core[0].candidate().is_some());
        bus.write32(SHA + 0x24, 1).unwrap();
        bus.periph.refresh_lines();
        assert_eq!(bus.periph.clic.core[0].candidate(), None);

        bus.write32(OUT + 0x0c, 0xb).unwrap();
        bus.write32(OUT + 0x24, DESC + 32).unwrap();
        bus.write32(OUT + 0x20, 2).unwrap();
        bus.write32(SHA + 0x20, 1).unwrap();
        assert_eq!(bus.read32(SHA + 0x18), Ok(0));
        assert_eq!(bus.read32(OUT), Ok(0xb));
        bus.periph.refresh_lines();
        assert!(bus.periph.clic.core[0].candidate().is_some()); // DMA_CONTINUE also signals
        bus.write32(SHA + 0x24, 1).unwrap();
        let digest = std::array::from_fn::<_, 8, _>(|i| bus.read32(SHA + 0x40 + 4 * i as u32).unwrap().to_le_bytes());
        assert_eq!(digest.as_flattened(), &esp_periph::sha::sha256(&input));

        bus.write32(OUT + 0x0c, 0xb).unwrap();
        bus.write32(OUT + 0x20, 2).unwrap();
        bus.write32(SHA + 0x0c, 2).unwrap(); // descriptor has only one block
        bus.write32(SHA + 0x1c, 1).unwrap();
        assert_eq!(bus.read32(SHA + 0x18), Ok(0));
        assert_eq!(bus.read32(OUT), Ok(7)); // OUT_DONE, OUT_EOF, OUT_DSCR_ERR
        assert_eq!(bus.periph.sha.engine.blocks, 2);
        bus.periph.refresh_lines();
        assert_eq!(bus.periph.clic.core[0].candidate(), None); // failed DMA does not signal SHA done
    }

    #[test]
    fn i2s0_consumes_its_own_dma_chain_for_tab5_playback() {
        let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
        let (desc, buffer) = (0x4ff0_1000, 0x4ff0_2000);
        b.write32(buffer, 0x2222_1111).unwrap();
        for (i, word) in [0xc000_4004, buffer, 0].into_iter().enumerate() {
            b.write32(desc + i as u32 * 4, word).unwrap();
        }
        let ch = &mut b.periph.ahb_dma.gdma.out[0];
        ch.running = true;
        ch.desc = desc;
        ch.peri_sel = 3;
        b.write32(0x500c_602c, 15 << 14 | 15 << 19).unwrap(); // 16-bit samples and slots
        b.write32(0x500c_6054, 1 << 16 | 3).unwrap(); // two slots
        b.write32(0x500c_6024, 4).unwrap(); // TX_START
        b.i2s_tx(0, crate::periph::CPU_HZ);
        assert_eq!(b.periph.i2s0.pcm, [0x1111]);
        assert_eq!(b.periph.i2s1.frames_out, 0);
        assert_eq!(b.periph.ahb_dma.gdma.out[0].int_raw & 0xb, 0xb);
    }

    /// I2S1's transmit chain read from a guest-chosen descriptor address: one at the top of the
    /// address space reads unmapped words, an OUT_DSCR_ERR, not an overflow (a panic in a debug
    /// build); a chain of descriptors that loops ends at the walk's step budget, with no frames.
    #[test]
    fn i2s1_descriptors_at_any_address_end_in_an_error_not_a_panic() {
        let mut b = SocBus::new(0x1000, [0; 6], (3, 1));
        b.periph.i2s1.write(0x24, 1 << 2);                            // TX_START
        let ch = &mut b.periph.ahb_dma.gdma.out[0];
        (ch.peri_sel, ch.running, ch.desc) = (4, true, 0xffff_fffc);
        b.i2s_tx(1, crate::periph::CPU_HZ);
        let ch = b.periph.ahb_dma.gdma.out[0];
        assert!(!ch.running && ch.int_raw & 1 << 2 != 0, "OUT_DSCR_ERR: {:#x}", ch.int_raw);
        // An owned descriptor of length 0 pointing at itself, in L2MEM.
        let d = 0x4ff4_0000;
        for (o, v) in [(0, 1u32 << 31), (4, d), (8, d)] { b.write32(d + o, v).unwrap(); }
        let ch = &mut b.periph.ahb_dma.gdma.out[0];
        (ch.running, ch.desc, ch.int_raw) = (true, d, 0);
        b.i2s_tx(1, crate::periph::CPU_HZ);
        assert!(b.periph.i2s1.pcm.is_empty());
        assert_eq!(b.periph.ahb_dma.gdma.out[0].int_raw & 1 << 3, 0, "no OUT_TOTAL_EOF");
    }

    /// A frame split between two descriptors (16-bit stereo, 6 bytes and then 2) is one frame,
    /// not a frame and a dropped tail.
    #[test]
    fn i2s1_a_frame_split_between_descriptors_stays_whole() {
        let mut b = SocBus::new(0x1000, [0; 6], (3, 1));
        b.periph.i2s1.write(0x24, 1 << 2);                            // TX_START
        (b.periph.i2s1.tx_conf1, b.periph.i2s1.bytes_per_frame) = (15 << 14, 4);   // 16-bit samples (BITS_MOD 18:14), two slots
        let (d1, d2) = (0x4ff4_0000, 0x4ff4_0010);
        for (o, v) in [(0, 1u32 << 31 | 6 << 12 | 6), (4, d1 + 0x100), (8, d2)] { b.write32(d1 + o, v).unwrap(); }
        for (o, v) in [(0, 1u32 << 31 | 1 << 30 | 2 << 12 | 2), (4, d1 + 0x200), (8, 0)] { b.write32(d2 + o, v).unwrap(); }
        for (a, v) in [(d1 + 0x100, 0x2222_1111), (d1 + 0x104, 0x3333), (d1 + 0x200, 0x4444)] { b.write32(a, v).unwrap(); }
        let ch = &mut b.periph.ahb_dma.gdma.out[0];
        (ch.peri_sel, ch.running, ch.desc) = (4, true, d1);
        b.i2s_tx(1, crate::periph::CPU_HZ);
        assert_eq!(b.periph.i2s1.pcm, [0x1111, 0x3333], "the first slot of each frame");
        assert!(b.periph.ahb_dma.gdma.out[0].int_raw & 1 << 3 != 0, "OUT_TOTAL_EOF");
    }

    #[test]
    fn flash_window_and_its_uncached_alias_go_through_the_mmu() {
        let mut b = SocBus::new(0x40000, [0; 6], (1, 0));
        b.flash[0x2_0010..0x2_0014].copy_from_slice(&[1, 2, 3, 4]);
        assert!(b.read32(0x4001_0010).is_err());
        b.write32(FLASH_SPI0 + SPI_MMU_ITEM_INDEX, 1).unwrap();
        b.write32(FLASH_SPI0 + SPI_MMU_ITEM_CONTENT, MMU_FLASH_VALID | 2).unwrap();
        assert_eq!(b.read32(FLASH_SPI0 + SPI_MMU_ITEM_CONTENT).unwrap(), MMU_FLASH_VALID | 2);
        assert_eq!(b.read32(0x4001_0010).unwrap(), 0x0403_0201);
        assert_eq!(b.read32(0x8001_0010).unwrap(), 0x0403_0201);
        assert!(b.write32(0x4001_0010, 0).is_err());
    }

    #[test]
    fn psram_window_is_writable_through_its_own_mmu() {
        let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
        b.psram = vec![0; 0x20000];
        b.write32(PSRAM_MSPI0 + SPI_MMU_ITEM_INDEX, 3).unwrap();
        b.write32(PSRAM_MSPI0 + SPI_MMU_ITEM_CONTENT, MMU_PSRAM_VALID | 1 << 10 | 1).unwrap();
        b.write32(0x4803_0004, 0xdead_beef).unwrap();
        assert_eq!(&b.psram[0x1_0004..0x1_0008], &0xdead_beefu32.to_le_bytes());
        assert_eq!(b.read32(0x8803_0004).unwrap(), 0xdead_beef);
        assert_eq!(b.read32(FLASH_SPI0 + SPI_MMU_ITEM_CONTENT).unwrap(), 0);
    }

    #[test]
    fn l2mem_tcm_and_lp_ram_are_one_store_per_alias() {
        let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
        b.write32(0x4FF4_0000, 0x1234_5678).unwrap();
        assert_eq!(b.read32(0x8FF4_0000).unwrap(), 0x1234_5678);
        b.write8(0x3010_1FFF, 0xab).unwrap();
        assert_eq!(b.read8(0x3010_1FFF).unwrap(), 0xab);
        b.write16(0x5010_FFFE, 0xcdef).unwrap();
        assert_eq!(b.read16(0x5010_FFFE).unwrap(), 0xcdef);
        assert!(b.write32(ROM_LOW, 0).is_err());
        assert!(b.read32(0x4FFC_0000).is_err());
    }

    /// A user command on the PSRAM controller's command side, as psram_ctrlr_ll_common_transaction
    /// issues it: 16-bit command, 32-bit address, CS1 (IDF v5.5.3 hal/esp32p4/include/hal/psram_ctrlr_ll.h:754-798).
    fn psram_cmd(b: &mut SocBus, cmd: u32, addr: u32, mosi: Option<u32>, miso_bits: u32) -> u32 {
        const BASE: u32 = 0x5008_F000;
        let user = 1 << 31 | 1 << 30 | if mosi.is_some() { 1 << 27 } else { 0 } | if miso_bits > 0 { 1 << 28 } else { 0 };
        for (o, v) in [(0x34, 1), (0x18, user), (0x1c, 31 << 26), (0x20, 15 << 28 | cmd), (0x04, addr), (0x24, 31), (0x28, miso_bits.saturating_sub(1))] { b.write32(BASE + o, v).unwrap(); }
        if let Some(v) = mosi { b.write32(BASE + 0x58, v).unwrap(); }
        b.write32(BASE, 1 << 18).unwrap();
        assert_eq!(b.read32(BASE).unwrap(), 0, "USR clears when the command is done");
        b.read32(BASE + 0x58).unwrap()
    }

    #[test]
    fn hex_psram_answers_its_mode_registers_and_shares_the_window() {
        let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
        b.psram = vec![0; 0x20000];
        assert_eq!(psram_cmd(&mut b, 0x4040, 0, None, 16) & 0xffff, 0x0d30);   // MR0, MR1 vendor AP
        assert_eq!(psram_cmd(&mut b, 0x4040, 2, None, 16) & 0xffff, 0x20df);   // MR2 256 Mbit, MR3 slow refresh
        psram_cmd(&mut b, 0x8080, 0x1_0004, Some(0x5a6b_7c8d), 0);
        assert_eq!(psram_cmd(&mut b, 0x0000, 0x1_0004, None, 32), 0x5a6b_7c8d);
        b.write32(PSRAM_MSPI0 + SPI_MMU_ITEM_INDEX, 0).unwrap();
        b.write32(PSRAM_MSPI0 + SPI_MMU_ITEM_CONTENT, MMU_PSRAM_VALID | 1 << 10 | 1).unwrap();
        assert_eq!(b.read32(PSRAM_LOW + 4).unwrap(), 0x5a6b_7c8d);
    }

    /// Two harts on one bus: any store by the other hart to the reserved word makes the SC fail
    /// (word, half and byte stores, an AMO, the other hart's own successful SC); a store elsewhere
    /// or by the same hart does not (RISC-V unprivileged ISA, "Zalrsc").
    #[test]
    fn a_store_from_the_other_hart_breaks_a_reservation() {
        use riscv_rv32::{step, Cpu};
        #[derive(Clone, Copy)]
        enum Store { None, Word(usize, u32), Half(u32), Byte(u32), Amo, Sc }
        let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
        let (prog, other, data) = (L2MEM_LOW + 0x100, L2MEM_LOW + 0x180, L2MEM_LOW + 0x200);
        // lr.w a0,(a1); sc.w a2,a3,(a1)
        for (k, w) in [0x1005_a52fu32, 0x18d5_a62f].iter().enumerate() { b.write32(prog + 4 * k as u32, *w).unwrap(); }
        // amoadd.w a4,a3,(a1); lr.w a5,(a1); sc.w a4,a3,(a1)
        for (k, w) in [0x00d5_a72fu32, 0x1005_a7af, 0x18d5_a72f].iter().enumerate() { b.write32(other + 4 * k as u32, *w).unwrap(); }
        let sc_after = |b: &mut SocBus, store: Store| {
            let mut c = Cpu::new_esp32p4();
            c.pc = prog; c.x[11] = data; c.x[13] = 0x55;
            b.cur_core = 0;
            step(&mut c, b).unwrap();
            b.cur_core = 1;
            let mut h1 = Cpu::new_esp32p4();
            h1.hartid = 1; h1.x[11] = data; h1.x[13] = 3;
            match store {
                Store::None => {}
                Store::Word(hart, addr) => { b.cur_core = hart; b.write32(addr, 7).unwrap(); }
                Store::Half(addr) => b.write16(addr, 7).unwrap(),
                Store::Byte(addr) => b.write8(addr, 7).unwrap(),
                Store::Amo => { h1.pc = other; step(&mut h1, b).unwrap(); }
                Store::Sc => { h1.pc = other + 4; step(&mut h1, b).unwrap(); step(&mut h1, b).unwrap(); assert_eq!(h1.x[14], 0, "hart 1's own SC succeeds"); }
            }
            b.cur_core = 0;
            step(&mut c, b).unwrap();
            c.x[12]
        };
        assert_eq!(sc_after(&mut b, Store::None), 0);
        assert_eq!(sc_after(&mut b, Store::Word(1, data)), 1, "core 1 stored to the word");
        assert_eq!(sc_after(&mut b, Store::Half(data + 2)), 1, "a halfword of it");
        assert_eq!(sc_after(&mut b, Store::Byte(data + 3)), 1, "a byte of it");
        assert_eq!(sc_after(&mut b, Store::Amo), 1, "an AMO");
        assert_eq!(sc_after(&mut b, Store::Sc), 1, "core 1's SC");
        assert_eq!(sc_after(&mut b, Store::Word(1, data + 4)), 0, "the next word");
        assert_eq!(sc_after(&mut b, Store::Word(0, data)), 0, "the same hart's store");
        b.cur_core = 1;
        b.reserve(data);
        b.cur_core = 0;
        assert!(!b.reservation_held(data), "core 0 holds no reservation of its own");
        b.cur_core = 1;
        assert!(b.reservation_held(data));
    }

    /// The IDMAC reaches L2MEM at both addresses and PSRAM through its MMU, page by page.
    #[test]
    fn the_sdmmc_dma_reaches_l2mem_and_psram() {
        use esp_periph::sdmmc::SdmmcMemory;
        let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
        b.psram = vec![0; 0x20000];
        b.mmu_psram[0] = MMU_PSRAM_VALID | 1 << 10 | 1;
        b.mmu_psram[1] = MMU_PSRAM_VALID | 1 << 10;
        let mut d = DmaView { l2mem: &mut b.l2mem, psram: &mut b.psram, mmu: &b.mmu_psram, ver: &mut b.code_ver };
        d.write(0x8FF4_0000, &[1, 2, 3, 4]).unwrap();
        let mut r = [0u8; 4];
        d.read(0x4FF4_0000, &mut r).unwrap();
        assert_eq!(r, [1, 2, 3, 4]);
        d.write(0x4800_fffe, &[5, 6, 7, 8]).unwrap();
        assert_eq!((&b.psram[0x1_fffe..], &b.psram[..2]), (&[5u8, 6][..], &[7u8, 8][..]), "split across the page boundary as mapped");
        let mut d = DmaView { l2mem: &mut b.l2mem, psram: &mut b.psram, mmu: &b.mmu_psram, ver: &mut b.code_ver };
        assert!(d.read(0x4802_0000, &mut r).is_err(), "an unmapped PSRAM page");
        assert!(d.read(0x4FFB_FFFE, &mut r).is_err(), "past the end of L2MEM");
        assert!(d.write(0x3010_0000, &r).is_err(), "TCM is out of its reach");
    }

    /// A command through the bus: the CMD write is carried out before the next access.
    #[test]
    fn an_sdmmc_command_completes_within_its_register_write() {
        let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
        esp_soc::SocBus::attach_sd_card(&mut b, Box::new(esp_periph::sdmmc::MemStore(vec![0; 1 << 20])), Default::default()).unwrap();
        b.write32(0x5008_3028, 0x1aa).unwrap();
        b.write32(0x5008_302c, 1 << 31 | 1 << 6 | 8).unwrap();
        assert_eq!(b.read32(0x5008_302c).unwrap() >> 31, 0, "taken");
        assert_eq!((b.read32(0x5008_3030).unwrap(), b.read32(0x5008_3044).unwrap()), (0x1aa, 1 << 2), "R7 and CMD_DONE");
        b.write32(0x5008_3024, 1 << 2).unwrap();
        b.write32(0x5008_3000, 1 << 4).unwrap();
        b.periph.refresh_lines();
        assert_eq!(b.periph.source_status()[0] >> crate::periph::src::SDIO_HOST & 1, 1, "source 23 asserted");
    }

    #[test]
    fn csi_bridge_dma_completion_and_overrun_reach_the_interrupt_matrix() {
        struct Camera;
        impl esp_soc::BoardModel for Camera {
            fn name(&self) -> &'static str { "csi-test" }
            fn csi_frame(&mut self) -> Option<esp_soc::camera::CsiFrame> {
                Some(esp_soc::camera::CsiFrame {
                    width: 4, height: 4, data_type: 0x2a,
                    bytes: (0u8..16).collect::<Vec<_>>().into(),
                })
            }
        }
        let mut bus = SocBus::new(0x1000, [0; 6], (1, 0));
        bus.board = Box::new(Camera);
        let dma = 0x5008_1000;
        let dst = 0x4ff0_2000;
        let srcs = |bus: &SocBus, source: usize| bus.periph.source_status()[source / 32] >> (source % 32) & 1;
        for (addr, value) in [
            (0x500e_6018, 3 << 10),
            (0x5009_f004, 0),
            (0x5009_f008, 1),
            (0x5009_f040, 1),
            (0x5009_f044, 1),
            (0x5009_f828, 1 << 3),
            (0x5009_f804, 1),
            (dma + 0x10, 3),
            (dma + 0x100, crate::csi::FIFO_ADDR),
            (dma + 0x108, dst),
            (dma + 0x110, 0), // ignored: CSI supplies dma_last in TT_FC=4
            (dma + 0x118, 0x1b10),
            (dma + 0x124, 0x84),
            (dma + 0x190, 2),
            (dma + 0x18, 0x101),
        ] {
            bus.write32(addr, value).unwrap();
        }
        assert_eq!(bus.read32(dst).unwrap(), 0);
        let due = bus.periph.csi.due.unwrap();
        bus.cycles = due - 1;
        bus.devices(0);
        assert_eq!(bus.read32(dst).unwrap(), 0);
        bus.cycles = due;
        bus.devices(1);
        assert_eq!(bus.read32(dst).unwrap(), 0x0302_0100);
        assert_eq!(bus.read32(dst + 4).unwrap(), 0x0706_0504);
        assert_eq!(bus.read32(dst + 8).unwrap(), 0x0b0a_0908);
        assert_eq!(srcs(&bus, crate::periph::src::CSI_BRIDGE), 0);
        assert_eq!(bus.read32(dma + 0x18).unwrap(), 0);
        assert_eq!(bus.read32(dma + 0x188).unwrap(), 2);
        assert_eq!(srcs(&bus, crate::periph::src::DW_GDMA), 1);
        bus.write32(dma + 0x198, 3).unwrap();
        assert_eq!(srcs(&bus, crate::periph::src::DW_GDMA), 0);

        // No re-arm: the next image asserts a bridge overrun and never
        // raises another DMA completion or updates the old destination.
        bus.write32(dst, 0xffff_ffff).unwrap();
        bus.cycles = bus.periph.csi.due.unwrap();
        bus.devices(0);
        assert_eq!(bus.read32(dst).unwrap(), 0xffff_ffff);
        assert_eq!(srcs(&bus, crate::periph::src::CSI_BRIDGE), 1);
        assert_eq!(srcs(&bus, crate::periph::src::DW_GDMA), 0);
        bus.write32(0x5009_f820, 1 << 3).unwrap();
        assert_eq!(srcs(&bus, crate::periph::src::CSI_BRIDGE), 0);

        // With the DMAC as flow controller, BLOCK_TS=0 permits exactly one
        // beat. The bridge signals overrun for the unconsumed part of the frame.
        bus.write32(dst + 8, 0xa5a5_a5a5).unwrap();
        bus.write32(dma + 0x124, 0x82).unwrap();
        bus.write32(dma + 0x11c, 1 << 26).unwrap(); // IOC_BLKTFR
        bus.write32(dma + 0x18, 0x101).unwrap();
        bus.cycles = bus.periph.csi.due.unwrap();
        bus.devices(0);
        assert_eq!(bus.read32(dst).unwrap(), 0x0302_0100);
        assert_eq!(bus.read32(dst + 4).unwrap(), 0x0706_0504);
        assert_eq!(bus.read32(dst + 8).unwrap(), 0xa5a5_a5a5);
        assert_eq!(bus.read32(dma + 0x18).unwrap(), 0);
        assert_eq!(bus.read32(dma + 0x188).unwrap(), 3);
        assert_eq!(srcs(&bus, crate::periph::src::DW_GDMA), 1);
        assert_eq!(srcs(&bus, crate::periph::src::CSI_BRIDGE), 1);
        assert_eq!(bus.periph.csi.frames, 1);

        // A three-beat block must wait for a third beat after the first frame.
        bus.write32(dma + 0x198, 3).unwrap();
        bus.write32(dma + 0x110, 2).unwrap();
        bus.write32(dst + 24, 0xa5a5_a5a5).unwrap();
        bus.write32(dma + 0x18, 0x101).unwrap();
        bus.cycles = bus.periph.csi.due.unwrap();
        bus.devices(0);
        assert_eq!(bus.read32(dma + 0x18).unwrap(), 1);
        assert_eq!(bus.read32(dma + 0x188).unwrap(), 0);
        bus.cycles = bus.periph.csi.due.unwrap();
        bus.devices(0);
        assert_eq!(bus.read32(dma + 0x188).unwrap(), 3);
        assert_eq!(bus.read32(dst + 16).unwrap(), 0x0302_0100);
        assert_eq!(bus.read32(dst + 24).unwrap(), 0xa5a5_a5a5);

        // A frame that crosses the end of DMA-visible L2MEM faults before
        // writing even the first valid beat.
        let last_beat = 0x4ffb_fff8;
        bus.write32(last_beat, 0xa5a5_a5a5).unwrap();
        bus.write32(dma + 0x198, 3).unwrap();
        bus.write32(dma + 0x108, last_beat).unwrap();
        bus.write32(dma + 0x124, 0x84).unwrap();
        bus.write32(dma + 0x18, 0x101).unwrap();
        bus.cycles = bus.periph.csi.due.unwrap();
        bus.devices(0);
        assert_eq!(bus.read32(last_beat).unwrap(), 0xa5a5_a5a5);
        assert_eq!(bus.read32(dma + 0x188).unwrap(), 1 << 6);

        // The ISP front end uses the same bridge, but its frame IRQ is a
        // separate source. DMA output remains in guest-addressable memory.
        bus.write32(0x500a_1010, (3 << 12) | 3).unwrap();
        bus.write32(0x500a_1008, (4 << 29) | (1 << 6) | 3).unwrap();
        bus.write32(0x500a_106c, 1 << 14).unwrap();
        bus.write32(dma + 0x198, 0x47).unwrap();
        bus.write32(dma + 0x100, crate::csi::FIFO_ADDR).unwrap();
        bus.write32(dma + 0x108, dst).unwrap();
        bus.write32(dma + 0x124, 0x84).unwrap();
        bus.write32(dma + 0x18, 0x101).unwrap();
        bus.cycles = bus.periph.csi.due.unwrap();
        bus.devices(1);
        assert_eq!(srcs(&bus, crate::periph::src::ISP), 1);
        assert_eq!(bus.read32(dma + 0x188).unwrap(), 3);
        assert_eq!(bus.read32(dst + 4).unwrap(), 0x0020_0020);
        assert_eq!(bus.read32(dst + 16).unwrap(), 0x0841_0841);
        bus.write32(0x500a_1070, 1 << 14).unwrap();
        assert_eq!(srcs(&bus, crate::periph::src::ISP), 0);
    }

    #[test]
    fn dma2d_and_ppa_fill_through_the_p4_bus_and_signal_the_interrupt_matrix() {
        let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
        let rx = 0x5008_8500;
        let ppa = 0x5008_7000;
        let desc = 0x4ff0_1000;
        let dst = 0x4ff0_2000;
        // Fill a two-pixel RGB565 window in the second row of a 4x2 destination.
        for (i, word) in [0xe000_8001, 0x3001_0002, 0x4001, dst, 0].into_iter().enumerate() {
            b.write32(desc + i as u32 * 4, word).unwrap();
        }
        assert_ne!(b.read32(0x5008_8224).unwrap() & (1 << 24), 0);
        for (off, value) in [(0x08, 2), (0x3c, 2), (0x20, desc), (0x1c, 1 << 22)] {
            b.write32(rx + off, value).unwrap();
        }
        for (off, value) in [(0x18, 2), (0x24, 2 << 8), (0x3c, 2 | 1 << 14), (0x4c, 0xff08_0c18), (0x34, 13)] {
            b.write32(ppa + off, value).unwrap();
        }
        assert_eq!(b.read32(dst + 8).unwrap(), 0x0863_0000);
        assert_eq!(b.read32(dst + 12).unwrap(), 0x0000_0863);
        assert_eq!(b.read32(rx + 0x28).unwrap(), desc);
        let mask = (1 << (crate::periph::src::DMA2D_IN_CH0 - 96)) | (1 << (crate::periph::src::PPA - 96));
        b.periph.refresh_lines();
        assert_eq!(b.periph.source_status()[3] & mask, mask);
        b.write32(rx + 0x10, 2).unwrap();
        b.write32(ppa + 0x1c, 2).unwrap();
        b.periph.refresh_lines();
        assert_eq!(b.periph.source_status()[3] & mask, 0);
    }

    #[test]
    fn dma2d_m2m_keeps_completed_data_when_a_later_tx_descriptor_faults() {
        let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
        let tx = 0x5008_8000;
        let rx = 0x5008_8500;
        let head = 0x4ff0_1000;
        let tail = head + 24;
        let dest = 0x4ff0_1040;
        let src = 0x4ff0_2000;
        let dst = 0x4ff0_3000;
        b.write32(src, 0x1122_3344).unwrap();
        b.write32(dst, 0xdead_beef).unwrap();
        for (addr, desc) in [
            (head, [0xc001_0004, 0, 0, src, tail]),
            (tail, [0x0001_0004, 0, 0, src, 0]), // CPU-owned successor.
            (dest, [0x8000_0004, 0, 0, dst, 0]),
        ] {
            for (i, word) in desc.into_iter().enumerate() {
                b.write32(addr + i as u32 * 4, word).unwrap();
            }
        }
        // TX auto writeback + owner check, RX M2M + owner check.
        for (off, value) in [(0x00, 0x11), (0x08, 7), (0x38, 4), (0x20, head), (0x1c, 1 << 21)] {
            b.write32(tx + off, value).unwrap();
        }
        for (off, value) in [(0x00, 0x11), (0x08, 0xf), (0x3c, 3), (0x20, dest), (0x1c, 1 << 22)] {
            b.write32(rx + off, value).unwrap();
        }
        assert_eq!(b.read32(dst).unwrap(), 0x1122_3344, "completed TX data reaches RX");
        assert_eq!(b.read32(tx + 0x04).unwrap(), 7); // OUT_DONE | OUT_EOF | OUT_DSCR_ERR.
        assert_eq!(b.read32(tx + 0x28).unwrap(), head);
        assert_eq!(b.read32(tx + 0x2c).unwrap(), tail);
        assert_ne!(b.read32(tx + 0x1c).unwrap() & (1 << 23), 0); // TX parked.
        assert_eq!(b.read32(head).unwrap(), 0x4001_0004);
        assert_eq!(b.read32(tail).unwrap(), 0x0001_0004);
        assert_eq!(b.read32(dest).unwrap(), 0x0001_0004);
        assert_eq!(b.read32(rx + 0x04).unwrap(), 1); // IN_DONE without IN_SUC_EOF.
        b.periph.refresh_lines();
        let tx_irq = 1 << (crate::periph::src::DMA2D_OUT_CH0 - 96);
        let rx_irq = 1 << (crate::periph::src::DMA2D_IN_CH0 - 96);
        assert_eq!(b.periph.source_status()[3] & (tx_irq | rx_irq), tx_irq | rx_irq);
    }

    #[test]
    fn dma2d_m2m_keeps_whole_pixels_when_a_later_tx_descriptor_faults() {
        let tx = 0x5008_8000;
        let rx = 0x5008_8500;
        let head = 0x4ff0_1000;
        let next = head + 24;
        let tail = next + 24;
        let dest = 0x4ff0_1080;
        let src = 0x4ff0_2000;
        let dst = 0x4ff0_3000;
        // RGB888 identity and 16-bit byte swap. Both streams end mid-pixel on a TX fault.
        for (format, control, scramble, length, partial, full) in [
            ("RGB888", 3 << 3 | 2, 0, 4, [0x1122_3344, 0xdead_7788], [0x1122_3344, 0x5566_7788, 0x99aa_bbcc]),
            ("16-bit", 2 << 3 | 2, 1, 3, [0x2211_4433, 0xdead_8877], [0x2211_4433, 0x66cc_8877, 0x99ef_bbaa]),
        ] {
            for check_owner in [true, false] {
                let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
                for (i, word) in [0x1122_3344, 0x5566_7788, 0x99aa_bbcc, 0xdead_beef].into_iter().enumerate() {
                    b.write32(src + i as u32 * 4, word).unwrap();
                    b.write32(dst + i as u32 * 4, 0xdead_beef).unwrap();
                }
                for (addr, desc) in [
                    (head, [0xc001_0004, 0, 0, src, next]),
                    (next, [0x8000_0004 | length << 14, 0, 0, src + 4, tail]),
                    (tail, [0x4000_0008 | (8 - length) << 14, 0, 0, src + 8, 0]),
                    (dest, [0x8000_0010, 0, 0, dst, 0]),
                ] {
                    for (i, word) in desc.into_iter().enumerate() {
                        b.write32(addr + i as u32 * 4, word).unwrap();
                    }
                }
                for (off, value) in [
                    (0, 1 | u32::from(check_owner) << 4), (8, 0xf), (0x38, 4), (0x48, control),
                    (0x4c, scramble), (0x20, head), (0x1c, 1 << 21),
                ] {
                    b.write32(tx + off, value).unwrap();
                }
                for (off, value) in [(0, 0x11), (8, 0xf), (0x20, dest), (0x1c, 1 << 22)] {
                    b.write32(rx + off, value).unwrap();
                }
                let raw = (b.read32(tx + 4).unwrap(), b.read32(rx + 4).unwrap());
                let words = std::array::from_fn(|i| b.read32(dst + i as u32 * 4).unwrap());
                if check_owner {
                    assert_eq!((raw, words), ((7, 0), [partial[0], partial[1], 0xdead_beef]), "{format}");
                    assert_eq!(b.read32(tx + 0x28).unwrap(), head);
                    assert_eq!(b.read32(tx + 0x2c).unwrap(), tail);
                    assert_eq!(b.read32(head).unwrap(), 0x4001_0004);
                    assert_eq!(b.read32(next).unwrap(), 4 | length << 14);
                    assert_eq!(b.read32(tail).unwrap(), 0x4000_0008 | (8 - length) << 14);
                    assert_eq!(b.read32(dest).unwrap(), 0x8000_0010);
                } else {
                    assert_eq!((raw, words), ((0xb, 3), full), "{format}");
                    assert_eq!(b.read32(dest).unwrap(), 0x4003_0010);
                }
                assert_eq!(b.read32(dst + 12).unwrap(), 0xdead_beef);
            }
        }
    }

    #[test]
    fn dma2d_m2m_retires_full_rx_descriptor_without_eof_on_tx_fault() {
        let tx = 0x5008_8000;
        let rx = 0x5008_8500;
        let head = 0x4ff0_1000;
        let tail = head + 24;
        let dest = 0x4ff0_1040;
        let src = 0x4ff0_2000;
        let dst = 0x4ff0_3000;
        // The eight TX bytes contain two whole RGB888 pixels and two trailing bytes.
        // Seed the RX upper LENGTH field to check DW1 writeback independently of DW0.
        for (size, rx_raw, dw0, dw1) in [(6, 1, 0x0001_8006, 0x4000_0000), (7, 0, 0x8000_0007, 0x4000_4000)] {
            let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
            b.write32(src, 0x1122_3344).unwrap();
            b.write32(src + 4, 0x5566_7788).unwrap();
            b.write32(dst + 4, 0xdead_beef).unwrap();
            for (addr, desc) in [
                (head, [0xc002_0008, 0, 0, src, tail]),
                (tail, [0x0001_0004, 0, 0, src, 0]), // CPU-owned successor.
                (dest, [0x8000_0000 | size, 0x4000_4000, 0, dst, 0]),
            ] {
                for (i, word) in desc.into_iter().enumerate() {
                    b.write32(addr + i as u32 * 4, word).unwrap();
                }
            }
            for (off, value) in [(0, 0x11), (0x38, 4), (0x48, 3 << 3 | 2), (0x20, head), (0x1c, 1 << 21)] {
                b.write32(tx + off, value).unwrap();
            }
            for (off, value) in [(0, 0x11), (8, 1), (0x20, dest), (0x1c, 1 << 22)] {
                b.write32(rx + off, value).unwrap();
            }
            assert_eq!(b.read32(dst).unwrap(), 0x1122_3344);
            assert_eq!(b.read32(dst + 4).unwrap(), 0xdead_7788);
            assert_eq!(b.read32(tx + 4).unwrap(), 7);
            let completion = (b.read32(rx + 4).unwrap(), b.read32(dest).unwrap(), b.read32(dest + 4).unwrap());
            assert_eq!(completion, (rx_raw, dw0, dw1), "RX SIZE={size}");
            assert_eq!(b.read32(rx + 0x28).unwrap(), 0); // No successful EOF descriptor.
            assert_ne!(b.read32(rx + 0x1c).unwrap() & (1 << 24), 0); // RX parked.
            b.periph.refresh_lines();
            let rx_irq = 1 << (crate::periph::src::DMA2D_IN_CH0 - 96);
            assert_eq!(b.periph.source_status()[3] & rx_irq != 0, rx_raw != 0);
        }
    }

    fn check_dma2d_zero_size_rx(tx_fault: bool) {
        let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
        let tx = 0x5008_8000;
        let rx = 0x5008_8500;
        let head = 0x4ff0_1000;
        let tail = head + 24;
        let dest = 0x4ff0_1040;
        let next = dest + 24;
        let src = 0x4ff0_2000;
        let dst = 0x4ff0_3000;
        let (tx_link, rx_link, tx_raw) = if tx_fault { (tail, 0, 7) } else { (0, next, 0xb) };
        let invalid_rx = [0x8000_0000, 0, 0, dst, rx_link];
        let valid_rx = [0x8000_0004, 0, 0, dst + 4, 0];
        for (addr, desc) in [
            (head, [0xc001_0004, 0, 0, src, tx_link]),
            (tail, [0x0001_0004, 0, 0, src, 0]), // CPU-owned successor.
            (dest, invalid_rx),
            (next, valid_rx),
        ] {
            for (i, word) in desc.into_iter().enumerate() {
                b.write32(addr + i as u32 * 4, word).unwrap();
            }
        }
        b.write32(src, 0x1122_3344).unwrap();
        b.write32(dst, 0xdead_beef).unwrap();
        b.write32(dst + 4, 0xfeed_face).unwrap();
        for (off, value) in [(0, 0x11), (0x38, 4), (0x20, head), (0x1c, 1 << 21)] {
            b.write32(tx + off, value).unwrap();
        }
        for (off, value) in [(0, 0x11), (8, 8), (0x20, dest), (0x1c, 1 << 22)] {
            b.write32(rx + off, value).unwrap();
        }
        assert_eq!(b.read32(tx + 4).unwrap(), tx_raw);
        let raw = b.read32(rx + 4).unwrap();
        let first = std::array::from_fn(|i| b.read32(dest + i as u32 * 4).unwrap());
        let successor = std::array::from_fn(|i| b.read32(next + i as u32 * 4).unwrap());
        let data = [b.read32(dst).unwrap(), b.read32(dst + 4).unwrap()];
        let observed = (raw, first, successor, data);
        assert_eq!(observed, (8, invalid_rx, valid_rx, [0xdead_beef, 0xfeed_face]), "{observed:08x?}");
        assert_ne!(b.read32(rx + 0x1c).unwrap() & (1 << 24), 0); // RX parked.
        assert_eq!(b.read32(rx + 0x28).unwrap(), 0); // No successful EOF descriptor.
        assert_eq!(b.read32(rx + 0x30).unwrap(), dest);
        b.periph.refresh_lines();
        let rx_irq = 1 << (crate::periph::src::DMA2D_IN_CH0 - 96);
        assert_ne!(b.periph.source_status()[3] & rx_irq, 0);
    }

    #[test]
    fn dma2d_zero_size_rx_faults_with_partial_tx_data() {
        check_dma2d_zero_size_rx(true);
    }

    #[test]
    fn dma2d_zero_size_rx_does_not_advance_to_valid_successor() {
        check_dma2d_zero_size_rx(false);
    }

    #[test]
    fn rev3_dma2d_rx2_completion_reaches_the_configured_clic() {
        let mut b = SocBus::new(0x1000, [0; 6], (3, 1));
        let rx = 0x5008_8700;
        let ppa = 0x5008_7000;
        let desc = 0x4ff0_1000;
        let dst = 0x4ff0_2000;
        let cpu_id = 25;
        b.write32(0x500d_6214, cpu_id).unwrap();
        b.write32(0x2080_1000 + 4 * cpu_id, 1 << 8 | 1 << 29).unwrap();
        for (index, word) in [0xe000_8001, 0x3001_0002, 0x4001, dst, 0].into_iter().enumerate() {
            b.write32(desc + index as u32 * 4, word).unwrap();
        }
        for (off, value) in [(0x08, 2), (0x3c, 2), (0x20, desc), (0x1c, 1 << 22)] {
            b.write32(rx + off, value).unwrap();
        }
        for (off, value) in [(0x18, 2), (0x24, 2 << 8), (0x3c, 2 | 1 << 14), (0x4c, 0xffff_0000), (0x34, 13)] {
            b.write32(ppa + off, value).unwrap();
        }
        b.periph.refresh_lines();
        assert_eq!(b.read32(0x500d_6214).unwrap(), cpu_id);
        assert_eq!(b.read32(dst + 8).unwrap(), 0xf800_0000);
        assert_eq!(b.periph.clic.core[0].candidate(), Some((25, 0x3f)));
        assert_eq!(b.periph.sources_of(0, cpu_id), [crate::periph::src::DMA2D_IN_CH2]);
        b.write32(rx + 0x10, 2).unwrap();
        b.periph.refresh_lines();
        assert_eq!(b.periph.clic.core[0].candidate(), None);
    }

    /// A chip reset keeps the USB cable and its VBUS; the host sees the reset core's pull-up go.
    #[test]
    fn a_chip_reset_keeps_the_usb_cable() {
        use esp_periph::usb_otg::Request;
        let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
        esp_soc::SocBus::attach_usb_host(&mut b, Default::default()).unwrap();
        esp_soc::SocBus::usb_link(&mut b).unwrap().submit(Request::Attach).unwrap();
        b.tick(64);
        assert!(esp_soc::SocBus::usb_link(&mut b).unwrap().take_completion().is_some(), "VBUS on at the next device tick");
        assert_eq!(b.read32(0x5000_0000).unwrap() >> 19 & 1, 1, "GOTGCTL.BSESVLD");
        b.write32(0x5000_0804, 0).unwrap();
        assert!(esp_soc::SocBus::usb_link(&mut b).unwrap().port().connected, "DCTL.SDIS cleared: D+ pulled up");
        esp_soc::SocBus::reboot(&mut b, [0; 6]);
        let p = esp_soc::SocBus::usb_link(&mut b).unwrap().port();
        assert!(p.power && !p.connected, "VBUS stays, the reset core is soft-disconnected");
        assert_eq!(b.read32(0x5000_0000).unwrap() >> 19 & 1, 1, "and sees the session");
        b.write32(0x5000_0804, 0).unwrap();
        assert!(esp_soc::SocBus::usb_link(&mut b).unwrap().port().connected);
    }

    /// Core 1 sees its own CLIC block at 0x20800000 and core 0's at 0x20810000.
    #[test]
    fn the_clic_window_is_per_core() {
        let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
        b.cur_core = 1;
        b.write32(0x2080_0008, 0x7f << 24).unwrap();
        b.write8(0x2081_1000 + 4 * 20 + 1, 1).unwrap();
        assert_eq!((b.periph.clic.core[1].thresh, b.periph.clic.core[0].thresh), (0x7f << 24, 0));
        assert!(b.periph.clic.core[0].enabled(20) && !b.periph.clic.core[1].enabled(20));
        b.cur_core = 0;
        assert_eq!((b.read32(0x2080_0008).unwrap(), b.read32(0x2081_0008).unwrap()), (0, 0x7f << 24));
    }

    /// The analog blocks behind regi2c keep their registers through a chip reset (a CPLL
    /// divider here, block 0x67 register 2).
    #[test]
    fn a_chip_reset_keeps_the_analog_registers() {
        let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
        b.write32(0x5012_4000, 0x67 | 2 << 8 | 1 << 24 | 0x5a << 16).unwrap();
        esp_soc::SocBus::reboot(&mut b, [0; 6]);
        b.write32(0x5012_4000, 0x67 | 2 << 8).unwrap();
        assert_eq!(b.read32(0x5012_4000).unwrap() >> 16 & 0xff, 0x5a);
    }

    /// EX265: `fetch_ahead` returns exactly what `fetch` returns where it succeeds, `None` where
    /// it faults, and records no fault itself.
    #[test]
    fn fetch_ahead_is_fetch_without_its_fault_record() {
        let mut b = SocBus::new(0x40000, [0; 6], (3, 1));
        b.resize_psram(0x20000);
        for (i, x) in b.flash.iter_mut().enumerate() { *x = i as u8 ^ 0x5a; }
        for (i, x) in b.psram.iter_mut().enumerate() { *x = (i >> 3) as u8; }
        for (i, x) in b.l2mem.iter_mut().enumerate() { *x = i as u8; }
        for (i, x) in b.rom.iter_mut().chain(b.tcm.iter_mut()).chain(b.lp_ram.iter_mut()).chain(b.lp_rom.iter_mut()).enumerate() { *x = (i * 7) as u8; }
        b.mmu_flash[1] = MMU_FLASH_VALID | 3;                         // past the 256 KB flash
        b.mmu_flash[2] = MMU_FLASH_VALID | 1;
        b.mmu_psram[0] = MMU_PSRAM_VALID | 1 << 10 | 1;
        b.mmu_psram[1] = MMU_PSRAM_VALID | 1 << 10 | 2;               // past the 128 KB PSRAM
        b.invalidate_code();
        for pc in [L2MEM_LOW, L2MEM_LOW + 6, L2MEM_HIGH - 2, L2MEM_HIGH, 0x8FF0_0010, 0x8FFB_FFFE, ROM_LOW + 0x40, 0x8FC0_0040, ROM_HIGH - 2,
                   TCM_LOW, TCM_HIGH - 2, TCM_HIGH, LP_RAM_LOW + 8, LP_RAM_HIGH - 2, LP_ROM_LOW + 2, LP_ROM_HIGH - 2,
                   FLASH_LOW, 0x4001_0000, 0x4002_fffe, 0x8002_0010, FLASH_HIGH - 4, PSRAM_LOW + 2, PSRAM_LOW + 0xfffe, 0x8800_0100, 0x4801_0000, 0x4802_0000,
                   0x5000_0000, CLIC_LOW, 0x1000_0000, 0x7010_0000, u32::MAX - 1] {
            b.last_fault = None;
            let ahead = b.fetch_ahead(pc);
            assert_eq!(b.last_fault, None, "{pc:#x}: fetch_ahead recorded a fault");
            assert_eq!(ahead, b.fetch(pc).ok(), "{pc:#x}");
        }
    }

    /// Whether `f` moved the code version a block at `pc` remembers (`Bus::page_versions`, EX265):
    /// that of the page `pc` was on before.
    fn moves(b: &mut SocBus, pc: u32, f: impl FnOnce(&mut SocBus)) -> bool {
        let i = b.code_page(pc) as usize;
        let v = *b.page_versions().get(i).unwrap_or_else(|| panic!("{pc:#x} has no version"));
        f(b);
        b.page_versions()[i] != v
    }

    /// A sector erase (0x20) or page program (0x02, one word) by SPI1, as `flash_cmd` in
    /// esp-periph's spi_mem tests issues it, through the bus.
    fn spi1_cmd(b: &mut SocBus, cmd: u32, addr: u32, word: Option<u32>) {
        const BASE: u32 = 0x5008_D000;
        let user = 1 << 31 | 1 << 30 | if word.is_some() { 1 << 27 } else { 0 };
        for (o, v) in [(0x34, 0), (0x18, user), (0x1c, 23 << 26), (0x20, 7 << 28 | cmd), (0x04, addr), (0x24, if word.is_some() { 31 } else { 0 }), (0x28, 0)] { b.write32(BASE + o, v).unwrap(); }
        if let Some(w) = word { b.write32(BASE + 0x58, w).unwrap(); }
        b.write32(BASE, 1 << 18).unwrap();
    }

    /// EX265: what moves the code versions and what leaves them alone, for each memory `fetch`
    /// reads and each way it can change: CPU stores through every alias, every DMA path, SPI1 and
    /// the PSRAM controller changing their arrays, the MMUs, loading and a chip reset.
    #[test]
    fn code_versions_move_with_every_write_that_can_change_fetched_code() {
        let mut b = SocBus::new(0x40000, [0; 6], (3, 1));
        b.resize_psram(0x40000);
        let pc = L2MEM_LOW + 0x4_1000;
        assert_eq!(b.code_page(pc), b.code_page(pc + UNCACHED_OFFSET), "both views of L2MEM share a version");
        assert!(moves(&mut b, pc, |b| b.write32(pc + 8, 1).unwrap()), "a store on the page");
        assert!(moves(&mut b, pc, |b| b.write8(pc + UNCACHED_OFFSET + 0xff, 1).unwrap()), "a byte store through the uncached alias");
        assert!(moves(&mut b, pc, |b| b.write16(pc + 0x102, 1).unwrap()), "a store into the first three bytes of the next page");
        assert!(!moves(&mut b, pc, |b| b.write32(pc + 0x104, 1).unwrap()), "a store past them");
        assert!(!moves(&mut b, pc, |b| b.write32(pc - 4, 1).unwrap()), "a store on the page before");
        assert!(moves(&mut b, pc, |b| { b.cur_core = 1; b.write32(pc, 1).unwrap(); b.cur_core = 0; }), "core 1's store");
        assert!(!moves(&mut b, pc, |b| b.write32(0x500c_a000 + 0x24, 1).unwrap()), "a peripheral register");
        for p in [TCM_LOW + 0x100, LP_RAM_LOW + 0x7f00] {
            assert!(moves(&mut b, p, |b| b.write32(p + 4, 1).unwrap()), "{p:#x}: a store");
            assert!(!moves(&mut b, p, |b| b.write32(pc, 1).unwrap()), "{p:#x}: an L2MEM store");
        }
        assert_eq!(b.code_page(ROM_LOW), b.code_page(LP_ROM_LOW));
        assert!(!moves(&mut b, ROM_LOW, |b| { let _ = b.write32(ROM_LOW, 1); }), "a refused ROM store");
        // DMA (the SDMMC IDMAC's and the USB-OTG core's view), into L2MEM through either address
        // and into PSRAM through its MMU; a write that faults part-way versions what it wrote
        b.mmu_psram[0] = MMU_PSRAM_VALID | 1 << 10 | 3;
        b.mmu_psram[1] = MMU_PSRAM_VALID | 1 << 10;
        b.invalidate_code();
        let dma = |b: &mut SocBus, a: u32, n: usize| { use esp_periph::sdmmc::SdmmcMemory; let _ = DmaView { l2mem: &mut b.l2mem, psram: &mut b.psram, mmu: &b.mmu_psram, ver: &mut b.code_ver }.write(a, &vec![0x13; n]); };
        assert!(moves(&mut b, pc, |b| dma(b, pc + UNCACHED_OFFSET + 0x80, 4)), "DMA into L2MEM");
        assert!(!moves(&mut b, pc, |b| dma(b, pc + 0x200, 4)), "DMA elsewhere");
        let ps = PSRAM_LOW + 0xff00;
        assert_eq!(b.code_page(ps), b.code_page(ps + UNCACHED_OFFSET));
        assert!(moves(&mut b, ps, |b| dma(b, PSRAM_LOW + 0xfffe, 4)), "DMA into PSRAM across an MMU page");
        assert!(moves(&mut b, PSRAM_LOW + 0x1_0000, |b| dma(b, PSRAM_LOW + 0xfffe, 4)), "and the next one");
        b.mmu_psram[1] = 0;
        assert!(moves(&mut b, ps, |b| dma(b, ps + 0xfc, 0x200)), "a DMA write cut short by an unmapped page");
        assert!(moves(&mut b, ps, |b| b.write32(ps + 0x10, 1).unwrap()), "a CPU store to PSRAM");
        // the PSRAM MMU: remapping a page moves the versions of the page it showed
        b.write32(PSRAM_MSPI0 + SPI_MMU_ITEM_INDEX, 0).unwrap();
        assert!(!moves(&mut b, ps, |b| b.write32(PSRAM_MSPI0 + SPI_MMU_ITEM_CONTENT, MMU_PSRAM_VALID | 1 << 10 | 3).unwrap()), "the same entry again");
        assert!(moves(&mut b, ps, |b| b.write32(PSRAM_MSPI0 + SPI_MMU_ITEM_CONTENT, MMU_PSRAM_VALID | 1 << 10 | 2).unwrap()), "a new mapping");
        b.write32(PSRAM_MSPI0 + SPI_MMU_ITEM_INDEX, 2).unwrap();
        assert!(!moves(&mut b, ps, |b| b.write32(PSRAM_MSPI0 + SPI_MMU_ITEM_CONTENT, MMU_PSRAM_VALID | 1 << 10 | 2).unwrap()), "another entry");
        // the PSRAM controller writing its array (psram_cmd's 0x8080 sync write)
        assert!(moves(&mut b, ps, |b| { psram_cmd(b, 0x8080, 0x2_ff10, Some(1), 0); }), "a PSRAM controller write");
        assert!(!moves(&mut b, ps, |b| { psram_cmd(b, 0x8080, 0x3_ff10, Some(1), 0); }), "one to another page");
        assert!(!moves(&mut b, ps, |b| { psram_cmd(b, 0x0000, 0x2_ff10, None, 32); }), "a read");
        // the flash window: one version per MMU page, moved by its entry and by SPI1 changing
        // the flash it maps, or the three bytes after it
        b.write32(FLASH_SPI0 + SPI_MMU_ITEM_INDEX, 0).unwrap();
        b.write32(FLASH_SPI0 + SPI_MMU_ITEM_CONTENT, MMU_FLASH_VALID | 1).unwrap();
        b.write32(FLASH_SPI0 + SPI_MMU_ITEM_INDEX, 2).unwrap();
        b.write32(FLASH_SPI0 + SPI_MMU_ITEM_CONTENT, MMU_FLASH_VALID | 3).unwrap();
        let (f0, f2) = (FLASH_LOW + 0x100, FLASH_LOW + 0x2_0100);
        assert_eq!(b.code_page(f0), b.code_page(f0 + UNCACHED_OFFSET));
        assert!(moves(&mut b, f0, |b| spi1_cmd(b, 0x20, 0x1_f000, None)), "an erase of the flash it maps");
        assert!(b.flash[0x1_f000..0x2_0000].iter().all(|&x| x == 0xff));
        assert!(!moves(&mut b, f2, |b| spi1_cmd(b, 0x20, 0x1_f000, None)), "not another page's");
        assert!(moves(&mut b, f0, |b| spi1_cmd(b, 0x02, 0x2_0000, Some(0)), ), "a program of the first bytes after it");
        assert_eq!(b.flash[0x2_0000], 0);
        assert!(!moves(&mut b, f0, |b| spi1_cmd(b, 0x02, 0x2_0004, Some(0))), "past them");
        assert!(moves(&mut b, f2, |b| spi1_cmd(b, 0x02, 0x3_8000, Some(0))), "a program of page 3");
        assert!(!moves(&mut b, f0, |b| spi1_cmd(b, 0x03, 0x1_0000, None)), "a read");
        assert!(!moves(&mut b, f0, |b| spi1_cmd(b, 0x20, 0x0, None)), "an erase of unmapped flash");
        b.write32(FLASH_SPI0 + SPI_MMU_ITEM_INDEX, 0).unwrap();
        assert!(!moves(&mut b, f0, |b| b.write32(FLASH_SPI0 + SPI_MMU_ITEM_CONTENT, MMU_FLASH_VALID | 1).unwrap()), "the same entry again");
        assert!(moves(&mut b, f0, |b| b.write32(FLASH_SPI0 + SPI_MMU_ITEM_CONTENT, MMU_FLASH_VALID | 2).unwrap()), "a flash MMU entry");
        assert!(!moves(&mut b, f2, |b| b.write32(FLASH_SPI0 + SPI_MMU_ITEM_CONTENT, MMU_FLASH_VALID | 1).unwrap()), "another entry");
        assert!(!moves(&mut b, f0, |b| b.write32(pc, 1).unwrap()), "an L2MEM store");
        // from outside the guest
        for p in [pc, TCM_LOW, ROM_LOW, f0, ps] {
            assert!(moves(&mut b, p, |b| b.load_bytes(L2MEM_LOW, &[1]).unwrap()), "{p:#x}: loading");
            assert!(moves(&mut b, p, |b| b.write_flash(0, &[1]).unwrap()), "{p:#x}: writing the flash image");
            assert!(moves(&mut b, p, |b| { esp_soc::SocBus::reboot(b, [0; 6]); b.mmu_flash[0] = MMU_FLASH_VALID | 2; b.mmu_psram[0] = MMU_PSRAM_VALID | 1 << 10 | 3; }), "{p:#x}: a chip reset");
        }
        // a direct boot maps the app's flash segment (here vpage 1 to flash page 1)
        let mut image = vec![0xe9, 1, 0, 0, 0, 0, 0, 0]; image.resize(24, 0);
        image.extend(0x4001_0020u32.to_le_bytes().iter().chain(&4u32.to_le_bytes()).chain(&[0x13, 0, 0, 0]));
        b.write_flash(0x1_0000, &image).unwrap();
        assert!(moves(&mut b, FLASH_LOW + 0x1_0020, |b| { esp_soc::SocBus::boot_app(b, 0x1_0000).unwrap(); }), "a direct boot's flash mapping");
        assert_eq!(b.fetch(FLASH_LOW + 0x1_0020), Ok([0x13, 0, 0, 0]));
        assert_eq!((b.code_page(0x5000_0000), b.code_page(L2MEM_HIGH), b.code_page(PSRAM_LOW + 0x3_0000)), (u32::MAX, u32::MAX, u32::MAX), "no version outside fetchable memory");
        let n = b.page_versions().len();
        b.resize_psram(0x1000);
        assert_eq!(b.page_versions().len(), n, "the versions never shrink");
        assert_eq!(b.code_page(PSRAM_LOW), u32::MAX, "nor give a version to PSRAM that is gone");
    }

    /// The I2S1 AHB-GDMA's and the GP-SPI2 AXI-GDMA's descriptor write-back (OUT_AUTO_WRBACK)
    /// moves the code version of the descriptor's page.
    #[test]
    fn gdma_descriptor_write_back_moves_code_versions() {
        let mut b = SocBus::new(0x1000, [0; 6], (3, 1));
        b.periph.i2s1.write(0x24, 1 << 2);                            // TX_START
        (b.periph.i2s1.tx_conf1, b.periph.i2s1.bytes_per_frame) = (15 << 14, 4);
        let d = 0x4ff4_0000;
        for (o, v) in [(0, 1u32 << 31 | 1 << 30 | 4 << 12 | 4), (4, d + 0x100), (8, 0)] { b.write32(d + o, v).unwrap(); }
        let ch = &mut b.periph.ahb_dma.gdma.out[0];
        (ch.peri_sel, ch.running, ch.desc, ch.conf0) = (4, true, d, 1 << 2);
        assert!(moves(&mut b, d, |b| b.i2s_tx(1, crate::periph::CPU_HZ)), "AHB-GDMA write-back");
        assert_eq!(b.read32(d).unwrap() >> 31, 0, "owner: CPU");
        let d = 0x4ff4_1000;
        for (o, v) in [(0, 1u32 << 31 | 1 << 30 | 4 << 12 | 4), (4, d + 0x100), (8, 0)] { b.write32(d + o, v).unwrap(); }
        let ch = &mut b.periph.axi_dma.gdma.out[0];
        (ch.peri_sel, ch.running, ch.desc, ch.conf0) = (1, true, d, 1 << 2);
        b.periph.spi2.dma_tx_pending = Some(32);
        assert!(moves(&mut b, d, |b| b.spi2_dma_tx()), "AXI-GDMA write-back");
        assert_eq!(b.read32(d).unwrap() >> 31, 0, "owner: CPU");
    }

    /// Self-modifying code on the decoded blocks and their JIT (EX265, EX269): a block core 0
    /// has run (and compiled, where there is a JIT) must not run again once its bytes change,
    /// whether core 0 stores them through the uncached alias, core 1 stores them, or DMA writes
    /// them. `addi a0, zero, k; j .` at `T`, rewritten to another `k` each time.
    #[test]
    fn rewritten_code_runs_new_on_either_core_and_after_dma() {
        use riscv_rv32::{Core, Cpu};
        let addi = |k: u32| k << 20 | 10 << 7 | 0x13;                  // addi a0, zero, k
        let mut b = SocBus::new(0x20000, [0; 6], (3, 1));
        b.irq_dirty = false;   // the machine's interrupt refresh: a pending one ends every run at once
        let (t, p) = (L2MEM_LOW + 0x4_0100, L2MEM_LOW + 0x4_0000);
        for (k, w) in [addi(1), 0x0000_006f].iter().enumerate() { b.write32(t + 4 * k as u32, *w).unwrap(); }
        // lui t0, 0x8ff40 ; sw t1, 0x100(t0) ; j t (the store goes through the uncached alias)
        for (k, w) in [0x8ff4_02b7u32, 0x1062_a023, 0x0f80_006f].iter().enumerate() { b.write32(p + 4 * k as u32, *w).unwrap(); }
        let mut c0 = Cpu::new_esp32p4();
        let mut c1 = Cpu::new_esp32p4(); c1.hartid = 1;
        let run_t = |c: &mut Cpu, b: &mut SocBus| { b.cur_core = 0; c.pc = t; assert_eq!(c.run(b, 1000), (1000, None)); c.x[10] };
        assert_eq!(run_t(&mut c0, &mut b), 1);
        assert!(c0.blocks.builds > 0, "blocks ran");
        let jit = c0.code_cache_stats().unwrap().2 > 0;
        assert_eq!(jit, riscv_rv32::jit::AVAILABLE && std::env::var_os("RV32_JIT").is_none_or(|v| v != "0"), "the loop was compiled where there is a JIT");
        // core 0 rewrites its own code and jumps to it
        c0.x[6] = addi(2); c0.pc = p; c0.run(&mut b, 1000);
        assert_eq!((c0.x[10], c0.pc), (2, t + 4), "core 0's own store");
        // core 1 rewrites it
        b.cur_core = 1; c1.x[6] = addi(3); c1.pc = p; c1.run(&mut b, 3);
        assert_eq!(run_t(&mut c0, &mut b), 3, "core 1's store");
        // DMA rewrites it
        { use esp_periph::sdmmc::SdmmcMemory; DmaView { l2mem: &mut b.l2mem, psram: &mut b.psram, mmu: &b.mmu_psram, ver: &mut b.code_ver }.write(t, &addi(4).to_le_bytes()).unwrap(); }
        assert_eq!(run_t(&mut c0, &mut b), 4, "a DMA write");
        // the flash window: SPI1 programs the instruction's bits away (addi a0, zero, 1 -> 0)
        b.write_flash(0x1_0000, &[addi(1), 0x0000_006f].iter().flat_map(|w| w.to_le_bytes()).collect::<Vec<_>>()).unwrap();
        b.mmu_flash[0] = MMU_FLASH_VALID | 1; b.invalidate_code();
        c0.pc = FLASH_LOW; c0.run(&mut b, 1000);
        assert_eq!(c0.x[10], 1);
        spi1_cmd(&mut b, 0x02, 0x1_0000, Some(addi(0)));
        b.irq_dirty = false;
        c0.pc = FLASH_LOW; c0.run(&mut b, 1000);
        assert_eq!(c0.x[10], 0, "a flash program");
        // PSRAM: its virtual page 0 remapped from physical page 1 to page 2, other code
        b.resize_psram(0x30000);
        for (page, k) in [(1usize, 5u32), (2, 6)] { b.psram[page << 16..][..8].copy_from_slice(&[addi(k), 0x0000_006f].iter().flat_map(|w| w.to_le_bytes()).collect::<Vec<_>>()); }
        b.invalidate_code();
        for (page, k) in [(1, 5), (2, 6)] {
            b.write32(PSRAM_MSPI0 + SPI_MMU_ITEM_CONTENT, MMU_PSRAM_VALID | 1 << 10 | page).unwrap();
            c0.pc = PSRAM_LOW; c0.run(&mut b, 1000);
            assert_eq!(c0.x[10], k, "PSRAM page {page}");
        }
    }

    /// EX265/EX269 on the P4's hardware loops: a loop whose body is a block, inside an outer
    /// loop that gets hot, runs as the interpreter runs it (registers, counts, the loop state),
    /// cut anywhere by the budget.
    #[test]
    fn hardware_loops_run_on_blocks_as_on_the_interpreter() {
        use riscv_rv32::{Core, Cpu};
        // esp.lp.setupi 0, count 200, end = pc + 12 ; addi a0,a0,1 ; addi a1,a1,2 ; addi a2,a2,3 ;
        // addi a3,a3,1 ; j pc
        let prog = [0x0000_502bu32 | 200 << 20 | (12 >> 1) << 15, 0x0015_0513, 0x0025_8593, 0x0036_0613, 0x0016_8693, 0xfedf_f06f];
        let state = |c: &Cpu| (c.pc, c.x, c.insn_count, c.retired_count, c.hwlp_count, c.hwlp_state);
        let mut runs = Vec::new();
        for jit in [true, false] {
            let mut b = SocBus::new(0x1000, [0; 6], (3, 1));
            for (k, w) in prog.iter().enumerate() { b.write32(L2MEM_LOW + 0x100 + 4 * k as u32, *w).unwrap(); }
            b.irq_dirty = false;
            let mut c = Cpu::new_esp32p4_rev3(); c.pc = L2MEM_LOW + 0x100; c.set_hwlp_state(1); c.set_jit(jit);
            let mut trace = Vec::new();
            for budget in (0..400).map(|i| 1 + (i * 37) % 523) { c.run(&mut b, budget); trace.push(state(&c)); }
            assert_eq!(c.blocks.builds > 0, jit);
            runs.push((trace, c.code_cache_stats().unwrap().2));
        }
        assert_eq!(runs[0].0, runs[1].0);
        assert_eq!(runs[0].1 > 0, riscv_rv32::jit::AVAILABLE && std::env::var_os("RV32_JIT").is_none_or(|v| v != "0"), "the outer loop was compiled where there is a JIT");
    }

    #[test]
    fn byte_writes_merge_into_clic_control_words() {
        let mut b = SocBus::new(0x1000, [0; 6], (1, 0));
        let ctrl = 0x2080_1000 + 4 * 20;
        b.write8(ctrl + 1, 1).unwrap();                               // IE, as esprv_intc_int_enable writes it
        b.write8(ctrl + 3, 2 << 5).unwrap();                          // priority 2
        assert_eq!(b.read32(ctrl).unwrap(), 0x40c0_0100);
        assert_eq!(b.read8(ctrl + 3).unwrap(), 0x40);
    }
}

#[cfg(test)]
mod cloud_egress_tests {
    use super::*;
    use esp_soc::net::flash_watch::{FlashWatch, Measurement};

    /// A launcher-style measurement of one P4 region.
    fn measured(flash: &[u8], range: std::ops::Range<usize>) -> Measurement {
        let digest: String = esp_periph::sha::sha256(&flash[range.clone()]).iter().map(|b| format!("{b:02x}")).collect();
        Measurement::parse(&format!("{},{},{}", range.start, range.end - range.start, digest)).unwrap()
    }

    /// The Tab5 P4 and its ESP-Hosted C6 share one grant. On a factory-less C6 with erased
    /// otadata, IDF v5.4.2's bootloader selects ota_0 by erasing and writing the otadata
    /// sector (`set_actual_ota_seq`, components/bootloader_support/src/bootloader_utility.c).
    /// That is boot state, not executable Flash: it must keep the P4's grant. A write into a
    /// measured P4 application slot still withdraws it.
    #[test]
    fn tab5_c6_boot_selection_keeps_the_shared_grant_until_p4_code_changes() {
        let mut p4 = SocBus::new(0x2_0000, [0; 6], (1, 0));
        for (index, byte) in p4.flash[0..0x9000].iter_mut().enumerate() { *byte = index as u8; }
        for (index, byte) in p4.flash[0x10000..0x20000].iter_mut().enumerate() { *byte = index as u8; }
        let regions = vec![measured(&p4.flash, 0..0x9000), measured(&p4.flash, 0x10000..0x20000)];
        p4.flash_egress = Some(FlashWatch::new(regions, &p4.flash, None));
        let grant = p4.flash_egress.as_ref().unwrap().grant();

        let mut c6 = vec![0xff; 0x4_0000];
        for (index, (kind, subtype, start, size)) in [
            (1u8, 2u8, 0x9000u32, 0x1000u32), (1, 0, 0xa000, 0x2000),
            (0, 0x10, 0x10000, 0x10000), (0, 0x11, 0x20000, 0x10000),
        ].into_iter().enumerate() {
            let entry = &mut c6[0x8000 + 32 * index..0x8020 + 32 * index];
            entry[..4].copy_from_slice(&[0xaa, 0x50, kind, subtype]);
            entry[4..8].copy_from_slice(&start.to_le_bytes());
            entry[8..12].copy_from_slice(&size.to_le_bytes());
        }
        let radio = FlashWatch::new(Measurement::hosted_radio(&c6), &c6, Some(grant));

        radio.written(0xa000, 0x1000);   // bootloader erase + ota_seq write
        assert_eq!(p4.flash_egress.as_ref().map(FlashWatch::active), Some(true));
        assert!(radio.active());

        p4.write_flash(0x10000, &[0]).unwrap();
        assert_eq!(p4.flash_egress.as_ref().map(FlashWatch::active), Some(false));
        assert!(!radio.active());
    }
}
