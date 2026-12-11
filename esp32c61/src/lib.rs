//! ESP32-C61, a single RV32IMAC core with standard CLIC CSRs.
pub mod board;
mod bus;
mod periph;
mod rf_startup;
mod wifi;

pub use bus::SocBus;
use esp_soc::Soc;
use riscv_rv32::{exec::{CLIC_EXT_OFFSET, CLIC_IRQ_LEVEL_SHIFT, CLIC_IRQ_SHV}, Cpu};

pub struct C61;
pub type Machine = esp_soc::Machine<C61>;

pub fn corematrix(mac: [u8; 6], flash_bytes: usize, psram_bytes: usize) -> Machine {
    let mut m = machine(mac, flash_bytes, psram_bytes);
    m.bus.attach_board(Box::new(board::CoreMatrix::new()));
    m
}

pub fn machine(mac: [u8; 6], flash_bytes: usize, psram_bytes: usize) -> Machine {
    Machine::new(mac, SocBus::new(mac, flash_bytes, psram_bytes))
}

impl Soc for C61 {
    type Core = Cpu;
    type Bus = SocBus;
    const NAME: &'static str = "esp32c61";
    const ROM_ELF: &'static str = "esp32c61_rev100_rom.elf";
    const CPU_HZ: u64 = 160_000_000;
    const CORES: usize = 1;
    const IDLE_CHUNK: u64 = 64;
    const ROM_DATA_TABLE: &'static [&'static str] = &["_data_table_start"];
    const ROM_DATA_TABLE_END: &'static [&'static str] = &["_data_table_end"];
    const ROM_DATA_TABLE_STRIDE: u32 = 12;
    const ROM_UNWIND_AT_ZERO: bool = true;

    fn new_core(_: usize) -> Cpu {
        // IDF v5.5.5 riscv/include/esp_private/interrupt_clic.h: standard MTVT and MINTTHRESH.
        let mut c = Cpu::new_rv32imac();
        c.clic = true;
        c.clic_std = true;
        c.user_counters = true;
        c.pc = bus::ROM.start;
        c
    }

    fn reset_core(c: &mut Cpu, _: usize) {
        c.reset();
        c.pc = bus::ROM.start;
    }

    fn boot_core(c: &mut Cpu, entry: u32) {
        c.reset();
        c.pc = entry;
        c.x[2] = 0x4084_ea70; // SOC_ROM_STACK_START, IDF v5.5.5 soc/esp32c61/include/soc/soc.h
    }

    fn irqs(bus: &SocBus, out: &mut [Option<u32>]) {
        let clic = &bus.periph.clic;
        out[0] = clic.candidate().filter(|&(id, _)| id >= CLIC_EXT_OFFSET as usize).map(|(id, level)| {
            (id as u32 - CLIC_EXT_OFFSET) | level << CLIC_IRQ_LEVEL_SHIFT | if clic.vectored(id) { CLIC_IRQ_SHV } else { 0 }
        });
    }

    fn interrupt_taken(bus: &mut SocBus, _: usize, line: u32) {
        bus.periph.clic.taken((line + CLIC_EXT_OFFSET) as usize);
        bus.irq_dirty = true;
    }

    fn check_image(image: &[u8]) -> Result<(), String> {
        let Some(h) = image.get(..24) else { return Ok(()) };
        if h[0] != 0xe9 { return Ok(()); }
        let word = |i| u16::from_le_bytes([h[i], h[i + 1]]);
        if word(12) != 20 { return Err("requires an ESP32-C61 image (chip ID 20)".into()); }
        let min = word(15);
        let max = word(17);
        if min > 100 || (max != 0 && max != u16::MAX && max < 100) {
            return Err(format!("requires chip revision {min}..={max}; the rev100 ROM models v1.0"));
        }
        Ok(())
    }
}
