//! Register map and interrupt wiring from ESP-IDF v5.5.5 components/soc/esp32c61.
use esp_periph::{clic::ClicCore, i2c::I2c, uart::{Uart, UartLayout}, Device, Efuse, Gpio, GpSpi, Misc, RegRam, Regi2c, Rng, Sha, SpiMem, Systimer, TimerGroup, UsbSerialJtag};
use crate::{wifi, Soc, C61};

pub(crate) const CLIC: u32 = 0x2080_0000;
pub(crate) const SPI0: u32 = 0x6000_2000;
pub(crate) const SPI1: u32 = 0x6000_3000;
pub(crate) const GPSPI2: u32 = 0x6008_1000;
const HP_I2C: u32 = 0x6000_4000;
const INTC: u32 = 0x6001_0000;
const IO_MUX: u32 = 0x6009_0000;
const GPIO: u32 = 0x6009_1000;
const INTPRI: u32 = 0x600c_5000;
const PCR: u32 = 0x6009_6000;
const LP_CLKRST: u32 = 0x600b_0400;
const EFUSE: u32 = 0x600b_4800;
const ANA: u32 = 0x600a_f800;
const SHA: u32 = 0x6008_9000;
const CACHE: u32 = 0x600c_8000;
const USB: u32 = 0x6000_f000;
const SYSTIMER: u32 = 0x6000_a000;
const TIMG0: u32 = 0x6000_8000;
const TIMG1: u32 = 0x6000_9000;
const UART: [u32; 3] = [0x6000_0000, 0x6000_1000, 0x6000_6000];
const IRQ_SOURCES: usize = 66;

// C61 relocates the shared GPIO latch, input, pin and matrix registers
// (gpio_reg.h) while preserving the enable, edge and write-one semantics.
fn gpio_offset(off: u32) -> Option<u32> {
    Some(match off {
        0 => 0x38,
        0x04..=0x18 => off,
        0x34..=0x48 => off - 0x14,
        0x64..=0x68 => off - 0x28,
        0x74..=0x7c | 0x80..=0x88 => off - 0x30,
        0xd4..=0x148 => off - 0x60,
        0x2d4..=0x6d0 => off - 0x180,
        0xad4..=0xb48 => off - 0x580,
        _ => return None,
    })
}

pub(crate) struct Peripherals {
    pub clic: ClicCore,
    map: [u8; IRQ_SOURCES],
    pending: u128,
    pub spi: [SpiMem; 2],
    pub spi2: GpSpi,
    pub gpio: Gpio,
    pub hp_i2c: I2c,
    pub usb: UsbSerialJtag,
    pub uart: [Uart; 3],
    pub efuse: Efuse,
    pub misc: Misc,
    pub reset: Option<u32>,
    pub reset_cause: u32,
    pub wifi: wifi::WifiMac,
    systimer: Systimer,
    timg: [TimerGroup; 2],
    pub mux: RegRam,
    pcr: RegRam,
    lp_clkrst: RegRam,
    cache: RegRam,
    from_cpu: [bool; 4],
    rng: Rng,
    sha: Sha,
    ana: Regi2c,
    ana_regs: RegRam,
}

impl Peripherals {
    pub fn new(mac: [u8; 6], flash_bytes: usize, psram_bytes: usize) -> Self {
        let mut efuse = Efuse::new(mac);
        // EFUSE_BLK1 bits 64..95: v1.0 wafer, block v0.1. MAC uses its own 48 bits.
        efuse.write(0x48, u16::from_be_bytes([mac[0], mac[1]]) as u32);
        efuse.write(0x4c, (1 << 4) | (1 << 8));
        efuse.write(0x6c, 0);
        // HR8: external serial Flash, high-temperature grade, 8 MiB PSRAM in package.
        // EFUSE_BLK1.PSRAM_CAP[85:83] and TEMP[89:88]; esptool C61 package decoding.
        let psram_code = match psram_bytes { 0x800000 => 2, 0x200000 => 1, _ => 0 };
        efuse.write(0x4c, efuse.read(0x4c) | psram_code << 19 | 1 << 24);
        let mut pcr = RegRam::new();
        // SYSCLK_CONF: 40 MHz crystal and fixed divide-by-three PLL branch.
        pcr.write(0xe8, 40 << 24 | 2 << 8);
        let mut gpio = Gpio::with_pins(30);
        gpio.strap = 0x1c; // GPIO strap readback for normal SPI boot
        Self {
            clic: ClicCore::default(), map: [0; IRQ_SOURCES], pending: 0,
            spi: std::array::from_fn(|i| {
                let mut spi = SpiMem::new(i == 1);
                spi.jedec = esp_periph::spi_mem::flash_jedec(false, flash_bytes);
                spi.has_psram = psram_bytes != 0;
                spi
            }),
            spi2: GpSpi::new(), gpio, hp_i2c: I2c::new(), usb: UsbSerialJtag::new(C61::CPU_HZ),
            // C61 has no UART time source yet. Keep its immediate receive interrupt.
            uart: std::array::from_fn(|_| Uart::new(UartLayout { rx_tout: None, ..UartLayout::C6 })),
            efuse, misc: Misc::new(), reset: None, reset_cause: 1, wifi: wifi::WifiMac::default(),
            systimer: Systimer::new(), timg: std::array::from_fn(|_| TimerGroup::new()),
            mux: RegRam::new(), pcr, lp_clkrst: RegRam::new(), cache: RegRam::new(),
            from_cpu: [false; 4], rng: Rng::default(), sha: Sha::new(),
            ana: Regi2c::default(), ana_regs: RegRam::new(),
        }
    }

    pub fn irq_sources_of(&self, line: u32) -> Vec<usize> {
        self.map.iter().enumerate().filter_map(|(i, &mapped)| (u32::from(mapped) == line + esp_periph::clic::CLIC_EXT_OFFSET).then_some(i)).collect()
    }

    pub fn affects_irq(&self, addr: u32) -> bool {
        matches!(addr & !0xfff, CLIC | 0x2080_1000 | INTC | INTPRI | GPIO | USB | SYSTIMER | TIMG0 | TIMG1 | HP_I2C | GPSPI2)
            || UART.contains(&(addr & !0xfff))
    }

    pub fn refresh(&mut self) {
        // interrupts.h, periph_interrupt_t.
        let mut bits = u128::from(self.gpio.irq()) << 27 | u128::from(self.usb.irq()) << 44 | u128::from(self.hp_i2c.irq()) << 45;
        bits |= u128::from(self.wifi.irq()) << wifi::SOURCE;
        for (i, &active) in self.from_cpu.iter().enumerate() { bits |= u128::from(active) << (19 + i); }
        for i in 0..3 {
            bits |= u128::from(self.uart[i].irq()) << (40 + i);
            bits |= u128::from(self.systimer.irq(i)) << (52 + i);
        }
        for (i, timer) in self.timg.iter().enumerate() { bits |= u128::from(timer.int_ena & timer.int_raw & 3) << (46 + 3 * i); }
        bits |= u128::from(self.spi2.irq()) << 62;
        self.pending = bits;
        let mut lines = 0;
        while bits != 0 {
            let source = bits.trailing_zeros() as usize;
            let line = self.map[source];
            // The ROM adds 16 to the CPU line before writing the matrix.
            if (16..48).contains(&line) { lines |= 1 << line; }
            bits &= bits - 1;
        }
        self.clic.set_input(lines);
    }

    pub fn tick(&mut self, before: u64, after: u64) {
        self.usb.tick(after - before);
        self.systimer.tick(after / 10 - before / 10); // 40 MHz XTAL / 2.5
        Device::tick(&mut self.hp_i2c, after - before);
        for timer in &mut self.timg { timer.tick(after / 2 - before / 2); }
    }

    pub fn read(&mut self, addr: u32) -> u32 {
        let off = addr & 0xfff;
        let block = addr & !0xfff;
        match block {
            CLIC | 0x2080_1000 => self.clic.read(addr - CLIC),
            SPI0 if off == 0x178 => self.spi[0].read(off) | 0xfc00_0000, // AXI FIFOs idle
            SPI0 | SPI1 => self.spi[usize::from(block == SPI1)].read(off),
            HP_I2C => self.hp_i2c.read(off),
            GPSPI2 => self.spi2.read(off),
            GPIO => gpio_offset(off).map_or(0, |o| self.gpio.read(o)),
            IO_MUX => self.mux.read(off + 4),
            USB => self.usb.read(off),
            SYSTIMER => self.systimer.read(off),
            TIMG0 | TIMG1 => self.timg[usize::from(block == TIMG1)].read(off),
            INTPRI if (0x90..=0x9c).contains(&off) => self.from_cpu[((off - 0x90) / 4) as usize] as u32,
            INTC if off < 4 * IRQ_SOURCES as u32 => u32::from(self.map[(off / 4) as usize]),
            INTC if (0x200..0x210).contains(&off) => (self.pending >> ((off - 0x200) * 8)) as u32,
            SHA => self.sha.read(off),
            CACHE => {
                let v = self.cache.read(off);
                match off {
                    0x28 => (v & !(1 << 18)) | (v & (1 << 16)) << 2,
                    0x84 => v | (1 << 2),
                    0x94 => v | (1 << 4),
                    0xd4 | 0x130 => v | (1 << 1),
                    _ => v,
                }
            }
            PCR => {
                let ready = match off {
                    0x00 | 0x0c | 0x18 | 0x34 | 0x58 | 0x80 | 0x84 | 0x94 | 0xa0 | 0xac | 0xbc => 1 << 2,
                    0x24 => 1 << 3,
                    0x40 | 0x4c => 7 << 2,
                    0x60 => 3 << 2,
                    _ => 0,
                };
                let v = self.pcr.read(off);
                (v & !ready) | if v & 2 == 0 { ready } else { 0 }
            }
            _ if (EFUSE..EFUSE + 0x400).contains(&addr) => self.efuse.read(addr - EFUSE),
            _ if (LP_CLKRST..LP_CLKRST + 0x400).contains(&addr) => {
                if addr - LP_CLKRST == 0x10 { self.reset_cause } else { self.lp_clkrst.read(addr - LP_CLKRST) }
            }
            _ if (ANA..ANA + 0x400).contains(&addr) => {
                let o = addr - ANA;
                let v = self.ana_regs.read(o);
                match o {
                    0 | 4 => self.ana.read(0, v, |_| &0),
                    // The software starts BBPLL calibration via ANA_CONF0 bit 3.
                    // In this fixed-clock model it finishes synchronously.
                    0x18 => v & 0x00ff_ffff | (v & 8) << 21,
                    _ => v,
                }
            }
            _ if matches!(addr, 0x600b_2808 | 0x600b_2828) => esp_periph::Device::read(&mut self.rng, 0),
            _ => UART.iter().position(|&base| base == block).map_or_else(
                || self.misc.generic.get(&block).map_or(0, |r| r.read(off)),
                |i| self.uart[i].read(off),
            ),
        }
    }

    pub fn write(&mut self, addr: u32, v: u32, lanes: u32) {
        let off = addr & 0xfff;
        let block = addr & !0xfff;
        match block {
            CLIC | 0x2080_1000 => self.clic.write(addr - CLIC, v, lanes),
            GPSPI2 => self.spi2.write(off, v),
            HP_I2C => {
                let routes = super::bus::PINS.routes(&self.gpio, &self.mux);
                self.hp_i2c.set_pins(routes.i2c_pin(47).zip(routes.i2c_pin(46)));
                self.hp_i2c.set_external_clock_config(Some(self.pcr.read(0x30)));
                self.hp_i2c.write(off, v);
            }
            GPIO => { if let Some(o) = gpio_offset(off) { self.gpio.write(o, v); } }
            IO_MUX => {
                // C61 IO_MUX_GPIO0 is at offset zero; PinRoutes consumes a pad array at +4.
                self.mux.write(off + 4, v);
                if off < 120 { self.gpio.set_pad((off / 4) as u8, v); }
            }
            USB => self.usb.write(off, v),
            SYSTIMER => self.systimer.write(off, v),
            TIMG0 | TIMG1 => self.timg[usize::from(block == TIMG1)].write(off, v),
            INTPRI if (0x90..=0x9c).contains(&off) => self.from_cpu[((off - 0x90) / 4) as usize] = v & 1 != 0,
            INTC if off < 4 * IRQ_SOURCES as u32 => self.map[(off / 4) as usize] = (v & 0x3f) as u8,
            SHA => self.sha.write(off, v),
            CACHE => self.cache.write(off, match off { 0x84 => v & !3, 0x94 => v & !15, _ => v }),
            PCR => {
                let v = match off { 0xe8 => (v & 0x00ff_ffff) | 40 << 24, 0x120 => 0, _ => v };
                self.pcr.write(off, v);
            }
            _ if (EFUSE..EFUSE + 0x400).contains(&addr) => {},
            _ if (ANA..ANA + 0x400).contains(&addr) => {
                let o = addr - ANA;
                if matches!(o, 0 | 4) { self.ana.write(0, v); }
                self.ana_regs.write(o, v);
            }
            _ if addr == 0x600b_1034 && v >> 31 != 0 => self.reset = Some(3), // LP_AON_HPSYS_SW_RESET
            _ if addr == 0x600b_1038 && v & (1 << 28) != 0 => self.reset = Some(12), // LP_AON_CPU_CORE0_SW_RESET
            _ if (LP_CLKRST..LP_CLKRST + 0x400).contains(&addr) => self.lp_clkrst.write(addr - LP_CLKRST, v),
            _ => {
                if let Some(i) = UART.iter().position(|&base| base == block) { self.uart[i].write(off, v); }
                else { self.misc.generic.entry(block).or_default().write(off, v); }
            }
        }
    }
}
