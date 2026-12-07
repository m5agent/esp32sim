//! Physical memory protection for the ESP32-P4 HP cores.

use crate::bus::{Bus, Fault};

#[derive(Clone, Copy, Default)]
pub(crate) struct Pmp {
    configs: [u8; 16],
    addresses: [u32; 16],
    locked: bool,
}

impl Pmp {
    pub fn read(&self, csr: u32) -> u32 {
        if csr >= 0x3b0 {
            return self.addresses[(csr - 0x3b0) as usize];
        }
        let index = (csr - 0x3a0) as usize * 4;
        u32::from_le_bytes(self.configs[index..index + 4].try_into().unwrap())
    }

    pub fn write(&mut self, csr: u32, value: u32) {
        if csr >= 0x3b0 {
            let index = (csr - 0x3b0) as usize;
            let next_locks_tor = self.configs.get(index + 1).is_some_and(|cfg| cfg & 0x98 == 0x88);
            if self.configs[index] & 0x80 == 0 && !next_locks_tor {
                self.addresses[index] = value;
            }
        } else {
            let index = (csr - 0x3a0) as usize * 4;
            for (cfg, new) in self.configs[index..index + 4].iter_mut().zip(value.to_le_bytes()) {
                if *cfg & 0x80 == 0 {
                    *cfg = new & 0x9f;
                    self.locked |= new & 0x80 != 0;
                }
            }
        }
    }

    pub fn has_locked_rules(&self) -> bool { self.locked }

    pub fn allows(&self, addr: u32, len: u64, permission: u8, user: bool) -> bool {
        if !user && !self.locked { return true; }
        let start = u64::from(addr);
        let end = start + len;
        let mut previous_top = 0;
        for (&cfg, &encoded) in self.configs.iter().zip(&self.addresses) {
            let top = u64::from(encoded) << 2;
            let (lo, hi) = match (cfg >> 3) & 3 {
                0 => (0, 0),
                1 => (previous_top, top),
                2 => (top, top + 4),
                _ => {
                    let size = 1u64 << (encoded.trailing_ones() + 3);
                    let base = top & !(size - 1);
                    (base, base + size)
                }
            };
            previous_top = top;
            if lo < hi && start < hi && end > lo {
                return start >= lo && end <= hi && ((!user && cfg & 0x80 == 0) || cfg & permission == permission);
            }
        }
        !user
    }
}

pub(crate) struct ProtectedBus<'a, B> {
    pub bus: &'a mut B,
    pub pmp: Pmp,
    pub user: bool,
}

macro_rules! access {
    ($read:ident, $write:ident, $ty:ty, $len:literal) => {
        fn $read(&mut self, addr: u32) -> Result<$ty, Fault> {
            if !self.pmp.allows(addr, $len, 1, self.user) { return Err(Fault::Unmapped); }
            self.bus.$read(addr)
        }
        fn $write(&mut self, addr: u32, value: $ty) -> Result<(), Fault> {
            if !self.pmp.allows(addr, $len, 2, self.user) { return Err(Fault::Unmapped); }
            self.bus.$write(addr, value)
        }
    };
}

impl<B: Bus> Bus for ProtectedBus<'_, B> {
    access!(read8, write8, u8, 1);
    access!(read16, write16, u16, 2);
    access!(read32, write32, u32, 4);

    fn fetch(&mut self, pc: u32) -> Result<[u8; 4], Fault> { self.bus.fetch(pc) }
    fn note_code_page(&mut self, page: u32) { self.bus.note_code_page(page); }
    fn reserve(&mut self, addr: u32) { self.bus.reserve(addr); }
    fn reservation_held(&mut self, addr: u32) -> bool { self.bus.reservation_held(addr) }
    fn defer_access(&mut self, addr: u32) -> bool { self.bus.defer_access(addr) }
    fn defer_armed(&self) -> bool { self.bus.defer_armed() }
}
