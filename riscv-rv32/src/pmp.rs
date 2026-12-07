//! Physical memory protection for the ESP32-P4 HP cores.

use crate::bus::{Bus, Fault};

pub(crate) const READ: u8 = 1;
pub(crate) const WRITE: u8 = 2;
pub(crate) const EXECUTE: u8 = 4;

const MODE: u8 = 0x18;
const TOR: u8 = 0x08;
const NA4: u8 = 0x10;
const NAPOT: u8 = 0x18;
const LOCK: u8 = 0x80;
const XL: u8 = 0x20;
// ESP32-P4 TRM §2.10.1: 128-byte regions, with pmpaddr expressed in 4-byte words.
const GRAIN_MASK: u32 = 31;

#[derive(Clone, Copy, Default)]
pub(crate) struct Pmp {
    configs: [u8; 32],
    addresses: [u32; 32],
    enabled: u32,
}

impl Pmp {
    pub fn read(&self, csr: u32) -> u32 {
        if csr >= 0x3b0 {
            let index = (csr - 0x3b0) as usize;
            let addr = self.addresses[index];
            return if self.configs[index] & MODE == NAPOT {
                addr | (GRAIN_MASK >> 1)
            } else {
                addr & !GRAIN_MASK
            };
        }
        let index = (csr - 0x3a0) as usize * 4;
        u32::from_le_bytes(self.configs[index..index + 4].try_into().unwrap())
    }

    pub fn write(&mut self, csr: u32, value: u32, rev3: bool) {
        if csr >= 0x3b0 {
            let index = (csr - 0x3b0) as usize;
            let next_locks_tor = self.configs.get(index + 1).is_some_and(|cfg| cfg & (LOCK | MODE) == (LOCK | TOR));
            if self.configs[index] & (LOCK | XL) == 0 && !next_locks_tor {
                self.addresses[index] = value;
            }
        } else {
            let base = (csr - 0x3a0) as usize * 4;
            for (offset, new) in value.to_le_bytes().into_iter().enumerate() {
                let index = base + offset;
                let cfg = &mut self.configs[index];
                if *cfg & (LOCK | XL) != 0 {
                    continue;
                }

                let supported_locks = if rev3 { LOCK | XL } else { LOCK };
                let mut new = new & (supported_locks | MODE | 7);
                // A=NA4 is unsupported on both P4 revisions. Retain the previous legal mode.
                if new & MODE == NA4 {
                    new = (new & !MODE) | (*cfg & MODE);
                }
                if new & 3 == 2 {
                    new &= !2; // Reserved R=0, W=1 encoding.
                }
                *cfg = new;
                let bit = 1 << index;
                self.enabled = (self.enabled & !bit) | (u32::from(new & MODE != 0) << index);
            }
        }
    }

    pub fn has_active_rules(&self) -> bool {
        self.enabled != 0
    }

    pub fn allows(&self, addr: u32, len: u64, permission: u8, user: bool) -> bool {
        let start = u64::from(addr);
        let end = start + len;
        let mut enabled = self.enabled;
        while enabled != 0 {
            let index = enabled.trailing_zeros() as usize;
            enabled &= enabled - 1;
            let cfg = self.configs[index];
            let encoded = self.addresses[index];
            let (lo, hi) = if cfg & MODE == TOR {
                let previous = index.checked_sub(1).map_or(0, |i| self.addresses[i]);
                (u64::from(previous & !GRAIN_MASK) << 2, u64::from(encoded & !GRAIN_MASK) << 2)
            } else {
                let encoded = encoded | (GRAIN_MASK >> 1);
                let size = 1u64 << (encoded.trailing_ones() + 3);
                let base = (u64::from(encoded) << 2) & !(size - 1);
                (base, base + size)
            };
            if lo < hi && start < hi && end > lo {
                return start >= lo && end <= hi
                    && ((!user && cfg & LOCK == 0) || cfg & permission == permission);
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
            if !self.pmp.allows(addr, $len, READ, self.user) { return Err(Fault::Unmapped); }
            self.bus.$read(addr)
        }
        fn $write(&mut self, addr: u32, value: $ty) -> Result<(), Fault> {
            if !self.pmp.allows(addr, $len, WRITE, self.user) { return Err(Fault::Unmapped); }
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
