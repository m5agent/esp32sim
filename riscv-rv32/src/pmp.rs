//! Physical memory protection for the ESP32-P4 HP cores.

use crate::bus::{Bus, Fault};
use crate::state::Cpu;

pub(crate) const READ: u8 = 1;
pub(crate) const WRITE: u8 = 2;
pub(crate) const EXECUTE: u8 = 4;

const MODE: u8 = 0x18;
const TOR: u8 = 0x08;
const NA4: u8 = 0x10;
const NAPOT: u8 = 0x18;
const LOCK: u8 = 0x80;
const XL: u8 = 0x20;
const RWX: u8 = READ | WRITE | EXECUTE;
// ESP32-P4 TRM §2.10.1: 128-byte regions, with pmpaddr expressed in 4-byte words.
const GRAIN_MASK: u32 = 31;

#[derive(Default)]
pub(crate) struct Pmp {
    configs: [u8; 32],
    addresses: [u32; 32],
    enabled: u32,
    bounds: [(u64, u64); 32],
    machine_restricted: Option<(u64, u64)>,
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
            }
        }
        // A write to pmpaddr can also change the lower bound of the next TOR entry.
        // Rebuild in CSR order so the access scan preserves first-overlap priority.
        self.enabled = 0;
        self.machine_restricted = None;
        for (index, &cfg) in self.configs.iter().enumerate() {
            if cfg & MODE == 0 { continue; }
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
            if lo >= hi { continue; }
            self.bounds[index] = (lo, hi);
            self.enabled |= 1 << index;
            if cfg & LOCK != 0 && cfg & RWX != RWX {
                self.machine_restricted = Some(match self.machine_restricted {
                    Some((start, end)) => (lo.min(start), hi.max(end)),
                    None => (lo, hi),
                });
            }
        }
    }

    pub fn has_active_rules(&self) -> bool {
        self.enabled != 0
    }

    #[inline]
    pub fn allows(&self, addr: u32, len: u64, permission: u8, user: bool) -> bool {
        if self.enabled == 0 { return !user; }
        let start = u64::from(addr);
        let end = start + len;
        // A single grain cannot partially overlap a region, even if an unlocked
        // entry has priority. Larger accesses still need the first-overlap check.
        if !user && (start ^ (end - 1)) < u64::from((GRAIN_MASK + 1) << 2)
            && self.machine_restricted.is_none_or(|(lo, hi)| end <= lo || start >= hi)
        {
            return true;
        }
        let mut enabled = self.enabled;
        while enabled != 0 {
            let index = enabled.trailing_zeros() as usize;
            enabled &= enabled - 1;
            let (lo, hi) = self.bounds[index];
            if start < hi && end > lo {
                let cfg = self.configs[index];
                return start >= lo && end <= hi
                    && ((!user && cfg & LOCK == 0) || cfg & permission == permission);
            }
        }
        !user
    }
}

/// Borrow the current PMP only for the data access, before the instruction can
/// mutate or trap the CPU. No copy is needed on the interpreter or JIT path.
pub(crate) struct ProtectedBus<'cpu, 'bus, B, const PMP: bool = true> {
    cpu: &'cpu Cpu,
    bus: &'bus mut B,
}

macro_rules! access {
    ($read:ident, $write:ident, $ty:ty, $len:literal) => {
        #[inline]
        pub fn $read(&mut self, addr: u32) -> Result<$ty, Fault> {
            if PMP && !self.cpu.data_access_allowed(addr, $len, READ) { return Err(Fault::Unmapped); }
            self.bus.$read(addr)
        }
        #[inline]
        pub fn $write(&mut self, addr: u32, value: $ty) -> Result<(), Fault> {
            if PMP && !self.cpu.data_access_allowed(addr, $len, WRITE) { return Err(Fault::Unmapped); }
            self.bus.$write(addr, value)
        }
    };
}

impl<'cpu, 'bus, B: Bus, const PMP: bool> ProtectedBus<'cpu, 'bus, B, PMP> {
    #[inline]
    pub fn new(cpu: &'cpu Cpu, bus: &'bus mut B) -> Self { Self { cpu, bus } }

    access!(read8, write8, u8, 1);
    access!(read16, write16, u16, 2);
    access!(read32, write32, u32, 4);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cached_bounds_keep_tor_updates_and_first_overlap() {
        let mut pmp = Pmp::default();
        pmp.write(0x3b0, 0x1000 >> 2, false);
        pmp.write(0x3b1, 0x1100 >> 2, false);
        pmp.write(0x3b2, (0x1000 >> 2) | 63, false); // 512-byte NAPOT.
        pmp.write(0x3a0, (u32::from(TOR | READ) << 8) | (u32::from(NAPOT | LOCK) << 16), false);

        assert!(pmp.allows(0x1080, 4, WRITE, false)); // First match is unlocked.
        assert!(!pmp.allows(0x1080, 4, WRITE, true));
        assert!(!pmp.allows(0x1100, 4, READ, false)); // Locked NAPOT denies.
        assert!(!pmp.allows(0x10fe, 4, READ, false)); // Partial first overlap.
        assert!(pmp.allows(0x1200, 4, READ, false)); // Outside both entries.

        // pmpaddr0 is OFF, but it supplies the lower bound for entry 1.
        pmp.write(0x3b0, 0x1080 >> 2, false);
        assert!(!pmp.allows(0x1000, 4, READ, false));
        assert!(pmp.allows(0x1080, 4, READ, true));

        // Even with no locked denial, a straddling access can partially match.
        let mut pmp = Pmp::default();
        pmp.write(0x3b0, 0x1080 >> 2, false);
        pmp.write(0x3a0, u32::from(TOR | RWX), false);
        assert!(pmp.allows(0x107c, 4, READ, false));
        assert!(!pmp.allows(0x107e, 4, READ, false));
    }
}
