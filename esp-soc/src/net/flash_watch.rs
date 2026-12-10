//! Bind the default egress grant to host-admitted executable Flash.
use std::ops::Range;
use std::sync::{Arc, atomic::{AtomicBool, Ordering}};

#[derive(Clone)]
pub struct Measurement {
    bytes: Range<usize>,
    digest: [u8; 32],
}

impl Measurement {
    /// Trusted launcher argument: decimal physical offset,size and a SHA-256.
    pub fn parse(value: &str) -> Result<Self, String> {
        let invalid = || "expected Flash OFFSET,SIZE,SHA256".to_string();
        let mut fields = value.split(',');
        let start = fields.next().and_then(|v| v.parse::<usize>().ok()).ok_or_else(invalid)?;
        let size = fields.next().and_then(|v| v.parse::<usize>().ok()).ok_or_else(invalid)?;
        let hex = fields.next().ok_or_else(invalid)?;
        if !hex.is_ascii() || hex.len() != 64 || size == 0 || fields.next().is_some() { return Err(invalid()); }
        let mut digest = [0; 32];
        for (index, byte) in digest.iter_mut().enumerate() {
            *byte = u8::from_str_radix(&hex[index * 2..index * 2 + 2], 16).map_err(|_| invalid())?;
        }
        let end = start.checked_add(size).ok_or_else(invalid)?;
        Ok(Self { bytes: start..end, digest })
    }

    fn from_flash(flash: &[u8], bytes: Range<usize>) -> Option<Self> {
        let digest = esp_periph::sha::sha256(flash.get(bytes.clone())?);
        Some(Self { bytes, digest })
    }

    /// The native launcher loads a trusted ESP-Hosted image at the standard
    /// C6 offsets. Protect its executable regions, leaving PHY calibration/NVS writable.
    /// The OTA selection sector is boot state, not code: every application slot below is
    /// measured, so selecting one cannot introduce unmeasured code. A C6 image without a
    /// factory partition starts with erased otadata, and IDF v5.4.2's bootloader then
    /// selects ota_0 by writing that sector (`set_actual_ota_seq`,
    /// components/bootloader_support/src/bootloader_utility.c), as silicon does; treating
    /// that write as a tamper would withdraw the grant on every such boot.
    pub fn hosted_radio(flash: &[u8]) -> Vec<Self> {
        const TABLE: usize = 0x8000;
        const ENTRY: usize = 32;
        // ESP-IDF esp_partition_info_t, components/bootloader_support/include/esp_flash_partitions.h.
        let Some(table) = flash.get(TABLE..TABLE + 0xc00) else { return Vec::new() };
        let Some(boot) = Self::from_flash(flash, 0..TABLE + 4096) else { return Vec::new() };
        let mut regions = vec![boot];
        let mut apps = 0;
        for entry in table.as_chunks::<ENTRY>().0 {
            match u16::from_le_bytes([entry[0], entry[1]]) {
                0xffff | 0xebeb if apps > 0 => return regions,
                0x50aa => {}
                _ => return Vec::new(),
            }
            let kind = entry[2];
            if !matches!(kind, 0 | 2 | 3) { continue; }
            let start = u32::from_le_bytes([entry[4], entry[5], entry[6], entry[7]]) as usize;
            let size = u32::from_le_bytes([entry[8], entry[9], entry[10], entry[11]]) as usize;
            let Some(end) = start.checked_add(size).filter(|_| size > 0) else { return Vec::new() };
            let Some(measurement) = Self::from_flash(flash, start..end) else { return Vec::new() };
            regions.push(measurement);
            apps += usize::from(kind == 0);
        }
        Vec::new()
    }
}

/// A revoked lease stays revoked even when bytes are subsequently restored. A fresh lease
/// goes through official-image admission again. Both chips of ESP-Hosted share this latch.
#[derive(Clone)]
pub struct Grant(Arc<AtomicBool>);

impl Grant {
    pub fn active(&self) -> bool { self.0.load(Ordering::Relaxed) }
    fn revoke(&self) { self.0.store(false, Ordering::Relaxed); }
}

pub struct FlashWatch {
    regions: Vec<Measurement>,
    grant: Grant,
}

impl FlashWatch {
    pub fn new(regions: Vec<Measurement>, flash: &[u8], shared: Option<Grant>) -> Self {
        let grant = shared.unwrap_or_else(|| Grant(Arc::new(AtomicBool::new(true))));
        let watch = Self { regions, grant };
        watch.revalidate(flash);
        watch
    }

    pub fn grant(&self) -> Grant { self.grant.clone() }
    pub fn active(&self) -> bool { self.grant.active() }

    pub fn written(&self, offset: usize, size: usize) {
        let end = offset.saturating_add(size);
        if self.active() && size != 0 && self.regions.iter().any(|m| offset < m.bytes.end && m.bytes.start < end) {
            self.grant.revoke();
        }
    }

    pub fn revalidate(&self, flash: &[u8]) {
        if self.regions.is_empty() || !self.regions.iter().all(|m| {
            flash.get(m.bytes.clone()).is_some_and(|bytes| esp_periph::sha::sha256(bytes) == m.digest)
        }) {
            self.grant.revoke();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hosted_radio_allows_calibration_and_boot_selection_and_protects_slots() {
        let mut flash = vec![0xff; 0x5_0000];
        for (index, (kind, subtype, start, size)) in [
            (1u8, 2u8, 0x9000u32, 0x1000u32), (1, 0, 0xa000, 0x2000),
            (0, 0, 0x10000, 0x10000), (0, 0x10, 0x20000, 0x10000),
        ].into_iter().enumerate() {
            let len = 32;
            let offset = 0x8000 + len * index;
            let entry = &mut flash[offset..offset + len];
            entry[..4].copy_from_slice(&[0xaa, 0x50, kind, subtype]);
            entry[4..8].copy_from_slice(&start.to_le_bytes());
            entry[8..12].copy_from_slice(&size.to_le_bytes());
        }
        let watched = Measurement::hosted_radio(&flash);
        assert_eq!(watched.len(), 3);
        // NVS, PHY and the OTA selection sector are writable; the boot sector and both app
        // slots are executable Flash. An erased-otadata first boot writes 0xa000 as IDF does.
        for (offset, expected) in [(0x9000, true), (0x8000, false), (0xa000, true), (0x20000, false)] {
            let watch = FlashWatch::new(watched.clone(), &flash, None);
            watch.written(offset, 1);
            assert_eq!(watch.active(), expected);
        }
    }

    #[test]
    fn a_bootloaders_ota_selection_keeps_a_shared_grant_until_code_changes() {
        // Tab5: the P4 and its ESP-Hosted C6 share one grant (cli/src/lib.rs run_cosim_on).
        let mut c6 = vec![0xff; 0x4_0000];
        for (index, (kind, subtype, start, size)) in [
            (1u8, 2u8, 0x9000u32, 0x1000u32), (1, 0, 0xa000, 0x2000),
            (0, 0, 0x10000, 0x10000), (0, 0x10, 0x20000, 0x10000),
        ].into_iter().enumerate() {
            let entry = &mut c6[0x8000 + 32 * index..0x8020 + 32 * index];
            entry[..4].copy_from_slice(&[0xaa, 0x50, kind, subtype]);
            entry[4..8].copy_from_slice(&start.to_le_bytes());
            entry[8..12].copy_from_slice(&size.to_le_bytes());
        }
        let flash = [0xff; 16];
        let p4 = FlashWatch::new(vec![Measurement::from_flash(&flash, 0..flash.len()).unwrap()], &flash, None);
        let radio = FlashWatch::new(Measurement::hosted_radio(&c6), &c6, Some(p4.grant()));
        radio.written(0xa000, 0x1000);   // bootloader: erase the sector, write ota_seq
        assert!(p4.active() && radio.active());
        radio.written(0x10000, 1);       // an application slot byte
        assert!(!p4.active() && !radio.active());
    }

    #[test]
    fn measurements_fail_closed_and_hosted_chips_share_revocation() {
        let flash = [0xff; 16];
        let main = FlashWatch::new(vec![Measurement::from_flash(&flash, 0..flash.len()).unwrap()], &flash, None);
        let c6 = FlashWatch::new(vec![Measurement::from_flash(&flash, 0..flash.len()).unwrap()], &flash, Some(main.grant()));
        assert!(main.active() && c6.active());
        c6.revalidate(&flash[..15]);
        assert!(!main.active() && !c6.active());

        let watch = FlashWatch::new(vec![Measurement::from_flash(&flash, 0..flash.len()).unwrap()], &[0xff; 15], None);
        assert!(!watch.active());
        assert!(!FlashWatch::new(vec![], &flash, None).active());
    }
}
