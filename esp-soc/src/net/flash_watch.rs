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

    /// The trusted ESP-Hosted radio image has no guest filesystem.
    pub fn entire_flash(flash: &[u8]) -> Self {
        Self { bytes: 0..flash.len(), digest: esp_periph::sha::sha256(flash) }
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
    fn measurements_fail_closed_and_hosted_chips_share_revocation() {
        let flash = [0xff; 16];
        let main = FlashWatch::new(vec![Measurement::entire_flash(&flash)], &flash, None);
        let c6 = FlashWatch::new(vec![Measurement::entire_flash(&flash)], &flash, Some(main.grant()));
        assert!(main.active() && c6.active());
        c6.revalidate(&flash[..15]);
        assert!(!main.active() && !c6.active());

        let watch = FlashWatch::new(vec![Measurement::entire_flash(&flash)], &[0xff; 15], None);
        assert!(!watch.active());
        assert!(!FlashWatch::new(vec![], &flash, None).active());
    }
}
