//! Bounded DNS associations and TCP admission decisions for the private service channel.
use super::tls_sni;
use crate::json::Json;
use std::collections::VecDeque;
use std::net::Ipv4Addr;
use std::time::{Duration, Instant};

const SAMPLES_PER_DECISION: u64 = 32;
const DNS_ASSOCIATIONS: usize = 64;
const DNS_NAMES_PER_DECISION: usize = 4;
pub(super) const DNS_TTL_SECONDS: u32 = 60;

#[derive(Clone, Copy)]
pub(crate) enum Decision {
    Allowed,
    SniMatched,
    SniCapacity,
    SniDenied(tls_sni::Denial),
    TupleNotAllowlisted,
    Restricted,
    FlashRevoked,
}

impl Decision {
    fn reason(self) -> &'static str {
        match self {
            Self::Allowed => "allowlisted_tuple",
            Self::SniMatched => "allowlisted_sni",
            Self::SniCapacity => "sni_capacity",
            Self::SniDenied(reason) => reason.reason(),
            Self::TupleNotAllowlisted => "tuple_not_allowlisted",
            Self::Restricted => "restricted_network",
            Self::FlashRevoked => "executable_flash_modified",
        }
    }
}

#[derive(Default)]
pub(crate) struct EgressAudit {
    dns: VecDeque<([u8; 4], String, u64)>,
    pending: Vec<Json>,
    counts: [u64; 2],
    reported: [u64; 2],
    last_report: Option<Instant>,
    pub(super) revoked: bool,
}

impl EgressAudit {
    pub(super) fn remember_dns(&mut self, name: &str, addresses: &[[u8; 4]], now_us: u64) {
        if name.len() > 253 || !name.contains('.') { return; }
        let name = name.to_ascii_lowercase();
        let until = now_us.saturating_add(u64::from(DNS_TTL_SECONDS) * 1_000_000);
        for &address in addresses {
            self.dns.retain(|(ip, old, _)| *ip != address || old != &name);
            if self.dns.len() == DNS_ASSOCIATIONS { self.dns.pop_front(); }
            self.dns.push_back((address, name.clone(), until));
        }
    }

    pub(super) fn reset_dns(&mut self) { self.dns.clear(); }

    pub(crate) fn record(&mut self, now_us: u64, address: [u8; 4], port: u16, decision: Decision) {
        let denied = !matches!(decision, Decision::Allowed | Decision::SniMatched);
        let count = &mut self.counts[usize::from(denied)];
        *count = count.saturating_add(1);
        if *count > SAMPLES_PER_DECISION { return; }
        let names = self.dns.iter().rev().filter(|(ip, _, until)| *ip == address && now_us < *until)
            .take(DNS_NAMES_PER_DECISION).map(|(_, name, _)| Json::Str(name.clone())).collect();
        let mut fields = [
            ("guest_us", Json::counter(now_us)),
            ("dest_ip", Json::Str(Ipv4Addr::from(address).to_string())),
            ("dest_port", Json::Int(port.into())),
            ("dns_names", Json::Arr(names)),
            ("decision", Json::Str(if denied { "denied" } else { "allowed" }.into())),
            ("reason", Json::Str(decision.reason().into())),
        ].into_iter().map(|(key, value)| (key.into(), value)).collect::<Vec<_>>();
        if matches!(decision, Decision::SniMatched) {
            fields.push(("sni".into(), Json::Str("matched".into())));
        }
        self.pending.push(Json::Obj(fields));
    }

    pub(super) fn take_report(&mut self, flush: bool) -> Option<Json> {
        if self.counts == self.reported { return None; }
        let now = Instant::now();
        // The detail budget is finite. Once exhausted, coalesce count-only updates.
        if !flush && self.pending.is_empty() && self.last_report.is_some_and(|at| now.duration_since(at) < Duration::from_secs(1)) {
            return None;
        }
        self.reported = self.counts;
        self.last_report = Some(now);
        Some(Json::object([
            ("t", Json::Str("tcp-egress".into())),
            ("allowed", Json::counter(self.counts[0])),
            ("denied", Json::counter(self.counts[1])),
            ("attempts", Json::Arr(std::mem::take(&mut self.pending))),
        ]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detail_limits_are_independent_and_overflow_counts_are_coalesced() {
        let mut audit = EgressAudit::default();
        let address = [10, 0, 2, 3];
        audit.remember_dns("old.example", &[address], 1);
        audit.remember_dns("recent.example", &[address], 60_000_001);
        for _ in 0..100 {
            audit.record(60_000_002, address, 443, Decision::Restricted);
        }
        audit.record(60_000_003, [93, 184, 216, 34], 1883, Decision::Allowed);
        let report = audit.take_report(false).unwrap();
        let samples = report.get("attempts").unwrap().as_arr().unwrap();
        assert_eq!(report.i64_or("denied", 0), 100);
        assert_eq!(report.i64_or("allowed", 0), 1);
        assert_eq!(samples.len(), 33);
        assert_eq!(samples[0].get("dns_names").unwrap().as_arr().unwrap(), &[Json::Str("recent.example".into())]);
        assert_eq!(samples[32].str_or("reason", ""), "allowlisted_tuple");
        audit.record(60_000_004, address, 443, Decision::FlashRevoked);
        assert!(audit.take_report(false).is_none());
        audit.last_report = Some(Instant::now() - Duration::from_secs(2));
        let report = audit.take_report(false).unwrap();
        assert_eq!(report.i64_or("denied", 0), 101);
        assert!(report.get("attempts").unwrap().as_arr().unwrap().is_empty());
    }

    #[test]
    fn ordered_flush_drains_coalesced_denials_before_the_window_expires() {
        let mut audit = EgressAudit::default();
        let address = [192, 0, 2, 3];
        for _ in 0..32 {
            audit.record(10, address, 443, Decision::Restricted);
        }
        assert_eq!(audit.take_report(false).unwrap().i64_or("denied", 0), 32);
        for _ in 0..4 {
            audit.record(20, address, 443, Decision::Restricted);
        }
        assert!(audit.take_report(false).is_none());
        let report = audit.take_report(true).unwrap();
        assert_eq!(report.i64_or("denied", 0), 36);
        assert!(report.get("attempts").unwrap().as_arr().unwrap().is_empty());
        assert!(audit.take_report(true).is_none());
    }
}
