//! Immutable, session-local IPv4 DNS answers and host socket grants.

use std::net::Ipv4Addr;

const MAX_GRANTS: usize = 32;

#[derive(Debug)]
struct Grant {
    name: String,
    address: Ipv4Addr,
    protocol: u8,
    port: u16,
}

pub struct Allowlist {
    grants: Vec<Grant>,
    unresolved: Vec<String>,
}

impl Allowlist {
    /// The trusted launcher passes already-resolved NAME,IP,tcp|udp,PORT entries.
    /// A bare NAME represents a failed resolution and grants no host sockets.
    /// An empty list is valid and also denies all host sockets.
    pub fn parse(specs: &[String]) -> Result<Self, &'static str> {
        if specs.len() > MAX_GRANTS { return Err("more than 32 network grants"); }
        let mut grants = Vec::with_capacity(specs.len());
        let mut unresolved = Vec::new();
        for spec in specs {
            if !spec.contains(',') {
                let name = spec.to_ascii_lowercase();
                if !valid_name(&name) { return Err("invalid fully qualified DNS name"); }
                unresolved.push(name);
                continue;
            }
            let fields: Vec<_> = spec.split(',').collect();
            let [name, address, protocol, port] = fields.as_slice() else { return Err("expected NAME,IP,tcp|udp,PORT"); };
            let name = name.to_ascii_lowercase();
            if !valid_name(&name) { return Err("invalid fully qualified DNS name"); }
            let address = address.parse::<Ipv4Addr>().map_err(|_| "invalid IPv4 address")?;
            if !public_address(address) { return Err("non-public IPv4 address"); }
            let protocol = match *protocol { "tcp" => 6, "udp" => 17, _ => return Err("expected tcp or udp") };
            let port = port.parse::<u16>().ok().filter(|&port| port != 0 && port != 53)
                .ok_or("network grant port must be nonzero and cannot be DNS")?;
            grants.push(Grant { name, address, protocol, port });
        }
        if grants.iter().any(|grant| unresolved.contains(&grant.name)) {
            return Err("DNS name has both an address and a failed resolution");
        }
        Ok(Self { grants, unresolved })
    }

    pub(crate) fn answers(&self, name: &str) -> Option<Vec<[u8; 4]>> {
        let mut answers: Vec<_> = self.grants.iter().filter(|grant| grant.name.eq_ignore_ascii_case(name))
            .map(|grant| grant.address.octets()).collect();
        answers.sort_unstable();
        answers.dedup();
        (!answers.is_empty() || self.unresolved.iter().any(|entry| entry.eq_ignore_ascii_case(name))).then_some(answers)
    }

    pub(crate) fn allows(&self, protocol: u8, address: [u8; 4], port: u16) -> bool {
        self.grants.iter().any(|grant| grant.protocol == protocol && grant.address.octets() == address && grant.port == port)
    }
}

fn valid_name(name: &str) -> bool {
    name.len() <= 253 && name.contains('.') && name.split('.').all(|label| {
        !label.is_empty() && label.len() <= 63 && !label.starts_with('-') && !label.ends_with('-')
            && label.bytes().all(|byte| byte.is_ascii_alphanumeric() || byte == b'-')
    })
}

fn public_address(addr: Ipv4Addr) -> bool {
    // Exclude special-use and shared space even for DNS responses supplied by a trusted launcher.
    !matches!(addr.octets(), [0 | 10 | 127 | 224..=255, ..] | [100, 64..=127, ..] | [168, 63, 129, 16]
        | [169, 254, ..] | [172, 16..=31, ..] | [192, 0, 0 | 2, _]
        | [192, 88, 99, _] | [192, 168, ..] | [198, 18 | 19, ..] | [198, 51, 100, _] | [203, 0, 113, _])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_exact_names_and_protocol_address_port_tuples() {
        let p = Allowlist::parse(&["cloud.example,93.184.216.34,tcp,1883".into(),
            "other.example,93.184.216.35,udp,1234".into()]).unwrap();
        assert_eq!(p.answers("CLOUD.example"), Some(vec![[93, 184, 216, 34]]));
        assert!(p.answers("cloud.example.invalid").is_none());
        assert!(p.answers("sub.cloud.example").is_none());
        assert!(p.allows(6, [93, 184, 216, 34], 1883));
        assert!(p.allows(17, [93, 184, 216, 35], 1234));
        assert!(!p.allows(6, [93, 184, 216, 35], 1883));
        assert!(!p.allows(17, [93, 184, 216, 34], 1883));
        assert!(!p.allows(6, [93, 184, 216, 34], 443));
    }

    #[test]
    fn unresolved_name_is_bound_without_granting_sockets() {
        let p = Allowlist::parse(&["CLOUD.example".into()]).unwrap();
        assert_eq!(p.answers("cloud.example"), Some(vec![]));
        assert!(p.answers("sub.cloud.example").is_none());
        assert!(!p.allows(6, [93, 184, 216, 34], 1883));
        assert!(Allowlist::parse(&["cloud.example".into(), "cloud.example,93.184.216.34,tcp,1883".into()]).is_err());
        assert!(Allowlist::parse(&["invalid".into()]).is_err());
    }

    #[test]
    fn rejects_special_and_non_public_grants() {
        for address in ["0.0.0.0", "10.0.2.2", "127.0.0.1", "169.254.169.254", "172.16.0.1",
            "192.168.1.1", "100.100.100.200", "168.63.129.16", "198.18.0.45", "224.1.1.1", "::ffff:127.0.0.1"] {
            assert!(Allowlist::parse(&[format!("cloud.example,{address},tcp,1883")]).is_err(), "{address}");
        }
        assert!(Allowlist::parse(&["cloud.example,93.184.216.34,udp,53".into()]).is_err());
    }
}
