//! Session-local IPv4 DNS pins and host socket grants.

use std::net::Ipv4Addr;

const MAX_GRANTS: usize = 32;
pub(crate) const UIFLOW_PUSH_HOST: &str = "m5stack-cloud-project.oss-cn-shenzhen.aliyuncs.com";

#[derive(Debug)]
struct Grant {
    name: String,
    address: Ipv4Addr,
    protocol: u8,
    port: u16,
    require_tls_sni: bool,
    answered_guest: bool,
}

#[derive(Clone, Copy)]
pub(crate) enum TcpGrant { Direct, TlsSni }

pub struct Allowlist {
    grants: Vec<Grant>,
    unresolved: Vec<String>,
    push_download_start: Option<usize>,
}

impl Allowlist {
    /// The trusted launcher passes already-resolved NAME,IP,tcp|udp,PORT entries.
    /// The optional fifth field "tls-sni" requires TCP and a matching ClientHello.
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
            let (name, address, protocol, port, require_tls_sni) = match fields.as_slice() {
                [name, address, protocol, port] => (*name, *address, *protocol, *port, false),
                [name, address, "tcp", port, "tls-sni"] => (*name, *address, "tcp", *port, true),
                _ => return Err("expected NAME,IP,tcp|udp,PORT or NAME,IP,tcp,PORT,tls-sni"),
            };
            let name = name.to_ascii_lowercase();
            if !valid_name(&name) { return Err("invalid fully qualified DNS name"); }
            let address = address.parse::<Ipv4Addr>().map_err(|_| "invalid IPv4 address")?;
            if !public_address(address) { return Err("non-public IPv4 address"); }
            let protocol = match protocol { "tcp" => 6, "udp" => 17, _ => return Err("expected tcp or udp") };
            let port = port.parse::<u16>().ok().filter(|&port| port != 0 && port != 53)
                .ok_or("network grant port must be nonzero and cannot be DNS")?;
            grants.push(Grant { name, address, protocol, port, require_tls_sni, answered_guest: false });
        }
        if grants.iter().any(|grant| unresolved.contains(&grant.name)) {
            return Err("DNS name has both an address and a failed resolution");
        }
        if grants.iter().filter(|grant| grant.require_tls_sni).any(|sni| grants.iter().any(|other|
            !other.require_tls_sni && other.protocol == 6 && other.address == sni.address && other.port == sni.port)) {
            return Err("direct and TLS SNI grants overlap on the same TCP tuple");
        }
        Ok(Self { grants, unresolved, push_download_start: None })
    }

    pub(crate) fn enable_push_download(&mut self, addresses: &[&str]) -> bool {
        if addresses.is_empty() || addresses.len() > MAX_GRANTS - self.grants.len() - self.unresolved.len()
            || self.answers(UIFLOW_PUSH_HOST).is_some() { return false; }
        // This control takes only IPv4 addresses. The DNS name, port and SNI
        // requirement are fixed here, independently of the trusted launcher.
        let specs = addresses.iter().map(|address| format!("{UIFLOW_PUSH_HOST},{address},tcp,443,tls-sni")).collect::<Vec<_>>();
        let Ok(mut download) = Self::parse(&specs) else { return false };
        if download.grants.len() != addresses.len() || download.grants.iter().any(|grant| self.grants.iter().any(|base|
            base.protocol == 6 && base.address == grant.address && base.port == grant.port)) { return false; }
        self.push_download_start = Some(self.grants.len());
        self.grants.append(&mut download.grants);
        true
    }

    pub(crate) fn disable_push_download(&mut self) -> Vec<[u8; 4]> {
        let Some(start) = self.push_download_start.take() else { return Vec::new() };
        self.grants.drain(start..).map(|grant| grant.address.octets()).collect()
    }

    pub(crate) fn push_download_enabled(&self) -> bool { self.push_download_start.is_some() }

    pub(crate) fn answers(&self, name: &str) -> Option<Vec<[u8; 4]>> {
        let mut answers: Vec<_> = self.grants.iter().filter(|grant| grant.name.eq_ignore_ascii_case(name))
            .map(|grant| grant.address.octets()).collect();
        answers.sort_unstable();
        answers.dedup();
        (!answers.is_empty() || self.unresolved.iter().any(|entry| entry.eq_ignore_ascii_case(name))).then_some(answers)
    }

    pub(crate) fn allows(&self, protocol: u8, address: [u8; 4], port: u16) -> bool {
        self.grants.iter().any(|grant| !grant.require_tls_sni
            && grant.protocol == protocol && grant.address.octets() == address && grant.port == port)
    }

    pub(crate) fn guest_answers(&mut self, name: &str, qtype: u16) -> Option<Vec<[u8; 4]>> {
        if qtype == 1 {
            for grant in &mut self.grants {
                if grant.require_tls_sni && grant.name.eq_ignore_ascii_case(name) { grant.answered_guest = true; }
            }
        }
        self.answers(name)
    }

    pub(crate) fn reset_guest_dns(&mut self) {
        for grant in &mut self.grants { grant.answered_guest = false; }
    }

    pub(crate) fn tcp_grant(&self, address: [u8; 4], port: u16) -> Option<TcpGrant> {
        if self.allows(6, address, port) { return Some(TcpGrant::Direct); }
        self.sni_grants(address, port).next().map(|_| TcpGrant::TlsSni)
    }

    pub(crate) fn matches_sni(&self, address: [u8; 4], port: u16, name: &[u8]) -> bool {
        self.sni_grants(address, port).any(|grant| grant.name.as_bytes().eq_ignore_ascii_case(name))
    }

    fn sni_grants(&self, address: [u8; 4], port: u16) -> impl Iterator<Item = &Grant> {
        self.grants.iter().filter(move |grant|
            grant.require_tls_sni && grant.answered_guest && grant.address.octets() == address && grant.port == port)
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
    fn push_download_never_displaces_existing_rules() {
        let mut specs = vec!["broker.example,93.184.215.14,tcp,1883".into(); 30];
        specs.push("unresolved.example".into());
        let mut policy = Allowlist::parse(&specs).unwrap();
        assert!(!policy.enable_push_download(&["93.184.215.14", "93.184.215.15"]));
        assert!(!policy.enable_push_download(&["127.0.0.1"]));
        assert!(!policy.enable_push_download(&["93.184.215.14,tcp,443,tls-sni"]));
        assert!(policy.answers(UIFLOW_PUSH_HOST).is_none());
        assert!(policy.enable_push_download(&["93.184.215.14"]));
        assert!(!policy.enable_push_download(&["93.184.215.15"]));
        assert_eq!(policy.disable_push_download(), [[93, 184, 215, 14]]);
        assert!(policy.answers(UIFLOW_PUSH_HOST).is_none());
        assert!(policy.allows(6, [93, 184, 215, 14], 1883));
        assert_eq!(policy.answers("unresolved.example"), Some(vec![]));

        let mut conflicting = Allowlist::parse(&["other.example,93.184.215.14,tcp,443".into()]).unwrap();
        assert!(!conflicting.enable_push_download(&["93.184.215.14"]));
        assert!(conflicting.allows(6, [93, 184, 215, 14], 443));
    }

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
        assert!(Allowlist::parse(&["cloud.example,93.184.216.34,udp,443,tls-sni".into()]).is_err());
        assert!(Allowlist::parse(&["cloud.example,93.184.216.34,tcp,443,tls-sni".into(),
            "other.example,93.184.216.34,tcp,443".into()]).is_err());
    }

    #[test]
    fn dns_answer_activates_only_the_exact_name_and_tcp_port_until_reset() {
        let mut policy = Allowlist::parse(&["cloud.example,93.184.216.34,tcp,443,tls-sni".into(),
            "sibling.example,93.184.216.34,tcp,443,tls-sni".into()]).unwrap();
        let ip = [93, 184, 216, 34];
        policy.guest_answers("cloud.example", 28);
        assert!(policy.tcp_grant(ip, 443).is_none());
        assert_eq!(policy.guest_answers("CLOUD.example", 1), Some(vec![ip]));
        assert!(matches!(policy.tcp_grant(ip, 443), Some(TcpGrant::TlsSni)));
        assert!(policy.matches_sni(ip, 443, b"Cloud.Example"));
        assert!(!policy.matches_sni(ip, 443, b"sibling.example"));
        assert!(!policy.matches_sni(ip, 444, b"cloud.example"));
        assert!(!policy.allows(6, ip, 443));
        policy.reset_guest_dns();
        assert!(policy.tcp_grant(ip, 443).is_none());
    }
}
