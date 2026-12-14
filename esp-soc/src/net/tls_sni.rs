//! Inspect the first ClientHello (RFC 8446 §§4.1.2, 5.1 and RFC 6066 §3).

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Denial {
    Missing,
    Mismatch,
    Timeout,
    NotTls,
    Malformed,
    Oversized,
    Encrypted,
}

impl Denial {
    pub(crate) fn reason(self) -> &'static str {
        match self {
            Self::Missing => "sni_missing",
            Self::Mismatch => "sni_mismatch",
            Self::Timeout => "sni_timeout",
            Self::NotTls => "sni_not_tls",
            Self::Malformed => "sni_malformed",
            Self::Oversized => "sni_oversized",
            Self::Encrypted => "sni_encrypted",
        }
    }
}

/// A missing result needs more TCP bytes. The receive window bounds the full
/// wire prefix, including record headers. The NAT retains the original bytes.
pub(crate) fn inspect(bytes: &[u8], budget: usize, matches_name: impl FnOnce(&[u8]) -> bool) -> Result<Option<()>, Denial> {
    let mut hello = Vec::new();
    let mut used = 0;
    loop {
        let record = &bytes[used..];
        if record.first().is_some_and(|&kind| kind != 22) {
            return Err(if used == 0 { Denial::NotTls } else { Denial::Malformed });
        }
        if used + 5 > budget { return Err(Denial::Oversized); }
        if record.len() < 5 { return Ok(None); }
        if !matches!(record[1..3], [3, 1..=3]) { return Err(Denial::Malformed); }
        let len = u16::from_be_bytes([record[3], record[4]]) as usize;
        if len == 0 { return Err(Denial::Malformed); }
        used += 5 + len;
        if used > budget { return Err(Denial::Oversized); }
        let Some(payload) = record.get(5..5 + len) else { return Ok(None) };
        hello.extend_from_slice(payload);
        if hello[0] != 1 { return Err(Denial::Malformed); }
        if hello.len() < 4 { continue; }
        let end = 4 + u32::from_be_bytes([0, hello[1], hello[2], hello[3]]) as usize;
        if end > budget - (used - hello.len()) { return Err(Denial::Oversized); }
        if hello.len() < end { continue; }
        if hello.len() != end { return Err(Denial::Malformed); }
        let name = server_name(&hello[4..])?;
        return if matches_name(name) { Ok(Some(())) } else { Err(Denial::Mismatch) };
    }
}

fn take<'a>(input: &mut &'a [u8], len: usize) -> Result<&'a [u8], Denial> {
    let (value, rest) = input.split_at_checked(len).ok_or(Denial::Malformed)?;
    *input = rest;
    Ok(value)
}

fn vector<'a>(input: &mut &'a [u8], width: usize) -> Result<&'a [u8], Denial> {
    let len = take(input, width)?.iter().fold(0, |size, &byte| 256 * size + usize::from(byte));
    take(input, len)
}

fn server_name(mut hello: &[u8]) -> Result<&[u8], Denial> {
    if !matches!(take(&mut hello, 2)?, [3, 1..=3]) { return Err(Denial::Malformed); }
    take(&mut hello, 32)?; // Random
    let session_id = vector(&mut hello, 1)?;
    let ciphers = vector(&mut hello, 2)?;
    let compression = vector(&mut hello, 1)?;
    if session_id.len() > 32 || ciphers.is_empty() || ciphers.len() % 2 != 0 || !compression.contains(&0) {
        return Err(Denial::Malformed);
    }
    if hello.is_empty() { return Err(Denial::Missing); }
    let mut extensions = vector(&mut hello, 2)?;
    if !hello.is_empty() { return Err(Denial::Malformed); }
    let mut seen = std::collections::BTreeSet::new();
    let mut name = None;
    while !extensions.is_empty() {
        let kind = take(&mut extensions, 2)?;
        let mut data = vector(&mut extensions, 2)?;
        if !seen.insert(kind) { return Err(Denial::Malformed); }
        match kind {
            [0, 0] => {
                let mut names = vector(&mut data, 2)?;
                if !data.is_empty() || take(&mut names, 1)? != [0] { return Err(Denial::Malformed); }
                let hostname = vector(&mut names, 2)?;
                if hostname.is_empty() || !names.is_empty() { return Err(Denial::Malformed); }
                name = Some(hostname);
            }
            // ECH and legacy ESNI can conceal the name selected by the server.
            [0xfe, 0x0d] | [0xff, 0xce] => return Err(Denial::Encrypted),
            _ => {}
        }
    }
    name.ok_or(Denial::Missing)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    fn append_vector(output: &mut Vec<u8>, bytes: &[u8]) {
        output.extend_from_slice(&(bytes.len() as u16).to_be_bytes());
        output.extend_from_slice(bytes);
    }

    pub(crate) fn record(payload: &[u8]) -> Vec<u8> {
        let mut record = vec![22, 3, 1];
        append_vector(&mut record, payload);
        record
    }

    pub(crate) fn hello(name: Option<&str>) -> Vec<u8> {
        let mut body = vec![3, 3];
        body.extend_from_slice(&[0; 32]);
        body.extend_from_slice(&[0, 0, 2, 0xc0, 0x2f, 1, 0]); // Empty session ID, one cipher, null compression
        if let Some(name) = name {
            let mut names = vec![0];
            append_vector(&mut names, name.as_bytes());
            let mut list = Vec::new();
            append_vector(&mut list, &names);
            let mut extensions = vec![0, 0];
            append_vector(&mut extensions, &list);
            append_vector(&mut body, &extensions);
        }
        let mut hello = vec![1];
        hello.extend_from_slice(&(body.len() as u32).to_be_bytes()[1..]);
        hello.extend_from_slice(&body);
        hello
    }

    const NAME: &str = "cloud.example";
    fn check(bytes: &[u8], budget: usize) -> Result<Option<()>, Denial> {
        inspect(bytes, budget, |name| NAME.as_bytes().eq_ignore_ascii_case(name))
    }

    #[test]
    fn exact_sni_ignores_case_but_rejects_a_trailing_dot_or_another_name() {
        for name in [NAME, "Cloud.Example"] {
            assert_eq!(check(&record(&hello(Some(name))), 5840), Ok(Some(())));
        }
        for name in ["cloud.example.", "sibling.example"] {
            assert_eq!(check(&record(&hello(Some(name))), 5840), Err(Denial::Mismatch));
        }
        assert_eq!(check(&record(&hello(None)), 5840), Err(Denial::Missing));
    }

    #[test]
    fn accepts_client_hello_split_at_any_record_or_tcp_boundary() {
        let hello = hello(Some(NAME));
        for split in 1..hello.len() {
            let bytes = [record(&hello[..split]), record(&hello[split..])].concat();
            for len in 0..bytes.len() {
                assert_eq!(check(&bytes[..len], 5840), Ok(None));
            }
            assert_eq!(check(&bytes, bytes.len()), Ok(Some(())));
            assert_eq!(check(&bytes, bytes.len() - 1), Err(Denial::Oversized));
        }
    }

    #[test]
    fn denies_non_tls_malformed_oversized_and_encrypted_hello() {
        assert_eq!(check(b"GET /", 5840), Err(Denial::NotTls));
        assert_eq!(check(&[22, 3, 1, 0x40, 0], 5840), Err(Denial::Oversized));
        let mut invalid = hello(Some(NAME));
        invalid[1] = 0xff;
        assert_eq!(check(&record(&invalid), 5840), Err(Denial::Oversized));
        invalid[1] = 0;
        invalid[2] = 0;
        invalid[3] -= 1;
        assert_eq!(check(&record(&invalid), 5840), Err(Denial::Malformed));

        let mut invalid = hello(Some(NAME));
        invalid[55] += 1; // SNI hostname length does not fit.
        assert_eq!(check(&record(&invalid), 5840), Err(Denial::Malformed));
        for extension in [[0xfe, 0x0d], [0xff, 0xce]] {
            let mut encrypted = hello(Some(NAME));
            encrypted[3] += 4;
            encrypted[46] += 4;
            encrypted.extend_from_slice(&extension);
            encrypted.extend_from_slice(&[0, 0]);
            assert_eq!(check(&record(&encrypted), 5840), Err(Denial::Encrypted));
        }
    }
}
