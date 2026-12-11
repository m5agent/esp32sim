//! ATT discovery and subscription for one HID-over-GATT input report.
use super::peer::hex;

fn word(pair: &[u8]) -> u16 { u16::from_le_bytes([pair[0], pair[1]]) }

#[derive(Default)]
pub(super) enum Subscription {
    #[default]
    Service,
    Characteristic { next: u16, end: u16 },
    Descriptors { next: u16, end: u16, report: u16 },
    Enable { report: u16 },
}

pub(super) enum Step { Request(Vec<u8>), Subscribed(u16) }

impl Subscription {
    pub(super) fn request(&self) -> Vec<u8> {
        match *self {
            // Find By Type Value for primary service UUID 0x1812.
            Self::Service => vec![6, 1, 0, 255, 255, 0, 0x28, 0x12, 0x18],
            Self::Characteristic { next, end } => super::peer::read_by_type(next, end),
            Self::Descriptors { next, end, .. } => {
                let [a, b] = next.to_le_bytes();
                let [c, d] = end.to_le_bytes();
                vec![4, a, b, c, d]
            }
            Self::Enable { .. } => unreachable!("CCCD handle is supplied by discovery"),
        }
    }

    pub(super) fn receive(&mut self, p: &[u8]) -> Result<Step, String> {
        if p.first() == Some(&1) { return Err(format!("HID ATT error {}", hex(p))); }
        let invalid = || format!("invalid HID discovery response {}", hex(p));
        match *self {
            Self::Service if p.len() >= 5 && p[0] == 7 && (p.len() - 1).is_multiple_of(4) => {
                let next = word(&p[1..]);
                let end = word(&p[3..]);
                if next == 0 || end < next { return Err(invalid()); }
                *self = Self::Characteristic { next, end };
            }
            Self::Characteristic { next, end } if p.len() > 2 && p[0] == 9
                && matches!(p[1], 7 | 21) && (p.len() - 2).is_multiple_of(p[1] as usize) =>
            {
                let mut entries = p[2..].chunks_exact(p[1] as usize).peekable();
                let mut last = next - 1;
                while let Some(row) = entries.next() {
                    let declaration = word(row);
                    let report = word(&row[3..]);
                    if declaration <= last || declaration > end || report <= declaration || report > end {
                        return Err(invalid());
                    }
                    last = declaration;
                    // HOGP Input Report supports Notify. Output and Feature
                    // Report characteristics with the same UUID do not.
                    if row[5..] == [0x4d, 0x2a] && row[2] & 0x10 != 0 && report < end {
                        let end = entries.peek().map_or(end, |row| word(row).saturating_sub(1));
                        if end <= report { return Err(invalid()); }
                        *self = Self::Descriptors { next: report + 1, end, report };
                        return Ok(Step::Request(self.request()));
                    }
                }
                if last == end { return Err("no notifying HID Report characteristic".into()); }
                *self = Self::Characteristic { next: last + 1, end };
            }
            Self::Descriptors { next, end, report } if p.len() > 2 && p[0] == 5
                && matches!(p[1], 1 | 2) =>
            {
                let width = if p[1] == 1 { 4 } else { 18 };
                if !(p.len() - 2).is_multiple_of(width) { return Err(invalid()); }
                let mut last = next - 1;
                for row in p[2..].chunks_exact(width) {
                    let handle = word(row);
                    if handle <= last || handle > end { return Err(invalid()); }
                    last = handle;
                    match &row[2..] {
                        [0x02, 0x29] => {
                            *self = Self::Enable { report };
                            let [a, b] = handle.to_le_bytes();
                            return Ok(Step::Request(vec![0x12, a, b, 1, 0]));
                        }
                        [0x03, 0x28] => return Err("HID report CCCD is missing".into()),
                        _ => {}
                    }
                }
                if last == end { return Err("HID report CCCD is missing".into()); }
                *self = Self::Descriptors { next: last + 1, end, report };
            }
            Self::Enable { report } if p == [0x13] => return Ok(Step::Subscribed(report)),
            _ => return Err(invalid()),
        }
        Ok(Step::Request(self.request()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn input_report_subscription_uses_discovered_handles() {
        let mut hid = Subscription::default();
        assert_eq!(hid.request(), [6, 1, 0, 255, 255, 0, 0x28, 0x12, 0x18]);
        let exchanges: &[(&[u8], &[u8])] = &[
            (&[7, 16, 0, 34, 0], &[8, 16, 0, 34, 0, 3, 0x28]),
            (&[9, 7, 17, 0, 0x10, 18, 0, 0x4d, 0x2a, 24, 0, 2, 25, 0, 0x4b, 0x2a], &[4, 19, 0, 23, 0]),
            (&[5, 1, 19, 0, 8, 0x29], &[4, 20, 0, 23, 0]),
            (&[5, 1, 22, 0, 2, 0x29], &[0x12, 22, 0, 1, 0]),
        ];
        for (response, request) in exchanges {
            assert!(matches!(hid.receive(response), Ok(Step::Request(pdu)) if pdu == *request));
        }
        assert!(matches!(hid.receive(&[0x13]), Ok(Step::Subscribed(18))));
    }
}
