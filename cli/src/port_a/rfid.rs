//! RFID Unit fixture for a four-byte UID MIFARE Classic test card.

use esp_soc::devices::mfrc522::Mfrc522;

pub(super) fn parse(mut fields: std::str::Split<'_, char>) -> Option<Mfrc522> {
    let present = fields.next()?.parse::<bool>().ok()?;
    let uid = parse_hex(fields.next()?)?;
    let data = parse_hex(fields.next()?)?;
    if fields.next().is_some() {
        return None;
    }
    let mut device = Mfrc522::default();
    device.present(present.then_some(uid));
    if present {
        device.set_card_block(4, data);
    }
    Some(device)
}

pub(super) fn parse_v2(mut fields: std::str::Split<'_, char>) -> Option<Mfrc522> {
    let present = fields.next()?.parse::<bool>().ok()?;
    let uid_hex = fields.next()?;
    let uid = match uid_hex.len() {
        8 => parse_hex::<4>(uid_hex)?.to_vec(),
        14 => parse_hex::<7>(uid_hex)?.to_vec(),
        20 => parse_hex::<10>(uid_hex)?.to_vec(),
        _ => return None,
    };
    let card = fields.next()?;
    if fields.next().is_some() || (!card.is_empty() && (!card.is_ascii() || card.len() != 2048)) {
        return None;
    }
    let mut device = Mfrc522::default();
    if present {
        assert!(device.present_uid(&uid));
    }
    for (i, base) in (0..card.len()).step_by(32).enumerate() {
        let data = parse_hex(&card[base..base + 32])?;
        if present {
            assert!(device.set_card_block(i as u8, data));
        }
    }
    Some(device)
}

fn parse_hex<const N: usize>(hex: &str) -> Option<[u8; N]> {
    if !hex.is_ascii() || hex.len() != 2 * N {
        return None;
    }
    let mut bytes = [0; N];
    for (index, byte) in bytes.iter_mut().enumerate() {
        *byte = u8::from_str_radix(&hex[index * 2..index * 2 + 2], 16).ok()?;
    }
    Some(bytes)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn card_uid_preserves_byte_order() {
        assert_eq!(parse_hex("04010203"), Some([4, 1, 2, 3]));
        assert!(parse("true,04010200,aa".split(',')).is_none());
        assert!(parse("false,04010203,00000000000000000000000000000000".split(',')).is_some());
    }

    #[test]
    fn rfid2_accepts_cascade_uid_widths_and_complete_images() {
        for uid in ["04010203", "04010203040506", "04010203040506070809"] {
            let fixture = format!("true,{uid},");
            assert!(parse_v2(fixture.split(',')).is_some());
        }
        assert!(parse_v2("true,0401020304,".split(',')).is_none());
        assert!(parse_v2("true,04010203,00".split(',')).is_none());
        let fixture = format!("true,04010203,{}", "00".repeat(1024));
        assert!(parse_v2(fixture.split(',')).is_some());
    }
}
