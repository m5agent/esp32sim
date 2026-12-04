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
}
