//! Register maps for U232/U233, U146 and the original U133.

use super::drive_ac::Kind;

pub(super) fn motor_defaults(regs: &mut [u8; 256], channels: u8) {
    regs[0xc4] = 127;
    if channels == 1 {
        regs[0xd2] = 1;
    }
    let position_pid = if channels == 1 { [1, 1, 17] } else { [3, 1, 15] };
    for channel in 0..usize::from(channels) {
        let base = 0x50 + channel * 16;
        regs[base + 1..base + 4].copy_from_slice(&position_pid);
        regs[base + 8] = 127;
        regs[base + 9..base + 12].copy_from_slice(&[10, 1, 15]);
        regs[base + 12] = if channels == 1 { 127 } else { 5 };
    }
}

pub(super) fn write(kind: Kind, regs: &mut [u8; 256], register: u8, byte: u8) -> bool {
    let index = usize::from(register);
    match kind {
        Kind::EncoderMotor(channels) => {
            let writable = (0x20..0x20 + channels).contains(&register) && byte != 0x80
                || (0x30..0x30 + channels * 4).contains(&register)
                || (0x50..0x50 + channels * 16).contains(&register)
                    && match register & 0x0f {
                        0 => byte <= 2,
                        8 | 12 => byte != 0x80,
                        1..=7 | 9..=11 => true,
                        _ => false,
                    }
                || matches!(register, 0xc0..=0xc4)
                || register == 0xd0 && byte <= 1
                || register == 0xd1 && byte < (1 << channels)
                || register == 0xd2 && channels == 1 && byte <= 1
                || register == 0xff && (8..=0x77).contains(&byte);
            if !writable {
                return false;
            }
            regs[index] = byte;
            if register == 0xd0 {
                let soft_start = regs[0xd1];
                let address = regs[0xff];
                regs[..0xd0].fill(0);
                motor_defaults(regs, channels);
                regs[0xd1] = soft_start;
                regs[0xff] = address;
            }
            if register == 0xd2 && byte == 0 {
                regs[0x20] = 0;
                regs[0x40] = 0;
            }
        }
        Kind::DigiClock => match register {
            0 | 1 | 3 | 4 => regs[index] = byte,
            2 if byte <= 1 => regs[index] = byte,
            // The stock clear() appends a zero beyond the documented segment bank.
            5 if byte == 0 => {}
            0x10..=0x18 => {
                regs[index] = byte;
                update_ascii_segments(regs);
            }
            0x20..=0x28 => {
                if register == 0x20 {
                    regs[0x20..=0x28].fill(0);
                }
                regs[index] = byte;
                update_string_segments(regs);
            }
            0x30 if byte <= 8 => regs[index] = byte,
            _ => return false,
        },
        Kind::KMeter => match register {
            8 if (8..=0x77).contains(&byte) => regs[9] = byte,
            9 if byte == !regs[9] && (8..=0x77).contains(&regs[9]) => {
                regs[8] = regs[9];
                regs[0xff] = regs[9];
                regs[9] = 0;
            }
            0x0e | 0x0f => regs[index] = byte,
            0x10 if matches!(byte, 0xee | 0xef) => regs[index] = byte,
            _ => return false,
        },
        _ => return false,
    }
    true
}

// M5Stack DigiClock Character Mapping Table (segments a–g, bits 0–6).
fn glyph(byte: u8) -> u8 {
    match byte.to_ascii_uppercase() {
        b'0'..=b'9' => [0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x27, 0x7f, 0x6f][usize::from(byte - b'0')],
        b'A'..=b'Z' => [
            0x77, 0x7c, 0x39, 0x5e, 0x79, 0x71, 0x3d, 0x76, 0x0f, 0x0e, 0x75, 0x38,
            0x37, 0x54, 0x5c, 0x73, 0x67, 0x50, 0x49, 0x78, 0x3e, 0x1c, 0x7e, 0x64,
            0x6e, 0x5a,
        ][usize::from(byte.to_ascii_uppercase() - b'A')],
        b'-' => 0x40,
        _ => 0,
    }
}

fn update_ascii_segments(regs: &mut [u8; 256]) {
    for (digit, ascii) in [(0, 0x10), (1, 0x12), (3, 0x15), (4, 0x17)] {
        regs[digit] = glyph(regs[ascii]) | if regs[ascii + 1] == b'.' { 0x80 } else { 0 };
    }
    regs[2] = u8::from(regs[0x14] == b':');
}

fn update_string_segments(regs: &mut [u8; 256]) {
    const DIGITS: [usize; 4] = [0, 1, 3, 4];
    regs[..5].fill(0);
    let mut count = 0;
    for offset in 0x20..=0x28 {
        match regs[offset] {
            0 => break,
            b':' => regs[2] = 1,
            b'.' if count > 0 => regs[DIGITS[count - 1]] |= 0x80,
            byte if count < DIGITS.len() => {
                regs[DIGITS[count]] = glyph(byte);
                count += 1;
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encoder_banks_respect_channel_count_and_read_only_registers() {
        for (name, count) in [("encoder-motor-driver", 1), ("encoder4-motor-driver", 4)] {
            let mut fields = name.split(',');
            let kind_name = fields.next().unwrap();
            let (kind, _, mut regs) = Kind::parse(kind_name, fields).unwrap();
            assert!(write(kind, &mut regs, 0x20 + count - 1, 0xc0));
            assert!(!write(kind, &mut regs, 0x20 + count, 1));
            assert!(!write(kind, &mut regs, 0x40, 1));
            assert!(!write(kind, &mut regs, 0xfe, 42));
            assert!(write(kind, &mut regs, 0xd1, (1 << count) - 1));
            assert!(!write(kind, &mut regs, 0xd1, 1 << count));
            assert_eq!(kind.requested_address(&regs, 0xff, 0x25), Some(0x25));
        }
    }

    #[test]
    fn digiclock_renders_every_published_glyph() {
        let mut regs = [0; 256];
        let segments = [
            "abcefg", "cdefg", "afed", "bcdeg", "afged", "afge", "afedc", "fbgec",
            "abcd", "bcd", "afgec", "fed", "abcef", "gec", "gedc", "abfge",
            "abfgc", "ge", "agd", "fged", "fbcde", "edc", "fbcdeg", "fgc",
            "fbgcd", "bged", "abcdef", "bc", "abdeg", "abcdg", "bcfg",
            "acdfg", "acdefg", "abcf", "abcdefg", "abcdfg",
        ];
        for (character, lit) in b"ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789".iter().zip(segments) {
            let expected = lit.bytes().fold(0, |mask, segment| mask | (1 << (segment - b'a')));
            assert!(write(Kind::DigiClock, &mut regs, 0x10, *character));
            assert_eq!(regs[0], expected, "ASCII {}", char::from(*character));
            assert!(write(Kind::DigiClock, &mut regs, 0x20, character.to_ascii_lowercase()));
            assert_eq!(regs[0], expected, "string {}", char::from(*character));
        }
    }

    #[test]
    fn kmeter_signed_data_and_complement_address() {
        let (kind, _, mut regs) = Kind::parse("kmeter", "-12.25,23.5".split(',')).unwrap();
        assert_eq!(i16::from_be_bytes([regs[0], regs[1]]), -196);
        assert_eq!(i16::from_be_bytes([regs[2], regs[3]]), 6016);
        assert_eq!(&regs[4..6], &[0x31, 0x85]);
        assert!(write(kind, &mut regs, 8, 0x67));
        assert!(!write(kind, &mut regs, 9, 0x67));
        assert_eq!(kind.requested_address(&regs, 9, !0x67), Some(0x67));
        assert!(write(kind, &mut regs, 9, !0x67));
        assert_eq!(regs[8], 0x67);
    }
}
