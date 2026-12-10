//! Bluetooth LE ACL AES-CCM (Core Vol 6 Part E, §2). The data header is
//! authenticated with NESN, SN and MD masked. A 13-octet nonce consists of
//! the 39-bit packet counter, the direction bit and the 64-bit IV.
use esp_periph::crypto::aes_block;

pub(crate) const MIC_LEN: usize = 4;
pub(crate) const COUNTER_MASK: u64 = (1 << 39) - 1;

#[derive(Clone, Copy)]
pub(crate) struct Cipher {
    pub(crate) key: [u8; 16],
    pub(crate) iv: [u8; 8],
}

impl Cipher {
    pub(crate) fn from_ll_halves(
        mut ltk: [u8; 16], skd_c: [u8; 8], skd_p: [u8; 8], iv_c: [u8; 4], iv_p: [u8; 4],
    ) -> Self {
        // Core Vol 6 Part B §5.1.3.1. LL octets are least significant first.
        let mut skd = [0; 16];
        skd[..8].copy_from_slice(&skd_c);
        skd[8..].copy_from_slice(&skd_p);
        skd.reverse();
        ltk.reverse();
        let mut iv = [0; 8];
        iv[..4].copy_from_slice(&iv_c);
        iv[4..].copy_from_slice(&iv_p);
        Self { key: aes_block(&ltk, &skd, false), iv }
    }

    fn nonce(self, counter: u64, central_to_peripheral: bool) -> [u8; 13] {
        let mut nonce = [0; 13];
        nonce[..5].copy_from_slice(&(counter & COUNTER_MASK).to_le_bytes()[..5]);
        nonce[4] |= u8::from(central_to_peripheral) << 7;
        nonce[5..].copy_from_slice(&self.iv);
        nonce
    }

    pub(crate) fn seal(
        self,
        counter: u64,
        central_to_peripheral: bool,
        header: u8,
        plain: &[u8],
    ) -> Vec<u8> {
        let nonce = self.nonce(counter, central_to_peripheral);
        let mut result = self.ctr(&nonce, plain);
        result.extend_from_slice(&self.mic(&nonce, header, plain));
        result
    }

    pub(crate) fn open(
        self,
        counter: u64,
        central_to_peripheral: bool,
        header: u8,
        encrypted: &[u8],
    ) -> Option<Vec<u8>> {
        let (ciphertext, tag) = encrypted.split_at(encrypted.len().checked_sub(MIC_LEN)?);
        let nonce = self.nonce(counter, central_to_peripheral);
        let plain = self.ctr(&nonce, ciphertext);
        let expected = self.mic(&nonce, header, &plain);
        let mismatch = tag
            .iter()
            .zip(expected)
            .fold(0, |acc, (a, b)| acc | (a ^ b));
        (mismatch == 0).then_some(plain)
    }

    fn ctr_mask(self, nonce: &[u8; 13], block: u16) -> [u8; 16] {
        let mut input = [0; 16];
        input[0] = 1; // L = 2, so bits [2:0] are L - 1.
        input[1..14].copy_from_slice(nonce);
        input[14..].copy_from_slice(&block.to_be_bytes());
        aes_block(&self.key, &input, false)
    }

    fn ctr(self, nonce: &[u8; 13], bytes: &[u8]) -> Vec<u8> {
        let mut result = Vec::with_capacity(bytes.len());
        for (i, chunk) in bytes.chunks(16).enumerate() {
            let mask = self.ctr_mask(nonce, i as u16 + 1);
            result.extend(chunk.iter().zip(mask).map(|(a, b)| a ^ b));
        }
        result
    }

    fn mic(self, nonce: &[u8; 13], header: u8, plain: &[u8]) -> [u8; MIC_LEN] {
        let mut first = [0; 16];
        first[0] = 0x49; // Adata = 1, M = 4, L = 2.
        first[1..14].copy_from_slice(nonce);
        first[14..].copy_from_slice(&(plain.len() as u16).to_be_bytes());
        let mut mac = aes_block(&self.key, &first, false);
        let aad = [0, 1, header & 0xe3];
        xor_prefix(&mut mac, &aad);
        mac = aes_block(&self.key, &mac, false);
        for chunk in plain.chunks(16) {
            xor_prefix(&mut mac, chunk);
            mac = aes_block(&self.key, &mac, false);
        }
        let mask = self.ctr_mask(nonce, 0);
        std::array::from_fn(|i| mac[i] ^ mask[i])
    }
}

fn xor_prefix(block: &mut [u8; 16], bytes: &[u8]) {
    for (dst, src) in block.iter_mut().zip(bytes) {
        *dst ^= src;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bluetooth_core_encryption_start_and_data_vectors() {
        // Bluetooth Core 6.2, Vol 6 Part C §1, encryption sample data.
        let cipher = Cipher::from_ll_halves(
            0x4c68384139f574d836bcf34e9dfb01bfu128.to_le_bytes(),
            0xacbdcedfe0f10213u64.to_le_bytes(),
            0x0213243546576879u64.to_le_bytes(),
            0xbadcab24u32.to_le_bytes(),
            0xdeafbabeu32.to_le_bytes(),
        );
        assert_eq!(cipher.key, 0x99ad1b5226a37e3e058e3b8e27c2c666u128.to_be_bytes());
        assert_eq!(cipher.iv, 0xdeafbabe_badcab24u64.to_le_bytes());
        assert_eq!(cipher.seal(0, true, 0x0f, &[6]), [0x9f, 0xcd, 0xa7, 0xf4, 0x48]);
        assert_eq!(cipher.seal(0, false, 0x07, &[6]), [0xa3, 0x4c, 0x13, 0xa4, 0x15]);
        for (direction, header, plain, encrypted) in [
            (true, 0x0e, b"\x17\0cdefghijklmnopq1234567890",
             "7a70d66415226df26b17839a060405596bd6564f796b5b9ce6ff32f75a6d33"),
            (false, 0x06, b"\x17\x0076543210ABCDEFGHIJKLMNOPQ",
             "f38881e7bd94c9c369b9a66846dd4786aa8c39ce540d0dae3adcdf89b96088"),
        ] {
            let encrypted = esp_soc::web::hex_decode(encrypted).unwrap();
            assert_eq!(cipher.seal(1, direction, header, plain), encrypted);
            assert_eq!(cipher.open(1, direction, header, &encrypted).as_deref(), Some(plain.as_slice()));
        }
    }

    #[test]
    fn matches_independent_128_bit_ccm_vector_and_rejects_a_wrong_key() {
        let cipher = Cipher {
            key: std::array::from_fn(|i| i as u8),
            iv: [0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7],
        };
        let plain = b"BLE link data over two blocks";
        let ciphertext = cipher.seal(0x332211, true, 0x1a, plain);
        // Python cryptography AESCCM (OpenSSL) with nonce 1122330080a0a1a2a3a4a5a6a7
        // and AAD 02 (data start, sequence and MD bits masked).
        let expected = esp_soc::web::hex_decode(
            "9906900323308d66de6d60eddf582090df97b90e0e2020e5324c87f3b878258649",
        )
        .unwrap();
        assert_eq!(ciphertext, expected);
        assert_eq!(
            cipher.open(0x332211, true, 0x02, &expected).as_deref(),
            Some(plain.as_slice())
        );
        assert_eq!(
            Cipher {
                key: [9; 16],
                ..cipher
            }
            .open(0x332211, true, 0x02, &expected),
            None
        );
        assert_eq!(cipher.open(0x332211, false, 0x02, &expected), None);
    }
}
