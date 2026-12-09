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
