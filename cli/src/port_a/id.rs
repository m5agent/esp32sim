//! Command framing for the Unit ID synthetic ATECC608B fixture.
//!
//! The fixture follows the ATECC608 command packet layout: a `0x03` word
//! address, a count byte, opcode, two parameter bytes, optional payload and a
//! CRC-16/0x8005 trailer. Responses are `[count, data.., CRC16]`.
//!
//! Secret material is deliberately synthetic: GEN_KEY/SIGN return stable test
//! vectors, VERIFY checks the modeled signature and AES-ECB uses a fixed test
//! key. AES-GFM mode is reported as unmodelled (status 0xff). No real key,
//! certificate, AES-GCM or secure-element behaviour is claimed.
#[derive(Default)]
pub(super) struct Id {
    command: Vec<u8>,
    response: Vec<u8>,
    offset: usize,
    first: bool,
    sha: Sha256,
    sha_active: bool,
    temp_key: [u8; 32],
    temp_key_valid: bool,
    counter: u32,
}

// A fixed, non-secret AES-128 test key. Hardware stores the AES key in slot 9;
// the model has no secure storage, so the value is only a protocol fixture.
const AES_TEST_KEY: [u8; 16] = [
    0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
    0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c,
];

impl Id {
    pub(super) fn start(&mut self, read: bool) {
        self.first = !read;
        self.offset = 0;
    }

    pub(super) fn write(&mut self, byte: u8) -> bool {
        if self.first {
            self.first = false;
            if byte == 3 {
                self.command.clear();
                self.response.clear();
                return true;
            }
            return byte <= 2;
        }
        if self.command.len() >= 255 {
            return false;
        }
        self.command.push(byte);
        if self.command.len() == usize::from(self.command[0]) {
            self.respond();
        }
        true
    }

    pub(super) fn read(&mut self) -> u8 {
        let byte = self.response.get(self.offset).copied().unwrap_or(0xff);
        self.offset += 1;
        byte
    }

    fn respond(&mut self) {
        let count = self.command.len();
        if count < 7 || crc(&self.command[..count - 2]).to_le_bytes() != self.command[count - 2..] {
            self.response.push(4);
            self.response.push(0xff);
        } else {
            let zone = [0x10, 0x11, 0x12, 0x13, 0, 0, 0, 0, 0x14, 0x15, 0x16, 0x17, 0x18, 0, 0, 0];
            let random: [u8; 32] = std::array::from_fn(|index| 0x10 + index as u8);
            let opcode = self.command[1];
            let param1 = self.command[2];
            let word = usize::from(u16::from_le_bytes([self.command[3], self.command[4]]));
            let payload = self.command[5..count - 2].to_vec();
            let answer: Vec<u8> = match (opcode, param1) {
                (0x30, 0) => vec![0, 0, 2, 0x60],
                (0x30, _) => vec![0, 0, 2, 0x60],
                (0x02, _) => zone.get(word * 4..word * 4 + 4).unwrap_or(&[0; 4]).to_vec(),
                (0x1b, _) => random.to_vec(),
                (0x47, 0) => {
                    self.sha = Sha256::default();
                    self.sha_active = true;
                    vec![0]
                }
                (0x47, 1) => {
                    if self.sha_active {
                        self.sha.update(&payload);
                        vec![0]
                    } else {
                        vec![0xff]
                    }
                }
                (0x47, 2) => {
                    if !self.sha_active {
                        vec![0xff]
                    } else {
                        if !payload.is_empty() {
                            self.sha.update(&payload);
                        }
                        self.sha_active = false;
                        std::mem::take(&mut self.sha).finish().to_vec()
                    }
                }
                (0x16, 0x03) => {
                    if payload.len() == 32 {
                        self.temp_key.copy_from_slice(&payload);
                        self.temp_key_valid = true;
                        vec![0]
                    } else {
                        vec![0xff]
                    }
                }
                (0x16, _) => {
                    let digest = Sha256::digest(&[&payload, &random]);
                    self.temp_key.copy_from_slice(&digest);
                    self.temp_key_valid = true;
                    digest[..32].to_vec()
                }
                (0x40, _) => public_key(word as u8).to_vec(),
                (0x41, _) => {
                    if !self.temp_key_valid {
                        vec![1]
                    } else {
                        let signature = sign(&public_key(word as u8), &self.temp_key);
                        self.temp_key_valid = false;
                        signature.to_vec()
                    }
                }
                (0x45, _) => {
                    if !self.temp_key_valid || payload.len() != 128 {
                        self.temp_key_valid = false;
                        vec![1]
                    } else {
                        let mut signature = [0u8; 64];
                        signature.copy_from_slice(&payload[..64]);
                        let mut key = [0u8; 64];
                        key.copy_from_slice(&payload[64..]);
                        let result = sign(&key, &self.temp_key) != signature;
                        self.temp_key_valid = false;
                        vec![u8::from(result)]
                    }
                }
                (0x43, _) => Sha256::digest(&[&self.temp_key[..], b"ecdh"]).to_vec(),
                (0x24, _) => {
                    if param1 & 1 != 0 {
                        self.counter = self.counter.saturating_add(1);
                    }
                    self.counter.to_le_bytes().to_vec()
                }
                (0x17, _) | (0x12, _) => vec![0],
                (0x51, _) if param1 & 0x02 != 0 => vec![0xff],
                (0x51, _) => {
                    let mut block = [0u8; 16];
                    let take = payload.len().min(16);
                    block[..take].copy_from_slice(&payload[..take]);
                    let decrypt = param1 & 1 != 0 && param1 & 2 == 0;
                    let out = if !decrypt {
                        aes128_encrypt(&AES_TEST_KEY, &block)
                    } else {
                        aes128_decrypt(&AES_TEST_KEY, &block)
                    };
                    out.to_vec()
                }
                _ => vec![0x03],
            };
            self.response.push((answer.len() + 3) as u8);
            self.response.extend_from_slice(&answer);
        }
        self.response.extend_from_slice(&crc(&self.response).to_le_bytes());
    }
}

/// Deterministic non-secret public key used by GEN_KEY, SIGN and VERIFY.
fn public_key(slot: u8) -> [u8; 64] {
    let first = Sha256::digest(&[&[slot], b"gen-key-public"]);
    let second = Sha256::digest(&[&[slot], b"gen-key-private"]);
    let mut key = [0u8; 64];
    key[..32].copy_from_slice(&first);
    key[32..].copy_from_slice(&second);
    key
}

/// Deterministic 64-byte test signature over the 32-byte TempKey digest.
/// The "key" material is derived from the public key so VERIFY can check a
/// supplied key without exposing a real private scalar.
fn sign(key: &[u8; 64], message: &[u8; 32]) -> [u8; 64] {
    let first = Sha256::digest(&[key, message, b"signature-a"]);
    let second = Sha256::digest(&[key, message, b"signature-b"]);
    let mut signature = [0u8; 64];
    signature[..32].copy_from_slice(&first);
    signature[32..].copy_from_slice(&second);
    signature
}

fn crc(bytes: &[u8]) -> u16 {
    let mut crc = 0u16;
    for byte in bytes {
        for shift in 0..8 {
            let feedback = ((u16::from(*byte) >> shift) ^ (crc >> 15)) & 1;
            crc <<= 1;
            if feedback != 0 {
                crc ^= 0x8005;
            }
        }
    }
    crc
}

/// Minimal streaming SHA-256, matching the ATECC608 SHA engine output.
#[derive(Clone)]
struct Sha256 {
    state: [u32; 8],
    block: [u8; 64],
    used: usize,
    total: u64,
}

impl Default for Sha256 {
    fn default() -> Self {
        Self {
            state: [
                0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
            ],
            block: [0; 64],
            used: 0,
            total: 0,
        }
    }
}

impl Sha256 {
    fn update(&mut self, mut data: &[u8]) {
        self.total = self.total.wrapping_add(data.len() as u64);
        if self.used != 0 {
            let take = (64 - self.used).min(data.len());
            self.block[self.used..self.used + take].copy_from_slice(&data[..take]);
            self.used += take;
            data = &data[take..];
            if self.used == 64 {
                let block = self.block;
                self.compress(&block);
                self.used = 0;
            }
        }
        while data.len() >= 64 {
            let mut block = [0u8; 64];
            block.copy_from_slice(&data[..64]);
            self.compress(&block);
            data = &data[64..];
        }
        if !data.is_empty() {
            self.block[..data.len()].copy_from_slice(data);
            self.used = data.len();
        }
    }

    fn finish(mut self) -> [u8; 32] {
        let bits = self.total.wrapping_mul(8).to_be_bytes();
        let mut padding = vec![0x80u8];
        let rem = (self.used + 1) % 64;
        let zeros = if rem <= 56 { 56 - rem } else { 120 - rem };
        padding.extend(std::iter::repeat_n(0u8, zeros));
        padding.extend_from_slice(&bits);
        let total = self.total;
        self.total = 0;
        self.update(&padding);
        self.total = total;
        let mut out = [0u8; 32];
        for (index, word) in self.state.iter().enumerate() {
            out[index * 4..index * 4 + 4].copy_from_slice(&word.to_be_bytes());
        }
        out
    }

    fn digest(parts: &[&[u8]]) -> [u8; 32] {
        let mut sha = Self::default();
        for part in parts {
            sha.update(part);
        }
        sha.finish()
    }

    fn compress(&mut self, block: &[u8; 64]) {
        const K: [u32; 64] = [
            0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
            0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
            0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
            0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
            0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
            0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
            0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
            0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
        ];
        let mut w = [0u32; 64];
        for index in 0..16 {
            w[index] = u32::from_be_bytes([
                block[index * 4], block[index * 4 + 1], block[index * 4 + 2], block[index * 4 + 3],
            ]);
        }
        for index in 16..64 {
            let s0 = w[index - 15].rotate_right(7) ^ w[index - 15].rotate_right(18) ^ (w[index - 15] >> 3);
            let s1 = w[index - 2].rotate_right(17) ^ w[index - 2].rotate_right(19) ^ (w[index - 2] >> 10);
            w[index] = w[index - 16].wrapping_add(s0).wrapping_add(w[index - 7]).wrapping_add(s1);
        }
        let mut h = self.state;
        for index in 0..64 {
            let s1 = h[4].rotate_right(6) ^ h[4].rotate_right(11) ^ h[4].rotate_right(25);
            let ch = (h[4] & h[5]) ^ (!h[4] & h[6]);
            let temp1 = h[7].wrapping_add(s1).wrapping_add(ch).wrapping_add(K[index]).wrapping_add(w[index]);
            let s0 = h[0].rotate_right(2) ^ h[0].rotate_right(13) ^ h[0].rotate_right(22);
            let maj = (h[0] & h[1]) ^ (h[0] & h[2]) ^ (h[1] & h[2]);
            let temp2 = s0.wrapping_add(maj);
            h[7] = h[6];
            h[6] = h[5];
            h[5] = h[4];
            h[4] = h[3].wrapping_add(temp1);
            h[3] = h[2];
            h[2] = h[1];
            h[1] = h[0];
            h[0] = temp1.wrapping_add(temp2);
        }
        for index in 0..8 {
            self.state[index] = self.state[index].wrapping_add(h[index]);
        }
    }
}

fn aes128_expand(key: &[u8; 16]) -> [u8; 176] {
    let mut words = [0u8; 176];
    words[..16].copy_from_slice(key);
    let mut used = 16;
    let mut round = 1u8;
    while used < 176 {
        let mut temp = [words[used - 4], words[used - 3], words[used - 2], words[used - 1]];
        if used % 16 == 0 {
            temp.rotate_left(1);
            for byte in &mut temp {
                *byte = SBOX[usize::from(*byte)];
            }
            temp[0] ^= RCON[usize::from(round) - 1];
            round += 1;
        }
        for index in 0..4 {
            words[used + index] = words[used - 16 + index] ^ temp[index];
        }
        used += 4;
    }
    words
}

const SBOX: [u8; 256] = [
    0x63, 0x7c, 0x77, 0x7b, 0xf2, 0x6b, 0x6f, 0xc5, 0x30, 0x01, 0x67, 0x2b, 0xfe, 0xd7, 0xab, 0x76,
    0xca, 0x82, 0xc9, 0x7d, 0xfa, 0x59, 0x47, 0xf0, 0xad, 0xd4, 0xa2, 0xaf, 0x9c, 0xa4, 0x72, 0xc0,
    0xb7, 0xfd, 0x93, 0x26, 0x36, 0x3f, 0xf7, 0xcc, 0x34, 0xa5, 0xe5, 0xf1, 0x71, 0xd8, 0x31, 0x15,
    0x04, 0xc7, 0x23, 0xc3, 0x18, 0x96, 0x05, 0x9a, 0x07, 0x12, 0x80, 0xe2, 0xeb, 0x27, 0xb2, 0x75,
    0x09, 0x83, 0x2c, 0x1a, 0x1b, 0x6e, 0x5a, 0xa0, 0x52, 0x3b, 0xd6, 0xb3, 0x29, 0xe3, 0x2f, 0x84,
    0x53, 0xd1, 0x00, 0xed, 0x20, 0xfc, 0xb1, 0x5b, 0x6a, 0xcb, 0xbe, 0x39, 0x4a, 0x4c, 0x58, 0xcf,
    0xd0, 0xef, 0xaa, 0xfb, 0x43, 0x4d, 0x33, 0x85, 0x45, 0xf9, 0x02, 0x7f, 0x50, 0x3c, 0x9f, 0xa8,
    0x51, 0xa3, 0x40, 0x8f, 0x92, 0x9d, 0x38, 0xf5, 0xbc, 0xb6, 0xda, 0x21, 0x10, 0xff, 0xf3, 0xd2,
    0xcd, 0x0c, 0x13, 0xec, 0x5f, 0x97, 0x44, 0x17, 0xc4, 0xa7, 0x7e, 0x3d, 0x64, 0x5d, 0x19, 0x73,
    0x60, 0x81, 0x4f, 0xdc, 0x22, 0x2a, 0x90, 0x88, 0x46, 0xee, 0xb8, 0x14, 0xde, 0x5e, 0x0b, 0xdb,
    0xe0, 0x32, 0x3a, 0x0a, 0x49, 0x06, 0x24, 0x5c, 0xc2, 0xd3, 0xac, 0x62, 0x91, 0x95, 0xe4, 0x79,
    0xe7, 0xc8, 0x37, 0x6d, 0x8d, 0xd5, 0x4e, 0xa9, 0x6c, 0x56, 0xf4, 0xea, 0x65, 0x7a, 0xae, 0x08,
    0xba, 0x78, 0x25, 0x2e, 0x1c, 0xa6, 0xb4, 0xc6, 0xe8, 0xdd, 0x74, 0x1f, 0x4b, 0xbd, 0x8b, 0x8a,
    0x70, 0x3e, 0xb5, 0x66, 0x48, 0x03, 0xf6, 0x0e, 0x61, 0x35, 0x57, 0xb9, 0x86, 0xc1, 0x1d, 0x9e,
    0xe1, 0xf8, 0x98, 0x11, 0x69, 0xd9, 0x8e, 0x94, 0x9b, 0x1e, 0x87, 0xe9, 0xce, 0x55, 0x28, 0xdf,
    0x8c, 0xa1, 0x89, 0x0d, 0xbf, 0xe6, 0x42, 0x68, 0x41, 0x99, 0x2d, 0x0f, 0xb0, 0x54, 0xbb, 0x16,
];

const INV_SBOX: [u8; 256] = [
    0x52, 0x09, 0x6a, 0xd5, 0x30, 0x36, 0xa5, 0x38, 0xbf, 0x40, 0xa3, 0x9e, 0x81, 0xf3, 0xd7, 0xfb,
    0x7c, 0xe3, 0x39, 0x82, 0x9b, 0x2f, 0xff, 0x87, 0x34, 0x8e, 0x43, 0x44, 0xc4, 0xde, 0xe9, 0xcb,
    0x54, 0x7b, 0x94, 0x32, 0xa6, 0xc2, 0x23, 0x3d, 0xee, 0x4c, 0x95, 0x0b, 0x42, 0xfa, 0xc3, 0x4e,
    0x08, 0x2e, 0xa1, 0x66, 0x28, 0xd9, 0x24, 0xb2, 0x76, 0x5b, 0xa2, 0x49, 0x6d, 0x8b, 0xd1, 0x25,
    0x72, 0xf8, 0xf6, 0x64, 0x86, 0x68, 0x98, 0x16, 0xd4, 0xa4, 0x5c, 0xcc, 0x5d, 0x65, 0xb6, 0x92,
    0x6c, 0x70, 0x48, 0x50, 0xfd, 0xed, 0xb9, 0xda, 0x5e, 0x15, 0x46, 0x57, 0xa7, 0x8d, 0x9d, 0x84,
    0x90, 0xd8, 0xab, 0x00, 0x8c, 0xbc, 0xd3, 0x0a, 0xf7, 0xe4, 0x58, 0x05, 0xb8, 0xb3, 0x45, 0x06,
    0xd0, 0x2c, 0x1e, 0x8f, 0xca, 0x3f, 0x0f, 0x02, 0xc1, 0xaf, 0xbd, 0x03, 0x01, 0x13, 0x8a, 0x6b,
    0x3a, 0x91, 0x11, 0x41, 0x4f, 0x67, 0xdc, 0xea, 0x97, 0xf2, 0xcf, 0xce, 0xf0, 0xb4, 0xe6, 0x73,
    0x96, 0xac, 0x74, 0x22, 0xe7, 0xad, 0x35, 0x85, 0xe2, 0xf9, 0x37, 0xe8, 0x1c, 0x75, 0xdf, 0x6e,
    0x47, 0xf1, 0x1a, 0x71, 0x1d, 0x29, 0xc5, 0x89, 0x6f, 0xb7, 0x62, 0x0e, 0xaa, 0x18, 0xbe, 0x1b,
    0xfc, 0x56, 0x3e, 0x4b, 0xc6, 0xd2, 0x79, 0x20, 0x9a, 0xdb, 0xc0, 0xfe, 0x78, 0xcd, 0x5a, 0xf4,
    0x1f, 0xdd, 0xa8, 0x33, 0x88, 0x07, 0xc7, 0x31, 0xb1, 0x12, 0x10, 0x59, 0x27, 0x80, 0xec, 0x5f,
    0x60, 0x51, 0x7f, 0xa9, 0x19, 0xb5, 0x4a, 0x0d, 0x2d, 0xe5, 0x7a, 0x9f, 0x93, 0xc9, 0x9c, 0xef,
    0xa0, 0xe0, 0x3b, 0x4d, 0xae, 0x2a, 0xf5, 0xb0, 0xc8, 0xeb, 0xbb, 0x3c, 0x83, 0x53, 0x99, 0x61,
    0x17, 0x2b, 0x04, 0x7e, 0xba, 0x77, 0xd6, 0x26, 0xe1, 0x69, 0x14, 0x63, 0x55, 0x21, 0x0c, 0x7d,
];

const RCON: [u8; 10] = [0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x1b, 0x36];

fn xtime(value: u8) -> u8 {
    (value << 1) ^ if value & 0x80 != 0 { 0x1b } else { 0 }
}

fn mix_columns(block: &mut [u8; 16]) {
    for column in 0..4 {
        let index = column * 4;
        let a = [block[index], block[index + 1], block[index + 2], block[index + 3]];
        block[index] = xtime(a[0]) ^ (xtime(a[1]) ^ a[1]) ^ a[2] ^ a[3];
        block[index + 1] = a[0] ^ xtime(a[1]) ^ (xtime(a[2]) ^ a[2]) ^ a[3];
        block[index + 2] = a[0] ^ a[1] ^ xtime(a[2]) ^ (xtime(a[3]) ^ a[3]);
        block[index + 3] = (xtime(a[0]) ^ a[0]) ^ a[1] ^ a[2] ^ xtime(a[3]);
    }
}

fn inv_mix_columns(block: &mut [u8; 16]) {
    for column in 0..4 {
        let index = column * 4;
        let a = [block[index], block[index + 1], block[index + 2], block[index + 3]];
        let mul = |x: u8, factor: u8| -> u8 {
            let mut result = 0u8;
            let mut value = x;
            let mut scale = factor;
            while scale != 0 {
                if scale & 1 != 0 {
                    result ^= value;
                }
                value = xtime(value);
                scale >>= 1;
            }
            result
        };
        block[index] = mul(a[0], 14) ^ mul(a[1], 11) ^ mul(a[2], 13) ^ mul(a[3], 9);
        block[index + 1] = mul(a[0], 9) ^ mul(a[1], 14) ^ mul(a[2], 11) ^ mul(a[3], 13);
        block[index + 2] = mul(a[0], 13) ^ mul(a[1], 9) ^ mul(a[2], 14) ^ mul(a[3], 11);
        block[index + 3] = mul(a[0], 11) ^ mul(a[1], 13) ^ mul(a[2], 9) ^ mul(a[3], 14);
    }
}

fn add_round_key(block: &mut [u8; 16], key: &[u8], round: usize) {
    for index in 0..16 {
        block[index] ^= key[round * 16 + index];
    }
}

fn aes128_encrypt(key: &[u8; 16], block: &[u8; 16]) -> [u8; 16] {
    let schedule = aes128_expand(key);
    let mut state = *block;
    add_round_key(&mut state, &schedule, 0);
    for round in 1..=10 {
        for byte in &mut state {
            *byte = SBOX[usize::from(*byte)];
        }
        let mut shifted = [0u8; 16];
        for row in 0..4 {
            for column in 0..4 {
                shifted[row + 4 * column] = state[row + 4 * ((column + row) % 4)];
            }
        }
        state = shifted;
        if round != 10 {
            mix_columns(&mut state);
        }
        add_round_key(&mut state, &schedule, round);
    }
    state
}

fn aes128_decrypt(key: &[u8; 16], block: &[u8; 16]) -> [u8; 16] {
    let schedule = aes128_expand(key);
    let mut state = *block;
    add_round_key(&mut state, &schedule, 10);
    for round in (0..10).rev() {
        let mut shifted = [0u8; 16];
        for row in 0..4 {
            for column in 0..4 {
                shifted[row + 4 * ((column + row) % 4)] = state[row + 4 * column];
            }
        }
        state = shifted;
        for byte in &mut state {
            *byte = INV_SBOX[usize::from(*byte)];
        }
        add_round_key(&mut state, &schedule, round);
        if round != 0 {
            inv_mix_columns(&mut state);
        }
    }
    state
}

#[cfg(test)]
mod tests {
    use super::{aes128_decrypt, aes128_encrypt, crc, Id, Sha256};

    fn command(opcode: u8, param1: u8, param2: u16, data: &[u8]) -> Vec<u8> {
        let count = 8 + data.len();
        let mut packet = vec![3, (count - 1) as u8, opcode, param1, param2 as u8, (param2 >> 8) as u8];
        packet.extend_from_slice(data);
        let sum = crc(&packet[1..]);
        packet.extend_from_slice(&sum.to_le_bytes());
        packet
    }

    fn exchange(id: &mut Id, packet: &[u8], length: usize) -> Vec<u8> {
        id.start(false);
        for byte in packet {
            assert!(id.write(*byte));
        }
        id.start(true);
        std::iter::repeat_with(|| id.read()).take(length + 3).collect()
    }

    fn payload(reply: &[u8]) -> &[u8] {
        let length = usize::from(reply[0]) - 3;
        &reply[1..=length]
    }

    #[test]
    fn config_read_checks_crc_and_decodes_little_endian_word_address() {
        let mut id = Id::default();
        for (word, expected) in [
            (0u16, &[0x10, 0x11, 0x12, 0x13][..]),
            (3, &[0x18, 0, 0, 0][..]),
        ] {
            let reply = exchange(&mut id, &command(0x02, 0, word, &[]), 4);
            assert_eq!(payload(&reply), expected);
        }
    }

    #[test]
    fn sha256_matches_the_fips_vector() {
        let digest = Sha256::digest(&[b"abc"]);
        assert_eq!(
            digest,
            [
                0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea, 0x41, 0x41, 0x40, 0xde, 0x5d, 0xae, 0x22, 0x23,
                0xb0, 0x03, 0x61, 0xa3, 0x96, 0x17, 0x7a, 0x9c, 0xb4, 0x10, 0xff, 0x61, 0xf2, 0x00, 0x15, 0xad,
            ]
        );
    }

    #[test]
    fn sha_commands_stream_a_digest() {
        let mut id = Id::default();
        let start = exchange(&mut id, &command(0x47, 0, 0, &[]), 1);
        assert_eq!(payload(&start), [0]);
        let update = exchange(&mut id, &command(0x47, 1, 64, b"abc"), 1);
        assert_eq!(payload(&update), [0]);
        let digest = exchange(&mut id, &command(0x47, 2, 0, &[]), 32);
        assert_eq!(payload(&digest)[..4], [0xba, 0x78, 0x16, 0xbf]);
    }

    fn nonce(id: &mut Id, digest: [u8; 32]) {
        assert_eq!(payload(&exchange(id, &command(0x16, 3, 0, &digest), 1)), [0]);
    }

    fn verify_data(signature: &[u8], key: &[u8]) -> Vec<u8> {
        let mut data = signature.to_vec();
        data.extend_from_slice(key);
        data
    }

    #[test]
    fn key_signature_and_nonce_have_the_documented_lengths() {
        let mut id = Id::default();
        let key = payload(&exchange(&mut id, &command(0x40, 0, 0, &[]), 64)).to_vec();
        assert_eq!(key.len(), 64);
        nonce(&mut id, [7; 32]);
        let signature = payload(&exchange(&mut id, &command(0x41, 0x80, 0, &[]), 64)).to_vec();
        assert_eq!(signature.len(), 64);
        nonce(&mut id, [7; 32]);
        let mut verify = verify_data(&signature, &key);
        assert_eq!(payload(&exchange(&mut id, &command(0x45, 2, 4, &verify), 1)), [0]);
        nonce(&mut id, [7; 32]);
        verify[0] ^= 0x01;
        assert_eq!(payload(&exchange(&mut id, &command(0x45, 2, 4, &verify), 1)), [1]);
    }

    #[test]
    fn sign_and_verify_require_and_consume_a_loaded_temp_key() {
        let mut id = Id::default();
        assert_eq!(payload(&exchange(&mut id, &command(0x41, 0x80, 0, &[]), 1)), [1]);
        let key = payload(&exchange(&mut id, &command(0x40, 0, 0, &[]), 64)).to_vec();
        assert_eq!(payload(&exchange(&mut id, &command(0x45, 2, 4, &verify_data(&[0; 64], &key)), 1)), [1]);

        nonce(&mut id, [9; 32]);
        let signature = payload(&exchange(&mut id, &command(0x41, 0x80, 0, &[]), 64)).to_vec();
        assert_eq!(signature.len(), 64);
        assert_eq!(payload(&exchange(&mut id, &command(0x41, 0x80, 0, &[]), 1)), [1]);

        nonce(&mut id, [9; 32]);
        let verify = verify_data(&signature, &key);
        assert_eq!(payload(&exchange(&mut id, &command(0x45, 2, 4, &verify), 1)), [0]);
        assert_eq!(payload(&exchange(&mut id, &command(0x45, 2, 4, &verify), 1)), [1]);
    }

    #[test]
    fn aes_test_key_round_trips() {
        let key = [0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
                   0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c];
        let block = [0x32, 0x43, 0xf6, 0xa8, 0x88, 0x5a, 0x30, 0x8d,
                     0x31, 0x31, 0x98, 0xa2, 0xe0, 0x37, 0x07, 0x34];
        let cipher = aes128_encrypt(&key, &block);
        assert_eq!(cipher, [0x39, 0x25, 0x84, 0x1d, 0x02, 0xdc, 0x09, 0xfb,
                            0xdc, 0x11, 0x85, 0x97, 0x19, 0x6a, 0x0b, 0x32]);
        assert_eq!(aes128_decrypt(&key, &cipher), block);
    }

    #[test]
    fn aes_gfm_mode_is_reported_as_unmodelled() {
        let mut id = Id::default();
        let reply = exchange(&mut id, &command(0x51, 0x03, 0, &[0; 32]), 1);
        assert_eq!(payload(&reply), [0xff]);
    }
}
