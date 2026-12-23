//! ESP32-P4 baseline JPEG decoder, ESP-IDF v5.5.4 (soc/esp32p4/register/hw_ver1/soc/jpeg_reg.h,
//! hal/jpeg_hal.c, esp_driver_jpeg/jpeg_decode.c) and ESP32-P4 rev 1.3 TRM chapter 33.
//! The guest parses SOF0, DQT, DHT and DRI and loads the registers. DMA2D feeds SOS through EOI.
use crate::device::{Device, WriteEffect};
use std::sync::OnceLock;

pub const BLOCK: u32 = 0x50086;
const CONFIG_RESET: u32 = 0x0040_8958;
const DEC_CONF_RESET: u32 = 0x5f03_0000;
const START: u32 = 1 << 1;
const LINK_LIST: u32 = 1 << 6;
const RESET: u32 = 1 | (1 << 24) | (1 << 25);
const DECODER: u32 = 1 << 31;
pub(crate) const DONE: u32 = 1;
pub(crate) const TX_EOF: u32 = 1 << 9;
const INT_MASK: u32 = 0x01ff_ffff;
const MAX_PIXELS: usize = 4096 * 4096;

#[derive(Clone, Copy)]
pub(crate) struct DecodeError(pub u32, pub &'static str);

const BAD_COMPONENT: DecodeError = DecodeError((1 << 21) | (1 << 2), "scan component ID");
const BAD_QUANT: DecodeError = DecodeError((1 << 21) | (1 << 5), "quantization table");
const BAD_SCAN: DecodeError = DecodeError((1 << 21) | (1 << 20), "invalid SOS header");
const NO_SCAN: DecodeError = DecodeError(1 << 23, "missing SOS marker");
const NO_EOI: DecodeError = DecodeError(1 << 19, "missing EOI marker");
const BAD_FRAME: DecodeError = DecodeError(1 << 18, "invalid frame or entropy data");
const UNSUPPORTED: DecodeError = DecodeError(1 << 15, "unsupported JPEG mode or marker");

/// Decoded raster, with subsampled Cb/Cr expanded to one sample per pixel. Color
/// pixels are stored Cr/Cb/Y (least to most significant byte for DMA2D's matrix).
pub(crate) struct Raster {
    pub width: usize,
    pub height: usize,
    pub sampling: u32, // 0 = 4:4:4, 1 = 4:2:2, 2 = 4:2:0, 3 = grayscale
    pub pixels: Vec<u8>,
    pub consumed: usize,
}

struct Table<const N: usize> {
    data: [u32; N],
    cursor: usize,
}
impl<const N: usize> Default for Table<N> {
    fn default() -> Self { Self { data: [0; N], cursor: 0 } }
}
impl<const N: usize> Table<N> {
    fn push(&mut self, word: u32) {
        self.data[self.cursor] = word;
        self.cursor = (self.cursor + 1) % N;
    }
    fn read(&self) -> u32 { self.data[self.cursor] }
}

#[derive(Default)]
struct Huffman {
    totals: Table<16>,
    minimum: Table<16>,
    symbols: Table<256>,
}
impl Huffman {
    fn symbol(&self, bits: &mut Entropy) -> Result<u8, DecodeError> {
        let mut code = 0;
        let mut previous = 0;
        for i in 0..16 {
            code = (code << 1) | bits.bit()?;
            let total = self.totals.data[i];
            let count = total.checked_sub(previous).filter(|_| total <= 256).ok_or(BAD_FRAME)?;
            let minimum = self.minimum.data[i] >> (15 - i);
            if let Some(index) = code.checked_sub(minimum).filter(|&index| index < count) {
                return Ok(self.symbols.data[(previous + index) as usize] as u8);
            }
            previous = total;
        }
        Err(BAD_FRAME)
    }
}

#[derive(Clone, Copy)]
struct Component {
    id: u8,
    x: usize,
    y: usize,
    quant: u8,
}
impl From<u32> for Component {
    fn from(word: u32) -> Self {
        Self { id: (word >> 16) as u8, x: (word >> 12 & 15) as usize, y: (word >> 8 & 15) as usize, quant: word as u8 }
    }
}

pub struct Jpeg {
    config: u32,
    dqt: u32,
    size: u32,
    decode_conf: u32,
    component: [u32; 4],
    dht: u32,
    quant: [Table<64>; 4],
    huff: [Huffman; 4], // DC0, AC0, DC1, AC1
    raw: u32,
    ena: u32,
    status: u32,
    blocks: u32,
    eco: [u32; 2],
    sys: u32,
    version: u32,
    held_reset: bool,
    pub(crate) pending: bool,
    dbg: bool,
}
impl Default for Jpeg {
    fn default() -> Self {
        Self {
            config: CONFIG_RESET, dqt: 0x0302_0100, size: 640 << 16 | 480,
            decode_conf: DEC_CONF_RESET, component: [0x1100; 4], dht: 0x1010,
            quant: Default::default(), huff: Default::default(),
            raw: 0, ena: 0, status: 0, blocks: 0, eco: [0, u32::MAX], sys: 0, version: 34673040,
            held_reset: false, pending: false, dbg: false,
        }
    }
}
impl Jpeg {
    pub fn pending(&self) -> bool { self.pending }

    pub fn set_reset(&mut self, reset: bool) {
        if reset && !self.held_reset { *self = Self { dbg: self.dbg, ..Self::default() }; }
        self.held_reset = reset;
    }

    fn reset_fsm(&mut self) {
        self.pending = false;
        self.status = 0;
        self.blocks = 0;
        for table in &mut self.quant { table.cursor = 0; }
        for table in &mut self.huff {
            table.totals.cursor = 0;
            table.minimum.cursor = 0;
            table.symbols.cursor = 0;
        }
    }

    pub(crate) fn fail(&mut self, error: DecodeError) {
        self.raw |= error.0;
        eprintln!("[jpeg] decode stopped: {}", error.1);
    }

    pub(crate) fn tx_eof(&mut self) { self.raw |= TX_EOF; }

    pub(crate) fn finish(&mut self, image: &Raster) {
        self.status = (image.sampling << 30) | (image.consumed as u32 & 0x03ff_ffff);
        self.blocks = (image.width * image.height / 64) as u32;
        self.raw |= DONE;
        if self.dbg {
            eprintln!("[jpeg] decoded {}x{} sampling={} from {} scan bytes", image.width, image.height, image.sampling, image.consumed);
        }
    }

    pub(crate) fn decode(&self, data: &[u8]) -> Result<Raster, DecodeError> {
        // The baseline scan path uses FIFO tables and normal byte stuffing. The various
        // encoder, debug and direct table-window modes have no data plane here.
        const REQUIRED: u32 = DECODER | (1 << 15) | (1 << 8) | (1 << 3);
        const UNSUPPORTED_CONFIG: u32 = (1 << 29) | (1 << 28) | (1 << 26) | (1 << 7);
        if self.config & REQUIRED != REQUIRED || self.config & UNSUPPORTED_CONFIG != 0 {
            return Err(UNSUPPORTED);
        }
        let count = (self.decode_conf >> 16 & 255) as usize;
        let components = self.component.map(Component::from);
        let sampling = match (count, components[0].x, components[0].y) {
            (1, 1, 1) => 3,
            (3, 1, 1) => 0,
            (3, 2, 1) => 1,
            (3, 2, 2) => 2,
            _ => return Err(UNSUPPORTED),
        };
        if components[1..count].iter().any(|c| c.x != 1 || c.y != 1) {
            return Err(UNSUPPORTED);
        }
        let width = (self.size >> 16) as usize;
        let height = (self.size & 0xffff) as usize;
        let mw = components[0].x * 8;
        let mh = components[0].y * 8;
        if width == 0 || height == 0 || !width.is_multiple_of(mw)
            || !height.is_multiple_of(mh) || width * height > MAX_PIXELS {
            return Err(BAD_FRAME);
        }

        let Some([0xff, 0xda, high, low, scan_count, ..]) = data.get(..5) else { return Err(NO_SCAN) };
        let len = usize::from(u16::from_be_bytes([*high, *low]));
        let scan = data.get(5..len + 2).ok_or(BAD_SCAN)?;
        if usize::from(*scan_count) != count || len != 6 + count * 2 { return Err(BAD_SCAN); }
        if scan[count * 2..] != [0, 63, 0] { return Err(UNSUPPORTED); }
        let mut plan = Vec::with_capacity(count);
        let mut seen = 0;
        for selector in scan[..count * 2].as_chunks::<2>().0 {
            let idx = components[..count].iter().position(|c| c.id == selector[0]).ok_or(BAD_COMPONENT)?;
            if seen & (1 << idx) != 0 { return Err(BAD_COMPONENT); }
            seen |= 1 << idx;
            let dc = self.huff_index(selector[1] >> 4, false)?;
            let ac = self.huff_index(selector[1] & 15, true)?;
            let q = self.quant_table(components[idx].quant)?;
            plan.push((idx, &self.huff[dc], &self.huff[ac], q));
        }

        let stride = if count == 1 { 1 } else { 3 };
        let mut pixels = vec![0; width * height * stride];
        let mut bits = Entropy { data, at: len + 2, byte: 0, remaining: 0 };
        let mut predict = [0; 3];
        let interval = (self.decode_conf & 0xffff) as usize;
        for mcu in 0..(width / mw) * (height / mh) {
            if interval != 0 && mcu != 0 && mcu % interval == 0 {
                let expected = 0xd0 + (((mcu / interval) - 1) & 7) as u8;
                if bits.marker() != Some(expected) {
                    return Err(DecodeError(1 << 7, "missing or out-of-order restart marker"));
                }
                predict = [0; 3];
            }
            let mut samples = [[0; 256]; 3];
            for &(idx, dc, ac, q) in &plan {
                let c = components[idx];
                for y in 0..c.y {
                    for x in 0..c.x {
                        let block = bits.block(dc, ac, q, &mut predict[idx])?;
                        for (row, values) in block.as_chunks::<8>().0.iter().enumerate() {
                            let off = ((y * 8 + row) * c.x + x) * 8;
                            samples[idx][off..off + 8].copy_from_slice(values);
                        }
                    }
                }
            }
            let x0 = mcu % (width / mw) * mw;
            let y0 = mcu / (width / mw) * mh;
            for y in 0..mh {
                for x in 0..mw {
                    let off = ((y0 + y) * width + x0 + x) * stride;
                    let luma = samples[0][y * mw + x];
                    if stride == 1 {
                        pixels[off] = luma;
                    } else {
                        let chroma = y / components[0].y * 8 + x / components[0].x;
                        pixels[off..off + 3].copy_from_slice(&[samples[2][chroma], samples[1][chroma], luma]);
                    }
                }
            }
        }
        if bits.marker() != Some(0xd9) { return Err(NO_EOI); }
        Ok(Raster { width, height, sampling, pixels, consumed: bits.at })
    }

    fn huff_index(&self, id: u8, ac: bool) -> Result<usize, DecodeError> {
        let shift = if ac { 8 } else { 0 };
        (0..2).find(|i| self.dht >> (shift + i * 4) & 15 == u32::from(id))
            .map(|i| i * 2 + usize::from(ac))
            .ok_or(DecodeError((1 << 21) | (1 << if ac { 4 } else { 3 }), "Huffman table ID"))
    }

    fn quant_table(&self, id: u8) -> Result<&[u32; 64], DecodeError> {
        let slot = self.dqt.to_le_bytes().iter().position(|&info| info & 15 == id).ok_or(BAD_QUANT)?;
        if self.dqt.to_le_bytes()[slot] >> 4 != 0 { return Err(UNSUPPORTED); }
        let table = &self.quant[slot].data;
        if table.iter().any(|&q| !(1..=255).contains(&q)) { return Err(BAD_QUANT); }
        Ok(table)
    }
}

impl Device for Jpeg {
    fn read(&mut self, off: u32) -> u32 {
        match off {
            0x00 => self.config,
            0x04 => self.dqt,
            0x08 => self.size,
            0x10..=0x1c => self.quant[((off - 0x10) / 4) as usize].read(),
            0x20 => self.decode_conf,
            0x24..=0x30 => self.component[((off - 0x24) / 4) as usize],
            0x34 => self.dht,
            0x38 => self.raw,
            0x3c => self.ena,
            0x40 => self.raw & self.ena,
            0x58..=0x74 => {
                let h = &self.huff[((off - 0x58) / 8) as usize];
                if off & 4 == 0 { h.totals.read() } else { h.symbols.read() }
            }
            0x78..=0x84 => self.huff[((off - 0x78) / 4) as usize].minimum.read(),
            0x88 => self.status,
            0xa0 => self.blocks,
            0xa4 => self.eco[0],
            0xa8 => self.eco[1],
            0xf8 => self.sys,
            0xfc => self.version,
            _ => 0,
        }
    }
    fn write(&mut self, off: u32, word: u32) -> WriteEffect {
        if self.held_reset { return WriteEffect::NONE; }
        match off {
            0x00 => {
                self.config = word & !(3 | LINK_LIST) | LINK_LIST;
                if word & RESET != 0 { self.reset_fsm(); }
                else if word & START != 0 { self.pending = true; }
            }
            0x04 => self.dqt = word,
            0x08 => self.size = word,
            0x10..=0x1c => self.quant[((off - 0x10) / 4) as usize].push(word),
            0x20 => self.decode_conf = word & 0x7eff_ffff | (1 << 24),
            0x24..=0x30 => self.component[((off - 0x24) / 4) as usize] = word & 0x00ff_ffff,
            0x34 => self.dht = word & 0xffff,
            0x38 => self.raw |= word & INT_MASK, // software set
            0x3c => self.ena = word & INT_MASK,
            0x44 => self.raw &= !word,
            0x58..=0x74 => {
                let h = &mut self.huff[((off - 0x58) / 8) as usize];
                if off & 4 == 0 { h.totals.push(word); } else { h.symbols.push(word); }
            }
            0x78..=0x84 => self.huff[((off - 0x78) / 4) as usize].minimum.push(word),
            0xa4 => self.eco[0] = word,
            0xa8 => self.eco[1] = word,
            0xf8 => self.sys = word & 0x8000_0000,
            0xfc => self.version = word & 0x0fff_ffff,
            _ => {}
        }
        WriteEffect::NONE
    }
    fn irq_sources(&self) -> u64 { u64::from(self.raw & self.ena != 0) }
    fn debug(&mut self, on: bool) { self.dbg = on; }
}

// ITU-T T.81 annex A, scan index to natural (row-major) coefficient index. ESP-IDF
// already puts the DQT coefficients into natural order when loading the FIFO.
const ZIGZAG: [usize; 64] = [
     0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];

struct Entropy<'a> {
    data: &'a [u8],
    at: usize,
    byte: u8,
    remaining: u8,
}
impl Entropy<'_> {
    fn marker(&mut self) -> Option<u8> {
        self.remaining = 0;
        if self.data.get(self.at) != Some(&0xff) { return None; }
        while self.data.get(self.at) == Some(&0xff) { self.at += 1; }
        let &marker = self.data.get(self.at)?;
        self.at += 1;
        Some(marker)
    }

    fn bit(&mut self) -> Result<u32, DecodeError> {
        if self.remaining == 0 {
            self.byte = *self.data.get(self.at).ok_or(NO_EOI)?;
            self.at += 1;
            if self.byte == 0xff {
                match self.data.get(self.at) {
                    Some(0) => self.at += 1,
                    Some(0xd0..=0xd7) => return Err(DecodeError(1 << 8, "unexpected restart position")),
                    Some(0xd9) => return Err(BAD_FRAME),
                    Some(_) => return Err(UNSUPPORTED),
                    None => return Err(NO_EOI),
                }
            }
            self.remaining = 8;
        }
        self.remaining -= 1;
        Ok(u32::from(self.byte >> self.remaining & 1))
    }

    fn extend(&mut self, size: u8) -> Result<i32, DecodeError> {
        if size == 0 { return Ok(0); }
        let mut value = 0;
        for _ in 0..size { value = (value << 1) | self.bit()? as i32; }
        if value < 1 << (size - 1) { value -= (1 << size) - 1; }
        Ok(value)
    }

    fn block(&mut self, dc: &Huffman, ac: &Huffman, quant: &[u32; 64], predict: &mut i32) -> Result<[u8; 64], DecodeError> {
        let size = dc.symbol(self)?;
        if size > 11 { return Err(BAD_FRAME); }
        *predict = predict.checked_add(self.extend(size)?).filter(|v| (-2048..=2047).contains(v)).ok_or(BAD_FRAME)?;
        let mut coeff = [0; 64];
        coeff[0] = *predict * quant[0] as i32;
        let mut at = 1;
        while at < 64 {
            let symbol = ac.symbol(self)?;
            if symbol == 0 { break; }
            let size = symbol & 15;
            at += usize::from(symbol >> 4);
            if at >= 64 || size > 10 || (size == 0 && symbol != 0xf0) { return Err(BAD_FRAME); }
            let i = ZIGZAG[at];
            coeff[i] = self.extend(size)? * quant[i] as i32;
            at += 1;
        }
        Ok(idct(&coeff))
    }
}

/// Separable 8x8 inverse DCT (ITU-T T.81 A.3.3). Flat blocks avoid the matrix multiply.
fn idct(input: &[i32; 64]) -> [u8; 64] {
    if input[1..].iter().all(|&v| v == 0) {
        return [(128.0 + f64::from(input[0]) / 8.0).round().clamp(0.0, 255.0) as u8; 64];
    }
    static BASIS: OnceLock<[[f64; 8]; 8]> = OnceLock::new();
    let basis = BASIS.get_or_init(|| std::array::from_fn(|x| std::array::from_fn(|u| {
        if u == 0 { 0.5 * std::f64::consts::FRAC_1_SQRT_2 }
        else { 0.5 * (((2 * x + 1) * u) as f64 * (std::f64::consts::PI / 16.0)).cos() }
    })));
    let temp: [[f64; 8]; 8] = std::array::from_fn(|row| std::array::from_fn(|x| {
        basis[x].iter().zip(&input[row * 8..][..8]).map(|(b, &k)| b * f64::from(k)).sum()
    }));
    std::array::from_fn(|i| {
        let x = i % 8;
        let v: f64 = basis[i / 8].iter().zip(temp.iter()).map(|(b, row)| b * row[x]).sum();
        (128.0 + v).round().clamp(0.0, 255.0) as u8
    })
}
