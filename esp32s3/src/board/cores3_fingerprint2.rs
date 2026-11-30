//! Fingerprint2 packet peer for the CoreS3 Port A UART. Samples are
//! deterministic synthetic fixture inputs.
use std::collections::{BTreeMap, VecDeque};

use esp_soc::{json::Json, uart::{UartInput, UartRoute}};

use crate::periph::CPU_HZ;

const PREFIX: [u8; 6] = [0xef, 0x01, 0xff, 0xff, 0xff, 0xff];
const TX: u8 = 2;
const RX: u8 = 1;
const BAUD: u32 = 115_200;
const CHARACTER_CYCLES: u64 = (CPU_HZ * 10).div_ceil(BAUD as u64);
const TEMPLATE_BYTES: usize = 7262;
const WIDTH: usize = 80;
const HEIGHT: usize = 208;

#[derive(Default)]
pub(super) struct Fingerprint2 {
    present: Option<u8>,
    capture: Option<u8>,
    features: Option<(u8, u8)>,
    slots: BTreeMap<u16, Vec<u8>>,
    loaded: Vec<u8>,
    download: Vec<u8>,
    input: Vec<u8>,
    output: VecDeque<u8>,
    reply_at: Option<u64>,
    work_mode: u8,
    commands: u64,
    rejected: u64,
    captures: u64,
    features_made: u64,
    image_bytes: u64,
    uploaded_bytes: u64,
    downloaded_bytes: u64,
}

fn checksum(bytes: &[u8]) -> u16 {
    bytes.iter().fold(0u16, |sum, byte| sum.wrapping_add(u16::from(*byte)))
}

fn packet(output: &mut Vec<u8>, kind: u8, data: &[u8]) {
    let length = (data.len() as u16) + 2;
    let start = output.len() + PREFIX.len();
    output.extend_from_slice(&PREFIX);
    output.push(kind);
    output.extend_from_slice(&length.to_be_bytes());
    output.extend_from_slice(data);
    output.extend_from_slice(&checksum(&output[start..]).to_be_bytes());
}

fn ack(status: u8, data: &[u8]) -> Vec<u8> {
    let mut payload = Vec::with_capacity(1+data.len());
    payload.push(status);
    payload.extend_from_slice(data);
    let mut output = Vec::new();
    packet(&mut output, 7, &payload);
    output
}

fn synthetic_template(sample: u8) -> Vec<u8> {
    let mut result = Vec::with_capacity(TEMPLATE_BYTES);
    result.push(sample);
    result.extend((1..TEMPLATE_BYTES).map(|index| (index.wrapping_mul(37) as u8) ^ sample));
    result
}

impl Fingerprint2 {
    pub fn input(&mut self, action: &str) -> bool {
        self.present = match action {
            "sample-a" => Some(0xa1),
            "sample-b" => Some(0xa2),
            "release" => None,
            _ => return false,
        };
        true
    }

    pub fn transmit(&mut self, cycle: u64, route: UartRoute, byte: u8) {
        if route.port != 2 || !route.transmits_on(TX) || !route.matches_baud(BAUD) { return; }
        self.input.push(byte);
        let len = self.input.len();
        if len <= PREFIX.len() && self.input != PREFIX[..len] {
            self.input.clear();
            if byte == PREFIX[0] { self.input.push(byte); }
            return;
        }
        if len < 9 { return; }
        let body = usize::from(u16::from_be_bytes([self.input[7],self.input[8]]));
        if !(3..=1010).contains(&body) { self.rejected += 1; self.input.clear(); return; }
        let length = 9 + body;
        if len < length { return; }
        let packet = std::mem::take(&mut self.input);
        let content = &packet[6..length-2];
        let expected = u16::from_be_bytes([packet[length-2],packet[length-1]]);
        if content[0] != 1 || checksum(content) != expected || self.reply_at.is_some() {
            self.rejected += 1;
            return;
        }
        self.commands += 1;
        self.output = self.command(&packet[9..length-2]).into();
        self.reply_at = Some(cycle.saturating_add(CHARACTER_CYCLES * 2));
    }

    pub fn deadline(&self) -> Option<u64> { self.reply_at }
    pub fn receive(&mut self, cycle: u64) -> Option<UartInput> {
        let due = self.reply_at?;
        if cycle < due { return None; }
        let count = ((cycle - due) / CHARACTER_CYCLES + 1).min(self.output.len() as u64);
        let data = self.output.drain(..count as usize).collect();
        self.reply_at = (!self.output.is_empty()).then(|| due.saturating_add(count * CHARACTER_CYCLES));
        Some(UartInput::new(RX, BAUD, data))
    }

    fn command(&mut self, data: &[u8]) -> Vec<u8> {
        match data {
            [0xd4 | 0x35] => ack(0, &[]),
            [0xd2, mode @ 0..=1] => { self.work_mode = *mode; ack(0, &[]) }
            [0xd3] => ack(0, &[self.work_mode]),
            [0xd7] => ack(0, &[1]),
            [0x01 | 0x29] => {
                if let Some(sample) = self.present {
                    self.capture = Some(sample);
                    self.captures += 1;
                    ack(0, &[])
                } else { ack(2, &[]) }
            }
            [0x02] => {
                let Some(sample) = self.capture else { return ack(6, &[]); };
                let count = self.features.filter(|(prior,_)| *prior == sample).map_or(1, |(_,count)| count.saturating_add(1));
                self.features = Some((sample,count));
                self.features_made += 1;
                ack(0, &[])
            }
            [0x05] => {
                let Some((sample,2..)) = self.features.take() else { return ack(10, &[]); };
                self.loaded = synthetic_template(sample);
                ack(0, &[])
            }
            [0x06, 1, hi, lo] if self.loaded.len() == TEMPLATE_BYTES => {
                let id = u16::from_be_bytes([*hi,*lo]);
                if id >= 100 { return ack(11, &[]); }
                self.slots.insert(id,self.loaded.clone());
                ack(0, &[])
            }
            [0x07, 2, hi, lo] => {
                let Some(bytes) = self.slots.get(&u16::from_be_bytes([*hi,*lo])) else { return ack(12, &[]); };
                self.loaded = bytes.clone();
                ack(0, &[])
            }
            [0x0c, hi, lo, 0, 1] => {
                let removed = self.slots.remove(&u16::from_be_bytes([*hi,*lo])).is_some();
                ack(if removed { 0 } else { 16 }, &[])
            }
            [0x04, 1, a, b, c, d] => {
                let start = u16::from_be_bytes([*a,*b]);
                let end = start.saturating_add(u16::from_be_bytes([*c,*d]));
                let Some((sample,_)) = self.features.take() else { return ack(9, &[]); };
                if let Some((&id,_)) = self.slots.range(start..end).find(|(_,value)| value.first() == Some(&sample)) {
                    let [hi,lo] = id.to_be_bytes();
                    ack(0, &[hi,lo,0,90])
                } else { ack(9, &[]) }
            }
            [0x0a] => self.image(),
            [0x7a, a, b, c, d] => self.upload([*a,*b],[*c,*d]),
            [0x7b, a, b, c, d, payload @ ..] => self.download([*a,*b],[*c,*d],payload),
            _ => ack(1, &[]),
        }
    }

    fn image(&mut self) -> Vec<u8> {
        let Some(sample) = self.capture else { return ack(2, &[]); };
        let pixels: Vec<u8> = (0..WIDTH*HEIGHT/2).map(|index| {
            let x = 2 * (index % (WIDTH/2));
            let y = index / (WIDTH/2);
            let tone = (x/8 + y/16 + usize::from(sample)) as u8 & 15;
            tone << 4 | tone
        }).collect();
        let mut output = ack(0, &[]);
        for (i, chunk) in pixels.chunks(128).enumerate() {
            let last = (i+1)*128 >= pixels.len();
            packet(&mut output, if last { 8 } else { 2 }, chunk);
        }
        self.image_bytes += pixels.len() as u64;
        output
    }

    fn upload(&mut self, offset: [u8;2], count: [u8;2]) -> Vec<u8> {
        let start = usize::from(u16::from_be_bytes(offset));
        let length = usize::from(u16::from_be_bytes(count));
        if !(1..=1000).contains(&length) { return ack(1, &[]); }
        let Some(bytes) = self.loaded.get(start..start+length) else { return ack(12, &[]); };
        let mut response = count.to_vec();
        response.extend_from_slice(bytes);
        self.uploaded_bytes += bytes.len() as u64;
        ack(0,&response)
    }

    fn download(&mut self, offset: [u8;2], count: [u8;2], data: &[u8]) -> Vec<u8> {
        let start = usize::from(u16::from_be_bytes(offset));
        let length = usize::from(u16::from_be_bytes(count));
        if start == 0 { self.download.clear(); }
        if data.len()!=length || !(1..=1000).contains(&length) || self.download.len()!=start
            || start+length>TEMPLATE_BYTES { return ack(1, &[]); }
        self.download.extend_from_slice(data);
        self.downloaded_bytes += length as u64;
        if self.download.len() == TEMPLATE_BYTES {
            self.loaded = std::mem::take(&mut self.download);
        }
        ack(0,&[])
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("commands", Json::counter(self.commands)),
            ("rejected", Json::counter(self.rejected)),
            ("captures", Json::counter(self.captures)),
            ("features", Json::counter(self.features_made)),
            ("present", Json::Bool(self.present.is_some())),
            ("image-bytes", Json::counter(self.image_bytes)),
            ("uploaded-bytes", Json::counter(self.uploaded_bytes)),
            ("downloaded-bytes", Json::counter(self.downloaded_bytes)),
            ("stored-slots", Json::Arr(self.slots.keys().map(|id| Json::Int(i64::from(*id))).collect())),
        ])
    }
}
