//! Packet-level LE 1M air link. The access address is unwhitened; the PDU
//! and its CRC travel together through the channel's whitening sequence.
use crate::ble_ccm::{Cipher, MIC_LEN};
use esp_soc::ble::peer::{ReadStep, UuidRead};
use std::collections::VecDeque;

pub(crate) const ADV_ACCESS_ADDRESS: u32 = 0x8e89bed6;
pub(crate) const ADV_CRC: u32 = 0x555555;
pub(crate) const IFS_US: u64 = 150;

pub(crate) fn airtime_us(pdu_bytes: usize) -> u64 {
    // Preamble, access address and CRC account for eight extra octets.
    (pdu_bytes as u64 + 8) * 8
}

pub(crate) struct Frame {
    pub(crate) channel: u8,
    pub(crate) aa: u32,
    pub(crate) start: u64,
    bytes: Vec<u8>,
}

impl Frame {
    pub(crate) fn transmit(channel: u8, aa: u32, init: u32, start: u64, pdu: &[u8]) -> Self {
        let mut bytes = pdu.to_vec();
        bytes.extend_from_slice(&crc(init, pdu).to_le_bytes()[..3]);
        whiten(channel, &mut bytes);
        Self {
            channel,
            aa,
            start,
            bytes,
        }
    }

    pub(crate) fn end(&self) -> u64 {
        self.start + airtime_us(self.bytes.len() - 3)
    }

    pub(crate) fn receive(&self, channel: u8, aa: u32, init: u32) -> Option<Vec<u8>> {
        if self.channel != channel || self.aa != aa {
            return None;
        }
        let mut bytes = self.bytes.clone();
        whiten(channel, &mut bytes);
        let length = bytes.len().checked_sub(3)?;
        let (pdu, received_crc) = bytes.split_at(length);
        if pdu.get(1).is_none_or(|&len| len as usize + 2 != length)
            || crc(init, pdu).to_le_bytes()[..3] != *received_crc
        {
            return None;
        }
        bytes.truncate(length);
        Some(bytes)
    }
}

fn crc(init: u32, pdu: &[u8]) -> u32 {
    // Core Vol 6 Part B §3.1. Shift right in the transmitted bit order.
    let mut state = init.reverse_bits() >> 8;
    for &byte in pdu {
        for bit in 0..8 {
            let feedback = (state ^ (u32::from(byte) >> bit)) & 1;
            state = (state >> 1) ^ (0xda6000 * feedback);
        }
    }
    state
}

fn whiten(channel: u8, bytes: &mut [u8]) {
    // Core Vol 6 Part B §3.2. Initialize with the RF channel, plus bit 6.
    let mut state = 0x40 | channel;
    for byte in bytes {
        for bit in 0..8 {
            let output = state & 1;
            *byte ^= output << bit;
            state = (state >> 1) ^ (0x44 * output);
        }
    }
}

pub(crate) fn channel(freq: u32) -> Option<u8> {
    // r_ble_phy_freq_to_chan: offsets in MHz from 2402.
    match freq {
        0 => Some(37),
        24 => Some(38),
        78 => Some(39),
        2..=22 if freq.is_multiple_of(2) => Some((freq / 2 - 1) as u8),
        26..=76 if freq.is_multiple_of(2) => Some((freq / 2 - 2) as u8),
        _ => None,
    }
}

pub(crate) fn scan_request(advertising: &[u8]) -> Vec<u8> {
    // Synthetic public identity for the virtual central. RxAdd follows TxAdd.
    let mut pdu = vec![3 | ((advertising[0] & 0x40) << 1), 12, 1, 0, 0, 0, 0, 2];
    pdu.extend_from_slice(&advertising[2..8]);
    pdu
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn radio_filters_channel_access_address_and_bad_crc() {
        let mut frame = Frame::transmit(39, ADV_ACCESS_ADDRESS, ADV_CRC, 100, &[0, 1, 0xfa]);
        assert_eq!(frame.end(), 188);
        assert_eq!(
            frame.receive(39, ADV_ACCESS_ADDRESS, ADV_CRC),
            Some(vec![0, 1, 0xfa])
        );
        assert_eq!(frame.receive(38, ADV_ACCESS_ADDRESS, ADV_CRC), None);
        assert_eq!(frame.receive(39, 0x12345678, ADV_CRC), None);
        frame.bytes[2] ^= 1;
        assert_eq!(frame.receive(39, ADV_ACCESS_ADDRESS, ADV_CRC), None);
    }
}

pub(crate) const DATA_ACCESS_ADDRESS: u32 = 0x9a328370;
pub(crate) const DATA_CRC: u32 = 0x123456;
const INTERVAL_US: u64 = 30_000;
const WIN_OFFSET: u64 = 6;
const HOP: u8 = 5;

pub(crate) fn connect_request(advertising: &[u8]) -> Vec<u8> {
    let mut pdu = scan_request(advertising);
    pdu[0] = (pdu[0] & 0xc0) | 5; // Legacy CONNECT_IND, CSA #1.
    pdu[1] = 34;
    pdu.extend_from_slice(&DATA_ACCESS_ADDRESS.to_le_bytes());
    pdu.extend_from_slice(&DATA_CRC.to_le_bytes()[..3]);
    pdu.extend_from_slice(&[1]); // 1.25 ms transmit window.
    pdu.extend_from_slice(&(WIN_OFFSET as u16).to_le_bytes());
    pdu.extend_from_slice(&((INTERVAL_US / 1250) as u16).to_le_bytes());
    pdu.extend_from_slice(&[0, 0, 200, 0]); // No latency, 2 s supervision.
    pdu.extend_from_slice(&[0xff, 0xff, 0xff, 0xff, 0x1f, HOP]);
    pdu
}

pub(crate) struct Central {
    anchor: u64,
    unmapped: u8,
    sequence: Sequence,
    outgoing: VecDeque<Vec<u8>>,
    sent_data: bool,
    sent_encrypted: bool,
    request: Option<AttRequest>,
    security: Security,
    version_sent: bool,
    stopping: bool,
    stopped: bool,
}

enum AttRequest {
    DiscoverAndRead(UuidRead),
    Read,
    Write,
}

impl AttRequest {
    fn response_opcode(&self) -> u8 {
        match self {
            Self::DiscoverAndRead(read) => read.expected(),
            Self::Read => 0x0b,
            Self::Write => 0x13,
        }
    }
}

// Fixed central SKD/IV halves make the scripted exchange reproducible.
// The peripheral supplies its own halves in LL_ENC_RSP.
const SKDM: [u8; 8] = [0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17];
const IVM: [u8; 4] = [0xa0, 0xa1, 0xa2, 0xa3];

#[derive(Default)]
enum Security {
    #[default]
    Clear,
    WaitingForEncResponse([u8; 16]),
    WaitingForStartRequest(Cipher),
    WaitingForStartResponse(EncryptedLink),
    Encrypted(EncryptedLink),
}

#[derive(Clone, Copy)]
struct EncryptedLink {
    cipher: Cipher,
    tx_counter: u64,
    rx_counter: u64,
}

impl Security {
    fn encrypted_link(&mut self) -> Option<&mut EncryptedLink> {
        match self {
            Self::WaitingForStartResponse(link) | Self::Encrypted(link) => Some(link),
            _ => None,
        }
    }

    fn pending(&self) -> bool {
        !matches!(self, Self::Clear | Self::Encrypted(_))
    }
}

#[derive(Default)]
pub(crate) struct Sequence {
    pub(crate) sn: u8,
    pub(crate) nesn: u8,
    pub(crate) sent: bool,
}

impl Sequence {
    pub(crate) fn header(&self, llid: u8) -> u8 {
        (llid & !0x0c) | (self.sn << 3) | (self.nesn << 2)
    }

    pub(crate) fn receive(&mut self, header: u8) -> (bool, bool) {
        let fresh = ((header >> 3) & 1) == self.nesn;
        let ack = self.sent && ((header >> 2) & 1) != self.sn;
        if fresh {
            self.nesn ^= 1;
        }
        if ack {
            self.sn ^= 1;
            self.sent = false;
        }
        (fresh, ack)
    }
}

impl Central {
    pub(crate) fn new(request_end: u64) -> Self {
        let mut outgoing = VecDeque::new();
        // Bluetooth 5.0, encryption (bit 0) only. This fixture stays
        // with legacy 1M and the default link-layer/ATT payload sizes.
        outgoing.push_back(vec![3, 9, 8, 1, 0, 0, 0, 0, 0, 0, 0]);
        Self {
            anchor: request_end + (WIN_OFFSET + 1) * 1250 + 625,
            unmapped: HOP,
            sequence: Sequence::default(),
            outgoing,
            sent_data: false,
            sent_encrypted: false,
            request: None,
            security: Security::Clear,
            version_sent: false,
            stopping: false,
            stopped: false,
        }
    }

    pub(crate) fn next_frame(&mut self, start: u64, end: u64, channel: u8) -> Option<Frame> {
        if self.stopped {
            return None;
        }
        if self.anchor < start {
            let missed = (start - self.anchor).div_ceil(INTERVAL_US);
            self.anchor += missed * INTERVAL_US;
            self.unmapped = ((u64::from(self.unmapped) + missed * u64::from(HOP)) % 37) as u8;
        }
        if self.anchor >= end || self.unmapped != channel {
            return None;
        }
        // The front stays queued until the guest acks it, so re-sending it is
        // the retransmission the link layer expects; a new queue entry must not
        // wait for an earlier one to be acknowledged first.
        let queued = self.outgoing.front();
        let mut pdu = queued.cloned().unwrap_or_else(|| vec![1, 0]);
        pdu[0] = self.sequence.header(pdu[0]);
        let mut encrypted = false;
        if pdu.len() > 2 {
            if let Some(link) = self.security.encrypted_link() {
                let body = link.cipher.seal(link.tx_counter, true, pdu[0], &pdu[2..]);
                pdu.truncate(2);
                pdu[1] = body.len() as u8;
                pdu.extend_from_slice(&body);
                encrypted = true;
            }
        }
        let frame = Frame::transmit(channel, DATA_ACCESS_ADDRESS, DATA_CRC, self.anchor, &pdu);
        if frame.end() > end {
            return None;
        }
        self.sent_data = queued.is_some();
        self.sent_encrypted = encrypted;
        self.sequence.sent = true;
        self.anchor += INTERVAL_US;
        self.unmapped = (self.unmapped + HOP) % 37;
        Some(frame)
    }

    pub(crate) fn start_encryption(&mut self, ltk: [u8; 16]) -> Result<(), String> {
        if !matches!(self.security, Security::Clear) {
            return Err("BLE link encryption is already active or pending".into());
        }
        if self.request.is_some() || self.stopping || self.stopped {
            return Err("BLE link is busy or disconnected".into());
        }
        // Zero Rand and EDIV select the fixture's pre-provisioned LTK.
        let mut body = vec![3];
        body.extend_from_slice(&[0; 10]);
        body.extend_from_slice(&SKDM);
        body.extend_from_slice(&IVM);
        self.control(&body);
        self.security = Security::WaitingForEncResponse(ltk);
        Ok(())
    }

    pub(crate) fn disconnect(&mut self) {
        if !self.stopping {
            self.control(&[2, 0x13]);
            self.stopping = true;
        }
    }

    pub(crate) fn stop(&mut self) {
        self.stopped = true;
    }

    pub(crate) fn start_read(&mut self, read: UuidRead) -> Result<(), String> {
        self.start_att(&read.request(), AttRequest::DiscoverAndRead(read))
    }

    pub(crate) fn read_handle(&mut self, handle: u16) -> Result<(), String> {
        self.start_att(&esp_soc::ble::peer::att_read(handle), AttRequest::Read)
    }

    pub(crate) fn start_write(&mut self, handle: u16, value: &[u8]) -> Result<(), String> {
        // ATT Write Request, within the default MTU (Command bounds the value to 20 bytes).
        let mut request = vec![0x12];
        request.extend_from_slice(&handle.to_le_bytes());
        request.extend_from_slice(value);
        self.start_att(&request, AttRequest::Write)
    }

    fn start_att(&mut self, pdu: &[u8], request: AttRequest) -> Result<(), String> {
        if self.security.pending() || self.stopping || self.stopped {
            return Err("BLE link is busy or disconnected".into());
        }
        if self.request.is_some() {
            return Err("a BLE ATT request is already pending".into());
        }
        self.att(pdu);
        self.request = Some(request);
        Ok(())
    }

    pub(crate) fn pending_att_request(&self) -> bool {
        self.request.is_some()
    }

    fn control(&mut self, body: &[u8]) {
        let mut pdu = vec![3, body.len() as u8];
        pdu.extend_from_slice(body);
        self.outgoing.push_back(pdu);
    }

    fn att(&mut self, body: &[u8]) {
        let mut pdu = vec![2, (4 + body.len()) as u8, body.len() as u8, 0, 4, 0];
        pdu.extend_from_slice(body);
        self.outgoing.push_back(pdu);
    }

    pub(crate) fn receive(&mut self, frame: &Frame) -> Option<String> {
        let mut pdu = frame.receive(frame.channel, DATA_ACCESS_ADDRESS, DATA_CRC)?;
        let fresh_packet = ((pdu[0] >> 3) & 1) == self.sequence.nesn;
        let mut mic = None;
        // The peripheral can repeat its clear START_ENC_REQ if the central's
        // first encrypted response has not reached it. The same SN must be
        // acknowledged without advancing a CCM counter.
        let repeated_start_request = matches!(self.security, Security::WaitingForStartResponse(_))
            && !fresh_packet && pdu[0] & 3 == 3 && pdu[1..] == [1, 5];
        if pdu.len() > 2 && !repeated_start_request {
            if let Some(link) = self.security.encrypted_link() {
                let packet_counter = if fresh_packet {
                    link.rx_counter
                } else {
                    link.rx_counter.checked_sub(1)?
                };
                let Some(body) = link.cipher.open(packet_counter, false, pdu[0], &pdu[2..]) else {
                    self.stopped = true;
                    return Some(format!("[ble-ccm] peer MIC failure counter={packet_counter} reason=0x3d"));
                };
                if fresh_packet {
                    link.rx_counter += 1;
                }
                pdu.truncate(2);
                pdu[1] -= MIC_LEN as u8;
                pdu.extend_from_slice(&body);
                mic = Some(packet_counter);
            }
        }
        let (fresh, ack) = self.sequence.receive(pdu[0]);
        if ack && self.sent_data {
            let sent = self.outgoing.pop_front()?;
            if self.sent_encrypted {
                if let Some(link) = self.security.encrypted_link() {
                    link.tx_counter += 1;
                }
            }
            if sent.starts_with(&[3, 2, 2]) {
                self.stopped = true;
            }
        }
        if !fresh {
            return None;
        }
        match pdu[0] & 3 {
            3 => match *pdu.get(2)? {
                2 => self.stopped = true,
                8 | 0x0e => self.control(&[9, 1, 0, 0, 0, 0, 0, 0, 0]),
                7 | 9 => (),
                0x0d | 0x11 => {
                    let reason = match pdu[2..] {
                        [0x0d, reason] | [0x11, 3, reason] => Some(reason),
                        _ => None,
                    };
                    if let Some(reason) = reason.filter(|_| self.security.pending()) {
                        self.security = Security::Clear;
                        return Some(format!("[ble-encryption] LL_ENC_REQ rejected reason=0x{reason:02x}"));
                    }
                }
                4 if pdu.len() == 15 => {
                    if let Security::WaitingForEncResponse(ltk) = self.security {
                        let cipher = Cipher::from_ll_halves(
                            ltk, SKDM, pdu[3..11].try_into().unwrap(),
                            IVM, pdu[11..15].try_into().unwrap(),
                        );
                        self.security = Security::WaitingForStartRequest(cipher);
                    }
                }
                5 if pdu.len() == 3 => {
                    // Core Vol 6 Part B §5.1.3.1: the peripheral sends the
                    // clear request. The central's response is encrypted with
                    // counter zero. Data remains gated until the peer responds.
                    if let Security::WaitingForStartRequest(cipher) = self.security {
                        self.security = Security::WaitingForStartResponse(EncryptedLink {
                            cipher, tx_counter: 0, rx_counter: 0,
                        });
                        self.control(&[6]);
                    }
                }
                6 if pdu.len() == 3 => {
                    if let Security::WaitingForStartResponse(link) = self.security {
                        self.security = Security::Encrypted(link);
                        return Some("[ble-encryption] started peer START_ENC_RSP MIC verified counter=0".into());
                    }
                }
                0x0c if !self.version_sent => {
                    self.version_sent = true;
                    self.control(&[0x0c, 9, 0xff, 0xff, 0, 0]);
                }
                0x0c => (),
                0x14 => self.control(&[0x15, 27, 0, 0x48, 1, 27, 0, 0x48, 1]),
                opcode => self.control(&[7, opcode]),
            },
            2 if pdu.get(3..6) == Some(&[0, 4, 0]) && pdu[2] as usize + 6 == pdu.len() => {
                let body = &pdu[6..];
                let request = self.request.take()?;
                // In-flight notifications and earlier discovery pages can arrive
                // ahead of the response. Keep waiting for the expected opcode.
                let opcode = body.first().copied();
                if opcode == Some(1) {
                    return Some(format!("[ble-att] ATT error {}", esp_soc::ble::peer::hex(body)));
                }
                if opcode != Some(request.response_opcode()) {
                    self.request = Some(request);
                    return None;
                }
                let value = match request {
                    AttRequest::Read => body[1..].to_vec(),
                    AttRequest::Write if body == [0x13] => return Some("[ble-att] write complete".into()),
                    AttRequest::Write => return Some("[ble-att] malformed Write Response".into()),
                    AttRequest::DiscoverAndRead(mut read) => match read.receive(body) {
                        Ok(ReadStep::Request(request)) => {
                            self.att(&request);
                            self.request = Some(AttRequest::DiscoverAndRead(read));
                            return mic.map(|counter| format!("[ble-ccm] peer MIC verified counter={counter}"));
                        }
                        Ok(ReadStep::Value(value)) => value,
                        Err(error) => return Some(format!("[ble-att] {error}")),
                    },
                };
                return Some(format!(
                    "[ble-att] value={} text={:?}{}",
                    esp_soc::ble::peer::hex(&value),
                    String::from_utf8_lossy(&value),
                    mic.map_or_else(String::new, |counter| format!(" MIC verified counter={counter}"))
                ));
            }
            _ => (),
        }
        mic.map(|counter| format!("[ble-ccm] peer MIC verified counter={counter}"))
    }
}

#[cfg(test)]
mod central_tests {
    use super::*;

    const LTK: [u8; 16] = [0x12; 16];
    const SKDP: [u8; 8] = [0x23; 8];
    const IVP: [u8; 4] = [0x34; 4];

    fn next(central: &mut Central) -> Vec<u8> {
        let channel = central.unmapped;
        central.next_frame(central.anchor, central.anchor + 1000, channel)
            .unwrap().receive(channel, DATA_ACCESS_ADDRESS, DATA_CRC).unwrap()
    }

    fn reply(central: &mut Central, pdu: &[u8]) -> Option<String> {
        central.receive(&Frame::transmit(5, DATA_ACCESS_ADDRESS, DATA_CRC, 0, pdu))
    }

    fn wait_for_start_response() -> (Central, Cipher) {
        let mut central = Central::new(0);
        assert_eq!(next(&mut central)[2], 8);
        reply(&mut central, &[0x07, 9, 9, 1, 0, 0, 0, 0, 0, 0, 0]);
        central.start_encryption(LTK).unwrap();
        let enc_req = next(&mut central);
        assert_eq!(&enc_req[1..13], &[23, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
        let mut enc_rsp = vec![0x0b, 13, 4];
        enc_rsp.extend_from_slice(&SKDP);
        enc_rsp.extend_from_slice(&IVP);
        assert!(reply(&mut central, &enc_rsp).is_none());
        assert!(matches!(central.security, Security::WaitingForStartRequest(_)));
        assert_eq!(next(&mut central), [1, 0]);
        let read = UuidRead::new([0; 16], [0; 16]);
        assert!(central.start_read(read).is_err());
        assert!(reply(&mut central, &[0x07, 1, 5]).is_none());

        let cipher = Cipher::from_ll_halves(LTK, SKDM, SKDP, IVM, IVP);
        let response = next(&mut central);
        assert_eq!(response[1], 5);
        assert_eq!(cipher.open(0, true, response[0], &response[2..]), Some(vec![6]));
        assert!(reply(&mut central, &[0x07, 1, 5]).is_none());
        assert_eq!(next(&mut central), response);
        (central, cipher)
    }

    #[test]
    fn central_subscribes_over_att_and_serializes_requests() {
        let mut central = Central::new(0);
        assert_eq!(next(&mut central)[2], 8);
        reply(&mut central, &[7, 9, 9, 1, 0, 0, 0, 0, 0, 0, 0]);

        central.start_write(0x1234, &[1, 0]).unwrap();
        assert!(central.pending_att_request());
        assert!(central.start_read(UuidRead::new([0; 16], [0; 16])).is_err());
        assert_eq!(&next(&mut central)[6..], &[0x12, 0x34, 0x12, 1, 0]);
        let ack = &[0x0a, 5, 1, 0, 4, 0, 0x13];
        assert_eq!(reply(&mut central, ack).as_deref(), Some("[ble-att] write complete"));
        assert!(!central.pending_att_request());
        assert!(reply(&mut central, ack).is_none());
        central.read_handle(0x1233).unwrap();
        assert!(central.start_write(0x1234, &[0, 0]).is_err());
        assert_eq!(&next(&mut central)[6..], &[0x0a, 0x33, 0x12]);
        assert!(reply(&mut central, &[0x06, 7, 3, 0, 4, 0, 0x1b, 0x33, 0x12]).is_none());
        let value = &[0x0e, 6, 2, 0, 4, 0, 0x0b, 0x42];
        assert!(reply(&mut central, value).unwrap().contains("value=42"));
    }

    #[test]
    fn central_requires_both_start_responses_before_encrypted_att() {
        let (mut central, cipher) = wait_for_start_response();
        assert!(central.start_read(UuidRead::new([0; 16], [0; 16])).is_err());
        let mut final_rsp = vec![0x0b, 5];
        final_rsp.extend(cipher.seal(0, false, final_rsp[0], &[6]));
        assert!(reply(&mut central, &final_rsp).unwrap().contains("started"));
        assert!(reply(&mut central, &final_rsp).is_none());

        central.start_read(UuidRead::new([0; 16], [0; 16])).unwrap();
        let att_req = next(&mut central);
        let att = cipher.open(1, true, att_req[0], &att_req[2..]).unwrap();
        assert_eq!(att[4], 6); // ATT Find By Type Value Request
    }

    #[test]
    fn central_stops_on_a_start_response_with_the_wrong_key() {
        let (mut central, mut wrong_cipher) = wait_for_start_response();
        wrong_cipher.key[0] ^= 1;
        let mut final_rsp = vec![0x0b, 5];
        final_rsp.extend(wrong_cipher.seal(0, false, final_rsp[0], &[6]));
        assert!(reply(&mut central, &final_rsp).unwrap().contains("MIC failure counter=0 reason=0x3d"));
        assert!(central.next_frame(central.anchor, central.anchor + 1000, central.unmapped).is_none());
        assert!(central.start_read(UuidRead::new([0; 16], [0; 16])).is_err());
    }
}
