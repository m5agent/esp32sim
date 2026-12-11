//! C6 BLE link-controller scheduler and legacy advertising DMA.
//! The offsets are inferred from the C6 controller library in ESP-IDF v5.5.5
//! (`components/bt/controller/lib_esp32c6`); the C3 uses a different scheduler.
use crate::ble_air::{self, ADV_ACCESS_ADDRESS, ADV_CRC, Frame, IFS_US};
use crate::ble_ccm::{COUNTER_MASK, Cipher, MIC_LEN};
use crate::periph::CPU_HZ;
use esp_periph::{Device, RegRam, WriteEffect};
use esp_soc::json::Json;
use std::collections::VecDeque;

const CYCLES_PER_US: u64 = CPU_HZ / 1_000_000;
// IDF v5.5.5 r_ble_phy_get_actual_tx_time subtracts the 1M PHY mode
// packet-start offset (40 us) plus the RX address delay (4 us).
const RX_SYNC_OFFSET_US: u32 = 40 + 4;

const START: u32 = 0x028;
const STOP: u32 = 0x02c;
const CLOCK_ENABLE: u32 = 0x030;
const INT_ENABLE: u32 = 0x304;
const INT_CLEAR: u32 = 0x308;
const INT_STATUS: u32 = 0x30c;
const INT2_CLEAR: u32 = 0x318;
const INT2_STATUS: u32 = 0x31c;
const PUBLIC_ADDR: u32 = 0x80c;
const NEXT_ENTRY: u32 = 0x8fc;
const CURRENT_ENTRY: u32 = 0x900;
const PREVIOUS_ENTRY: u32 = 0x904;
const ENTRY_LOCK: u32 = 0x90c;
const CLOCK_VALUE: u32 = 0x924;
pub(crate) const CLOCK_LOAD: u32 = 0x928;
const CLOCK_PRESET: u32 = 0x92c;
// r_ble_lll_sched_get_realtime_info and ble_hw_rst_soft_lc_wb read the last
// transmitted and received buffer pointers and the PHY link status.
const REALTIME_TX: u32 = 0x960;
const REALTIME_RX: u32 = 0x964;
const PHY_STATUS: u32 = 0x550;

const REQUEST: u32 = 1 << 31;
// r_ble_lll_sched_update_cur_entry checks bit 29 after the busy bit. Until
// the current pointer is valid it treats the writeback pointer as current.
const CURRENT_VALID: u32 = 1 << 29;
const PTR_MASK: u32 = (1 << 20) - 1;
const EVENT_END: u32 = 1 << 21;
const ENTRY_RESULT: u32 = 40;
// Bit 27 is inverted by r_ble_lll_current_rx_info_get.
const RX_IDLE: u32 = 1 << 27;
const TX_IDLE: u32 = 1 << 26;
const FIRST_RX: u32 = 1 << 11;
const TX_ENCRYPT: u32 = 1 << 28;
const RX_DECRYPT: u32 = 1 << 29;
const MIC_FAILURE: u32 = 1 << 28; // schedule link-state word +16
const CONNECT_ACCEPTED: u32 = 1 << 21;

#[derive(Default)]
enum Event {
    #[default]
    Start,
    Request(Frame),
    ScanResponse {
        channel: u8,
        start: u64,
    },
    CentralReceive(Frame),
    PeripheralSend {
        channel: u8,
        start: u64,
    },
    End(u32),
}

#[derive(Default)]
pub(crate) struct BleMac {
    ram: RegRam,
    state: Option<Box<State>>,
    trace: Option<Box<Trace>>,
    clock_load_on_etm: bool,
}

#[derive(Default)]
struct Trace {
    lines: VecDeque<String>,
    dropped: u64,
}

impl Trace {
    fn push(&mut self, line: String) {
        if self.lines.len() == 128 {
            self.lines.pop_front();
            self.dropped += 1;
        }
        self.lines.push_back(line);
    }
}

#[derive(Default)]
struct State {
    observe: bool,
    now: u64,
    clock_base: u32,
    clock_at: u64,
    clock_capture: Option<u32>,
    clock_load_pending: bool,
    irq: u32,
    current: u32,
    previous: u32,
    deadline: Option<u64>,
    event: Event,
    scan: bool,
    connect: bool,
    peer: Option<ble_air::Central>,
    peripheral: ble_air::Sequence,
    tx_descriptor: Option<u32>,
    acknowledged_tx: Option<u32>,
    software_rx_source: Option<u32>,
    rx_counter: u64,
    realtime: (u32, u32),
    pending_read: Option<esp_soc::ble::peer::UuidRead>,
}

impl State {
    fn load_clock(&mut self, at: u64, value: u32) {
        self.clock_base = value;
        self.clock_at = at;
        self.clock_capture = None;
        self.clock_load_pending = false;
        if self.deadline.is_some() && matches!(self.event, Event::Start) {
            self.deadline = Some(at);
        }
    }

    fn clock_value(&self, now: u64) -> u32 {
        self.clock_base
            .wrapping_add(((now - self.clock_at) / CYCLES_PER_US) as u32)
    }
}

struct Advertising<'a> {
    channel: u8,
    header: u8,
    addr: [u8; 6],
    data: &'a [u8],
}

impl Advertising<'_> {
    fn pdu(&self) -> Vec<u8> {
        let mut pdu = Vec::with_capacity(8 + self.data.len());
        pdu.extend_from_slice(&[self.header, (self.data.len() + 6) as u8]);
        pdu.extend_from_slice(&self.addr);
        pdu.extend_from_slice(self.data);
        pdu
    }
}

pub(crate) struct Dma<'a> {
    pub(crate) bytes: &'a mut [u8],
    /// The inclusive range to invalidate if a guest aliases DMA RAM to code.
    pub(crate) written: Option<(u32, u32)>,
}

impl Dma<'_> {
    fn write(&mut self, ptr: u32, bytes: &[u8]) {
        let ptr = ptr & PTR_MASK;
        let end = ptr + bytes.len() as u32;
        self.bytes[ptr as usize..end as usize].copy_from_slice(bytes);
        let (lo, hi) = self.written.unwrap_or((ptr, end));
        self.written = Some((ptr.min(lo), end.max(hi)));
    }
}

fn word(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap())
}

// The C6 controller uses 20-bit byte pointers into its DMA SRAM region. Reject
// null, unaligned, and out-of-range pointers before following guest links.
fn dma(sram: &[u8], ptr: u32, len: usize) -> Option<&[u8]> {
    let offset = (ptr & PTR_MASK) as usize;
    if offset == 0 || offset & 3 != 0 {
        return None;
    }
    sram.get(offset..offset + len)
}

impl BleMac {
    pub(crate) fn enable(&mut self, observe: bool) {
        self.state = Some(Box::new(State {
            observe,
            ..State::default()
        }));
    }
    pub(crate) fn enabled(&self) -> bool {
        self.state.is_some()
    }
    pub(crate) fn scan(&mut self, enabled: bool) {
        if let Some(s) = &mut self.state {
            s.scan = enabled;
        }
    }
    pub(crate) fn capture(&mut self) {
        self.trace = Some(Box::default());
    }
    pub(crate) fn transfer_capture(&mut self, previous: &mut Self) {
        self.trace = previous.trace.take();
    }
    pub(crate) fn observation(&self) -> Option<Json> {
        let trace = self.trace.as_ref()?;
        Some(Json::object([
            ("active-scan", Json::Bool(self.scanning())),
            ("dropped", Json::counter(trace.dropped)),
            (
                "events",
                Json::Arr(trace.lines.iter().cloned().map(Json::Str).collect()),
            ),
        ]))
    }
    pub(crate) fn scanning(&self) -> bool {
        self.state.as_ref().is_some_and(|s| s.scan)
    }
    pub(crate) fn command(&mut self, command: &str) -> Result<(), String> {
        use esp_soc::ble::peer::Command;
        let s = self.state.as_mut().ok_or("full BLE is disabled")?;
        match command.parse()? {
            Command::Connect if s.peer.is_none() => s.connect = true,
            Command::Connect => return Err("central is already connected".into()),
            Command::EncryptLtk(ltk) => s
                .peer
                .as_mut()
                .ok_or("central is not connected")?
                .start_encryption(ltk)?,
            Command::Disconnect => s
                .peer
                .as_mut()
                .ok_or("central is not connected")?
                .disconnect(),
            Command::CentralStop => s.peer.as_mut().ok_or("central is not connected")?.stop(),
            Command::Read(handle) => s
                .peer
                .as_mut()
                .ok_or("central is not connected")?
                .read_handle(handle)?,
            Command::Write(handle, value) => s
                .peer
                .as_mut()
                .ok_or("central is not connected")?
                .start_write(handle, &value)?,
            Command::ReadUuid(service, characteristic) => {
                let read = esp_soc::ble::peer::UuidRead::new(service, characteristic);
                if let Some(peer) = s.peer.as_mut() {
                    peer.start_read(read)?;
                } else if s.pending_read.is_none() {
                    s.pending_read = Some(read);
                } else {
                    return Err("a BLE read is already pending".into());
                }
            }
            _ => {
                return Err(
                    "C6 full BLE supports connect, disconnect, central-stop, encrypt-ltk, encrypt-test-bond, read, read-uuid, write and subscribe".into(),
                );
            }
        }
        Ok(())
    }
    pub(crate) fn ccm_received(&mut self, source: u32, counter: u64, authenticated: bool) {
        let Some(s) = self.state.as_mut() else { return };
        // IDF v5.5.5 r_ble_lll_conn_decrypt_cipher_data authenticates the
        // first START_ENC_RSP through the AES DMA before enabling link RX.
        // Match the packet in the guest RX buffer before advancing its counter.
        if s.software_rx_source != Some(source & PTR_MASK) {
            return;
        }
        s.software_rx_source = None;
        if authenticated {
            s.rx_counter = counter + 1;
        }
        if s.observe {
            let result = if authenticated { "verified" } else { "failure" };
            Self::note(&mut self.trace, format!("[ble-ccm] controller DMA MIC {result} counter={counter}"));
        }
    }

    pub(crate) fn pending_commands(&self) -> usize {
        self.state.as_ref().map_or(0, |s| {
            usize::from(s.connect)
                + usize::from(
                    s.pending_read.is_some()
                        || s.peer.as_ref().is_some_and(ble_air::Central::pending_att_request),
                )
        })
    }
    pub(crate) fn observing(&self) -> bool {
        self.state.as_ref().is_some_and(|s| s.observe)
    }
    pub(crate) fn reset(&mut self, now: u64) {
        self.clock_load_on_etm = false;
        if let Some(s) = self.state.as_mut() {
            **s = State {
                observe: s.observe,
                scan: s.scan,
                connect: s.connect,
                now,
                clock_at: now,
                ..State::default()
            };
            self.ram = RegRam::new();
        }
    }
    pub(crate) fn set_now(&mut self, now: u64) {
        if let Some(s) = &mut self.state {
            s.now = now;
        }
    }

    pub(crate) fn set_clock_load_trigger(&mut self, on_etm: bool) {
        self.clock_load_on_etm = on_etm;
    }

    pub(crate) fn apply_rtc_edges(&mut self, now: u64, edges: crate::ble_rtc::ClockEdges) {
        let Some(s) = &mut self.state else { return; };
        let capture = edges.capture.map(|age| now - age);
        let load = edges.load.filter(|_| s.clock_load_pending).map(|age| now - age);
        if let Some(at) = capture.filter(|at| load.is_none_or(|load| *at <= load)) {
            s.clock_capture = Some(s.clock_value(at));
        }
        if let Some(at) = load {
            s.load_clock(at, self.ram.read(CLOCK_PRESET));
            if let Some(at) = capture.filter(|&capture| capture > at) {
                s.clock_capture = Some(s.clock_value(at));
            }
        }
    }

    pub(crate) fn deadline(&self) -> Option<u64> {
        let s = self.state.as_ref()?;
        s.deadline.filter(|_| {
            self.ram.read(ENTRY_LOCK) & REQUEST == 0 || !matches!(s.event, Event::Start)
        })
    }

    fn advertising<'a>(
        &self,
        entry: &[u8],
        sram: &'a [u8],
        response: bool,
    ) -> Option<Advertising<'a>> {
        // r_ble_lll_adv_sched_first_pri_event: frequency code in [14:8].
        let channel = match (word(entry, 20) >> 8) & 0x7f {
            0 => 37,
            24 => 38,
            78 => 39,
            _ => return None,
        };
        // r_ble_lll_adv_alloc_sch_items inserts the link-state pointer at +4.
        // r_ble_lll_adv_reset_link_state uses its +0 for (TX buffer header + 4),
        // +36[25:24] for own address kind and +48 for the access address.
        let link = dma(sram, word(entry, 4), 52)?;
        if word(link, 48) != ADV_ACCESS_ADDRESS {
            return None;
        }
        let own_addr = (word(link, 36) >> 24) & 3;
        if own_addr > 1 {
            return None;
        }
        let tx = dma(sram, word(link, if response { 4 } else { 0 }), 8)?;
        let packet = dma(sram, word(tx, 4), 18)?;
        // The legacy TX buffer holds the LL header and AD data; the hardware
        // inserts AdvA from the address registers (r_ble_phy_set_dev_address).
        let header = packet[16];
        let length = packet[17] as usize;
        if !(if response {
            header & 0xf == 4
        } else {
            matches!(header & 0xf, 0 | 2 | 6)
        }) || !(6..=37).contains(&length)
        {
            return None;
        }
        let data = &dma(sram, word(tx, 4), 18 + length - 6)?[18..];
        let reg = PUBLIC_ADDR + own_addr * 8;
        let mut addr = [0; 6];
        addr[..4].copy_from_slice(&self.ram.read(reg).to_le_bytes());
        addr[4..].copy_from_slice(&self.ram.read(reg + 4).to_le_bytes()[..2]);
        Some(Advertising {
            channel,
            header: (header & !(1 << 6)) | ((own_addr as u8) << 6),
            addr,
            data,
        })
    }

    fn note(trace: &mut Option<Box<Trace>>, line: String) {
        if let Some(trace) = trace {
            trace.push(line);
        } else {
            eprintln!("{line}");
        }
    }

    fn observe(
        trace: &mut Option<Box<Trace>>,
        enabled: bool,
        who: &str,
        frame: &Frame,
        pdu: &[u8],
    ) {
        if enabled {
            Self::note(
                trace,
                format!(
                    "[ble-{who}] rx channel={} us={} aa={:08x} pdu={}",
                    frame.channel,
                    frame.start,
                    frame.aa,
                    esp_soc::ble::peer::hex(pdu)
                ),
            );
        }
    }

    /// Write the packet into the guest's current RX DMA header. The descriptor
    /// points four bytes past its software header, just like the TX descriptor.
    fn receive(
        mem: &mut Dma<'_>,
        link_ptr: u32,
        pdu: &[u8],
        tick: u32,
        freq: u32,
        counter: Option<u64>,
        realtime: &mut (u32, u32),
    ) -> Option<u32> {
        let link = dma(mem.bytes, link_ptr, 52)?;
        let mut rx_ptr = word(link, 8);
        if usize::from(pdu[1]) > ((rx_ptr >> 20) & 0xff) as usize {
            return None;
        }

        let mut desc = dma(mem.bytes, rx_ptr, 8)?;
        // r_ble_lll_adv_alloc_rxbuf begins with a header without a payload
        // buffer; this is the guest's insertion sentinel.
        if word(desc, 4) & PTR_MASK == 0 {
            rx_ptr = word(desc, 0);
            desc = dma(mem.bytes, rx_ptr, 8)?;
        }
        let buffer_ptr = word(desc, 4);
        let buffer = dma(mem.bytes, buffer_ptr, 28 + pdu.len())?;
        // The controller's allocator marks a free RX buffer with these
        // sentinels; a buffer the guest has not released is left alone.
        if word(buffer, 12) & 0xffffff != 0xffffff || word(buffer, 24) & 0xffff != 0xffff {
            return None;
        }

        // r_ble_lll_get_rxed_buffer detects RX by these fields changing
        // from their sentinel values. r_ble_lll_adv_rx_process reads RSSI,
        // sync timestamp, resolving pointer, rate and frequency, then LL PDU.
        let mut metadata = [0; 28];
        if let Some(counter) = counter {
            metadata[..8].copy_from_slice(&counter.to_le_bytes());
        }
        metadata[15] = (-40i8) as u8;
        metadata[16..20].copy_from_slice(&tick.wrapping_add(RX_SYNC_OFFSET_US).to_le_bytes());
        metadata[20..24].copy_from_slice(&PTR_MASK.to_le_bytes());
        metadata[24..28].copy_from_slice(&(freq << 16).to_le_bytes());
        mem.write(buffer_ptr, &metadata);
        mem.write((buffer_ptr & PTR_MASK) + 28, pdu);
        let link = dma(mem.bytes, link_ptr, 52)?;
        // The advertising chain owns its cursor: it is advanced here and the
        // idle bit marks "nothing pending" for r_ble_lll_get_rxed_buffer. A
        // connection controller advances its own cursor after consuming the
        // descriptor, and r_ble_lll_current_rx_info_get reports a pending
        // buffer as the inverted RX_IDLE bit.
        let advertising = word(link, 48) == ADV_ACCESS_ADDRESS;
        let next = if advertising { word(dma(mem.bytes, rx_ptr, 8)?, 0) & PTR_MASK } else { 0 };
        let cursor = (word(link, 8) & !PTR_MASK)
            | if advertising && next != 0 { next } else { rx_ptr & PTR_MASK };
        let flags = if advertising { word(link, 20) | RX_IDLE } else { word(link, 20) & !RX_IDLE };
        mem.write((link_ptr & PTR_MASK) + 8, &cursor.to_le_bytes());
        mem.write((link_ptr & PTR_MASK) + 20, &flags.to_le_bytes());
        realtime.1 = cursor & PTR_MASK;
        Some((buffer_ptr & PTR_MASK) + 30) // payload after 28 bytes of metadata and the LL header
    }

    fn link_cipher(sram: &[u8], ptr: u32) -> Option<Cipher> {
        let link = dma(sram, ptr, 68)?;
        Some(Cipher {
            key: link[52..68].try_into().unwrap(),
            iv: link[28..36].try_into().unwrap(),
        })
    }

    fn staged_tx(mem: &mut Dma<'_>, link_ptr: u32, cursor: u32, acknowledged: Option<u32>) -> Option<u32> {
        let mut tx = cursor & PTR_MASK;
        // IDF v5.5.5 r_ble_lll_get_txed_buffer leaves the tail as a sentinel
        // after extracting its completed buffer. Follow the chain once the
        // guest appends a new buffer. Bound traversal of guest-owned links.
        for _ in 0..64 {
            let desc = dma(mem.bytes, tx, 8)?;
            let payload = word(desc, 4) & PTR_MASK;
            if Some(tx) != acknowledged && payload != 0 && payload != tx - 4 {
                if tx != cursor & PTR_MASK {
                    mem.write(link_ptr, &((cursor & !PTR_MASK) | tx).to_le_bytes());
                }
                return Some(tx);
            }
            tx = word(desc, 0) & PTR_MASK;
        }
        None
    }

    fn data_packet(sram: &[u8], ptr: u32) -> Option<(Vec<u8>, u64)> {
        let tx = dma(sram, ptr, 8)?;
        let ptr = word(tx, 4);
        let length = dma(sram, ptr, 18)?[17] as usize;
        let packet = dma(sram, ptr, 18 + length)?;
        let counter = u64::from_le_bytes(packet[..8].try_into().unwrap()) & COUNTER_MASK;
        Some((packet[16..].to_vec(), counter))
    }

    fn acknowledge_tx(mem: &mut Dma<'_>, link_ptr: u32, tx_ptr: u32, realtime: &mut (u32, u32)) {
        let Some(tx) = dma(mem.bytes, tx_ptr, 8) else {
            return;
        };
        let Some(link) = dma(mem.bytes, link_ptr, 52) else {
            return;
        };
        let next = word(tx, 0) & PTR_MASK;
        let cursor = (word(link, 0) & !PTR_MASK) | if next == 0 { tx_ptr } else { next };
        // With no successor the cursor still names the completed tail.
        // IDF v5.5.5 r_ble_lll_get_txed_buffer uses !TX_IDLE to copy its
        // transmitted buffer out and leave an empty insertion sentinel.
        let flags = if next == 0 { word(link, 20) & !TX_IDLE } else { word(link, 20) | TX_IDLE };
        mem.write((link_ptr & PTR_MASK) + 20, &flags.to_le_bytes());
        mem.write(link_ptr, &cursor.to_le_bytes());
        realtime.0 = cursor & PTR_MASK;
    }

    fn end(s: &mut State, at: u64, result: u32) {
        s.event = Event::End(result);
        s.deadline = Some(at);
    }

    /// Returns true when a descriptor completion needs to be propagated
    /// through the interrupt matrix. DMA writes precede interrupt assertion.
    pub(crate) fn service(&mut self, mem: &mut Dma<'_>, now: u64) -> bool {
        let Some(s) = self.state.as_mut() else {
            return false;
        };
        s.now = now;
        if self.ram.read(ENTRY_LOCK) & REQUEST != 0 && matches!(s.event, Event::Start) {
            return false;
        }
        let Some(due) = s.deadline.filter(|&due| due <= now) else { return false };
        let Some(entry) = dma(mem.bytes, s.current, 52) else {
            s.current = 0;
            s.deadline = None;
            s.event = Event::Start;
            return false;
        };
        let start = word(entry, 8).wrapping_sub(s.clock_value(now)) as i32;
        let remaining = word(entry, 48).wrapping_sub(s.clock_value(now)) as i32;
        let window_end = now + remaining.max(0) as u64 * CYCLES_PER_US;
        let link_ptr = word(entry, 4);
        let freq = (word(entry, 20) >> 8) & 0x7f;
        let observe = s.observe;
        match std::mem::take(&mut s.event) {
            Event::End(result) => {
                s.previous = s.current;
                s.current = word(entry, 0) & PTR_MASK;
                s.deadline = (s.current != 0).then_some(now);
                // Clear the scheduler's rearm bit before interrupt delivery.
                mem.write(s.previous + ENTRY_RESULT, &result.to_le_bytes());
                s.irq |= EVENT_END;
                return true;
            }
            Event::Request(frame) => {
                let Some(ad) = self.advertising(entry, mem.bytes, false) else {
                    Self::end(self.state.as_mut().unwrap(), window_end, 0);
                    return false;
                };
                let pdu = frame.receive(ad.channel, ADV_ACCESS_ADDRESS, ADV_CRC);
                let s = self.state.as_mut().unwrap();
                let tick = s
                    .clock_value(now)
                    .wrapping_sub((now / CYCLES_PER_US - frame.start) as u32);
                let Some(pdu) =
                    pdu.filter(|p| p[8..14] == ad.addr && p[0] >> 7 == ad.header >> 6 & 1)
                else {
                    Self::end(s, window_end, 0);
                    return false;
                };
                if Self::receive(mem, link_ptr, &pdu, tick, freq, None, &mut s.realtime).is_none() {
                    Self::end(s, window_end, 0);
                    return false;
                }
                Self::observe(&mut self.trace, observe, "central", &frame, &pdu);
                if pdu[0] & 15 == 5 {
                    let link = dma(mem.bytes, link_ptr, 52).unwrap();
                    let flags = word(link, 24) | CONNECT_ACCEPTED;
                    let realtime = (word(link, 0) & PTR_MASK, word(link, 8) & PTR_MASK);
                    mem.write((link_ptr & PTR_MASK) + 24, &flags.to_le_bytes());
                    s.realtime = realtime;
                    s.connect = false;
                    let mut peer = ble_air::Central::new(frame.end());
                    if let Some(read) = s.pending_read.take() {
                        let _ = peer.start_read(read);
                    }
                    s.peripheral = ble_air::Sequence::default();
                    s.tx_descriptor = None;
                    s.acknowledged_tx = None;
                    s.software_rx_source = None;
                    s.rx_counter = 0;
                    s.peer = Some(peer);
                    Self::end(s, due, 0);
                } else {
                    let start = frame.end() + IFS_US;
                    s.event = Event::ScanResponse {
                        channel: frame.channel,
                        start,
                    };
                    s.deadline = Some(start * CYCLES_PER_US);
                }
            }
            Event::ScanResponse { channel, start } => {
                let response = self
                    .advertising(entry, mem.bytes, true)
                    .filter(|ad| ad.channel == channel)
                    .map(|ad| ad.pdu());
                let end = response.map_or(now, |pdu| {
                    let frame = Frame::transmit(channel, ADV_ACCESS_ADDRESS, ADV_CRC, start, &pdu);
                    if let Some(bytes) = frame.receive(channel, ADV_ACCESS_ADDRESS, ADV_CRC) {
                        Self::observe(&mut self.trace, observe, "observer", &frame, &bytes);
                    }
                    frame.end() * CYCLES_PER_US
                });
                Self::end(self.state.as_mut().unwrap(), window_end.max(end), 0);
            }
            Event::CentralReceive(frame) => {
                let link = dma(mem.bytes, link_ptr, 52).unwrap();
                let crc = word(link, 36) & 0xff_ffff;
                let aa = word(link, 48);
                let Some(mut pdu) = frame.receive(ble_air::channel(freq).unwrap_or(255), aa, crc)
                else {
                    Self::end(s, window_end, 0);
                    return false;
                };
                let tick = s
                    .clock_value(now)
                    .wrapping_sub((now / CYCLES_PER_US - frame.start) as u32);
                Self::observe(&mut self.trace, observe, "central", &frame, &pdu);
                let rx_enabled = word(link, 36) & RX_DECRYPT != 0;
                let encrypted = pdu.len() > 2 && rx_enabled;
                let fresh = ((pdu[0] >> 3) & 1) == s.peripheral.nesn;
                if encrypted {
                    let counter = if fresh {
                        s.rx_counter
                    } else {
                        s.rx_counter.saturating_sub(1)
                    };
                    let Some(body) = Self::link_cipher(mem.bytes, link_ptr)
                        .and_then(|cipher| cipher.open(counter, true, pdu[0], &pdu[2..]))
                    else {
                        let flags = word(link, 16) | MIC_FAILURE;
                        mem.write((link_ptr & PTR_MASK) + 16, &flags.to_le_bytes());
                        Self::note(
                            &mut self.trace,
                            format!("[ble-ccm] controller MIC failure counter={counter} reason=0x3d"),
                        );
                        Self::end(s, due, FIRST_RX);
                        return false;
                    };
                    pdu.truncate(2);
                    pdu[1] -= MIC_LEN as u8;
                    pdu.extend_from_slice(&body);
                }
                let (fresh, ack) = s.peripheral.receive(pdu[0]);
                // The controller acknowledges Empty PDUs in the link engine.
                // They do not consume a receive DMA buffer or enter CCM.
                if fresh && pdu[1] != 0 {
                    if let Some(source) = Self::receive(
                        mem, link_ptr, &pdu, tick, freq, Some(s.rx_counter), &mut s.realtime,
                    ) {
                        if encrypted {
                            if observe {
                                let llid = pdu[0] & 3;
                                let opcode = match llid {
                                    3 => pdu.get(2),
                                    2 if pdu.get(4..6) == Some(&[4, 0]) => pdu.get(6),
                                    _ => None,
                                };
                                if let Some(opcode) = opcode {
                                    Self::note(&mut self.trace, format!(
                                        "[ble-ccm] controller MIC verified counter={} llid={llid} opcode={opcode:02x}",
                                        s.rx_counter
                                    ));
                                }
                            }
                            s.rx_counter += 1;
                        } else {
                            s.software_rx_source = Some(source);
                        }
                    } else {
                        s.peripheral.nesn ^= 1;
                    }
                }
                if let Some(tx) = s.tx_descriptor.take_if(|_| ack) {
                    Self::acknowledge_tx(mem, link_ptr, tx, &mut s.realtime);
                    s.acknowledged_tx = Some(tx);
                }
                let link = dma(mem.bytes, link_ptr, 52).unwrap();
                // ble_single_conn_write_back records SN, NESN and sync time in
                // the link state for the guest's scheduler recycling logic.
                let flags = (word(link, 20) & !(3 << 24))
                    | (u32::from(s.peripheral.sn) << 24)
                    | (u32::from(s.peripheral.nesn) << 25);
                mem.write((link_ptr & PTR_MASK) + 20, &flags.to_le_bytes());
                mem.write((link_ptr & PTR_MASK) + 24, &tick.to_le_bytes());
                mem.write(s.current + 36, &tick.wrapping_add(RX_SYNC_OFFSET_US).to_le_bytes());
                let start = frame.end() + IFS_US;
                s.deadline = Some(start * CYCLES_PER_US);
                s.event = Event::PeripheralSend {
                    channel: frame.channel,
                    start,
                };
            }
            Event::PeripheralSend { channel, start } => {
                let link = dma(mem.bytes, link_ptr, 52).unwrap();
                let link_security = word(link, 36);
                let crc = link_security & 0xff_ffff;
                let aa = word(link, 48);
                let tx = if s.peripheral.sent {
                    s.tx_descriptor
                } else {
                    let cursor = word(link, 0);
                    let tx = Self::staged_tx(mem, link_ptr, cursor, s.acknowledged_tx);
                    if let Some(tx) = tx {
                        s.acknowledged_tx = None;
                        s.realtime.0 = tx;
                    }
                    s.tx_descriptor = tx;
                    tx
                };
                // Empty PDUs carry the SN/NESN the controller wrote back into
                // the link state; a staged buffer's own sequence bits are not
                // yet current, so the header is composed from the link state.
                let empty = vec![s.peripheral.header(1), 0];
                let (mut pdu, counter) = tx
                    .and_then(|ptr| Self::data_packet(mem.bytes, ptr))
                    .unwrap_or((empty, 0));
                let llid = match pdu[0] & 3 { 0 | 1 => 1, llid => llid };
                pdu[0] = s.peripheral.header(llid);
                // The guest writes direction enables, IV and session key to
                // the link state and the counter to each TX DMA buffer.
                if pdu.len() > 2 && link_security & TX_ENCRYPT != 0 {
                    if let Some(cipher) = Self::link_cipher(mem.bytes, link_ptr) {
                        let body = cipher.seal(counter, false, pdu[0], &pdu[2..]);
                        pdu.truncate(2);
                        pdu[1] = body.len() as u8;
                        pdu.extend_from_slice(&body);
                    }
                }
                let frame = Frame::transmit(channel, aa, crc, start, &pdu);
                Self::observe(&mut self.trace, observe, "observer", &frame, &pdu);
                s.peripheral.sent = true;
                if let Some(line) = s.peer.as_mut().and_then(|peer| peer.receive(&frame)) {
                    Self::note(&mut self.trace, line);
                }
                Self::end(s, frame.end() * CYCLES_PER_US, FIRST_RX);
            }
            Event::Start if start > 0 => {
                s.deadline = Some(now + start as u64 * CYCLES_PER_US);
            }
            Event::Start => {
                let scan = s.scan;
                let connect = s.connect;
                let Some(ad) = self.advertising(entry, mem.bytes, false) else {
                    let s = self.state.as_mut().unwrap();
                    if let Some(peer) = s.peer.as_mut().filter(|_| {
                        dma(mem.bytes, link_ptr, 52)
                            .is_some_and(|link| word(link, 48) == ble_air::DATA_ACCESS_ADDRESS)
                    }) {
                        let frame = ble_air::channel(freq).and_then(|channel| {
                            peer.next_frame(
                                now / CYCLES_PER_US,
                                window_end / CYCLES_PER_US,
                                channel,
                            )
                        });
                        if let Some(frame) = frame {
                            s.deadline = Some(frame.end() * CYCLES_PER_US);
                            s.event = Event::CentralReceive(frame);
                        } else {
                            if observe {
                                eprintln!(
                                    "[ble-window] miss freq={freq} start={} end={} entry={:06x}",
                                    now / CYCLES_PER_US,
                                    window_end / CYCLES_PER_US,
                                    s.current & PTR_MASK
                                );
                            }
                            Self::end(s, window_end.max(now + CYCLES_PER_US), 0);
                        }
                    } else {
                        // Unsupported exchange: leave the guest's recovery path in control.
                        s.current = 0;
                        s.deadline = None;
                    }
                    return false;
                };
                let airtime = ble_air::airtime_us(8 + ad.data.len());
                let s = self.state.as_mut().unwrap();
                Self::end(s, window_end.max(now + airtime * CYCLES_PER_US), 0);
                if observe || scan || connect {
                    let pdu = ad.pdu();
                    let frame = Frame::transmit(
                        ad.channel,
                        ADV_ACCESS_ADDRESS,
                        ADV_CRC,
                        now / CYCLES_PER_US,
                        &pdu,
                    );
                    if let Some(bytes) = frame.receive(ad.channel, ADV_ACCESS_ADDRESS, ADV_CRC) {
                        Self::observe(&mut self.trace, observe, "observer", &frame, &bytes);
                    }
                    let request = match ad.header & 15 {
                        0 if connect => Some(ble_air::connect_request(&pdu)),
                        0 | 6 if scan => Some(ble_air::scan_request(&pdu)),
                        _ => None,
                    };
                    if let Some(request) = request {
                        let request = Frame::transmit(
                            ad.channel,
                            ADV_ACCESS_ADDRESS,
                            ADV_CRC,
                            frame.end() + IFS_US,
                            &request,
                        );
                        s.deadline = Some(request.end() * CYCLES_PER_US);
                        s.event = Event::Request(request);
                    }
                }
            }
        }
        false
    }
}

impl Device for BleMac {
    fn read(&mut self, off: u32) -> u32 {
        let Some(s) = &self.state else {
            return self.ram.read(off);
        };
        match off {
            START | STOP | INT_CLEAR | INT2_CLEAR | INT2_STATUS => 0,
            INT_STATUS => s.irq & self.ram.read(INT_ENABLE),
            CURRENT_ENTRY => {
                s.current
                    | if s.current != 0 {
                        REQUEST | CURRENT_VALID
                    } else {
                        0
                    }
            }
            PREVIOUS_ENTRY => s.previous,
            // The sleep callback can finish long after the RTC capture.
            // Firmware reads the latched MAC time to pair it with that RTC edge.
            CLOCK_VALUE => s.clock_capture.unwrap_or_else(|| s.clock_value(s.now)),
            CLOCK_LOAD => self.ram.read(off) | if s.clock_load_pending { REQUEST } else { 0 },
            PHY_STATUS => 1 << 8,
            REALTIME_TX => s.realtime.0,
            REALTIME_RX => s.realtime.1,
            _ => self.ram.read(off),
        }
    }

    fn write(&mut self, off: u32, v: u32) -> WriteEffect {
        let Some(s) = &mut self.state else {
            self.ram.write(off, v);
            return WriteEffect::NONE;
        };
        match off {
            START if v & 1 != 0 && self.ram.read(CLOCK_ENABLE) & 1 != 0 => {
                if s.current == 0 {
                    s.current = self.ram.read(NEXT_ENTRY) & PTR_MASK;
                    // A fresh chain starts with both cursors on its head.
                    // The driver must retain that descriptor until the first
                    // writeback advances the current cursor.
                    s.previous = s.current;
                    s.deadline = (s.current != 0).then_some(s.now);
                }
            }
            // The PHY pulses STOP and waits for CURRENT_ENTRY.busy to
            // clear before relinking the schedule (r_ble_phy_disable).
            STOP if v & 1 != 0 => {
                s.current = 0;
                s.deadline = None;
                s.event = Event::Start;
            }
            CLOCK_ENABLE if v & 1 == 0 => {
                self.ram.write(off, v);
                s.current = 0;
                s.deadline = None;
                s.event = Event::Start;
            }
            INT_CLEAR => s.irq &= !v,
            CLOCK_LOAD => {
                if v & REQUEST != 0 {
                    if self.clock_load_on_etm {
                        s.clock_load_pending = true;
                    } else {
                        s.load_clock(s.now, self.ram.read(CLOCK_PRESET));
                    }
                }
                self.ram.write(off, v & !REQUEST);
            }
            START | STOP | INT_STATUS | INT2_CLEAR | INT2_STATUS | CURRENT_ENTRY | PREVIOUS_ENTRY
            | CLOCK_VALUE => {}
            _ => self.ram.write(off, v),
        }
        WriteEffect::NONE
    }

    fn irq_sources(&self) -> u64 {
        u64::from(
            self.state
                .as_ref()
                .is_some_and(|s| s.irq & self.ram.read(INT_ENABLE) != 0),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn put(sram: &mut [u8], at: usize, value: u32) {
        sram[at..at + 4].copy_from_slice(&value.to_le_bytes());
    }

    fn service(mac: &mut BleMac, ram: &mut [u8], now: u64) -> bool {
        mac.service(
            &mut Dma {
                bytes: ram,
                written: None,
            },
            now,
        )
    }

    #[test]
    fn tx_uses_guest_dma_address_channel_and_payload_and_raises_end_after_airtime() {
        let mut ram = vec![0; 0x500];
        put(&mut ram, 0x108, 100);
        put(&mut ram, 0x104, 0x200);
        put(&mut ram, 0x114, 24 << 8);
        put(&mut ram, 0x130, 500);
        put(&mut ram, 0x200, 0x304);
        put(&mut ram, 0x230, ADV_ACCESS_ADDRESS);
        put(&mut ram, 0x308, 0x400);
        ram[0x410..0x415].copy_from_slice(&[6, 9, 2, 1, 6]);

        let mut mac = BleMac::default();
        mac.enable(false);
        mac.write(PUBLIC_ADDR, 0x0403_0201);
        mac.write(PUBLIC_ADDR + 4, 0x0605);
        let ad = mac.advertising(&ram[0x100..0x134], &ram, false).unwrap();
        assert_eq!(
            (ad.channel, ad.header, ad.addr, ad.data),
            (38, 6, [1, 2, 3, 4, 5, 6], &[2, 1, 6][..])
        );

        mac.write(CLOCK_ENABLE, 1);
        mac.write(NEXT_ENTRY, 0x100);
        mac.write(INT_ENABLE, EVENT_END);
        mac.write(START, 1);
        assert_eq!(mac.read(CURRENT_ENTRY), REQUEST | CURRENT_VALID | 0x100);
        assert_eq!(mac.read(PREVIOUS_ENTRY), 0x100);
        assert!(!service(&mut mac, &mut ram, 0));
        assert_eq!(mac.deadline(), Some(100 * CYCLES_PER_US));
        assert!(!service(&mut mac, &mut ram, 100 * CYCLES_PER_US));
        assert_eq!(mac.irq_sources(), 0);
        assert_eq!(mac.deadline(), Some(500 * CYCLES_PER_US));
        assert!(service(&mut mac, &mut ram, 500 * CYCLES_PER_US));
        assert_eq!(word(&ram, 0x128), 0);
        assert_eq!(mac.read(CURRENT_ENTRY), 0);
        assert_eq!(mac.read(PREVIOUS_ENTRY), 0x100);
        assert_eq!(mac.read(INT_STATUS), EVENT_END);
        assert_eq!(mac.irq_sources(), 1);
        mac.write(INT_ENABLE, 0);
        assert_eq!(mac.irq_sources(), 0);
        mac.write(INT_ENABLE, EVENT_END);
        assert_eq!(mac.irq_sources(), 1);
        mac.write(INT_CLEAR, EVENT_END);
        assert_eq!(mac.irq_sources(), 0);
        assert_eq!(mac.read(INT_STATUS), 0);

        mac.write(NEXT_ENTRY, 0x180);
        mac.write(START, 1);
        assert_eq!(mac.read(CURRENT_ENTRY), REQUEST | CURRENT_VALID | 0x180);
        assert_eq!(mac.read(PREVIOUS_ENTRY), 0x180);
    }

    #[test]
    fn realtime_info_reports_the_last_tx_and_rx_buffer_and_the_phy_status() {
        let mut mac = BleMac::default();
        mac.enable(false);
        // r_ble_lll_sched_get_realtime_info accepts the current entry only
        // while the PHY reports a link; without an RX or TX it gets zero.
        assert_eq!(mac.read(PHY_STATUS), 1 << 8);
        assert_eq!(mac.read(REALTIME_TX), 0);
        assert_eq!(mac.read(REALTIME_RX), 0);

        let mut ram = vec![0; 0x500];
        // Link state at 0x200: TX cursor 0x304, RX cursor 0x308.
        put(&mut ram, 0x200, 0x304);
        put(&mut ram, 0x208, 0x308);
        // TX descriptor 0x304 with payload 0x400 and an empty PDU.
        put(&mut ram, 0x304, 0);
        put(&mut ram, 0x308, 0x400);
        ram[0x410..0x412].copy_from_slice(&[1, 0]);
        // RX descriptor 0x308 with payload 0x440 and "free" sentinels.
        put(&mut ram, 0x308, 0);
        put(&mut ram, 0x30c, 0x440);
        put(&mut ram, 0x440 + 12, 0x00ff_ffff);
        put(&mut ram, 0x440 + 24, 0x0000_ffff);
        let mut realtime = (0u32, 0u32);
        BleMac::receive(&mut Dma { bytes: &mut ram, written: None }, 0x200, &[1, 0], 7, 2, None, &mut realtime)
            .unwrap();
        assert_eq!(realtime.1, 0x308, "the delivered RX descriptor stays current");
        assert_eq!(word(&ram, 0x208) & PTR_MASK, 0x308);
        assert_eq!(word(&ram, 0x214) & RX_IDLE, 0, "a pending buffer clears RX_IDLE");

        BleMac::acknowledge_tx(&mut Dma { bytes: &mut ram, written: None }, 0x200, 0x304, &mut realtime);
        assert_eq!(realtime.0, 0x304);

        // An advertising link owns its cursor: it advances to the next
        // descriptor and keeps RX_IDLE set for r_ble_lll_get_rxed_buffer.
        put(&mut ram, 0x208, 0x308);
        put(&mut ram, 0x230, ADV_ACCESS_ADDRESS);
        put(&mut ram, 0x308, 0x30c);
        put(&mut ram, 0x30c, 0x480);
        put(&mut ram, 0x480 + 12, 0x00ff_ffff);
        put(&mut ram, 0x480 + 24, 0x0000_ffff);
        BleMac::receive(&mut Dma { bytes: &mut ram, written: None }, 0x200, &[1, 0], 7, 2, None, &mut realtime)
            .unwrap();
        assert_eq!(word(&ram, 0x208) & PTR_MASK, 0x30c, "the advertising cursor advances");
        assert_eq!(word(&ram, 0x214) & RX_IDLE, RX_IDLE);
    }

    #[test]
    fn mac_clock_capture_and_load_follow_rtc_edges() {
        use crate::ble_rtc::ClockEdges;
        let mut mac = BleMac::default();
        mac.enable(false);
        mac.set_now(10 * CYCLES_PER_US);
        mac.apply_rtc_edges(350 * CYCLES_PER_US,
            ClockEdges { capture: Some(340 * CYCLES_PER_US), load: None });
        mac.set_now(350 * CYCLES_PER_US);
        assert_eq!(mac.read(CLOCK_VALUE), 10);

        mac.set_clock_load_trigger(true);
        mac.write(CLOCK_PRESET, 400);
        mac.write(CLOCK_LOAD, REQUEST);
        mac.set_now(399 * CYCLES_PER_US);
        assert_eq!(mac.read(CLOCK_VALUE), 10);
        assert_eq!(mac.read(CLOCK_LOAD), REQUEST);

        mac.apply_rtc_edges(402 * CYCLES_PER_US,
            ClockEdges { capture: None, load: Some(2 * CYCLES_PER_US) });
        mac.set_now(402 * CYCLES_PER_US);
        assert_eq!(mac.read(CLOCK_VALUE), 402);
        assert_eq!(mac.read(CLOCK_LOAD), 0);
    }

    #[test]
    fn reset_cancels_tx_and_mac_clock_wraps_after_load() {
        let mut mac = BleMac::default();
        mac.enable(false);
        let now = 42 * CYCLES_PER_US;
        mac.set_now(now);
        mac.write(CLOCK_PRESET, u32::MAX - 1);
        mac.write(CLOCK_LOAD, REQUEST | 4);
        assert_eq!(mac.read(CLOCK_LOAD), 4);
        mac.set_now(now + 3 * CYCLES_PER_US);
        assert_eq!(mac.read(CLOCK_VALUE), 1);
        mac.write(CLOCK_ENABLE, 1);
        mac.write(NEXT_ENTRY, 0xffffc);
        mac.write(START, 1);
        assert!(mac.deadline().is_some());
        assert!(!service(&mut mac, &mut [0; 512], now + 3 * CYCLES_PER_US));
        assert_eq!(mac.read(CURRENT_ENTRY), 0);
        assert_eq!(mac.irq_sources(), 0);
        mac.write(START, 1);
        mac.reset(now + 3 * CYCLES_PER_US);
        assert_eq!(mac.deadline(), None);
        assert_eq!(mac.read(CLOCK_VALUE), 0);
    }
}
