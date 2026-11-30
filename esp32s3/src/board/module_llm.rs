//! StackFlow voice-assistant fixture on the CoreS3 Port C UART.
//! Wire format follows StackFlow main_sys/src/{event_loop,serial_com}.cpp
//! and doc/projects_llm_framework_doc/llm_{sys,kws,asr,llm}_en.md.
use std::collections::{BTreeMap, VecDeque};
use esp_soc::json::{Json, parse_json};
use esp_soc::uart::UartInput;

pub(super) const BAUD: u32 = 115_200;
pub(super) const TX_PIN: u8 = 17;
const RX_PIN: u8 = 18;
const MAX_LINE: usize = 4096;
const MAX_TX: usize = 8192;
const CHAR_CYCLES: u64 = (crate::periph::CPU_HZ * 10).div_ceil(BAUD as u64);
const RESET_DELAY: u64 = crate::periph::CPU_HZ / 10;

#[derive(Default)]
pub(super) struct ModuleLlm {
    input: Vec<u8>,
    overlong: bool,
    depth: usize,
    in_string: bool,
    escape: bool,
    pending: VecDeque<(u64, u8)>,
    jobs: BTreeMap<&'static str, String>,
    exchanges: u64,
}

impl ModuleLlm {
    pub fn transmit(&mut self, cycle: u64, byte: u8) {
        // UIFlow2 writes bare JSON objects. Delimit them by structure, as the
        // module does, so a nested setup object or a brace in text is safe.
        if self.depth == 0 && byte != b'{' { return; }
        if self.input.len() == MAX_LINE { self.overlong = true; }
        if !self.overlong { self.input.push(byte); }
        if self.in_string {
            if self.escape { self.escape = false; }
            else if byte == b'\\' { self.escape = true; }
            else if byte == b'"' { self.in_string = false; }
        } else {
            match byte {
                b'{' => self.depth = self.depth.saturating_add(1),
                b'}' => self.depth -= 1,
                b'"' => self.in_string = true,
                _ => {}
            }
        }
        if self.depth != 0 { return; }
        let line = std::mem::take(&mut self.input);
        if std::mem::take(&mut self.overlong) { return; }
        if let Some(request) = std::str::from_utf8(&line).ok().and_then(|text| parse_json(text).ok()) {
            self.request(cycle, &request);
        }
    }

    fn request(&mut self, cycle: u64, message: &Json) {
        let Some(id) = message.get("request_id").and_then(Json::as_str).filter(|id| id.len() <= 96) else { return };
        let work = message.str_or("work_id", "");
        let action = message.str_or("action", "");
        self.exchanges += 1;
        match (work, action) {
            ("sys", "ping") => self.reply(cycle, id, work, "None", Json::Str("None".into()), 0),
            ("sys", "version") => self.reply(cycle, id, work, "sys.version", Json::Str("v1.6".into()), 0),
            ("sys", "reset") => {
                self.jobs.clear();
                self.reply(cycle, id, work, "None", Json::Str("None".into()), 0);
                self.reply(cycle.saturating_add(RESET_DELAY), "0", work, "None", Json::Str("None".into()), 0);
            }
            (_, "setup") => {
                let Some(unit) = ["audio", "kws", "asr", "llm", "tts", "melotts"].into_iter()
                    .find(|&unit| unit == work) else { return };
                if message.str_or("object", "") != format!("{unit}.setup") ||
                    !matches!(message.get("data"), Some(Json::Obj(_))) {
                    self.reply(cycle, id, work, "None", Json::Str("None".into()), -2);
                    return;
                }
                let job = format!("{unit}.1000");
                self.jobs.insert(unit, job.clone());
                self.reply(cycle, id, &job, "None", Json::Str("None".into()), 0);
            }
            _ => self.reply(cycle, id, work, "None", Json::Str("None".into()), -3),
        }
    }

    fn reply(&mut self, cycle: u64, request: &str, work: &str, object: &str, data: Json, code: i64) {
        let line = Json::object([
            ("request_id", Json::Str(request.into())),
            ("work_id", Json::Str(work.into())),
            ("object", Json::Str(object.into())),
            ("data", data),
            ("error", Json::object([("code", Json::Int(code)), ("message", Json::Str(String::new()))])),
        ]).encode();
        if self.pending.len() + line.len() + 1 > MAX_TX { return; }
        let mut due = self.pending.back().map_or(cycle, |&(last, _)| last.max(cycle));
        for byte in line.bytes().chain(*b"\n") {
            due = due.saturating_add(CHAR_CYCLES);
            self.pending.push_back((due, byte));
        }
    }

    /// Supply deterministic transcript and reply text after the guest has set up its pipeline.
    pub fn utterance(&mut self, cycle: u64, hex: &str) -> bool {
        if hex.len() > 1024 || self.pending.len() > MAX_TX - 4096 { return false; }
        let Some(bytes) = esp_soc::web::hex_decode(hex) else { return false };
        let Some(fixture) = std::str::from_utf8(&bytes).ok().and_then(|text| parse_json(text).ok()) else { return false };
        let (Some(asr), Some(llm)) = (fixture.get("asr").and_then(Json::as_str),
                                     fixture.get("llm").and_then(Json::as_str)) else { return false };
        let (Some(kws_id), Some(asr_id), Some(llm_id)) = (self.jobs.get("kws"), self.jobs.get("asr"), self.jobs.get("llm")) else { return false };
        if !self.jobs.contains_key("audio") || !(self.jobs.contains_key("tts") || self.jobs.contains_key("melotts")) {
            return false;
        }
        let (kws_id, asr_id, llm_id) = (kws_id.clone(), asr_id.clone(), llm_id.clone());
        self.reply(cycle, "0", &kws_id, "kws.bool", Json::Bool(true), 0);
        for (work, object, text) in [(asr_id, "asr.utf-8.stream", asr), (llm_id, "llm.utf-8.stream", llm)] {
            let delta = Json::object([
                ("delta", Json::Str(text.into())), ("finish", Json::Bool(true)), ("index", Json::Int(0)),
            ]);
            self.reply(cycle, "0", &work, object, delta, 0);
        }
        true
    }

    pub fn deadline(&self) -> Option<u64> { self.pending.front().map(|&(cycle, _)| cycle) }

    pub fn receive(&mut self, cycle: u64) -> Option<UartInput> {
        if self.deadline()? > cycle { return None; }
        let mut data = Vec::new();
        while data.len() < 16 && self.deadline().is_some_and(|due| due <= cycle) {
            if let Some((_, byte)) = self.pending.pop_front() { data.push(byte); }
        }
        Some(UartInput::new(RX_PIN, BAUD, data))
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("requests", Json::counter(self.exchanges)),
            ("work_ids", Json::Arr(self.jobs.values().cloned().map(Json::Str).collect())),
        ])
    }
}
