//! NEC envelope decoder and bounded GPIO44 observation.
use std::collections::VecDeque;

use esp_soc::board::RmtOutput;
use esp_soc::json::Json;

pub(super) type NecReceiver = esp_soc::devices::nec::NecReceiver<{ crate::periph::CPU_HZ }>;

const CAPACITY: usize = 192;

#[derive(Clone, Copy, PartialEq)]
pub(super) struct Pulse {
    pub hz: u32,
    pub duty: u32,
}

#[derive(Default)]
pub(super) struct Envelope {
    edges: VecDeque<(u64, Option<Pulse>)>,
    next_edge: u64,
    rmt_frames: VecDeque<Json>,
}

fn virtual_ns(cycle: u64) -> Json {
    Json::counter((u128::from(cycle) * 1_000_000_000 / u128::from(crate::periph::CPU_HZ)) as u64)
}

impl Envelope {
    pub fn observe(&mut self, cycle: u64, pulse: Option<Pulse>) {
        if self.edges.back().and_then(|&(_, state)| state) == pulse { return; }
        if self.edges.len() == CAPACITY { self.edges.pop_front(); }
        self.edges.push_back((cycle, pulse));
        self.next_edge += 1;
    }

    pub fn observe_rmt(&mut self, output: RmtOutput<'_>) {
        if output.symbols.is_empty() { return; }
        let ticks: u64 = output.symbols.iter()
            .map(|word| u64::from((word & 0x7fff) + ((word >> 16) & 0x7fff))).sum();
        let start = output.end_cycle.saturating_sub(ticks * output.cycles_per_tick);
        if self.rmt_frames.len() == 4 { self.rmt_frames.pop_front(); }
        self.rmt_frames.push_back(Json::object([
            ("start_ns", virtual_ns(start)),
            ("end_ns", virtual_ns(output.end_cycle)),
            ("cycles_per_tick", Json::counter(output.cycles_per_tick)),
            ("clock_hz", Json::counter(crate::periph::CPU_HZ)),
            ("config", Json::counter(u64::from(output.config))),
            ("carrier", Json::counter(u64::from(output.carrier))),
            ("matrix_inverted", Json::Bool(output.invert)),
            ("symbols", Json::Arr(output.symbols.iter().map(|&word| Json::counter(u64::from(word))).collect())),
        ]));
    }

    pub fn state(&self) -> Json {
        Json::object([
            ("schema_version", Json::Int(1)),
            ("gpio", Json::Int(44)),
            ("time_base", Json::Str("esp32sim-virtual-ns".into())),
            ("first_edge", Json::counter(self.next_edge - self.edges.len() as u64)),
            ("next_edge", Json::counter(self.next_edge)),
            ("rmt_frames", Json::Arr(self.rmt_frames.iter().cloned().collect())),
            ("edges", Json::Arr(self.edges.iter().map(|(cycle, pulse)| {
                Json::object([
                    ("at_ns", virtual_ns(*cycle)),
                    ("carrier_hz", Json::counter(u64::from(pulse.map_or(0, |p| p.hz)))),
                    ("duty_65535", Json::counter(u64::from(pulse.map_or(0, |p| p.duty)))),
                ])
            }).collect())),
        ])
    }
}
