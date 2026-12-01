#![allow(dead_code)]
use esp_soc::board::{Board, LcdI80Pins};
use esp32s3::board::make_board;
include!("../../esp-soc/src/devices/et047tc1/review/oracle.rs");

const US: u64 = esp32s3::periph::CPU_HZ / 1_000_000;
const BOOST: u64 = 1 << 46;
const OE: u64 = 1 << 45;
const PWR: u64 = BOOST | OE;
const SPV: u64 = 1 << 17;
const CKV: u64 = 1 << 18;
const LE: u64 = 1 << 15;
const W: usize = 16;
const H: usize = 4;
const N: usize = W * H;
const HOLD: u64 = 110_000;

struct Wire {
    board: Board,
    now: u64,
    pause_after_dma: Option<usize>,
    legacy_from_row: Option<usize>,
    tail_symbol: u8,
    tile: bool,
    seen: Vec<(u64, Vec<u16>)>,
}

impl Wire {
    fn new() -> Self { Self { board: make_board("papers3").unwrap(), now: 0, pause_after_dma: None, legacy_from_row: None, tail_symbol: 0, tile: false, seen: Vec::new() } }
    fn drive(&mut self, bits: u64) {
        self.board.advance_to(self.now);
        self.sample(self.now);
        self.board.gpio_output_at(self.now, &[], PWR | SPV | CKV | LE, bits);
        self.sample(self.now);
        self.now += 1;
    }
    fn wait(&mut self, us: u64) {
        let end = self.now + us * US;
        while let Some(deadline) = self.board.next_deadline().filter(|&d| d <= end) {
            self.board.advance_to(deadline);
            self.sample(deadline);
        }
        self.now = end;
        self.board.advance_to(self.now);
    }
    fn sample(&mut self, cycle: u64) {
        if self.version() != self.seen.len() as u64 {
            assert_eq!(self.version(), self.seen.len() as u64 + 1);
            self.seen.push((cycle / US, self.pixels()));
        }
    }
    fn off(&mut self) { self.drive(OE); }
    fn scan(&mut self, symbols: &[u8], rows: usize, fast: bool, explicit_tail: bool) {
        self.scan_with_duplicate(symbols, rows, fast, explicit_tail, None);
    }
    fn scan_with_duplicate(&mut self, symbols: &[u8], rows: usize, fast: bool, explicit_tail: bool, duplicate: Option<usize>) {
        let pins = LcdI80Pins {
            width: 8, data: std::array::from_fn(|i| [6,14,7,12,9,11,8,10].get(i).map_or(0, |&p| 1 << p)),
            write: 1 << 16, select: if fast { 0 } else { 1 << 13 },
            dc: if fast { 1 << 13 } else { 0 },
        };
        for (bits, us) in [(SPV|CKV,7),(CKV,10),(0,0),(CKV,8),(SPV|CKV,10),
                            (SPV,0),(SPV|CKV,18),(SPV,0),(SPV|CKV,18),(SPV,0)] {
            self.drive(PWR | bits);
            self.now += us * US;
        }
        for row in 0..rows {
            self.drive(PWR | SPV | CKV);
            let mut bytes = [0;256];
            if self.tile || row < H {
                let start = (row % H) * W;
                let (pixels, _) = symbols[start..start + W].as_chunks::<4>();
                for (dst, pixels) in bytes[..240].iter_mut().zip(pixels.iter().cycle().take(if self.tile {240} else {W/4})) {
                    *dst = pixels[0]<<6 | pixels[1]<<4 | pixels[2]<<2 | pixels[3];
                }
            }
            if row == 539 && !self.tile { bytes[0] = self.tail_symbol << 6; }
            self.board.lcd_i80_data(pins, &bytes[..if fast && self.legacy_from_row.is_none_or(|first| row < first) {256} else {248}]);
            if duplicate == Some(row) {
                self.board.lcd_i80_data(pins, &bytes);
            }
            if self.pause_after_dma == Some(row) { self.wait(HOLD); }
            self.now += 7 * US;
            if row != 539 || explicit_tail {
                self.drive(PWR | SPV);
                self.drive(PWR | SPV | LE);
                self.drive(PWR | SPV);
            }
        }
        self.now += 230 * US;
    }
    fn emit(&mut self, trace: &Trace) {
        for (i, scan) in trace.iter().enumerate() { self.scan(scan, 540, true, i % 2 == 0); }
    }
    fn pixels(&self) -> Vec<u16> {
        let (_,_,frame,_) = self.board.display().unwrap();
        (0..N).map(|p| frame[(p % W) * 540 + 539 - p / W]).collect()
    }
    fn version(&self) -> u64 { self.board.display_version() }
}

fn rand(seed: &mut u64, limit: usize) -> usize {
    *seed = seed.wrapping_mul(2862933555777941757).wrapping_add(3037000493);
    (*seed >> 32) as usize % limit
}

fn rgb(level: u8) -> u16 {
    let value = u16::from(level) * 17;
    (value >> 3) << 11 | (value >> 2) << 5 | (value >> 3)
}
fn render(levels: &[u8]) -> Vec<u16> { levels.iter().map(|&level| rgb(level)).collect() }

fn scalar(state: &mut [u8], trace: &Trace) {
    for scan in trace {
        for (level, symbol) in state.iter_mut().zip(scan) {
            *level = match symbol { 1 => level.saturating_sub(5), 2 => (*level + 5).min(15), _ => *level };
        }
    }
}

fn pinned(levels: &[u8], clear: usize) -> Trace { codes(Mode::Full4(clear), &[15; N], levels, W, H) }


fn emit_explicit(wire: &mut Wire, trace: &[Vec<u8>]) {
    for scan in trace { wire.scan(scan, 540, true, true); }
}

fn pixel_model(mut level: u8, optical_symbols: impl Iterator<Item = u8>) -> u8 {
    let mut run = Vec::new();
    for symbol in optical_symbols.chain(std::iter::once(0)) {
        match symbol {
            1 | 2 => {
                run.push(b'0' + symbol);
                level = (i16::from(level) + if symbol == 1 {-5} else {5}).clamp(0,15) as u8;
            }
            _ => {
                if let Some(suffix) = run.len().checked_sub(8) {
                    if let Some(match_idx) = MATRIX.iter().position(|s| run[suffix..] == s[..]) {
                        level = match_idx as u8;
                    }
                }
                run.clear();
            }
        }
    }
    level
}

fn model(levels: &mut [u8; N], trace: &[Vec<u8>]) {
    for (index, level) in levels.iter_mut().enumerate() {
        *level = pixel_model(*level, trace.iter().map(|scan| scan[index]));
    }
}

fn smooth4(white: bool, levels: &[u8]) -> Trace {
    let mut trace = vec![vec![if white {2} else {1}; N]; 5];
    trace.extend(pinned(levels, 0).into_iter().skip(1));
    trace
}


fn scans(wire: &mut Wire, trace: &[Vec<u8>], explicit: bool) {
    for scan in trace { wire.scan(scan, 540, true, explicit); }
}

#[test]
fn extra_neutral_from_diff2_leaks_the_four_polarity_erase() {
    let mut wire = Wire::new();
    wire.tile = true;
    let old = std::array::from_fn::<_, N, _>(|i| (i % 2 * 3) as u8);
    let new = old.map(|p| 3 - p);
    scans(&mut wire, &codes(Mode::Full1(0), &[3; N], &old, W, H), true);
    wire.wait(250_000);
    let diff = codes(Mode::Diff2, &old, &new, W, H);
    assert!(diff[5..].iter().all(|s| s == &[0; N]));
    scans(&mut wire, &diff, true);
    wire.wait(250_000);
    assert_eq!(wire.pixels(), render(&new.map(|p| p * 5)));
    let before = wire.version();
    let draw = pinned(&[7; N], 1);
    scans(&mut wire, &draw[..33], true);
    wire.wait(40_000);
    let published_during_erase = wire.version() - before;
    let after_erase = wire.pixels()[0..2].to_vec();
    scans(&mut wire, &draw[33..], true);
    wire.wait(250_000);
    let held = wire.pixels()[0];
    wire.off();
    let off = wire.pixels()[0];
    eprintln!("CLEAR_SLOW after zero-fine diff2: erase publications={published_during_erase}, erase pixels={after_erase:x?}, final held={held:#06x}, final off={off:#06x}, expected={:#06x}", rgb(7));
    assert_eq!((published_during_erase, held, off), (0, rgb(7), rgb(7)));
}

#[test]
fn rail_edge_strands_unambiguous_uniform_matrix_draw() {
    let mut wire = Wire::new();
    wire.tile = true;
    scans(&mut wire, &pinned(&[12; N], 0), true);
    wire.wait(250_000);
    assert_eq!(wire.pixels(), render(&[12; N]));
    let draw = pinned(&[7; N], 4);
    scans(&mut wire, &draw[..9], true);
    wire.off();
    assert_eq!(wire.pixels(), render(&[0; N]));
    wire.wait(150_000);
    scans(&mut wire, &draw[9..], true);
    wire.wait(250_000);
    let held = wire.pixels()[0];
    wire.off();
    let off = wire.pixels()[0];
    eprintln!("uniform shade 7 after erase and rail edge: held={held:#06x} off={off:#06x} expected={:#06x}", rgb(7));
    assert_eq!((held, off), (rgb(7), rgb(7)));
}

#[test]
fn random_erase_pauses_and_final_deadlines() {
    let mut seed = 0xb5fc143a3428bdee;
    let mut counts = [[[0; 3]; 2]; 2];
    let mut first = None;
    for id in 0..128 {
        let clear = id % 4 + 1;
        let drop = (id / 4) % 2 != 0;
        let preludes = (id / 8) % 2 != 0;
        let uniform = (id / 16) % 2 != 0;
        let explicit = (id / 32) % 2 != 0;
        let pause = if id < 64 { [0, 2_000, 100_000, 300_000][(id / 16) % 4] } else { rand(&mut seed, 300_001) as u64 };
        let before_gap = rand(&mut seed, 270_001) as u64;
        let mut wire = Wire::new();
        let start = std::array::from_fn::<_, N, _>(|i| (i % 2 * 3) as u8);
        let mut state = start.map(|p| p * 5);
        scans(&mut wire, &codes(Mode::Full1(0), &[3; N], &start, W, H), explicit);
        if preludes {
            let inverted = start.map(|p| 3 - p);
            let diff = codes(Mode::Diff2, &start, &inverted, W, H);
            scans(&mut wire, &diff, explicit);
            state = inverted.map(|p| p * 5);
        }
        wire.wait(before_gap);
        let boundary = wire.seen.len();
        let target = std::array::from_fn::<_, N, _>(|i| if uniform {7} else { (i % 14 + 1) as u8 });
        let full = pinned(&target, clear);
        let erase_end = CLEAR[clear].len()*8+1;
        let prior = render(&state);
        let mut erase_levels = state;
        model(&mut erase_levels, &full[..erase_end]);
        scans(&mut wire, &full[..erase_end], explicit);
        if drop { wire.off(); }
        wire.wait(pause);
        scans(&mut wire, &full[erase_end..], explicit);
        wire.wait(250_000);
        let erase_frame = wire.seen[boundary..].iter().any(|(_, frame)| frame == &render(&erase_levels) && frame != &prior);
        let wrong = wire.pixels() != render(&target);
        let entry = &mut counts[usize::from(drop)][usize::from(preludes)];
        entry[0] += 1;
        entry[1] += usize::from(erase_frame);
        entry[2] += usize::from(wrong);
        if (erase_frame && !drop && pause < 100_000) || wrong {
            first.get_or_insert((id, clear, drop, preludes, uniform, explicit, before_gap, pause, erase_frame, wrong));
        }
    }
    eprintln!("erase sweep [drop][zero-fine diff2 prelude][cases, leaks, missing final]={counts:?}; first={first:?}");
    assert!(first.is_none());
}

#[test]
fn random_faults_with_random_gaps_and_legacy_interleaving() {
    let mut seed = 0x81320b964fc75f60;
    let mut counts = [[[0; 2]; 2]; 3];
    let mut first = None;
    for id in 0..72 {
        let mut wire = Wire::new();
        let target = [11; N];
        let fault = id % 3;
        let legacy = (id / 3) % 2 != 0;
        let rail = (id / 6) % 2 != 0;
        let mut trace = pinned(&std::array::from_fn::<_, N, _>(|i| (i % 16) as u8), 0);
        let at = 1 + rand(&mut seed, trace.len() - 2);
        match fault {
            0 => trace.insert(at, (0..N).map(|_| rand(&mut seed, 4) as u8).collect()),
            1 => { trace.remove(at); }
            _ => {}
        }
        for (index, scan) in trace.iter().enumerate() {
            let rows = if fault == 2 && index == at {4 + rand(&mut seed, 535)} else {540};
            let explicit = rand(&mut seed, 2) != 0;
            wire.scan(scan, rows, true, explicit);
            if rand(&mut seed, 5) == 0 { wire.wait(rand(&mut seed, 300_001) as u64); }
        }
        if legacy {
            for _ in 0..4 {wire.scan(&[1; N], 540, false, true);}
            wire.scan(&[0; N], 540, false, true);
        }
        if rail {wire.off();}
        wire.wait(rand(&mut seed, 300_001) as u64);
        scans(&mut wire, &pinned(&target, id / 12 % 5), id % 2 == 0);
        wire.wait(250_000);
        let wrong = wire.pixels() != render(&target);
        let got = wire.pixels()[0];
        wire.scan(&[2; N], 540, false, true);
        wire.off();
        let legacy_wrong = wire.pixels() != render(&[15; N]);
        let row = &mut counts[fault][usize::from(legacy)];
        row[0] += 1;
        row[1] += usize::from(wrong || legacy_wrong);
        if wrong || legacy_wrong { first.get_or_insert((id, fault, legacy, rail, got, wrong, legacy_wrong)); }
    }
    eprintln!("fault sweep [insert, remove, abort][legacy mixed][cases, wrong finals]={counts:?}; first={first:?}");
    assert!(first.is_none());
}

#[test]
fn clean_m5gfx_quality_and_fastepd_alternate_in_one_session() {
    let mut wire = Wire::new();
    let mut seed = 0xc013e93ae17ce525;
    for step in 0..16 {
        let fast = std::array::from_fn::<_, N, _>(|p| ((p + step) % 16) as u8);
        scans(&mut wire, &pinned(&fast, step % 5), step % 2 == 0);
        wire.wait(250_000);
        assert_eq!(wire.pixels(), render(&fast), "FastEPD phase {step}");
        let before = wire.version();
        let (shade, pattern) = [(0, 0x1a555f5u32), (11, 0x6956aad), (15, 0x1a57aaa)][step % 3];
        let extra_neutral = step % 2 != 0;
        for pass in (0..14).rev() {
            let symbol = ((pattern >> (2*pass)) & 3) as u8;
            wire.scan(&[symbol; N], 540, false, true);
        }
        if extra_neutral { wire.scan(&[0; N], 540, false, true); }
        wire.wait(rand(&mut seed, 300_001) as u64);
        assert_eq!(wire.version(), before, "M5GFX publication before rail loss, phase {step}");
        wire.off();
        assert_eq!(wire.pixels(), render(&[shade; N]), "M5GFX phase {step}");
        wire.wait(rand(&mut seed, 300_001) as u64);
    }
    eprintln!("mixed session passed 16 FastEPD and 16 M5GFX quality updates");
}
