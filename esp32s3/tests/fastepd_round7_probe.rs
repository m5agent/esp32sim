// Round-7 independent edge-case probes for the PaperS3 ET047TC1 model.
// Tests the zero-fine 2bpp differential boundary, erase classification,
// retained erases across rail edges and erase-like final content.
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
const DEADLINE: u64 = 260_000;

struct Wire {
    board: Board,
    now: u64,
    tile: bool,
    seen: Vec<(u64, Vec<u16>)>,
}

impl Wire {
    fn new() -> Self {
        let board = make_board("papers3").unwrap();
        let pixels = Self::read(&board);
        Self { board, now: 0, tile: true, seen: vec![(0, pixels)] }
    }
    fn read(board: &Board) -> Vec<u16> {
        let (_, _, frame, _) = board.display().unwrap();
        (0..N).map(|p| frame[(p % W) * 540 + 539 - p / W]).collect()
    }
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
        self.sample(self.now);
    }
    fn sample(&mut self, cycle: u64) {
        let version = self.version();
        if version != self.seen.len() as u64 - 1 {
            assert_eq!(version, self.seen.len() as u64, "version jumped");
            self.seen.push((cycle / US, self.pixels()));
        }
    }
    fn off(&mut self) { self.drive(OE); }
    fn scan(&mut self, symbols: &[u8], explicit_tail: bool) {
        let pins = LcdI80Pins {
            width: 8,
            data: std::array::from_fn(|i| [6, 14, 7, 12, 9, 11, 8, 10].get(i).map_or(0, |&p| 1 << p)),
            write: 1 << 16,
            select: 0,
            dc: 1 << 13,
        };
        for (bits, us) in [(SPV | CKV, 7), (CKV, 10), (0, 0), (CKV, 8), (SPV | CKV, 10),
                           (SPV, 0), (SPV | CKV, 18), (SPV, 0), (SPV | CKV, 18), (SPV, 0)] {
            self.drive(PWR | bits);
            self.now += us * US;
        }
        for row in 0..540 {
            self.drive(PWR | SPV | CKV);
            let mut bytes = [0; 256];
            if self.tile || row < H {
                let start = (row % H) * W;
                let (pixels, _) = symbols[start..start + W].as_chunks::<4>();
                for (dst, pixels) in bytes[..240].iter_mut().zip(pixels.iter().cycle().take(if self.tile { 240 } else { W / 4 })) {
                    *dst = pixels[0] << 6 | pixels[1] << 4 | pixels[2] << 2 | pixels[3];
                }
            }
            self.board.lcd_i80_data(pins, &bytes);
            self.now += 7 * US;
            if row != 539 || explicit_tail {
                self.drive(PWR | SPV);
                self.drive(PWR | SPV | LE);
                self.drive(PWR | SPV);
            }
        }
        self.now += 230 * US;
    }
    fn pixels(&self) -> Vec<u16> { Self::read(&self.board) }
    fn version(&self) -> u64 { self.board.display_version() }
    fn scans(&mut self, trace: &[Vec<u8>]) {
        for (i, scan) in trace.iter().enumerate() { self.scan(scan, i % 2 == 0); }
    }
    fn publications_since(&self, index: usize) -> &[(u64, Vec<u16>)] { &self.seen[index..] }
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
fn pinned(levels: &[u8], clear: usize) -> Trace { codes(Mode::Full4(clear), &[15; N], levels, W, H) }

fn pixel_model(mut level: u8, optical_symbols: impl Iterator<Item = u8>) -> u8 {
    let mut run = Vec::new();
    for symbol in optical_symbols.chain(std::iter::once(0)) {
        match symbol {
            1 | 2 => {
                run.push(b'0' + symbol);
                level = (i16::from(level) + if symbol == 1 { -5 } else { 5 }).clamp(0, 15) as u8;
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

fn erase_scan_count(clear: usize) -> usize { CLEAR[clear].len() * 8 + 1 }

/// No publication during a recognised update may be the erase-only plane.
fn erase_leaks(seen: &[(u64, Vec<u16>)], from: usize, erase: &[u16], prior: &[u16], fin: &[u16]) -> Vec<u64> {
    if erase == prior || erase == fin { return Vec::new(); }
    seen[from..].iter().filter(|(_, frame)| frame == erase).map(|(cycle, _)| *cycle).collect()
}

// 1. Zero-fine 2bpp differential (a five-pass differential whose fine scan and
//    discharge are both neutral) followed by each clear mode, with random
//    pauses between 0 and 300 ms, boost held and boost dropped.
#[test]
fn r7_zero_fine_diff2_then_each_clear_mode() {
    let mut seed = 0x7c31a9d4e5f60b28;
    let mut failures = Vec::new();
    let mut cases = 0;
    for clear in 1..=4 {
        for drop in [false, true] {
            for forced in [0u64, 1, 1_500, 40_000, 120_000, 299_999] {
                let pause = if forced == 0 { rand(&mut seed, 2_000) as u64 } else { forced };
                let mut wire = Wire::new();
                let start = std::array::from_fn::<_, N, _>(|i| ((i % 2) * 3) as u8);
                let inverted = start.map(|p| 3 - p);
                wire.scans(&pinned(&start, 0));
                wire.wait(HOLD);
                let diff = codes(Mode::Diff2, &start, &inverted, W, H);
                assert!(diff[5..].iter().all(|s| s == &[0; N]), "zero-fine prelude");
                wire.scans(&diff);
                wire.wait(HOLD);
                assert_eq!(wire.pixels(), render(&(inverted.map(|p| p * 5))), "diff2 final");

                let target = std::array::from_fn::<_, N, _>(|i| (i % 13 + 1) as u8);
                let full = pinned(&target, clear);
                let erase_end = erase_scan_count(clear);
                let prior = render(&(inverted.map(|p| p * 5)));
                let mut erased = inverted.map(|p| p * 5);
                model(&mut erased, &full[..erase_end]);
                let boundary = wire.seen.len();

                wire.scans(&full[..erase_end]);
                if drop { wire.off(); }
                wire.wait(pause);
                wire.scans(&full[erase_end..]);
                let deadline = wire.now / US + DEADLINE;
                wire.wait(DEADLINE);
                let final_frame = render(&target);
                let held_at = wire.publications_since(boundary).iter()
                    .find(|(_, frame)| frame == &final_frame).map(|(cycle, _)| *cycle);
                let held = wire.pixels();
                let off_ok = { wire.off(); wire.pixels() == final_frame };
                let leaks = erase_leaks(&wire.seen, boundary, &render(&erased), &prior, &final_frame);
                cases += 1;
                let late = held_at.is_none_or(|us| us > deadline);
                if held != final_frame || !off_ok || (!leaks.is_empty() && !drop && pause < 100_000) || late {
                    failures.push((clear, drop, pause, held[0], off_ok, held_at, late, leaks));
                }
            }
        }
    }
    eprintln!("r7 zero-fine diff2 + clear: cases={cases} failures={failures:?}");
    assert!(failures.is_empty());
}

// 2. A recognised erase retained across a rail edge with no following draw.
//    The expected frame is what the panel physically shows: the erased plane.
#[test]
fn r7_retained_erase_across_rail_without_draw() {
    let mut stale = Vec::new();
    for clear in 1..=4 {
        let mut wire = Wire::new();
        let start = std::array::from_fn::<_, N, _>(|i| (i % 9 + 1) as u8);
        wire.scans(&pinned(&start, 0));
        wire.wait(HOLD);
        assert_eq!(wire.pixels(), render(&start));
        let full = pinned(&[7; N], clear);
        let erase_end = erase_scan_count(clear);
        let mut erased = start;
        model(&mut erased, &full[..erase_end]);
        let boundary = wire.seen.len();
        let before = wire.version();
        wire.scans(&full[..erase_end]);
        let during = wire.version() - before;
        wire.off();
        let at_rail = wire.version() - before;
        wire.wait(400_000);
        let after = wire.version() - before;
        let physical = render(&erased)[0];
        let observed = wire.pixels()[0];
        let publications = wire.publications_since(boundary).to_vec();
        if observed != physical {
            stale.push((clear, during, at_rail, after, observed, physical, publications.len()));
        }
    }
    eprintln!("r7 retained erase + rail edge + no draw: stale={stale:?}");
    assert!(stale.is_empty(), "erase visible on the panel was never published: {stale:?}");
}

// 3. Two erases in a row, then a draw.
#[test]
fn r7_two_erases_in_a_row() {
    let mut failures = Vec::new();
    for clear in 1..=4 {
        let mut wire = Wire::new();
        let start = std::array::from_fn::<_, N, _>(|i| ((i * 7) % 16) as u8);
        wire.scans(&pinned(&start, 0));
        wire.wait(HOLD);
        let prior = render(&start);
        let mut erased = start;
        for pass in 0..2 {
            let full = pinned(&[if pass == 0 { 3 } else { 12 }; N], clear);
            let erase_end = erase_scan_count(clear);
            model(&mut erased, &full[..erase_end]);
            let (boundary, before) = (wire.seen.len(), wire.version());
            wire.scans(&full[..erase_end]);
            wire.wait(40_000);
            let erase = render(&erased);
            let changed = wire.version() - before;
            let published = wire.publications_since(boundary).to_vec();
            let leaks = erase_leaks(&wire.seen, boundary, &erase, &prior, &render(&[0; N]));
            if !leaks.is_empty() || changed != 0 {
                failures.push((clear, pass, changed, published.len(), published.first().map(|p| p.1[0]), erase[0]));
            }
        }
        let target = std::array::from_fn::<_, N, _>(|i| (i % 11 + 2) as u8);
        let draw = pinned(&target, clear);
        wire.scans(&draw[erase_scan_count(clear)..]);
        wire.wait(DEADLINE);
        if wire.pixels() != render(&target) {
            failures.push((clear, 9, 9, 9, Some(wire.pixels()[0]), render(&target)[0]));
        }
    }
    eprintln!("r7 two erases in a row: failures={failures:?}");
    assert!(failures.is_empty());
}

// 4. An erase-like full draw that is the final content (uniform white or black)
//    must be published, both with its conforming clear prefix and when it
//    arrives as an eight-pass matrix block without a leading neutral.
#[test]
fn r7_erase_like_uniform_final_content_is_published() {
    let mut failures = Vec::new();
    for shade in [15u8, 0u8] {
        for clear in 0..=4 {
            let mut wire = Wire::new();
            let start = std::array::from_fn::<_, N, _>(|i| (i % 14 + 1) as u8);
            wire.scans(&pinned(&start, 0));
            wire.wait(HOLD);
            assert_eq!(wire.pixels(), render(&start));
            let target = [shade; N];
            let full = pinned(&target, clear);
            let boundary = wire.seen.len();
            let before = wire.version();
            // The conforming full-draw trace: clear prefix, blank, matrix, blank.
            wire.scans(&full);
            wire.wait(DEADLINE);
            let held = (wire.version() - before, wire.pixels()[0]);
            wire.off();
            let off = (wire.version() - before, wire.pixels()[0]);
            if held.1 != rgb(shade) || off.1 != rgb(shade) {
                failures.push((shade, clear, held, off, wire.publications_since(boundary).len()));
            }
        }
        // Eight uniform matrix passes followed by their discharge, with no
        // leading neutral of the kind any conforming update carries.
        let mut wire = Wire::new();
        let start = std::array::from_fn::<_, N, _>(|i| (i % 14 + 1) as u8);
        wire.scans(&pinned(&start, 0));
        wire.wait(HOLD);
        let mut trace: Vec<Vec<u8>> = (0..8)
            .map(|pass| vec![MATRIX[shade as usize][pass] - b'0'; N]).collect();
        trace.push(vec![0u8; N]);
        let boundary = wire.seen.len();
        let before = wire.version();
        wire.scans(&trace);
        wire.wait(DEADLINE);
        let held = (wire.version() - before, wire.pixels()[0]);
        wire.off();
        let off = (wire.version() - before, wire.pixels()[0]);
        if held.1 != rgb(shade) || off.1 != rgb(shade) {
            failures.push((shade, 100, held, off, wire.publications_since(boundary).len()));
        }
    }
    eprintln!("r7 erase-like uniform final: failures={failures:?}");
    assert!(failures.is_empty());
}
