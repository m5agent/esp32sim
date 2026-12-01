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
    publications: Vec<Vec<u16>>,
}

impl Wire {
    fn new() -> Self { Self { board: make_board("papers3").unwrap(), now: 0, pause_after_dma: None, publications: Vec::new() } }
    fn drive(&mut self, bits: u64) {
        self.board.advance_to(self.now);
        self.remember_publication();
        self.board.gpio_output_at(self.now, &[], PWR | SPV | CKV | LE, bits);
        self.remember_publication();
        self.now += 1;
    }
    fn wait(&mut self, us: u64) {
        self.now += us * US;
        self.board.advance_to(self.now);
        self.remember_publication();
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
            if row < H {
                let (pixels, _) = symbols[row * W..(row + 1) * W].as_chunks::<4>();
                for (dst, pixels) in bytes.iter_mut().zip(pixels) {
                    *dst = pixels[0]<<6 | pixels[1]<<4 | pixels[2]<<2 | pixels[3];
                }
            }
            self.board.lcd_i80_data(pins, &bytes[..if fast {256} else {248}]);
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
    fn remember_publication(&mut self) {
        if self.version() != self.publications.len() as u64 {
            assert_eq!(self.version(), self.publications.len() as u64 + 1);
            self.publications.push(self.pixels());
        }
    }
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

#[test]
fn gap_and_rail_controls_for_redrawing_one_row_range() {
    let mut seed = 0x94e3de87b4d9501b;
    let mut counts = [[0; 3]; 3]; // cases, frame mismatches, version mismatches
    let mut first_bad = None;
    for i in 0..75 {
        let mut p = Wire::new();
        let old = (0..N).map(|j| ((j + i) % 16) as u8).collect::<Vec<_>>();
        let new = (0..N).map(|_| rand(&mut seed, 16) as u8).collect::<Vec<_>>();
        let row = rand(&mut seed, H - 1);
        let gap = match i % 3 {
            0 => 300 + rand(&mut seed, 98_000),
            1 => 101_000 + rand(&mut seed, 30_000),
            _ => 300 + rand(&mut seed, 98_000),
        };
        p.emit(&pinned(&old, i % 5));
        if i % 3 == 2 { p.off(); }
        p.wait(gap as u64);
        let separate = i % 3 != 0;
        assert_eq!(p.version(), u64::from(separate));
        if separate { assert_eq!(p.pixels(), render(&old)); }

        // Source-derived 4bpp full-width, two-row rectangle: rows outside it receive neutral symbols.
        let mut second = pinned(&new, (i / 3) % 5);
        for scan in &mut second {
            for (idx, value) in scan.iter_mut().enumerate() {
                if !(row..row+2).contains(&(idx / W)) { *value = 0; }
            }
        }
        p.emit(&second);
        if i % 2 == 0 { p.off(); } else { p.wait(HOLD); }
        let expected = (0..N).map(|idx| if (row..row+2).contains(&(idx / W)) { new[idx] } else { old[idx] })
            .collect::<Vec<_>>();
        let expected = render(&expected);
        let got = p.pixels();
        let group = &mut counts[i % 3];
        group[0] += 1;
        group[1] += usize::from(got != expected);
        let one_completed = p.publications.as_slice() == [expected.clone()];
        let both_completed = p.publications.as_slice() == [render(&old), expected.clone()];
        // A deadline can publish the older eligible rectangle while
        // the next draw is in progress. Reject any other intermediate frame.
        group[2] += usize::from(!(both_completed || (!separate && one_completed)));
        if let Some(j) = got.iter().zip(&expected).position(|(a,b)| a != b) {
            first_bad.get_or_insert((i, gap, j, got[j], expected[j], p.version()));
        }
    }
    eprintln!("coalescing (short-held,long-held,short-rail): {counts:?}; first mismatch={first_bad:?}");
    assert_eq!(counts, [[25,0,0];3]);
}

#[test]
fn recover_from_random_active_extra_missing_and_aborted_scans() {
    let mut seed = 0xf5ca9bed197ad031;
    let mut counts = [[0; 3]; 3];
    for i in 0..36 {
        let mut p = Wire::new();
        let first = (0..N).map(|_| rand(&mut seed, 16) as u8).collect::<Vec<_>>();
        let wanted = (0..N).map(|_| rand(&mut seed, 16) as u8).collect::<Vec<_>>();
        let trace = pinned(&first, i % 5);
        let at = rand(&mut seed, trace.len());
        for (j, scan) in trace.iter().enumerate() {
            if at == j {
                match i % 3 {
                    0 => {
                        let extra = (0..N).map(|_| rand(&mut seed, 4) as u8).collect::<Vec<_>>();
                        p.scan(&extra, 540, true, false);
                    }
                    1 => continue,
                    _ => {
                        p.scan(scan, 4 + rand(&mut seed, 535), true, true);
                        continue;
                    }
                }
            }
            p.scan(scan, 540, true, j % 2 == 0);
        }
        if i % 4 == 0 { p.off(); }
        p.wait(if i % 2 == 0 { 125_000 } else { 7_000 });
        let before = p.version();
        p.emit(&pinned(&wanted, (i / 3) % 5));
        if i % 2 == 0 { p.off(); } else { p.wait(HOLD); }
        counts[i % 3][0] += 1;
        counts[i % 3][1] += usize::from(p.pixels() != render(&wanted));
        let new_versions = &p.publications[before as usize..];
        let expected = render(&wanted);
        // The deadline can deliver one previously committed opaque
        // fault frame during the recovery draw, before the new target.
        counts[i % 3][2] += usize::from(!matches!(new_versions, [only] if only == &expected)
            && !matches!(new_versions, [fault, last] if fault != last && last == &expected));
    }
    eprintln!("fault recovery (active extra, missing, physically aborted): {counts:?}");
    assert_eq!(counts, [[12,0,0];3]);
}

#[test]
fn rectangles_all_clears_and_unknown_waveform_use_the_emitted_pixels() {
    let mut cases = 0;
    for clear in 0..5 {
        for hold in [false,true] {
            for two_bit in [false,true] {
                let mut p = Wire::new();
                let start = [3;N];
                let target: [u8; N] = std::array::from_fn(|i| if two_bit { (i % 4) as u8 } else { (i % 2 * 3) as u8 });
                let trace = codes(if two_bit {Mode::Rect2(clear)} else {Mode::Rect1(clear)}, &start, &target, W, H);
                let mut expected = [15;N];
                scalar(&mut expected, &trace);
                p.emit(&trace);
                if hold { p.wait(HOLD); } else { p.off(); }
                assert_eq!(p.pixels(), render(&expected));
                assert_eq!(p.version(), u64::from(expected.iter().any(|&x| x != 15)));
                cases += 1;
            }
        }
    }

    let mut p = Wire::new();
    let mut trace = vec![vec![0;N]];
    for sym in [1,2,1,2,1,2,1,2] { trace.push(vec![sym;N]); }
    trace.push(vec![0;N]);
    p.emit(&trace);
    p.wait(HOLD);
    assert_eq!(p.pixels(), render(&[15;N]));
    eprintln!("rectangle and clear controls: {cases}/20; unmatched eight-pass waveform: 1/1");
}

#[test]
fn smooth_four_bit_has_no_neutral_before_the_matrix() {
    let shades = (0..N).map(|i| (i % 16) as u8).collect::<Vec<_>>();
    let mut counts = [0;2];
    for drop in [false,true] {
        let mut p = Wire::new();
        for _ in 0..5 { p.scan(&[2;N], 540, true, false); }
        for (pass, _) in MATRIX[0].iter().enumerate() {
            let symbols = shades.iter().map(|&s| MATRIX[s as usize][pass] - b'0').collect::<Vec<_>>();
            p.scan(&symbols, 540, true, true);
        }
        p.scan(&[0;N], 540, true, false);
        if drop { p.off(); } else { p.wait(HOLD); }
        let pixels = p.pixels();
        let bad = pixels[..16].iter().zip(render(&shades[..16])).filter(|(a,b)| **a != *b).count();
        eprintln!("smooth4 drop={drop}: shade mismatches={bad}/16; shade1={:#06x}; version={}", pixels[1],p.version());
        counts[usize::from(drop)] = bad;
    }
    assert_eq!(counts, [0,0]);
}

#[test]
fn held_rail_animation_publishes_each_draw_and_an_erase_pause_stays_internal() {
    let mut p = Wire::new();
    let white = [3;N];
    for i in 0..32 {
        let target = [if i % 2 == 0 { 0 } else { 3 };N];
        p.emit(&codes(Mode::Full1(0), &white, &target, W, H));
        p.wait(5_000);
        assert_eq!(p.version(), i + 1);
    }
    p.wait(HOLD);
    assert_eq!(p.version(), 32);
    p.emit(&codes(Mode::Full1(0), &white, &[0;N], W, H));
    p.wait(HOLD);
    assert_eq!(p.version(), 33);
    for _ in 0..8 { p.scan(&[2;N], 540, true, false); }
    p.scan(&[0;N], 540, true, false);
    assert_eq!(p.version(), 33);
    p.wait(40_000);
    assert_eq!(p.version(), 33);
    assert_eq!(p.pixels(), render(&[0;N]));
    let draw = std::array::from_fn::<_, N, _>(|i| if i % 2 == 0 { 1 } else { 2 });
    for _ in 0..5 { p.scan(&draw, 540, true, false); }
    p.scan(&[0;N], 540, true, false);
    p.wait(HOLD);
    assert_eq!(p.version(), 34);
    assert_eq!(p.pixels(), render(&draw.map(|symbol| if symbol == 1 { 0 } else { 15 })));
    eprintln!("animation: 32 publications over 32 updates; erase pause: no intermediate publication");
}

#[test]
fn mixed_wire_order_survives_legacy_and_pipeline_on_the_same_rail() {
    let mut results = Vec::new();
    let mut frame_mismatch = 0;
    for legacy_first in [false,true] {
        for legacy_neutral in [false,true] {
            for rail_between in [false,true] {
                let mut p = Wire::new();
                let fast = codes(Mode::Full1(0), &[3;N], &[0;N], W, H);
                let legacy = |p: &mut Wire| {
                    p.scan(&[2;N],540,false,true);
                    if legacy_neutral { p.scan(&[0;N],540,false,true); }
                };
                if legacy_first { legacy(&mut p); } else { p.emit(&fast); }
                if rail_between { p.off(); }
                p.wait(5_000);
                if legacy_first { p.emit(&fast); } else { legacy(&mut p); }
                p.off();
                let expected = if legacy_first {0} else {15};
                let wrong = p.pixels() != render(&[expected;N]);
                frame_mismatch += usize::from(wrong);
                results.push((legacy_first, legacy_neutral, rail_between, wrong, p.pixels()[0], p.version()));
            }
        }
    }
    eprintln!("mixed (legacy first, explicit legacy zero scan, rail between, wrong, pixel, version): {results:?}");
    assert_eq!(frame_mismatch, 0);
}

#[test]
fn duplicate_dma_must_not_integrate_a_prior_latch_twice() {
    let mut p = Wire::new();
    let mut symbols = [0;N];
    symbols[..W].fill(1);
    p.scan_with_duplicate(&symbols,540,true,true,Some(8));
    p.wait(HOLD);
    let got = p.pixels()[0];
    eprintln!("duplicate DMA delivered without LE: pixel={got:#06x}; expected={:#06x}",rgb(10));
    assert_eq!(got, rgb(10));
}

#[test]
fn late_explicit_le_must_rearm_publication() {
    let mut p = Wire::new();
    p.pause_after_dma = Some(3);
    let mut symbols = [0; N];
    symbols[3 * W..].fill(1);
    p.scan(&symbols, 4, true, true);
    p.wait(HOLD);
    let held = (p.pixels()[3 * W], p.version());
    p.off();
    let rail = (p.pixels()[3 * W], p.version());
    eprintln!("late LE: held={held:?}; after rail loss={rail:?}");
    assert_eq!(rail, (rgb(10), 1));
    assert_eq!(held, rail);
}

#[test]
fn opaque_continuous_drive_publishes_within_the_latency_bound() {
    let mut p = Wire::new();
    let update = codes(Mode::Diff1, &[3;N], &[0;N], W, H);
    for _ in 0..16 {
        p.emit(&update);
        p.wait(5_000);
    }
    assert_eq!(p.version(), 1);
    assert_eq!(p.pixels(), render(&[0;N]));
}
