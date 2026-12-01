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
}

impl Wire {
    fn new() -> Self { Self { board: make_board("papers3").unwrap(), now: 0, pause_after_dma: None, legacy_from_row: None, tail_symbol: 0 } }
    fn drive(&mut self, bits: u64) {
        self.board.advance_to(self.now);
        self.board.gpio_output_at(self.now, &[], PWR | SPV | CKV | LE, bits);
        self.now += 1;
    }
    fn wait(&mut self, us: u64) {
        let end = self.now + us * US;
        while let Some(deadline) = self.board.next_deadline().filter(|&d| d <= end) {
            self.board.advance_to(deadline);
        }
        self.now = end;
        self.board.advance_to(self.now);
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
            if row == 539 { bytes[0] = self.tail_symbol << 6; }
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

fn model(levels: &mut [u8; N], trace: &Trace) {
    for (index, level) in levels.iter_mut().enumerate() {
        *level = pixel_model(*level, trace.iter().map(|scan| scan[index]));
    }
}

fn smooth4(white: bool, levels: &[u8]) -> Trace {
    let mut trace = vec![vec![if white {2} else {1}; N]; 5];
    trace.extend(pinned(levels, 0).into_iter().skip(1));
    trace
}

#[test]
fn erase_discharge_quiet_from_clean_burst() {
    let mut unexpected = Vec::new();
    for (clear, erase_passes) in CLEAR.iter().enumerate().take(5).skip(1) {
        for gap in [1_000, 3_000, 5_000, 50_000, 150_000] {
            let mut wire = Wire::new();
            let initial = [7; N];
            emit_explicit(&mut wire, &pinned(&initial, 0));
            wire.wait(HOLD);
            let before = wire.version();
            let shade = [4; N];
            let trace = pinned(&shade, clear);
            let erase_end = erase_passes.len() * 8 + 1;
            emit_explicit(&mut wire, &trace[..erase_end]);
            wire.wait(gap);
            let after_erase = wire.version();
            emit_explicit(&mut wire, &trace[erase_end..]);
            wire.wait(HOLD);
            let expected_erase = before + u64::from(gap >= 100_000);
            if (after_erase, wire.version(), wire.pixels()[0]) != (expected_erase, expected_erase+1, rgb(4)) {
                unexpected.push((clear, gap, after_erase, wire.version(), wire.pixels()[0]));
            }
        }
    }
    eprintln!("clean erase/discharge controls: 20 cases, mismatches={unexpected:?}");
    assert!(unexpected.is_empty());
}

#[test]
fn deadline_or_idle_can_publish_erase_after_opaque_update() {
    let mut failures = Vec::new();
    for explicit_tail in [true, false] {
        for use_deadline in [true, false] {
            let mut wire = Wire::new();
            let mut old = [3;N];
            let mut t_first_discharge = 0;
            for i in 0..if use_deadline {10} else {1} {
                let target = std::array::from_fn(|p| if (i+p)%2 == 0 {0} else {3});
                for row in codes(Mode::Diff1, &old, &target, W, H) {
                    wire.scan(&row, 540, true, explicit_tail);
                }
                if i == 0 { t_first_discharge = wire.now - (if explicit_tail {230} else {237})*US - 2; }
                wire.wait(5_000);
                old = target;
            }
            let clear = pinned(&[7;N], 4);
            for row in &clear[..9] { wire.scan(row, 540, true, explicit_tail); }
            if !explicit_tail && use_deadline { wire.wait(5_000); }
            if !use_deadline { wire.wait(101_000); }
            let during = (wire.version(), wire.pixels()[0], wire.pixels()[1]);
            let age = (wire.now-t_first_discharge)/US;
            if use_deadline { assert!(age >= 250_000); }

            for row in &clear[9..] { wire.scan(row, 540, true, explicit_tail); }
            wire.wait(500_000);
            let after_idle = (wire.version(), wire.pixels()[0]);
            wire.off();
            let after_rail = (wire.version(), wire.pixels()[0]);
            eprintln!("explicit_tail={explicit_tail}, deadline={use_deadline}: erase at age {age}us, during={during:?}, after 500ms idle={after_idle:?}, rail={after_rail:?}");
            assert_eq!(after_rail.1, rgb(7));
            // A deadline may publish the eligible preceding differential
            // while the following erase is held. At idle the erased plane is visible.
            if (((during.1, during.2) == (rgb(0), rgb(0))) == use_deadline) || after_idle.1 != rgb(7)
                || after_idle != after_rail {

                failures.push((explicit_tail, use_deadline, during, after_idle, after_rail));
            }
        }
    }
    assert!(failures.is_empty(), "mid-update erase and stale final frame: {failures:?}");
}

#[test]
fn repeated_five_ms_animation_reports_cadence_and_erase_frames() {
    let mut failures = Vec::new();
    for kind in 0..12 {
        let mut wire = Wire::new();
        let mut publishes = Vec::new();
        let mut erase = 0;
        let mut current = [3;N];
        let mut expected = [15;N];
        let mut completed_frames = Vec::new();
        let mut update_budget = 0;
        for i in 0..32 {
            let update_start = wire.now;
            let binary = std::array::from_fn(|p| {
                if (p%2==0) ^ (i & (1 << (p%5)) != 0) {0} else {3}
            });
            let gray = std::array::from_fn(|p| ((p + i) % 4) as u8);
            let shades = std::array::from_fn::<_, N, _>(|p| {
                if p%2==0 {((p+i)%12 + 2) as u8} else {((p+i/12)%12 + 2) as u8}
            });
            let (trace, target) = match kind {
                0 => (codes(Mode::Full1(0), &current, &binary, W,H), binary),
                1 => (codes(Mode::Diff1, &current, &binary, W,H), binary),
                2 => (pinned(&shades, 4), gray),
                3 => (codes(Mode::Full2(3), &current, &gray, W,H), gray),
                4 => (codes(Mode::Rect1(3), &current, &binary, W,H), binary),
                5 => (codes(Mode::Rect2(3), &current, &gray, W,H), gray),
                6 => (codes(Mode::Rows1, &current, &binary, W,H), binary),
                7 => (codes(Mode::Rows2, &current, &gray, W,H), gray),
                8 => (codes(Mode::Fast1, &current, &binary, W,H), binary),
                9 => (codes(Mode::Smooth1(false), &current, &binary, W,H), binary),
                10 => (smooth4(true, &shades), gray),
                _ => {
                    let mut trace = pinned(&shades, 4);
                    for scan in &mut trace {
                        for (index, symbol) in scan.iter_mut().enumerate() {
                            if !(1..3).contains(&(index/W)) { *symbol=0; }
                        }
                    }
                    (trace, gray)
                }
            };
            current = target;
            model(&mut expected, &trace);
            completed_frames.push(render(&expected));
            for scan in trace {
                let before = wire.version();
                wire.scan(&scan, 540, true, false);
                if wire.version() != before {
                    publishes.push(wire.now / US);
                    erase += usize::from(!completed_frames.contains(&wire.pixels()));
                }
            }
            update_budget = update_budget.max((wire.now - update_start).div_ceil(US));
            let before = wire.version();
            wire.wait(5_000);
            if wire.version() != before {
                publishes.push(wire.now / US);
                erase += usize::from(!completed_frames.contains(&wire.pixels()));
            }
        }
        let max = publishes.windows(2).map(|w| w[1]-w[0]).max().unwrap_or(0);
        let trailing = wire.now / US - publishes.last().copied().unwrap_or(0);
        eprintln!("5 ms held rail kind={kind}: publications={}, first={:?}us, max_gap={max}us, trailing={trailing}us, update={update_budget}us, erase={erase}",
            publishes.len(), publishes.first());
        if max.max(trailing).max(publishes.first().copied().unwrap_or(trailing))
            > 250_000 + update_budget || erase != 0 {
            failures.push(kind);
        }
        wire.wait(HOLD);
        assert_eq!(wire.pixels(), render(&expected), "final animation frame kind={kind}");
    }
    assert!(failures.is_empty(), "failed animation modes: {failures:?}");
}

#[test]
fn random_overlapping_rectangles_and_mixed_depth_compare_entire_frame() {
    let mut seed = 0x49b85627344c97c1;
    let mut wire = Wire::new();
    let initial = std::array::from_fn::<_, N, _>(|i| (i%16) as u8);
    let mut expected = [15;N];
    let trace = pinned(&initial, 0);
    emit_explicit(&mut wire, &trace);
    model(&mut expected, &trace);
    let mut checks = 0;
    let mut failures = Vec::new();
    for i in 0..96 {
        let left = rand(&mut seed, W-3);
        let top = rand(&mut seed, H-1);
        let right = left + 2 + rand(&mut seed, W-left-1);
        let bottom = top + 1 + rand(&mut seed, H-top);
        let clear = rand(&mut seed, 5);
        let target = std::array::from_fn::<_, N, _>(|_| rand(&mut seed, 16) as u8);
        let old = expected.map(|s| s/5);
        let mut trace = match i%4 {
            0 => pinned(&target, clear),
            1 => codes(Mode::Full1(clear), &old, &target.map(|s| if s < 8 {0} else {3}), W,H),
            2 => codes(Mode::Diff2, &old, &target.map(|s| s%4), W,H),
            _ => codes(Mode::Full2(clear), &old, &target.map(|s| s%4), W,H),
        };
        if i%4 < 2 {
            for scan in &mut trace {
                for (index, symbol) in scan.iter_mut().enumerate() {
                    if !(left..right).contains(&(index%W)) || !(top..bottom).contains(&(index/W)) { *symbol=0; }
                }
            }
        }
        model(&mut expected, &trace);
        emit_explicit(&mut wire, &trace);
        if i%4 == 3 {
            if i%8 == 3 { wire.off(); } else { wire.wait(HOLD); }
            let (w,h,frame,_) = wire.board.display().unwrap();
            let wrong = frame.iter().enumerate().find(|&(pos, &actual)| {
                let x = pos % w as usize;
                let y = pos / w as usize;
                let expected_pixel = if y < W && x >= w as usize - H {
                    rgb(expected[(w as usize - 1 - x)*W + y])
                } else { 0xffff };
                actual != expected_pixel
            });
            if let Some((pos, value)) = wrong { failures.push((i,pos,*value)); }
            checks += w*h;
        } else { wire.wait([1_000,3_000,5_000,50_000,150_000][i%5]); }
    }
    eprintln!("96 mixed updates, 24 full glass comparisons, {checks} pixels, mismatches={failures:?}");
    assert!(failures.is_empty());
}

#[test]
fn rapid_repeated_inferred_discharge_never_arms_the_latency_deadline() {
    let mut wire = Wire::new();
    let white = [3;N];
    let start_version = wire.version();
    for i in 0..40 {
        let target = std::array::from_fn::<_, N, _>(|p| if (i+p)%2 == 0 {0} else {3});
        let trace = codes(Mode::Full1(0), &white, &target, W, H);
        for scan in trace { wire.scan(&scan, 540, true, false); }
        wire.wait(1_000);
    }
    let before_idle = wire.version() - start_version;
    let elapsed = wire.now / US;
    wire.wait(HOLD);
    eprintln!("40 complete inferred-tail draws with 1 ms gaps: {before_idle} versions after {elapsed}us, {} after idle", wire.version());
    assert!(before_idle > 0);
}

#[test]
fn qualified_prefix_then_legacy_width_preserves_suffix() {
    let mut wire = Wire::new();
    wire.legacy_from_row = Some(4);
    wire.tail_symbol = 1;
    wire.scan(&[1;N], 540, true, true);
    wire.off();
    let frame = wire.board.display().unwrap().2;
    eprintln!("mixed DMA lengths within one scan: qualified first-row={:04x}, legacy-width last-row={:04x}", frame[539], frame[0]);
    assert_eq!(frame[539], rgb(10));
    assert_eq!(frame[0], rgb(10), "latched suffix after qualification must be applied once");
}

#[test]
fn two_draw_gap_matrix_tracks_every_version() {
    for explicit_tail in [true,false] {
        let mut amounts = [0;5];
        gap_matrix(explicit_tail, &mut amounts);
        eprintln!("gap matrix explicit_tail={explicit_tail}, exact pairs by gap: {amounts:?}");
    }
}

fn gap_matrix(explicit_tail: bool, amounts: &mut [usize; 5]) {
    let gaps = [1_000,3_000,5_000,50_000,150_000];
    let mut bad = Vec::new();
    for mode in 0..12 {
        let mut exact = [0;5];
        let mut totals = [[0;3];5];
        let mut bad_final = 0;
        let mut changed_draws = 0;
        for clear in 1..=4 {
            for (g, gap) in gaps.iter().copied().enumerate() {
                let mut wire = Wire::new();
                let seed = [12;N];
                emit_explicit(&mut wire, &pinned(&seed, 0));
                wire.wait(HOLD);
                assert_eq!(wire.version(), 1);
                let mut first_seen = 0;
                let mut expected = seed;
                let mut old = [3;N];
                let mut expected_count = 0;
                let mut unexpected_candidate = false;
                for index in 0..2 {
                    let binary = std::array::from_fn::<_, N, _>(|p| {
                        if index == 0 && p%3 == 0 || index == 1 && p%3 != 1 {0} else {3}
                    });
                    let gray = std::array::from_fn::<_, N, _>(|p| ((p+index+1)%4) as u8);
                    let matrix = std::array::from_fn::<_, N, _>(|p| ((p+index*3)%16) as u8);
                    let trace = match mode {
                        0 => codes(Mode::Full1(clear), &old, &binary, W,H),
                        1 => codes(Mode::Full2(clear), &old, &gray, W,H),
                        2 => pinned(&matrix, clear),
                        3 => codes(Mode::Rect1(clear), &old, &binary, W,H),
                        4 => codes(Mode::Rect2(clear), &old, &gray, W,H),
                        5 => {
                            let mut trace = pinned(&matrix,clear);
                            for s in &mut trace {
                                for (i,symbol) in s.iter_mut().enumerate() {
                                    if !(1..3).contains(&(i/W)) { *symbol=0; }
                                }
                            }
                            trace
                        }
                        6 => codes(Mode::Rows1, &old, &binary, W,H),
                        7 => codes(Mode::Rows2, &old, &gray, W,H),
                        8 => codes(Mode::Smooth1(true), &old, &binary, W,H),
                        9 => codes(Mode::Smooth1(false), &old, &binary, W,H),
                        10 => smooth4(true,&matrix),
                        _ => smooth4(false,&matrix),
                    };
                    old = if matches!(mode,0|3|6|8|9) { binary } else {gray};
                    let previous = expected;
                    model(&mut expected, &trace);
                    expected_count += u64::from(expected != previous);
                    let allowed = [render(&previous), render(&expected)];
                    for scan in &trace {
                        let before = wire.version();
                        wire.scan(scan, 540, true, explicit_tail);
                        if wire.version() != before {
                            unexpected_candidate |= !allowed.contains(&wire.pixels());
                        }
                    }
                    let before = wire.version();
                    if index == 0 {
                        // Wire::scan includes the 230 us source gap. The replay
                        // accounts for that and the next scan's 7 us SPV setup.
                        wire.wait(gap-if explicit_tail {237} else {244});
                        first_seen = wire.version()-1;
                    } else {
                        wire.wait(HOLD);
                    }
                    if wire.version() != before {
                        unexpected_candidate |= !allowed.contains(&wire.pixels());
                    }
                }
                let actual_count = wire.version()-1;
                let final_wrong = wire.pixels() != render(&expected);
                bad_final += usize::from(final_wrong);
                changed_draws += expected_count;
                totals[g][0] += u64::from(first_seen == 1);
                totals[g][1] += actual_count;
                totals[g][2] += expected_count;
                exact[g] += usize::from(actual_count == expected_count && !final_wrong);
                amounts[g] += usize::from(actual_count == expected_count && !final_wrong);
                if actual_count > expected_count || final_wrong || unexpected_candidate {
                    bad.push((mode, clear, gap, first_seen, actual_count, expected_count, final_wrong, unexpected_candidate));
                }
            }
        }
        eprintln!("gap matrix mode={mode}: exact={exact:?} /4, first-visible and actual/expected totals={totals:?}, changed={changed_draws}, wrong final={bad_final}");
    }
    eprintln!("gap matrix explicit_tail={explicit_tail}, 240 pairs: extra or wrong final={bad:?}");
    assert!(bad.is_empty());
}
