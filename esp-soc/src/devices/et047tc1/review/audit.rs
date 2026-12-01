// Adapted from the third-round independent audit. The compact fixture
// invokes production integration, pass capture and publication methods.
use super::Et047tc1;
include!("oracle.rs");
#[path = "repro.rs"]
mod repro;

const WIDTH: usize = 16;
const HEIGHT: usize = 4;
const PIXELS: usize = WIDTH * HEIGHT;

fn panel() -> Et047tc1 {
    let mut panel = Et047tc1::default();
    panel.optical.truncate(PIXELS);
    panel.pixel_wave.truncate(PIXELS);
    panel.pixel_passes.truncate(PIXELS);
    let end = Et047tc1::portrait(PIXELS - 1) + 1;
    panel.frame.truncate(end);
    panel.committed.truncate(end);
    panel.wave.truncate(PIXELS);
    panel.endpoint.truncate(PIXELS);
    panel
}

fn reset(panel: &mut Et047tc1) {
    panel.reset_pipeline_sequence();
    panel.optical.fill(15);
    panel.committed.fill(0xffff);
    panel.frame.fill(0xffff);
    panel.version = 0;
}

fn emit(panel: &mut Et047tc1, trace: &[Vec<u8>]) {
    panel.burst_active = true;
    for scan in trace {
        panel.scan.clear();
        let (groups, _) = scan.as_chunks::<4>();
        panel.scan.extend(groups.iter().map(|p| p[0] << 6 | p[1] << 4 | p[2] << 2 | p[3]));
        for (row, _) in scan.as_chunks::<WIDTH>().0.iter().enumerate() {
            let packed = &panel.scan[row * WIDTH / 4..(row + 1) * WIDTH / 4];
            let line: [u8; WIDTH / 4] = packed.try_into().unwrap();
            panel.integrate_line(row * WIDTH / 4, &line);
        }
        panel.record_pipeline_pass();
    }
}

fn rgb(level: u8) -> u16 {
    let value = u16::from(level) * 17;
    (value >> 3) << 11 | (value >> 2) << 5 | (value >> 3)
}

fn frame(panel: &Et047tc1) -> Vec<u16> {
    (0..PIXELS).map(|i| panel.frame[Et047tc1::portrait(i)]).collect()
}

fn prng(seed: &mut u64) -> usize {
    *seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
    (*seed >> 32) as usize
}

#[test]
fn independent_default_oracle_matches_16384_updates() {
    let mut panel = panel();
    let mut seed = 0x99be61a3cfe47359;
    let mut updates = 0;
    for sequence in 0..2048 {
        reset(&mut panel);
        let mut old = vec![3; PIXELS];
        emit(&mut panel, &codes(Mode::Full2(0), &old, &old, WIDTH, HEIGHT));
        panel.settle_pipeline_refresh();
        for step in 0..8 {
            let mut ix = prng(&mut seed) % 13;
            if matches!(ix, 8 | 10) && old.iter().any(|s| s % 3 != 0) { ix = prng(&mut seed) % 4; }
            let mode = match ix {
                0..=3 => Mode::Full1(ix),
                4..=7 => Mode::Full2(ix - 4),
                8 => Mode::Diff1,
                9 => Mode::Diff2,
                10 => Mode::Rows1,
                11 => Mode::Rows2,
                _ => Mode::Fast1,
            };
            let binary = matches!(mode, Mode::Full1(_) | Mode::Diff1 | Mode::Rows1 | Mode::Fast1);
            let draw = prng(&mut seed) % 5;
            let new = (0..PIXELS).map(|i| {
                let r = prng(&mut seed);
                let delta = matches!(mode, Mode::Diff1 | Mode::Diff2 | Mode::Rows1 | Mode::Rows2);
                if delta && draw == 0 || ix == 10 && (i / WIDTH == 0 || i / WIDTH >= HEIGHT - 1) {
                    old[i]
                } else if delta && draw == 1 && ix % 2 == 1 {
                    if i % 2 == 0 { old[i] } else { [1, 2, 1, 2][old[i] as usize] }
                } else if binary {
                    if draw == 2 { 0 } else if draw == 3 { 3 } else { (r % 2 * 3) as u8 }
                } else if draw == 2 && ix < 8 {
                    2 + (r % 2) as u8
                } else {
                    (r % 4) as u8
                }
            }).collect::<Vec<_>>();
            let before = panel.version;
            emit(&mut panel, &codes(mode, &old, &new, WIDTH, HEIGHT));
            if prng(&mut seed).is_multiple_of(4) { panel.power_off(); } else { panel.settle_pipeline_refresh(); }
            let expected = new.iter().map(|&value| rgb(value * 5)).collect::<Vec<_>>();
            assert_eq!(frame(&panel), expected, "sequence={sequence} step={step} mode={mode:?}");
            assert_eq!(panel.version - before, u64::from(old != new), "sequence={sequence} step={step} mode={mode:?}");
            old = new;
            updates += 1;
        }
    }
    assert_eq!(updates, 16_384);
}

#[test]
fn next_full_update_recovers_from_1536_wire_faults() {
    let mut panel = panel();
    let mut seed = 0xec7f93a0597b78e5;
    let old = vec![3; PIXELS];
    for trial in 0..1536 {
        reset(&mut panel);
        let mode = match prng(&mut seed) % 3 { 0 => Mode::Full1(0), 1 => Mode::Full2(0), _ => Mode::Diff2 };
        let range = if matches!(mode, Mode::Full1(_)) { 2 } else { 4 };
        let target = (0..PIXELS).map(|_| {
            let value = (prng(&mut seed) % range) as u8;
            if range == 2 { value * 3 } else { value }
        }).collect::<Vec<_>>();
        let mut trace = codes(mode, &old, &target, WIDTH, HEIGHT);
        let at = prng(&mut seed) % trace.len();
        match trial % 3 {
            0 => trace.insert(at, vec![0; PIXELS]),
            1 => { trace.remove(at); }
            _ => trace.truncate(at),
        }
        emit(&mut panel, &trace);
        // Alternate between a separate idle-delimited fault burst and a
        // subsequent full draw arriving while the rail and burst stay up.
        if trial % 2 == 0 { panel.settle_pipeline_refresh(); }
        for step in 0..5 {
            let shade = if step % 2 == 0 { 0 } else { 3 };
            let desired = vec![shade; PIXELS];
            let before = panel.version;
            let delta = u64::from(frame(&panel).iter().any(|&value| value != rgb(shade * 5)));
            emit(&mut panel, &codes(Mode::Full1(0), &old, &desired, WIDTH, HEIGHT));
            panel.settle_pipeline_refresh();
            assert_eq!(frame(&panel), vec![rgb(shade * 5); PIXELS], "trial={trial} recovery={step}");
            assert_eq!(panel.version - before, delta, "trial={trial} recovery={step}");
        }
    }
}

#[test]
fn four_bit_matrix_and_source_specific_clear_and_row_behavior() {
    let mut panel = panel();
    let white = vec![3; PIXELS];
    let shades = (0..PIXELS).map(|i| (i % 16) as u8).collect::<Vec<_>>();
    for clear in 0..5 {
        emit(&mut panel, &codes(Mode::Full4(clear), &white, &shades, WIDTH, HEIGHT));
        panel.settle_pipeline_refresh();
        assert_eq!(frame(&panel), shades.iter().map(|&level| rgb(level)).collect::<Vec<_>>());
    }

    let light = vec![2; PIXELS];
    emit(&mut panel, &codes(Mode::Full2(4), &white, &light, WIDTH, HEIGHT));
    panel.settle_pipeline_refresh();
    // CLEAR_BLACK suppresses the white coarse drives; the light-gray
    // fine drive is black. The actual stream cannot lighten the panel.
    assert_eq!(frame(&panel), vec![rgb(0); PIXELS]);

    let black = vec![0; PIXELS];
    emit(&mut panel, &codes(Mode::Rows2, &black, &white, WIDTH, HEIGHT));
    panel.settle_pipeline_refresh();
    assert_eq!(frame(&panel), vec![rgb(15); PIXELS]);
    for mode in [Mode::Rect1(3), Mode::Rect2(3), Mode::Smooth1(true), Mode::Smooth1(false)] {
        emit(&mut panel, &codes(mode, &white, &black, WIDTH, HEIGHT));
        panel.settle_pipeline_refresh();
    }
}

#[test]
fn missing_binary_preamble_recovers_at_rail_drop_and_differential_across_rails() {
    let mut panel = panel();
    let white = vec![3; PIXELS];
    let black = vec![0; PIXELS];
    let mut trace = codes(Mode::Full1(0), &white, &black, WIDTH, HEIGHT);
    trace.remove(0);
    emit(&mut panel, &trace);
    panel.power_off();
    assert_eq!(frame(&panel), vec![rgb(0); PIXELS]);
    for (old, target) in [(&black, &white), (&white, &black), (&black, &white), (&white, &black)] {
        emit(&mut panel, &codes(Mode::Diff1, old, target, WIDTH, HEIGHT));
        panel.power_off();
        assert_eq!(frame(&panel), target.iter().map(|&value| rgb(value * 5)).collect::<Vec<_>>());
    }
}

#[test]
fn publishing_committed_pixels_preserves_an_active_matrix_draw() {
    let mut panel = panel();
    let white = vec![3; PIXELS];
    let black = vec![0; PIXELS];
    emit(&mut panel, &codes(Mode::Diff1, &white, &black, WIDTH, HEIGHT));
    let shades = vec![7; PIXELS];
    let trace = codes(Mode::Full4(4), &black, &shades, WIDTH, HEIGHT);
    let split = trace.len() - 4;
    emit(&mut panel, &trace[..split]);

    let optical = panel.optical.clone();
    let history = panel.pixel_wave.clone();
    let passes = panel.pixel_passes.clone();
    let classifier = (panel.draw_scans, panel.neutral_scans, panel.last_discharge_erase,
        panel.draw_has_preamble, panel.erase_like, panel.pipeline_dirty);
    panel.publish_pipeline_candidate();
    assert_eq!(frame(&panel), vec![rgb(0); PIXELS]);
    assert_eq!(panel.optical, optical);
    assert_eq!(panel.pixel_wave, history);
    assert_eq!(panel.pixel_passes, passes);
    assert_eq!(classifier, (panel.draw_scans, panel.neutral_scans, panel.last_discharge_erase,
        panel.draw_has_preamble, panel.erase_like, panel.pipeline_dirty));

    emit(&mut panel, &trace[split..]);
    panel.publish_pipeline_candidate();
    assert_eq!(frame(&panel), vec![rgb(7); PIXELS]);
    assert_eq!(panel.version, 2);
}

mod neutrality_probe {
    use super::*;
    include!("neutrality_probe.rs");
}
