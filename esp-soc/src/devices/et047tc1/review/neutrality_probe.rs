
#[test]
fn review_r6_every_discharge_publish_does_not_change_decoding() {
    let mut eager = panel();
    let mut quiet = panel();
    let mut seed = 0xec7f93a0597b78e5;
    let mut discharges = 0;
    let mut eligible = 0;
    let mut updates = 0;
    for burst in 0..128 {
        eager.reset_pipeline_sequence();
        quiet.reset_pipeline_sequence();
        for step in 0..16 {
            let random = std::array::from_fn::<_, PIXELS, _>(|_| (prng(&mut seed) % 16) as u8);
            let binary = random.map(|p| p % 2 * 3);
            let gray = random.map(|p| p % 4);
            let start = [3; PIXELS];
            let clear = prng(&mut seed) % 5;
            let mut trace = match step % 5 {
                0 => codes(Mode::Full4(clear), &start, &random, WIDTH, HEIGHT),
                1 => codes(Mode::Rect1(clear), &start, &binary, WIDTH, HEIGHT),
                2 => codes(Mode::Full2(clear), &start, &gray, WIDTH, HEIGHT),
                3 => codes(Mode::Diff2, &gray, &start, WIDTH, HEIGHT),
                _ => codes(Mode::Smooth1(step % 2 == 0), &start, &binary, WIDTH, HEIGHT),
            };
            let at = prng(&mut seed) % trace.len();
            match prng(&mut seed) % 8 {
                0 => trace.insert(at, vec![0; PIXELS]),
                1 => { trace.remove(at); }
                2 => trace.insert(at, random.iter().map(|p| p % 4).collect()),
                _ => {}
            }
            for (index, scan) in trace.iter().enumerate() {
                let start_id = eager.pipeline_discharge_id();
                emit(&mut eager, std::slice::from_ref(scan));
                emit(&mut quiet, std::slice::from_ref(scan));
                assert_eq!(eager.pipeline_discharge_id(), quiet.pipeline_discharge_id());
                if start_id != eager.pipeline_discharge_id() {
                    discharges += 1;
                    eligible += usize::from(!eager.last_discharge_erase);
                    eager.publish_pipeline_candidate();
                }
                assert_eq!(eager.committed, quiet.committed, "burst={burst} update={step} scan={index}");
                assert_eq!(eager.optical, quiet.optical);
                assert_eq!(eager.pixel_wave, quiet.pixel_wave);
                assert_eq!(eager.pixel_passes, quiet.pixel_passes);
                assert_eq!(eager.erase_mask, quiet.erase_mask);
                assert_eq!((eager.erase_signature, eager.optional_fine_neutral, eager.drive_since_discharge),
                    (quiet.erase_signature, quiet.optional_fine_neutral, quiet.drive_since_discharge));
                assert_eq!((eager.draw_scans,eager.neutral_scans,eager.last_discharge_erase,
                    eager.draw_has_preamble,eager.erase_like,eager.pipeline_dirty),
                    (quiet.draw_scans,quiet.neutral_scans,quiet.last_discharge_erase,
                    quiet.draw_has_preamble,quiet.erase_like,quiet.pipeline_dirty));
            }
            updates += 1;
        }
    }
    assert_eq!(quiet.version, 0);
    assert!(eager.version > 1);
    eprintln!("paired checks: updates={updates}, discharges={discharges}, eligible={eligible}, eager publications={}", eager.version);
}
