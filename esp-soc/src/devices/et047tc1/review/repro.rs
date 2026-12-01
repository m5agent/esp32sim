use super::Et047tc1;

fn scans(p: &mut Et047tc1, byte: u8, count: usize) {
    for _ in 0..count {
        p.start_scan();
        p.enable_pipelined_scan();
        for row in 0..540 {
            if row != 0 { p.latch(); }
            p.shift(&[byte;240]);
        }
        p.finish_pipeline_scan();
    }
}

#[test]
fn a_single_extra_neutral_hides_the_next_full_preamble() {
    let mut p = Et047tc1::default();
    scans(&mut p, 0, 1); // inserted scan
    scans(&mut p, 0, 1); // CLEAR_NONE pre-draw
    scans(&mut p, 0x55, 5);
    scans(&mut p, 0, 1);
    p.settle_pipeline_refresh();
    assert_eq!((p.frame[0],p.version),(0,1));
}

#[test]
fn five_pass_binary_differential_publishes_before_power_off() {
    let mut p = Et047tc1::default(); // white previous plane
    scans(&mut p, 0x55, 5); // partialUpdate with setPasses(5)
    scans(&mut p, 0, 1);
    p.power_off();
    assert_eq!((p.frame[0],p.version),(0,1));
}

#[test]
fn uniform_4bpp_full_is_not_an_erase_prefix() {
    let mut p = Et047tc1::default();
    scans(&mut p, 0, 1);
    for symbol in [2,2,2,1,2,1,1,2] {scans(&mut p,symbol*0x55,1);}
    scans(&mut p, 0, 1);
    p.power_off();
    assert_eq!((p.frame[0],p.version),(0x73ae,1)); // shade 7 (119)
}

#[test]
fn two_neutral_noops_then_binary_full_updates_publish_without_lag() {
    let mut p = Et047tc1::default();
    scans(&mut p, 0, 14);
    p.settle_pipeline_refresh();
    assert_eq!(p.version, 0);
    let mut actual = Vec::new();
    for code in [0x55, 0xaa, 0x55] {
        scans(&mut p, 0, 1);
        scans(&mut p, code, 5);
        scans(&mut p, 0, 1);
        p.settle_pipeline_refresh();
        actual.push((p.version, p.frame[0]));
    }
    assert_eq!(actual, [(1, 0), (2, 0xffff), (3, 0)]);
}
