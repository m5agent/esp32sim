use esp_soc::board::{Board,LcdI80Pins};
const PWR:u64=(1<<45)|(1<<46);
const SPV:u64=1<<17;
const CKV:u64=1<<18;
const LE:u64=1<<15;
fn drive(p:&mut Board,t:u64,pins:u64) {p.advance_to(t);p.gpio_output_at(t,&[],PWR|SPV|CKV|LE,pins);}
fn scan(p:&mut Board,t:&mut u64,byte:u8,latch_final:bool) {
    let pins=LcdI80Pins {width:8, data:std::array::from_fn(|i|[6,14,7,12,9,11,8,10].get(i).map_or(0,|pin|1<<pin)), write:1<<16,select:1<<13,dc:0};
    for (mask,delay) in [(SPV|CKV,7),(CKV,10),(0,0),(CKV,8),(SPV|CKV,10),(SPV,0),(SPV|CKV,18),(SPV,0),(SPV|CKV,18),(SPV,0)] {
        drive(p,*t,PWR|mask);
        *t+=delay*240+1;
    }
    for row in 0..540 {
        drive(p,*t,PWR|SPV|CKV);
        p.lcd_i80_data(pins,&[byte;256]);
        *t+=7*240;
        if row!=539 || latch_final {
            drive(p,*t,PWR|SPV);
            drive(p,*t+1,PWR|SPV|LE);
            drive(p,*t+2,PWR|SPV);
            *t+=3;
        }
    }
    *t+=230*240;
}
#[test]
fn smooth_black_mixes_explicit_and_inferred_final_le() {
    for drop in [false,true] {
        let mut p=crate::board::make_board("papers3").unwrap();
        let mut t=0;
        // smoothUpdate(BLACK) with an all-black target. Clear and discharge
        // use the delayed row-step path; draw uses an explicit final LE.
        for _ in 0..5 {scan(&mut p,&mut t,0x55,false);}
        for _ in 0..5 {scan(&mut p,&mut t,0,true);}
        scan(&mut p,&mut t,0,false);
        if drop {drive(&mut p,t,0)} else {p.advance_to(t+24_000_000)}
        let (_,_,frame,ver)=p.display().unwrap();
        println!("smooth black, drop={drop}: pixel={:#06x}, version={ver}",frame[0]);
        assert_eq!((frame[0],ver),(0,1));
    }
}

#[test]
fn erase_and_draw_stay_in_one_publication_with_preparation_gap() {
    let mut p = crate::board::make_board("papers3").unwrap();
    let mut t = 0;
    for _ in 0..5 { scan(&mut p, &mut t, 0x55, false); }
    scan(&mut p, &mut t, 0, false);
    t += 24_000_000;
    p.advance_to(t);
    assert_eq!(p.display_version(), 1);

    for _ in 0..8 { scan(&mut p, &mut t, 0xaa, false); }
    scan(&mut p, &mut t, 0, false);
    t += 80 * 240_000; // Guest-side preparation before drawing.
    p.advance_to(t);
    assert_eq!(p.display_version(), 1);
    assert_eq!(p.display().unwrap().2[0], 0);
    for _ in 0..5 { scan(&mut p, &mut t, 0x5a, false); }
    scan(&mut p, &mut t, 0, false);
    assert_eq!(p.display_version(), 1);
    p.advance_to(t + 24_000_000);
    let (_, _, frame, version) = p.display().unwrap();
    assert_eq!((frame[0], frame[540 * 2], version), (0, 0xffff, 2));
}
