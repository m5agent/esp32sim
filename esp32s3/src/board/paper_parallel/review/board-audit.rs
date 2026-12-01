use esp_soc::board::{Board, LcdI80Pins};
const US:u64=crate::periph::CPU_HZ/1_000_000;
const BOOST:u64=1<<46;
const OE:u64=1<<45;
const SPV:u64=1<<17;
const CKV:u64=1<<18;
const LE:u64=1<<15;
const DATA:[u32;8]=[6,14,7,12,9,11,8,10];
fn drive(board:&mut Board,t:u64,pins:u64) {
    board.advance_to(t);
    let enabled = BOOST | OE | SPV | CKV | LE;
    board.gpio_output_at(t,&[],enabled,pins);
}
fn replay(diy:bool, fast:bool, mask:usize) {
    let mut board=crate::board::make_board(if diy {"paperdiy"} else {"papers3"}).unwrap();
    if diy {
        let (_,_,mut i2c)=board.i2c_devices().into_iter().find(|(_,addr,_)|*addr==0x6e).unwrap();
        for (reg,byte) in [(0x10,4),(0x11,4),(0x13,0x1b)] {
            assert!(i2c.start(false));
            assert!(i2c.write(reg));
            assert!(i2c.write(byte));
            i2c.stop();
        }
    }
    let power=BOOST | if diy {0} else {OE};
    let pins=LcdI80Pins {width:8,data:std::array::from_fn(|i|DATA.get(i).map_or(0,|&pin|1<<pin)),
        write:1<<16,select:if fast {0} else {1<<13},dc:if fast {1<<13} else {1<<46}};
    let mut t=0;
    drive(&mut board,t,power|SPV|CKV);
    let seq = if fast {
        vec![(SPV|CKV,7),(CKV,10),(0,0),(CKV,8),(SPV|CKV,10),(SPV,0),
            (SPV|CKV,18),(SPV,0),(SPV|CKV,18),(SPV,0)]
    } else {
        vec![(CKV,1),(0,3),(CKV,1),(SPV|CKV,3),(SPV,3),
            (SPV|CKV,3),(SPV,3),(SPV|CKV,3),(SPV,3)]
    };
    for (j,(levels,nominal)) in seq.into_iter().enumerate() {
        drive(&mut board,t,power|levels);
        t+=1+(nominal + if mask & (1<<j)!=0 { 31 + (j as u64)*13 } else {0})*US;
    }
    let length=if fast {256} else {248};
    for row in 0..540 {
        drive(&mut board,t,power|SPV|CKV);
        let mut line=vec![0;length];
        if row==539 {line[..240].fill(0x55);}
        // Poison padding confirms it cannot contribute visible pixels.
        line[240..].fill(0xaa);
        board.lcd_i80_data(pins,&line);
        t+=if fast {7*US} else {16*US};
        if row!=539 {
            drive(&mut board,t,power|SPV);
            drive(&mut board,t+1,power|SPV|LE);
            t+=2;
        }
    }
    assert_eq!(board.next_deadline().is_some(),fast,"diy={diy} fast={fast} mask={mask}");
    t+=30_000*US;
    board.advance_to(t);
    assert_eq!(board.display_version(),0);
    if fast {
        board.advance_to(t + 100_000 * US);
        let (_, _, frame, version) = board.display().unwrap();
        assert_eq!((version, frame[0], frame[1]), (1, 0xad55, 0xffff));
    }
    // Real M5GFX completes the final LE even when the callback is delayed.
    if !fast {
        drive(&mut board,t,power|SPV|LE);
        drive(&mut board,t+1,0);
        assert_eq!(board.display_version(),1);
        let (_,_,frame,_)=board.display().unwrap();
        assert_eq!((frame[0],frame[1]),(0,0xffff));
    }
}
#[test]
fn jittered_preambles_with_pinned_dma_widths() {
    for mask in 0..512 {replay(false,false,mask);replay(true,false,mask);}
    for mask in 0..1024 {replay(false,true,mask);}
    println!("PASS 512 M5GFX PaperS3 + 512 M5GFX PaperDIY + 1024 FastEPD PaperS3");
}
