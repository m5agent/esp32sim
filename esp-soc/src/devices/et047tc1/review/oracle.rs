// Review oracle derived from bitbank2/FastEPD 59cd6135 before examining fork tests.
// Normal PaperS3 orientation (no MIRROR_X/Y). W is a multiple of 16.
#[derive(Clone, Copy, Debug)]
enum Mode { Full1(usize), Full2(usize), Diff1, Diff2, Rect1(usize), Rect2(usize),
    Rows1, Rows2, Fast1, Smooth1(bool), Full4(usize) }
const CLEAR: [&[u8];5] = [&[], &[1,2,1,2], &[1,2], &[2], &[1]];
// Indexed as new * 4 + old. bbep2BppPartial, including the assignment
// for 0xe (fine=2 despite the contradictory inline comment).
const COARSE: [u8;16] = [0,1,1,1, 0,0,0,1, 2,0,0,0, 2,2,2,0];
const FINE: [u8;16]   = [0,0,0,0, 2,0,1,2, 1,2,0,1, 0,0,2,0];
const MATRIX: [&[u8;8];16] = [b"11111111",b"22112111",b"22111121",b"22112211",
    b"22221121",b"22111221",b"22112112",b"22212112",b"22222121",b"11111122",
    b"22111122",b"11112122",b"22112122",b"21122122",b"22122122",b"22222222"];
type Trace = Vec<Vec<u8>>;
fn codes(mode: Mode, old: &[u8], new: &[u8], w: usize, h: usize) -> Trace {
    let mut trace = Vec::new();
    let rect = |i: usize| i/w >= 1 && i/w < h-1 && i%w >= 4 && i%w < w-4;
    let rows = |i: usize| i/w >= 1 && i/w < h-1;
    let blank = vec![0; w*h];
    let repeat = |trace: &mut Trace, row: Vec<u8>, n| trace.extend(std::iter::repeat_n(row,n));
    match mode {
        Mode::Full1(c) | Mode::Full2(c) | Mode::Rect1(c) | Mode::Rect2(c) | Mode::Full4(c) => {
            let clipped = matches!(mode,Mode::Rect1(_) | Mode::Rect2(_));
            for &p in CLEAR[c] {
                repeat(&mut trace,(0..new.len()).map(|i| if !clipped || rect(i) {p} else {0}).collect(),8);
            }
            trace.push(blank.clone());
            match mode {
                Mode::Full1(_) | Mode::Rect1(_) => {
                    repeat(&mut trace,new.iter().enumerate().map(|(i,&p)|
                        if clipped && !rect(i) {0} else if p == 0 {1} else if c == 0 {2} else {3}).collect(),5);
                }
                Mode::Full4(_) => {
                    for (pass, _) in MATRIX[0].iter().enumerate() {
                        trace.push(new.iter().map(|&p| MATRIX[p as usize][pass] - b'0').collect());
                    }
                }
                _ => {
                    // 2bpp overwrites the rectangle mask with its LUT and loops over all rows.
                    repeat(&mut trace,new.iter().map(|&p| [1,1,if c==0 {2} else {0},if c==0 {2} else {0}][p as usize]).collect(),5);
                    trace.push(new.iter().map(|&p| [1,2,1,2][p as usize]).collect());
                }
            }
        }
        Mode::Diff1 | Mode::Rows1 => {
            repeat(&mut trace,old.iter().zip(new).enumerate().map(|(i,(&a,&b))|
                if matches!(mode,Mode::Rows1) && !rows(i) {0}
                else if a == b {3} else if b==0 {1} else {2}).collect(),4);
        }
        Mode::Diff2 | Mode::Rows2 => {
            // bbep2BppPartial ignores the row restriction.
            let key = |(&a,&b): (&u8,&u8)| (b*4+a) as usize;
            repeat(&mut trace,old.iter().zip(new).map(|p| COARSE[key(p)]).collect(),5);
            trace.push(old.iter().zip(new).map(|p| FINE[key(p)]).collect());
        }
        Mode::Fast1 => {
            let actual: Vec<_> = new.iter().map(|&p| if p==0 {1} else {2}).collect();
            repeat(&mut trace,actual.iter().map(|&p|p^3).collect(),5);
            repeat(&mut trace,actual,5);
        }
        Mode::Smooth1(white) => {
            repeat(&mut trace,vec![if white {2} else {1};new.len()],5);
            repeat(&mut trace,new.iter().map(|&p| match (white,p) {
                (true,0)=>1,(true,_)=>3,(false,0)=>0,(false,_)=>2
            }).collect(),5);
        }
    }
    trace.push(blank);
    trace
}
