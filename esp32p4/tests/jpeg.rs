//! Exercise the P4 JPEG and DMA2D MMIO path without any host-supplied decoded pixels.
use emu_core::Bus;
use esp32p4::{bus::SocBus, periph::src};

const JPEG: u32 = 0x5008_6000;
const TX: u32 = 0x5008_8200;
const RX: u32 = 0x5008_8500;
const TX_DESC: u32 = 0x4ff0_1000;
const RX_DESC: u32 = 0x4ff0_1080;
const INPUT: u32 = 0x4ff0_2000;
const OUTPUT: u32 = 0x4ff0_3000;
const DONE: u32 = 1;
const TX_EOF: u32 = 1 << 9;
const OUT_DSCR_ERR: u32 = 1 << 2;
const UNSUPPORTED: u32 = 1 << 15;
const MISSING_EOI: u32 = 1 << 19;
const BAD_COMPONENT: u32 = (1 << 21) | (1 << 2);
const IN_SUC_EOF: u32 = 1 << 1;
const IN_ERR_EOF: u32 = 1 << 2;
const IN_DSCR_ERR: u32 = 1 << 3;

fn write(bus: &mut SocBus, base: u32, regs: &[(u32, u32)]) {
    for &(offset, word) in regs { bus.write32(base + offset, word).unwrap(); }
}
fn words(bus: &mut SocBus, addr: u32, values: &[u32]) {
    for (i, &value) in values.iter().enumerate() { bus.write32(addr + 4 * i as u32, value).unwrap(); }
}

fn new_bus() -> SocBus { SocBus::new(0x1000, [0; 6], (1, 0)) }

fn config(bus: &mut SocBus, width: u32, height: u32, x: u32, y: u32, count: u32, restart: u32) {
    write(bus, JPEG, &[
        (0x00, 0x8040_8958), (0x08, width << 16 | height),
        (0x20, 0x5f00_0000 | count << 16 | restart),
        (0x24, 1 << 16 | x << 12 | y << 8),
        (0x28, 0x2_1100), (0x2c, 0x3_1100),
        (0x3c, 0x01ff_ffff),
    ]);
    for i in 0..64 { bus.write32(JPEG + 0x10, if i == 1 { 32 } else { 8 }).unwrap(); }
    // DC: 0 -> category 5, 10 -> category 6, 110 -> 0. AC: 0 -> EOB, 10 -> (0,1).
    for i in 0..16 {
        write(bus, JPEG, &[
            (0x58, (i + 1).min(3)),
            (0x78, [0, 0x8000, 0xc000].get(i as usize).copied().unwrap_or(0xffff)),
            (0x60, (i + 1).min(2)),
            (0x7c, [0, 0x8000].get(i as usize).copied().unwrap_or(0xffff)),
        ]);
    }
    for word in [5, 6, 0] { bus.write32(JPEG + 0x5c, word).unwrap(); }
    for word in [0, 1] { bus.write32(JPEG + 0x64, word).unwrap(); }
}

fn scan(component_ids: &[u8], entropy: &[u8]) -> Vec<u8> {
    let mut bytes = vec![0xff, 0xda, 0, (6 + 2 * component_ids.len()) as u8, component_ids.len() as u8];
    for &id in component_ids { bytes.extend_from_slice(&[id, 0]); }
    bytes.extend_from_slice(&[0, 63, 0]);
    bytes.extend_from_slice(entropy);
    bytes
}

fn links(bus: &mut SocBus, scan: &[u8], size: (u32, u32), mcu: (u32, u32), pbyte: u32) {
    for (i, &byte) in scan.iter().enumerate() { bus.write8(INPUT + i as u32, byte).unwrap(); }
    // Start the second TX descriptor inside the SOS header, exercising linked feed ordering.
    let split = 6;
    let tail = scan.len() as u32 - split;
    words(bus, TX_DESC, &[1 << 31 | split << 14 | split, 0, 0, INPUT, TX_DESC + 24]);
    words(bus, TX_DESC + 24, &[1 << 31 | tail << 14 | tail, 0, 0, INPUT + split, 0]);
    words(bus, RX_DESC, &[
        0xa000_0000 | mcu.0 << 14 | mcu.1,
        pbyte << 28 | size.0 << 14 | size.1,
        1 << 28, OUTPUT, 0,
    ]);
    write(bus, TX, &[(0x00, 0x11), (0x38, 0), (0x20, TX_DESC), (0x1c, 1 << 21)]);
    write(bus, RX, &[(0x00, 0x10), (0x08, 2), (0x3c, 0), (0x20, RX_DESC)]);
}
fn start(bus: &mut SocBus) { bus.write32(JPEG, 0x8040_895a).unwrap(); }
fn start_rx(bus: &mut SocBus) { bus.write32(RX + 0x1c, 1 << 22).unwrap(); }
fn source(bus: &SocBus, src: usize) -> bool { bus.periph.source_status()[src / 32] & (1 << (src % 32)) != 0 }

fn bt601(bus: &mut SocBus, input_sel: u32, output_sel: u32, post_scramble: u32) {
    write(bus, RX, &[(0x4c, input_sel << 3 | 4 | output_sel), (0x50, post_scramble << 3)]);
    for (i, [a, b, c, d]) in [
        [298i32, 0, 409, -56906], [298, -100, -208, 34707], [298, 516, 0, -70836],
    ].into_iter().enumerate() {
        let off = 0x54 + i as u32 * 8;
        write(bus, RX, &[(off, (a as u32 & 1023) | ((b as u32 & 2047) << 10)),
            (off + 4, (c as u32 & 1023) | ((d as u32 & 0x3ffff) << 10))]);
    }
}

#[test]
fn jpeg_register_masks_and_reset() {
    let mut bus = new_bus();
    for (offset, expected) in [
        (0, 0x0040_8958), (4, 0x0302_0100), (8, 640 << 16 | 480), (0x20, 0x5f03_0000),
        (0x24, 0x1100), (0x34, 0x1010), (0x38, 0), (0x3c, 0), (0x40, 0),
        (0x88, 0), (0xa8, u32::MAX), (0xfc, 34673040),
    ] { assert_eq!(bus.read32(JPEG + offset).unwrap(), expected, "{offset:#x}"); }
    write(&mut bus, JPEG, &[(0x08, 8 << 16 | 8), (0x3c, u32::MAX), (0x00, 0x8040_895a)]);
    assert_eq!(bus.read32(JPEG).unwrap(), 0x8040_8958);
    assert!(bus.periph.jpeg.pending());
    assert_eq!(bus.read32(JPEG + 0x3c).unwrap(), 0x01ff_ffff);
    bus.write32(JPEG, 0x8140_8958).unwrap();
    assert!(!bus.periph.jpeg.pending());
    assert_eq!(bus.read32(JPEG + 8).unwrap(), 8 << 16 | 8);
    bus.write32(0x500e_60c0, 1 << 30).unwrap();
    bus.write32(JPEG + 8, 0).unwrap();
    assert_eq!(bus.read32(JPEG + 8).unwrap(), 640 << 16 | 480);
    assert_eq!(bus.read32(JPEG + 0x3c).unwrap(), 0);
    bus.write32(0x500e_60c0, 0).unwrap();
    bus.write32(JPEG + 8, 0).unwrap();
    assert_eq!(bus.read32(JPEG + 8).unwrap(), 0);
}

#[test]
fn jpeg_gray_decodes_ac_and_routes_completion_after_dma_writeback() {
    let mut bus = new_bus();
    config(&mut bus, 8, 8, 1, 1, 1, 0);
    // Independently encoded DC +16 and horizontal AC +1. IDCT: 144 ± 5.55.
    let stream = scan(&[1], &[0x42, 0xbf, 0xff, 0xd9]);
    links(&mut bus, &stream, (8, 8), (8, 8), 1);
    bus.write32(0x500d_6000 + 4 * src::JPEG as u32, 25).unwrap();
    start(&mut bus);
    assert_eq!(bus.read32(JPEG + 0x38).unwrap(), 0);
    assert_eq!(bus.read32(OUTPUT).unwrap(), 0);
    start_rx(&mut bus);
    for row in 0..8 {
        let values: Vec<_> = (0..8).map(|x| bus.read8(OUTPUT + 8 * row + x).unwrap()).collect();
        assert_eq!(values, [150, 149, 147, 145, 143, 141, 139, 138]);
    }
    assert_eq!(bus.read32(TX_DESC).unwrap() >> 31, 0);
    assert_eq!(bus.read32(TX_DESC + 24).unwrap() >> 31, 0);
    assert_eq!(bus.read32(TX + 0x04).unwrap(), 1, "unmarked TX has OUT_DONE only");
    assert_eq!(bus.read32(TX + 0x28).unwrap(), 0);
    assert_eq!(bus.read32(RX_DESC).unwrap() >> 30, 1);
    assert_eq!(bus.read32(RX + 0x28).unwrap(), RX_DESC);
    assert_eq!(bus.read32(JPEG + 0x88).unwrap(), 3 << 30 | stream.len() as u32);
    assert_eq!(bus.read32(JPEG + 0x40).unwrap(), DONE);
    assert_eq!(bus.read32(RX + 0x0c).unwrap(), 2);
    assert_eq!(bus.periph.sources_of(0, 25), [src::JPEG]);
    assert!(source(&bus, src::DMA2D_IN_CH0));
    bus.write32(JPEG + 0x3c, 0).unwrap();
    assert!(!source(&bus, src::JPEG));
    assert_eq!(bus.read32(JPEG + 0x38).unwrap(), DONE);
    bus.write32(JPEG + 0x3c, DONE).unwrap();
    assert!(source(&bus, src::JPEG));
    bus.write32(JPEG + 0x44, DONE).unwrap();
    assert!(!source(&bus, src::JPEG));
    assert_eq!(bus.read32(JPEG + 0x38).unwrap(), 0);
}

#[test]
fn jpeg_ycbcr_sampling_and_rgb565_matrix() {
    let cases: &[(u32, u32, u32, &[u8])] = &[
        (1, 1, 2, &[0x8f, 0x4f, 0xa8, 0x1f]),
        (2, 1, 0, &[0x8f, 0x64, 0xfa, 0x81]),
        (2, 2, 0, &[0x8f, 0x66, 0x64, 0xfa, 0x81]),
    ];
    for &(x, y, src_sel, entropy) in cases {
        let mut bus = new_bus();
        config(&mut bus, 8 * x, 8 * y, x, y, 3, 0);
        let mut stream = scan(&[1, 2, 3], entropy);
        stream.extend_from_slice(&[0xff, 0xd9]);
        links(&mut bus, &stream, (8 * x, 8 * y), (8 * x, 8 * y), 3);
        // IDF BT.601 coefficients. Source Y=80, Cb=96, Cr=160 gives R=126, G=61, B=9.
        bt601(&mut bus, src_sel, 0, 0);
        start_rx(&mut bus);
        start(&mut bus);
        assert_eq!(bus.read32(JPEG + 0x40).unwrap(), DONE, "{x}:{y}");
        for i in 0..64 * x * y { assert_eq!(bus.read16(OUTPUT + i * 2).unwrap(), 0x79e1); }
    }
}

#[test]
fn jpeg_yuv444_to_rgb888_driver_and_trm_selectors() {
    for src_sel in [0, 2] {
        let mut bus = new_bus();
        config(&mut bus, 8, 8, 1, 1, 3, 0);
        let stream = scan(&[1, 2, 3], &[0x8f, 0x4f, 0xa8, 0x1f, 0xff, 0xd9]);
        // v5.5.4 jpeg_decode.c uses one unmarked TX descriptor, and jpeg_param.c sets hb=40.
        links(&mut bus, &stream, (8, 8), (40, 8), 4);
        let len = stream.len() as u32;
        words(&mut bus, TX_DESC, &[1 << 31 | len << 14 | len, 1 << 28, 0, INPUT, 0]);
        bus.write32(OUTPUT, 0x1234_5678).unwrap();
        // Driver RGB888 (RGB order) selects 0. TRM table 33.7-6 selects 2 for YUV444.
        bt601(&mut bus, src_sel, 1, 5);
        start_rx(&mut bus);
        start(&mut bus);
        assert_eq!(bus.read32(TX + 0x04).unwrap(), 1);
        assert_eq!(bus.read32(RX + 0x1c).unwrap() >> 24 & 1, 1);
        if src_sel == 0 {
            assert_eq!(bus.read32(JPEG + 0x38).unwrap(), UNSUPPORTED);
            assert_eq!(bus.read32(RX + 0x04).unwrap(), 0);
            assert_eq!(bus.read32(RX_DESC).unwrap() >> 31, 1);
            assert_eq!(bus.read32(OUTPUT).unwrap(), 0x1234_5678);
        } else {
            assert_eq!(bus.read32(JPEG + 0x38).unwrap(), DONE);
            assert_eq!(bus.read32(RX + 0x04).unwrap(), 1 | IN_SUC_EOF);
            assert_eq!(bus.read32(RX_DESC).unwrap() >> 30, 1);
            for i in 0..192u32 {
                assert_eq!(bus.read8(OUTPUT + i).unwrap(), [126, 61, 9][i as usize % 3]);
            }
        }
    }
}

#[test]
fn jpeg_marked_tx_continues_and_reports_eof_for_the_last_descriptor() {
    let mut bus = new_bus();
    config(&mut bus, 8, 8, 1, 1, 1, 0);
    links(&mut bus, &scan(&[1], &[0x41, 0xff, 0xd9]), (8, 8), (8, 8), 1);
    let head = bus.read32(TX_DESC).unwrap();
    bus.write32(TX_DESC, head | 1 << 30).unwrap();
    let tail = bus.read32(TX_DESC + 24).unwrap();
    bus.write32(TX_DESC + 24, tail | 1 << 30).unwrap();
    start_rx(&mut bus);
    start(&mut bus);
    assert_eq!(bus.read32(TX + 0x04).unwrap(), 0xb);
    assert_eq!(bus.read32(TX + 0x28).unwrap(), TX_DESC + 24);
    assert_eq!(bus.read32(JPEG + 0x38).unwrap(), DONE | TX_EOF);
    assert_eq!(bus.read32(RX + 0x04).unwrap(), 1 | IN_SUC_EOF);
}

#[test]
fn jpeg_zero_tx_size_parks_without_completion() {
    let mut bus = new_bus();
    config(&mut bus, 8, 8, 1, 1, 1, 0);
    links(&mut bus, &scan(&[1], &[0x41, 0xff, 0xd9]), (8, 8), (8, 8), 1);
    // Clear the low SIZE bits in DW0. The high bits in DW1 are already zero.
    let tx_w0 = bus.read32(TX_DESC).unwrap() & !0x3fff;
    let rx_w0 = bus.read32(RX_DESC).unwrap();
    bus.write32(TX_DESC, tx_w0).unwrap();
    bus.write32(TX + 0x08, OUT_DSCR_ERR).unwrap();
    bus.write32(OUTPUT, 0x1234_5678).unwrap();
    start_rx(&mut bus);
    start(&mut bus);
    assert_eq!(bus.read32(TX + 0x04).unwrap(), OUT_DSCR_ERR);
    assert_ne!(bus.read32(TX + 0x1c).unwrap() & (1 << 23), 0);
    assert!(source(&bus, src::DMA2D_OUT_CH0 + 2));
    assert_eq!(bus.read32(RX + 0x04).unwrap(), 0);
    assert_eq!(bus.read32(JPEG + 0x38).unwrap(), 0);
    assert_eq!(bus.read32(TX_DESC).unwrap(), tx_w0);
    assert_eq!(bus.read32(RX_DESC).unwrap(), rx_w0);
    assert_eq!(bus.read32(OUTPUT).unwrap(), 0x1234_5678);
}

#[test]
fn jpeg_restart_resets_predictor() {
    let mut bus = new_bus();
    config(&mut bus, 16, 8, 1, 1, 1, 1);
    let stream = scan(&[1], &[0x41, 0xff, 0xd0, 0x41, 0xff, 0xd9]);
    links(&mut bus, &stream, (16, 8), (8, 8), 1);
    start_rx(&mut bus);
    start(&mut bus);
    assert_eq!(bus.read32(JPEG + 0x40).unwrap(), DONE);
    assert_eq!(bus.read32(OUTPUT).unwrap(), 0x9090_9090);
    assert_eq!(bus.read32(OUTPUT + 8).unwrap(), 0x9090_9090);
}

#[test]
fn jpeg_bad_scan_writes_back_error_eof() {
    for (id, entropy, flag) in [(2, &[0x41, 0xff, 0xd9][..], BAD_COMPONENT),
                                (1, &[0x41][..], MISSING_EOI)] {
        let mut bus = new_bus();
        config(&mut bus, 8, 8, 1, 1, 1, 0);
        links(&mut bus, &scan(&[id], entropy), (8, 8), (8, 8), 1);
        bus.write32(OUTPUT, 0x1234_5678).unwrap();
        start_rx(&mut bus);
        start(&mut bus);
        assert_eq!(bus.read32(JPEG + 0x40).unwrap(), flag);
        assert_eq!(bus.read32(RX + 0x04).unwrap(), IN_ERR_EOF);
        assert_eq!(bus.read32(RX + 0x28).unwrap(), 0);
        assert_eq!(bus.read32(RX + 0x2c).unwrap(), RX_DESC);
        assert_eq!(bus.read32(RX + 0x1c).unwrap() >> 24 & 1, 1);
        assert_eq!(bus.read32(RX_DESC).unwrap(), 0x3000_0000 | 8 << 14 | 8);
        assert_eq!(bus.read32(OUTPUT).unwrap(), 0x1234_5678);
        assert!(!source(&bus, src::DMA2D_IN_CH0));
        bus.write32(RX + 0x08, IN_ERR_EOF).unwrap();
        assert!(source(&bus, src::DMA2D_IN_CH0));
        bus.write32(RX + 0x10, IN_ERR_EOF).unwrap();
        assert!(!source(&bus, src::DMA2D_IN_CH0));
        assert_eq!(bus.read32(RX + 0x04).unwrap(), 0);
    }
}

#[test]
fn jpeg_invalid_rx_geometry_parks_channel_without_writeback() {
    for (mcu, pbyte) in [((0, 0), 1), ((8, 0), 1), ((0, 8), 1), ((8, 8), 3)] {
        let mut bus = new_bus();
        config(&mut bus, 8, 8, 1, 1, 1, 0);
        links(&mut bus, &scan(&[1], &[0x41, 0xff, 0xd9]), (8, 8), mcu, pbyte);
        let w0 = bus.read32(RX_DESC).unwrap();
        bus.write32(OUTPUT, 0x1234_5678).unwrap();
        bus.write32(RX + 0x08, IN_DSCR_ERR | IN_SUC_EOF | IN_ERR_EOF).unwrap();
        start_rx(&mut bus);
        assert_eq!(bus.read32(RX + 0x1c).unwrap() >> 24 & 1, 0);
        start(&mut bus);
        assert_eq!(bus.read32(JPEG + 0x38).unwrap(), 0);
        assert_eq!(bus.read32(RX + 0x04).unwrap(), IN_DSCR_ERR);
        assert_eq!(bus.read32(RX + 0x1c).unwrap() >> 24 & 1, 1);
        assert!(source(&bus, src::DMA2D_IN_CH0));
        assert_eq!(bus.read32(RX + 0x28).unwrap(), 0);
        assert_eq!(bus.read32(RX + 0x2c).unwrap(), 0);
        assert_eq!(bus.read32(RX_DESC).unwrap(), w0);
        assert_eq!(bus.read32(OUTPUT).unwrap(), 0x1234_5678);
    }
}
