//! ESP32-P4 PIE tests. The encodings were assembled with Espressif's esp-14.2.0_20260121
//! binutils for legacy Xesppie and for Xespv2p2 on rev >= 3.
use riscv_rv32::state::{csr, exc, ext_ill, mstatus};
use riscv_rv32::decode::{ISA_PIE, ISA_XESPPIE};
use riscv_rv32::{decode_for, disasm, step, Cpu, FlatRam, Trap};

const BASE: u32 = 0x4000_0000;
const OVERPASS_BROADCAST: u32 = 0x0e02_a03b;
const OVERPASS_STORE: u32 = 0x8201_223b;

fn machine_for(mut cpu: Cpu, words: &[u32]) -> (Cpu, FlatRam) {
    cpu.pc = BASE;
    let mut ram = FlatRam::new(BASE, 0x300);
    for (chunk, word) in ram.mem.as_chunks_mut::<4>().0.iter_mut().zip(words) {
        chunk.copy_from_slice(&word.to_le_bytes());
    }
    (cpu, ram)
}

fn machine(words: &[u32]) -> (Cpu, FlatRam) { machine_for(Cpu::new_esp32p4(), words) }

fn lanes(values: [i32; 4]) -> u128 {
    values.into_iter().enumerate().fold(0, |packed, (k, word)| packed | ((word as u32 as u128) << (32 * k)))
}

#[test]
fn legacy_encodings_are_revision_specific() {
    let p4 = Cpu::new_esp32p4();
    let cases = [
        (OVERPASS_BROADCAST, "esp.vldbc.32.ip\tq0,a3,0"),
        (OVERPASS_STORE, "esp.vst.128.ip\tq0,a0,16"),
        (0x8e07_bc3b, "esp.vldbc.32.ip\tq7,t6,-512"),
        (0xb6f0_323b, "esp.vldbc.16.ip\tq4,s0,254"),
        (0xc207_ac3b, "esp.vst.128.ip\tq3,t6,-2048"),
        (0x0801_a63b, "esp.ld.128.usar.ip\tq1,a1,16"),
        (0x2001_c5bb, "esp.st.u.xacc.ip\ta1,8"),
    ];
    for (word, text) in cases {
        let bytes = word.to_le_bytes();
        assert_eq!(disasm::format(&decode_for(p4.isa(), BASE, bytes)), text);
        for cpu in [Cpu::new(), Cpu::new_esp32p4_rev3(), Cpu::new_esp32s31()] {
            assert!(decode_for(cpu.isa(), BASE, bytes).is_illegal());
        }
    }
    for word in [0x0311_809f_u32, 0x0e02_a0bb, 0x0000_003b] {
        assert!(decode_for(p4.isa(), BASE, word.to_le_bytes()).is_illegal());
    }
}

#[test]
fn p4_revisions_select_their_pie_words() {
    let rev1 = Cpu::new_esp32p4();
    let rev3 = Cpu::new_esp32p4_rev3();
    let extensions = ISA_PIE | ISA_XESPPIE;
    assert_eq!(rev1.isa() & extensions, ISA_XESPPIE);
    assert_eq!(rev3.isa() & extensions, ISA_PIE);
    let cases = [
        (0x0401_b55f_u32, 0x0741_811f_u32, "esp.vcmp.eq.s16\tq2,q0,q1"),
        (0x4006_22df, 0x4184_029f, "esp.notq\tq5,q2"),
        (0x0202_a43b, 0x0312_841f, "esp.vld.128.ip\tq1,a3,0"),
        (0xe280_005f, 0xe280_201b, "esp.vzip.8\tq7,q0"),
    ];
    for (legacy, modern, text) in cases {
        for (cpu, word, other) in [(&rev1, legacy, modern), (&rev3, modern, legacy)] {
            assert_eq!(disasm::format(&decode_for(cpu.isa(), BASE, word.to_le_bytes())), text);
            assert!(decode_for(cpu.isa(), BASE, other.to_le_bytes()).is_illegal());
        }
    }
    // esp.vsl.u32 and esp.vsub.s16 are Xespv2p2-only: legacy rev 0/1 traps on them.
    for word in [0x9104_301b_u32, 0x06a7_271b] {
        assert!(!decode_for(rev3.isa(), BASE, word.to_le_bytes()).is_illegal(), "{word:08x}");
        assert!(decode_for(rev1.isa(), BASE, word.to_le_bytes()).is_illegal(), "{word:08x}");
    }
}

#[test]
fn compare_and_not_use_lazy_pie_state_and_write_only_the_destination() {
    for (cpu, compare, not) in [
        (Cpu::new_esp32p4(), 0x0401_b55f, 0x4006_22df),
        (Cpu::new_esp32p4_rev3(), 0x0741_811f, 0x4184_029f),
    ] {
        let (mut cpu, mut ram) = machine_for(cpu, &[
            compare,
            0x7f20_d073, // csrwi mext_pie_status,1
            compare,
            not,
            0x7f21_5073, // csrwi mext_pie_status,2
        ]);
        let initial = [
            0x8000_8000_1234_0000_ffff_7fff_0000_0123,
            0x8000_0000_1234_0001_ffff_ffff_0000_0456,
            1, 2, 3, 4, 5, 6,
        ];
        cpu.q = initial;
        assert_eq!(step(&mut cpu, &mut ram), Err(Trap::Exception(exc::ILLEGAL_INSN)));
        assert_eq!((cpu.mepc, cpu.mtval, cpu.ext_ill & ext_ill::PIE), (BASE, compare, ext_ill::PIE));
        assert_eq!(cpu.q, initial);
        assert_eq!(cpu.read_csr(csr::MEXT_PIE_STATUS), 0);
        cpu.pc = BASE + 4;
        let status = |cpu: &mut Cpu| cpu.read_csr(csr::MSTATUS) & (mstatus::XS | mstatus::SD);
        step(&mut cpu, &mut ram).unwrap();
        assert_eq!((cpu.read_csr(csr::MEXT_PIE_STATUS), status(&mut cpu)), (1, 1 << 15));
        let mstatus = cpu.read_csr(csr::MSTATUS);
        cpu.write_csr(csr::MSTATUS, mstatus & !mstatus::XS);
        assert_eq!(status(&mut cpu), 1 << 15);
        step(&mut cpu, &mut ram).unwrap();
        let mut expected = initial;
        expected[2] = 0xffff_0000_ffff_0000_ffff_0000_ffff_0000;
        assert_eq!(cpu.q, expected);
        assert_eq!((cpu.read_csr(csr::MEXT_PIE_STATUS), status(&mut cpu)), (3, mstatus::XS | mstatus::SD));
        step(&mut cpu, &mut ram).unwrap();
        expected[5] = !expected[2];
        assert_eq!(cpu.q, expected);
        step(&mut cpu, &mut ram).unwrap();
        assert_eq!((cpu.read_csr(csr::MEXT_PIE_STATUS), status(&mut cpu)), (2, 2 << 15));
    }
}

#[test]
fn overpass_broadcast_and_store_use_lazy_state_and_the_bus() {
    let (mut cpu, mut ram) = machine(&[OVERPASS_BROADCAST, OVERPASS_STORE]);
    cpu.x[13] = BASE + 0x83;
    cpu.x[10] = BASE + 0xb3;
    cpu.q[0] = 1;
    let value = 0xad2b_0393_u32;
    ram.mem[0x80..0x84].copy_from_slice(&value.to_le_bytes());
    ram.mem[0xa0..0xd0].fill(0x55);
    assert_eq!(step(&mut cpu, &mut ram), Err(Trap::Exception(exc::ILLEGAL_INSN)));
    assert_eq!((cpu.mepc, cpu.mtval, cpu.read_csr(csr::EXT_ILL)), (BASE, OVERPASS_BROADCAST, ext_ill::PIE));
    assert_eq!(cpu.q[0], 1);
    cpu.write_csr(csr::MEXT_PIE_STATUS, 1);
    cpu.pc = cpu.mepc;
    step(&mut cpu, &mut ram).unwrap();
    step(&mut cpu, &mut ram).unwrap();
    assert_eq!(cpu.q[0], lanes([value as i32; 4]));
    assert_eq!((cpu.x[13], cpu.x[10]), (BASE + 0x83, BASE + 0xc3));
    assert_eq!(ram.mem[0xb0..0xc0], value.to_le_bytes().repeat(4));
    assert_eq!(ram.mem[0xa0..0xb0], [0x55; 16]);
    assert_eq!(ram.mem[0xc0..0xd0], [0x55; 16]);
    assert_eq!(cpu.read_csr(csr::MEXT_PIE_STATUS), 3);
    assert_eq!(cpu.read_csr(csr::MSTATUS) & (mstatus::XS | mstatus::SD), mstatus::XS | mstatus::SD);
}

#[test]
fn unaligned_load_splices_neighboring_aligned_blocks() {
    let (mut cpu, mut ram) = machine(&[0x0801_a63b, 0x0201_a83b, 0x8924_01db, 0x0040_01db]);
    cpu.set_pie_state(1);
    cpu.x[11] = BASE + 0x85;
    for (k, value) in ram.mem[0x80..0xa0].iter_mut().enumerate() { *value = k as u8; }
    for _ in 0..3 { step(&mut cpu, &mut ram).unwrap(); }
    assert_eq!(cpu.pie_sar_byte, 5);
    assert_eq!(cpu.x[11], BASE + 0x95);
    assert_eq!(cpu.q[3].to_le_bytes(), std::array::from_fn(|k| (5 + k) as u8));
    step(&mut cpu, &mut ram).unwrap();
    assert_eq!(cpu.q[3], 0);
}

#[test]
fn arithmetic_saturates_and_sar_shifts_signed_lanes() {
    let (mut cpu, mut ram) = machine(&[
        0x2ab4_055f, 0x2ac4_05df, 0x90b3_005f, 0x9004_175b, 0x2804_235f, 0x2800_23df,
    ]);
    cpu.set_pie_state(1);
    cpu.q[1] = lanes([i32::MAX, i32::MIN, 4, -5]);
    cpu.q[2] = lanes([7, -1, 7, -10]);
    cpu.x[14] = 0x22;
    for _ in 0..6 { step(&mut cpu, &mut ram).unwrap(); }
    assert_eq!(cpu.q[3], lanes([i32::MAX, i32::MIN, 11, -15]));
    assert_eq!(cpu.q[4], lanes([i32::MAX - 7, i32::MIN + 1, -3, 5]));
    assert_eq!(cpu.q[5], lanes([(i32::MAX - 7) >> 2, (i32::MIN + 1) >> 2, -1, 1]));
    assert_eq!(cpu.q[6], cpu.q[1] & cpu.q[2]);
    assert_eq!(cpu.q[7], cpu.q[1] | cpu.q[2]);
}

#[test]
fn idf_context_registers_round_trip_through_ram() {
    let (mut cpu, mut ram) = machine(&[
        0x2001_423b, 0x0001_423b, 0x6001_423b, 0x4001_423b, 0x2001_453b, 0x2001_473b,
        0xa001_c23b, 0x8001_c23b, 0xe001_c23b, 0xc001_c23b, 0xa001_c53b, 0x2001_c5bb,
        0x90b3_005f, 0x98b3_005f, 0x94d3_805f, 0x80b0_00df, 0x88b0_065f, 0x84d0_06df,
    ]);
    cpu.set_pie_state(1);
    cpu.x[10] = BASE + 0x100;
    cpu.x[11] = BASE + 0x200;
    cpu.x[14] = 0x75;
    cpu.x[15] = 0x9b;
    let data: Vec<u8> = (0..88).map(|x| 0x80 + x).collect();
    ram.mem[0x100..0x158].copy_from_slice(&data);
    for _ in 0..18 { step(&mut cpu, &mut ram).unwrap(); }
    for (slice, value) in data[..64].as_chunks::<16>().0.iter().zip(cpu.pie_qacc) {
        assert_eq!(value.to_le_bytes(), *slice);
    }
    assert_eq!(cpu.pie_ua.to_le_bytes(), data[64..80]);
    assert_eq!(ram.mem[0x200..0x255], data[..85]);
    assert_eq!(ram.mem[0x255..0x258], [0; 3]);
    assert_eq!((cpu.x[10], cpu.x[11]), (BASE + 0x158, BASE + 0x258));
    assert_eq!((cpu.x[9], cpu.x[28], cpu.x[29]), (0x35, 5, 11));
}

#[test]
fn failed_broadcast_does_not_write_back_registers() {
    let (mut cpu, mut ram) = machine(&[0x8e07_bc3b]);
    cpu.set_pie_state(1);
    cpu.x[31] = BASE + 0x303;
    cpu.q[7] = 7;
    assert_eq!(step(&mut cpu, &mut ram), Err(Trap::Exception(exc::LOAD_ACCESS_FAULT)));
    assert_eq!((cpu.mtval, cpu.x[31], cpu.q[7]), (BASE + 0x300, BASE + 0x303, 7));
    assert_eq!(cpu.pie_state, 1);
}

#[test]
fn signed_multiply_snapshots_inputs_before_writing_both_halves() {
    let (mut cpu, mut ram) = machine(&[0x2aa7_04df]); // q1,q2,q1,q2
    let pack16 = |words: [i16; 8]| {
        words.into_iter().enumerate().fold(0, |v, (k, word)| v | ((word as u16 as u128) << (16 * k)))
    };
    cpu.set_pie_state(1);
    cpu.q[1] = pack16([-3, -8, 12, 4, -32768, 32767, -7, 8]);
    cpu.q[2] = pack16([5, -7, -1, 12, -32768, 2, 10, 9]);
    cpu.pie_sar = 1;
    step(&mut cpu, &mut ram).unwrap();
    assert_eq!(cpu.q[1], lanes([-8, 28, -6, 24]));
    assert_eq!(cpu.q[2], lanes([536870912, 32767, -35, 36]));
}

#[test]
fn zip_interleaves_lanes_and_unzip_separates_them() {
    let x: [u8; 16] = std::array::from_fn(|i| i as u8);
    let y: [u8; 16] = std::array::from_fn(|i| (i + 0x80) as u8);
    for (zip, unzip, bytes) in [
        (0x0680_005f, Some(0x0684_005f), 1),
        (0x0682_005f, None, 2),
        (0x0680_805f, Some(0x0684_805f), 4),
    ] {
        let (mut cpu, mut ram) = machine(&[zip, unzip.unwrap_or_default()]);
        cpu.set_pie_state(1);
        cpu.q[0] = u128::from_le_bytes(x);
        cpu.q[1] = u128::from_le_bytes(y);
        step(&mut cpu, &mut ram).unwrap();
        let expected: Vec<u8> = x.chunks_exact(bytes).zip(y.chunks_exact(bytes))
            .flat_map(|(x, y)| x.iter().chain(y)).copied().collect();
        assert_eq!(cpu.q[0].to_le_bytes(), expected[..16]);
        assert_eq!(cpu.q[1].to_le_bytes(), expected[16..]);
        if unzip.is_some() {
            step(&mut cpu, &mut ram).unwrap();
            assert_eq!((cpu.q[0].to_le_bytes(), cpu.q[1].to_le_bytes()), (x, y));
        }
    }
}
