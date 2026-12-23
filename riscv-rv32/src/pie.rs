//! PIE subsets for ESP32-P4 rev 0/1 (legacy Xesppie) and ESP32-S31 (Xespv2p2).
//! Instruction semantics are from the ESP32-P4 TRM v1.0, chapter 4. Rev 1.3 TRM §1.7.2
//! describes the shared lazy state and exception behavior.
//!
//! Q registers are `u128`, lane 0 in the low bits, loaded little-endian. Memory accesses are
//! force-aligned (the low bits of the address cleared) unless CFG.mis_ld / CFG.mis_st selects the
//! hardware misaligned mode (TRM 4.4.3).

use crate::bus::Bus;
use crate::decode::{pie_q, pie_qw, pie_rm, pie_sat, Insn, Op};
use crate::pmp::ProtectedBus;
use crate::state::{exc, ext_ill, Cpu};
use emu_core::Trap;

const CFG_MIS_ST: u32 = 1 << 0;
const CFG_MIS_LD: u32 = 1 << 1;
const CFG_VXSAT: u32 = 1 << 2;
const CFG_RM_EXC: u32 = 1 << 3;
const CFG_VXSAT_EN: u32 = 1 << 8;
/// TRM Table 4.4-3: rm = 7 takes CFG.vxrm; vxrm = 7 too means UNNECESSARY (FLOOR, rm_exc on an
/// inexact shift).
const RM_DYN: u32 = 7;

fn map32(f: impl Fn(usize) -> i32) -> u128 {
    (0..4).fold(0, |v, k| v | ((f(k) as u32 as u128) << (32 * k)))
}

fn lane32(v: u128, k: usize) -> i32 { (v >> (32 * k)) as i32 }

fn lanes16(v: u128) -> [u32; 8] { std::array::from_fn(|k| (v >> (16 * k)) as u32 & 0xffff) }
fn from16(l: [u32; 8]) -> u128 { l.iter().enumerate().fold(0, |v, (k, &x)| v | ((x & 0xffff) as u128) << (16 * k)) }
fn bytes(v: u128) -> [u8; 16] { v.to_le_bytes() }

/// Interleave lanes of two Q registers, or split the concatenated result into even and odd lanes.
fn zip_pair(x: u128, y: u128, lane_bytes: usize, unzip: bool) -> (u128, u128) {
    let mut source = [0u8; 32];
    source[..16].copy_from_slice(&x.to_le_bytes());
    source[16..].copy_from_slice(&y.to_le_bytes());
    let lanes = 16 / lane_bytes;
    let mut output = [0u8; 32];
    for (k, lane) in output.chunks_exact_mut(lane_bytes).enumerate() {
        let j = if unzip { (k % lanes) * 2 + k / lanes } else { k / 2 + (k % 2) * lanes };
        lane.copy_from_slice(&source[j * lane_bytes..(j + 1) * lane_bytes]);
    }
    (u128::from_le_bytes(output[..16].try_into().unwrap()), u128::from_le_bytes(output[16..].try_into().unwrap()))
}

/// `p >> s` rounded per TRM Table 4.4-3 (unsigned, so UP = CEILING and DOWN = FLOOR). Returns the
/// value and whether the shift was inexact.
pub fn round_shr(p: u64, s: u32, rm: u32) -> (u64, bool) {
    if s == 0 { return (p, false); }
    let (p, s) = (p as u128, s.min(127));
    let (q, rem, half) = (p >> s, p & ((1u128 << s) - 1), 1u128 << (s - 1));
    let up = match rm {
        1 | 2 => rem != 0,                                // CEILING, UP (away from zero)
        4 => rem >= half,                                 // HALF_UP (ties away from zero)
        5 => rem > half,                                  // HALF_DOWN (ties toward zero)
        6 => rem > half || (rem == half && q & 1 == 1),   // HALF_EVEN
        _ => false,                                       // FLOOR, DOWN, UNNECESSARY
    };
    ((q + up as u128) as u64, rem != 0)
}

/// Load 16 bytes at `ad`: from `ad & !15` in force-alignment mode, else as the bytes are.
fn load128<B: Bus>(cpu: &Cpu, bus: &mut B, ad: u32) -> Result<u128, u32> {
    let mut bus = ProtectedBus::<_, true>::new(cpu, bus);
    let mut b = [0u8; 16];
    if cpu.pie_cfg & CFG_MIS_LD == 0 {
        let base = ad & !15;
        for k in 0..4u32 { let a = base + 4 * k; b[4 * k as usize..][..4].copy_from_slice(&bus.read32(a).map_err(|_| a)?.to_le_bytes()); }
    } else {
        for (k, x) in b.iter_mut().enumerate() { let a = ad.wrapping_add(k as u32); *x = bus.read8(a).map_err(|_| a)?; }
    }
    Ok(u128::from_le_bytes(b))
}

fn store128<B: Bus>(cpu: &Cpu, bus: &mut B, ad: u32, v: u128) -> Result<(), u32> {
    let mut bus = ProtectedBus::<_, true>::new(cpu, bus);
    let b = v.to_le_bytes();
    if cpu.pie_cfg & CFG_MIS_ST == 0 {
        let base = ad & !15;
        for k in 0..4u32 { let a = base + 4 * k; bus.write32(a, u32::from_le_bytes(b[4 * k as usize..][..4].try_into().unwrap())).map_err(|_| a)?; }
    } else {
        for (k, &x) in b.iter().enumerate() { let a = ad.wrapping_add(k as u32); bus.write8(a, x).map_err(|_| a)?; }
    }
    Ok(())
}

/// Saturate `v` to `max` when `sat`, else keep the low bits (TRM 4.4.4).
/// A clamp sets CFG.vxsat when enabled. It stays set through later in-range shifts until a
/// CFG read, as documented by Espressif's ESP-DL SIMD reference and observed in esp-emu
/// v1.6.0's rev ≥ 3 P4 model.
fn clamp(cpu: &mut Cpu, v: i64, max: i64, sat: bool) -> u32 {
    if !sat { return (v & max) as u32; }
    let c = v.clamp(0, max);
    if c != v && cpu.pie_cfg & CFG_VXSAT_EN != 0 { cpu.pie_cfg |= CFG_VXSAT; }
    c as u32
}

/// Signed 32-bit saturation (TRM 4.4.4): clamp when saturated, else keep the low 32 bits.
fn clamp_s32(cpu: &mut Cpu, v: i64, sat: bool) -> u32 {
    if !sat { return v as u32; }
    let c = v.clamp(i32::MIN as i64, i32::MAX as i64);
    if c != v && cpu.pie_cfg & CFG_VXSAT_EN != 0 { cpu.pie_cfg |= CFG_VXSAT; }
    c as i32 as u32
}

/// Signed 16-bit saturation, or keep the low 16 bits.
fn clamp_s16(cpu: &mut Cpu, v: i64, sat: bool) -> u32 {
    if !sat { return (v & 0xffff) as u32; }
    let c = v.clamp(i16::MIN as i64, i16::MAX as i64);
    if c != v && cpu.pie_cfg & CFG_VXSAT_EN != 0 { cpu.pie_cfg |= CFG_VXSAT; }
    c as i16 as u16 as u32
}

/// esp.vmul.s16/u16 (TRM 4.7.2.147/155): shift each 32-bit lane product right by SAR[5:0],
/// round per TRM Table 4.4-4, then saturate or keep the low 16 bits.
fn vmul16(cpu: &mut Cpu, x: u128, y: u128, signed: bool, sat: bool, rm: u32) -> u128 {
    // TRM Table 4.4-3 defines vxrm 0–7. esp-emu v1.6.0 aliases 8–15 to 0–7.
    let rm = if rm == RM_DYN { (cpu.pie_cfg >> 4) & 7 } else { rm };
    let (a, b, s) = (lanes16(x), lanes16(y), cpu.pie_sar & 0x3f);
    let mut out = [0u32; 8];
    for k in 0..8 {
        let p = if signed { a[k] as i16 as i64 * b[k] as i16 as i64 } else { a[k] as i64 * b[k] as i64 };
        // Round the magnitude. Negating it swaps FLOOR and CEILING; the other modes
        // are symmetric (HALF_UP ties away from zero, HALF_DOWN ties toward zero).
        let magnitude_rm = if p < 0 {
            match rm { 0 | RM_DYN => 1, 1 => 0, _ => rm }
        } else { rm };
        let (magnitude, inexact) = round_shr(p.unsigned_abs(), s, magnitude_rm);
        if rm == RM_DYN && inexact { cpu.pie_cfg |= CFG_RM_EXC; }
        let v = if p < 0 { -(magnitude as i64) } else { magnitude as i64 };
        out[k] = if signed { clamp_s16(cpu, v, sat) } else { clamp(cpu, v, 0xffff, sat) };
    }
    from16(out)
}

/// esp.vadd.u16 / esp.vsub.u16 (TRM 4.7.2.101, 4.7.2.188): per-lane sum or difference,
/// saturated to [0, 0xffff] with sat, else wrapped.
fn vaddsub_u16(cpu: &mut Cpu, x: u128, y: u128, sub: bool, sat: bool) -> u128 {
    let (a, b) = (lanes16(x), lanes16(y));
    let mut out = [0u32; 8];
    for k in 0..8 { let v = if sub { a[k] as i64 - b[k] as i64 } else { a[k] as i64 + b[k] as i64 }; out[k] = clamp(cpu, v, 0xffff, sat); }
    from16(out)
}

/// esp.vadd.s16 / esp.vsub.s16 (TRM 4.7.2.92/179): signed per-lane sum or difference,
/// saturated to [-2^15, 2^15-1] with sat, else wrapped.
fn vaddsub_s16(cpu: &mut Cpu, x: u128, y: u128, sub: bool, sat: bool) -> u128 {
    let (a, b) = (lanes16(x), lanes16(y));
    let mut out = [0u32; 8];
    for k in 0..8 {
        let (x, y) = (a[k] as i16 as i64, b[k] as i16 as i64);
        let v = if sub { x - y } else { x + y };
        out[k] = clamp_s16(cpu, v, sat);
    }
    from16(out)
}

/// Execute a PIE instruction. With mext_pie_status.STATE = Off it is illegal and EXT_ILL.PIE is
/// set (TRM 2.7.2.3); otherwise it leaves the state Dirty.
#[cold]
#[inline(never)]
pub fn exec<B: Bus>(cpu: &mut Cpu, bus: &mut B, i: &Insn, pc: u32) -> Result<(), Trap> {
    use Op::*;
    if cpu.pie_state == 0 {
        if cpu.has_ext_ill { cpu.ext_ill |= ext_ill::PIE; }
        cpu.trap(exc::ILLEGAL_INSN, i.raw, pc);
        return Err(Trap::Exception(exc::ILLEGAL_INSN));
    }
    let w = i.raw;
    let qs = cpu.q;
    let q = |n: usize| qs[n];
    let (q7, q10, q20, q26, q29, qw) = (pie_q(w, 7), pie_q(w, 10), pie_q(w, 20), pie_q(w, 26), pie_q(w, 29), pie_qw(w));
    let a = cpu.get(i.rs1);
    macro_rules! access {
        ($result:expr, $cause:expr, $addr:expr) => {
            match $result {
                Ok(value) => value,
                Err(_) => {
                    cpu.trap($cause, $addr, pc);
                    return Err(Trap::Exception($cause));
                }
            }
        };
    }
    macro_rules! load { ($ad:expr) => { match load128(cpu, bus, $ad) { Ok(v) => v, Err(f) => { cpu.trap(exc::LOAD_ACCESS_FAULT, f, pc); return Err(Trap::Exception(exc::LOAD_ACCESS_FAULT)); } } }; }
    macro_rules! store { ($ad:expr, $value:expr) => {
        if let Err(f) = store128(cpu, bus, $ad, $value) {
            cpu.trap(exc::STORE_ACCESS_FAULT, f, pc);
            return Err(Trap::Exception(exc::STORE_ACCESS_FAULT));
        }
    }; }
    match i.op {
        // qz = qx * qy (operand order of the syntax: qz bits 9:7, qx 31:29, qy 28:26)
        EspVmulU16 | EspVmulS16 => {
            let v = vmul16(cpu, q(q29), q(q26), i.op == EspVmulS16, pie_sat(i.op, w), pie_rm(i.op, w));
            cpu.q[q7] = v;
        }
        // TRM 4.7.2.156: the product as vmul.u16, and qu = load128(rs1), rs1 += 16. The sources
        // are read before either write; qu is written last.
        EspVmulU16LdIncp => {
            let (x, y) = (q(q29), q(q26));
            let m = load!(a);
            let v = vmul16(cpu, x, y, false, pie_sat(i.op, w), pie_rm(i.op, w));
            cpu.q[q7] = v; cpu.q[q10] = m; cpu.set(i.rs1, a.wrapping_add(16));
        }
        EspVaddU16 | EspVsubU16 => { let v = vaddsub_u16(cpu, q(q29), q(q26), i.op == EspVsubU16, pie_sat(i.op, w)); cpu.q[q20] = v; }
        EspVaddS16 | EspVsubS16 => {
            let v = vaddsub_s16(cpu, q(q29), q(q26), i.op == EspVsubS16, pie_sat(i.op, w));
            cpu.q[q20] = v;
        }
        // TRM 4.7.2.102: the sum as vadd.u16 into qv, and qu = load128(rs1), rs1 += 16
        EspVaddU16LdIncp => {
            let (x, y) = (q(q29), q(q26));
            let m = load!(a);
            let v = vaddsub_u16(cpu, x, y, false, pie_sat(i.op, w));
            cpu.q[q20] = v; cpu.q[q10] = m; cpu.set(i.rs1, a.wrapping_add(16));
        }
        // TRM 4.7.2.194: per-byte difference, saturated to [0, 0xff] with sat, else wrapped
        EspVsubU8 => {
            let (x, y, sat) = (bytes(q(q29)), bytes(q(q26)), pie_sat(i.op, w));
            let mut o = [0u8; 16];
            for k in 0..16 { o[k] = clamp(cpu, x[k] as i64 - y[k] as i64, 0xff, sat) as u8; }
            cpu.q[q20] = u128::from_le_bytes(o);
        }
        // TRM 4.7.2.138: the smaller unsigned lane
        EspVminU16 => { let (x, y) = (lanes16(q(q29)), lanes16(q(q26))); cpu.q[q7] = from16(std::array::from_fn(|k| x[k].min(y[k]))); }
        // TRM 4.5.5: equality has the same result for signed and unsigned lanes.
        EspVcmpEqS16 | EspVcmpEqU16 => { let (x, y) = (lanes16(q(q29)), lanes16(q(q26))); cpu.q[q7] = from16(std::array::from_fn(|k| if x[k] == y[k] { 0xffff } else { 0 })); }
        // TRM 4.5.6
        EspAndq => cpu.q[q7] = q(q29) & q(q26),
        EspOrq => cpu.q[q7] = q(q29) | q(q26),
        EspXorq => cpu.q[q7] = q(q29) ^ q(q26),
        EspNotq => cpu.q[q7] = !q(q29),
        // TRM 4.7.2.262
        EspZeroQ => cpu.q[q7] = 0,
        // TRM 4.7.2.251 esp.vext.u8 qz,qv,qw: bytes 0-7 of qw zero-extended into qz's lanes,
        // bytes 8-15 into qv's
        EspVextU8 => {
            let b = bytes(q(qw));
            let (lo, hi) = (from16(std::array::from_fn(|k| b[k] as u32)), from16(std::array::from_fn(|k| b[8 + k] as u32)));
            cpu.q[q7] = lo; cpu.q[q20] = hi;
        }
        // TRM 4.7.2.253-.254 and .257-.259: pairwise lane interleave and its inverse.
        EspVzip8 | EspVzip16 | EspVzip32 | EspVunzip8 | EspVunzip32 => {
            let width = match i.op { EspVzip8 | EspVunzip8 => 1, EspVzip16 => 2, _ => 4 };
            let unzip = matches!(i.op, EspVunzip8 | EspVunzip32);
            let (lo, hi) = zip_pair(q(q29), q(q26), width, unzip);
            cpu.q[q29] = lo; cpu.q[q26] = hi;
        }
        // TRM 4.7.2.261 esp.vzipt.8 qx,qy,qw: the bytes interleaved x0 y0 w0 x1 y1 w1 ...; the 48
        // bytes go to qx, qy, qw in turn
        EspVzipt8 => {
            let (x, y, z) = (bytes(q(q29)), bytes(q(q26)), bytes(q(qw)));
            let mut s = [0u8; 48];
            for k in 0..16 { s[3 * k] = x[k]; s[3 * k + 1] = y[k]; s[3 * k + 2] = z[k]; }
            let part = |n: usize| u128::from_le_bytes(s[16 * n..16 * n + 16].try_into().unwrap());
            let (t0, t1, t2) = (part(0), part(1), part(2));
            cpu.q[q29] = t0; cpu.q[q26] = t1; cpu.q[qw] = t2;
        }
        // TRM 4.7.2.256 esp.vunzipt.8 qx,qy,qw: the inverse; of the 48 bytes qx, qy, qw, every third
        // from 0 goes to qx, from 1 to qy, from 2 to qw
        EspVunzipt8 => {
            let (x, y, z) = (bytes(q(q29)), bytes(q(q26)), bytes(q(qw)));
            let s: Vec<u8> = x.iter().chain(y.iter()).chain(z.iter()).copied().collect();
            let pick = |r: usize| u128::from_le_bytes(std::array::from_fn(|k| s[3 * k + r]));
            let (t0, t1, t2) = (pick(0), pick(1), pick(2));
            cpu.q[q29] = t0; cpu.q[q26] = t1; cpu.q[qw] = t2;
        }
        // TRM 4.7.2.326 esp.src.q qz,qw,qy: qz = ({qy, qw} >> SAR_BYTE * 8)[127:0]
        EspSrcQ => {
            let (lo, hi, s) = (q(qw), q(q26), 8 * (cpu.pie_sar_byte & 0xf));
            cpu.q[q7] = if s == 0 { lo } else { lo >> s | hi << (128 - s) };
        }
        // TRM 4.7.2.312: qu = load128(rs1), rs1 += imm
        EspVld128Ip => { let v = load!(a); cpu.q[q10] = v; cpu.set(i.rs1, a.wrapping_add(i.imm as u32)); }
        // TRM 4.7.2.318: MEM(rs1) = qu, rs1 += imm
        EspVst128Ip => { store!(a, q(q10)); cpu.set(i.rs1, a.wrapping_add(i.imm as u32)); }
        // TRM 4.7.2.285: one halfword (address force-aligned to 2, TRM 4.4.3.1) in all eight lanes,
        // rs1 += imm
        EspVldbc16Ip => {
            let mut bus = ProtectedBus::<_, true>::new(cpu, bus);
            let r = if cpu.pie_cfg & CFG_MIS_LD == 0 { bus.read16(a & !1).map_err(|_| a & !1) }
                    else { bus.read8(a).and_then(|l| Ok(l as u16 | (bus.read8(a.wrapping_add(1))? as u16) << 8)).map_err(|_| a) };
            let h = match r { Ok(h) => h, Err(f) => { cpu.trap(exc::LOAD_ACCESS_FAULT, f, pc); return Err(Trap::Exception(exc::LOAD_ACCESS_FAULT)); } };
            cpu.q[q10] = from16([h as u32; 8]);
            cpu.set(i.rs1, a.wrapping_add(i.imm as u32));
        }
        // TRM 4.7.2.287: one force-aligned word broadcast over all four 32-bit lanes.
        EspVldbc32Ip => {
            let addr = a & !3;
            let word = access!(ProtectedBus::<_, true>::new(cpu, bus).read32(addr), exc::LOAD_ACCESS_FAULT, addr) as i32;
            cpu.q[q10] = map32(|_| word);
            cpu.set(i.rs1, a.wrapping_add(i.imm as u32));
        }
        // TRM 4.7.2.95/.182: legacy signed vector sum and difference saturate in each lane.
        EspVaddS32 => cpu.q[q20] = map32(|k| lane32(q(q29), k).saturating_add(lane32(q(q26), k))),
        EspVsubS32 => cpu.q[q20] = map32(|k| lane32(q(q29), k).saturating_sub(lane32(q(q26), k))),
        // TRM 4.7.2.151: eight signed products; low four lanes to qz, high four to qv.
        EspVmulS32S16 => {
            let (x, y) = (lanes16(q(q29)), lanes16(q(q26)));
            let shift = cpu.pie_sar & 63;
            let product = |k: usize| ((x[k] as i16 as i64 * y[k] as i16 as i64) >> shift) as i32;
            let (lo, hi) = (map32(product), map32(|k| product(k + 4)));
            cpu.q[q7] = lo; cpu.q[q20] = hi;
        }
        // TRM 4.4.1.3.1: vector shifts use the low five bits of SAR.
        EspVsrS32 => cpu.q[q10] = map32(|k| lane32(q(q26), k) >> (cpu.pie_sar & 31)),
        // SAR[4:0] per TRM 4.4.1.3.1; the operation listings in 4.7.2.354-.355 show
        // SAR[5:0]. Espressif's esp-emu v1.6.0 P4 rev 3.1 model confirmed SAR[4:0]
        // for both sat forms at 31/32/63 (and trapped on trunc, covered by TRM/tests).
        // sat clamps to the signed/unsigned 32-bit range; trunc keeps the low 32 bits.
        EspVslU32 => {
            let (x, s, sat) = (q(q26), cpu.pie_sar & 31, pie_sat(i.op, w));
            let mut out = 0u128;
            for k in 0..4 {
                let v = ((lane32(x, k) as u32) as i64) << s;
                out |= (clamp(cpu, v, 0xffff_ffff, sat) as u128) << (32 * k);
            }
            cpu.q[q10] = out;
        }
        EspVslS32 => {
            let (x, s, sat) = (q(q26), cpu.pie_sar & 31, pie_sat(i.op, w));
            let mut out = 0u128;
            for k in 0..4 {
                let v = (lane32(x, k) as i64) << s;
                out |= (clamp_s32(cpu, v, sat) as u128) << (32 * k);
            }
            cpu.q[q10] = out;
        }
        // ESP-IDF v5.5.6 portasm.S saves each accumulator quarter, UA_STATE and XACC on
        // a context switch. These are the same register halves as the TRM 4.4.1.2 diagrams.
        EspLdQacc128Ip | EspStQacc128Ip => {
            let index = (((w >> 29) & 3) ^ 1) as usize;
            if i.op == EspLdQacc128Ip { cpu.pie_qacc[index] = load!(a); }
            else { store!(a, cpu.pie_qacc[index]); }
            cpu.set(i.rs1, a.wrapping_add(i.imm as u32));
        }
        EspLdUaStateIp | EspStUaStateIp => {
            if i.op == EspLdUaStateIp { cpu.pie_ua = load!(a); }
            else { store!(a, cpu.pie_ua); }
            cpu.set(i.rs1, a.wrapping_add(i.imm as u32));
        }
        EspLdXaccIp | EspStUXaccIp => {
            let mut bus = ProtectedBus::<_, true>::new(cpu, bus);
            let lo = a & !7;
            let hi = lo + 4;
            if i.op == EspLdXaccIp {
                let l = access!(bus.read32(lo), exc::LOAD_ACCESS_FAULT, lo);
                let h = access!(bus.read32(hi), exc::LOAD_ACCESS_FAULT, hi);
                cpu.pie_xacc = l as u64 | ((h & 0xff) as u64) << 32;
            } else {
                access!(bus.write32(lo, cpu.pie_xacc as u32), exc::STORE_ACCESS_FAULT, lo);
                access!(bus.write32(hi, (cpu.pie_xacc >> 32) as u32), exc::STORE_ACCESS_FAULT, hi);
            }
            cpu.set(i.rs1, a.wrapping_add(i.imm as u32));
        }
        EspMovxWSarBytes => cpu.pie_sar_byte = a & 0xf,
        EspMovxRSarBytes => cpu.set(i.rd, cpu.pie_sar_byte),
        EspMovxWFftBitWidth => cpu.pie_fft_bit_width = a & 0xf,
        EspMovxRFftBitWidth => cpu.set(i.rd, cpu.pie_fft_bit_width),
        // TRM 4.7.2.274: qu = load128(rs1), SAR_BYTE = rs1[3:0], rs1 += imm
        EspLd128UsarIp => {
            let v = load!(a);
            cpu.q[q10] = v; cpu.pie_sar_byte = a & 0xf; cpu.set(i.rs1, a.wrapping_add(i.imm as u32));
        }
        // TRM 4.7.2.244, 4.7.2.237: SAR[5:0] = rs1[5:0]; rd = SAR zero-extended
        EspMovxWSar => cpu.pie_sar = a & 0x3f,
        EspMovxRSar => { let v = cpu.pie_sar; cpu.set(i.rd, v); }
        // TRM 4.7.2.241, 4.7.2.234 (and Register 4.1 for the writable fields)
        EspMovxWCfg => cpu.write_pie_cfg(a),
        EspMovxRCfg => { let v = cpu.read_pie_cfg(); cpu.set(i.rd, v); }
        // TRM 4.7.2.230: rd = 32-bit lane sel of qy
        EspMovi32A => { let v = (q(q26) >> (32 * i.imm)) as u32; cpu.set(i.rd, v); }
        _ => unreachable!("not a PIE instruction: {:?}", i.op),
    }
    cpu.set_pie_state(3);
    cpu.pc = pc.wrapping_add(4);
    Ok(())
}
