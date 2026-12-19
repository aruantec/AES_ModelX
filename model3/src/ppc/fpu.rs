//! Floating point: loads / stores, arithmetic, compares, conversions and
//! the FPSCR instructions.
//!
//! Modelled: double and single precision results (single = rounded to
//! single and kept as a double), the architecture's NaN rules (a NaN
//! operand is returned quieted, frA before frB before frC; invalid
//! operations give the default QNaN 0x7FF8_0000_0000_0000), FPRF, the
//! invalid-operation flags (VXSNAN, VXISI, VXIDI, VXZDZ, VXIMZ, VXVC,
//! VXCVI), ZX, the FX / VX summaries, all four rounding modes for
//! `fctiw`, and the single-precision load / store conversions (bit exact,
//! `stfs` truncates as the architecture specifies).
//!
//! Assumptions (documented, to be measured on games): arithmetic always
//! rounds to nearest (FPSCR[RN] other than 0 only affects `fctiw`); OX /
//! UX / XX / FR / FI are not computed; enabled FP exceptions (FE0 / FE1)
//! are not taken; `fres` / `frsqrte` return the exact single / double
//! reciprocal instead of the hardware estimate; the upper word of
//! `fctiw` / `mffs` results is 0.

use super::*;

const FX: u32 = 1 << 31;
const FEX: u32 = 1 << 30;
const VX: u32 = 1 << 29;
const ZX: u32 = 1 << 26;
const VXSNAN: u32 = 1 << 24;
const VXISI: u32 = 1 << 23;
const VXIDI: u32 = 1 << 22;
const VXZDZ: u32 = 1 << 21;
const VXIMZ: u32 = 1 << 20;
const VXVC: u32 = 1 << 19;
const VXCVI: u32 = 1 << 8;
const VX_ALL: u32 = 0x01F8_0700;
/// FPRF (C, FL, FG, FE, FU) at bits 15-19.
const FPRF_MASK: u32 = 0x1F << 12;
const QNAN: u64 = 0x7FF8_0000_0000_0000;

#[inline]
fn is_nan(b: u64) -> bool {
    b & 0x7FFF_FFFF_FFFF_FFFF > 0x7FF0_0000_0000_0000
}
#[inline]
fn is_snan(b: u64) -> bool {
    is_nan(b) && b & (1 << 51) == 0
}
#[inline]
fn is_inf(b: u64) -> bool {
    b & 0x7FFF_FFFF_FFFF_FFFF == 0x7FF0_0000_0000_0000
}
#[inline]
fn is_zero(b: u64) -> bool {
    b & 0x7FFF_FFFF_FFFF_FFFF == 0
}

/// FPRF class bits of a double.
pub(crate) fn fprf(b: u64) -> u32 {
    let f = f64::from_bits(b);
    let neg = b >> 63 != 0;
    let class = if is_nan(b) {
        0x11 // C | FU
    } else if is_inf(b) {
        if neg { 0x09 } else { 0x05 }
    } else if is_zero(b) {
        if neg { 0x12 } else { 0x02 }
    } else if f.is_subnormal() {
        if neg { 0x18 } else { 0x14 }
    } else if neg {
        0x08
    } else {
        0x04
    };
    class << 12
}

/// Single -> double, bit exact (keeps a signalling NaN signalling).
pub(crate) fn single_to_double(s: u32) -> u64 {
    if s & 0x7F80_0000 == 0x7F80_0000 {
        ((s as u64 & 0x8000_0000) << 32) | 0x7FF0_0000_0000_0000 | ((s as u64 & 0x007F_FFFF) << 29)
    } else {
        (f32::from_bits(s) as f64).to_bits()
    }
}

/// Double -> single as `stfs` stores it: bit selection (truncation) for
/// numbers in single range, denormalisation by truncation below it.
pub(crate) fn double_to_single_store(d: u64) -> u32 {
    let exp = ((d >> 52) & 0x7FF) as i32;
    let sign = ((d >> 32) & 0x8000_0000) as u32;
    if exp > 896 || exp == 0x7FF {
        (((d >> 32) & 0xC000_0000) | ((d >> 29) & 0x3FFF_FFFF)) as u32
    } else if exp >= 874 {
        let mant = (d & 0x000F_FFFF_FFFF_FFFF) | (1 << 52);
        sign | (mant >> (29 + 897 - exp)) as u32
    } else {
        sign
    }
}

/// Double -> single -> double with round to nearest (frsp, single ops).
fn round_single(b: u64) -> u64 {
    if is_nan(b) {
        // Quiet and keep the upper fraction bits.
        let s = (((b >> 32) & 0x8000_0000) as u32) | 0x7FC0_0000 | (((b >> 29) & 0x003F_FFFF) as u32);
        single_to_double(s)
    } else {
        (f64::from_bits(b) as f32 as f64).to_bits()
    }
}

impl Ppc603 {
    fn fp_enabled(&mut self) -> bool {
        if self.msr & MSR_FP == 0 {
            self.exception(EXC_FP_UNAVAILABLE, self.cia, 0);
            false
        } else {
            true
        }
    }

    /// Sets exception bits (and FX for new ones), then the VX summary.
    fn fp_flags(&mut self, bits: u32) {
        if bits & !self.fpscr != 0 {
            self.fpscr |= FX;
        }
        self.fpscr |= bits;
        self.fp_summary();
    }

    fn fp_summary(&mut self) {
        if self.fpscr & VX_ALL != 0 { self.fpscr |= VX } else { self.fpscr &= !VX }
        // Enabled-exception summary: (VX & VE) | (OX & OE) | (UX & UE) |
        // (ZX & ZE) | (XX & XE).
        // VX OX UX ZX XX (bits 2-6) line up with VE OE UE ZE XE (24-28)
        // after a shift by 22.
        let ex = (self.fpscr >> 22) & 0xF8;
        if ex & self.fpscr & 0xF8 != 0 { self.fpscr |= FEX } else { self.fpscr &= !FEX }
    }

    fn set_fprf(&mut self, b: u64) {
        self.fpscr = (self.fpscr & !FPRF_MASK) | fprf(b);
    }

    /// CR1 = FPSCR[FX, FEX, VX, OX] (Rc = 1 on a floating-point op).
    fn rc1(&mut self, w: u32) {
        if w & 1 != 0 {
            self.set_crf(1, self.fpscr >> 28);
        }
    }

    /// The NaN result for operands that include a NaN (frA, then frB, then
    /// frC), quieted; VXSNAN for a signalling one.
    fn nan_operand(&mut self, ops: &[u64]) -> Option<u64> {
        if ops.iter().any(|&b| is_snan(b)) {
            self.fp_flags(VXSNAN);
        }
        ops.iter().find(|&&b| is_nan(b)).map(|&b| b | (1 << 51))
    }

    pub(crate) fn fp_load_store_d(&mut self, bus: &mut impl Bus, w: u32) -> u32 {
        if !self.fp_enabled() { return 1; }
        let op = w >> 26;
        let (d, a) = (((w >> 21) & 31) as usize, ((w >> 16) & 31) as usize);
        let base = if a == 0 { 0 } else { self.gpr[a] };
        let ea = base.wrapping_add(w as i16 as i32 as u32);
        let update = op & 1 != 0;
        self.fp_access(bus, ea, d, a, update, match op {
            48 | 49 => FpAccess::LoadSingle,
            50 | 51 => FpAccess::LoadDouble,
            52 | 53 => FpAccess::StoreSingle,
            _ => FpAccess::StoreDouble,
        }, w)
    }

    pub(crate) fn fp_load_store_x(&mut self, bus: &mut impl Bus, w: u32, xo: u32) -> u32 {
        if !self.fp_enabled() { return 1; }
        let (d, a, b) = (((w >> 21) & 31) as usize, ((w >> 16) & 31) as usize, ((w >> 11) & 31) as usize);
        let base = if a == 0 { 0 } else { self.gpr[a] };
        let ea = base.wrapping_add(self.gpr[b]);
        let update = matches!(xo, 567 | 631 | 695 | 759);
        let kind = match xo {
            535 | 567 => FpAccess::LoadSingle,
            599 | 631 => FpAccess::LoadDouble,
            663 | 695 => FpAccess::StoreSingle,
            727 | 759 => FpAccess::StoreDouble,
            _ => FpAccess::StoreWord,
        };
        self.fp_access(bus, ea, d, a, update, kind, w)
    }

    fn fp_access(&mut self, bus: &mut impl Bus, ea: u32, d: usize, a: usize, update: bool, kind: FpAccess, w: u32) -> u32 {
        // Floating-point accesses must be word aligned.
        if ea & 3 != 0 {
            return self.alignment(ea, w);
        }
        let ok = match kind {
            FpAccess::LoadSingle => self.load_mem::<4>(bus, ea).map(|v| self.fpr[d] = single_to_double(v as u32)),
            FpAccess::LoadDouble => self.load_mem::<8>(bus, ea).map(|v| self.fpr[d] = v),
            FpAccess::StoreSingle => self.store_mem::<4>(bus, ea, double_to_single_store(self.fpr[d]) as u64),
            FpAccess::StoreDouble => self.store_mem::<8>(bus, ea, self.fpr[d]),
            FpAccess::StoreWord => self.store_mem::<4>(bus, ea, self.fpr[d] & 0xFFFF_FFFF),
        };
        if ok.is_ok() && update { self.gpr[a] = ea; }
        2
    }

    /// Opcode 59: single-precision A-form arithmetic.
    pub(crate) fn op59(&mut self, w: u32) -> u32 {
        if !self.fp_enabled() { return 1; }
        let xo = (w >> 1) & 31;
        if xo == 24 {
            // fres
            let b = self.fpr[((w >> 11) & 31) as usize];
            let r = if let Some(n) = self.nan_operand(&[b]) {
                round_single(n)
            } else {
                if is_zero(b) { self.fp_flags(ZX); }
                round_single((1.0 / f64::from_bits(b)).to_bits())
            };
            return self.fp_result(w, r, 2);
        }
        match self.arith(w, xo) {
            Some((r, cycles)) => self.fp_result(w, round_single(r), cycles.min(18)),
            None => self.program(PROG_ILLEGAL),
        }
    }

    /// Opcode 63: double-precision arithmetic and the X-form operations.
    pub(crate) fn op63(&mut self, w: u32) -> u32 {
        if !self.fp_enabled() { return 1; }
        let (d, a, b) = (((w >> 21) & 31) as usize, ((w >> 16) & 31) as usize, ((w >> 11) & 31) as usize);
        let xo5 = (w >> 1) & 31;
        if matches!(xo5, 18 | 20 | 21 | 25 | 28..=31) {
            return match self.arith(w, xo5) {
                Some((r, cycles)) => self.fp_result(w, r, cycles),
                None => self.program(PROG_ILLEGAL),
            };
        }
        match xo5 {
            23 => {
                // fsel: frC if frA >= 0 (-0 included), else frB; NaN -> frB.
                let (fa, fb, fc) = (self.fpr[a], self.fpr[b], self.fpr[((w >> 6) & 31) as usize]);
                let r = if !is_nan(fa) && f64::from_bits(fa) >= 0.0 { fc } else { fb };
                self.fpr[d] = r;
                self.rc1(w);
                return 1;
            }
            26 => {
                // frsqrte
                let fb = self.fpr[b];
                let r = if let Some(n) = self.nan_operand(&[fb]) {
                    n
                } else if is_zero(fb) {
                    self.fp_flags(ZX);
                    (f64::INFINITY.copysign(f64::from_bits(fb))).to_bits()
                } else if fb >> 63 != 0 {
                    self.fp_flags(1 << 9); // VXSQRT
                    QNAN
                } else {
                    (1.0 / f64::from_bits(fb).sqrt()).to_bits()
                };
                return self.fp_result(w, r, 2);
            }
            _ => {}
        }
        match (w >> 1) & 0x3FF {
            0 | 32 => {
                let (fa, fb) = (self.fpr[a], self.fpr[b]);
                let crf = (w >> 23) & 7;
                let c = if is_nan(fa) || is_nan(fb) {
                    let snan = is_snan(fa) || is_snan(fb);
                    let mut flags = if snan { VXSNAN } else { 0 };
                    // fcmpo: VXVC for any NaN (with VXSNAN only if VE = 0).
                    if (w >> 1) & 0x3FF == 32 && (!snan || self.fpscr & 0x80 == 0) {
                        flags |= VXVC;
                    }
                    if flags != 0 { self.fp_flags(flags); }
                    1
                } else {
                    let (x, y) = (f64::from_bits(fa), f64::from_bits(fb));
                    if x < y { 8 } else if x > y { 4 } else { 2 }
                };
                self.set_crf(crf, c);
                self.fpscr = (self.fpscr & !(0xF << 12)) | (c << 12);
                1
            }
            12 => {
                let fb = self.fpr[b];
                let r = match self.nan_operand(&[fb]) { Some(n) => round_single(n), None => round_single(fb) };
                self.fp_result(w, r, 1)
            }
            14 | 15 => {
                let fb = self.fpr[b];
                let rn = if (w >> 1) & 0x3FF == 15 { 1 } else { self.fpscr & 3 };
                let r = self.to_int(fb, rn);
                self.fpr[d] = r as u64;
                self.rc1(w);
                1
            }
            40 => { self.fpr[d] = self.fpr[b] ^ (1 << 63); self.rc1(w); 1 }
            72 => { self.fpr[d] = self.fpr[b]; self.rc1(w); 1 }
            136 => { self.fpr[d] = self.fpr[b] | (1 << 63); self.rc1(w); 1 }
            264 => { self.fpr[d] = self.fpr[b] & !(1 << 63); self.rc1(w); 1 }
            583 => { self.fpr[d] = self.fpscr as u64; self.rc1(w); 1 }
            64 => {
                // mcrfs: copy a field, clear its exception bits.
                let s = (w >> 18) & 7;
                let sh = 28 - 4 * s;
                let v = (self.fpscr >> sh) & 0xF;
                self.set_crf((w >> 23) & 7, v);
                let clearable = 0x9FF8_0700 & (0xF << sh);
                self.fpscr &= !clearable;
                self.fp_summary();
                1
            }
            38 | 70 => {
                let bit = 0x8000_0000u32 >> ((w >> 21) & 31);
                if (w >> 1) & 0x3FF == 38 { self.fpscr |= bit } else { self.fpscr &= !bit }
                self.fp_summary();
                self.rc1(w);
                1
            }
            134 => {
                let f = (w >> 23) & 7;
                let sh = 28 - 4 * f;
                self.fpscr = (self.fpscr & !(0xF << sh)) | (((w >> 12) & 0xF) << sh);
                self.fp_summary();
                self.rc1(w);
                1
            }
            711 => {
                let fm = (w >> 17) & 0xFF;
                let src = self.fpr[b] as u32;
                let mut mask = 0u32;
                for i in 0..8 {
                    if fm & (0x80 >> i) != 0 { mask |= 0xF000_0000 >> (4 * i); }
                }
                self.fpscr = (self.fpscr & !mask) | (src & mask);
                self.fp_summary();
                self.rc1(w);
                1
            }
            _ => self.program(PROG_ILLEGAL),
        }
    }

    /// A-form arithmetic in double precision: (result bits, cycles), or
    /// None for an opcode that does not exist.
    fn arith(&mut self, w: u32, xo: u32) -> Option<(u64, u32)> {
        let fa = self.fpr[((w >> 16) & 31) as usize];
        let fb = self.fpr[((w >> 11) & 31) as usize];
        let fc = self.fpr[((w >> 6) & 31) as usize];
        let (x, y, z) = (f64::from_bits(fa), f64::from_bits(fb), f64::from_bits(fc));
        let ops: &[u64] = match xo {
            18 | 20 | 21 => &[fa, fb],
            25 => &[fa, fc],
            28..=31 => &[fa, fb, fc],
            _ => return None,
        };
        let cycles = match xo { 18 => 33, 25 => 2, _ => 1 };
        if let Some(n) = self.nan_operand(ops) {
            return Some((n, cycles));
        }
        // Invalid operations (the result is the default QNaN).
        let invalid = match xo {
            20 => (is_inf(fa) && is_inf(fb) && (fa ^ fb) >> 63 == 0).then_some(VXISI),
            21 => (is_inf(fa) && is_inf(fb) && (fa ^ fb) >> 63 != 0).then_some(VXISI),
            18 if is_inf(fa) && is_inf(fb) => Some(VXIDI),
            18 if is_zero(fa) && is_zero(fb) => Some(VXZDZ),
            25 => ((is_inf(fa) && is_zero(fc)) || (is_zero(fa) && is_inf(fc))).then_some(VXIMZ),
            _ => {
                if (is_inf(fa) && is_zero(fc)) || (is_zero(fa) && is_inf(fc)) {
                    Some(VXIMZ)
                } else {
                    // Product infinity against an opposite infinity in frB.
                    let p = x * z;
                    let sub = matches!(xo, 28 | 30);
                    let b_sign = (fb >> 63 != 0) != sub;
                    (p.is_infinite() && is_inf(fb) && (p.is_sign_negative() != b_sign)).then_some(VXISI)
                }
            }
        };
        if let Some(flag) = invalid {
            self.fp_flags(flag);
            return Some((QNAN, cycles));
        }
        if xo == 18 && is_zero(fb) {
            self.fp_flags(ZX);
        }
        let r = match xo {
            18 => x / y,
            20 => x - y,
            21 => x + y,
            25 => x * z,
            28 => x.mul_add(z, -y),
            29 => x.mul_add(z, y),
            30 => -(x.mul_add(z, -y)),
            _ => -(x.mul_add(z, y)),
        };
        Some((r.to_bits(), cycles))
    }

    fn fp_result(&mut self, w: u32, r: u64, cycles: u32) -> u32 {
        self.fpr[((w >> 21) & 31) as usize] = r;
        self.set_fprf(r);
        self.rc1(w);
        cycles
    }

    /// Double -> signed 32-bit with rounding mode `rn` (0 nearest even, 1
    /// toward zero, 2 toward +inf, 3 toward -inf), saturating; NaN gives
    /// 0x8000_0000 with VXCVI.
    fn to_int(&mut self, b: u64, rn: u32) -> u32 {
        if is_nan(b) {
            self.fp_flags(VXCVI | if is_snan(b) { VXSNAN } else { 0 });
            return 0x8000_0000;
        }
        let x = f64::from_bits(b);
        let r = match rn {
            0 => x.round_ties_even(),
            1 => x.trunc(),
            2 => x.ceil(),
            _ => x.floor(),
        };
        if r > i32::MAX as f64 {
            self.fp_flags(VXCVI);
            0x7FFF_FFFF
        } else if r < i32::MIN as f64 {
            self.fp_flags(VXCVI);
            0x8000_0000
        } else {
            r as i32 as u32
        }
    }
}

#[derive(Clone, Copy)]
enum FpAccess {
    LoadSingle,
    LoadDouble,
    StoreSingle,
    StoreDouble,
    StoreWord,
}
