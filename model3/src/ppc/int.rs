//! Instruction decode and the integer, branch, condition-register, system
//! and load / store instructions.

use super::*;

#[inline]
fn rd(w: u32) -> usize { ((w >> 21) & 31) as usize }
#[inline]
fn ra(w: u32) -> usize { ((w >> 16) & 31) as usize }
#[inline]
fn rb(w: u32) -> usize { ((w >> 11) & 31) as usize }
#[inline]
fn simm(w: u32) -> u32 { w as i16 as i32 as u32 }
#[inline]
fn uimm(w: u32) -> u32 { w & 0xFFFF }

/// Mask with IBM bits mb..=me set (wrapping when mb > me).
pub(crate) fn rot_mask(mb: u32, me: u32) -> u32 {
    let m1 = u32::MAX >> mb;
    let m2 = if me >= 31 { 0 } else { u32::MAX >> (me + 1) };
    if mb <= me { m1 & !m2 } else { m1 | !m2 }
}

/// Supervisor-only SPR numbers have bit 4 of the (reassembled) number set.
fn spr_privileged(spr: u32) -> bool {
    spr & 0x10 != 0
}

impl Ppc603 {
    #[inline]
    pub(crate) fn crbit(&self, n: u32) -> bool {
        self.cr & (0x8000_0000 >> n) != 0
    }

    #[inline]
    pub(crate) fn set_crbit(&mut self, n: u32, v: bool) {
        let m = 0x8000_0000 >> n;
        if v { self.cr |= m } else { self.cr &= !m }
    }

    /// Sets CR field `f` to the 4-bit value `v` (LT GT EQ SO).
    #[inline]
    pub(crate) fn set_crf(&mut self, f: u32, v: u32) {
        let sh = 28 - 4 * f;
        self.cr = (self.cr & !(0xF << sh)) | ((v & 0xF) << sh);
    }

    fn cmp_bits(&self, lt: bool, gt: bool) -> u32 {
        let so = (self.xer & XER_SO != 0) as u32;
        if lt { 8 | so } else if gt { 4 | so } else { 2 | so }
    }

    /// CR0 from a result (Rc = 1).
    #[inline]
    fn rc0(&mut self, r: u32) {
        let v = self.cmp_bits((r as i32) < 0, (r as i32) > 0);
        self.set_crf(0, v);
    }

    #[inline]
    fn set_ca(&mut self, ca: bool) {
        if ca { self.xer |= XER_CA } else { self.xer &= !XER_CA }
    }

    #[inline]
    fn set_ov(&mut self, ov: bool) {
        if ov { self.xer |= XER_OV | XER_SO } else { self.xer &= !XER_OV }
    }

    #[inline]
    fn ca(&self) -> u32 {
        (self.xer >> 29) & 1
    }

    /// a + b + c with carry out and signed overflow.
    #[inline]
    fn add3(a: u32, b: u32, c: u32) -> (u32, bool, bool) {
        let wide = a as u64 + b as u64 + c as u64;
        let r = wide as u32;
        let ov = ((a ^ r) & (b ^ r)) >> 31 != 0;
        (r, wide >> 32 != 0, ov)
    }

    pub(crate) fn program(&mut self, reason: u32) -> u32 {
        self.exception(EXC_PROGRAM, self.cia, reason);
        1
    }

    fn supervisor(&mut self) -> bool {
        if self.msr & MSR_PR != 0 {
            self.program(PROG_PRIVILEGED);
            false
        } else {
            true
        }
    }

    /// Base register value: 0 for rA = 0.
    #[inline]
    fn base(&self, a: usize) -> u32 {
        if a == 0 { 0 } else { self.gpr[a] }
    }

    fn trap(&mut self, to: u32, a: u32, b: u32) -> u32 {
        let (sa, sb) = (a as i32, b as i32);
        let hit = (to & 0x10 != 0 && sa < sb)
            || (to & 0x08 != 0 && sa > sb)
            || (to & 0x04 != 0 && a == b)
            || (to & 0x02 != 0 && a < b)
            || (to & 0x01 != 0 && a > b);
        if hit { self.program(PROG_TRAP) } else { 1 }
    }

    fn branch_cond(&mut self, bo: u32, bi: u32, use_ctr: bool) -> bool {
        let ctr_ok = if !use_ctr || bo & 4 != 0 {
            true
        } else {
            self.ctr = self.ctr.wrapping_sub(1);
            (self.ctr != 0) != (bo & 2 != 0)
        };
        let cond_ok = bo & 16 != 0 || self.crbit(bi) == (bo & 8 != 0);
        ctr_ok && cond_ok
    }

    pub(crate) fn execute(&mut self, bus: &mut impl Bus, w: u32) -> u32 {
        match w >> 26 {
            3 => self.trap((w >> 21) & 31, self.gpr[ra(w)], simm(w)),
            7 => {
                self.gpr[rd(w)] = (self.gpr[ra(w)] as i32).wrapping_mul(simm(w) as i32) as u32;
                3
            }
            8 => {
                let (r, ca, _) = Self::add3(!self.gpr[ra(w)], simm(w), 1);
                self.gpr[rd(w)] = r;
                self.set_ca(ca);
                1
            }
            10 => {
                let a = self.gpr[ra(w)];
                let b = uimm(w);
                let v = self.cmp_bits(a < b, a > b);
                self.set_crf((w >> 23) & 7, v);
                1
            }
            11 => {
                let a = self.gpr[ra(w)] as i32;
                let b = simm(w) as i32;
                let v = self.cmp_bits(a < b, a > b);
                self.set_crf((w >> 23) & 7, v);
                1
            }
            12 | 13 => {
                let (r, ca, _) = Self::add3(self.gpr[ra(w)], simm(w), 0);
                self.gpr[rd(w)] = r;
                self.set_ca(ca);
                if w >> 26 == 13 { self.rc0(r); }
                1
            }
            14 => {
                self.gpr[rd(w)] = self.base(ra(w)).wrapping_add(simm(w));
                1
            }
            15 => {
                self.gpr[rd(w)] = self.base(ra(w)).wrapping_add(w << 16);
                1
            }
            16 => {
                let bo = (w >> 21) & 31;
                let bi = (w >> 16) & 31;
                if self.branch_cond(bo, bi, true) {
                    let d = (w & 0xFFFC) as i16 as i32 as u32;
                    self.nia = if w & 2 != 0 { d } else { self.cia.wrapping_add(d) };
                }
                if w & 1 != 0 { self.lr = self.cia.wrapping_add(4); }
                1
            }
            17 => {
                self.exception(EXC_SYSCALL, self.cia.wrapping_add(4), 0);
                3
            }
            18 => {
                let d = ((w & 0x03FF_FFFC) << 6) as i32 >> 6;
                self.nia = if w & 2 != 0 { d as u32 } else { self.cia.wrapping_add(d as u32) };
                if w & 1 != 0 { self.lr = self.cia.wrapping_add(4); }
                1
            }
            19 => self.op19(w),
            20 | 21 | 23 => {
                let s = self.gpr[rd(w)];
                let sh = if w >> 26 == 23 { self.gpr[rb(w)] & 31 } else { (w >> 11) & 31 };
                let m = rot_mask((w >> 6) & 31, (w >> 1) & 31);
                let r = s.rotate_left(sh);
                let a = ra(w);
                self.gpr[a] = if w >> 26 == 20 { (r & m) | (self.gpr[a] & !m) } else { r & m };
                if w & 1 != 0 { self.rc0(self.gpr[a]); }
                1
            }
            24 => { self.gpr[ra(w)] = self.gpr[rd(w)] | uimm(w); 1 }
            25 => { self.gpr[ra(w)] = self.gpr[rd(w)] | (uimm(w) << 16); 1 }
            26 => { self.gpr[ra(w)] = self.gpr[rd(w)] ^ uimm(w); 1 }
            27 => { self.gpr[ra(w)] = self.gpr[rd(w)] ^ (uimm(w) << 16); 1 }
            28 => {
                let r = self.gpr[rd(w)] & uimm(w);
                self.gpr[ra(w)] = r;
                self.rc0(r);
                1
            }
            29 => {
                let r = self.gpr[rd(w)] & (uimm(w) << 16);
                self.gpr[ra(w)] = r;
                self.rc0(r);
                1
            }
            31 => self.op31(bus, w),
            32..=47 => self.load_store_d(bus, w),
            48..=55 => self.fp_load_store_d(bus, w),
            59 => self.op59(w),
            63 => self.op63(w),
            _ => self.program(PROG_ILLEGAL),
        }
    }

    fn op19(&mut self, w: u32) -> u32 {
        let (d, a, b) = ((w >> 21) & 31, (w >> 16) & 31, (w >> 11) & 31);
        let cr = |s: &mut Self, f: fn(bool, bool) -> bool| {
            let v = f(s.crbit(a), s.crbit(b));
            s.set_crbit(d, v);
            1
        };
        match (w >> 1) & 0x3FF {
            0 => {
                let src = (self.cr >> (28 - 4 * ((w >> 18) & 7))) & 0xF;
                self.set_crf((w >> 23) & 7, src);
                1
            }
            16 => {
                let target = self.lr & !3;
                if self.branch_cond(d, a, true) { self.nia = target; }
                if w & 1 != 0 { self.lr = self.cia.wrapping_add(4); }
                1
            }
            528 => {
                let target = self.ctr & !3;
                if self.branch_cond(d, a, false) { self.nia = target; }
                if w & 1 != 0 { self.lr = self.cia.wrapping_add(4); }
                1
            }
            33 => cr(self, |x, y| !(x | y)),
            129 => cr(self, |x, y| x & !y),
            193 => cr(self, |x, y| x ^ y),
            225 => cr(self, |x, y| !(x & y)),
            257 => cr(self, |x, y| x & y),
            289 => cr(self, |x, y| x == y),
            417 => cr(self, |x, y| x | !y),
            449 => cr(self, |x, y| x | y),
            150 => 1, // isync
            50 => {
                if !self.supervisor() { return 1; }
                let msr = (self.msr & !(MSR_SAVED | MSR_TGPR | MSR_POW)) | (self.srr1 & MSR_SAVED);
                self.set_msr(msr);
                self.nia = self.srr0 & !3;
                2
            }
            _ => self.program(PROG_ILLEGAL),
        }
    }

    fn op31(&mut self, bus: &mut impl Bus, w: u32) -> u32 {
        let (d, a, b) = (rd(w), ra(w), rb(w));
        let rc = w & 1 != 0;
        let xo = (w >> 1) & 0x3FF;
        // Logical / shift results go to rA; set CR0 for Rc.
        macro_rules! logic {
            ($v:expr) => {{
                let r = $v;
                self.gpr[a] = r;
                if rc { self.rc0(r); }
                1
            }};
        }
        match xo {
            0 | 32 => {
                let (x, y) = (self.gpr[a], self.gpr[b]);
                let v = if xo == 0 {
                    self.cmp_bits((x as i32) < (y as i32), (x as i32) > (y as i32))
                } else {
                    self.cmp_bits(x < y, x > y)
                };
                self.set_crf((w >> 23) & 7, v);
                1
            }
            4 => self.trap((w >> 21) & 31, self.gpr[a], self.gpr[b]),
            11 | 75 => {
                let (x, y) = (self.gpr[a], self.gpr[b]);
                let r = if xo == 11 {
                    ((x as u64 * y as u64) >> 32) as u32
                } else {
                    ((x as i32 as i64 * y as i32 as i64) >> 32) as u32
                };
                self.gpr[d] = r;
                if rc { self.rc0(r); }
                4
            }
            19 => { self.gpr[d] = self.cr; 1 }
            144 => {
                let crm = (w >> 12) & 0xFF;
                let mut mask = 0;
                for i in 0..8 {
                    if crm & (0x80 >> i) != 0 { mask |= 0xF000_0000 >> (4 * i); }
                }
                self.cr = (self.cr & !mask) | (self.gpr[d] & mask);
                1
            }
            512 => {
                let v = self.xer >> 28;
                self.set_crf((w >> 23) & 7, v);
                self.xer &= 0x0FFF_FFFF;
                1
            }
            24 => logic!({ let n = self.gpr[b] & 63; if n > 31 { 0 } else { self.gpr[d] << n } }),
            536 => logic!({ let n = self.gpr[b] & 63; if n > 31 { 0 } else { self.gpr[d] >> n } }),
            792 | 824 => {
                let s = self.gpr[d];
                let n = if xo == 824 { (w >> 11) & 31 } else { self.gpr[b] & 63 };
                let neg = (s as i32) < 0;
                let (r, ca) = if n > 31 {
                    (if neg { u32::MAX } else { 0 }, neg)
                } else {
                    let r = ((s as i32) >> n) as u32;
                    (r, neg && n > 0 && s & ((1u32 << n) - 1) != 0)
                };
                self.set_ca(ca);
                logic!(r)
            }
            26 => logic!(self.gpr[d].leading_zeros()),
            28 => logic!(self.gpr[d] & self.gpr[b]),
            60 => logic!(self.gpr[d] & !self.gpr[b]),
            124 => logic!(!(self.gpr[d] | self.gpr[b])),
            284 => logic!(!(self.gpr[d] ^ self.gpr[b])),
            316 => logic!(self.gpr[d] ^ self.gpr[b]),
            412 => logic!(self.gpr[d] | !self.gpr[b]),
            444 => logic!(self.gpr[d] | self.gpr[b]),
            476 => logic!(!(self.gpr[d] & self.gpr[b])),
            922 => logic!(self.gpr[d] as i16 as i32 as u32),
            954 => logic!(self.gpr[d] as i8 as i32 as u32),
            83 => {
                if self.supervisor() { self.gpr[d] = self.msr; }
                1
            }
            146 => {
                if self.supervisor() {
                    let v = self.gpr[d];
                    self.set_msr(v);
                }
                1
            }
            339 => self.mfspr(w),
            467 => self.mtspr(w),
            371 => {
                let tbr = ((w >> 16) & 31) | (((w >> 11) & 31) << 5);
                match tbr {
                    268 => { self.gpr[d] = self.tb as u32; 1 }
                    269 => { self.gpr[d] = (self.tb >> 32) as u32; 1 }
                    _ => self.program(PROG_ILLEGAL),
                }
            }
            595 | 659 => {
                if self.supervisor() {
                    let i = if xo == 595 { (w >> 16) & 15 } else { self.gpr[b] >> 28 };
                    self.gpr[d] = self.sr[i as usize];
                }
                1
            }
            210 | 242 => {
                if self.supervisor() {
                    let i = if xo == 210 { (w >> 16) & 15 } else { self.gpr[b] >> 28 };
                    self.sr[i as usize] = self.gpr[d];
                    self.xlat.ifull = true;
                    self.xlat.dfull = true;
                }
                1
            }
            306 => {
                if self.supervisor() { self.tlb_invalidate(self.gpr[b]); }
                1
            }
            978 | 1010 => {
                if self.supervisor() { self.tlb_load(self.gpr[b], xo == 978); }
                1
            }
            566 | 598 | 854 => 1, // tlbsync, sync, eieio
            54 | 86 | 246 | 278 | 982 => 1, // dcbst, dcbf, dcbtst, dcbt, icbi
            470 => { self.supervisor(); 1 } // dcbi (no cache)
            1014 => {
                let ea = (self.base(a).wrapping_add(self.gpr[b])) & !31;
                for i in 0..4 {
                    if self.store_mem::<8>(bus, ea + 8 * i, 0).is_err() { return 1; }
                }
                4
            }
            20 => {
                let ea = self.base(a).wrapping_add(self.gpr[b]);
                if ea & 3 != 0 { return self.alignment(ea, w); }
                if let Ok(pa) = self.translate(bus, ea, Access::Load) {
                    self.gpr[d] = bus.read32(pa);
                    self.reserve = Some(pa);
                }
                2
            }
            150 => {
                let ea = self.base(a).wrapping_add(self.gpr[b]);
                if ea & 3 != 0 { return self.alignment(ea, w); }
                let Ok(pa) = self.translate(bus, ea, Access::Store) else { return 1 };
                let ok = self.reserve == Some(pa);
                if ok { bus.write32(pa, self.gpr[d]); }
                self.reserve = None;
                let so = (self.xer & XER_SO != 0) as u32;
                self.set_crf(0, ((ok as u32) << 1) | so);
                2
            }
            533 | 597 | 661 | 725 => self.string(bus, w, xo),
            534 | 790 => {
                let ea = self.base(a).wrapping_add(self.gpr[b]);
                if xo == 534 {
                    if let Ok(v) = self.load_mem::<4>(bus, ea) { self.gpr[d] = (v as u32).swap_bytes(); }
                } else if let Ok(v) = self.load_mem::<2>(bus, ea) {
                    self.gpr[d] = (v as u16).swap_bytes() as u32;
                }
                2
            }
            662 | 918 => {
                let ea = self.base(a).wrapping_add(self.gpr[b]);
                let _ = if xo == 662 {
                    self.store_mem::<4>(bus, ea, self.gpr[d].swap_bytes() as u64)
                } else {
                    self.store_mem::<2>(bus, ea, (self.gpr[d] as u16).swap_bytes() as u64)
                };
                2
            }
            23 | 55 | 87 | 119 | 279 | 311 | 343 | 375 => {
                let update = xo & 32 != 0;
                let ea = self.base(a).wrapping_add(self.gpr[b]);
                let v = match xo & !32 {
                    23 => self.load_mem::<4>(bus, ea),
                    87 => self.load_mem::<1>(bus, ea),
                    279 => self.load_mem::<2>(bus, ea),
                    _ => self.load_mem::<2>(bus, ea).map(|v| v as u16 as i16 as i64 as u64),
                };
                if let Ok(v) = v {
                    self.gpr[d] = v as u32;
                    if update { self.gpr[a] = ea; }
                }
                2
            }
            151 | 183 | 215 | 247 | 407 | 439 => {
                let update = xo & 32 != 0;
                let ea = self.base(a).wrapping_add(self.gpr[b]);
                let s = self.gpr[d] as u64;
                let r = match xo & !32 {
                    151 => self.store_mem::<4>(bus, ea, s),
                    215 => self.store_mem::<1>(bus, ea, s),
                    _ => self.store_mem::<2>(bus, ea, s),
                };
                if r.is_ok() && update { self.gpr[a] = ea; }
                2
            }
            535 | 567 | 599 | 631 | 663 | 695 | 727 | 759 | 983 => self.fp_load_store_x(bus, w, xo),
            310 | 438 => self.program(PROG_ILLEGAL), // eciwx / ecowx: no external control device
            _ => self.xo_arith(w),
        }
    }

    /// XO-form arithmetic (OE in bit 21 of the 10-bit extended opcode).
    fn xo_arith(&mut self, w: u32) -> u32 {
        let (d, a, b) = (rd(w), ra(w), rb(w));
        let oe = w & 0x400 != 0;
        let (x, y) = (self.gpr[a], self.gpr[b]);
        let (r, ca, ov, cycles) = match (w >> 1) & 0x1FF {
            266 => { let (r, _, ov) = Self::add3(x, y, 0); (r, None, ov, 1) }
            10 => { let (r, c, ov) = Self::add3(x, y, 0); (r, Some(c), ov, 1) }
            138 => { let (r, c, ov) = Self::add3(x, y, self.ca()); (r, Some(c), ov, 1) }
            234 => { let (r, c, ov) = Self::add3(x, u32::MAX, self.ca()); (r, Some(c), ov, 1) }
            202 => { let (r, c, ov) = Self::add3(x, 0, self.ca()); (r, Some(c), ov, 1) }
            40 => { let (r, _, ov) = Self::add3(!x, y, 1); (r, None, ov, 1) }
            8 => { let (r, c, ov) = Self::add3(!x, y, 1); (r, Some(c), ov, 1) }
            136 => { let (r, c, ov) = Self::add3(!x, y, self.ca()); (r, Some(c), ov, 1) }
            232 => { let (r, c, ov) = Self::add3(!x, u32::MAX, self.ca()); (r, Some(c), ov, 1) }
            200 => { let (r, c, ov) = Self::add3(!x, 0, self.ca()); (r, Some(c), ov, 1) }
            104 => (x.wrapping_neg(), None, x == 0x8000_0000, 1),
            235 => {
                let p = x as i32 as i64 * y as i32 as i64;
                (p as u32, None, p != p as i32 as i64, 4)
            }
            // Assumption: the result of an undefined division (divisor 0, or
            // 0x8000_0000 / -1) is 0; OE reports the overflow.
            491 => {
                let (sx, sy) = (x as i32, y as i32);
                if sy == 0 || (sx == i32::MIN && sy == -1) {
                    (0, None, true, 37)
                } else {
                    ((sx / sy) as u32, None, false, 37)
                }
            }
            459 => if y == 0 { (0, None, true, 37) } else { (x / y, None, false, 37) },
            _ => return self.program(PROG_ILLEGAL),
        };
        self.gpr[d] = r;
        if let Some(c) = ca { self.set_ca(c); }
        if oe { self.set_ov(ov); }
        if w & 1 != 0 { self.rc0(r); }
        cycles
    }

    fn mfspr(&mut self, w: u32) -> u32 {
        let spr = ((w >> 16) & 31) | (((w >> 11) & 31) << 5);
        if spr_privileged(spr) && !self.supervisor() { return 1; }
        let v = match spr {
            1 => self.xer,
            8 => self.lr,
            9 => self.ctr,
            18 => self.dsisr,
            19 => self.dar,
            22 => self.dec,
            25 => self.sdr1,
            26 => self.srr0,
            27 => self.srr1,
            272..=275 => self.sprg[(spr - 272) as usize],
            282 => self.ear,
            284 => self.tb as u32,
            285 => (self.tb >> 32) as u32,
            287 => self.pvr,
            528..=535 => self.ibat[((spr - 528) / 2) as usize][(spr & 1) as usize],
            536..=543 => self.dbat[((spr - 536) / 2) as usize][(spr & 1) as usize],
            976 => self.dmiss,
            977 => self.dcmp,
            978 => self.hash1,
            979 => self.hash2,
            980 => self.imiss,
            981 => self.icmp,
            982 => self.rpa,
            1008 => self.hid0,
            1009 => self.hid1,
            1010 => self.iabr,
            1013 => self.dabr,
            _ => return self.program(PROG_ILLEGAL),
        };
        self.gpr[rd(w)] = v;
        1
    }

    fn mtspr(&mut self, w: u32) -> u32 {
        let spr = ((w >> 16) & 31) | (((w >> 11) & 31) << 5);
        if spr_privileged(spr) && !self.supervisor() { return 1; }
        let v = self.gpr[rd(w)];
        match spr {
            1 => self.xer = v & 0xE000_007F,
            8 => self.lr = v,
            9 => self.ctr = v,
            18 => self.dsisr = v,
            19 => self.dar = v,
            22 => {
                // Writing a negative value requests the interrupt like a
                // decrement through zero would.
                if self.dec & 0x8000_0000 == 0 && v & 0x8000_0000 != 0 { self.dec_pending = true; }
                self.dec = v;
            }
            25 => self.sdr1 = v,
            26 => self.srr0 = v,
            27 => self.srr1 = v,
            272..=275 => self.sprg[(spr - 272) as usize] = v,
            282 => self.ear = v,
            // The time base is written through 284 / 285; measured: Model 3
            // boot ROMs also write it through the read numbers 268 / 269 and
            // treat a program exception there as fatal, so the 603 accepts
            // those too.
            268 | 284 => self.tb = (self.tb & !0xFFFF_FFFF) | v as u64,
            269 | 285 => self.tb = (self.tb & 0xFFFF_FFFF) | (v as u64) << 32,
            528..=535 => {
                self.ibat[((spr - 528) / 2) as usize][(spr & 1) as usize] = v;
                self.xlat.ifull = true;
            }
            536..=543 => {
                self.dbat[((spr - 536) / 2) as usize][(spr & 1) as usize] = v;
                self.xlat.dfull = true;
            }
            976 => self.dmiss = v,
            977 => self.dcmp = v,
            978 => self.hash1 = v,
            979 => self.hash2 = v,
            980 => self.imiss = v,
            981 => self.icmp = v,
            982 => self.rpa = v,
            1008 => self.hid0 = v,
            1009 => self.hid1 = v,
            1010 => self.iabr = v,
            1013 => self.dabr = v,
            287 => {} // PVR is read only
            _ => return self.program(PROG_ILLEGAL),
        }
        1
    }

    /// Alignment exception: DAR = the address, DSISR = the instruction's
    /// opcode bits and registers as the architecture lays them out.
    pub(crate) fn alignment(&mut self, ea: u32, w: u32) -> u32 {
        self.dar = ea;
        let x_form = w >> 26 == 31;
        let (op_hi, op_lo) = if x_form {
            ((w >> 1) & 3, (w >> 6) & 0x1F)
        } else {
            (0, ((w >> 26) & 0x1F) | (((w >> 26) & 0x20) >> 1))
        };
        self.dsisr = (op_hi << 15) | ((op_lo & 0x1F) << 10) | (((w >> 21) & 31) << 5) | ((w >> 16) & 31);
        self.exception(EXC_ALIGNMENT, self.cia, 0);
        1
    }

    fn load_store_d(&mut self, bus: &mut impl Bus, w: u32) -> u32 {
        let op = w >> 26;
        let (d, a) = (rd(w), ra(w));
        let ea = self.base(a).wrapping_add(simm(w));
        let update = op & 1 != 0 && op < 46;
        match op {
            46 => {
                // lmw: rD..r31.
                if ea & 3 != 0 { return self.alignment(ea, w); }
                let mut at = ea;
                for r in d..32 {
                    let Ok(v) = self.load_mem::<4>(bus, at) else { return 1 };
                    if r != a || r == 31 { self.gpr[r] = v as u32; }
                    at = at.wrapping_add(4);
                }
                (32 - d) as u32 + 1
            }
            47 => {
                if ea & 3 != 0 { return self.alignment(ea, w); }
                let mut at = ea;
                for r in d..32 {
                    if self.store_mem::<4>(bus, at, self.gpr[r] as u64).is_err() { return 1; }
                    at = at.wrapping_add(4);
                }
                (32 - d) as u32 + 1
            }
            32..=35 | 40..=43 => {
                let v = match op {
                    32 | 33 => self.load_mem::<4>(bus, ea),
                    34 | 35 => self.load_mem::<1>(bus, ea),
                    40 | 41 => self.load_mem::<2>(bus, ea),
                    _ => self.load_mem::<2>(bus, ea).map(|v| v as u16 as i16 as i64 as u64),
                };
                if let Ok(v) = v {
                    self.gpr[d] = v as u32;
                    if update { self.gpr[a] = ea; }
                }
                2
            }
            _ => {
                let s = self.gpr[d] as u64;
                let r = match op {
                    36 | 37 => self.store_mem::<4>(bus, ea, s),
                    38 | 39 => self.store_mem::<1>(bus, ea, s),
                    _ => self.store_mem::<2>(bus, ea, s),
                };
                if r.is_ok() && update { self.gpr[a] = ea; }
                2
            }
        }
    }

    /// lswi / lswx / stswi / stswx: bytes to / from consecutive registers
    /// from rD (wrapping 31 -> 0), most significant byte first.
    fn string(&mut self, bus: &mut impl Bus, w: u32, xo: u32) -> u32 {
        let (d, a, b) = (rd(w), ra(w), rb(w));
        let immediate = xo == 597 || xo == 725;
        let (ea, n) = if immediate {
            let nb = (w >> 11) & 31;
            (self.base(a), if nb == 0 { 32 } else { nb })
        } else {
            (self.base(a).wrapping_add(self.gpr[b]), self.xer & 0x7F)
        };
        let load = xo == 533 || xo == 597;
        let mut r = d;
        let mut at = ea;
        let mut i = 0;
        while i < n {
            let shift = 24 - 8 * (i % 4);
            if load {
                if i % 4 == 0 { self.gpr[r] = 0; }
                let Ok(v) = self.load_mem::<1>(bus, at) else { return 1 };
                self.gpr[r] |= (v as u32) << shift;
            } else if self.store_mem::<1>(bus, at, (self.gpr[r] >> shift) as u64 & 0xFF).is_err() {
                return 1;
            }
            at = at.wrapping_add(1);
            i += 1;
            if i % 4 == 0 { r = (r + 1) % 32; }
        }
        n.div_ceil(4) + 1
    }
}
