//! Guest block -> x86-64 code.
//!
//! Register conventions inside generated code (System V calling
//! convention for every helper):
//! - RBX = the `Ppc603`, R12 = the run context (`Ctx`), RBP = the jump
//!   table, R13 / R14 = the load / store fast-translation tables of the
//!   block's data-translation mode, R15 = the effective address kept across
//!   a helper call. All callee-saved.
//! - RAX, RCX, RDX, RSI, RDI, R8-R11 and every XMM register are scratch.
//!
//! Guest registers live in the `Ppc603` struct; every instruction reads
//! and writes them there, so a helper (the interpreter for one
//! instruction, a slow memory access) always sees exact state.
//!
//! Cycle accounting: `Ctx::cycles` holds the cycle count at the start of
//! the running block; every exit adds the cycles of the instructions it
//! completed, exactly as the interpreter's `execute` counts them.

use super::asm::*;
use super::{Ctx, Ppc603};
use crate::ppc::int::rot_mask;
use crate::ppc::{MSR_FP, MSR_PR, XER_CA};
use std::mem::offset_of;
use std::rc::Rc;

const GPR: i32 = offset_of!(Ppc603, gpr) as i32;
const FPR: i32 = offset_of!(Ppc603, fpr) as i32;
const CR: i32 = offset_of!(Ppc603, cr) as i32;
const XER: i32 = offset_of!(Ppc603, xer) as i32;
const LR: i32 = offset_of!(Ppc603, lr) as i32;
const CTR: i32 = offset_of!(Ppc603, ctr) as i32;
const PC: i32 = offset_of!(Ppc603, pc) as i32;
const MSR: i32 = offset_of!(Ppc603, msr) as i32;
const FPSCR: i32 = offset_of!(Ppc603, fpscr) as i32;
const SR: i32 = offset_of!(Ppc603, sr) as i32;
const DEC: i32 = offset_of!(Ppc603, dec) as i32;
const TB: i32 = offset_of!(Ppc603, tb) as i32;
const TB_FRAC: i32 = offset_of!(Ppc603, tb_frac) as i32;
const TB_PERIOD: i32 = offset_of!(Ppc603, tb_period) as i32;
const CYCLES: i32 = offset_of!(Ppc603, cycles) as i32;

pub(super) const CTX_CYCLES: i32 = offset_of!(Ctx, cycles) as i32;
pub(super) const CTX_DEADLINE: i32 = offset_of!(Ctx, deadline) as i32;
pub(super) const CTX_VAL: i32 = offset_of!(Ctx, val) as i32;
pub(super) const CTX_KEYS: i32 = offset_of!(Ctx, keys) as i32;
pub(super) const CTX_MODE: i32 = offset_of!(Ctx, mode) as i32;
pub(super) const CTX_SLOW: i32 = offset_of!(Ctx, slow) as i32;
pub(super) const CTX_SKIPPED: i32 = offset_of!(Ctx, skipped) as i32;
pub(super) const CTX_CPU: i32 = offset_of!(Ctx, cpu) as i32;
pub(super) const CTX_LTAB: i32 = offset_of!(Ctx, ltab) as i32;
pub(super) const CTX_STAB: i32 = offset_of!(Ctx, stab) as i32;
pub(super) const CTX_JTAB: i32 = offset_of!(Ctx, jtab) as i32;

/// Fallback flags (bits 24-31 of the helper's info word).
pub(super) const F_COMMIT: u32 = 1;
pub(super) const F_END: u32 = 2;

/// Addresses the generated code calls or jumps to.
pub(super) struct Env {
    pub exit: u64,
    pub h_interp: u64,
    /// Indexed by log2 of the size.
    pub h_load: [u64; 4],
    pub h_store: [u64; 4],
    /// Accesses through an I/O fast entry (physical address, no translation).
    pub h_io_load: [u64; 4],
    pub h_io_store: [u64; 4],
    pub h_fp: u64,
    pub h_stfs: u64,
    /// The CPU's time-base period the code was compiled for.
    pub tb_period: u32,
    pub lzcnt: bool,
    pub fma: bool,
}

pub(super) struct Out {
    pub code: Vec<u8>,
    /// Instructions compiled.
    pub n: u32,
    /// Cycles before the last instruction starts.
    pub last_start: u32,
}

#[derive(PartialEq, Eq, Clone, Copy)]
enum Flow {
    Next,
    End,
}

fn g(n: usize) -> M {
    m(RBX, GPR + 4 * n as i32)
}

fn f(n: usize) -> M {
    m(RBX, FPR + 8 * n as i32)
}

fn cpu(off: i32) -> M {
    m(RBX, off)
}

fn ctx(off: i32) -> M {
    m(R12, off)
}

fn rd(w: u32) -> usize {
    ((w >> 21) & 31) as usize
}

fn ra(w: u32) -> usize {
    ((w >> 16) & 31) as usize
}

fn rb(w: u32) -> usize {
    ((w >> 11) & 31) as usize
}

fn simm(w: u32) -> i32 {
    w as i16 as i32
}

/// Cycles `execute` returns for `w` when it takes no exception (the
/// interpreter's counts; a mismatch at run time only ends the block).
pub(super) fn cycles_of(w: u32) -> u32 {
    match w >> 26 {
        7 | 17 => 3,
        19 => {
            if (w >> 1) & 0x3FF == 50 {
                2
            } else {
                1
            }
        }
        31 => match (w >> 1) & 0x3FF {
            11 | 75 | 1014 => 4,
            20 | 150 => 2,
            597 | 725 => {
                let nb = (w >> 11) & 31;
                (if nb == 0 { 32 } else { nb }).div_ceil(4) + 1
            }
            533 | 661 => 2,
            534 | 790 | 662 | 918 => 2,
            23 | 55 | 87 | 119 | 279 | 311 | 343 | 375 | 151 | 183 | 215 | 247 | 407 | 439 => 2,
            535 | 567 | 599 | 631 | 663 | 695 | 727 | 759 | 983 => 2,
            xo => match xo & 0x1FF {
                235 => 4,
                491 | 459 => 37,
                _ => 1,
            },
        },
        46 | 47 => 33 - ((w >> 21) & 31),
        32..=55 => 2,
        59 => match (w >> 1) & 31 {
            18 => 18,
            24 | 25 => 2,
            _ => 1,
        },
        63 => match (w >> 1) & 31 {
            18 => 33,
            25 | 26 => 2,
            _ => 1,
        },
        _ => 1,
    }
}

// Locations for the loop analysis: GPRs (bits 0-31), CR bits (32-63),
// XER SO / OV / CA / the rest, CTR, LR.
const L_SO: u128 = 1 << 64;
const L_OV: u128 = 1 << 65;
const L_CA: u128 = 1 << 66;
const L_XREST: u128 = 1 << 67;
const L_CTR: u128 = 1 << 68;
const L_LR: u128 = 1 << 69;
const L_XER: u128 = L_SO | L_OV | L_CA | L_XREST;

fn l_gpr(r: usize) -> u128 {
    1 << r
}

fn l_crf(f: u32) -> u128 {
    0xF << (32 + 4 * f)
}

/// Locations an instruction reads and writes, for the instructions the
/// loop analysis knows (None: any other, including stores, time reads and
/// everything the interpreter runs).
fn effects(w: u32) -> Option<(u128, u128)> {
    let (d, a, b) = (rd(w), ra(w), rb(w));
    let base = if a == 0 { 0 } else { l_gpr(a) };
    let rc = if w & 1 != 0 { (L_SO, l_crf(0)) } else { (0, 0) };
    Some(match w >> 26 {
        7 => (l_gpr(a), l_gpr(d)),
        8 | 12 => (l_gpr(a), l_gpr(d) | L_CA),
        13 => (l_gpr(a) | L_SO, l_gpr(d) | L_CA | l_crf(0)),
        10 | 11 => (l_gpr(a) | L_SO, l_crf((w >> 23) & 7)),
        14 | 15 => (base, l_gpr(d)),
        21 => (l_gpr(d) | rc.0, l_gpr(a) | rc.1),
        23 => (l_gpr(d) | l_gpr(b) | rc.0, l_gpr(a) | rc.1),
        24..=27 => (l_gpr(d), l_gpr(a)),
        28 | 29 => (l_gpr(d) | L_SO, l_gpr(a) | l_crf(0)),
        32 | 34 | 40 | 42 => (base, l_gpr(d)),
        19 => match (w >> 1) & 0x3FF {
            0 => (l_crf((w >> 18) & 7), l_crf((w >> 23) & 7)),
            33 | 129 | 193 | 225 | 257 | 289 | 417 | 449 => {
                (1 << (32 + a) | 1 << (32 + b), 1 << (32 + d))
            }
            150 => (0, 0),
            _ => return None,
        },
        31 => match (w >> 1) & 0x3FF {
            0 | 32 => (l_gpr(a) | l_gpr(b) | L_SO, l_crf((w >> 23) & 7)),
            28 | 60 | 124 | 284 | 316 | 412 | 444 | 476 | 24 | 536 => {
                (l_gpr(d) | l_gpr(b) | rc.0, l_gpr(a) | rc.1)
            }
            26 | 922 | 954 => (l_gpr(d) | rc.0, l_gpr(a) | rc.1),
            824 => (l_gpr(d) | rc.0, l_gpr(a) | L_CA | rc.1),
            11 | 75 => (l_gpr(a) | l_gpr(b) | rc.0, l_gpr(d) | rc.1),
            19 => (0xFFFF_FFFF << 32, l_gpr(d)),
            23 | 87 | 279 | 343 | 534 | 790 => (base | l_gpr(b), l_gpr(d)),
            566 | 598 | 854 | 54 | 86 | 246 | 278 | 982 => (0, 0),
            339 | 467 => {
                let spr = ((w >> 16) & 31) | (((w >> 11) & 31) << 5);
                let loc = match spr {
                    1 => L_XER,
                    8 => L_LR,
                    9 => L_CTR,
                    _ => return None,
                };
                if (w >> 1) & 0x3FF == 339 {
                    (loc, l_gpr(d))
                } else {
                    (l_gpr(d), loc)
                }
            }
            xo if w & 0x400 == 0 => match xo & 0x1FF {
                266 | 40 | 235 | 491 | 459 => (l_gpr(a) | l_gpr(b) | rc.0, l_gpr(d) | rc.1),
                10 | 8 => (l_gpr(a) | l_gpr(b) | rc.0, l_gpr(d) | L_CA | rc.1),
                104 => (l_gpr(a) | rc.0, l_gpr(d) | rc.1),
                _ => return None,
            },
            _ => return None,
        },
        _ => return None,
    })
}

/// True when the block at `pc` is a loop back to its own start whose
/// iterations all leave the same state: only known register / load
/// instructions (no stores, no time reads, no interpreter fallbacks), a
/// final `bc` to `pc` that neither counts CTR nor links, and no location
/// written in the loop is read before its write in an iteration. Then,
/// with RAM unchanged (no stores; the board cannot write RAM before the
/// deadline), every iteration computes the same values and takes the
/// branch again.
fn idempotent_loop(pc: u32, words: &[u32]) -> bool {
    let (mut exposed, mut written) = (0u128, 0u128);
    for (i, &w) in words.iter().enumerate() {
        if w >> 26 == 16 {
            let (bo, bi) = ((w >> 21) & 31, (w >> 16) & 31);
            let d = (w & 0xFFFC) as i16 as i32 as u32;
            let target = if w & 2 != 0 {
                d
            } else {
                pc.wrapping_add(4 * i as u32).wrapping_add(d)
            };
            if target != pc || bo & 4 == 0 || w & 1 != 0 {
                return false;
            }
            if bo & 16 == 0 {
                exposed |= (1u128 << (32 + bi)) & !written;
            }
            return exposed & written == 0;
        }
        let Some((r, wr)) = effects(w) else {
            return false;
        };
        exposed |= r & !written;
        written |= wr;
    }
    false
}

/// The decrementer wait loop `mfdec rX; cmpwi crF, rX, imm; blt / bng
/// crF, self` (supervisor): returns rX. The decrementer only counts down,
/// so once the signed compare says "less than" ("not greater than") it
/// stays so until it would wrap past -2^31 (checked at run time); every
/// iteration takes the branch and leaves state that depends only on the
/// time of its `mfdec`.
fn dec_wait_loop(pc: u32, mode: u32, words: &[u32]) -> Option<usize> {
    let [w0, w1, w2, ..] = *words else {
        return None;
    };
    let spr = ((w0 >> 16) & 31) | (((w0 >> 11) & 31) << 5);
    if mode & MSR_PR != 0 || w0 >> 26 != 31 || (w0 >> 1) & 0x3FF != 339 || spr != 22 {
        return None;
    }
    let x = rd(w0);
    let crf = (w1 >> 23) & 7;
    if w1 >> 26 != 11 || ra(w1) != x {
        return None;
    }
    let (bo, bi) = ((w2 >> 21) & 31, (w2 >> 16) & 31);
    let d = (w2 & 0xFFFC) as i16 as i32 as u32;
    let target = if w2 & 2 != 0 {
        d
    } else {
        pc.wrapping_add(8).wrapping_add(d)
    };
    let monotone = (bo & !1 == 12 && bi == 4 * crf) || (bo & !1 == 4 && bi == 4 * crf + 1);
    (w2 >> 26 == 16 && w2 & 1 == 0 && target == pc && monotone).then_some(x)
}

/// How the interpreter fallback must treat `w`: commit the timers first
/// (it reads or writes them) and / or end the block after it.
fn fallback_flags(w: u32) -> u32 {
    let spr = ((w >> 16) & 31) | (((w >> 11) & 31) << 5);
    match w >> 26 {
        17 => F_END,
        19 if (w >> 1) & 0x3FF == 50 => F_END,
        31 => match (w >> 1) & 0x3FF {
            146 | 210 | 242 | 306 | 978 | 1010 => F_END,
            371 => F_COMMIT,
            339 if matches!(spr, 22 | 284 | 285) => F_COMMIT,
            467 if spr == 22 => F_COMMIT | F_END,
            467 if matches!(spr, 268 | 269 | 284 | 285) => F_COMMIT,
            467 if (528..=543).contains(&spr) => F_END,
            _ => 0,
        },
        _ => 0,
    }
}

type Cold<'a> = Box<dyn FnOnce(&mut E<'a>) + 'a>;
type Wb<'a> = Rc<dyn Fn(&mut E<'a>) + 'a>;

struct E<'a> {
    a: Asm,
    env: &'a Env,
    mode: u32,
    /// The block's PC and code start.
    start: u32,
    top: Label,
    /// The block is a self-loop whose iterations all leave the same state
    /// (see `idempotent_loop`).
    idem: bool,
    /// A decrementer wait loop on this GPR (see `dec_wait_loop`).
    dec_wait: Option<usize>,
    cia: u32,
    prefix: u32,
    cyc: u32,
    cold: Vec<Cold<'a>>,
}

pub(super) fn compile(
    env: &Env,
    base: u64,
    pc: u32,
    mode: u32,
    words: &[u32],
    counter: Option<u64>,
) -> Out {
    let mut a = Asm::new(base);
    let top = a.label();
    a.bind(top);
    if let Some(c) = counter {
        a.mov_ri64(RAX, c);
        a.alu_i(true, Alu::Add, m(RAX, 0), 1);
    }
    let idem = idempotent_loop(pc, words);
    if idem {
        a.mov_mi(false, m(R12, CTX_SLOW), 0);
    }
    let dec_wait = if idem {
        None
    } else {
        dec_wait_loop(pc, mode, words)
    };
    let mut e = E {
        a,
        env,
        mode,
        start: pc,
        top,
        idem,
        dec_wait,
        cia: pc,
        prefix: 0,
        cyc: 0,
        cold: Vec::new(),
    };
    let mut prefix = 0;
    let mut last_start = 0;
    let mut n = 0;
    let mut flow = Flow::Next;
    for (i, &w) in words.iter().enumerate() {
        e.cia = pc.wrapping_add(4 * i as u32);
        e.prefix = prefix;
        e.cyc = cycles_of(w);
        last_start = prefix;
        flow = e.insn(w);
        prefix += e.cyc;
        n += 1;
        if flow == Flow::End {
            break;
        }
    }
    if flow == Flow::Next {
        e.exit_static(pc.wrapping_add(4 * n), prefix);
    }
    while !e.cold.is_empty() {
        for c in std::mem::take(&mut e.cold) {
            c(&mut e);
        }
    }
    let ok = e.a.finish();
    debug_assert!(ok);
    Out {
        code: e.a.buf,
        n,
        last_start,
    }
}

impl<'a> E<'a> {
    /// Cold code emitted after the block, in this instruction's context.
    fn defer(&mut self, c: impl FnOnce(&mut E<'a>) + 'a) {
        let (cia, prefix, cyc) = (self.cia, self.prefix, self.cyc);
        self.cold.push(Box::new(move |e: &mut E<'a>| {
            e.cia = cia;
            e.prefix = prefix;
            e.cyc = cyc;
            c(e)
        }));
    }

    fn supervisor(&self) -> bool {
        self.mode & MSR_PR == 0
    }

    fn info(&self, fault: u32) -> u32 {
        self.prefix | fault << 16 | self.cyc << 24
    }

    // ---- exits ---------------------------------------------------------------

    /// Continues with the block at `pc` (through the dispatcher).
    /// Only from the block's last instruction (its start = the block's
    /// `last_start`). A branch back to this block's start re-runs it
    /// directly when it still fits before the deadline (nothing the block
    /// depends on can change without leaving it); any other target goes
    /// through a copy of the dispatcher (one indirect jump per exit
    /// predicts far better than one shared jump).
    fn exit_static(&mut self, pc: u32, cycles: u32) {
        self.a.mov_mi(false, cpu(PC), pc);
        self.a.alu_i(true, Alu::Add, ctx(CTX_CYCLES), cycles as i32);
        if pc == self.start && self.idem {
            // Every further iteration would leave exactly this state (no
            // stores, all loads from RAM that nothing can change before the
            // deadline, nothing read that the loop writes): skip the ones
            // that start before the deadline, then leave.
            let normal = self.a.label();
            let total = cycles as i32;
            self.a.alu_i(false, Alu::Cmp, ctx(CTX_SLOW), 0);
            self.a.jcc(Cc::Ne, normal);
            // k = #{i >= 0 : cycles + i * total + last_start < deadline}
            self.a.mov_rm(true, RAX, ctx(CTX_DEADLINE));
            self.a.alu_rm(true, Alu::Sub, RAX, ctx(CTX_CYCLES));
            self.a.alu_i(true, Alu::Sub, RAX, self.prefix as i32 + 1);
            self.a.jcc(Cc::L, normal);
            self.a.mov_ri_keep_flags(RDX, 0);
            self.a.mov_ri_keep_flags(RCX, total as u32);
            self.a.div64(RCX);
            self.a.alu_i(true, Alu::Add, RAX, 1);
            self.a.imul_rm64(RAX, RCX);
            self.a.alu_mr(true, Alu::Add, ctx(CTX_CYCLES), RAX);
            self.a.alu_mr(true, Alu::Add, ctx(CTX_SKIPPED), RAX);
            self.a.jmp_abs(self.env.exit);
            self.a.bind(normal);
        }
        if pc == self.start
            && let Some(x) = self.dec_wait
        {
            // Skip all but the last iteration that starts before the
            // deadline (far from the -2^31 wrap); that one then runs.
            let normal = self.a.label();
            self.a.alu_i(false, Alu::Cmp, g(x), -0x4000_0000);
            self.a.jcc(Cc::L, normal);
            self.a.mov_rm(true, RAX, ctx(CTX_DEADLINE));
            self.a.alu_rm(true, Alu::Sub, RAX, ctx(CTX_CYCLES));
            self.a.alu_i(true, Alu::Sub, RAX, self.prefix as i32 + 1);
            self.a.jcc(Cc::L, normal);
            self.a.mov_ri_keep_flags(RDX, 0);
            self.a.mov_ri_keep_flags(RCX, cycles);
            self.a.div64(RCX);
            self.a.imul_rm64(RAX, RCX);
            self.a.alu_mr(true, Alu::Add, ctx(CTX_CYCLES), RAX);
            self.a.alu_mr(true, Alu::Add, ctx(CTX_SKIPPED), RAX);
            self.a.bind(normal);
        }
        if pc == self.start {
            self.a.mov_rm(true, RDX, ctx(CTX_CYCLES));
            if self.prefix != 0 {
                self.a.alu_i(true, Alu::Add, RDX, self.prefix as i32);
            }
            self.a.alu_rm(true, Alu::Cmp, RDX, ctx(CTX_DEADLINE));
            self.a.jcc(Cc::B, self.top);
            self.a.jmp_abs(self.env.exit);
            return;
        }
        self.a.lea(true, RCX, m(RBP, (super::jidx(pc) * 32) as i32));
        self.a.alu_i(false, Alu::Cmp, m(RCX, 0), pc as i32);
        self.dispatch_tail();
    }

    /// Continues at the address in `r`.
    fn exit_dyn(&mut self, r: R, cycles: u32) {
        self.a.mov_mr(false, cpu(PC), r);
        self.a.alu_i(true, Alu::Add, ctx(CTX_CYCLES), cycles as i32);
        self.a.mov_rr(false, RAX, r);
        self.a.mov_rr(false, RCX, r);
        self.a.shift_i(false, Sh::Shr, RCX, 2);
        self.a
            .alu_i(false, Alu::And, RCX, (super::JT_SIZE - 1) as i32);
        self.a.shift_i(false, Sh::Shl, RCX, 5);
        self.a.alu_rr(true, Alu::Add, RCX, RBP);
        self.a.alu_rm(false, Alu::Cmp, RAX, m(RCX, 0));
        self.dispatch_tail();
    }

    /// The dispatcher after the PC compare (flags) on entry RCX: key and
    /// deadline checks, then the jump.
    fn dispatch_tail(&mut self) {
        let exit = self.env.exit;
        self.a.jcc_abs(Cc::Ne, exit);
        self.a.mov_rm(false, RDX, m(RCX, 4));
        self.a.mov_rm(true, RDX, mi(R12, RDX, 3, CTX_KEYS));
        self.a.alu_rm(true, Alu::Or, RDX, ctx(CTX_MODE));
        self.a.alu_rm(true, Alu::Cmp, RDX, m(RCX, 8));
        self.a.jcc_abs(Cc::Ne, exit);
        self.a.mov_rm(true, RDX, ctx(CTX_CYCLES));
        self.a.alu_rm(true, Alu::Add, RDX, m(RCX, 16));
        self.a.alu_rm(true, Alu::Cmp, RDX, ctx(CTX_DEADLINE));
        self.a.jcc_abs(Cc::Ae, exit);
        self.a.jmp_rm(m(RCX, 24));
    }

    /// Returns to the run loop with the next instruction at `pc`.
    fn exit_rust(&mut self, pc: u32, cycles: u32) {
        self.a.mov_mi(false, cpu(PC), pc);
        self.a.alu_i(true, Alu::Add, ctx(CTX_CYCLES), cycles as i32);
        self.a.jmp_abs(self.env.exit);
    }

    /// After this instruction: back to the run loop.
    fn exit_after(&mut self) {
        let (pc, c) = (self.cia.wrapping_add(4), self.prefix + self.cyc);
        self.exit_rust(pc, c);
    }

    // ---- the interpreter fallback ------------------------------------------

    fn fallback(&mut self, w: u32) -> Flow {
        let flags = fallback_flags(w);
        self.a.mov_rr(true, RDI, R12);
        self.a.mov_ri_keep_flags(RSI, w);
        self.a.mov_ri_keep_flags(RDX, self.cia);
        self.a
            .mov_ri_keep_flags(RCX, self.prefix | self.cyc << 16 | flags << 24);
        self.a.call_abs(self.env.h_interp);
        self.a.test_rr(false, RAX, RAX);
        self.a.jcc_abs(Cc::Ne, self.env.exit);
        if flags & F_END != 0 {
            // The helper always leaves for these; never reached.
            self.exit_after();
            return Flow::End;
        }
        Flow::Next
    }

    // ---- condition register / XER helpers -------------------------------------

    /// CR field `fld` from the flags of a compare: 8 / 4 / 2 by `lt` / `gt`,
    /// plus XER[SO].
    fn crf_from_flags(&mut self, fld: u32, signed: bool) {
        let (gt, lt) = if signed {
            (Cc::G, Cc::L)
        } else {
            (Cc::A, Cc::B)
        };
        self.a.mov_ri_keep_flags(RCX, 2);
        self.a.mov_ri_keep_flags(RDX, 4);
        self.a.cmov(false, gt, RCX, RDX);
        self.a.mov_ri_keep_flags(RDX, 8);
        self.a.cmov(false, lt, RCX, RDX);
        self.a.mov_rm(false, RDX, cpu(XER));
        self.a.shift_i(false, Sh::Shr, RDX, 31);
        self.a.alu_rr(false, Alu::Or, RCX, RDX);
        self.set_crf_rcx(fld);
    }

    /// CR field `fld` = the 4-bit value in ECX.
    fn set_crf_rcx(&mut self, fld: u32) {
        let sh = 28 - 4 * fld;
        self.a.shift_i(false, Sh::Shl, RCX, sh as u8);
        self.a
            .alu_i(false, Alu::And, cpu(CR), !(0xFu32 << sh) as i32);
        self.a.alu_mr(false, Alu::Or, cpu(CR), RCX);
    }

    /// CR0 from the result in `r` (Rc = 1).
    fn rc0(&mut self, r: R) {
        self.a.test_rr(false, r, r);
        self.crf_from_flags(0, true);
    }

    /// XER[CA] = the carry flag (`inv`: its complement).
    fn ca_from_cf(&mut self, inv: bool) {
        self.a.setcc(if inv { Cc::Ae } else { Cc::B }, RCX);
        self.a.movzx8(RCX, RCX);
        self.a.shift_i(false, Sh::Shl, RCX, 29);
        self.a.alu_i(false, Alu::And, cpu(XER), !XER_CA as i32);
        self.a.alu_mr(false, Alu::Or, cpu(XER), RCX);
    }

    /// CF = XER[CA] (`inv`: its complement).
    fn cf_from_ca(&mut self, inv: bool) {
        self.a.bt_i(cpu(XER), 29);
        if inv {
            self.a.cmc();
        }
    }

    // ---- decode --------------------------------------------------------------

    fn insn(&mut self, w: u32) -> Flow {
        let (d, a) = (rd(w), ra(w));
        match w >> 26 {
            3 => self.trap(w, None),
            7 => {
                self.a.imul_rmi(RAX, g(a), simm(w));
                self.a.mov_mr(false, g(d), RAX);
            }
            8 => {
                self.a.mov_ri_keep_flags(RAX, simm(w) as u32);
                self.a.alu_rm(false, Alu::Sub, RAX, g(a));
                self.a.mov_mr(false, g(d), RAX);
                self.ca_from_cf(true);
            }
            10 | 11 => {
                self.a.mov_rm(false, RAX, g(a));
                let imm = if w >> 26 == 10 {
                    (w & 0xFFFF) as i32
                } else {
                    simm(w)
                };
                self.a.alu_i(false, Alu::Cmp, RAX, imm);
                self.crf_from_flags((w >> 23) & 7, w >> 26 == 11);
            }
            12 | 13 => {
                self.a.mov_rm(false, RAX, g(a));
                self.a.alu_i(false, Alu::Add, RAX, simm(w));
                self.a.mov_mr(false, g(d), RAX);
                self.ca_from_cf(false);
                if w >> 26 == 13 {
                    self.rc0(RAX);
                }
            }
            14 | 15 => {
                let v = if w >> 26 == 14 {
                    simm(w) as u32
                } else {
                    w << 16
                };
                if a == 0 {
                    self.a.mov_mi(false, g(d), v);
                } else {
                    self.a.mov_rm(false, RAX, g(a));
                    if v != 0 {
                        self.a.alu_i(false, Alu::Add, RAX, v as i32);
                    }
                    self.a.mov_mr(false, g(d), RAX);
                }
            }
            16 => return self.bc(w),
            18 => {
                let disp = (((w & 0x03FF_FFFC) << 6) as i32 >> 6) as u32;
                let target = if w & 2 != 0 {
                    disp
                } else {
                    self.cia.wrapping_add(disp)
                };
                if w & 1 != 0 {
                    self.a.mov_mi(false, cpu(LR), self.cia.wrapping_add(4));
                }
                self.exit_static(target, self.prefix + self.cyc);
                return Flow::End;
            }
            19 => return self.op19(w),
            20 | 21 | 23 => {
                let s = d;
                let m_ = rot_mask((w >> 6) & 31, (w >> 1) & 31);
                self.a.mov_rm(false, RAX, g(s));
                if w >> 26 == 23 {
                    self.a.mov_rm(false, RCX, g(rb(w)));
                    self.a.shift_cl(false, Sh::Rol, RAX);
                } else {
                    self.a.shift_i(false, Sh::Rol, RAX, ((w >> 11) & 31) as u8);
                }
                if m_ != u32::MAX {
                    self.a.alu_i(false, Alu::And, RAX, m_ as i32);
                }
                if w >> 26 == 20 && m_ != u32::MAX {
                    self.a.mov_rm(false, RCX, g(a));
                    self.a.alu_i(false, Alu::And, RCX, !m_ as i32);
                    self.a.alu_rr(false, Alu::Or, RAX, RCX);
                }
                self.a.mov_mr(false, g(a), RAX);
                if w & 1 != 0 {
                    self.rc0(RAX);
                }
            }
            24..=29 => {
                let s = d;
                let op = w >> 26;
                let imm = if op & 1 == 0 {
                    w & 0xFFFF
                } else {
                    (w & 0xFFFF) << 16
                };
                let alu = match op {
                    24 | 25 => Alu::Or,
                    26 | 27 => Alu::Xor,
                    _ => Alu::And,
                };
                if s == a && imm == 0 && alu != Alu::And {
                    // nop
                } else {
                    self.a.mov_rm(false, RAX, g(s));
                    self.a.alu_i(false, alu, RAX, imm as i32);
                    self.a.mov_mr(false, g(a), RAX);
                    if alu == Alu::And {
                        self.rc0(RAX);
                    }
                }
            }
            31 => return self.op31(w),
            32..=45 => self.load_store_d(w),
            46 | 47 => self.lmw_stmw(w),
            48..=55 if self.mode & MSR_FP != 0 => self.fp_load_store(w),
            59 | 63 if self.mode & MSR_FP != 0 => return self.fp_op(w),
            _ => return self.fallback(w),
        }
        Flow::Next
    }

    // ---- branches --------------------------------------------------------------

    /// Emits the CTR / CR tests of BO / BI: falls through when the branch
    /// is taken, jumps to the returned label when it is not.
    fn branch_tests(&mut self, bo: u32, bi: u32, use_ctr: bool) -> Label {
        let not_taken = self.a.label();
        if use_ctr && bo & 4 == 0 {
            self.a.alu_i(false, Alu::Sub, cpu(CTR), 1);
            self.a
                .jcc(if bo & 2 != 0 { Cc::Ne } else { Cc::E }, not_taken);
        }
        if bo & 16 == 0 {
            self.a.test_i(cpu(CR), 0x8000_0000 >> bi);
            self.a
                .jcc(if bo & 8 != 0 { Cc::E } else { Cc::Ne }, not_taken);
        }
        not_taken
    }

    fn bc(&mut self, w: u32) -> Flow {
        let (bo, bi) = ((w >> 21) & 31, (w >> 16) & 31);
        let d = (w & 0xFFFC) as i16 as i32 as u32;
        let target = if w & 2 != 0 {
            d
        } else {
            self.cia.wrapping_add(d)
        };
        let total = self.prefix + self.cyc;
        if w & 1 != 0 {
            self.a.mov_mi(false, cpu(LR), self.cia.wrapping_add(4));
        }
        let nt = self.branch_tests(bo, bi, true);
        self.exit_static(target, total);
        self.a.bind(nt);
        self.exit_static(self.cia.wrapping_add(4), total);
        Flow::End
    }

    fn op19(&mut self, w: u32) -> Flow {
        let (d, a, b) = ((w >> 21) & 31, (w >> 16) & 31, (w >> 11) & 31);
        let xo = (w >> 1) & 0x3FF;
        match xo {
            0 => {
                let (s, t) = ((w >> 18) & 7, (w >> 23) & 7);
                self.a.mov_rm(false, RCX, cpu(CR));
                self.a.shift_i(false, Sh::Shr, RCX, (28 - 4 * s) as u8);
                self.a.alu_i(false, Alu::And, RCX, 0xF);
                self.set_crf_rcx(t);
            }
            16 | 528 => {
                let total = self.prefix + self.cyc;
                self.a
                    .mov_rm(false, RSI, cpu(if xo == 16 { LR } else { CTR }));
                self.a.alu_i(false, Alu::And, RSI, !3);
                if w & 1 != 0 {
                    self.a.mov_mi(false, cpu(LR), self.cia.wrapping_add(4));
                }
                let nt = self.branch_tests(d, a, xo == 16);
                self.exit_dyn(RSI, total);
                self.a.bind(nt);
                self.exit_static(self.cia.wrapping_add(4), total);
                return Flow::End;
            }
            33 | 129 | 193 | 225 | 257 | 289 | 417 | 449 => {
                self.a.mov_rm(false, RAX, cpu(CR));
                self.a.mov_rr(false, RCX, RAX);
                self.a.shift_i(false, Sh::Shr, RCX, (31 - a) as u8);
                self.a.mov_rr(false, RDX, RAX);
                self.a.shift_i(false, Sh::Shr, RDX, (31 - b) as u8);
                match xo {
                    33 => {
                        self.a.alu_rr(false, Alu::Or, RCX, RDX);
                        self.a.not(false, RCX);
                    }
                    129 => {
                        self.a.not(false, RDX);
                        self.a.alu_rr(false, Alu::And, RCX, RDX);
                    }
                    193 => self.a.alu_rr(false, Alu::Xor, RCX, RDX),
                    225 => {
                        self.a.alu_rr(false, Alu::And, RCX, RDX);
                        self.a.not(false, RCX);
                    }
                    257 => self.a.alu_rr(false, Alu::And, RCX, RDX),
                    289 => {
                        self.a.alu_rr(false, Alu::Xor, RCX, RDX);
                        self.a.not(false, RCX);
                    }
                    417 => {
                        self.a.not(false, RDX);
                        self.a.alu_rr(false, Alu::Or, RCX, RDX);
                    }
                    _ => self.a.alu_rr(false, Alu::Or, RCX, RDX),
                }
                self.a.alu_i(false, Alu::And, RCX, 1);
                self.a.shift_i(false, Sh::Shl, RCX, (31 - d) as u8);
                self.a
                    .alu_i(false, Alu::And, RAX, !(1u32 << (31 - d)) as i32);
                self.a.alu_rr(false, Alu::Or, RAX, RCX);
                self.a.mov_mr(false, cpu(CR), RAX);
            }
            150 => {} // isync
            _ => return self.fallback(w),
        }
        Flow::Next
    }

    // ---- opcode 31 -----------------------------------------------------------------

    fn op31(&mut self, w: u32) -> Flow {
        let (d, a, b) = (rd(w), ra(w), rb(w));
        let rc = w & 1 != 0;
        let xo = (w >> 1) & 0x3FF;
        let sup = self.supervisor();
        match xo {
            0 | 32 => {
                self.a.mov_rm(false, RAX, g(a));
                self.a.alu_rm(false, Alu::Cmp, RAX, g(b));
                self.crf_from_flags((w >> 23) & 7, xo == 0);
            }
            4 => self.trap(w, Some(b)),
            11 | 75 => {
                self.a.mov_rm(false, RAX, g(a));
                if xo == 11 {
                    self.a.mul(g(b));
                } else {
                    self.a.imul1(g(b));
                }
                self.a.mov_mr(false, g(d), RDX);
                if rc {
                    self.rc0(RDX);
                }
            }
            19 => {
                self.a.mov_rm(false, RAX, cpu(CR));
                self.a.mov_mr(false, g(d), RAX);
            }
            144 => {
                let crm = (w >> 12) & 0xFF;
                let mut mask = 0u32;
                for i in 0..8 {
                    if crm & (0x80 >> i) != 0 {
                        mask |= 0xF000_0000 >> (4 * i);
                    }
                }
                self.a.mov_rm(false, RAX, g(d));
                if mask != u32::MAX {
                    self.a.alu_i(false, Alu::And, RAX, mask as i32);
                    self.a.mov_rm(false, RCX, cpu(CR));
                    self.a.alu_i(false, Alu::And, RCX, !mask as i32);
                    self.a.alu_rr(false, Alu::Or, RAX, RCX);
                }
                self.a.mov_mr(false, cpu(CR), RAX);
            }
            24 | 536 => {
                self.a.mov_rm(false, RCX, g(b));
                self.a.mov_rm(false, RAX, g(d));
                self.a
                    .shift_cl(false, if xo == 24 { Sh::Shl } else { Sh::Shr }, RAX);
                self.a.mov_ri_keep_flags(RDX, 0);
                self.a.test_i(RCX, 32);
                self.a.cmov(false, Cc::Ne, RAX, RDX);
                self.logic_out(a, rc);
            }
            824 => {
                let n = (w >> 11) & 31;
                self.a.mov_rm(false, RAX, g(d));
                self.a.mov_rr(false, RCX, RAX);
                self.a.shift_i(false, Sh::Sar, RAX, n as u8);
                self.a.mov_mr(false, g(a), RAX);
                if n == 0 {
                    self.a.alu_i(false, Alu::And, cpu(XER), !XER_CA as i32);
                } else {
                    // CA = negative and ones shifted out.
                    self.a.mov_rr(false, RDX, RCX);
                    self.a.alu_i(false, Alu::And, RDX, ((1u32 << n) - 1) as i32);
                    self.a.setcc(Cc::Ne, RDX);
                    self.a.shift_i(false, Sh::Shr, RCX, 31);
                    self.a.alu_rr(false, Alu::And, RCX, RDX);
                    self.a.alu_i(false, Alu::And, RCX, 1);
                    self.a.shift_i(false, Sh::Shl, RCX, 29);
                    self.a.alu_i(false, Alu::And, cpu(XER), !XER_CA as i32);
                    self.a.alu_mr(false, Alu::Or, cpu(XER), RCX);
                }
                if rc {
                    self.rc0(RAX);
                }
            }
            26 => {
                if self.env.lzcnt {
                    self.a.lzcnt(RAX, g(d));
                } else {
                    let zero = self.a.label();
                    let done = self.a.label();
                    self.a.mov_rm(false, RCX, g(d));
                    self.a.test_rr(false, RCX, RCX);
                    self.a.jcc(Cc::E, zero);
                    self.a.bsr(RCX, RCX);
                    self.a.mov_ri_keep_flags(RAX, 31);
                    self.a.alu_rr(false, Alu::Sub, RAX, RCX);
                    self.a.jmp(done);
                    self.a.bind(zero);
                    self.a.mov_ri_keep_flags(RAX, 32);
                    self.a.bind(done);
                }
                self.logic_out(a, rc);
            }
            28 | 60 | 124 | 284 | 316 | 412 | 444 | 476 => {
                self.a.mov_rm(false, RAX, g(d));
                self.a.mov_rm(false, RCX, g(b));
                match xo {
                    28 => self.a.alu_rr(false, Alu::And, RAX, RCX),
                    60 => {
                        self.a.not(false, RCX);
                        self.a.alu_rr(false, Alu::And, RAX, RCX);
                    }
                    124 => {
                        self.a.alu_rr(false, Alu::Or, RAX, RCX);
                        self.a.not(false, RAX);
                    }
                    284 => {
                        self.a.alu_rr(false, Alu::Xor, RAX, RCX);
                        self.a.not(false, RAX);
                    }
                    316 => self.a.alu_rr(false, Alu::Xor, RAX, RCX),
                    412 => {
                        self.a.not(false, RCX);
                        self.a.alu_rr(false, Alu::Or, RAX, RCX);
                    }
                    444 => self.a.alu_rr(false, Alu::Or, RAX, RCX),
                    _ => {
                        self.a.alu_rr(false, Alu::And, RAX, RCX);
                        self.a.not(false, RAX);
                    }
                }
                self.logic_out(a, rc);
            }
            922 => {
                self.a.movsx16(RAX, g(d));
                self.logic_out(a, rc);
            }
            954 => {
                self.a.movsx8(RAX, g(d));
                self.logic_out(a, rc);
            }
            83 if sup => {
                self.a.mov_rm(false, RAX, cpu(MSR));
                self.a.mov_mr(false, g(d), RAX);
            }
            371 | 339
                if matches!(((w >> 16) & 31) | (((w >> 11) & 31) << 5), 268 | 269)
                    || (xo == 339
                        && sup
                        && matches!(
                            ((w >> 16) & 31) | (((w >> 11) & 31) << 5),
                            22 | 284 | 285
                        )) =>
            {
                // Time base / decrementer as of this instruction's start.
                let spr = ((w >> 16) & 31) | (((w >> 11) & 31) << 5);
                if xo == 339 && matches!(spr, 268 | 269) {
                    // mfspr with the mftb numbers: not an mfspr SPR.
                    return self.fallback(w);
                }
                self.time_ticks();
                match spr {
                    22 => {
                        self.a.mov_rm(false, RCX, cpu(DEC));
                        self.a.alu_rr(false, Alu::Sub, RCX, RAX);
                        self.a.mov_mr(false, g(d), RCX);
                    }
                    268 | 284 => {
                        self.a.alu_rm(true, Alu::Add, RAX, cpu(TB));
                        self.a.mov_mr(false, g(d), RAX);
                    }
                    _ => {
                        self.a.alu_rm(true, Alu::Add, RAX, cpu(TB));
                        self.a.shift_i(true, Sh::Shr, RAX, 32);
                        self.a.mov_mr(false, g(d), RAX);
                    }
                }
            }
            339 => {
                let spr = ((w >> 16) & 31) | (((w >> 11) & 31) << 5);
                let Some(off) = spr_field(spr, sup) else {
                    return self.fallback(w);
                };
                self.a.mov_rm(false, RAX, cpu(off));
                self.a.mov_mr(false, g(d), RAX);
            }
            467 => {
                let spr = ((w >> 16) & 31) | (((w >> 11) & 31) << 5);
                let Some(off) = spr_field(spr, sup) else {
                    return self.fallback(w);
                };
                self.a.mov_rm(false, RAX, g(d));
                if spr == 1 {
                    self.a.alu_i(false, Alu::And, RAX, 0xE000_007Fu32 as i32);
                }
                self.a.mov_mr(false, cpu(off), RAX);
            }
            595 if sup => {
                self.a
                    .mov_rm(false, RAX, cpu(SR + 4 * ((w >> 16) & 15) as i32));
                self.a.mov_mr(false, g(d), RAX);
            }
            659 if sup => {
                self.a.mov_rm(false, RCX, g(b));
                self.a.shift_i(false, Sh::Shr, RCX, 28);
                self.a.mov_rm(false, RAX, mi(RBX, RCX, 2, SR));
                self.a.mov_mr(false, g(d), RAX);
            }
            566 | 598 | 854 | 54 | 86 | 246 | 278 | 982 => {}
            470 if sup => {}
            23 | 55 | 87 | 119 | 279 | 311 | 343 | 375 => {
                self.ea_x(a, b);
                let update = xo & 32 != 0;
                let (n, signed) = match xo & !32 {
                    23 => (4, false),
                    87 => (1, false),
                    279 => (2, false),
                    _ => (2, true),
                };
                self.load_int(n, signed, false, d, update.then_some(a));
            }
            534 | 790 => {
                self.ea_x(a, b);
                self.load_int(if xo == 534 { 4 } else { 2 }, false, true, d, None);
            }
            151 | 183 | 215 | 247 | 407 | 439 => {
                self.ea_x(a, b);
                let n = match xo & !32 {
                    151 => 4,
                    215 => 1,
                    _ => 2,
                };
                self.store_int(n, false, d, (xo & 32 != 0).then_some(a));
            }
            662 | 918 => {
                self.ea_x(a, b);
                self.store_int(if xo == 662 { 4 } else { 2 }, true, d, None);
            }
            535 | 567 | 599 | 631 | 663 | 695 | 727 | 759 if self.mode & MSR_FP != 0 => {
                self.fp_load_store(w)
            }
            _ if w & 0x400 == 0
                && matches!(
                    (w >> 1) & 0x1FF,
                    266 | 10 | 138 | 234 | 202 | 40 | 8 | 136 | 232 | 200 | 104 | 235 | 491 | 459
                ) =>
            {
                self.xo_arith(w)
            }
            _ => return self.fallback(w),
        }
        Flow::Next
    }

    /// RAX = time-base ticks between the last commit and this instruction's
    /// start (what `advance_timers` would add by then).
    fn time_ticks(&mut self) {
        self.a.mov_rm(true, RAX, ctx(CTX_CYCLES));
        if self.prefix != 0 {
            self.a.alu_i(true, Alu::Add, RAX, self.prefix as i32);
        }
        self.a.alu_rm(true, Alu::Sub, RAX, cpu(CYCLES));
        self.a.mov_rm(false, RCX, cpu(TB_FRAC));
        self.a.alu_rr(true, Alu::Add, RAX, RCX);
        if self.env.tb_period.is_power_of_two() {
            self.a.shift_i(
                true,
                Sh::Shr,
                RAX,
                self.env.tb_period.trailing_zeros() as u8,
            );
        } else {
            self.a.mov_ri_keep_flags(RDX, 0);
            self.a.mov_rm(false, RCX, cpu(TB_PERIOD));
            self.a.div64(RCX);
        }
    }

    /// twi / tw: the TO conditions compared natively; a trap goes to the
    /// interpreter (which takes the program exception).
    fn trap(&mut self, w: u32, b: Option<usize>) {
        let to = (w >> 21) & 31;
        if to == 0 {
            return;
        }
        let hit = self.a.label();
        let join = self.a.label();
        self.a.mov_rm(false, RAX, g(ra(w)));
        match b {
            Some(b) => self.a.alu_rm(false, Alu::Cmp, RAX, g(b)),
            None => self.a.alu_i(false, Alu::Cmp, RAX, simm(w)),
        }
        for (bit, cc) in [(16, Cc::L), (8, Cc::G), (4, Cc::E), (2, Cc::B), (1, Cc::A)] {
            if to & bit != 0 {
                self.a.jcc(cc, hit);
            }
        }
        self.a.bind(join);
        self.defer(move |e| {
            e.a.bind(hit);
            e.fallback(w);
            e.a.jmp(join);
        });
    }

    /// Stores EAX to rA and sets CR0 for Rc.
    fn logic_out(&mut self, a: usize, rc: bool) {
        self.a.mov_mr(false, g(a), RAX);
        if rc {
            self.rc0(RAX);
        }
    }

    /// XO-form arithmetic without OE.
    fn xo_arith(&mut self, w: u32) {
        let (d, a, b) = (rd(w), ra(w), rb(w));
        let op = (w >> 1) & 0x1FF;
        match op {
            266 | 10 => {
                self.a.mov_rm(false, RAX, g(a));
                self.a.alu_rm(false, Alu::Add, RAX, g(b));
                self.a.mov_mr(false, g(d), RAX);
                if op == 10 {
                    self.ca_from_cf(false);
                }
            }
            138 | 234 | 202 => {
                self.a.mov_rm(false, RAX, g(a));
                self.cf_from_ca(false);
                match op {
                    138 => self.a.alu_rm(false, Alu::Adc, RAX, g(b)),
                    234 => self.a.alu_i(false, Alu::Adc, RAX, -1),
                    _ => self.a.alu_i(false, Alu::Adc, RAX, 0),
                }
                self.a.mov_mr(false, g(d), RAX);
                self.ca_from_cf(false);
            }
            40 | 8 => {
                self.a.mov_rm(false, RAX, g(b));
                self.a.alu_rm(false, Alu::Sub, RAX, g(a));
                self.a.mov_mr(false, g(d), RAX);
                if op == 8 {
                    self.ca_from_cf(true);
                }
            }
            136 | 232 | 200 => {
                match op {
                    136 => self.a.mov_rm(false, RAX, g(b)),
                    232 => self.a.mov_ri_keep_flags(RAX, u32::MAX),
                    _ => self.a.mov_ri_keep_flags(RAX, 0),
                }
                self.cf_from_ca(true);
                self.a.alu_rm(false, Alu::Sbb, RAX, g(a));
                self.a.mov_mr(false, g(d), RAX);
                self.ca_from_cf(true);
            }
            104 => {
                self.a.mov_rm(false, RAX, g(a));
                self.a.neg(false, RAX);
                self.a.mov_mr(false, g(d), RAX);
            }
            235 => {
                self.a.mov_rm(false, RAX, g(a));
                self.a.imul_rm(RAX, g(b));
                self.a.mov_mr(false, g(d), RAX);
            }
            _ => {
                // divw / divwu: an undefined division gives 0.
                let zero = self.a.label();
                let done = self.a.label();
                self.a.mov_rm(false, RCX, g(b));
                self.a.test_rr(false, RCX, RCX);
                self.a.jcc(Cc::E, zero);
                self.a.mov_rm(false, RAX, g(a));
                if op == 491 {
                    let ok = self.a.label();
                    self.a.alu_i(false, Alu::Cmp, RCX, -1);
                    self.a.jcc(Cc::Ne, ok);
                    self.a.alu_i(false, Alu::Cmp, RAX, i32::MIN);
                    self.a.jcc(Cc::E, zero);
                    self.a.bind(ok);
                    self.a.cdq();
                    self.a.idiv(RCX);
                } else {
                    self.a.mov_ri_keep_flags(RDX, 0);
                    self.a.div(RCX);
                }
                self.a.jmp(done);
                self.a.bind(zero);
                self.a.mov_ri_keep_flags(RAX, 0);
                self.a.bind(done);
                self.a.mov_mr(false, g(d), RAX);
            }
        }
        if w & 1 != 0 {
            self.rc0(RAX);
        }
    }

    // ---- loads / stores ------------------------------------------------------------

    /// ESI = rA|0 + d.
    fn ea_d(&mut self, a: usize, d: i32) {
        if a == 0 {
            self.a.mov_ri_keep_flags(RSI, d as u32);
        } else {
            self.a.mov_rm(false, RSI, g(a));
            if d != 0 {
                self.a.alu_i(false, Alu::Add, RSI, d);
            }
        }
    }

    /// ESI = rA|0 + rB.
    fn ea_x(&mut self, a: usize, b: usize) {
        if a == 0 {
            self.a.mov_rm(false, RSI, g(b));
        } else {
            self.a.mov_rm(false, RSI, g(a));
            self.a.alu_rm(false, Alu::Add, RSI, g(b));
        }
    }

    fn load_store_d(&mut self, w: u32) {
        let op = w >> 26;
        let (d, a) = (rd(w), ra(w));
        self.ea_d(a, simm(w));
        let update = (op & 1 != 0).then_some(a);
        match op {
            32 | 33 => self.load_int(4, false, false, d, update),
            34 | 35 => self.load_int(1, false, false, d, update),
            40 | 41 => self.load_int(2, false, false, d, update),
            42 | 43 => self.load_int(2, true, false, d, update),
            36 | 37 => self.store_int(4, false, d, update),
            38 | 39 => self.store_int(1, false, d, update),
            _ => self.store_int(2, false, d, update),
        }
    }

    /// Fast path: RAX = the fast-table entry for ESI; jumps to `slow` on a
    /// miss or an access crossing its page. `tab` = R13 (loads) / R14.
    fn fast_lookup(&mut self, tab: R, n: u32, slow: Label) {
        self.a.mov_rr(false, RAX, RSI);
        self.a.shift_i(false, Sh::Shr, RAX, 12);
        self.a.alu_i(false, Alu::And, RAX, 0xFFF);
        self.a.shift_i(false, Sh::Shl, RAX, 4);
        if n == 1 {
            self.a.mov_rr(false, RCX, RSI);
        } else {
            self.a.lea(false, RCX, m(RSI, n as i32 - 1));
        }
        self.a.shift_i(false, Sh::Shr, RCX, 12);
        self.a.alu_rm(false, Alu::Cmp, RCX, mi(tab, RAX, 0, 0));
        self.a.jcc(Cc::Ne, slow);
        self.a.mov_rm(true, RAX, mi(tab, RAX, 0, 8));
    }

    /// Loads `n` bytes at ESI; at the join EDX / RDX holds the value (as the
    /// interpreter reads it, zero-extended) and ESI the address; `wb` then
    /// writes it back. Faults leave through the exit stub.
    fn mem_load(&mut self, n: u32, fault: u32, wb: Wb<'a>) {
        let slow = self.a.label();
        let join = self.a.label();
        self.fast_lookup(R13, n, slow);
        let host = mi(RAX, RSI, 0, 0);
        match n {
            1 => self.a.movzx8(RDX, host),
            2 => {
                self.a.movzx16(RDX, host);
                self.a.swap16(RDX);
            }
            4 => {
                self.a.mov_rm(false, RDX, host);
                self.a.bswap(false, RDX);
            }
            _ => {
                self.a.mov_rm(true, RDX, host);
                self.a.bswap(true, RDX);
            }
        }
        self.a.bind(join);
        wb(self);
        let (full, io) = (
            self.env.h_load[n.trailing_zeros() as usize],
            self.env.h_io_load[n.trailing_zeros() as usize],
        );
        let info = self.info(fault);
        self.defer(move |e| {
            e.a.bind(slow);
            // This iteration touched more than RAM (see idempotent loops).
            e.a.mov_mi(false, ctx(CTX_SLOW), 1);
            e.pick_helper(R13, full, io);
            e.a.mov_rr(true, RDI, R12);
            e.a.mov_ri_keep_flags(RDX, e.cia);
            e.a.mov_ri_keep_flags(RCX, info);
            e.a.call_rm(RAX);
            e.a.mov_rm(true, RDX, ctx(CTX_VAL));
            e.a.mov_rr(false, RSI, R15);
            e.a.test_rr(false, RAX, RAX);
            e.a.jcc(Cc::E, join);
            e.a.alu_i(false, Alu::Cmp, RAX, 1);
            e.a.jcc_abs(Cc::E, e.env.exit);
            wb(e);
            e.exit_after();
        });
    }

    /// At a fast-table miss (RAX = the entry offset, ECX = the tag looked
    /// for): an I/O entry for the page (tag | bit 31) turns ESI into the
    /// physical address and selects `io`, anything else `full` (effective
    /// address). RAX = the helper; R15 keeps the effective address.
    fn pick_helper(&mut self, tab: R, full: u64, io: u64) {
        let other = self.a.label();
        let call = self.a.label();
        self.a.mov_rr(false, R15, RSI);
        self.a.alu_i(false, Alu::Or, RCX, i32::MIN);
        self.a.alu_rm(false, Alu::Cmp, RCX, mi(tab, RAX, 0, 0));
        self.a.jcc(Cc::Ne, other);
        self.a.mov_rm(true, RAX, mi(tab, RAX, 0, 8));
        self.a.alu_rr(false, Alu::Add, RSI, RAX);
        self.a.mov_ri64(RAX, io);
        self.a.jmp(call);
        self.a.bind(other);
        self.a.mov_ri64(RAX, full);
        self.a.bind(call);
    }

    /// Stores EDX / RDX (`n` bytes, as the interpreter writes the value) at
    /// ESI; `after` runs once the store is done (rA update).
    fn mem_store(&mut self, n: u32, fault: u32, after: Wb<'a>) {
        let slow = self.a.label();
        let join = self.a.label();
        self.fast_lookup(R14, n, slow);
        let host = mi(RAX, RSI, 0, 0);
        match n {
            1 => self.a.mov_m8r(host, RDX),
            2 => {
                self.a.swap16(RDX);
                self.a.mov_m16r(host, RDX);
            }
            4 => {
                self.a.bswap(false, RDX);
                self.a.mov_mr(false, host, RDX);
            }
            _ => {
                self.a.bswap(true, RDX);
                self.a.mov_mr(true, host, RDX);
            }
        }
        self.a.bind(join);
        after(self);
        let (full, io) = (
            self.env.h_store[n.trailing_zeros() as usize],
            self.env.h_io_store[n.trailing_zeros() as usize],
        );
        let info = self.info(fault);
        self.defer(move |e| {
            e.a.bind(slow);
            e.pick_helper(R14, full, io);
            e.a.mov_rr(true, RDI, R12);
            e.a.mov_ri_keep_flags(RCX, e.cia);
            e.a.mov_ri_keep_flags(R8, info);
            e.a.call_rm(RAX);
            e.a.mov_rr(false, RSI, R15);
            e.a.test_rr(false, RAX, RAX);
            e.a.jcc(Cc::E, join);
            e.a.alu_i(false, Alu::Cmp, RAX, 1);
            e.a.jcc_abs(Cc::E, e.env.exit);
            after(e);
            e.exit_after();
        });
    }

    /// lbz / lhz / lha / lwz (and byte-reversed forms) into rD, rA = EA for
    /// the update forms. EA in ESI.
    fn load_int(&mut self, n: u32, signed: bool, reverse: bool, d: usize, update: Option<usize>) {
        let wb: Wb<'a> = Rc::new(move |e: &mut E<'a>| {
            if signed {
                e.a.movsx16(RDX, RDX);
            }
            if reverse {
                if n == 4 {
                    e.a.bswap(false, RDX);
                } else {
                    e.a.swap16(RDX);
                }
            }
            e.a.mov_mr(false, g(d), RDX);
            if let Some(a) = update {
                e.a.mov_mr(false, g(a), RSI);
            }
        });
        self.mem_load(n, 2, wb);
    }

    fn store_int(&mut self, n: u32, reverse: bool, s: usize, update: Option<usize>) {
        self.a.mov_rm(false, RDX, g(s));
        if reverse {
            if n == 4 {
                self.a.bswap(false, RDX);
            } else {
                self.a.movzx16(RDX, RDX);
                self.a.swap16(RDX);
            }
        }
        let after: Wb<'a> = Rc::new(move |e: &mut E<'a>| {
            if let Some(a) = update {
                e.a.mov_mr(false, g(a), RSI);
            }
        });
        self.mem_store(n, 2, after);
    }

    /// lmw / stmw: unrolled when the whole range hits one fast-table page,
    /// the interpreter otherwise (alignment, faults, page crossing).
    fn lmw_stmw(&mut self, w: u32) {
        let (d, a) = (rd(w), ra(w));
        let load = w >> 26 == 46;
        let count = 32 - d as u32;
        let slow = self.a.label();
        let join = self.a.label();
        self.ea_d(a, simm(w));
        self.a.test_i(RSI, 3);
        self.a.jcc(Cc::Ne, slow);
        self.fast_lookup(if load { R13 } else { R14 }, 4 * count, slow);
        self.a.alu_rr(true, Alu::Add, RAX, RSI);
        for (i, r) in (d..32).enumerate() {
            let at = m(RAX, 4 * i as i32);
            if load {
                self.a.mov_rm(false, RCX, at);
                self.a.bswap(false, RCX);
                if r != a || r == 31 {
                    self.a.mov_mr(false, g(r), RCX);
                }
            } else {
                self.a.mov_rm(false, RCX, g(r));
                self.a.bswap(false, RCX);
                self.a.mov_mr(false, at, RCX);
            }
        }
        self.a.bind(join);
        self.defer(move |e| {
            e.a.bind(slow);
            e.fallback(w);
            e.a.jmp(join);
        });
    }

    // ---- floating point --------------------------------------------------------------

    fn fp_load_store(&mut self, w: u32) {
        let op = w >> 26;
        let (d, a) = (rd(w), ra(w));
        let (kind, update) = if op == 31 {
            self.ea_x(a, rb(w));
            let xo = (w >> 1) & 0x3FF;
            (
                match xo {
                    535 | 567 => 0,
                    599 | 631 => 1,
                    663 | 695 => 2,
                    _ => 3,
                },
                matches!(xo, 567 | 631 | 695 | 759),
            )
        } else {
            self.ea_d(a, simm(w));
            ((op - 48) / 2, op & 1 != 0)
        };
        let update = update.then_some(a);
        // FP accesses must be word aligned: the interpreter takes the
        // alignment exception.
        let unaligned = self.a.label();
        let join = self.a.label();
        self.a.test_i(RSI, 3);
        self.a.jcc(Cc::Ne, unaligned);
        self.defer(move |e| {
            e.a.bind(unaligned);
            e.fallback(w);
            e.a.jmp(join);
        });
        match kind {
            0 => {
                let wb: Wb<'a> = Rc::new(move |e: &mut E<'a>| {
                    // single -> double, keeping a signalling NaN signalling.
                    let special = e.a.label();
                    let done = e.a.label();
                    e.a.mov_rr(false, RCX, RDX);
                    e.a.alu_i(false, Alu::And, RCX, 0x7F80_0000);
                    e.a.alu_i(false, Alu::Cmp, RCX, 0x7F80_0000);
                    e.a.jcc(Cc::E, special);
                    e.a.movd_xr(X(0), RDX);
                    e.a.cvtss2sd(X(0), X(0));
                    e.a.movsd_mx(f(d), X(0));
                    e.a.bind(done);
                    if let Some(a) = update {
                        e.a.mov_mr(false, g(a), RSI);
                    }
                    e.defer(move |e| {
                        e.a.bind(special);
                        e.a.mov_rr(false, RAX, RDX);
                        e.a.alu_i(false, Alu::And, RAX, 0x007F_FFFF);
                        e.a.shift_i(true, Sh::Shl, RAX, 29);
                        e.a.alu_i(false, Alu::And, RDX, 0x8000_0000u32 as i32);
                        e.a.shift_i(true, Sh::Shl, RDX, 32);
                        e.a.alu_rr(true, Alu::Or, RAX, RDX);
                        e.a.mov_ri64(RCX, 0x7FF0_0000_0000_0000);
                        e.a.alu_rr(true, Alu::Or, RAX, RCX);
                        e.a.mov_mr(true, f(d), RAX);
                        e.a.jmp(done);
                    });
                });
                self.mem_load(4, 2, wb);
            }
            1 => {
                let wb: Wb<'a> = Rc::new(move |e: &mut E<'a>| {
                    e.a.mov_mr(true, f(d), RDX);
                    if let Some(a) = update {
                        e.a.mov_mr(false, g(a), RSI);
                    }
                });
                self.mem_load(8, 2, wb);
            }
            2 => {
                // double -> single as stfs stores it.
                let rare = self.a.label();
                let have = self.a.label();
                self.a.mov_rm(true, RAX, f(d));
                self.a.mov_rr(true, RCX, RAX);
                self.a.shift_i(true, Sh::Shr, RCX, 52);
                self.a.alu_i(false, Alu::And, RCX, 0x7FF);
                self.a.alu_i(false, Alu::Cmp, RCX, 896);
                self.a.jcc(Cc::Be, rare);
                // Bit selection: bits 63-62 and 58-29.
                self.a.mov_rr(true, RDX, RAX);
                self.a.shift_i(true, Sh::Shr, RDX, 32);
                self.a.alu_i(false, Alu::And, RDX, 0xC000_0000u32 as i32);
                self.a.shift_i(true, Sh::Shr, RAX, 29);
                self.a.alu_i(false, Alu::And, RAX, 0x3FFF_FFFF);
                self.a.alu_rr(false, Alu::Or, RDX, RAX);
                self.a.bind(have);
                let h_stfs = self.env.h_stfs;
                self.defer(move |e| {
                    e.a.bind(rare);
                    e.a.mov_rr(true, RDI, RAX);
                    e.a.mov_rr(false, R15, RSI);
                    e.a.call_abs(h_stfs);
                    e.a.mov_rr(false, RDX, RAX);
                    e.a.mov_rr(false, RSI, R15);
                    e.a.jmp(have);
                });
                let after: Wb<'a> = Rc::new(move |e: &mut E<'a>| {
                    if let Some(a) = update {
                        e.a.mov_mr(false, g(a), RSI);
                    }
                });
                self.mem_store(4, 2, after);
            }
            _ => {
                self.a.mov_rm(true, RDX, f(d));
                let after: Wb<'a> = Rc::new(move |e: &mut E<'a>| {
                    if let Some(a) = update {
                        e.a.mov_mr(false, g(a), RSI);
                    }
                });
                self.mem_store(8, 2, after);
            }
        }
        self.a.bind(join);
    }

    /// Opcodes 59 / 63 with MSR[FP] set.
    fn fp_op(&mut self, w: u32) -> Flow {
        let (d, b) = (rd(w), rb(w));
        let op = w >> 26;
        let xo5 = (w >> 1) & 31;
        let xo10 = (w >> 1) & 0x3FF;
        if op == 63
            && matches!(xo10, 40 | 72 | 136 | 264)
            && !matches!(xo5, 18 | 20 | 21 | 23 | 25 | 26 | 28..=31)
        {
            // fneg / fmr / fnabs / fabs: bit operations.
            self.a.mov_rm(true, RAX, f(b));
            match xo10 {
                40 => {
                    self.a.mov_ri64(RCX, 1 << 63);
                    self.a.alu_rr(true, Alu::Xor, RAX, RCX);
                }
                136 => {
                    self.a.mov_ri64(RCX, 1 << 63);
                    self.a.alu_rr(true, Alu::Or, RAX, RCX);
                }
                264 => {
                    self.a.shift_i(true, Sh::Shl, RAX, 1);
                    self.a.shift_i(true, Sh::Shr, RAX, 1);
                }
                _ => {}
            }
            self.a.mov_mr(true, f(d), RAX);
            self.rc1(w);
            return Flow::Next;
        }
        let arith = matches!(xo5, 18 | 20 | 21 | 25 | 28..=31);
        if arith {
            self.fp_arith(w);
            return Flow::Next;
        }
        if op == 63 {
            let (x0, x1) = (X(0), X(1));
            let a = ra(w);
            if xo5 == 23 {
                // fsel: frC if frA >= 0 (-0 included), frB for less or NaN.
                let pick_b = self.a.label();
                self.a.movsd_xm(x0, f(a));
                self.a.mov_ri_keep_flags(RAX, 0);
                self.a.movq_xr(x1, RAX);
                self.a.ucomisd(x0, x1);
                self.a.mov_rm(true, RAX, f(b));
                self.a.jcc(Cc::P, pick_b);
                self.a.jcc(Cc::B, pick_b);
                self.a.mov_rm(true, RAX, f(((w >> 6) & 31) as usize));
                self.a.bind(pick_b);
                self.a.mov_mr(true, f(d), RAX);
                self.rc1(w);
                return Flow::Next;
            }
            match xo10 {
                0 | 32 => {
                    // fcmpu / fcmpo of two numbers (a NaN: the interpreter).
                    let slow = self.a.label();
                    let join = self.a.label();
                    self.a.movsd_xm(x0, f(a));
                    self.a.movsd_xm(x1, f(b));
                    self.a.ucomisd(x0, x1);
                    self.a.jcc(Cc::P, slow);
                    self.a.mov_ri_keep_flags(RCX, 2);
                    self.a.mov_ri_keep_flags(RDX, 4);
                    self.a.cmov(false, Cc::A, RCX, RDX);
                    self.a.mov_ri_keep_flags(RDX, 8);
                    self.a.cmov(false, Cc::B, RCX, RDX);
                    self.a.mov_rr(false, R8, RCX);
                    self.set_crf_rcx((w >> 23) & 7);
                    self.a.shift_i(false, Sh::Shl, R8, 12);
                    self.a
                        .alu_i(false, Alu::And, cpu(FPSCR), !(0xFu32 << 12) as i32);
                    self.a.alu_mr(false, Alu::Or, cpu(FPSCR), R8);
                    self.a.bind(join);
                    self.defer(move |e| {
                        e.a.bind(slow);
                        e.fallback(w);
                        e.a.jmp(join);
                    });
                    return Flow::Next;
                }
                12 => {
                    // frsp of a number (NaN / infinity: the interpreter).
                    let slow = self.a.label();
                    let join = self.a.label();
                    self.a.mov_rm(true, RAX, f(b));
                    self.a.shift_i(true, Sh::Shr, RAX, 52);
                    self.a.alu_i(false, Alu::And, RAX, 0x7FF);
                    self.a.alu_i(false, Alu::Cmp, RAX, 0x7FF);
                    self.a.jcc(Cc::E, slow);
                    self.a.movsd_xm(x0, f(b));
                    self.a.cvtsd2ss(x0, x0);
                    self.a.cvtss2sd(x0, x0);
                    self.a.movsd_mx(f(d), x0);
                    self.fprf_rc(w);
                    self.a.bind(join);
                    self.defer(move |e| {
                        e.a.bind(slow);
                        e.fallback(w);
                        e.a.jmp(join);
                    });
                    return Flow::Next;
                }
                14 | 15 => {
                    // fctiw / fctiwz with an in-range result (nearest or
                    // toward zero); NaN, out of range, other modes: the
                    // interpreter.
                    let slow = self.a.label();
                    let join = self.a.label();
                    let conv = self.a.label();
                    self.a.movsd_xm(x0, f(b));
                    if xo10 == 14 {
                        let trunc = self.a.label();
                        self.a.mov_rm(false, RCX, cpu(FPSCR));
                        self.a.alu_i(false, Alu::And, RCX, 3);
                        self.a.alu_i(false, Alu::Cmp, RCX, 1);
                        self.a.jcc(Cc::E, trunc);
                        self.a.jcc(Cc::A, slow);
                        self.a.cvtsd2si64(RAX, x0);
                        self.a.jmp(conv);
                        self.a.bind(trunc);
                    }
                    self.a.cvttsd2si64(RAX, x0);
                    self.a.bind(conv);
                    self.a.mov_rr(true, RCX, RAX);
                    self.a.shift_i(true, Sh::Sar, RCX, 31);
                    self.a.alu_i(true, Alu::Add, RCX, 1);
                    self.a.alu_i(true, Alu::Cmp, RCX, 1);
                    self.a.jcc(Cc::A, slow);
                    self.a.mov_rr(false, RAX, RAX);
                    self.a.mov_mr(true, f(d), RAX);
                    self.rc1(w);
                    self.a.bind(join);
                    self.defer(move |e| {
                        e.a.bind(slow);
                        e.fallback(w);
                        e.a.jmp(join);
                    });
                    return Flow::Next;
                }
                583 => {
                    self.a.mov_rm(false, RAX, cpu(FPSCR));
                    self.a.mov_mr(true, f(d), RAX);
                    self.rc1(w);
                    return Flow::Next;
                }
                _ => {}
            }
        }
        self.fallback(w)
    }

    /// FPRF from the result in XMM0 (normal numbers inline, the rest
    /// through the class helper), then CR1 for Rc.
    fn fprf_rc(&mut self, w: u32) {
        let other = self.a.label();
        let have = self.a.label();
        self.a.movq_rx(RAX, X(0));
        self.a.mov_rr(true, RCX, RAX);
        self.a.shift_i(true, Sh::Shr, RCX, 52);
        self.a.alu_i(false, Alu::And, RCX, 0x7FF);
        self.a.alu_i(false, Alu::Sub, RCX, 1);
        self.a.alu_i(false, Alu::Cmp, RCX, 0x7FE);
        self.a.jcc(Cc::Ae, other);
        // 0x4000 (positive) or 0x8000 (negative).
        self.a.shift_i(true, Sh::Shr, RAX, 63);
        self.a.mov_rr(false, RCX, RAX);
        self.a.mov_ri_keep_flags(RAX, 0x4000);
        self.a.shift_cl(false, Sh::Shl, RAX);
        self.a.bind(have);
        self.a.mov_rm(false, RCX, cpu(FPSCR));
        self.a.alu_i(false, Alu::And, RCX, !(0x1Fu32 << 12) as i32);
        self.a.alu_rr(false, Alu::Or, RCX, RAX);
        self.a.mov_mr(false, cpu(FPSCR), RCX);
        self.rc1(w);
        let h_fp = self.env.h_fp;
        self.defer(move |e| {
            e.a.bind(other);
            e.a.mov_rr(true, RDI, RAX);
            e.a.call_abs(h_fp);
            e.a.jmp(have);
        });
    }

    /// CR1 = FPSCR[0-3] for Rc.
    fn rc1(&mut self, w: u32) {
        if w & 1 != 0 {
            self.a.mov_rm(false, RCX, cpu(FPSCR));
            self.a.shift_i(false, Sh::Shr, RCX, 28);
            self.set_crf_rcx(1);
        }
    }

    /// A-form arithmetic: computed on the host when no operand is a NaN or
    /// an infinity (and, for fdiv, frB is not zero) - no exception flag
    /// can change then and the result is the host's IEEE result, exactly
    /// what the interpreter computes. Anything else: the interpreter.
    fn fp_arith(&mut self, w: u32) {
        let (d, a, b, c) = (rd(w), ra(w), rb(w), ((w >> 6) & 31) as usize);
        let single = w >> 26 == 59;
        let xo = (w >> 1) & 31;
        let fused = xo >= 28;
        if fused && !self.env.fma {
            self.fallback(w);
            return;
        }
        let ops: &[usize] = match xo {
            18 | 20 | 21 => &[a, b],
            25 => &[a, c],
            _ => &[a, b, c],
        };
        let slow = self.a.label();
        let join = self.a.label();
        // Exponent 0x7FF (NaN / infinity) anywhere: slow.
        for &r in ops {
            self.a.mov_rm(true, RAX, f(r));
            self.a.shift_i(true, Sh::Shr, RAX, 52);
            self.a.alu_i(false, Alu::And, RAX, 0x7FF);
            self.a.alu_i(false, Alu::Cmp, RAX, 0x7FF);
            self.a.jcc(Cc::E, slow);
        }
        if xo == 18 {
            self.a.mov_rm(true, RAX, f(b));
            self.a.shift_i(true, Sh::Shl, RAX, 1);
            self.a.jcc(Cc::E, slow);
        }
        let (x0, x1, x2) = (X(0), X(1), X(2));
        self.a.movsd_xm(x0, f(a));
        match xo {
            18 => {
                self.a.movsd_xm(x1, f(b));
                self.a.divsd(x0, x1);
            }
            20 => {
                self.a.movsd_xm(x1, f(b));
                self.a.subsd(x0, x1);
            }
            21 => {
                self.a.movsd_xm(x1, f(b));
                self.a.addsd(x0, x1);
            }
            25 => {
                self.a.movsd_xm(x1, f(c));
                self.a.mulsd(x0, x1);
            }
            _ => {
                // x * z + y with one rounding; y negated for the subtract forms.
                self.a.movsd_xm(x1, f(c));
                self.a.mov_rm(true, RAX, f(b));
                if matches!(xo, 28 | 30) {
                    self.a.mov_ri64(RCX, 1 << 63);
                    self.a.alu_rr(true, Alu::Xor, RAX, RCX);
                }
                self.a.movq_xr(x2, RAX);
                self.a.vfmadd231sd(x2, x0, x1);
                self.a.movq_rx(RAX, x2);
                if matches!(xo, 30 | 31) {
                    self.a.mov_ri64(RCX, 1 << 63);
                    self.a.alu_rr(true, Alu::Xor, RAX, RCX);
                }
                self.a.movq_xr(x0, RAX);
            }
        }
        if single {
            self.a.cvtsd2ss(x0, x0);
            self.a.cvtss2sd(x0, x0);
        }
        self.a.movsd_mx(f(d), x0);
        self.fprf_rc(w);
        self.a.bind(join);
        self.defer(move |e| {
            e.a.bind(slow);
            e.fallback(w);
            e.a.jmp(join);
        });
    }
}

/// The CPU field an SPR moves to / from natively (user SPRs always,
/// supervisor ones in supervisor blocks); None for the interpreter.
fn spr_field(spr: u32, sup: bool) -> Option<i32> {
    Some(match spr {
        1 => XER,
        8 => LR,
        9 => CTR,
        _ if !sup => return None,
        18 => offset_of!(Ppc603, dsisr) as i32,
        19 => offset_of!(Ppc603, dar) as i32,
        26 => offset_of!(Ppc603, srr0) as i32,
        27 => offset_of!(Ppc603, srr1) as i32,
        272..=275 => offset_of!(Ppc603, sprg) as i32 + 4 * (spr - 272) as i32,
        _ => return None,
    })
}
