//! A small x86-64 assembler: the subset the recompiler emits (integer
//! ALU, shifts, multiplies / divides, moves, conditional moves / sets,
//! jumps with labels, scalar SSE2 and FMA3). Encodings follow the Intel
//! 64 and IA-32 Architectures Software Developer's Manual, volume 2.

#![allow(dead_code)]

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct R(pub u8);

pub const RAX: R = R(0);
pub const RCX: R = R(1);
pub const RDX: R = R(2);
pub const RBX: R = R(3);
pub const RSP: R = R(4);
pub const RBP: R = R(5);
pub const RSI: R = R(6);
pub const RDI: R = R(7);
pub const R8: R = R(8);
pub const R9: R = R(9);
pub const R10: R = R(10);
pub const R11: R = R(11);
pub const R12: R = R(12);
pub const R13: R = R(13);
pub const R14: R = R(14);
pub const R15: R = R(15);

/// An XMM register.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct X(pub u8);

/// A memory operand: base + index * 2^scale + disp.
#[derive(Clone, Copy, Debug)]
pub struct M {
    pub base: R,
    pub index: Option<(R, u8)>,
    pub disp: i32,
}

pub fn m(base: R, disp: i32) -> M {
    M {
        base,
        index: None,
        disp,
    }
}

pub fn mi(base: R, index: R, scale: u8, disp: i32) -> M {
    debug_assert!(index != RSP);
    M {
        base,
        index: Some((index, scale)),
        disp,
    }
}

/// A register or memory operand.
#[derive(Clone, Copy, Debug)]
pub enum Rm {
    R(R),
    M(M),
}

impl From<R> for Rm {
    fn from(r: R) -> Rm {
        Rm::R(r)
    }
}

impl From<M> for Rm {
    fn from(m: M) -> Rm {
        Rm::M(m)
    }
}

/// Condition codes (the low nibble of Jcc / SETcc / CMOVcc).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Cc {
    O = 0,
    No = 1,
    B = 2,
    Ae = 3,
    E = 4,
    Ne = 5,
    Be = 6,
    A = 7,
    S = 8,
    Ns = 9,
    P = 10,
    Np = 11,
    L = 12,
    Ge = 13,
    Le = 14,
    G = 15,
}

impl Cc {
    pub fn not(self) -> Cc {
        // Conditions come in pairs differing in bit 0.
        unsafe { std::mem::transmute(self as u8 ^ 1) }
    }
}

/// The group-1 ALU operations (the /digit of 0x81 / 0x83).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Alu {
    Add = 0,
    Or = 1,
    Adc = 2,
    Sbb = 3,
    And = 4,
    Sub = 5,
    Xor = 6,
    Cmp = 7,
}

/// Shift / rotate operations (the /digit of 0xC1 / 0xD3).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Sh {
    Rol = 0,
    Ror = 1,
    Shl = 4,
    Shr = 5,
    Sar = 7,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Label(usize);

pub struct Asm {
    pub buf: Vec<u8>,
    /// Address the first byte will live at (for absolute targets).
    pub base: u64,
    labels: Vec<Option<usize>>,
    fixups: Vec<(usize, Label)>,
}

impl Asm {
    pub fn new(base: u64) -> Self {
        Asm {
            buf: Vec::with_capacity(4096),
            base,
            labels: Vec::new(),
            fixups: Vec::new(),
        }
    }

    pub fn pos(&self) -> usize {
        self.buf.len()
    }

    pub fn addr(&self) -> u64 {
        self.base + self.buf.len() as u64
    }

    fn b(&mut self, v: u8) {
        self.buf.push(v);
    }

    fn d32(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    // ---- labels ------------------------------------------------------

    pub fn label(&mut self) -> Label {
        self.labels.push(None);
        Label(self.labels.len() - 1)
    }

    pub fn bind(&mut self, l: Label) {
        debug_assert!(self.labels[l.0].is_none());
        self.labels[l.0] = Some(self.buf.len());
    }

    /// Resolves label fixups; returns false if a label was never bound.
    pub fn finish(&mut self) -> bool {
        for &(at, l) in &self.fixups {
            let Some(to) = self.labels[l.0] else {
                return false;
            };
            let rel = to as i64 - (at as i64 + 4);
            self.buf[at..at + 4].copy_from_slice(&(rel as i32).to_le_bytes());
        }
        self.fixups.clear();
        true
    }

    // ---- encoding helpers ------------------------------------------------

    fn rex(&mut self, w: bool, reg: u8, index: u8, base: u8, force: bool) {
        let v = 0x40
            | (w as u8) << 3
            | ((reg >> 3) & 1) << 2
            | ((index >> 3) & 1) << 1
            | ((base >> 3) & 1);
        if v != 0x40 || force {
            self.b(v);
        }
    }

    fn modrm(&mut self, reg: u8, rm: Rm) {
        match rm {
            Rm::R(r) => self.b(0xC0 | (reg & 7) << 3 | (r.0 & 7)),
            Rm::M(m) => {
                let base = m.base.0;
                let (md, size) = if m.disp == 0 && base & 7 != 5 {
                    (0u8, 0)
                } else if (-128..128).contains(&m.disp) {
                    (1, 1)
                } else {
                    (2, 4)
                };
                match m.index {
                    None if base & 7 == 4 => {
                        self.b(md << 6 | (reg & 7) << 3 | 4);
                        self.b(0x24);
                    }
                    None => self.b(md << 6 | (reg & 7) << 3 | (base & 7)),
                    Some((idx, sc)) => {
                        self.b(md << 6 | (reg & 7) << 3 | 4);
                        self.b(sc << 6 | (idx.0 & 7) << 3 | (base & 7));
                    }
                }
                match size {
                    1 => self.b(m.disp as i8 as u8),
                    4 => self.d32(m.disp as u32),
                    _ => {}
                }
            }
        }
    }

    /// prefixes, REX, opcode bytes, ModRM (+SIB, disp).
    fn enc(&mut self, pfx: &[u8], w: bool, op: &[u8], reg: u8, rm: Rm, byte_regs: bool) {
        self.buf.extend_from_slice(pfx);
        let (index, base) = match rm {
            Rm::R(r) => (0, r.0),
            Rm::M(m) => (m.index.map_or(0, |(i, _)| i.0), m.base.0),
        };
        // SPL / BPL / SIL / DIL need a REX prefix to be addressed.
        let force = byte_regs && (reg >= 4 || matches!(rm, Rm::R(r) if r.0 >= 4));
        self.rex(w, reg, index, base, force);
        self.buf.extend_from_slice(op);
        self.modrm(reg, rm);
    }

    // ---- moves -------------------------------------------------------------

    /// mov r32, r/m32 (w: 64-bit).
    pub fn mov_rm(&mut self, w: bool, dst: R, src: impl Into<Rm>) {
        self.enc(&[], w, &[0x8B], dst.0, src.into(), false);
    }

    /// mov m32, r32 (w: 64-bit).
    pub fn mov_mr(&mut self, w: bool, dst: M, src: R) {
        self.enc(&[], w, &[0x89], src.0, Rm::M(dst), false);
    }

    pub fn mov_rr(&mut self, w: bool, dst: R, src: R) {
        if dst != src || !w {
            self.enc(&[], w, &[0x89], src.0, Rm::R(dst), false);
        }
    }

    /// mov r32, imm32 (zero-extends).
    pub fn mov_ri(&mut self, dst: R, v: u32) {
        if v == 0 {
            self.alu_rr(false, Alu::Xor, dst, dst);
            return;
        }
        self.rex(false, 0, 0, dst.0, false);
        self.b(0xB8 + (dst.0 & 7));
        self.d32(v);
    }

    /// mov r32, imm32 without touching the flags.
    pub fn mov_ri_keep_flags(&mut self, dst: R, v: u32) {
        self.rex(false, 0, 0, dst.0, false);
        self.b(0xB8 + (dst.0 & 7));
        self.d32(v);
    }

    /// mov r64, imm64.
    pub fn mov_ri64(&mut self, dst: R, v: u64) {
        if v <= u32::MAX as u64 {
            self.mov_ri_keep_flags(dst, v as u32);
            return;
        }
        self.rex(true, 0, 0, dst.0, false);
        self.b(0xB8 + (dst.0 & 7));
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    /// mov m32, imm32 (w: m64 with the immediate sign-extended).
    pub fn mov_mi(&mut self, w: bool, dst: M, v: u32) {
        self.enc(&[], w, &[0xC7], 0, Rm::M(dst), false);
        self.d32(v);
    }

    /// mov m8, r8.
    pub fn mov_m8r(&mut self, dst: M, src: R) {
        self.enc(&[], false, &[0x88], src.0, Rm::M(dst), true);
    }

    /// mov m16, r16.
    pub fn mov_m16r(&mut self, dst: M, src: R) {
        self.enc(&[0x66], false, &[0x89], src.0, Rm::M(dst), false);
    }

    pub fn movzx8(&mut self, dst: R, src: impl Into<Rm>) {
        self.enc(&[], false, &[0x0F, 0xB6], dst.0, src.into(), true);
    }

    pub fn movzx16(&mut self, dst: R, src: impl Into<Rm>) {
        self.enc(&[], false, &[0x0F, 0xB7], dst.0, src.into(), false);
    }

    pub fn movsx8(&mut self, dst: R, src: impl Into<Rm>) {
        self.enc(&[], false, &[0x0F, 0xBE], dst.0, src.into(), true);
    }

    pub fn movsx16(&mut self, dst: R, src: impl Into<Rm>) {
        self.enc(&[], false, &[0x0F, 0xBF], dst.0, src.into(), false);
    }

    /// lea r, [m] (w: 64-bit).
    pub fn lea(&mut self, w: bool, dst: R, src: M) {
        self.enc(&[], w, &[0x8D], dst.0, Rm::M(src), false);
    }

    // ---- ALU -----------------------------------------------------------------

    pub fn alu_rr(&mut self, w: bool, op: Alu, dst: R, src: R) {
        self.enc(&[], w, &[(op as u8) << 3 | 1], src.0, Rm::R(dst), false);
    }

    /// op r, r/m.
    pub fn alu_rm(&mut self, w: bool, op: Alu, dst: R, src: impl Into<Rm>) {
        self.enc(&[], w, &[(op as u8) << 3 | 3], dst.0, src.into(), false);
    }

    /// op m, r.
    pub fn alu_mr(&mut self, w: bool, op: Alu, dst: M, src: R) {
        self.enc(&[], w, &[(op as u8) << 3 | 1], src.0, Rm::M(dst), false);
    }

    /// op r/m, imm (sign-extended imm8 when it fits).
    pub fn alu_i(&mut self, w: bool, op: Alu, dst: impl Into<Rm>, v: i32) {
        let dst = dst.into();
        if (-128..128).contains(&v) {
            self.enc(&[], w, &[0x83], op as u8, dst, false);
            self.b(v as i8 as u8);
        } else {
            self.enc(&[], w, &[0x81], op as u8, dst, false);
            self.d32(v as u32);
        }
    }

    pub fn test_rr(&mut self, w: bool, a: R, b: R) {
        self.enc(&[], w, &[0x85], b.0, Rm::R(a), false);
    }

    /// test r/m32, imm32.
    pub fn test_i(&mut self, dst: impl Into<Rm>, v: u32) {
        self.enc(&[], false, &[0xF7], 0, dst.into(), false);
        self.d32(v);
    }

    /// bt r/m32, imm8 (CF = the bit).
    pub fn bt_i(&mut self, dst: impl Into<Rm>, bit: u8) {
        self.enc(&[], false, &[0x0F, 0xBA], 4, dst.into(), false);
        self.b(bit);
    }

    pub fn cmc(&mut self) {
        self.b(0xF5);
    }

    pub fn stc(&mut self) {
        self.b(0xF9);
    }

    pub fn not(&mut self, w: bool, dst: impl Into<Rm>) {
        self.enc(&[], w, &[0xF7], 2, dst.into(), false);
    }

    pub fn neg(&mut self, w: bool, dst: impl Into<Rm>) {
        self.enc(&[], w, &[0xF7], 3, dst.into(), false);
    }

    /// mul r/m32 (edx:eax = eax * src, unsigned).
    pub fn mul(&mut self, src: impl Into<Rm>) {
        self.enc(&[], false, &[0xF7], 4, src.into(), false);
    }

    /// imul r/m32 (edx:eax = eax * src, signed).
    pub fn imul1(&mut self, src: impl Into<Rm>) {
        self.enc(&[], false, &[0xF7], 5, src.into(), false);
    }

    pub fn div(&mut self, src: impl Into<Rm>) {
        self.enc(&[], false, &[0xF7], 6, src.into(), false);
    }

    /// div r/m64 (rdx:rax / src).
    pub fn div64(&mut self, src: impl Into<Rm>) {
        self.enc(&[], true, &[0xF7], 6, src.into(), false);
    }

    pub fn idiv(&mut self, src: impl Into<Rm>) {
        self.enc(&[], false, &[0xF7], 7, src.into(), false);
    }

    pub fn cdq(&mut self) {
        self.b(0x99);
    }

    /// imul r32, r/m32.
    pub fn imul_rm(&mut self, dst: R, src: impl Into<Rm>) {
        self.enc(&[], false, &[0x0F, 0xAF], dst.0, src.into(), false);
    }

    /// imul r64, r/m64.
    pub fn imul_rm64(&mut self, dst: R, src: impl Into<Rm>) {
        self.enc(&[], true, &[0x0F, 0xAF], dst.0, src.into(), false);
    }

    /// imul r32, r/m32, imm32.
    pub fn imul_rmi(&mut self, dst: R, src: impl Into<Rm>, v: i32) {
        self.enc(&[], false, &[0x69], dst.0, src.into(), false);
        self.d32(v as u32);
    }

    pub fn shift_i(&mut self, w: bool, op: Sh, dst: impl Into<Rm>, n: u8) {
        if n == 0 {
            return;
        }
        self.enc(&[], w, &[0xC1], op as u8, dst.into(), false);
        self.b(n);
    }

    /// Shift by CL.
    pub fn shift_cl(&mut self, w: bool, op: Sh, dst: impl Into<Rm>) {
        self.enc(&[], w, &[0xD3], op as u8, dst.into(), false);
    }

    /// rol r16, 8 (swaps the two low bytes).
    pub fn swap16(&mut self, r: R) {
        self.enc(&[0x66], false, &[0xC1], 0, Rm::R(r), false);
        self.b(8);
    }

    pub fn bswap(&mut self, w: bool, r: R) {
        self.rex(w, 0, 0, r.0, false);
        self.b(0x0F);
        self.b(0xC8 + (r.0 & 7));
    }

    pub fn bsr(&mut self, dst: R, src: impl Into<Rm>) {
        self.enc(&[], false, &[0x0F, 0xBD], dst.0, src.into(), false);
    }

    pub fn lzcnt(&mut self, dst: R, src: impl Into<Rm>) {
        self.enc(&[0xF3], false, &[0x0F, 0xBD], dst.0, src.into(), false);
    }

    pub fn setcc(&mut self, cc: Cc, dst: R) {
        self.enc(&[], false, &[0x0F, 0x90 | cc as u8], 0, Rm::R(dst), true);
    }

    pub fn cmov(&mut self, w: bool, cc: Cc, dst: R, src: impl Into<Rm>) {
        self.enc(&[], w, &[0x0F, 0x40 | cc as u8], dst.0, src.into(), false);
    }

    // ---- control flow ------------------------------------------------------

    pub fn jcc(&mut self, cc: Cc, l: Label) {
        self.b(0x0F);
        self.b(0x80 | cc as u8);
        self.fixups.push((self.buf.len(), l));
        self.d32(0);
    }

    pub fn jmp(&mut self, l: Label) {
        self.b(0xE9);
        self.fixups.push((self.buf.len(), l));
        self.d32(0);
    }

    /// jmp to an absolute address within +-2 GiB.
    pub fn jmp_abs(&mut self, target: u64) {
        self.b(0xE9);
        let rel = target as i64 - (self.addr() as i64 + 4);
        self.d32(rel as i32 as u32);
    }

    /// jcc to an absolute address within +-2 GiB.
    pub fn jcc_abs(&mut self, cc: Cc, target: u64) {
        self.b(0x0F);
        self.b(0x80 | cc as u8);
        let rel = target as i64 - (self.addr() as i64 + 4);
        self.d32(rel as i32 as u32);
    }

    /// jmp r/m64.
    pub fn jmp_rm(&mut self, target: impl Into<Rm>) {
        self.enc(&[], false, &[0xFF], 4, target.into(), false);
    }

    /// call r/m64.
    pub fn call_rm(&mut self, target: impl Into<Rm>) {
        self.enc(&[], false, &[0xFF], 2, target.into(), false);
    }

    /// Calls an absolute address through RAX.
    pub fn call_abs(&mut self, target: u64) {
        self.mov_ri64(RAX, target);
        self.call_rm(RAX);
    }

    pub fn ret(&mut self) {
        self.b(0xC3);
    }

    pub fn push(&mut self, r: R) {
        self.rex(false, 0, 0, r.0, false);
        self.b(0x50 + (r.0 & 7));
    }

    pub fn pop(&mut self, r: R) {
        self.rex(false, 0, 0, r.0, false);
        self.b(0x58 + (r.0 & 7));
    }

    pub fn int3(&mut self) {
        self.b(0xCC);
    }

    // ---- SSE2 / FMA3 ---------------------------------------------------------

    fn sse(&mut self, pfx: u8, op: u8, reg: u8, rm: Rm, w: bool) {
        self.enc(&[pfx], w, &[0x0F, op], reg, rm, false);
    }

    /// movq xmm, r/m64.
    pub fn movq_xr(&mut self, dst: X, src: impl Into<Rm>) {
        self.sse(0x66, 0x6E, dst.0, src.into(), true);
    }

    /// movq r/m64, xmm.
    pub fn movq_rx(&mut self, dst: impl Into<Rm>, src: X) {
        self.sse(0x66, 0x7E, src.0, dst.into(), true);
    }

    /// movd xmm, r/m32.
    pub fn movd_xr(&mut self, dst: X, src: impl Into<Rm>) {
        self.sse(0x66, 0x6E, dst.0, src.into(), false);
    }

    /// movd r/m32, xmm.
    pub fn movd_rx(&mut self, dst: impl Into<Rm>, src: X) {
        self.sse(0x66, 0x7E, src.0, dst.into(), false);
    }

    /// movsd xmm, m64.
    pub fn movsd_xm(&mut self, dst: X, src: M) {
        self.sse(0xF2, 0x10, dst.0, Rm::M(src), false);
    }

    /// movsd m64, xmm.
    pub fn movsd_mx(&mut self, dst: M, src: X) {
        self.sse(0xF2, 0x11, src.0, Rm::M(dst), false);
    }

    fn xr(x: X) -> Rm {
        Rm::R(R(x.0))
    }

    pub fn addsd(&mut self, dst: X, src: X) {
        self.sse(0xF2, 0x58, dst.0, Self::xr(src), false);
    }

    pub fn mulsd(&mut self, dst: X, src: X) {
        self.sse(0xF2, 0x59, dst.0, Self::xr(src), false);
    }

    pub fn subsd(&mut self, dst: X, src: X) {
        self.sse(0xF2, 0x5C, dst.0, Self::xr(src), false);
    }

    pub fn divsd(&mut self, dst: X, src: X) {
        self.sse(0xF2, 0x5E, dst.0, Self::xr(src), false);
    }

    /// cvtsd2ss (rounds per MXCSR: nearest by default).
    pub fn cvtsd2ss(&mut self, dst: X, src: X) {
        self.sse(0xF2, 0x5A, dst.0, Self::xr(src), false);
    }

    pub fn cvtss2sd(&mut self, dst: X, src: X) {
        self.sse(0xF3, 0x5A, dst.0, Self::xr(src), false);
    }

    /// cvttsd2si r64, xmm (truncates; 0x8000_0000_0000_0000 when out of range).
    pub fn cvttsd2si64(&mut self, dst: R, src: X) {
        self.sse(0xF2, 0x2C, dst.0, Self::xr(src), true);
    }

    /// cvtsd2si r64, xmm (rounds per MXCSR: nearest even by default).
    pub fn cvtsd2si64(&mut self, dst: R, src: X) {
        self.sse(0xF2, 0x2D, dst.0, Self::xr(src), true);
    }

    /// ucomisd xmm, xmm.
    pub fn ucomisd(&mut self, a: X, b: X) {
        self.sse(0x66, 0x2E, a.0, Self::xr(b), false);
    }

    /// vfmadd231sd dst, a, b: dst = a * b + dst (one rounding).
    pub fn vfmadd231sd(&mut self, dst: X, a: X, b: X) {
        // VEX.LIG.66.0F38.W1 B9 /r
        let r = (!(dst.0 >> 3) & 1) << 7;
        let xb = 1 << 6 | (!(b.0 >> 3) & 1) << 5;
        self.b(0xC4);
        self.b(r | xb | 0x02);
        self.b(0x80 | (!a.0 & 15) << 3 | 0x01);
        self.b(0xB9);
        self.b(0xC0 | (dst.0 & 7) << 3 | (b.0 & 7));
    }
}
