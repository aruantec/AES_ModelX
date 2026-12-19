//! Integer execution for the i960KB. Intel 80960KB Programmer's Reference
//! Manual, sections 4, 7, 11 and appendices A and B. Little-endian bus.
//! Timing counts retired instructions. Unimplemented operations stop execution.
use serde::{Deserialize, Serialize};
pub trait Bus {
    fn read(&mut self, addr: u32, size: usize) -> Result<u32, String>;
    fn write(&mut self, addr: u32, size: usize, value: u32) -> Result<(), String>;
}
#[derive(Default, Serialize, Deserialize, Clone)]
pub struct Cpu {
    pub ip: u32,
    pub regs: [u32; 32],
    pub ac: u32,
    pub pc: u32,
    pub icr: u32,
    fp: [f64; 4],
    pub tc: u32,
    pub sat: u32,
    pub prcb: u32,
    pub retired: u64,
    // Three suspended local windows plus the current one. Flush only when
    // requested or evicted. Early boot can call before a RAM stack exists.
    windows: [([u32; 16], u32); 3],
    depth: usize,
}
fn sign(v: u32, bits: u32) -> u32 {
    (((v << (32 - bits)) as i32) >> (32 - bits)) as u32
}
fn compare(a: u32, b: u32, signed: bool) -> u32 {
    let key = if signed { 1 << 31 } else { 0 };
    match (a ^ key).cmp(&(b ^ key)) {
        std::cmp::Ordering::Less => 4,
        std::cmp::Ordering::Greater => 1,
        _ => 2,
    }
}
impl Cpu {
    pub fn reset(bus: &mut impl Bus) -> Result<Self, String> {
        let sat = bus.read(0, 4)?;
        let prcb = bus.read(4, 4)?;
        let ip = bus.read(12, 4)?;
        let mut cpu = Self {
            sat,
            prcb,
            ip,
            pc: 0x001f2002,
            icr: 0xff000000,
            ac: 0x3b001000,
            ..Default::default()
        };
        cpu.regs[31] = bus.read(prcb.wrapping_add(24), 4)? & !63;
        cpu.regs[1] = cpu.regs[31].wrapping_add(64);
        Ok(cpu)
    }
    fn cond(&self, op: u32) -> bool {
        let mask = op & 7;
        if mask == 0 {
            self.ac & 7 == 0
        } else {
            self.ac & mask != 0
        }
    }
    fn flags(&mut self, cc: u32) {
        self.ac = (self.ac & !7) | (cc & 7)
    }
    fn fetch(&mut self, bus: &mut impl Bus) -> Result<u32, String> {
        if self.ip & 3 != 0 {
            return Err("unaligned instruction fetch".into());
        }
        let v = bus.read(self.ip, 4)?;
        self.ip = self.ip.wrapping_add(4);
        Ok(v)
    }
    fn spill(&mut self, bus: &mut impl Bus) -> Result<(), String> {
        let (words, addr) = self.windows[0];
        for (i, w) in words.iter().enumerate() {
            bus.write(addr.wrapping_add(i as u32 * 4), 4, *w)?;
        }
        self.windows.rotate_left(1);
        self.depth -= 1;
        Ok(())
    }
    pub fn interrupt(&mut self, bus: &mut impl Bus, vector: u8) -> Result<bool, String> {
        let priority = u32::from(vector) >> 3;
        if vector < 8 || (priority <= ((self.pc >> 16) & 31) && priority != 31) {
            return Ok(false);
        }
        let table = bus.read(self.prcb.wrapping_add(20), 4)?;
        let handler = bus.read(table.wrapping_add(4 + 4 * u32::from(vector)), 4)?;
        let stack = if self.pc & 0x2000 != 0 {
            self.regs[1]
        } else {
            bus.read(self.prcb.wrapping_add(24), 4)?
        };
        let frame = stack.wrapping_add(64 + 63) & !63;
        bus.write(frame.wrapping_sub(16), 4, self.pc)?;
        bus.write(frame.wrapping_sub(12), 4, self.ac)?;
        bus.write(frame.wrapping_sub(8), 4, vector as u32)?;
        self.enter(bus, handler, frame)?;
        self.regs[0] |= 7;
        self.pc = (self.pc & !0x001f0401) | 0x2002 | (priority << 16);
        Ok(true)
    }
    fn call(&mut self, bus: &mut impl Bus, dst: u32) -> Result<(), String> {
        self.enter(bus, dst, self.regs[1].wrapping_add(63) & !63)
    }
    fn enter(&mut self, bus: &mut impl Bus, dst: u32, frame: u32) -> Result<(), String> {
        let old = self.regs[31];
        if self.depth == self.windows.len() {
            self.spill(bus)?;
        }
        self.regs[2] = self.ip;
        self.windows[self.depth] = (self.regs[..16].try_into().unwrap(), old);
        self.depth += 1;
        self.regs[..16].fill(0);
        self.regs[0] = old;
        self.regs[31] = frame;
        self.regs[1] = frame.wrapping_add(64);
        self.ip = dst & !3;
        Ok(())
    }
    fn ret(&mut self, bus: &mut impl Bus) -> Result<(), String> {
        let frame = self.regs[0] & !63;
        match self.regs[0] & 7 {
            0 => {}
            7 => {
                let fp = self.regs[31];
                self.pc = bus.read(fp.wrapping_sub(16), 4)?;
                self.ac = bus.read(fp.wrapping_sub(12), 4)?;
            }
            _ => return Err(format!("unsupported return status {}", self.regs[0] & 7)),
        }
        if self.depth > 0 && self.windows[self.depth - 1].1 == frame {
            self.depth -= 1;
            self.regs[..16].copy_from_slice(&self.windows[self.depth].0);
        } else {
            while self.depth > 0 {
                self.spill(bus)?;
            }
            for i in 0..16 {
                self.regs[i as usize] = bus.read(frame.wrapping_add(i * 4), 4)?
            }
        }
        self.regs[31] = frame;
        self.ip = self.regs[2] & !3;
        Ok(())
    }
    fn address(&mut self, bus: &mut impl Bus, w: u32) -> Result<u32, String> {
        let mode = w >> 10 & 15;
        let base = self.regs[(w as usize >> 14) & 31];
        let index = self.regs[w as usize & 31] << ((w >> 7) & 7);
        let disp = if mode == 5 || mode >= 12 {
            self.fetch(bus)?
        } else {
            0
        };
        Ok(match mode {
            0..=3 => w & 4095,
            4 => base,
            5 => self.ip.wrapping_add(disp),
            7 => base.wrapping_add(index),
            8..=11 => base.wrapping_add(w & 4095),
            12 => disp,
            13 => base.wrapping_add(disp),
            14 => index.wrapping_add(disp),
            15 => base.wrapping_add(index).wrapping_add(disp),
            _ => return Err("reserved addressing mode".into()),
        })
    }
    fn memory(&mut self, bus: &mut impl Bus, op: u32, w: u32, d: usize) -> Result<(), String> {
        let addr = self.address(bus, w)?;
        let (size, count) = match op {
            0x84 => {
                self.ip = addr & !3;
                return Ok(());
            }
            0x85 => {
                self.regs[d] = self.ip;
                self.ip = addr & !3;
                return Ok(());
            }
            0x86 => return self.call(bus, addr),
            0x8c => {
                self.regs[d] = addr;
                return Ok(());
            }
            0x80 | 0x82 | 0xc0 | 0xc2 => (1, 1),
            0x88 | 0x8a | 0xc8 | 0xca => (2, 1),
            0x90 | 0x92 => (4, 1),
            0x98 | 0x9a => (4, 2),
            0xa0 | 0xa2 => (4, 3),
            0xb0 | 0xb2 => (4, 4),
            _ => return Err(format!("unsupported memory operation {op:02x}")),
        };
        if d + count > 32 {
            return Err("invalid transfer register".into());
        }
        for i in 0..count {
            let at = addr.wrapping_add(i as u32 * 4);
            if op & 2 != 0 {
                bus.write(at, size, self.regs[d + i])?
            } else {
                let x = bus.read(at, size)?;
                self.regs[d + i] = if op >= 0xc0 {
                    sign(x, size as u32 * 8)
                } else {
                    x
                }
            }
        }
        Ok(())
    }
    pub fn step(&mut self, bus: &mut impl Bus) -> Result<(), String> {
        let ip = self.ip;
        let w = self.fetch(bus)?;
        let op = w >> 24;
        let d = (w as usize >> 19) & 31;
        let r = (w as usize >> 14) & 31;
        let target = ip.wrapping_add(sign(w & 0x00ff_fffc, 24));
        match op {
            0x08 => self.ip = target,
            0x09 => self.call(bus, target)?,
            0x0a => self.ret(bus)?,
            0x0b => {
                self.regs[30] = self.ip;
                self.ip = target
            }
            0x10..=0x17 => {
                if self.cond(op) {
                    self.ip = target
                }
            }
            0x18..=0x1f => {
                if self.cond(op) {
                    return Err("conditional fault".into());
                }
            }
            0x20..=0x27 => self.regs[d] = u32::from(self.cond(op)),
            0x30..=0x3f => {
                let x = if w & 0x2000 != 0 {
                    d as u32
                } else {
                    self.regs[d]
                };
                let y = self.regs[r];
                let branch = if matches!(op, 0x30 | 0x37) {
                    let bit = (y >> (x & 31)) & 1 != 0;
                    self.flags(if bit { 2 } else { 0 });
                    bit == (op == 0x37)
                } else {
                    self.flags(compare(x, y, op >= 0x38));
                    self.cond(op)
                };
                if branch {
                    self.ip = ip.wrapping_add(sign(w & 0x1ffc, 13))
                }
            }
            0x58..=0x7f => self.reg(bus, w, d, r)?,
            0x80..=0xca => self.memory(bus, op, w, d)?,
            _ => return Err(format!("unsupported instruction class {op:02x}")),
        }
        self.retired = self.retired.wrapping_add(1);
        Ok(())
    }
    pub(crate) fn valid_state(&self) -> bool {
        self.depth <= self.windows.len() && self.ip & 3 == 0
    }
    // Extended operands occupy three words, with an explicit integer bit.
    // Keep all payload bits on direct register transfers. Only convert
    // when crossing the boundary of the host floating-point registers.
    fn extended(&mut self, k: u32, w: u32, d: usize, r: usize, s: usize) -> Result<(), String> {
        let read = |reg: usize, mode: u32| -> Result<[u32; 3], String> {
            if w & mode == 0 {
                if reg & 3 != 0 {
                    return Err("unaligned extended operand".into());
                }
                return Ok([
                    self.regs[reg],
                    self.regs[reg + 1],
                    self.regs[reg + 2] & 0xffff,
                ]);
            }
            let v = match reg {
                0..=3 => self.fp[reg],
                16 => 0.,
                22 => 1.,
                _ => return Err("invalid extended operand".into()),
            };
            let bits = v.to_bits();
            let frac = bits & ((1 << 52) - 1);
            let (mant, exp) = match (bits >> 52) & 2047 {
                0 if frac == 0 => (0, 0),
                0 => {
                    let shift = frac.leading_zeros();
                    (frac << shift, 16383 - 1022 + 11 - shift)
                }
                2047 => ((1 << 63) | (frac << 11), 0x7fff),
                e => ((1 << 63) | (frac << 11), e as u32 + 16383 - 1023),
            };
            Ok([
                mant as u32,
                (mant >> 32) as u32,
                exp | ((bits >> 48) as u32 & 0x8000),
            ])
        };
        let mut words = read(s, 0x800)?;
        if matches!(k, 0x6e2 | 0x6e3) {
            words[2] = (words[2] & 0x7fff) | ((read(r, 0x1000)?[2] & 0x8000) ^ ((k & 1) << 15));
        }
        if w & 0x2000 == 0 {
            if d & 3 != 0 {
                return Err("unaligned extended result".into());
            }
            self.regs[d..d + 3].copy_from_slice(&words);
        } else {
            let exponent = (words[2] & 0x7fff) as i32;
            let significand = words[0] as u64 | (words[1] as u64) << 32;
            let magnitude = match exponent {
                0x7fff if significand == 1 << 63 => f64::INFINITY,
                0x7fff => f64::NAN,
                0..=15360 => {
                    (significand as f64 / (1u64 << 63) as f64)
                        * 2f64.powi((exponent - 16383 + 1022).max(-1075))
                        * f64::MIN_POSITIVE
                }
                _ => (significand as f64 / (1u64 << 63) as f64) * 2f64.powi(exponent - 16383),
            };
            *self.fp.get_mut(d).ok_or("invalid extended result")? = if words[2] & 0x8000 != 0 {
                -magnitude
            } else {
                magnitude
            };
        }
        Ok(())
    }
    // Host double precision is an approximation of the KB extended registers.
    // The global/local destination format still controls rounding and size.
    fn float(&mut self, k: u32, w: u32, d: usize, r: usize, s: usize) -> Result<(), String> {
        let wide = matches!(k,0x690..=0x69f|0x6d9|0x79b..=0x79f|0x676);
        let source = |idx: usize, flag: u32| -> Result<f64, String> {
            if w & flag != 0 {
                return match idx {
                    0..=3 => Ok(self.fp[idx]),
                    16 => Ok(0.),
                    22 => Ok(1.),
                    _ => Err("invalid FP operand".into()),
                };
            }
            if wide {
                if idx & 1 != 0 {
                    return Err("unaligned long real".into());
                }
                Ok(f64::from_bits(
                    self.regs[idx] as u64 | (self.regs[idx + 1] as u64) << 32,
                ))
            } else {
                Ok(f32::from_bits(self.regs[idx]) as f64)
            }
        };
        let round = |x: f64| match self.ac >> 30 {
            0 => x.round_ties_even(),
            1 => x.floor(),
            2 => x.ceil(),
            _ => x.trunc(),
        };
        let x = match k {
            0x674..=0x677 if w & 0x800 != 0 => s as f64,
            0x675 if s & 1 == 0 => (self.regs[s] as i64 | ((self.regs[s + 1] as i64) << 32)) as f64,
            0x675 => return Err("unaligned long integer".into()),
            0x674 | 0x676 | 0x677 => self.regs[s] as i32 as f64,
            _ => source(s, 0x800)?,
        };
        let y = || source(r, 0x1000);
        let value = match k {
            0x674 | 0x675 | 0x6c9 | 0x6d9 => x,
            0x676 | 0x677 => y()? * 2f64.powi((x as i32).clamp(-2048, 2048)),
            0x680 | 0x690 => y()?.atan2(x),
            0x681 | 0x691 => y()? * (1. + x).log2(),
            0x682 | 0x692 => y()? * x.log2(),
            0x683 | 0x693 => y()? % x,
            0x684 | 0x685 | 0x694 | 0x695 => {
                use std::cmp::Ordering::*;
                let cc = match x.partial_cmp(&y()?) {
                    Some(Greater) => 1,
                    Some(Equal) => 2,
                    Some(Less) => 4,
                    None => 0,
                };
                self.flags(cc);
                return Ok(());
            }
            0x688 | 0x698 => x.sqrt(),
            0x689 | 0x699 => x.exp2() - 1.,
            0x68a | 0x69a => x.abs().log2().floor(),
            0x68b | 0x69b => round(x),
            0x68c | 0x69c => x.sin(),
            0x68d | 0x69d => x.cos(),
            0x68e | 0x69e => x.tan(),
            0x6c0..=0x6c3 => {
                let value = if k & 2 != 0 { x.trunc() } else { round(x) };
                if k & 1 != 0 {
                    if d & 1 != 0 {
                        return Err("unaligned long result".into());
                    }
                    let bits = value as i64;
                    self.regs[d] = bits as u32;
                    self.regs[d + 1] = (bits >> 32) as u32;
                } else {
                    self.regs[d] = value as i32 as u32;
                }
                return Ok(());
            }
            0x78b | 0x79b => y()? / x,
            0x78c | 0x79c => y()? * x,
            0x78d | 0x79d => y()? - x,
            0x78f | 0x79f => y()? + x,
            _ => return Err(format!("unimplemented FP operation {k:03x}")),
        };
        if w & 0x2000 != 0 {
            *self.fp.get_mut(d).ok_or("invalid FP destination")? = value;
        } else if wide {
            if d & 1 != 0 {
                return Err("unaligned FP result".into());
            }
            let bits = value.to_bits();
            self.regs[d] = bits as u32;
            self.regs[d + 1] = (bits >> 32) as u32;
        } else {
            self.regs[d] = (value as f32).to_bits();
        }
        Ok(())
    }
    fn reg(&mut self, bus: &mut impl Bus, w: u32, d: usize, r: usize) -> Result<(), String> {
        let k = (w >> 24) << 4 | (w >> 7 & 15);
        let s = w as usize & 31;
        let a = if w & 0x800 != 0 {
            s as u32
        } else {
            self.regs[s]
        };
        let b = if w & 0x1000 != 0 {
            r as u32
        } else {
            self.regs[r]
        };
        let c = self.regs[d];
        let bit = 1u32 << (a & 31);
        let v = match k {
            0x6e1..=0x6e3 | 0x6e9 => return self.extended(k, w, d, r, s),
            0x674..=0x677 | 0x680..=0x69f | 0x6c0..=0x6d9 | 0x78b..=0x79f => {
                return self.float(k, w, d, r, s);
            }
            0x580 => b ^ bit,
            0x581 => a & b,
            0x582 => !a & b,
            0x583 => b | bit,
            0x584 => a & !b,
            0x586 => a ^ b,
            0x587 => a | b,
            0x588 => !(a | b),
            0x589 => !(a ^ b),
            0x58a => !a,
            0x58b => !a | b,
            0x58c => b & !bit,
            0x58d => a | !b,
            0x58e => !(a & b),
            0x58f => {
                if self.ac & 2 != 0 {
                    b | bit
                } else {
                    b & !bit
                }
            }
            0x590 | 0x591 => b.wrapping_add(a),
            0x592 | 0x593 => b.wrapping_sub(a),
            0x598 => b.checked_shr(a).unwrap_or(0),
            0x59a => {
                if a >= 32 {
                    0
                } else {
                    ((b as i32 as i64) / (1i64 << a)) as u32
                }
            }
            0x59b => ((b as i32) >> a.min(31)) as u32,
            0x59c | 0x59e => b.checked_shl(a).unwrap_or(0),
            0x59d => b.rotate_left(a),
            0x5a0..=0x5a7 => {
                let cc = compare(a, b, k & 1 != 0);
                if matches!(k, 0x5a2 | 0x5a3) {
                    if self.ac & 4 == 0 {
                        self.flags(if cc == 1 { 1 } else { 2 })
                    }
                } else {
                    self.flags(cc)
                }
                if k < 0x5a4 {
                    return Ok(());
                } else if k < 0x5a6 {
                    b.wrapping_add(1)
                } else {
                    b.wrapping_sub(1)
                }
            }
            0x5ac => {
                self.flags(if (a ^ b).to_le_bytes().contains(&0) {
                    2
                } else {
                    0
                });
                return Ok(());
            }
            0x5ae => {
                self.flags(if b & bit != 0 { 2 } else { 0 });
                return Ok(());
            }
            0x5b0 | 0x5b2 => {
                let addend = if k == 0x5b0 { a } else { !a };
                let carry = (self.ac >> 1) & 1;
                let out = (b as u64) + (addend as u64) + carry as u64;
                let signed = (b as i32 as i64) + (addend as i32 as i64) + carry as i64;
                self.flags(((out >> 32) as u32) * 2 + u32::from(i32::try_from(signed).is_err()));
                out as u32
            }
            0x5cc | 0x5dc | 0x5ec | 0x5fc => {
                let n = ((k >> 4) & 3) as usize + 1;
                if d + n > 32 {
                    return Err("invalid move destination".into());
                }
                if w & 0x800 != 0 {
                    self.regs[d..d + n].fill(a)
                } else if s + n <= 32 {
                    self.regs.copy_within(s..s + n, d)
                } else {
                    return Err("invalid move source".into());
                }
                return Ok(());
            }
            0x600..=0x602 => {
                let n = 1 << (k - 0x600);
                let mut words = [0; 4];
                for i in 0..n {
                    words[i as usize] = bus.read(b.wrapping_add(4 * i), 4)?
                }
                if a == 0xff000004 && n == 1 {
                    self.icr = words[0];
                } else if a == 0xff000010 && n == 4 && words[0] >> 24 == 0x93 {
                    self.depth = 0;
                    self.sat = words[1];
                    self.prcb = words[2];
                    self.ip = words[3] & !3;
                    self.regs[31] = bus.read(self.prcb.wrapping_add(24), 4)? & !63;
                    self.regs[1] = self.regs[31].wrapping_add(64);
                } else {
                    for i in 0..n {
                        bus.write(a.wrapping_add(4 * i), 4, words[i as usize])?
                    }
                }
                self.flags(2);
                return Ok(());
            }
            0x610 | 0x612 | 0x615 => {
                let old = if k == 0x615 && a == 0xff000004 {
                    self.icr
                } else {
                    bus.read(a, 4)?
                };
                if k == 0x610 {
                    bus.write(a, 4, (old & !b) | (c & b))?
                } else if k == 0x612 {
                    bus.write(a, 4, old.wrapping_add(b))?
                } else {
                    self.flags(2)
                }
                old
            }
            0x640 | 0x641 => {
                let bits = if k == 0x640 { !a } else { a };
                self.flags(if bits != 0 { 2 } else { 0 });
                31u32.wrapping_sub(bits.leading_zeros())
            }
            0x645 | 0x654 | 0x655 => {
                let (state, mask, val) = match k {
                    0x645 => (&mut self.ac, a, b),
                    0x654 => (&mut self.tc, a, b),
                    _ => (&mut self.pc, b, c),
                };
                let old = *state;
                *state = (old & !mask) | (val & mask);
                old
            }
            0x650 => c & !a | b & a,
            0x651 => (c >> (a & 31)) & (!(u32::MAX.checked_shl(b).unwrap_or(0))),
            0x66d => {
                while self.depth > 0 {
                    self.spill(bus)?;
                }
                return Ok(());
            }
            0x66b..=0x66c | 0x66f => return Ok(()),
            0x670 if d < 31 => {
                let prod = (a as u64) * (b as u64);
                self.regs[d + 1] = (prod >> 32) as u32;
                prod as u32
            }
            0x671 if d < 31 && r < 31 && a != 0 => {
                let q = b as u64 | ((self.regs[r + 1] as u64) << 32);
                self.regs[d + 1] = (q / a as u64) as u32;
                (q % a as u64) as u32
            }
            0x701 | 0x741 => a.wrapping_mul(b),
            0x708 | 0x70b | 0x748 | 0x749 | 0x74b if a == 0 => {
                return Err("division by zero".into());
            }
            0x708 => b % a,
            0x70b => b / a,
            0x748 => (b as i32).wrapping_rem(a as i32) as u32,
            0x749 => {
                let rem = (b as i32).wrapping_rem(a as i32);
                if rem != 0 && (rem < 0) != ((a as i32) < 0) {
                    (rem as u32).wrapping_add(a)
                } else {
                    rem as u32
                }
            }
            0x74b => (b as i32).wrapping_div(a as i32) as u32,
            _ => return Err(format!("unimplemented register class {k:03x}")),
        };
        self.regs[d] = v;
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    struct Ram([u8; 1024]);
    impl Bus for Ram {
        fn read(&mut self, a: u32, n: usize) -> Result<u32, String> {
            let mut buf = [0; 4];
            buf[..n].copy_from_slice(&self.0[a as usize..a as usize + n]);
            Ok(u32::from_le_bytes(buf))
        }
        fn write(&mut self, a: u32, n: usize, v: u32) -> Result<(), String> {
            self.0[a as usize..a as usize + n].copy_from_slice(&v.to_le_bytes()[..n]);
            Ok(())
        }
    }
    #[test]
    fn local_frame_and_branch() {
        let mut bus = Ram([0; 1024]);
        bus.write(12, 4, 0x100).unwrap();
        bus.write(24, 4, 0x200).unwrap();
        let mut cpu = Cpu::reset(&mut bus).unwrap();
        for (i, w) in [0x09000010, 0x0800000c, 0, 0, 0x0a000000]
            .into_iter()
            .enumerate()
        {
            bus.write(0x100 + i as u32 * 4, 4, w).unwrap()
        }
        cpu.regs[3] = 43;
        cpu.step(&mut bus).unwrap();
        assert_eq!(cpu.regs[31], 0x240);
        cpu.regs[3] = 123;
        cpu.step(&mut bus).unwrap();
        assert_eq!(cpu.ip, 0x104);
        assert_eq!(cpu.regs[3], 43);
        cpu.step(&mut bus).unwrap();
        assert_eq!(cpu.ip, 0x110);
    }
    #[test]
    fn interrupt_nested_and_return() {
        let mut bus = Ram([0; 1024]);
        bus.write(20, 4, 0x80).unwrap();
        bus.write(24, 4, 0x200).unwrap();
        bus.write(0x80 + 4 + 4 * 32, 4, 0x100).unwrap();
        bus.write(0x80 + 4 + 4 * 48, 4, 0x120).unwrap();
        let mut cpu = Cpu {
            ip: 0x140,
            pc: 0,
            ac: 5,
            ..Cpu::default()
        };
        cpu.regs[31] = 0x180;
        cpu.regs[1] = 0x1c0;
        assert!(cpu.interrupt(&mut bus, 32).unwrap());
        assert_eq!(cpu.ip, 0x100);
        assert!(!cpu.interrupt(&mut bus, 32).unwrap());
        assert!(cpu.interrupt(&mut bus, 48).unwrap());
        cpu.ret(&mut bus).unwrap();
        assert_eq!(cpu.ip, 0x100);
        cpu.ret(&mut bus).unwrap();
        assert_eq!((cpu.ip, cpu.pc, cpu.ac, cpu.regs[1]), (0x140, 0, 5, 0x1c0));
    }
    #[test]
    fn extended_transfers_and_sign() {
        let mut c = Cpu::default();
        c.regs[4..7].copy_from_slice(&[42, 0xc0000000, 0xaaaa_c000]);
        c.extended(0x6e9, 0, 8, 0, 4).unwrap();
        assert_eq!(&c.regs[8..11], &[42, 0xc0000000, 0xc000]);
        c.extended(0x6e1, 0x2000, 1, 0, 8).unwrap();
        assert_eq!(c.fp[1], -3.);
        c.extended(0x6e3, 0x1800, 12, 1, 1).unwrap();
        assert_eq!(&c.regs[12..15], &[0, 0xc0000000, 0x4000]);
        assert!(c.extended(0x6e1, 0, 31, 0, 4).is_err());
    }
    #[test]
    fn fp_literals_registers_and_rounding() {
        let mut cpu = Cpu::default();
        cpu.regs[4] = (-8i32) as u32;
        cpu.float(0x674, 0x2000, 0, 0, 4).unwrap();
        cpu.float(0x78f, 0x1800, 6, 0, 22).unwrap();
        assert_eq!(f32::from_bits(cpu.regs[6]), -7.);
        cpu.regs[8] = 2.5f32.to_bits();
        cpu.float(0x6c0, 0, 9, 0, 8).unwrap();
        assert_eq!(cpu.regs[9], 2);
        cpu.float(0x78d, 0, 11, 8, 6).unwrap();
        assert_eq!(f32::from_bits(cpu.regs[11]), 9.5);
    }
    #[test]
    fn arithmetic_and_memory() {
        let mut cpu = Cpu::default();
        let mut b = Ram([0; 1024]);
        for (i, w) in [
            0x59001803 | (7 << 14) | (4 << 19),
            0x92200100,
            0x90280100,
            0x5a000800 | (5 << 14) | 10,
            0x12000010,
        ]
        .into_iter()
        .enumerate()
        {
            b.write(i as u32 * 4, 4, w).unwrap()
        }
        for _ in 0..5 {
            cpu.step(&mut b).unwrap()
        }
        assert_eq!(cpu.regs[5], 10);
        assert_eq!(b.0[256], 10);
        assert_eq!(cpu.ip, 32);
        assert_eq!(cpu.ac & 7, 2);
    }
}
