//! Differential tests: the same programs through the interpreter loop
//! (`run_interp`) and the recompiler (`run_jit`) must leave identical CPU
//! state (everything a savestate holds) and memory, at every run boundary.

use super::super::*;

const RAM: usize = 1 << 20;
const ROM_BASE: u32 = 0xFFF0_0000;
const MMIO: u32 = 0xC000_0000;

/// 1 MiB RAM at 0, 64 KiB ROM at the high vectors, a small device at
/// 0xC000_0000: +0 reads a counter, +4 copies the word at RAM 0x9000 to
/// the written RAM address ("DMA"), +8 sets the interrupt line, +0xC
/// schedules an event (the line goes high) after the written cycles.
#[derive(Clone)]
struct TBus {
    ram: Vec<u8>,
    rom: Vec<u8>,
    counter: u32,
    irq: bool,
    event: u64,
    now: u64,
    generation: u64,
    log: Vec<(u64, u32, bool, u64)>,
}

impl TBus {
    fn new() -> Self {
        TBus {
            ram: vec![0; RAM],
            rom: vec![0; 1 << 16],
            counter: 0,
            irq: false,
            event: u64::MAX,
            now: 0,
            generation: 0,
            log: Vec::new(),
        }
    }

    fn put(&mut self, a: u32, words: &[u32]) {
        for (i, w) in words.iter().enumerate() {
            let at = a + 4 * i as u32;
            if at >= ROM_BASE {
                let o = (at - ROM_BASE) as usize;
                self.rom[o..o + 4].copy_from_slice(&w.to_be_bytes());
            } else {
                self.ram[at as usize..at as usize + 4].copy_from_slice(&w.to_be_bytes());
            }
        }
    }

    fn rd(&mut self, a: u32, n: usize) -> u64 {
        if (a as usize) + n <= RAM {
            return self.ram[a as usize..a as usize + n]
                .iter()
                .fold(0, |v, &b| v << 8 | b as u64);
        }
        if a >= ROM_BASE {
            let o = (a - ROM_BASE) as usize;
            if o + n <= self.rom.len() {
                return self.rom[o..o + n].iter().fold(0, |v, &b| v << 8 | b as u64);
            }
        }
        self.log.push((self.now, a, false, 0));
        if a & !3 == MMIO {
            self.counter += 1;
            return self.counter as u64;
        }
        0
    }

    fn wr(&mut self, a: u32, n: usize, v: u64) {
        if (a as usize) + n <= RAM {
            for i in 0..n {
                self.ram[a as usize + i] = (v >> (8 * (n - 1 - i))) as u8;
            }
            return;
        }
        self.log.push((self.now, a, true, v));
        match a & !3 {
            x if x == MMIO + 4 => {
                let d = (v as u32 & 0xF_FFFC) as usize;
                let w: [u8; 4] = self.ram[0x9000..0x9004].try_into().unwrap();
                self.ram[d..d + 4].copy_from_slice(&w);
                self.generation += 1;
            }
            x if x == MMIO + 8 => self.irq = v != 0,
            x if x == MMIO + 0xC => self.event = self.now + (v & 0xFFF),
            _ => {}
        }
    }
}

impl Bus for TBus {
    fn read8(&mut self, a: u32) -> u8 {
        self.rd(a, 1) as u8
    }
    fn read16(&mut self, a: u32) -> u16 {
        self.rd(a, 2) as u16
    }
    fn read32(&mut self, a: u32) -> u32 {
        self.rd(a, 4) as u32
    }
    fn read64(&mut self, a: u32) -> u64 {
        self.rd(a, 8)
    }
    fn write8(&mut self, a: u32, v: u8) {
        self.wr(a, 1, v as u64)
    }
    fn write16(&mut self, a: u32, v: u16) {
        self.wr(a, 2, v as u64)
    }
    fn write32(&mut self, a: u32, v: u32) {
        self.wr(a, 4, v as u64)
    }
    fn write64(&mut self, a: u32, v: u64) {
        self.wr(a, 8, v)
    }
}

impl Host for TBus {
    fn sync(&mut self, cycles: u64) {
        self.now = cycles;
        if cycles >= self.event {
            self.event = u64::MAX;
            self.irq = true;
        }
    }
    fn next_event(&self) -> u64 {
        self.event
    }
    fn irq_line(&self) -> Option<bool> {
        Some(self.irq)
    }
    fn ram(&mut self) -> (*mut u8, usize) {
        (self.ram.as_mut_ptr(), self.ram.len())
    }
    fn ram_generation(&self) -> u64 {
        self.generation
    }
    fn code_is_static(&self, pa: u32) -> bool {
        pa >= ROM_BASE
    }
}

// ---- encoders -------------------------------------------------------------------

fn d(op: u32, t: u32, a: u32, imm: i32) -> u32 {
    op << 26 | t << 21 | a << 16 | (imm as u32 & 0xFFFF)
}
fn x(t: u32, a: u32, b: u32, xo: u32, rc: u32) -> u32 {
    31 << 26 | t << 21 | a << 16 | b << 11 | xo << 1 | rc
}
fn xo(t: u32, a: u32, b: u32, oe: u32, op: u32, rc: u32) -> u32 {
    31 << 26 | t << 21 | a << 16 | b << 11 | oe << 10 | op << 1 | rc
}
fn rlw(op: u32, a: u32, s: u32, sh: u32, mb: u32, me: u32, rc: u32) -> u32 {
    op << 26 | s << 21 | a << 16 | sh << 11 | mb << 6 | me << 1 | rc
}
fn fa(op: u32, t: u32, a: u32, b: u32, c: u32, x: u32, rc: u32) -> u32 {
    op << 26 | t << 21 | a << 16 | b << 11 | c << 6 | x << 1 | rc
}
fn fx(t: u32, a: u32, b: u32, x: u32, rc: u32) -> u32 {
    63 << 26 | t << 21 | a << 16 | b << 11 | x << 1 | rc
}
fn bc(bo: u32, bi: u32, disp: i32, lk: u32) -> u32 {
    16 << 26 | bo << 21 | bi << 16 | (disp as u32 & 0xFFFC) | lk
}
fn b(disp: i32, lk: u32) -> u32 {
    18 << 26 | (disp as u32 & 0x03FF_FFFC) | lk
}
fn spr(n: u32) -> u32 {
    (n & 31) << 16 | (n >> 5) << 11
}
fn mtspr(n: u32, s: u32) -> u32 {
    31 << 26 | s << 21 | spr(n) | 467 << 1
}
fn mfspr(t: u32, n: u32) -> u32 {
    31 << 26 | t << 21 | spr(n) | 339 << 1
}
fn li(t: u32, v: i32) -> u32 {
    d(14, t, 0, v)
}
fn lis(t: u32, v: u32) -> u32 {
    d(15, t, 0, (v >> 16) as i32)
}
fn ori(a: u32, s: u32, v: u32) -> u32 {
    d(24, s, a, v as i32)
}
const RFI: u32 = 19 << 26 | 50 << 1;
const SC: u32 = 17 << 26 | 2;

/// lis + ori: `r` = v.
fn load32(r: u32, v: u32) -> [u32; 2] {
    [lis(r, v), ori(r, r, v & 0xFFFF)]
}

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn below(&mut self, n: u32) -> u32 {
        (self.next() % n as u64) as u32
    }
    fn reg(&mut self) -> u32 {
        // r3..r25 (r2 = data base, r26 = handlers, r27-r29 = templates).
        3 + self.below(23)
    }
}

/// Exception handlers at the low vectors: skip the faulting instruction
/// (program, alignment, DSI, ISI), retry with FP on, return after sc,
/// acknowledge the device interrupt, reload the decrementer; the 603 TLB
/// miss handlers load an identity mapping.
fn handlers(m: &mut TBus) {
    let skip = [mfspr(26, 26), d(14, 26, 26, 4), mtspr(26, 26), RFI];
    for v in [0x300, 0x400, 0x600, 0x700, 0xD00] {
        m.put(v, &skip);
    }
    m.put(
        0x800,
        &[mfspr(26, 27), ori(26, 26, 0x2000), mtspr(27, 26), RFI],
    );
    m.put(0xC00, &[RFI]);
    m.put(0x500, &[lis(26, MMIO), d(36, 0, 26, 8), RFI]);
    m.put(0x900, &[li(26, 700), mtspr(22, 26), RFI]);
    // TLB misses (TGPR: r0-r3 are the shadow registers here).
    let tlb = |miss: u32, load: u32| {
        [
            mfspr(0, miss),
            rlw(21, 1, 0, 0, 0, 19, 0),
            ori(1, 1, 0x182),
            mtspr(982, 1),
            x(0, 0, 0, load, 0),
            RFI,
        ]
    };
    m.put(0x1000, &tlb(980, 1010));
    m.put(0x1100, &tlb(976, 978));
    m.put(0x1200, &tlb(976, 978));
}

/// One random instruction group appended to `p` (program at `base`).
fn random_group(r: &mut Rng, p: &mut Vec<u32>, base: u32, len: usize, fp: bool) {
    let (t, a, bb) = (r.reg(), r.reg(), r.reg());
    let rc = r.below(2);
    let here = base + 4 * p.len() as u32;
    match r.below(40) {
        0 => p.push(d(
            14,
            t,
            if r.below(4) == 0 { 0 } else { a },
            r.next() as i16 as i32,
        )),
        1 => p.push(d(15, t, a, r.next() as i16 as i32)),
        2 => p.push(d(12 + rc, t, a, r.next() as i16 as i32)),
        3 => p.push(d(8, t, a, r.next() as i16 as i32)),
        4 => p.push(d(7, t, a, r.next() as i16 as i32)),
        5 => {
            let ops = [
                266, 10, 138, 234, 202, 40, 8, 136, 232, 200, 104, 235, 491, 459, 11, 75,
            ];
            let op = ops[r.below(ops.len() as u32) as usize];
            let oe = if op == 11 || op == 75 {
                0
            } else {
                (r.below(4) == 0) as u32
            };
            p.push(xo(t, a, bb, oe, op, rc));
        }
        6 => {
            let ops = [
                28, 60, 124, 284, 316, 412, 444, 476, 24, 536, 792, 26, 922, 954,
            ];
            p.push(x(a, t, bb, ops[r.below(ops.len() as u32) as usize], rc));
        }
        7 => p.push(x(a, t, r.below(32), 824, rc)),
        8 => p.push(rlw(
            20 + r.below(2),
            a,
            t,
            r.below(32),
            r.below(32),
            r.below(32),
            rc,
        )),
        9 => p.push(rlw(23, a, t, bb, r.below(32), r.below(32), rc)),
        10 => p.push(d(24 + r.below(6), t, a, r.next() as i32 & 0xFFFF)),
        11 => p.push(x(
            r.below(8) << 2,
            a,
            bb,
            if r.below(2) == 0 { 0 } else { 32 },
            0,
        )),
        12 => p.push(d(
            10 + r.below(2),
            r.below(8) << 2,
            a,
            r.next() as i16 as i32,
        )),
        13 => {
            let ops = [33, 129, 193, 225, 257, 289, 417, 449];
            p.push(
                19 << 26
                    | r.below(32) << 21
                    | r.below(32) << 16
                    | r.below(32) << 11
                    | ops[r.below(8) as usize] << 1,
            );
        }
        14 => p.push(19 << 26 | r.below(8) << 23 | r.below(8) << 18),
        15 => p.push(x(t, 0, 0, 19, 0)),
        16 => p.push(31 << 26 | t << 21 | r.below(256) << 12 | 144 << 1),
        17 => {
            let n = [1, 8, 9][r.below(3) as usize];
            p.push(if r.below(2) == 0 {
                mtspr(n, t)
            } else {
                mfspr(t, n)
            });
        }
        18..=21 => {
            // Loads / stores around the data area (r2), any alignment.
            let off = r.below(0x400) as i32;
            let ops = [32, 34, 40, 42, 36, 38, 44];
            let op = ops[r.below(ops.len() as u32) as usize];
            match r.below(3) {
                0 => p.push(d(op, t, 2, off)),
                1 => {
                    p.push(d(14, 29, 2, off));
                    p.push(d(op | 1, t, 29, (r.below(16) as i32) - 8));
                }
                _ => {
                    let xs = [23, 87, 279, 343, 151, 215, 407, 534, 790, 662, 918];
                    let xo_ = xs[r.below(xs.len() as u32) as usize];
                    p.push(li(29, off));
                    p.push(x(t, 2, 29, xo_, 0));
                    if r.below(2) == 0 {
                        // update form
                        let ux = [55, 119, 311, 375, 183, 247, 439];
                        p.push(d(14, 29, 2, off));
                        p.push(li(28, r.below(8) as i32));
                        p.push(x(t, 29, 28, ux[r.below(ux.len() as u32) as usize], 0));
                    }
                }
            }
        }
        22 => {
            let rd_ = 20 + r.below(12);
            let off = (r.below(0x100) as i32) & !if r.below(4) == 0 { 0 } else { 3 };
            p.push(d(46 + r.below(2), rd_, 2, off));
        }
        23..=26 if fp => {
            let (ft, fa_, fb, fc) = (r.below(32), r.below(32), r.below(32), r.below(32));
            match r.below(10) {
                0 => p.push(d(
                    48 + 2 * r.below(4),
                    ft,
                    2,
                    (r.below(0x100) as i32) & !if r.below(8) == 0 { 0 } else { 3 },
                )),
                1 => {
                    p.push(li(29, (r.below(0x100) * 4) as i32));
                    let xs = [535, 599, 663, 727, 983];
                    p.push(x(ft, 2, 29, xs[r.below(5) as usize], 0));
                }
                2..=6 => {
                    let ops = [18, 20, 21, 25, 28, 29, 30, 31];
                    p.push(fa(
                        if r.below(2) == 0 { 59 } else { 63 },
                        ft,
                        fa_,
                        fb,
                        fc,
                        ops[r.below(8) as usize],
                        rc,
                    ));
                }
                7 => {
                    let ops = [40, 72, 136, 264, 12, 14, 15, 0, 32, 583];
                    let op = ops[r.below(ops.len() as u32) as usize];
                    let t_ = if op == 0 || op == 32 {
                        r.below(8) << 2
                    } else {
                        ft
                    };
                    p.push(fx(
                        t_,
                        fa_,
                        fb,
                        op,
                        if op == 0 || op == 32 { 0 } else { rc },
                    ));
                }
                8 if r.below(3) == 0 => {
                    // mtfsfi 7,imm: the rounding mode fctiw follows.
                    p.push(63 << 26 | 7 << 23 | r.below(4) << 12 | 134 << 1);
                }
                8 => p.push(fa(63, ft, fa_, fb, fc, 23, rc)),
                _ => p.push(fa(59, ft, 0, fb, 0, 24, rc)),
            }
        }
        27 => {
            // forward conditional branch / bdnz
            let skip = 1 + r.below(4) as i32;
            let bo = [4, 12, 20, 16, 18, 0, 2, 8, 10][r.below(9) as usize];
            p.push(bc(
                bo,
                r.below(32),
                4 * (skip + 1),
                (r.below(8) == 0) as u32,
            ));
        }
        28 => {
            // a short counted loop
            p.push(li(29, 1 + r.below(5) as i32));
            p.push(mtspr(9, 29));
            p.push(d(14, t, t, 3));
            p.push(bc(16, 0, -4, 0));
        }
        29 => {
            // call / return
            p.push(b(8, 1));
            p.push(b(12, 0));
            p.push(d(14, t, t, 1));
            p.push(19 << 26 | 20 << 21 | 16 << 1);
        }
        30 => {
            // the device: read the counter, raise / lower the line, schedule an event
            p.push(lis(23, MMIO));
            match r.below(4) {
                0 => p.push(d(32, t, 23, 0)),
                1 => {
                    p.push(li(28, r.below(2) as i32));
                    p.push(d(36, 28, 23, 8));
                }
                2 => {
                    p.push(li(28, r.below(200) as i32));
                    p.push(d(36, 28, 23, 12));
                }
                _ => p.push(d(34, t, 23, 3)),
            }
        }
        31 => {
            // self-modifying code: rewrite an instruction a little ahead
            let slot = here + 4 * (6 + r.below(6));
            let word = d(14, t, t, r.below(100) as i32);
            p.extend(load32(27, word));
            p.push(d(36, 27, 0, slot as i32));
            if r.below(2) == 0 {
                p.push(x(0, 0, 27, 982, 0)); // icbi
                p.push(19 << 26 | 150 << 1); // isync
            }
        }
        32 => {
            // "DMA" a new instruction word over the program
            let slot = base + 4 * r.below(len as u32);
            p.extend(load32(27, d(14, t, t, 1)));
            p.push(d(36, 27, 0, 0x9000));
            p.push(lis(23, MMIO));
            p.extend(load32(28, slot));
            p.push(d(36, 28, 23, 4));
        }
        33 => {
            // system: sc, trap, illegal, mfmsr, FP off, tlbie, timers
            match r.below(8) {
                0 => p.push(SC),
                1 => p.push(d(3, 4, a, 0)),
                2 => p.push(0),
                3 => p.push(x(t, 0, 0, 83, 0)),
                4 => {
                    p.push(x(25, 0, 0, 83, 0));
                    p.push(rlw(21, 25, 25, 0, 19, 17, 0));
                    p.push(x(25, 0, 0, 146, 0));
                }
                5 => p.push(x(0, 0, a, 306, 0)),
                6 => p.push(31 << 26 | t << 21 | spr(268) | 371 << 1),
                _ => p.push(mfspr(t, 22)),
            }
        }
        34 => {
            let n = [26, 27, 272, 273, 18, 19][r.below(6) as usize];
            p.push(if r.below(2) == 0 {
                mtspr(n, t)
            } else {
                mfspr(t, n)
            });
        }
        35 => {
            p.push(li(29, r.below(0x400) as i32));
            p.push(x(0, 2, 29, 1014, 0));
        }
        36 => {
            p.push(li(29, (r.below(64) * 4) as i32));
            p.push(x(t, 2, 29, 20, 0));
            if r.below(2) == 0 {
                p.push(li(29, (r.below(64) * 4) as i32));
            }
            p.push(x(a, 2, 29, 150, 1));
        }
        _ => p.push(x(a, t, bb, [28, 444, 316][r.below(3) as usize], rc)),
    }
}

/// A random program at 0x1000 (looping back to its start), data at
/// 0x8000, the handlers, random registers and FP values.
fn random_machine(seed: u64, msr: u32) -> (Ppc603, TBus) {
    let mut r = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let mut m = TBus::new();
    handlers(&mut m);
    let base = 0x1000;
    let len = 200 + r.below(300) as usize;
    let mut p = Vec::new();
    while p.len() < len {
        random_group(&mut r, &mut p, base, len, true);
    }
    let back = -(4 * p.len() as i32);
    p.push(b(back, 0));
    m.put(base, &p);
    for i in 0..0x1000 {
        m.ram[0x8000 + i] = r.next() as u8;
    }
    let mut cpu = Ppc603::new(PVR_603EV, 4);
    cpu.reset();
    cpu.msr = msr;
    cpu.pc = base;
    for i in 0..32 {
        cpu.gpr[i] = r.next() as u32;
    }
    cpu.gpr[2] = 0x8000;
    let specials = [
        0,
        1 << 63,
        0x7FF0_0000_0000_0000,
        0xFFF0_0000_0000_0000,
        0x7FF8_0000_0000_0000,
        0x7FF4_0000_0000_0000,
        1,
        0x3FF0_0000_0000_0000,
        0xC000_0000_0000_0000,
        0x0010_0000_0000_0000,
        0x47EF_FFFF_E000_0000,
        0x3810_0000_0000_0000,
        0x3800_0000_0000_0000,
    ];
    for i in 0..32 {
        cpu.fpr[i] = if r.below(3) == 0 {
            specials[r.below(specials.len() as u32) as usize]
        } else {
            f64::to_bits((r.next() as i32 as f64) / ((r.below(1000) + 1) as f64))
        };
    }
    cpu.cr = r.next() as u32;
    cpu.xer = r.next() as u32 & 0xE000_007F;
    cpu.ctr = r.below(50);
    cpu.lr = base;
    cpu.dec = 300 + r.below(3000);
    (cpu, m)
}

fn state(cpu: &Ppc603, m: &TBus) -> (Vec<u8>, Vec<u8>, Vec<(u64, u32, bool, u64)>) {
    (cpu.save_state(), m.ram.clone(), m.log.clone())
}

/// Runs both loops in `chunks` steps of `step` cycles, comparing at every
/// boundary.
fn compare(name: &str, cpu: Ppc603, m: TBus, step: u64, chunks: usize) -> JitStats {
    let (mut ci, mut mi) = (cpu.clone(), m.clone());
    let (mut cj, mut mj) = (cpu, m);
    for k in 0..chunks {
        let end = ci.cycles + step;
        let ei = ci.run_interp(&mut mi, end);
        let ej = cj.run_jit(&mut mj, end);
        let (si, sj) = (state(&ci, &mi), state(&cj, &mj));
        if si != sj || ei != ej {
            let ram_diff = si.1.iter().zip(&sj.1).position(|(a, b)| a != b);
            panic!(
                "{name}: diverged in chunk {k} (end {end}): interrupts {ei}/{ej}\ninterp pc {:08X} msr {:08X} cycles {} cr {:08X} xer {:08X} lr {:08X} ctr {:08X} dec {:08X} fpscr {:08X}\njit    pc {:08X} msr {:08X} cycles {} cr {:08X} xer {:08X} lr {:08X} ctr {:08X} dec {:08X} fpscr {:08X}\ngpr diff {:?}\nfpr diff {:?}\nram diff at {:?}\nlog lens {} / {}, first log diff {:?}",
                ci.pc,
                ci.msr,
                ci.cycles,
                ci.cr,
                ci.xer,
                ci.lr,
                ci.ctr,
                ci.dec,
                ci.fpscr,
                cj.pc,
                cj.msr,
                cj.cycles,
                cj.cr,
                cj.xer,
                cj.lr,
                cj.ctr,
                cj.dec,
                cj.fpscr,
                (0..32)
                    .filter(|&i| ci.gpr[i] != cj.gpr[i])
                    .map(|i| (i, ci.gpr[i], cj.gpr[i]))
                    .collect::<Vec<_>>(),
                (0..32)
                    .filter(|&i| ci.fpr[i] != cj.fpr[i])
                    .map(|i| (i, ci.fpr[i], cj.fpr[i]))
                    .collect::<Vec<_>>(),
                ram_diff,
                si.2.len(),
                sj.2.len(),
                si.2.iter().zip(&sj.2).position(|(a, b)| a != b),
            );
        }
    }
    cj.jit_stats().unwrap_or_default()
}

#[test]
fn random_programs_match_the_interpreter() {
    let mut blocks = 0;
    for seed in 0..120 {
        let msr = MSR_FP | if seed % 3 == 0 { 0 } else { MSR_EE } | MSR_ME;
        let (mut cpu, m) = random_machine(seed, msr);
        if seed % 5 == 0 {
            cpu.tb_period = 3;
        }
        let s = compare(&format!("seed {seed}"), cpu, m, 5000 + seed * 37, 12);
        blocks += s.compiled;
        if seed % 30 == 0 {
            eprintln!("seed {seed}: {s:?}");
        }
    }
    assert!(blocks > 1000, "the recompiler translated {blocks} blocks");
}

#[test]
fn random_programs_match_with_page_translation() {
    // IR / DR on, no BATs: every fetch and access goes through the 603
    // TLBs and the miss handlers (identity mapping), PR = 0.
    for seed in 200..260 {
        let msr = MSR_FP | MSR_ME | MSR_IR | MSR_DR | if seed % 2 == 0 { MSR_EE } else { 0 };
        let (mut cpu, m) = random_machine(seed, msr);
        for i in 0..16 {
            cpu.sr[i] = 0x0010_0000 * i as u32 + 0x123;
        }
        cpu.sdr1 = 0x0004_0000;
        compare(&format!("seed {seed}"), cpu, m, 7000 + seed, 8);
    }
}

#[test]
fn random_programs_match_with_bats_and_user_mode() {
    // A BAT maps the first 128 KiB (code, data, vectors) for supervisor
    // and user; user mode makes the privileged instructions trap.
    for seed in 300..340 {
        let user = seed % 2 == 0;
        let msr = MSR_FP | MSR_ME | MSR_IR | MSR_DR | MSR_EE | if user { MSR_PR } else { 0 };
        let (mut cpu, m) = random_machine(seed, msr);
        cpu.ibat[0] = [0x0000_0003, 0x0000_0002];
        cpu.dbat[0] = [0x0000_0003, 0x0000_0002];
        compare(&format!("seed {seed}"), cpu, m, 6000, 8);
    }
}

#[test]
fn rom_code_and_tight_loops_match() {
    // Code in static ROM, a hot loop with loads, stores and a divide by
    // zero, run in uneven chunks.
    let mut m = TBus::new();
    handlers(&mut m);
    let prog = [
        li(3, 0),
        li(4, 0x40),
        mtspr(9, 4),
        d(32, 5, 2, 0), // lwz r5,0(r2)
        d(14, 5, 5, 3),
        d(36, 5, 2, 0),         // stw
        xo(6, 5, 3, 0, 491, 1), // divw. r6,r5,r3 (by zero)
        d(38, 5, 2, 7),         // stb misaligned-ish
        d(40, 7, 2, 6),         // lhz
        bc(16, 0, -24, 0),      // bdnz
        b(-40, 0),
    ];
    m.put(ROM_BASE + 0x100, &prog);
    let mut cpu = Ppc603::new(PVR_603E, 4);
    cpu.pc = ROM_BASE + 0x100;
    cpu.msr = MSR_FP | MSR_IP;
    cpu.gpr[2] = 0x8000;
    cpu.dec = 0x7FFF_FFFF;
    let s = compare("rom loop", cpu, m, 997, 30);
    assert!(s.compiled > 0 && s.entries > 0);
}

#[test]
fn polling_loops_fast_forward_exactly() {
    // Wait loops: a RAM flag an interrupt handler sets (skippable), a
    // device counter that changes on every read (not skippable), a
    // countdown (not skippable), at several time-base periods.
    for period in [4, 3] {
        let mut m = TBus::new();
        handlers(&mut m);
        // The external handler sets the flag, lowers the line, schedules
        // the next event.
        m.put(
            0x500,
            &[
                li(26, 1),
                d(38, 26, 0, 0x7000), // stb r26,0x7000(0)
                lis(26, MMIO),
                li(25, 0),
                d(36, 25, 26, 8), // line low
                li(25, 900),
                d(36, 25, 26, 12), // next event
                RFI,
            ],
        );
        let prog = [
            li(3, 0),
            d(38, 3, 0, 0x7000), // clear the flag
            lis(23, MMIO),
            li(4, 700),
            d(36, 4, 23, 12), // schedule the event
            // poll: lbz r5,0x7000(0); cmpwi r5,0; beq poll
            d(34, 5, 0, 0x7000),
            d(11, 0, 5, 0),
            bc(12, 2, -8, 0),
            // device counter: lwz r6,0(r23); cmplwi r6,4000; blt
            d(32, 6, 23, 0),
            d(10, 0, 6, 4000),
            bc(12, 0, -8, 0),
            // countdown: li r7,300; addic. r7,r7,-1; bne
            li(7, 300),
            d(13, 7, 7, -1),
            bc(4, 2, -4, 0),
            d(14, 8, 8, 1),
            b(-14 * 4, 0),
        ];
        m.put(0x1000, &prog);
        let mut cpu = Ppc603::new(PVR_603E, period);
        cpu.pc = 0x1000;
        cpu.msr = MSR_FP | MSR_EE;
        cpu.dec = 0x7FFF_FFFF;
        compare(
            &format!("polling (period {period})"),
            cpu.clone(),
            m.clone(),
            3001,
            40,
        );
        let (mut c, mut mm) = (cpu, m);
        c.run_jit(&mut mm, 200_000);
        assert!(
            c.gpr[8] > 3,
            "the loops completed rounds: r8 = {}",
            c.gpr[8]
        );
        let s = c.jit_stats().unwrap();
        assert!(
            s.skipped_cycles > 10_000,
            "the RAM poll was fast-forwarded: {s:?}"
        );
    }
}

#[test]
fn decrementer_wait_loops_fast_forward_exactly() {
    // `mfdec; cmpwi; bgt` (not monotone in the taken sense: runs) and
    // `mfdec; cmpwi 0; blt` (skipped up to the deadline); an external
    // interrupt reloads the decrementer to end the second loop.
    for (period, ee) in [(4, true), (4, false), (3, true)] {
        let mut m = TBus::new();
        handlers(&mut m);
        m.put(0x900, &[RFI]);
        m.put(
            0x500,
            &[
                li(26, 100),
                mtspr(22, 26),
                lis(26, MMIO),
                li(25, 0),
                d(36, 25, 26, 8),
                li(25, 2000),
                d(36, 25, 26, 12),
                RFI,
            ],
        );
        let prog = [
            lis(23, MMIO),
            li(5, 1500),
            d(36, 5, 23, 12), // the first external interrupt
            li(3, 400),
            mtspr(22, 3),
            mfspr(4, 22), // A: wait until DEC <= 10
            d(11, 0, 4, 10),
            bc(12, 1, -8, 0),
            li(3, -300),
            mtspr(22, 3),
            mfspr(4, 22), // B: wait while DEC < 0
            d(11, 4, 4, 0),
            bc(12, 4, -8, 0),
            d(14, 8, 8, 1),
            b(-14 * 4, 0),
        ];
        m.put(0x1000, &prog);
        let mut cpu = Ppc603::new(PVR_603E, period);
        cpu.pc = 0x1000;
        cpu.msr = MSR_FP | if ee { MSR_EE } else { 0 };
        let name = format!("dec wait (period {period}, EE {ee})");
        compare(&name, cpu.clone(), m.clone(), 2999, 30);
        let (mut c, mut mm) = (cpu, m);
        c.run_jit(&mut mm, 300_000);
        let s = c.jit_stats().unwrap();
        assert!(
            s.skipped_cycles > 10_000,
            "{name}: the wait was fast-forwarded: {s:?}"
        );
        if ee {
            assert!(
                c.gpr[8] > 3,
                "{name}: the loops completed rounds: r8 = {}",
                c.gpr[8]
            );
        }
    }
}

#[test]
fn self_modifying_store_inside_the_running_block() {
    // The store rewrites the very next instruction of its own block.
    let mut m = TBus::new();
    handlers(&mut m);
    let new = d(14, 5, 5, 100);
    let prog = [
        lis(3, new),
        ori(3, 3, new & 0xFFFF),
        d(36, 3, 0, 0x1010), // stw r3,0x1010(0)
        d(14, 4, 4, 1),      // 0x100C
        d(14, 5, 5, 1),      // 0x1010: rewritten to addi r5,r5,100
        d(14, 6, 6, 1),
        b(-24, 0),
    ];
    m.put(0x1000, &prog);
    let mut cpu = Ppc603::new(PVR_603E, 4);
    cpu.pc = 0x1000;
    cpu.msr = MSR_FP;
    cpu.dec = 0x7FFF_FFFF;
    compare("smc", cpu.clone(), m.clone(), 50, 20);
    let (mut c, mut mm) = (cpu, m);
    c.run_jit(&mut mm, 200);
    assert!(
        c.gpr[5] >= 200,
        "the rewritten instruction ran: r5 = {}",
        c.gpr[5]
    );
}

#[test]
fn savestates_drop_the_code_cache() {
    let (cpu, mut m) = random_machine(7, MSR_FP | MSR_ME);
    let mut c = cpu.clone();
    c.run_jit(&mut m, 3000);
    assert!(c.jit_stats().is_some());
    let s = c.save_state();
    let mut d_ = c.clone();
    assert!(
        d_.jit_stats().is_none(),
        "a clone starts without translated code"
    );
    d_.load_state(&s).unwrap();
    assert!(d_.jit_stats().is_none());
    assert_eq!(d_.save_state(), s);
}
