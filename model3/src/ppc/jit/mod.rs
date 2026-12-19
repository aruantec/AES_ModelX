//! Block recompiler (x86-64). Guest basic blocks become native code that
//! keeps the interpreter's exact semantics: every instruction it does not
//! emit natively runs through `Ppc603::execute` from the generated code,
//! memory goes through a per-mode fast translation table filled only by
//! successful interpreter translations, and the run loop re-creates the
//! interpreter's per-instruction sync points (board events, the external
//! interrupt line, the decrementer) at block boundaries by never letting
//! a block run across one.
//!
//! Exactness rules (see `run`):
//! - a block runs only if every instruction in it starts before the
//!   deadline = min(end of the run, the board's next event, the cycle the
//!   decrementer interrupt becomes pending while MSR[EE] = 1);
//! - an access outside main RAM leaves the block after the instruction
//!   when it may have changed the interrupt line, the next event or RAM;
//! - stores into RAM holding translated code (CPU stores, interpreter
//!   steps) invalidate the blocks they hit; RAM the board writes itself is
//!   caught by `Host::ram_generation` and lazily re-verified;
//! - translation changes (`mtsr`, BATs, `tlbie`, `tlbld` / `tlbli`, the
//!   MSR mode bits) invalidate exactly the fast-table entries and block
//!   lookups they can affect.

use super::*;
use std::collections::HashMap;
use std::panic::{AssertUnwindSafe, catch_unwind, resume_unwind};

mod asm;
mod compile;
mod exec_mem;
#[cfg(test)]
mod tests;

use asm::*;
use compile::*;

/// MSR bits a block is compiled for.
const MODE_MASK: u32 = MSR_IR | MSR_DR | MSR_PR | MSR_FP;
const JT_BITS: u32 = 16;
const JT_SIZE: usize = 1 << JT_BITS;
const FT_SIZE: usize = 4096;
const CODE_SIZE: usize = 64 << 20;
const MAX_INSNS: usize = 64;
const INVALID: u32 = u32::MAX;
/// Generations and epochs are 24-bit fields of the lookup keys.
const GEN_LIMIT: u32 = 1 << 24;

/// One fast translation entry: EA page `tag` -> host address = `addend` +
/// EA. `ppage` = the physical page (RAM only).
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct FastEntry {
    tag: u32,
    ppage: u32,
    addend: u64,
}

const NO_ENTRY: FastEntry = FastEntry {
    tag: INVALID,
    ppage: 0,
    addend: 0,
};

/// One jump-table entry (direct mapped by PC): the block's PC, the key
/// slot it is valid for, the key, the cycles before its last instruction
/// and its code.
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct JEntry {
    pc: u32,
    slot: u32,
    key: u64,
    last_start: u64,
    code: u64,
}

const NO_JUMP: JEntry = JEntry {
    pc: 1,
    slot: 0,
    key: 0,
    last_start: 0,
    code: 0,
};

/// The context generated code runs with (R12).
#[repr(C)]
pub(crate) struct Ctx {
    cpu: *mut Ppc603,
    /// Cycle count at the start of the running block.
    cycles: u64,
    deadline: u64,
    /// A helper's result value.
    val: u64,
    ltab: *mut FastEntry,
    stab: *mut FastEntry,
    jtab: *mut JEntry,
    /// Lookup keys by slot (kind * 32 + ITLB set).
    keys: [u64; 128],
    /// The MSR mode bits blocks run with now.
    mode: u64,
    /// Set by a load's slow path (cleared by idempotent loops).
    slow: u32,
    /// Cycles idempotent loops skipped (measurement).
    skipped: u64,
    jit: *mut JitState,
    bus: *mut (),
    panic: Option<Box<dyn std::any::Any + Send>>,
}

struct Block {
    pc: u32,
    mode: u32,
    pa: u32,
    code: u64,
    last_start: u32,
    ram: bool,
    epoch: u32,
    words: Box<[u32]>,
    live: bool,
}

/// What the run loop does at the current PC.
enum Look {
    /// The fetch faulted (the exception is taken).
    Fault,
    /// Interpret one instruction.
    Step,
    Block(usize),
}

pub(crate) struct JitState {
    mem: exec_mem::ExecMem,
    used: usize,
    stubs_end: usize,
    enter: u64,
    env: Option<Env>,
    blocks: Vec<Block>,
    map: HashMap<(u32, u32), usize>,
    page_blocks: HashMap<u32, Vec<usize>>,
    /// Live blocks per RAM page.
    code_count: Vec<u16>,
    jtab: Box<[JEntry]>,
    /// Three modes (real, translated supervisor, translated user) x 4096.
    ltab: Box<[FastEntry]>,
    stab: Box<[FastEntry]>,
    igen: [u32; 32],
    igen_version: u64,
    epoch: u32,
    ram_gen: u64,
    keys: [u64; 128],
    keys_for: Option<(u32, u64)>,
    bus_type: Option<usize>,
    snapshot: Vec<u32>,
    ram: *mut u8,
    ram_len: usize,
    pub(crate) stats: JitStats,
    /// Fallback counts by primary opcode * 1024 + extended opcode.
    op_hist: Vec<u32>,
    /// Fast-table misses by 64 KiB block of the effective address.
    miss_hist: HashMap<u32, u64>,
    /// Measurement (M3_JIT_PROF): executions per block id.
    prof: Option<Box<[u64]>>,
}

// The state is owned by one CPU; its raw pointers are only used while
// that CPU runs.
unsafe impl Send for JitState {}

impl Drop for JitState {
    /// M3_JIT_PROF: the hottest blocks (by executions x instructions).
    fn drop(&mut self) {
        let Some(p) = &self.prof else { return };
        let mut v: Vec<(u64, usize)> = self
            .blocks
            .iter()
            .enumerate()
            .map(|(i, b)| (p[i] * b.words.len() as u64, i))
            .filter(|x| x.0 > 0)
            .collect();
        v.sort_by(|a, b| b.0.cmp(&a.0));
        let total: u64 = v.iter().map(|x| x.0).sum();
        eprintln!("jit profile: {total} guest instructions in blocks");
        for &(n, i) in v.iter().take(30) {
            let b = &self.blocks[i];
            eprintln!(
                "{:5.1}% pc {:08X} mode {:04X} x{} {:08X?}",
                100.0 * n as f64 / total.max(1) as f64,
                b.pc,
                b.mode,
                p[i],
                b.words
            );
        }
    }
}
unsafe impl Sync for JitState {}

fn jidx(pc: u32) -> usize {
    ((pc >> 2) as usize) & (JT_SIZE - 1)
}

/// Data-translation mode -> fast-table index.
fn dmode(msr: u32) -> usize {
    if msr & MSR_DR == 0 {
        0
    } else if msr & MSR_PR == 0 {
        1
    } else {
        2
    }
}

/// The cycle at which the decrementer interrupt becomes pending (if it can
/// be taken: MSR[EE] = 1).
fn dec_deadline(cpu: &Ppc603) -> u64 {
    if cpu.msr & MSR_EE == 0 || cpu.dec & 0x8000_0000 != 0 {
        return u64::MAX;
    }
    cpu.cycles + (cpu.dec as u64 + 1) * cpu.tb_period as u64 - cpu.tb_frac as u64
}

/// Brings `cycles` and the timers up to `at` (the interpreter advances
/// them per instruction; the sum is the same).
fn commit(cpu: &mut Ppc603, at: u64) {
    let d = at - cpu.cycles;
    if d != 0 {
        cpu.cycles = at;
        cpu.advance_timers(d as u32);
    }
}

impl JitState {
    pub(crate) fn new() -> Option<Self> {
        let mem = exec_mem::ExecMem::new(CODE_SIZE)?;
        let mut a = Asm::new(mem.base());
        // enter(ctx, code)
        let enter = a.addr();
        for r in [RBX, RBP, R12, R13, R14, R15] {
            a.push(r);
        }
        a.alu_i(true, Alu::Sub, RSP, 8);
        a.mov_rr(true, R12, RDI);
        a.mov_rm(true, RBX, m(R12, CTX_CPU));
        a.mov_rm(true, RBP, m(R12, CTX_JTAB));
        a.mov_rm(true, R13, m(R12, CTX_LTAB));
        a.mov_rm(true, R14, m(R12, CTX_STAB));
        a.jmp_rm(RSI);
        // exit
        let exit = a.addr();
        a.alu_i(true, Alu::Add, RSP, 8);
        for r in [R15, R14, R13, R12, RBP, RBX] {
            a.pop(r);
        }
        a.ret();
        // (Each block exit carries its own copy of the dispatcher.)
        a.finish();
        let mut mem = mem;
        mem.write(0, &a.buf);
        let stubs_end = (a.buf.len() + 63) & !63;
        let lzcnt = std::arch::is_x86_feature_detected!("lzcnt");
        let fma = std::arch::is_x86_feature_detected!("fma");
        let mut s = JitState {
            mem,
            used: stubs_end,
            stubs_end,
            enter,
            env: None,
            blocks: Vec::new(),
            map: HashMap::new(),
            page_blocks: HashMap::new(),
            code_count: Vec::new(),
            jtab: vec![NO_JUMP; JT_SIZE].into_boxed_slice(),
            ltab: vec![NO_ENTRY; 3 * FT_SIZE].into_boxed_slice(),
            stab: vec![NO_ENTRY; 3 * FT_SIZE].into_boxed_slice(),
            igen: [0; 32],
            igen_version: 0,
            epoch: 0,
            ram_gen: 0,
            keys: [0; 128],
            keys_for: None,
            bus_type: None,
            snapshot: Vec::new(),
            ram: std::ptr::null_mut(),
            ram_len: 0,
            stats: JitStats::default(),
            op_hist: vec![0; 64 * 1024],
            miss_hist: HashMap::new(),
            prof: std::env::var_os("M3_JIT_PROF").map(|_| vec![0u64; 1 << 20].into_boxed_slice()),
        };
        s.env = Some(Env {
            exit,
            h_interp: 0,
            h_load: [0; 4],
            h_store: [0; 4],
            h_io_load: [0; 4],
            h_io_store: [0; 4],
            tb_period: 0,
            h_fp: h_fprf as *const () as u64,
            h_stfs: h_stfs as *const () as u64,
            lzcnt,
            fma,
        });
        Some(s)
    }

    /// The counters with the most frequent fallbacks filled in.
    pub(crate) fn stats(&self) -> JitStats {
        let mut s = self.stats;
        let mut v: Vec<(u32, u64)> = self
            .op_hist
            .iter()
            .enumerate()
            .filter(|&(_, &n)| n > 0)
            .map(|(i, &n)| (((i / 1024) << 16 | i % 1024) as u32, n as u64))
            .collect();
        v.sort_by(|a, b| b.1.cmp(&a.1));
        for (d, x) in s.top_fallbacks.iter_mut().zip(v) {
            *d = x;
        }
        let mut v: Vec<(u32, u64)> = self.miss_hist.iter().map(|(&k, &n)| (k, n)).collect();
        v.sort_by(|a, b| b.1.cmp(&a.1));
        for (d, x) in s.top_misses.iter_mut().zip(v) {
            *d = x;
        }
        s
    }

    /// Drops every block and fast-table entry.
    fn flush(&mut self) {
        self.blocks.clear();
        self.map.clear();
        self.page_blocks.clear();
        self.code_count.iter_mut().for_each(|c| *c = 0);
        self.jtab.fill(NO_JUMP);
        self.ltab.fill(NO_ENTRY);
        self.stab.fill(NO_ENTRY);
        self.used = self.stubs_end;
        self.igen = [0; 32];
        self.igen_version += 1;
        self.epoch = 0;
        self.keys_for = None;
        self.stats.flushes += 1;
    }

    /// Clears the translated (modes 1, 2) fast entries of the data TLB set
    /// `set`, or of every set.
    fn clear_data(&mut self, set: Option<u32>) {
        for t in [&mut self.ltab, &mut self.stab] {
            for mode in 1..3 {
                let base = mode * FT_SIZE;
                match set {
                    None => t[base..base + FT_SIZE].fill(NO_ENTRY),
                    Some(s) => {
                        for i in (s as usize..FT_SIZE).step_by(32) {
                            t[base + i] = NO_ENTRY;
                        }
                    }
                }
            }
        }
    }

    fn bump_igen(&mut self, set: usize) {
        self.igen[set] += 1;
        self.igen_version += 1;
        if self.igen[set] >= GEN_LIMIT {
            self.flush();
        }
    }

    fn bump_epoch(&mut self) {
        self.epoch += 1;
        if self.epoch >= GEN_LIMIT {
            self.flush();
        }
    }

    /// Applies the translation changes the interpreter recorded.
    fn apply_xlat(&mut self, cpu: &mut Ppc603) {
        let x = std::mem::take(&mut cpu.xlat);
        if x.ifull {
            for s in 0..32 {
                self.bump_igen(s);
            }
        } else {
            let mut m = x.isets;
            while m != 0 {
                let s = m.trailing_zeros();
                m &= m - 1;
                self.bump_igen(s as usize);
            }
        }
        if x.dfull {
            self.clear_data(None);
        } else {
            let mut m = x.dsets;
            while m != 0 {
                let s = m.trailing_zeros();
                m &= m - 1;
                self.clear_data(Some(s));
            }
        }
    }

    /// Translation state the fast tables depend on, to notice changes made
    /// from outside the CPU's own instructions.
    fn take_snapshot(cpu: &Ppc603) -> Vec<u32> {
        let mut v = Vec::with_capacity(512);
        v.extend_from_slice(&cpu.sr);
        cpu.ibat
            .iter()
            .chain(&cpu.dbat)
            .for_each(|b| v.extend_from_slice(b));
        for t in [&cpu.itlb, &cpu.dtlb] {
            for set in t {
                for e in set {
                    v.extend_from_slice(&[e.cmp as u32, (e.cmp >> 32) as u32, e.rpa]);
                }
            }
        }
        v.push(cpu.prot_mode as u32);
        v
    }

    fn prepare<B: Host>(&mut self, cpu: &mut Ppc603, bus: &mut B) {
        // The bus type, identified by its monomorphized helper.
        let t = h_interp::<B> as *const () as usize;
        let (ram, ram_len) = bus.ram();
        if self.bus_type != Some(t) || self.ram != ram || self.ram_len != ram_len {
            self.bus_type = Some(t);
            self.ram = ram;
            self.ram_len = ram_len;
            self.code_count = vec![0; ram_len.div_ceil(0x1000)];
            let env = self.env.as_mut().unwrap();
            env.h_interp = h_interp::<B> as *const () as u64;
            env.h_load = [
                h_load::<B, 1> as *const () as u64,
                h_load::<B, 2> as *const () as u64,
                h_load::<B, 4> as *const () as u64,
                h_load::<B, 8> as *const () as u64,
            ];
            env.h_io_load = [
                h_io_load::<B, 1> as *const () as u64,
                h_io_load::<B, 2> as *const () as u64,
                h_io_load::<B, 4> as *const () as u64,
                h_io_load::<B, 8> as *const () as u64,
            ];
            env.h_io_store = [
                h_io_store::<B, 1> as *const () as u64,
                h_io_store::<B, 2> as *const () as u64,
                h_io_store::<B, 4> as *const () as u64,
                h_io_store::<B, 8> as *const () as u64,
            ];
            env.h_store = [
                h_store::<B, 1> as *const () as u64,
                h_store::<B, 2> as *const () as u64,
                h_store::<B, 4> as *const () as u64,
                h_store::<B, 8> as *const () as u64,
            ];
            self.flush();
        }
        if self.env.as_ref().unwrap().tb_period != cpu.tb_period {
            self.env.as_mut().unwrap().tb_period = cpu.tb_period;
            self.flush();
        }
        let snap = Self::take_snapshot(cpu);
        if snap != self.snapshot {
            self.snapshot = snap;
            self.clear_data(None);
            for s in 0..32 {
                self.bump_igen(s);
            }
        }
        cpu.xlat = Default::default();
        // RAM may have changed outside the CPU since the last run.
        self.ram_gen = bus.ram_generation();
        self.bump_epoch();
    }

    /// The lookup key of a slot without the mode bits (entries hold key |
    /// mode; the dispatcher ORs the running mode in).
    fn key(&self, kind: u32, set: usize) -> u64 {
        let mut k = 1 << 15;
        if kind & 2 != 0 {
            k |= (self.igen[set] as u64) << 16;
        }
        if kind & 1 != 0 {
            k |= (self.epoch as u64) << 40;
        }
        k
    }

    /// Recomputes the lookup keys; true if they changed.
    fn refresh_keys(&mut self) -> bool {
        let id = (self.epoch, self.igen_version);
        if self.keys_for == Some(id) {
            return false;
        }
        for kind in 0..4 {
            for set in 0..32 {
                self.keys[(kind * 32 + set) as usize] = self.key(kind, set as usize);
            }
        }
        self.keys_for = Some(id);
        true
    }

    fn fill_jump(&mut self, id: usize) {
        let b = &self.blocks[id];
        let kind = (if b.mode & MSR_IR != 0 { 2 } else { 0 }) | b.ram as u32;
        let set = ((b.pc >> 12) & 31) as usize;
        let slot = kind * 32 + set as u32;
        let e = JEntry {
            pc: b.pc,
            slot,
            key: self.key(kind, set) | b.mode as u64,
            last_start: b.last_start as u64,
            code: b.code,
        };
        self.jtab[jidx(b.pc)] = e;
    }

    fn invalidate(&mut self, id: usize) {
        let b = &mut self.blocks[id];
        if !b.live {
            return;
        }
        b.live = false;
        let (pc, mode, code, ram, page) = (b.pc, b.mode, b.code, b.ram, b.pa >> 12);
        if self.map.get(&(pc, mode)) == Some(&id) {
            self.map.remove(&(pc, mode));
        }
        let j = &mut self.jtab[jidx(pc)];
        if j.code == code {
            *j = NO_JUMP;
        }
        if ram {
            if let Some(v) = self.page_blocks.get_mut(&page) {
                v.retain(|&x| x != id);
            }
            self.code_count[page as usize] -= 1;
        }
        self.stats.invalidated += 1;
    }

    /// A CPU write to RAM at `pa`: invalidates the blocks it overlaps.
    fn code_write(&mut self, pa: u32, n: usize) -> bool {
        let first = (pa >> 12) as usize;
        let last = (pa as usize + n - 1) >> 12;
        let mut hit = false;
        for p in first..=last {
            if self.code_count.get(p).is_none_or(|&c| c == 0) {
                continue;
            }
            let Some(list) = self.page_blocks.get(&(p as u32)) else {
                continue;
            };
            let lo = pa as u64;
            let hi = pa as u64 + n as u64;
            let victims: Vec<usize> = list
                .iter()
                .copied()
                .filter(|&id| {
                    let b = &self.blocks[id];
                    let s = b.pa as u64;
                    s < hi && lo < s + 4 * b.words.len() as u64
                })
                .collect();
            for id in victims {
                self.invalidate(id);
                hit = true;
            }
        }
        hit
    }

    /// Re-checks a RAM block against memory after the board wrote RAM.
    fn verify(&mut self, id: usize) -> bool {
        let b = &self.blocks[id];
        let at = b.pa as usize;
        let ok = b.words.iter().enumerate().all(|(i, &w)| {
            let p = at + 4 * i;
            p + 4 <= self.ram_len
                && unsafe { u32::from_be_bytes(*(self.ram.add(p) as *const [u8; 4])) } == w
        });
        if ok {
            self.blocks[id].epoch = self.epoch;
            self.stats.verified += 1;
        }
        ok
    }

    /// Installs a fast entry for a successful access at `ea` (`n` bytes,
    /// one page) translated to `pa`.
    fn fill(&mut self, msr: u32, ea: u32, pa: u32, store: bool) {
        let page = pa & !0xFFF;
        if page as usize + 0x1000 > self.ram_len {
            return;
        }
        if store && self.code_count[(page >> 12) as usize] != 0 {
            return;
        }
        let e = FastEntry {
            tag: ea >> 12,
            ppage: page >> 12,
            addend: (self.ram as u64)
                .wrapping_add(page as u64)
                .wrapping_sub((ea & !0xFFF) as u64),
        };
        let i = dmode(msr) * FT_SIZE + ((ea >> 12) as usize & (FT_SIZE - 1));
        if store {
            self.stab[i] = e
        } else {
            self.ltab[i] = e
        }
    }

    /// Installs an I/O entry (a page outside RAM): the fast path never
    /// matches it (tag bit 31); the miss path then calls the I/O helper
    /// with the physical address instead of translating again.
    fn fill_io(&mut self, msr: u32, ea: u32, pa: u32, store: bool) {
        let page = pa & !0xFFF;
        if (page as usize) + 0x1000 <= self.ram_len {
            return;
        }
        let e = FastEntry {
            tag: ea >> 12 | 0x8000_0000,
            ppage: u32::MAX,
            addend: page.wrapping_sub(ea & !0xFFF) as u64,
        };
        let i = dmode(msr) * FT_SIZE + ((ea >> 12) as usize & (FT_SIZE - 1));
        if store {
            self.stab[i] = e
        } else {
            self.ltab[i] = e
        }
    }

    /// Removes the store fast entries of a RAM page that now holds code.
    fn protect_page(&mut self, ppage: u32) {
        for e in self.stab.iter_mut() {
            if e.tag != INVALID && e.ppage == ppage {
                *e = NO_ENTRY;
            }
        }
    }

    fn lookup<B: Host>(&mut self, cpu: &mut Ppc603, bus: &mut B) -> Look {
        let pc = cpu.pc;
        let mode = cpu.msr & MODE_MASK;
        // step()'s preamble, then its fetch translation.
        cpu.excepted = false;
        cpu.cia = pc;
        cpu.nia = pc.wrapping_add(4);
        let pa = match cpu.translate(bus, pc, Access::Fetch) {
            Ok(pa) => pa,
            Err(Fault) => return Look::Fault,
        };
        let page = pa & !0xFFF;
        let ram = page as usize + 0x1000 <= self.ram_len;
        if !ram && !bus.code_is_static(pa) {
            return Look::Step;
        }
        if let Some(&id) = self.map.get(&(pc, mode)) {
            let b = &self.blocks[id];
            if b.pa == pa && (!b.ram || b.epoch == self.epoch || self.verify(id)) {
                self.fill_jump(id);
                return Look::Block(id);
            }
            self.invalidate(id);
        }
        match self.compile(bus, pc, pa, mode, ram) {
            Some(id) => {
                self.fill_jump(id);
                Look::Block(id)
            }
            None => Look::Step,
        }
    }

    fn compile<B: Host>(
        &mut self,
        bus: &mut B,
        pc: u32,
        pa: u32,
        mode: u32,
        ram: bool,
    ) -> Option<usize> {
        let max = MAX_INSNS.min(((0x1000 - (pa & 0xFFF)) / 4) as usize);
        let words: Vec<u32> = (0..max as u32)
            .map(|i| {
                let p = pa + 4 * i;
                if ram {
                    unsafe { u32::from_be_bytes(*(self.ram.add(p as usize) as *const [u8; 4])) }
                } else {
                    bus.fetch32(p)
                }
            })
            .collect();
        if self.blocks.len() >= 1 << 20 {
            self.flush();
        }
        let mut out = None;
        for _ in 0..2 {
            let base = self.mem.base() + self.used as u64;
            let counter = self
                .prof
                .as_mut()
                .map(|p| &mut p[self.blocks.len()] as *mut u64 as u64);
            let o = compile::compile(self.env.as_ref().unwrap(), base, pc, mode, &words, counter);
            if self.used + o.code.len() <= self.mem.len() {
                out = Some(o);
                break;
            }
            self.flush();
        }
        let out = out?;
        let code = self.mem.base() + self.used as u64;
        self.mem.write(self.used, &out.code);
        self.used = (self.used + out.code.len() + 15) & !15;
        let id = self.blocks.len();
        self.blocks.push(Block {
            pc,
            mode,
            pa,
            code,
            last_start: out.last_start,
            ram,
            epoch: self.epoch,
            words: words[..out.n as usize].into(),
            live: true,
        });
        self.map.insert((pc, mode), id);
        if ram {
            let p = pa >> 12;
            if self.code_count[p as usize] == 0 {
                self.protect_page(p);
            }
            self.code_count[p as usize] += 1;
            self.page_blocks.entry(p).or_default().push(id);
        }
        self.stats.compiled += 1;
        Some(id)
    }

    /// One interpreter step with code-write tracking.
    fn step<B: Host>(&mut self, cpu: &mut Ppc603, bus: &mut B) {
        let mut t = Track {
            bus,
            jit: self,
            mmio: false,
            inval: false,
        };
        cpu.step(&mut t);
        self.apply_xlat(cpu);
        self.stats.steps += 1;
    }

    /// Runs until `cpu.cycles >= end`; returns the external interrupts taken.
    pub(crate) fn run<B: Host>(&mut self, cpu: &mut Ppc603, bus: &mut B, end: u64) -> u64 {
        self.prepare(cpu, bus);
        // The context below starts without keys.
        self.keys_for = None;
        let mut ctx = Ctx {
            cpu: cpu as *mut Ppc603,
            cycles: 0,
            deadline: 0,
            val: 0,
            ltab: std::ptr::null_mut(),
            stab: std::ptr::null_mut(),
            jtab: self.jtab.as_mut_ptr(),
            keys: [0; 128],
            mode: 0,
            slow: 0,
            skipped: 0,
            jit: self as *mut JitState,
            bus: bus as *mut B as *mut (),
            panic: None,
        };
        let mut ext = 0;
        while cpu.cycles < end {
            let c = cpu.cycles;
            bus.sync(c);
            if let Some(l) = bus.irq_line() {
                cpu.irq = l;
            }
            let g = bus.ram_generation();
            if g != self.ram_gen {
                self.ram_gen = g;
                self.bump_epoch();
            }
            if cpu.msr & MSR_SE != 0 || (cpu.msr & MSR_EE != 0 && (cpu.irq || cpu.dec_pending)) {
                self.step(cpu, bus);
                if cpu.excepted && cpu.pc & 0xFFFF == EXC_EXTERNAL {
                    ext += 1;
                }
                continue;
            }
            let mode = cpu.msr & MODE_MASK;
            if self.refresh_keys() {
                ctx.keys = self.keys;
            }
            // A valid jump-table entry is exactly what the dispatcher would
            // take (same mode, translation and RAM checks); else the full
            // lookup with the fetch translation.
            let j = self.jtab[jidx(cpu.pc)];
            let (code, last_start) =
                if j.pc == cpu.pc && j.key == self.keys[j.slot as usize] | mode as u64 {
                    (j.code, j.last_start)
                } else {
                    let id = match self.lookup(cpu, bus) {
                        Look::Fault => {
                            cpu.finish(1);
                            continue;
                        }
                        Look::Step => {
                            self.step(cpu, bus);
                            continue;
                        }
                        Look::Block(id) => id,
                    };
                    if self.refresh_keys() {
                        ctx.keys = self.keys;
                    }
                    (self.blocks[id].code, self.blocks[id].last_start as u64)
                };
            let deadline = end.min(bus.next_event()).min(dec_deadline(cpu));
            if c + last_start >= deadline {
                self.step(cpu, bus);
                continue;
            }
            let dm = dmode(cpu.msr) * FT_SIZE;
            ctx.ltab = self.ltab[dm..].as_mut_ptr();
            ctx.stab = self.stab[dm..].as_mut_ptr();
            ctx.jtab = self.jtab.as_mut_ptr();
            ctx.cycles = c;
            ctx.deadline = deadline;
            ctx.mode = mode as u64;
            self.stats.entries += 1;
            let enter: unsafe extern "sysv64" fn(*mut Ctx, u64) =
                unsafe { std::mem::transmute(self.enter as usize) };
            unsafe { enter(&mut ctx, code) };
            if let Some(p) = ctx.panic.take() {
                resume_unwind(p);
            }
            commit(cpu, ctx.cycles);
        }
        self.stats.skipped_cycles += ctx.skipped;
        ext
    }
}

/// The bus seen by interpreter work done on the JIT's behalf: notices
/// writes to RAM holding translated code and accesses outside RAM.
struct Track<'a, B: Host> {
    bus: &'a mut B,
    jit: &'a mut JitState,
    mmio: bool,
    inval: bool,
}

impl<B: Host> Track<'_, B> {
    #[inline]
    fn read(&mut self, a: u32, n: usize) {
        if a as usize + n > self.jit.ram_len {
            self.mmio = true;
        }
    }

    #[inline]
    fn wrote(&mut self, a: u32, n: usize) {
        if a as usize + n > self.jit.ram_len {
            self.mmio = true;
        } else if self.jit.code_write(a, n) {
            self.inval = true;
        }
    }
}

impl<B: Host> Bus for Track<'_, B> {
    fn read8(&mut self, a: u32) -> u8 {
        self.read(a, 1);
        self.bus.read8(a)
    }
    fn read16(&mut self, a: u32) -> u16 {
        self.read(a, 2);
        self.bus.read16(a)
    }
    fn read32(&mut self, a: u32) -> u32 {
        self.read(a, 4);
        self.bus.read32(a)
    }
    fn read64(&mut self, a: u32) -> u64 {
        self.read(a, 8);
        self.bus.read64(a)
    }
    fn write8(&mut self, a: u32, v: u8) {
        self.bus.write8(a, v);
        self.wrote(a, 1);
    }
    fn write16(&mut self, a: u32, v: u16) {
        self.bus.write16(a, v);
        self.wrote(a, 2);
    }
    fn write32(&mut self, a: u32, v: u32) {
        self.bus.write32(a, v);
        self.wrote(a, 4);
    }
    fn write64(&mut self, a: u32, v: u64) {
        self.bus.write64(a, v);
        self.wrote(a, 8);
    }
    fn fetch32(&mut self, a: u32) -> u32 {
        self.bus.fetch32(a)
    }
}

// ---- helpers called from generated code -----------------------------------------

/// Runs a helper body with the context's CPU, JIT state and bus; a panic
/// is kept for the run loop to resume, and the block is left.
#[inline(always)]
unsafe fn guard<B: Host>(
    ctx: *mut Ctx,
    f: impl FnOnce(&mut Ctx, &mut Ppc603, &mut JitState, &mut B) -> u32,
) -> u32 {
    let r = catch_unwind(AssertUnwindSafe(|| unsafe {
        let c = &mut *ctx;
        let cpu = &mut *c.cpu;
        let jit = &mut *c.jit;
        let bus = &mut *(c.bus as *mut B);
        f(c, cpu, jit, bus)
    }));
    match r {
        Ok(v) => v,
        Err(p) => {
            unsafe { (*ctx).panic = Some(p) };
            1
        }
    }
}

/// After an access outside RAM: the interrupt line the interpreter would
/// sample before the next instruction; true when the block must end (an
/// interrupt is now taken, the board's next event moved before the
/// deadline, or the board wrote RAM).
fn after_mmio<B: Host>(ctx: &Ctx, cpu: &mut Ppc603, jit: &JitState, bus: &mut B) -> bool {
    if let Some(l) = bus.irq_line() {
        cpu.irq = l;
    }
    (cpu.msr & MSR_EE != 0 && cpu.irq)
        || bus.next_event() < ctx.deadline
        || bus.ram_generation() != jit.ram_gen
}

/// One instruction through the interpreter. `info` = cycles before it in
/// the block (bits 0-15), its expected cycles (16-23), F_* flags (24-31).
/// Returns 0 to continue the block, 1 when it left (PC and cycles set).
extern "sysv64" fn h_interp<B: Host>(ctx: *mut Ctx, w: u32, cia: u32, info: u32) -> u32 {
    unsafe {
        guard::<B>(ctx, |ctx, cpu, jit, bus| {
            let prefix = (info & 0xFFFF) as u64;
            let expect = (info >> 16) & 0xFF;
            let flags = info >> 24;
            let at = ctx.cycles + prefix;
            jit.stats.fallbacks += 1;
            let op = (w >> 26) as usize;
            jit.op_hist[op * 1024
                + if matches!(op, 19 | 31 | 59 | 63) {
                    ((w >> 1) & 0x3FF) as usize
                } else {
                    0
                }] += 1;
            if flags & F_COMMIT != 0 {
                commit(cpu, at);
            }
            bus.sync(at);
            cpu.cia = cia;
            cpu.nia = cia.wrapping_add(4);
            cpu.excepted = false;
            let (cyc, mmio, inval) = {
                let mut t = Track {
                    bus: &mut *bus,
                    jit: &mut *jit,
                    mmio: false,
                    inval: false,
                };
                let c = cpu.execute(&mut t, w);
                (c, t.mmio, t.inval)
            };
            if cpu.msr & MSR_SE != 0 && !cpu.excepted {
                let next = cpu.nia;
                cpu.exception(EXC_TRACE, next, 0);
            }
            jit.apply_xlat(cpu);
            let exit = cpu.excepted
                || flags & F_END != 0
                || cyc != expect
                || inval
                || cpu.nia != cia.wrapping_add(4)
                || (mmio && after_mmio(ctx, cpu, jit, bus));
            if exit {
                cpu.pc = cpu.nia;
                ctx.cycles += prefix + cyc as u64;
                1
            } else {
                0
            }
        })
    }
}

/// A load the fast table missed. `info` = cycles before the instruction
/// (0-15), its cycles when it faults (16-23). Value in `Ctx::val`.
/// Returns 0 (continue), 1 (fault: left the block) or 2 (done, leave the
/// block after the instruction).
extern "sysv64" fn h_load<B: Host, const N: usize>(
    ctx: *mut Ctx,
    ea: u32,
    cia: u32,
    info: u32,
) -> u32 {
    unsafe {
        guard::<B>(ctx, |ctx, cpu, jit, bus| {
            let prefix = (info & 0xFFFF) as u64;
            jit.stats.slow_loads += 1;
            *jit.miss_hist.entry(ea >> 16).or_default() += 1;
            bus.sync(ctx.cycles + prefix);
            cpu.cia = cia;
            cpu.nia = cia.wrapping_add(4);
            cpu.excepted = false;
            let (r, mmio) = {
                let mut t = Track {
                    bus: &mut *bus,
                    jit: &mut *jit,
                    mmio: false,
                    inval: false,
                };
                let r = cpu.load_mem::<N>(&mut t, ea);
                (r, t.mmio)
            };
            match r {
                Err(Fault) => {
                    cpu.pc = cpu.nia;
                    ctx.cycles += prefix + ((info >> 16) & 0xFF) as u64;
                    1
                }
                Ok(v) => {
                    ctx.val = v;
                    if mmio {
                        if (ea & 0xFFF) as usize + N <= 0x1000
                            && let Ok(pa) = cpu.translate(bus, ea, Access::Load)
                        {
                            jit.fill_io(cpu.msr, ea, pa, false);
                        }
                        return if after_mmio(ctx, cpu, jit, bus) { 2 } else { 0 };
                    }
                    if (ea & 0xFFF) as usize + N <= 0x1000
                        && let Ok(pa) = cpu.translate(bus, ea, Access::Load)
                    {
                        jit.fill(cpu.msr, ea, pa, false);
                    }
                    0
                }
            }
        })
    }
}

/// A store the fast table missed (see `h_load`).
extern "sysv64" fn h_store<B: Host, const N: usize>(
    ctx: *mut Ctx,
    ea: u32,
    v: u64,
    cia: u32,
    info: u32,
) -> u32 {
    unsafe {
        guard::<B>(ctx, |ctx, cpu, jit, bus| {
            let prefix = (info & 0xFFFF) as u64;
            jit.stats.slow_stores += 1;
            *jit.miss_hist.entry(ea >> 16 | 0x1_0000).or_default() += 1;
            bus.sync(ctx.cycles + prefix);
            cpu.cia = cia;
            cpu.nia = cia.wrapping_add(4);
            cpu.excepted = false;
            let (r, mmio, inval) = {
                let mut t = Track {
                    bus: &mut *bus,
                    jit: &mut *jit,
                    mmio: false,
                    inval: false,
                };
                let r = cpu.store_mem::<N>(&mut t, ea, v);
                (r, t.mmio, t.inval)
            };
            match r {
                Err(Fault) => {
                    cpu.pc = cpu.nia;
                    ctx.cycles += prefix + ((info >> 16) & 0xFF) as u64;
                    1
                }
                Ok(()) => {
                    if inval {
                        return 2;
                    }
                    if mmio {
                        if (ea & 0xFFF) as usize + N <= 0x1000
                            && let Ok(pa) = cpu.translate(bus, ea, Access::Store)
                        {
                            jit.fill_io(cpu.msr, ea, pa, true);
                        }
                        return if after_mmio(ctx, cpu, jit, bus) { 2 } else { 0 };
                    }
                    if (ea & 0xFFF) as usize + N <= 0x1000
                        && let Ok(pa) = cpu.translate(bus, ea, Access::Store)
                    {
                        jit.fill(cpu.msr, ea, pa, true);
                    }
                    0
                }
            }
        })
    }
}

/// A load through an I/O entry: `pa` is physical (same page offset as
/// the effective address, the whole access in one page outside RAM). The
/// accesses `load_mem` makes, then the post-I/O checks.
extern "sysv64" fn h_io_load<B: Host, const N: usize>(
    ctx: *mut Ctx,
    pa: u32,
    _cia: u32,
    info: u32,
) -> u32 {
    unsafe {
        guard::<B>(ctx, |ctx, cpu, jit, bus| {
            jit.stats.io_accesses += 1;
            if jit.prof.is_some() {
                *jit.miss_hist.entry(pa >> 16 | 0x2_0000).or_default() += 1;
            }
            bus.sync(ctx.cycles + (info & 0xFFFF) as u64);
            ctx.val = if pa as usize % N == 0 {
                match N {
                    1 => bus.read8(pa) as u64,
                    2 => bus.read16(pa) as u64,
                    4 => bus.read32(pa) as u64,
                    _ => bus.read64(pa),
                }
            } else {
                (0..N as u32).fold(0, |v, i| v << 8 | bus.read8(pa.wrapping_add(i)) as u64)
            };
            if after_mmio(ctx, cpu, jit, bus) { 2 } else { 0 }
        })
    }
}

/// A store through an I/O entry (see `h_io_load`).
extern "sysv64" fn h_io_store<B: Host, const N: usize>(
    ctx: *mut Ctx,
    pa: u32,
    v: u64,
    _cia: u32,
    info: u32,
) -> u32 {
    unsafe {
        guard::<B>(ctx, |ctx, cpu, jit, bus| {
            jit.stats.io_accesses += 1;
            if jit.prof.is_some() {
                *jit.miss_hist.entry(pa >> 16 | 0x3_0000).or_default() += 1;
            }
            bus.sync(ctx.cycles + (info & 0xFFFF) as u64);
            if pa as usize % N == 0 {
                match N {
                    1 => bus.write8(pa, v as u8),
                    2 => bus.write16(pa, v as u16),
                    4 => bus.write32(pa, v as u32),
                    _ => bus.write64(pa, v),
                }
            } else {
                for i in 0..N {
                    bus.write8(pa.wrapping_add(i as u32), (v >> (8 * (N - 1 - i))) as u8);
                }
            }
            if after_mmio(ctx, cpu, jit, bus) { 2 } else { 0 }
        })
    }
}

/// FPRF bits (class << 12) of a double.
extern "sysv64" fn h_fprf(b: u64) -> u32 {
    fpu::fprf(b)
}

/// `stfs`'s conversion for doubles below the single normal range.
extern "sysv64" fn h_stfs(d: u64) -> u32 {
    fpu::double_to_single_store(d)
}
