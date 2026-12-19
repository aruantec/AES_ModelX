//! PowerPC 603e / 603ev CPU (Model 3 step 1.x uses a 603e, step 2.x a
//! 603ev), written from the public "PowerPC Microprocessor Family: The
//! Programming Environments for 32-Bit Microprocessors" and the 603e
//! user's manual: the 32-bit user and supervisor instruction set, the FPU,
//! the exception model, BAT translation, the 603's software-loaded TLBs,
//! the time base and the decrementer.
//!
//! Big-endian only (MSR[LE] is not modelled: Model 3 software runs
//! big-endian). Caches are not modelled (cache control instructions only
//! do what is architecturally visible: `dcbz` zeroes, `tlbie` invalidates).
//! Floating-point arithmetic uses the host's IEEE double precision in
//! round-to-nearest; see [`fpu`] for what is and is not modelled.

mod fpu;
mod int;
#[cfg(target_arch = "x86_64")]
mod jit;
#[cfg(test)]
mod tests;

/// The CPU's view of physical memory and devices. Values are the
/// big-endian interpretation of the bytes at the address; the CPU splits
/// misaligned integer accesses into bytes.
pub trait Bus {
    fn read8(&mut self, addr: u32) -> u8;
    fn read16(&mut self, addr: u32) -> u16;
    fn read32(&mut self, addr: u32) -> u32;
    fn read64(&mut self, addr: u32) -> u64 {
        ((self.read32(addr) as u64) << 32) | self.read32(addr.wrapping_add(4)) as u64
    }
    fn write8(&mut self, addr: u32, v: u8);
    fn write16(&mut self, addr: u32, v: u16);
    fn write32(&mut self, addr: u32, v: u32);
    fn write64(&mut self, addr: u32, v: u64) {
        self.write32(addr, (v >> 32) as u32);
        self.write32(addr.wrapping_add(4), v as u32);
    }
    /// An instruction fetch (a board may serve it from a faster path).
    fn fetch32(&mut self, addr: u32) -> u32 {
        self.read32(addr)
    }
}

/// What a board offers the CPU's run loops ([`Ppc603::run_interp`],
/// [`Ppc603::run_jit`]) beyond memory: the per-instruction sync point of
/// the interpreter loop, and what the recompiler needs to reproduce it
/// exactly at block boundaries.
pub trait Host: Bus {
    /// Called before every instruction with the cycle count at its start.
    fn sync(&mut self, _cycles: u64) {}
    /// The earliest cycle count at which `sync` does more than note the
    /// time (raises an interrupt, runs a device).
    fn next_event(&self) -> u64 {
        u64::MAX
    }
    /// The external interrupt line now (None: `Ppc603::irq` is left as is).
    fn irq_line(&self) -> Option<bool> {
        None
    }
    /// Main RAM: physical 0 .. len as plain big-endian bytes whose reads
    /// and writes have no side effects (null / 0: none). The pointer must
    /// stay valid while the CPU runs.
    fn ram(&mut self) -> (*mut u8, usize) {
        (std::ptr::null_mut(), 0)
    }
    /// Must change whenever the board writes main RAM itself (DMA, device
    /// transfers): translated code there is then re-checked.
    fn ram_generation(&self) -> u64 {
        0
    }
    /// True for code addresses outside RAM whose contents never change
    /// (program ROM): code there may be translated.
    fn code_is_static(&self, _pa: u32) -> bool {
        false
    }
}

/// Recompiler counters (measurements, not emulated state).
#[derive(Clone, Copy, Default, Debug)]
pub struct JitStats {
    /// Entries from the run loop into generated code.
    pub entries: u64,
    /// Instructions the run loop interpreted.
    pub steps: u64,
    pub compiled: u64,
    pub invalidated: u64,
    pub flushes: u64,
    /// RAM blocks re-checked after the board wrote RAM.
    pub verified: u64,
    /// Instructions generated code ran through the interpreter.
    pub fallbacks: u64,
    /// Loads / stores the fast tables missed.
    pub slow_loads: u64,
    pub slow_stores: u64,
    /// Cycles of idempotent wait-loop iterations skipped exactly.
    pub skipped_cycles: u64,
    /// Device accesses through cached I/O translations.
    pub io_accesses: u64,
    /// The most frequent interpreter fallbacks: (primary opcode << 16 |
    /// extended opcode, count).
    pub top_fallbacks: [(u32, u64); 8],
    /// The 64 KiB blocks (EA >> 16; | 0x1_0000 for stores) with the most
    /// fast-table misses; with M3_JIT_PROF also device accesses (physical
    /// address >> 16 | 0x2_0000 loads, 0x3_0000 stores).
    pub top_misses: [(u32, u64); 8],
}

/// The recompiler's state beside the CPU: not part of savestates, and a
/// clone (or a loaded state) starts with an empty code cache.
#[derive(Default)]
pub(crate) struct JitSlot(#[cfg(target_arch = "x86_64")] Option<Box<jit::JitState>>);

impl Clone for JitSlot {
    fn clone(&self) -> Self {
        JitSlot::default()
    }
}

/// Translation changes made by the last instructions (for the
/// recompiler's fast tables): everything, or TLB sets.
#[derive(Clone, Copy, Default)]
pub(crate) struct Xlat {
    pub ifull: bool,
    pub dfull: bool,
    pub isets: u32,
    pub dsets: u32,
}

// MSR bits (IBM bit n = 1 << (31 - n)).
pub const MSR_POW: u32 = 1 << 18;
pub const MSR_TGPR: u32 = 1 << 17;
pub const MSR_ILE: u32 = 1 << 16;
pub const MSR_EE: u32 = 1 << 15;
pub const MSR_PR: u32 = 1 << 14;
pub const MSR_FP: u32 = 1 << 13;
pub const MSR_ME: u32 = 1 << 12;
pub const MSR_FE0: u32 = 1 << 11;
pub const MSR_SE: u32 = 1 << 10;
pub const MSR_BE: u32 = 1 << 9;
pub const MSR_FE1: u32 = 1 << 8;
pub const MSR_IP: u32 = 1 << 6;
pub const MSR_IR: u32 = 1 << 5;
pub const MSR_DR: u32 = 1 << 4;
pub const MSR_RI: u32 = 1 << 1;
pub const MSR_LE: u32 = 1;
/// MSR bits an interrupt saves to SRR1 and `rfi` restores.
const MSR_SAVED: u32 = 0x0000_FF73;

// Exception vector offsets.
pub const EXC_RESET: u32 = 0x100;
pub const EXC_MACHINE_CHECK: u32 = 0x200;
pub const EXC_DSI: u32 = 0x300;
pub const EXC_ISI: u32 = 0x400;
pub const EXC_EXTERNAL: u32 = 0x500;
pub const EXC_ALIGNMENT: u32 = 0x600;
pub const EXC_PROGRAM: u32 = 0x700;
pub const EXC_FP_UNAVAILABLE: u32 = 0x800;
pub const EXC_DECREMENTER: u32 = 0x900;
pub const EXC_SYSCALL: u32 = 0xC00;
pub const EXC_TRACE: u32 = 0xD00;
pub const EXC_ITLB_MISS: u32 = 0x1000;
pub const EXC_DTLB_LOAD_MISS: u32 = 0x1100;
pub const EXC_DTLB_STORE_MISS: u32 = 0x1200;

// Program exception reasons in SRR1.
pub const PROG_FP: u32 = 1 << 20;
pub const PROG_ILLEGAL: u32 = 1 << 19;
pub const PROG_PRIVILEGED: u32 = 1 << 18;
pub const PROG_TRAP: u32 = 1 << 17;

// XER bits.
pub const XER_SO: u32 = 1 << 31;
pub const XER_OV: u32 = 1 << 30;
pub const XER_CA: u32 = 1 << 29;

/// Processor version register values: 603e (version 6) and 603ev (7).
pub const PVR_603E: u32 = 0x0006_0103;
pub const PVR_603EV: u32 = 0x0007_0201;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Access {
    Fetch,
    Load,
    Store,
}

/// One 603 TLB entry: its tag (valid bit 31, the VSID and EA bits 4-14:
/// every page-index bit the set index does not cover) and the PTE's lower
/// word (RPN, R, C, WIMG, PP), as `tlbld` / `tlbli` load them.
#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub(crate) struct TlbEntry {
    pub cmp: u64,
    pub rpa: u32,
}

/// 32 sets x 2 ways, indexed by EA bits 15-19.
pub(crate) type Tlb = [[TlbEntry; 2]; 32];

/// Why an access could not be made (the exception is already taken).
pub(crate) struct Fault;

#[derive(Clone)]
pub struct Ppc603 {
    pub gpr: [u32; 32],
    /// The 603's shadow GPR0-3, used while MSR[TGPR] is set (TLB miss
    /// handlers); swapped with gpr[0..4] when TGPR changes.
    pub tgpr: [u32; 4],
    /// Floating-point registers as IEEE double bit patterns.
    pub fpr: [u64; 32],
    pub cr: u32,
    pub xer: u32,
    pub lr: u32,
    pub ctr: u32,
    pub pc: u32,
    pub msr: u32,
    pub fpscr: u32,
    pub srr0: u32,
    pub srr1: u32,
    pub sprg: [u32; 4],
    pub dar: u32,
    pub dsisr: u32,
    pub dec: u32,
    pub tb: u64,
    pub sdr1: u32,
    pub sr: [u32; 16],
    pub ibat: [[u32; 2]; 4],
    pub dbat: [[u32; 2]; 4],
    pub hid0: u32,
    pub hid1: u32,
    pub pvr: u32,
    pub ear: u32,
    pub iabr: u32,
    pub dabr: u32,
    // 603 TLB miss registers.
    pub dmiss: u32,
    pub dcmp: u32,
    pub hash1: u32,
    pub hash2: u32,
    pub imiss: u32,
    pub icmp: u32,
    pub rpa: u32,
    pub(crate) itlb: Tlb,
    pub(crate) dtlb: Tlb,
    /// Next way to replace per set (the 603 keeps one LRU bit per set).
    pub(crate) ilru: u32,
    pub(crate) dlru: u32,
    /// `lwarx` reservation (physical address of the word).
    pub reserve: Option<u32>,
    /// External interrupt line (level).
    pub irq: bool,
    /// A decrementer interrupt is pending (DEC went from 0 to -1).
    pub dec_pending: bool,
    /// CPU cycles per time-base tick (the time base counts at a quarter of
    /// the bus clock).
    pub tb_period: u32,
    tb_frac: u32,
    /// Cycles executed since reset.
    pub cycles: u64,
    /// Address of the instruction being executed and of the next one.
    pub(crate) cia: u32,
    pub(crate) nia: u32,
    /// Set when an exception was taken by the current instruction.
    pub(crate) excepted: bool,
    /// Debug: the last TLB entries loaded (EA, compare word, RPA, data).
    /// Not part of savestates.
    pub tlb_log: std::collections::VecDeque<(u32, u32, u32, bool)>,
    /// Debug: the last page protection fault (EA, SR, TLB tag, RPA, store).
    pub last_protection: Option<(u32, u32, u64, u32, bool)>,
    /// Measurement knob for page protection on TLB hits: 0 = the
    /// architecture's key / PP table, 1 = Ks also for user accesses,
    /// 2 = no check. Not part of savestates.
    pub prot_mode: u8,
    pub(crate) xlat: Xlat,
    pub(crate) jit: JitSlot,
}

impl Ppc603 {
    /// A CPU after a hard reset, `pvr` = [`PVR_603E`] or [`PVR_603EV`];
    /// `tb_period` = CPU cycles per time-base tick (4 x the CPU / bus
    /// clock ratio).
    pub fn new(pvr: u32, tb_period: u32) -> Self {
        let mut cpu = Ppc603 {
            gpr: [0; 32],
            tgpr: [0; 4],
            fpr: [0; 32],
            cr: 0,
            xer: 0,
            lr: 0,
            ctr: 0,
            pc: 0,
            msr: 0,
            fpscr: 0,
            srr0: 0,
            srr1: 0,
            sprg: [0; 4],
            dar: 0,
            dsisr: 0,
            dec: 0,
            tb: 0,
            sdr1: 0,
            sr: [0; 16],
            ibat: [[0; 2]; 4],
            dbat: [[0; 2]; 4],
            hid0: 0,
            hid1: 0,
            pvr,
            ear: 0,
            iabr: 0,
            dabr: 0,
            dmiss: 0,
            dcmp: 0,
            hash1: 0,
            hash2: 0,
            imiss: 0,
            icmp: 0,
            rpa: 0,
            itlb: [[TlbEntry::default(); 2]; 32],
            dtlb: [[TlbEntry::default(); 2]; 32],
            ilru: 0,
            dlru: 0,
            reserve: None,
            irq: false,
            dec_pending: false,
            tb_period: tb_period.max(1),
            tb_frac: 0,
            cycles: 0,
            cia: 0,
            nia: 0,
            excepted: false,
            tlb_log: std::collections::VecDeque::new(),
            last_protection: None,
            prot_mode: 0,
            xlat: Xlat::default(),
            jit: JitSlot::default(),
        };
        cpu.reset();
        cpu
    }

    /// Hard reset: MSR = IP (vectors at 0xFFF0_0000), PC = the reset vector.
    pub fn reset(&mut self) {
        self.msr = MSR_IP;
        self.pc = 0xFFF0_0000 | EXC_RESET;
        self.reserve = None;
        self.dec_pending = false;
        self.excepted = false;
    }

    pub fn set_external_irq(&mut self, level: bool) {
        self.irq = level;
    }

    /// Takes exception `vector` with `srr0` as the return address; `extra`
    /// are the exception-specific SRR1 bits (0-15).
    pub(crate) fn exception(&mut self, vector: u32, srr0: u32, extra: u32) {
        self.srr0 = srr0;
        self.srr1 = (self.msr & MSR_SAVED) | extra;
        let mut msr = self.msr & (MSR_ME | MSR_IP | MSR_ILE | MSR_TGPR);
        if self.msr & MSR_ILE != 0 {
            msr |= MSR_LE;
        }
        if matches!(vector, EXC_ITLB_MISS | EXC_DTLB_LOAD_MISS | EXC_DTLB_STORE_MISS) {
            msr |= MSR_TGPR;
        } else {
            msr &= !MSR_TGPR;
        }
        self.set_msr(msr);
        let base = if self.msr & MSR_IP != 0 { 0xFFF0_0000 } else { 0 };
        self.nia = base | vector;
        self.excepted = true;
    }

    /// Writes MSR, swapping the shadow GPRs when TGPR changes.
    pub(crate) fn set_msr(&mut self, v: u32) {
        if (self.msr ^ v) & MSR_TGPR != 0 {
            for i in 0..4 {
                std::mem::swap(&mut self.gpr[i], &mut self.tgpr[i]);
            }
        }
        self.msr = v;
    }

    /// Advances the time base and decrementer by `cycles` CPU cycles.
    pub fn advance_timers(&mut self, cycles: u32) {
        let total = self.tb_frac + cycles;
        let ticks = total / self.tb_period;
        self.tb_frac = total % self.tb_period;
        if ticks == 0 {
            return;
        }
        self.tb = self.tb.wrapping_add(ticks as u64);
        let before = self.dec;
        self.dec = before.wrapping_sub(ticks);
        // The interrupt is requested when bit 0 changes from 0 to 1.
        if before & 0x8000_0000 == 0 && (ticks > before || self.dec & 0x8000_0000 != 0) {
            self.dec_pending = true;
        }
    }

    /// Runs at least `cycles` CPU cycles; returns the cycles used.
    pub fn run(&mut self, bus: &mut impl Bus, cycles: u64) -> u64 {
        let start = self.cycles;
        while self.cycles - start < cycles {
            self.step(bus);
        }
        self.cycles - start
    }

    /// The board loop: before every instruction `bus.sync(cycles)` and the
    /// interrupt line, then [`Ppc603::step`], until `cycles >= end`.
    /// Returns the external interrupts taken.
    pub fn run_interp<B: Host>(&mut self, bus: &mut B, end: u64) -> u64 {
        let mut ext = 0;
        while self.cycles < end {
            bus.sync(self.cycles);
            if let Some(l) = bus.irq_line() {
                self.irq = l;
            }
            self.step(bus);
            if self.excepted && self.pc & 0xFFFF == EXC_EXTERNAL {
                ext += 1;
            }
        }
        ext
    }

    /// [`Ppc603::run_interp`] through the recompiler (x86-64; elsewhere,
    /// or without executable memory, the interpreter): same results, same
    /// cycles, same interrupts.
    pub fn run_jit<B: Host>(&mut self, bus: &mut B, end: u64) -> u64 {
        #[cfg(target_arch = "x86_64")]
        {
            let mut state = match self.jit.0.take() {
                Some(s) => s,
                None => match jit::JitState::new() {
                    Some(s) => Box::new(s),
                    None => return self.run_interp(bus, end),
                },
            };
            let ext = state.run(self, bus, end);
            self.jit.0 = Some(state);
            ext
        }
        #[cfg(not(target_arch = "x86_64"))]
        self.run_interp(bus, end)
    }

    /// The recompiler's counters (None before it ran).
    pub fn jit_stats(&self) -> Option<JitStats> {
        #[cfg(target_arch = "x86_64")]
        return self.jit.0.as_ref().map(|s| s.stats());
        #[cfg(not(target_arch = "x86_64"))]
        None
    }

    /// Drops all translated code (e.g. after the board replaced RAM).
    pub fn jit_flush(&mut self) {
        self.jit = JitSlot::default();
    }

    /// Takes a pending interrupt or executes one instruction. Returns the
    /// CPU cycles used.
    pub fn step(&mut self, bus: &mut impl Bus) -> u32 {
        self.excepted = false;
        if self.msr & MSR_EE != 0 {
            if self.irq {
                self.nia = self.pc;
                self.exception(EXC_EXTERNAL, self.pc, 0);
                return self.finish(1);
            }
            if self.dec_pending {
                self.dec_pending = false;
                self.nia = self.pc;
                self.exception(EXC_DECREMENTER, self.pc, 0);
                return self.finish(1);
            }
        }
        self.cia = self.pc;
        self.nia = self.pc.wrapping_add(4);
        let word = match self.translate(bus, self.pc, Access::Fetch) {
            Ok(pa) => bus.fetch32(pa),
            Err(Fault) => return self.finish(1),
        };
        let cycles = self.execute(bus, word);
        if self.msr & MSR_SE != 0 && !self.excepted {
            let next = self.nia;
            self.exception(EXC_TRACE, next, 0);
        }
        self.finish(cycles)
    }

    fn finish(&mut self, cycles: u32) -> u32 {
        self.pc = self.nia;
        self.cycles += cycles as u64;
        self.advance_timers(cycles);
        cycles
    }

    // ---- address translation ------------------------------------------

    /// Effective -> physical address for an access, or the exception taken.
    pub(crate) fn translate(&mut self, _bus: &mut impl Bus, ea: u32, acc: Access) -> Result<u32, Fault> {
        let on = if acc == Access::Fetch { self.msr & MSR_IR } else { self.msr & MSR_DR };
        if on == 0 {
            return Ok(ea);
        }
        let user = self.msr & MSR_PR != 0;
        let bats = if acc == Access::Fetch { self.ibat } else { self.dbat };
        for [u, l] in bats {
            let valid = if user { u & 1 != 0 } else { u & 2 != 0 };
            if !valid {
                continue;
            }
            let bl = (u >> 2) & 0x7FF;
            let mask = !(bl << 17) & 0xFFFE_0000;
            if ea & mask != u & mask {
                continue;
            }
            let pp = l & 3;
            if pp == 0 || (acc == Access::Store && pp & 1 != 0) {
                return Err(self.protection(ea, acc));
            }
            return Ok((l & mask) | (ea & !mask));
        }
        self.translate_page(ea, acc, user)
    }

    /// Page translation through the 603's TLBs; a miss takes the 603's
    /// software reload exception.
    fn translate_page(&mut self, ea: u32, acc: Access, user: bool) -> Result<u32, Fault> {
        let sr = self.sr[(ea >> 28) as usize];
        let vsid = sr & 0x00FF_FFFF;
        let api = (ea >> 22) & 0x3F;
        let cmp = 0x8000_0000 | (vsid << 7) | api;
        let set = ((ea >> 12) & 31) as usize;
        let tag = tlb_tag(vsid, ea);
        let tlb = if acc == Access::Fetch { &self.itlb } else { &self.dtlb };
        let hit = tlb[set].iter().position(|e| e.cmp == tag);
        let Some(way) = hit else {
            return Err(self.tlb_miss(ea, acc, cmp, vsid, user));
        };
        let rpa = tlb[set][way].rpa;
        let key = if user && self.prot_mode != 1 { sr & (1 << 29) != 0 } else { sr & (1 << 30) != 0 };
        let pp = rpa & 3;
        let allowed = self.prot_mode == 2 || match (key, pp) {
            (false, 3) => acc != Access::Store,
            (false, _) => true,
            (true, 0) => false,
            (true, 2) => true,
            (true, _) => acc != Access::Store,
        };
        if !allowed {
            let e = tlb[set][way];
            self.last_protection = Some((ea, sr, e.cmp, e.rpa, acc == Access::Store));
            return Err(self.protection(ea, acc));
        }
        if acc == Access::Fetch && sr & (1 << 28) != 0 {
            // No-execute segment.
            self.exception(EXC_ISI, ea, 1 << 28);
            return Err(Fault);
        }
        // The 603 does not set C itself: a store to a page whose cached PTE
        // has C = 0 takes the store miss so software can set it.
        if acc == Access::Store && rpa & 0x80 == 0 {
            return Err(self.tlb_miss(ea, acc, cmp, vsid, user));
        }
        Ok((rpa & 0xFFFF_F000) | (ea & 0xFFF))
    }

    fn protection(&mut self, ea: u32, acc: Access) -> Fault {
        if acc == Access::Fetch {
            self.exception(EXC_ISI, self.cia, 1 << 27);
        } else {
            self.dar = ea;
            self.dsisr = (1 << 27) | if acc == Access::Store { 1 << 25 } else { 0 };
            self.exception(EXC_DSI, self.cia, 0);
        }
        Fault
    }

    /// The 603's TLB miss exception: IMISS/DMISS, ICMP/DCMP and the two
    /// PTEG addresses for the handler, SRR1 = CR0 (bits 0-3), key (12),
    /// D/I (13), way to replace (14), store (15).
    fn tlb_miss(&mut self, ea: u32, acc: Access, cmp: u32, vsid: u32, user: bool) -> Fault {
        let page = (ea >> 12) & 0xFFFF;
        let hash = (vsid & 0x7FFFF) ^ page;
        let pteg = |h: u32, sdr1: u32| {
            let org = sdr1 & 0xFFFF_0000;
            let mask = sdr1 & 0x1FF;
            let hi = ((h >> 10) & 0x1FF) & mask;
            org | (hi << 16) | ((h & 0x3FF) << 6)
        };
        let h1 = pteg(hash, self.sdr1);
        let h2 = pteg(!hash & 0x7FFFF, self.sdr1);
        let sr = self.sr[(ea >> 28) as usize];
        let key = if user { sr & (1 << 29) != 0 } else { sr & (1 << 30) != 0 };
        let set = (ea >> 12) & 31;
        let (vector, way) = if acc == Access::Fetch {
            self.imiss = ea;
            self.icmp = cmp;
            (EXC_ITLB_MISS, (self.ilru >> set) & 1)
        } else {
            self.dmiss = ea;
            self.dcmp = cmp;
            let v = if acc == Access::Store { EXC_DTLB_STORE_MISS } else { EXC_DTLB_LOAD_MISS };
            (v, (self.dlru >> set) & 1)
        };
        self.hash1 = h1;
        self.hash2 = h2;
        let extra = (self.cr & 0xF000_0000)
            | ((key as u32) << 19)
            | (((acc == Access::Fetch) as u32) << 18)
            | (way << 17)
            | (((acc == Access::Store) as u32) << 16);
        let srr0 = if acc == Access::Fetch { ea } else { self.cia };
        self.exception(vector, srr0, extra);
        Fault
    }

    /// `tlbld` / `tlbli`: loads the entry for `ea` from DCMP/ICMP and RPA
    /// into the way SRR1[14] names, and flips that set's LRU bit.
    pub(crate) fn tlb_load(&mut self, ea: u32, data: bool) {
        let set = ((ea >> 12) & 31) as usize;
        let way = ((self.srr1 >> 17) & 1) as usize;
        let cmp = if data { self.dcmp } else { self.icmp };
        let tag = if cmp & 0x8000_0000 != 0 { tlb_tag((cmp >> 7) & 0x00FF_FFFF, ea) } else { 0 };
        let e = TlbEntry { cmp: tag, rpa: self.rpa };
        if self.tlb_log.len() == 16 {
            self.tlb_log.pop_front();
        }
        self.tlb_log.push_back((ea, cmp, e.rpa, data));
        if data { self.xlat.dsets |= 1 << set } else { self.xlat.isets |= 1 << set }
        if data {
            self.dtlb[set][way] = e;
            self.dlru ^= 1 << set;
        } else {
            self.itlb[set][way] = e;
            self.ilru ^= 1 << set;
        }
    }

    /// `tlbie`: invalidates both ways of the set `ea` selects, in both TLBs.
    pub(crate) fn tlb_invalidate(&mut self, ea: u32) {
        let set = ((ea >> 12) & 31) as usize;
        self.xlat.isets |= 1 << set;
        self.xlat.dsets |= 1 << set;
        self.itlb[set] = [TlbEntry::default(); 2];
        self.dtlb[set] = [TlbEntry::default(); 2];
    }

    // ---- data access ----------------------------------------------------

    pub(crate) fn load_mem<const N: usize>(&mut self, bus: &mut impl Bus, ea: u32) -> Result<u64, Fault> {
        let pa = self.translate(bus, ea, Access::Load)?;
        if ea as usize % N == 0 {
            return Ok(match N {
                1 => bus.read8(pa) as u64,
                2 => bus.read16(pa) as u64,
                4 => bus.read32(pa) as u64,
                _ => bus.read64(pa),
            });
        }
        let mut v = 0u64;
        for i in 0..N as u32 {
            let a = ea.wrapping_add(i);
            let p = if i == 0 || a & 0xFFF == 0 { self.translate(bus, a, Access::Load)? } else { pa.wrapping_add(i) };
            v = (v << 8) | bus.read8(p) as u64;
        }
        Ok(v)
    }

    pub(crate) fn store_mem<const N: usize>(&mut self, bus: &mut impl Bus, ea: u32, v: u64) -> Result<(), Fault> {
        let pa = self.translate(bus, ea, Access::Store)?;
        if ea as usize % N == 0 {
            match N {
                1 => bus.write8(pa, v as u8),
                2 => bus.write16(pa, v as u16),
                4 => bus.write32(pa, v as u32),
                _ => bus.write64(pa, v),
            }
            return Ok(());
        }
        // Translate every page first so a fault leaves memory unchanged.
        let mut pas = [0u32; 8];
        for i in 0..N as u32 {
            let a = ea.wrapping_add(i);
            pas[i as usize] = if i == 0 { pa } else if a & 0xFFF == 0 {
                self.translate(bus, a, Access::Store)?
            } else {
                pas[i as usize - 1].wrapping_add(1)
            };
        }
        for i in 0..N {
            bus.write8(pas[i], (v >> (8 * (N - 1 - i))) as u8);
        }
        Ok(())
    }

    // ---- savestates -----------------------------------------------------

    const STATE_MAGIC: u32 = 0x5050_4333; // "PPC3"

    pub fn save_state(&self) -> Vec<u8> {
        let mut w = Vec::with_capacity(1024);
        let u32s = |v: &[u32], w: &mut Vec<u8>| v.iter().for_each(|x| w.extend_from_slice(&x.to_le_bytes()));
        u32s(&[Self::STATE_MAGIC, 2], &mut w);
        u32s(&self.gpr, &mut w);
        u32s(&self.tgpr, &mut w);
        for f in self.fpr {
            w.extend_from_slice(&f.to_le_bytes());
        }
        u32s(&[self.cr, self.xer, self.lr, self.ctr, self.pc, self.msr, self.fpscr, self.srr0, self.srr1], &mut w);
        u32s(&self.sprg, &mut w);
        u32s(&[self.dar, self.dsisr, self.dec, self.sdr1, self.hid0, self.hid1, self.pvr, self.ear, self.iabr, self.dabr], &mut w);
        w.extend_from_slice(&self.tb.to_le_bytes());
        u32s(&self.sr, &mut w);
        for b in self.ibat.iter().chain(&self.dbat) {
            u32s(b, &mut w);
        }
        u32s(&[self.dmiss, self.dcmp, self.hash1, self.hash2, self.imiss, self.icmp, self.rpa, self.ilru, self.dlru], &mut w);
        for t in [&self.itlb, &self.dtlb] {
            for set in t {
                for e in set {
                    u32s(&[e.cmp as u32, (e.cmp >> 32) as u32, e.rpa], &mut w);
                }
            }
        }
        u32s(&[
            self.reserve.is_some() as u32,
            self.reserve.unwrap_or(0),
            self.irq as u32,
            self.dec_pending as u32,
            self.tb_period,
            self.tb_frac,
        ], &mut w);
        w.extend_from_slice(&self.cycles.to_le_bytes());
        w
    }

    pub fn load_state(&mut self, data: &[u8]) -> Result<(), String> {
        let mut r = Reader { b: data, at: 0 };
        if r.u32()? != Self::STATE_MAGIC || r.u32()? != 2 {
            return Err("not a PowerPC 603 state".into());
        }
        let mut c = self.clone();
        for g in c.gpr.iter_mut() { *g = r.u32()?; }
        for g in c.tgpr.iter_mut() { *g = r.u32()?; }
        for f in c.fpr.iter_mut() { *f = r.u64()?; }
        for x in [&mut c.cr, &mut c.xer, &mut c.lr, &mut c.ctr, &mut c.pc, &mut c.msr, &mut c.fpscr, &mut c.srr0, &mut c.srr1] { *x = r.u32()?; }
        for s in c.sprg.iter_mut() { *s = r.u32()?; }
        for x in [&mut c.dar, &mut c.dsisr, &mut c.dec, &mut c.sdr1, &mut c.hid0, &mut c.hid1, &mut c.pvr, &mut c.ear, &mut c.iabr, &mut c.dabr] { *x = r.u32()?; }
        c.tb = r.u64()?;
        for s in c.sr.iter_mut() { *s = r.u32()?; }
        for b in c.ibat.iter_mut().chain(c.dbat.iter_mut()) {
            b[0] = r.u32()?;
            b[1] = r.u32()?;
        }
        for x in [&mut c.dmiss, &mut c.dcmp, &mut c.hash1, &mut c.hash2, &mut c.imiss, &mut c.icmp, &mut c.rpa, &mut c.ilru, &mut c.dlru] { *x = r.u32()?; }
        for t in [&mut c.itlb, &mut c.dtlb] {
            for set in t.iter_mut() {
                for e in set.iter_mut() {
                    e.cmp = r.u64()?;
                    e.rpa = r.u32()?;
                }
            }
        }
        let has = r.u32()? != 0;
        let res = r.u32()?;
        c.reserve = has.then_some(res);
        c.irq = r.u32()? != 0;
        c.dec_pending = r.u32()? != 0;
        c.tb_period = r.u32()?.max(1);
        c.tb_frac = r.u32()?;
        c.cycles = r.u64()?;
        *self = c;
        Ok(())
    }
}

/// A TLB tag: valid, the 24-bit VSID and EA bits 4-14 (the page index
/// bits above the 5 that select the set).
#[inline]
pub(crate) fn tlb_tag(vsid: u32, ea: u32) -> u64 {
    1 << 63 | (vsid as u64) << 11 | ((ea >> 17) & 0x7FF) as u64
}

struct Reader<'a> {
    b: &'a [u8],
    at: usize,
}

impl Reader<'_> {
    fn u32(&mut self) -> Result<u32, String> {
        let s = self.b.get(self.at..self.at + 4).ok_or("PowerPC state is truncated")?;
        self.at += 4;
        Ok(u32::from_le_bytes(s.try_into().unwrap()))
    }
    fn u64(&mut self) -> Result<u64, String> {
        Ok(self.u32()? as u64 | (self.u32()? as u64) << 32)
    }
}
