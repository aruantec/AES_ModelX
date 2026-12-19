//! Synthetic tests from the architecture's instruction definitions.

use super::fpu::{double_to_single_store, single_to_double};
use super::int::rot_mask;
use super::*;

/// 1 MiB of RAM at 0 and 1 MiB at 0xFFF0_0000 (the reset vectors).
struct Mem {
    ram: Vec<u8>,
    high: Vec<u8>,
}

impl Mem {
    fn new() -> Self {
        Mem { ram: vec![0; 1 << 20], high: vec![0; 1 << 20] }
    }
    fn slot(&mut self, a: u32) -> &mut u8 {
        if a >= 0xFFF0_0000 { &mut self.high[(a - 0xFFF0_0000) as usize] } else { &mut self.ram[(a & 0xF_FFFF) as usize] }
    }
    fn put(&mut self, a: u32, words: &[u32]) {
        for (i, w) in words.iter().enumerate() {
            self.write32(a + 4 * i as u32, *w);
        }
    }
}

impl Bus for Mem {
    fn read8(&mut self, a: u32) -> u8 { *self.slot(a) }
    fn read16(&mut self, a: u32) -> u16 { (self.read8(a) as u16) << 8 | self.read8(a + 1) as u16 }
    fn read32(&mut self, a: u32) -> u32 { (self.read16(a) as u32) << 16 | self.read16(a + 2) as u32 }
    fn write8(&mut self, a: u32, v: u8) { *self.slot(a) = v; }
    fn write16(&mut self, a: u32, v: u16) { self.write8(a, (v >> 8) as u8); self.write8(a + 1, v as u8); }
    fn write32(&mut self, a: u32, v: u32) { self.write16(a, (v >> 16) as u16); self.write16(a + 2, v as u16); }
}

// ---- a small assembler ---------------------------------------------------

fn d(op: u32, t: u32, a: u32, imm: i32) -> u32 { op << 26 | t << 21 | a << 16 | (imm as u32 & 0xFFFF) }
fn x(t: u32, a: u32, b: u32, xo: u32, rc: u32) -> u32 { 31 << 26 | t << 21 | a << 16 | b << 11 | xo << 1 | rc }
fn xo(t: u32, a: u32, b: u32, oe: u32, op: u32, rc: u32) -> u32 { 31 << 26 | t << 21 | a << 16 | b << 11 | oe << 10 | op << 1 | rc }
fn rlw(op: u32, a: u32, s: u32, sh: u32, mb: u32, me: u32, rc: u32) -> u32 { op << 26 | s << 21 | a << 16 | sh << 11 | mb << 6 | me << 1 | rc }
fn fa(op: u32, t: u32, a: u32, b: u32, c: u32, x: u32, rc: u32) -> u32 { op << 26 | t << 21 | a << 16 | b << 11 | c << 6 | x << 1 | rc }
fn fx(t: u32, a: u32, b: u32, x: u32, rc: u32) -> u32 { 63 << 26 | t << 21 | a << 16 | b << 11 | x << 1 | rc }
fn bc(bo: u32, bi: u32, disp: i32, lk: u32) -> u32 { 16 << 26 | bo << 21 | bi << 16 | (disp as u32 & 0xFFFC) | lk }
fn b(disp: i32, lk: u32) -> u32 { 18 << 26 | (disp as u32 & 0x03FF_FFFC) | lk }
fn spr(n: u32) -> u32 { (n & 31) << 16 | (n >> 5) << 11 }
fn mtspr(n: u32, s: u32) -> u32 { 31 << 26 | s << 21 | spr(n) | 467 << 1 }
fn mfspr(t: u32, n: u32) -> u32 { 31 << 26 | t << 21 | spr(n) | 339 << 1 }
const SC: u32 = 17 << 26 | 2;
const RFI: u32 = 19 << 26 | 50 << 1;
const NOP: u32 = 24 << 26;

/// A CPU in supervisor mode with FP enabled, running `prog` at 0x1000.
fn setup(prog: &[u32]) -> (Ppc603, Mem) {
    let mut cpu = Ppc603::new(PVR_603E, 4);
    let mut m = Mem::new();
    m.put(0x1000, prog);
    cpu.pc = 0x1000;
    cpu.msr = MSR_FP;
    // Far from 0: DEC passing zero requests its interrupt.
    cpu.dec = 0x7FFF_FFFF;
    (cpu, m)
}

fn steps(cpu: &mut Ppc603, m: &mut Mem, n: usize) {
    for _ in 0..n {
        cpu.step(m);
    }
}

// ---- integer ---------------------------------------------------------------

#[test]
fn reset_starts_at_the_high_reset_vector() {
    let cpu = Ppc603::new(PVR_603EV, 4);
    assert_eq!(cpu.pc, 0xFFF0_0100);
    assert_eq!(cpu.msr, MSR_IP);
    assert_eq!(cpu.pvr, PVR_603EV);
}

#[test]
fn immediate_arithmetic_and_cr0() {
    let (mut cpu, mut m) = setup(&[
        d(14, 3, 0, -5),            // li r3,-5
        d(15, 4, 0, 0x1234),        // lis r4,0x1234
        d(14, 4, 4, 0x5678),        // addi r4,r4,0x5678
        d(13, 5, 3, 5),             // addic. r5,r3,5 -> 0, CA
        d(8, 6, 3, 10),             // subfic r6,r3,10 -> 15
        d(7, 7, 3, 3),              // mulli r7,r3,3
        d(28, 3, 8, 0xFF),          // andi. r8,r3,0xff (andi.: rS=3, rA=8)
    ]);
    steps(&mut cpu, &mut m, 7);
    assert_eq!(cpu.gpr[3], (-5i32) as u32);
    assert_eq!(cpu.gpr[4], 0x1234_5678);
    assert_eq!(cpu.gpr[5], 0);
    assert_eq!(cpu.gpr[6], 15);
    assert_eq!(cpu.gpr[7], (-15i32) as u32);
    assert_eq!(cpu.gpr[8], 0xFB);
    assert_eq!(cpu.cr >> 28, 0b0100, "andi. result positive");
    assert!(cpu.xer & XER_CA == 0, "subfic: !(-5) + 10 + 1 does not carry");
}

#[test]
fn carries_overflow_and_summary_overflow() {
    let (mut cpu, mut m) = setup(&[
        xo(5, 3, 4, 0, 10, 0),      // addc r5,r3,r4
        xo(6, 3, 4, 0, 138, 0),     // adde r6,r3,r4 (CA from addc)
        xo(7, 3, 3, 1, 266, 1),     // addo. r7,r3,r3: overflow
        xo(8, 4, 3, 0, 8, 0),       // subfc r8,r4,r3 = r3 - r4
        xo(9, 3, 0, 1, 104, 0),     // nego r9,r3
        xo(10, 4, 0, 0, 202, 0),    // addze r10,r4
        xo(11, 4, 0, 0, 234, 0),    // addme r11,r4
        xo(12, 4, 0, 0, 232, 0),    // subfme r12,r4
    ]);
    cpu.gpr[3] = 0x8000_0000;
    cpu.gpr[4] = 0x8000_0001;
    steps(&mut cpu, &mut m, 8);
    assert_eq!(cpu.gpr[5], 1);
    assert_eq!(cpu.gpr[6], 2, "adde adds the carry of addc");
    assert_eq!(cpu.gpr[7], 0);
    assert_eq!(cpu.cr >> 28, 0b0011, "addo. zero result with SO");
    assert_eq!(cpu.gpr[8], 0xFFFF_FFFF, "0x8000_0000 - 0x8000_0001");
    assert_eq!(cpu.gpr[9], 0x8000_0000);
    assert!(cpu.xer & XER_OV != 0 && cpu.xer & XER_SO != 0, "nego of 0x8000_0000 overflows");
    // subfc borrowed (CA = 0), so addze adds 0 and addme subtracts 1.
    assert_eq!(cpu.gpr[10], 0x8000_0001);
    assert_eq!(cpu.gpr[11], 0x8000_0000);
    // addme carried (CA = 1): subfme = !r4 + CA - 1 = !r4.
    assert_eq!(cpu.gpr[12], !0x8000_0001u32);
}

#[test]
fn rotates_masks_and_shifts() {
    assert_eq!(rot_mask(0, 31), u32::MAX);
    assert_eq!(rot_mask(16, 23), 0x0000_FF00);
    assert_eq!(rot_mask(28, 3), 0xF000_000F);
    let (mut cpu, mut m) = setup(&[
        rlw(21, 4, 3, 8, 24, 31, 0),    // rlwinm r4,r3,8,24,31 (extrwi)
        rlw(20, 5, 3, 16, 0, 15, 0),    // rlwimi r5,r3,16,0,15
        x(3, 6, 7, 24, 0),              // slw r6,r3,r7
        x(3, 8, 7, 536, 0),             // srw r8,r3,r7
        x(9, 10, 7, 792, 0),            // sraw r10,r9,r7
        x(9, 11, 4, 824, 0),            // srawi r11,r9,4 (rS=9, rA=11, SH=4)
        x(3, 12, 0, 26, 0),             // cntlzw r12,r3
        x(9, 13, 0, 954, 0),            // extsb r13,r9
    ]);
    cpu.gpr[3] = 0x1234_5678;
    cpu.gpr[5] = 0xAAAA_BBBB;
    cpu.gpr[7] = 4;
    cpu.gpr[9] = 0xFFFF_FF81; // -127
    steps(&mut cpu, &mut m, 8);
    assert_eq!(cpu.gpr[4], 0x12);
    assert_eq!(cpu.gpr[5], 0x5678_BBBB);
    assert_eq!(cpu.gpr[6], 0x2345_6780);
    assert_eq!(cpu.gpr[8], 0x0123_4567);
    assert_eq!(cpu.gpr[10], 0xFFFF_FFF8);
    assert_eq!(cpu.gpr[11], 0xFFFF_FFF8);
    assert!(cpu.xer & XER_CA != 0, "a negative value shifted out 1 bits");
    assert_eq!(cpu.gpr[12], 3);
    assert_eq!(cpu.gpr[13], 0xFFFF_FF81);
    // Shift amounts 32-63 give 0 (or the sign).
    let (mut cpu, mut m) = setup(&[x(3, 4, 5, 24, 0), x(6, 7, 5, 792, 0)]);
    cpu.gpr[3] = 1;
    cpu.gpr[5] = 40;
    cpu.gpr[6] = 0x8000_0000;
    steps(&mut cpu, &mut m, 2);
    assert_eq!((cpu.gpr[4], cpu.gpr[7]), (0, u32::MAX));
}

#[test]
fn multiply_and_divide() {
    let (mut cpu, mut m) = setup(&[
        xo(5, 3, 4, 0, 235, 0),     // mullw
        xo(6, 3, 4, 0, 75, 0),      // mulhw
        xo(7, 3, 4, 0, 11, 0),      // mulhwu
        xo(8, 3, 4, 0, 491, 0),     // divw
        xo(9, 3, 4, 0, 459, 0),     // divwu
        xo(10, 3, 0, 1, 491, 0),    // divwo r10,r3,r0 (r0 = 0): overflow
    ]);
    cpu.gpr[3] = (-100_000i32) as u32;
    cpu.gpr[4] = 70_000;
    steps(&mut cpu, &mut m, 6);
    let p = -100_000i64 * 70_000;
    assert_eq!(cpu.gpr[5], p as u32);
    assert_eq!(cpu.gpr[6], (p >> 32) as u32);
    assert_eq!(cpu.gpr[7], ((cpu.gpr[3] as u64 * 70_000) >> 32) as u32);
    assert_eq!(cpu.gpr[8], (-1i32) as u32);
    assert_eq!(cpu.gpr[9], cpu.gpr[3] / 70_000);
    assert!(cpu.xer & XER_OV != 0);
}

#[test]
fn compares_and_condition_register_logic() {
    let (mut cpu, mut m) = setup(&[
        x(1 << 2, 3, 4, 0, 0),          // cmpw cr1,r3,r4
        x(2 << 2, 3, 4, 32, 0),         // cmplw cr2,r3,r4
        d(11, 3 << 2, 3, -1),           // cmpwi cr3,r3,-1
        19 << 26 | 0 << 21 | 4 << 16 | 8 << 11 | 449 << 1, // cror 0,4,8
        19 << 26 | 7 << 23 | 1 << 18,   // mcrf cr7,cr1
        x(9, 0, 0, 19, 0),              // mfcr r9
    ]);
    cpu.gpr[3] = 0xFFFF_FFFF; // -1 signed, max unsigned
    cpu.gpr[4] = 1;
    steps(&mut cpu, &mut m, 6);
    assert_eq!((cpu.cr >> 24) & 0xF, 0b1000, "cr1: -1 < 1 signed");
    assert_eq!((cpu.cr >> 20) & 0xF, 0b0100, "cr2: unsigned greater");
    assert_eq!((cpu.cr >> 16) & 0xF, 0b0010, "cr3: equal");
    assert!(cpu.cr & 0x8000_0000 != 0, "cror");
    assert_eq!(cpu.cr & 0xF, 0b1000, "mcrf");
    assert_eq!(cpu.gpr[9], cpu.cr);
    // mtcrf with a mask.
    let (mut cpu, mut m) = setup(&[31 << 26 | 3 << 21 | 0x81 << 12 | 144 << 1]);
    cpu.gpr[3] = 0x1234_5678;
    steps(&mut cpu, &mut m, 1);
    assert_eq!(cpu.cr, 0x1000_0008);
}

#[test]
fn branches_counters_and_links() {
    // A ctr loop adding 1 per pass, a call / return and an indirect jump.
    let (mut cpu, mut m) = setup(&[
        d(14, 3, 0, 5),                 // 1000 li r3,5
        mtspr(9, 3),                    // 1004 mtctr r3
        d(14, 4, 0, 0),                 // 1008 li r4,0
        d(14, 4, 4, 1),                 // 100c addi r4,r4,1
        bc(16, 0, -4, 0),               // 1010 bdnz 100c
        b(0x20, 1),                     // 1014 bl 1034
        d(14, 6, 0, 7),                 // 1018 li r6,7
        mfspr(7, 8),                    // 101c mflr r7 (still 1018)
        d(14, 8, 0, 0x1040),            // 1020 li r8,0x1040
        mtspr(9, 8),                    // 1024 mtctr r8
        19 << 26 | 20 << 21 | 528 << 1, // 1028 bctr
        NOP, NOP,                       // 102c 1030
        d(14, 5, 0, 9),                 // 1034 li r5,9
        19 << 26 | 20 << 21 | 16 << 1,  // 1038 blr
        NOP,                            // 103c
        d(14, 9, 0, 1),                 // 1040 li r9,1
    ]);
    steps(&mut cpu, &mut m, 3 + 10 + 1 + 2 + 1 + 1 + 3 + 1);
    assert_eq!(cpu.gpr[4], 5);
    assert_eq!(cpu.gpr[5], 9);
    assert_eq!(cpu.gpr[6], 7);
    assert_eq!(cpu.gpr[7], 0x1018);
    assert_eq!(cpu.gpr[9], 1);
    assert_eq!(cpu.ctr, 0x1040);
}

#[test]
fn loads_stores_and_their_update_forms() {
    let (mut cpu, mut m) = setup(&[
        d(36, 3, 4, 0),         // stw r3,0(r4)
        d(34, 5, 4, 0),         // lbz r5,0(r4)
        d(42, 6, 4, 2),         // lha r6,2(r4)
        d(40, 7, 4, 2),         // lhz r7,2(r4)
        d(37, 3, 4, 8),         // stwu r3,8(r4)
        d(33, 8, 4, 0),         // lwzu r8,0(r4)
        d(32, 9, 4, 1),         // lwz r9,1(r4): misaligned
        x(10, 0, 4, 534, 0),    // lwbrx r10,0,r4
        x(3, 0, 11, 918, 0),    // sthbrx r3,0,r11
    ]);
    cpu.gpr[3] = 0x89AB_CDEF;
    cpu.gpr[4] = 0x2000;
    cpu.gpr[11] = 0x3000;
    steps(&mut cpu, &mut m, 9);
    assert_eq!(cpu.gpr[5], 0x89);
    assert_eq!(cpu.gpr[6], 0xFFFF_CDEF);
    assert_eq!(cpu.gpr[7], 0xCDEF);
    assert_eq!(cpu.gpr[4], 0x2008);
    assert_eq!(cpu.gpr[8], 0x89AB_CDEF);
    assert_eq!(cpu.gpr[9], 0xABCD_EF00);
    assert_eq!(cpu.gpr[10], 0xEFCD_AB89);
    assert_eq!(m.read16(0x3000), 0xEFCD);
}

#[test]
fn multiple_and_string_transfers() {
    let (mut cpu, mut m) = setup(&[
        d(47, 29, 0, 0x2000),           // stmw r29,0x2000(0)
        d(46, 26, 0, 0x2000),           // lmw r26,0x2000(0)
        31 << 26 | 20 << 21 | 0 << 16 | 7 << 11 | 725 << 1, // stswi r20,0,7 (rA=0)
        31 << 26 | 22 << 21 | 0 << 16 | 7 << 11 | 597 << 1, // lswi r22,0,7
    ]);
    cpu.gpr[29] = 1;
    cpu.gpr[30] = 2;
    cpu.gpr[31] = 3;
    cpu.gpr[20] = 0x1122_3344;
    cpu.gpr[21] = 0x5566_7788;
    steps(&mut cpu, &mut m, 2);
    assert_eq!(&cpu.gpr[26..29], &[1, 2, 3]);
    // The string forms address 0(rA=0) = 0.
    steps(&mut cpu, &mut m, 2);
    assert_eq!(m.read32(0), 0x1122_3344);
    assert_eq!(m.read32(4) & 0xFFFF_FF00, 0x5566_7700);
    assert_eq!(cpu.gpr[22], 0x1122_3344);
    assert_eq!(cpu.gpr[23], 0x5566_7700, "the last register is zero padded");
}

#[test]
fn reservation_pairs_lwarx_and_stwcx() {
    let (mut cpu, mut m) = setup(&[
        x(3, 0, 4, 20, 0),      // lwarx r3,0,r4
        x(5, 0, 4, 150, 1),     // stwcx. r5,0,r4 -> stored
        x(5, 0, 4, 150, 1),     // stwcx. again -> no reservation
    ]);
    cpu.gpr[4] = 0x2000;
    cpu.gpr[5] = 42;
    m.write32(0x2000, 7);
    steps(&mut cpu, &mut m, 2);
    assert_eq!(cpu.gpr[3], 7);
    assert_eq!(m.read32(0x2000), 42);
    assert_eq!(cpu.cr >> 28, 0b0010);
    cpu.gpr[5] = 99;
    steps(&mut cpu, &mut m, 1);
    assert_eq!(m.read32(0x2000), 42);
    assert_eq!(cpu.cr >> 28, 0b0000);
}

// ---- exceptions --------------------------------------------------------------

#[test]
fn system_call_and_return_from_interrupt() {
    let (mut cpu, mut m) = setup(&[SC, d(14, 4, 0, 1)]);
    cpu.msr = MSR_EE | MSR_FP | MSR_PR;
    m.put(0xC00, &[d(14, 3, 0, 9), RFI]);
    steps(&mut cpu, &mut m, 1);
    assert_eq!(cpu.pc, 0xC00);
    assert_eq!(cpu.srr0, 0x1004);
    assert_eq!(cpu.srr1 & MSR_SAVED, MSR_EE | MSR_FP | MSR_PR);
    assert_eq!(cpu.msr & (MSR_EE | MSR_PR | MSR_FP), 0, "interrupts enter supervisor mode with EE off");
    steps(&mut cpu, &mut m, 3);
    assert_eq!((cpu.gpr[3], cpu.gpr[4]), (9, 1));
    assert_eq!(cpu.msr, MSR_EE | MSR_FP | MSR_PR);
}

#[test]
fn program_exceptions_report_their_reason() {
    // Illegal opcode.
    let (mut cpu, mut m) = setup(&[0]);
    steps(&mut cpu, &mut m, 1);
    assert_eq!((cpu.pc, cpu.srr0), (0x700, 0x1000));
    assert!(cpu.srr1 & PROG_ILLEGAL != 0);
    // A privileged instruction in user mode.
    let (mut cpu, mut m) = setup(&[x(3, 0, 0, 83, 0)]); // mfmsr
    cpu.msr |= MSR_PR;
    steps(&mut cpu, &mut m, 1);
    assert!(cpu.srr1 & PROG_PRIVILEGED != 0);
    // A trap (tweq r3,r3).
    let (mut cpu, mut m) = setup(&[x(4, 3, 3, 4, 0)]);
    steps(&mut cpu, &mut m, 1);
    assert!(cpu.srr1 & PROG_TRAP != 0);
    // With MSR[IP] the vectors are at 0xFFF0_0000.
    let (mut cpu, mut m) = setup(&[0]);
    cpu.msr |= MSR_IP;
    steps(&mut cpu, &mut m, 1);
    assert_eq!(cpu.pc, 0xFFF0_0700);
}

#[test]
fn decrementer_and_external_interrupts_wait_for_ee() {
    let (mut cpu, mut m) = setup(&[NOP; 64]);
    cpu.dec = 2; // 2 time-base ticks = 8 cycles
    steps(&mut cpu, &mut m, 12);
    assert!(cpu.dec_pending, "requested when DEC passes 0");
    assert!(cpu.pc > 0x1000 && cpu.pc < 0x1100, "not taken with EE off");
    cpu.msr |= MSR_EE;
    let at = cpu.pc;
    steps(&mut cpu, &mut m, 1);
    assert_eq!((cpu.pc, cpu.srr0), (0x900, at));
    assert!(!cpu.dec_pending);
    // External interrupts: level sensitive, gated by EE.
    let (mut cpu, mut m) = setup(&[NOP; 8]);
    cpu.set_external_irq(true);
    steps(&mut cpu, &mut m, 2);
    assert_eq!(cpu.pc, 0x1008);
    cpu.msr |= MSR_EE;
    steps(&mut cpu, &mut m, 1);
    assert_eq!(cpu.pc, 0x500);
    assert_eq!(cpu.msr & MSR_EE, 0);
}

#[test]
fn the_time_base_is_written_through_both_spr_numbers() {
    let (mut cpu, mut m) = setup(&[mtspr(268, 3), mtspr(285, 4), mtspr(269, 5)]);
    cpu.gpr[3] = 0x1111_2222;
    cpu.gpr[4] = 7;
    cpu.gpr[5] = 9;
    steps(&mut cpu, &mut m, 2);
    assert_eq!(cpu.tb, 7 << 32 | 0x1111_2222);
    steps(&mut cpu, &mut m, 1);
    assert_eq!(cpu.tb >> 32, 9);
    assert_eq!(cpu.pc, 0x100C, "no program exception");
}

#[test]
fn time_base_counts_at_its_divider() {
    let (mut cpu, mut m) = setup(&[NOP; 32]);
    steps(&mut cpu, &mut m, 20);
    assert_eq!(cpu.tb, 5, "4 CPU cycles per tick, 1 cycle per nop");
    let (mut cpu, mut m) = setup(&[31 << 26 | 3 << 21 | spr(268) | 371 << 1]);
    cpu.tb = 0x1_2345_6789;
    steps(&mut cpu, &mut m, 1);
    assert_eq!(cpu.gpr[3], 0x2345_6789);
}

// ---- address translation -------------------------------------------------------

#[test]
fn block_address_translation_and_protection() {
    // DBAT0: EA 0x8000_0000 (128 KiB) -> PA 0x0001_0000... BRPN must be
    // 128 KiB aligned: PA 0x0002_0000, read/write, supervisor valid.
    let (mut cpu, mut m) = setup(&[
        d(32, 3, 4, 0x10),      // lwz r3,0x10(r4)
        d(36, 5, 4, 0x20),      // stw r5,0x20(r4)
        d(36, 5, 6, 0),         // stw r5,0(r6): read-only block -> DSI
    ]);
    cpu.dbat[0] = [0x8000_0000 | 2, 0x0002_0000 | 2];
    cpu.dbat[1] = [0x9000_0000 | 2, 0x0004_0000 | 1];
    cpu.msr |= MSR_DR;
    cpu.gpr[4] = 0x8000_0000;
    cpu.gpr[5] = 0xCAFE;
    cpu.gpr[6] = 0x9000_0000;
    m.write32(0x0002_0010, 0x1234);
    steps(&mut cpu, &mut m, 2);
    assert_eq!(cpu.gpr[3], 0x1234);
    assert_eq!(m.read32(0x0002_0020), 0xCAFE);
    steps(&mut cpu, &mut m, 1);
    assert_eq!(cpu.pc, 0x300);
    assert_eq!(cpu.dar, 0x9000_0000);
    assert_eq!(cpu.dsisr, (1 << 27) | (1 << 25));
    assert_eq!(m.read32(0x0004_0000), 0);
}

#[test]
fn a_page_miss_takes_the_603_reload_exception_and_tlbld_fills_it() {
    let (mut cpu, mut m) = setup(&[d(32, 3, 4, 0x24)]); // lwz r3,0x24(r4)
    cpu.msr |= MSR_DR;
    cpu.sr[0x5] = 0x0012_3456;
    cpu.gpr[0] = 111;
    cpu.gpr[4] = 0x5000_3000;
    m.write32(0x0007_3024, 0xBEEF);
    // The handler: RPA <- PTE lower word, tlbld with the miss address, rfi.
    m.put(0x1100, &[
        mtspr(982, 1),                  // mtspr RPA,r1 (shadow r1)
        mfspr(2, 976),                  // mfspr r2,DMISS
        x(0, 0, 2, 978, 0),             // tlbld r2
        RFI,
    ]);
    steps(&mut cpu, &mut m, 1);
    assert_eq!(cpu.pc, 0x1100);
    assert_eq!(cpu.dmiss, 0x5000_3024);
    assert_eq!(cpu.dcmp, 0x8000_0000 | (0x12_3456 << 7) | ((0x5000_3024 >> 22) & 0x3F));
    assert!(cpu.msr & MSR_TGPR != 0);
    assert_eq!(cpu.gpr[0], 0, "GPR0-3 are the shadow set in the handler");
    cpu.gpr[1] = 0x0007_3000 | 0x100 | 2; // RPN, R, PP = read/write
    steps(&mut cpu, &mut m, 4 + 1);
    assert_eq!(cpu.msr & MSR_TGPR, 0);
    assert_eq!(cpu.gpr[0], 111, "the normal GPRs are back");
    assert_eq!(cpu.gpr[3], 0xBEEF, "the load retried through the TLB");
}

#[test]
fn tlb_entries_do_not_alias_pages_that_share_set_and_api() {
    // EA 0x0000_0084 and 0x0010_0000: same set (EA bits 15-19 = 0), same
    // API (EA bits 4-9 = 0), different EA bits 10-14. Page 0 is loaded
    // read-only; a store to 0x0010_0000 must miss, not fault on page 0.
    let (mut cpu, mut m) = setup(&[d(36, 3, 4, 0)]); // stw r3,0(r4)
    cpu.msr |= MSR_DR;
    cpu.dcmp = 0x8000_0000; // VSID 0, API 0
    cpu.rpa = 0x0000_0100 | 3; // page 0, R, PP = read only (key 0)
    cpu.srr1 = 0;
    cpu.tlb_load(0x84, true);
    cpu.gpr[4] = 0x0010_0000;
    steps(&mut cpu, &mut m, 1);
    assert_eq!(cpu.pc, EXC_DTLB_STORE_MISS, "a miss for the other page, not a DSI");
    assert_eq!(cpu.dmiss, 0x0010_0000);
    // The same page still hits (and its protection applies).
    let (mut cpu2, mut m2) = setup(&[d(36, 3, 4, 0)]);
    cpu2.msr |= MSR_DR;
    cpu2.dcmp = 0x8000_0000;
    cpu2.rpa = 0x0000_0100 | 3;
    cpu2.tlb_load(0x84, true);
    cpu2.gpr[4] = 0x0000_0088;
    steps(&mut cpu2, &mut m2, 1);
    assert_eq!(cpu2.pc, EXC_DSI);
}

// ---- floating point ----------------------------------------------------------

fn f(v: f64) -> u64 { v.to_bits() }

#[test]
fn single_precision_loads_and_stores_are_bit_exact() {
    // A signalling NaN stays signalling through lfs.
    assert_eq!(single_to_double(0x7F80_0001), 0x7FF0_0000_2000_0000);
    assert_eq!(single_to_double(0x3FC0_0000), f(1.5));
    // stfs truncates (no rounding) and denormalises small values.
    let just_below_2 = f64::from_bits(f(2.0) - 1);
    assert_eq!(double_to_single_store(just_below_2.to_bits()), 0x3FFF_FFFF);
    assert_eq!(double_to_single_store(f(2f64.powi(-140))), 0x200, "single denormal 2^-140");
    let (mut cpu, mut m) = setup(&[
        d(48, 1, 0, 0x2000),    // lfs f1,0x2000(0)
        d(54, 1, 0, 0x2010),    // stfd f1,0x2010(0)
        d(52, 1, 0, 0x2020),    // stfs f1,0x2020(0)
        d(50, 2, 0, 0x2010),    // lfd f2,0x2010(0)
    ]);
    m.write32(0x2000, 0x4049_0FDB);
    steps(&mut cpu, &mut m, 4);
    assert_eq!(cpu.fpr[1], (f32::from_bits(0x4049_0FDB) as f64).to_bits());
    assert_eq!(m.read32(0x2020), 0x4049_0FDB);
    assert_eq!(cpu.fpr[2], cpu.fpr[1]);
}

#[test]
fn arithmetic_rounding_fused_ops_and_fprf() {
    let (mut cpu, mut m) = setup(&[
        fa(63, 3, 1, 2, 0, 21, 0),  // fadd f3,f1,f2
        fa(59, 4, 1, 2, 0, 21, 0),  // fadds f4,f1,f2
        fa(63, 5, 1, 2, 2, 29, 0),  // fmadd f5,f1,f2,f2 = f1*f2+f2
        fa(63, 6, 1, 2, 2, 30, 0),  // fnmsub f6 = -(f1*f2-f2)
        fa(63, 7, 1, 0, 2, 25, 0),  // fmul f7,f1,f2 (C field)
        fa(63, 8, 2, 1, 0, 18, 0),  // fdiv f8,f2,f1
        fx(9, 0, 1, 12, 0),         // frsp f9,f1
    ]);
    cpu.fpr[1] = f(1.0 / 3.0);
    cpu.fpr[2] = f(-2.0);
    steps(&mut cpu, &mut m, 7);
    assert_eq!(cpu.fpr[3], f(1.0 / 3.0 - 2.0));
    assert_eq!(cpu.fpr[4], f((1.0f64 / 3.0 - 2.0) as f32 as f64));
    assert_eq!(cpu.fpr[5], f((1.0f64 / 3.0).mul_add(-2.0, -2.0)));
    assert_eq!(cpu.fpr[6], f(-((1.0f64 / 3.0).mul_add(-2.0, 2.0))));
    assert_eq!(cpu.fpr[7], f(-2.0 / 3.0));
    assert_eq!(cpu.fpr[8], f(-2.0 / (1.0 / 3.0)));
    assert_eq!(cpu.fpr[9], f((1.0f64 / 3.0) as f32 as f64));
    // FPRF of the last result (frsp: positive normal).
    assert_eq!((cpu.fpscr >> 12) & 0x1F, 0x04);
}

#[test]
fn invalid_operations_give_the_default_nan_and_their_flags() {
    let (mut cpu, mut m) = setup(&[
        fa(63, 3, 1, 1, 0, 20, 0),  // fsub inf - inf
        fa(63, 4, 2, 2, 0, 18, 0),  // fdiv 0 / 0
        fa(63, 5, 5, 6, 0, 18, 0),  // fdiv 1 / 0 -> inf, ZX
        fa(63, 7, 8, 5, 0, 21, 1),  // fadd. qnan + x -> the NaN operand
    ]);
    cpu.fpr[1] = f(f64::INFINITY);
    cpu.fpr[2] = f(0.0);
    cpu.fpr[5] = f(1.0);
    cpu.fpr[6] = f(0.0);
    cpu.fpr[8] = 0x7FF8_0000_0000_1234;
    steps(&mut cpu, &mut m, 4);
    assert_eq!(cpu.fpr[3], 0x7FF8_0000_0000_0000);
    assert_eq!(cpu.fpr[4], 0x7FF8_0000_0000_0000);
    assert_eq!(cpu.fpr[5], f(f64::INFINITY));
    assert_eq!(cpu.fpr[7], 0x7FF8_0000_0000_1234);
    let flags = cpu.fpscr;
    assert!(flags & (1 << 23) != 0 && flags & (1 << 21) != 0 && flags & (1 << 26) != 0, "VXISI VXZDZ ZX");
    assert!(flags & (1 << 31) != 0 && flags & (1 << 29) != 0, "FX, VX summary");
    assert_eq!((cpu.cr >> 24) & 0xF, cpu.fpscr >> 28, "CR1 from fadd.");
}

#[test]
fn conversions_compares_and_select() {
    let (mut cpu, mut m) = setup(&[
        fx(3, 0, 1, 15, 0),         // fctiwz f3,f1
        fx(4, 0, 1, 14, 0),         // fctiw f4,f1 (RN = nearest)
        fx(5, 0, 2, 15, 0),         // fctiwz f5,f2 (saturates)
        fx(1 << 2, 1, 6, 0, 0),     // fcmpu cr1,f1,f6
        fx(2 << 2, 1, 7, 0, 0),     // fcmpu cr2,f1,f7 (NaN)
        fa(63, 8, 9, 10, 11, 23, 0),// fsel f8,f9,f11,f10
        fx(12, 0, 1, 40, 0),        // fneg f12,f1
        fx(13, 0, 12, 264, 0),      // fabs f13,f12
    ]);
    cpu.fpr[1] = f(-2.5);
    cpu.fpr[2] = f(3.0e10);
    cpu.fpr[6] = f(1.0);
    cpu.fpr[7] = 0x7FF8_0000_0000_0000;
    cpu.fpr[9] = f(-0.0);
    cpu.fpr[10] = f(10.0);
    cpu.fpr[11] = f(11.0);
    steps(&mut cpu, &mut m, 8);
    assert_eq!(cpu.fpr[3] as u32, (-2i32) as u32);
    assert_eq!(cpu.fpr[4] as u32, (-2i32) as u32, "ties to even");
    assert_eq!(cpu.fpr[5] as u32, 0x7FFF_FFFF);
    assert_eq!((cpu.cr >> 24) & 0xF, 0b1000);
    assert_eq!((cpu.cr >> 20) & 0xF, 0b0001);
    assert_eq!(cpu.fpr[8], f(11.0), "-0 selects frC");
    assert_eq!(cpu.fpr[12], f(2.5));
    assert_eq!(cpu.fpr[13], f(2.5));
    assert!(cpu.fpscr & (1 << 8) != 0, "VXCVI from the saturating conversion");
}

#[test]
fn fpscr_moves_and_rounding_mode() {
    let (mut cpu, mut m) = setup(&[
        fx(7 << 2, 0, 3 << 1, 134, 0),      // mtfsfi 7,3 (RN = toward -inf)
        fx(3, 0, 1, 14, 0),                 // fctiw f3,f1
        fx(31, 0, 0, 38, 0),                // mtfsb1 31 (RN = 3 already)
        fx(4, 0, 0, 583, 0),                // mffs f4
        63 << 26 | 0xFF << 17 | 2 << 11 | 711 << 1, // mtfsf 0xff,f2
    ]);
    cpu.fpr[1] = f(2.7);
    cpu.fpr[2] = 0x0000_0001;
    steps(&mut cpu, &mut m, 4);
    assert_eq!(cpu.fpscr & 3, 3);
    assert_eq!(cpu.fpr[3] as u32, 2, "toward -inf");
    assert_eq!(cpu.fpr[4] as u32, cpu.fpscr);
    steps(&mut cpu, &mut m, 1);
    assert_eq!(cpu.fpscr, 1);
}

#[test]
fn floating_point_needs_msr_fp() {
    let (mut cpu, mut m) = setup(&[fa(63, 3, 1, 2, 0, 21, 0)]);
    cpu.msr &= !MSR_FP;
    steps(&mut cpu, &mut m, 1);
    assert_eq!(cpu.pc, 0x800);
}

// ---- savestates ----------------------------------------------------------------

#[test]
fn savestates_round_trip_every_register() {
    let (mut cpu, mut m) = setup(&[NOP; 16]);
    cpu.gpr[7] = 77;
    cpu.fpr[3] = f(3.5);
    cpu.ibat[2] = [1, 2];
    cpu.dtlb[5][1] = TlbEntry { cmp: 9 << 40, rpa: 10 };
    cpu.reserve = Some(0x40);
    cpu.tb = 1 << 40;
    steps(&mut cpu, &mut m, 3);
    let data = cpu.save_state();
    let mut other = Ppc603::new(PVR_603EV, 9);
    other.load_state(&data).unwrap();
    assert_eq!(other.save_state(), data);
    assert_eq!((other.gpr[7], other.fpr[3], other.pc, other.tb_period), (77, f(3.5), cpu.pc, 4));
    assert!(other.load_state(&data[..data.len() - 1]).is_err());
}
