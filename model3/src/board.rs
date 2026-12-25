//! The Model 3 board, first milestone: the CPU with its program ROM at the
//! top of the address space and RAM at 0, every other access recorded.
//! This is the black-box reset test: it shows which addresses the program
//! touches, so the rest of the map can be built from the documented parts
//! (PCI bridge, SCSI, Real3D, sound) and measured, never guessed.

use crate::pci::{Bridge, Pci};
use crate::ppc::{Bus, Ppc603, PVR_603E, PVR_603EV};
#[path = "scsi.rs"]
mod scsi;
#[path = "rtc.rs"]
mod rtc;
#[path = "uart.rs"]
mod uart;
use std::collections::{BTreeMap, HashSet};

/// The program chips as the root loader reads them (sockets 17, 18, 19,
/// 20, raw and unswapped), plus every other chip by lower-case name.
pub struct RomSet {
    pub program: [Vec<u8>; 4],
    pub extra: Vec<(String, Vec<u8>)>,
}

/// One player's controls: digital bits from the LSB: Coin, Start, Service,
/// Test, Up, Down, Left, Right, Button 1-8; analog: stick X, Y, second X,
/// Y, LT, RT, spare, spare (128 = centre).
#[derive(Clone, Copy, Debug, Default)]
pub struct Inputs {
    pub digital: u32,
    pub analog: [u8; 8],
}

/// How the four 16-bit program chips form the 64-bit bus: the chip in
/// each 16-bit lane (most significant first) and whether each chip's
/// bytes are swapped within its lane.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    pub lanes: [usize; 4],
    pub swap: bool,
}

/// Assumption (to be replaced by measurements): main RAM size at 0.
const RAM_SIZE: usize = 8 << 20;
const ROM_WINDOW: u32 = 0xFF80_0000;
const VRAM_BASE: u32 = 0xF100_0000;
const VRAM_SIZE: usize = 2 << 20;
// The backup RAM and I/O controller move together between revisions.
const BACKUP_FROM_IO: u32 = 0x0008_0000;
const IO_CLOCK_SIZE: usize = 171;
const IO_EEPROM_SIZE: usize = IO_CLOCK_SIZE + 1 + crate::eeprom::Eeprom::STATE_SIZE;
const IO_SIZE: usize = IO_EEPROM_SIZE + 12 + 64 * 4;
const BACKUP_SIZE: usize = 128 << 10;
/// Assumption: CPU and bus clock of a step 1.0 board (66 MHz, time base =
/// bus / 4) and a 60 Hz frame until the video timing is measured.
const CPU_HZ: u64 = 66_000_000;
/// Step 2.x boards run the 603ev at 2.5 x the 66 MHz bus (public board
/// specification: 166 MHz class). The boot program measures and prints both
/// clocks ("MPU PROCESSOR CLOCK" / "MPU BUS CLOCK").
const STEP2_CPU_HZ: u64 = 165_000_000;
/// Step 1.5 boards have a 100 MHz part (public board specification), 1.5 x
/// the bus. At 66 MHz Scud Race drops to 26 pictures in a second before
/// the race.
const STEP15_CPU_HZ: u64 = 99_000_000;
/// Bus ticks from handing over a scene until the 3D chips take the next
/// one (50 us, Mpc105 boards before step 1.5). Measured on Virtua Fighter 3:
/// it waits for this event twice per picture; without it the fight clock
/// runs at half speed whenever a picture takes over half a refresh.
const SCENE_TICKS: u64 = 3_300;
/// The time base counts at a quarter of the 66 MHz bus clock.
const TB_HZ: u64 = 16_500_000;

/// CPU cycles per time-base tick for a CPU clock.
fn tb_period(cpu_hz: u64) -> u32 {
    (cpu_hz / TB_HZ) as u32
}
const FRAME_HZ: u64 = 60;
/// Instructions the layout probe runs per candidate.
const PROBE_STEPS: usize = 200_000;

#[derive(Clone, Debug, Default)]
struct Touch {
    reads: u64,
    writes: u64,
    first_pc: u32,
    last_value: u64,
    /// Up to 24 exact addresses: (reads, writes, last value written).
    regs: BTreeMap<u32, (u64, u64, u64)>,
}

/// RAM, the program ROM mirrored up to 0xFFFF_FFFF and a log of every
/// other access (by 64 KiB block). Unmapped reads return 0.
struct Board {
    /// The CPU clock (Hz): cycles per frame and device timings follow it.
    cpu_hz: u64,
    ram: Vec<u8>,
    rom: Vec<u8>,
    rom_base: u32,
    pci: Pci,
    /// 0xF100_0000-0xF11F_FFFF: measured on a step 2.x boot (Daytona USA 2
    /// PE writes patterns there and reads them back), so it is memory; what
    /// it holds (likely the 2D layer's video RAM) is still to be measured.
    vram: Vec<u8>,
    /// Backup RAM, 128 KiB at 0xFE0C_0000 (measured: the boot screen's
    /// "BACKUP RAM" check pattern-tests exactly this range).
    backup: Vec<u8>,
    touched: BTreeMap<u32, Touch>,
    pc: u32,
    /// The last data accesses: (pc, address, size, write, value).
    recent: std::collections::VecDeque<(u32, u32, u8, bool, u64)>,
    /// While set, data accesses are also kept here (up to 100).
    capture: Option<Vec<(u32, u32, u8, bool, u64)>>,
    irq: Irq,
    #[cfg(feature = "audio")]
    audio: Option<crate::audio::Audio>,
    /// The serial EEPROM's latch (chip select 0x40, data in 0x20, clock
    /// 0x80) at 0xF004_0000 / 0xFE04_0000 and its data out at +4.
    eeprom: crate::eeprom::Eeprom,
    eeprom_base: u32,
    eeprom_latch: u8,
    /// Measurement: the first 300 accesses to one 64 KiB block, in order.
    trace_block: Option<u32>,
    trace: Vec<(u32, u32, bool, u64)>,
    /// The CPU data ROM (sockets 1-16), seen through the 8 MiB window at
    /// 0xFF00_0000 (the program's DBAT3 maps exactly that window).
    data: Vec<u8>,
    /// Active-low select lines at system controller +8, latched inverted.
    data_bank: u8,
    win_mode: u8,
    tracing: bool,
    serial_cycle: u64,
    serial_ready: u64,
    sound_tx: uart::Tx,
    scsi: scsi::Controller,
    // On Step 1.5 the communication board occupies the original PCI window.
    step15: bool,
    link: Option<crate::link::Link>,
    /// Step 2 security device (staging RAM at FE180000, port at FE1A0000).
    security: Option<crate::security::Security>,
    clock: rtc::Clock,
    /// Measurement: value returned by the interrupt controller's +0x10.
    irq10: u8,
    /// Measurement (M3_WADDR=hex,hex): every access covering these
    /// addresses, the first 400.
    watch_addrs: Vec<u32>,
    addr_log: Vec<(u32, u32, u8, bool, u64)>,
    watch_writes_only: bool,
    /// The JTAG chain behind the interrupt controller's +0x0C / +0x10.
    jtag: crate::jtag::Jtag,
    /// Everything written to the video board (not interpreted yet).
    pub real3d: crate::real3d::Capture,
    /// Diagnostic outputs at +0x1C blink during faults and count down
    /// during the attract sequence. They do not mask board interrupts.
    diagnostics: u8,
    /// Observation only. Count otherwise unhandled reads even without tracing.
    expansion_reads: u64,
    /// Interrupt sources of the 2D chip (status bits 0-3): pending until
    /// acknowledged at 0xF118_0010, gated by the enable at 0xF118_000C
    /// (all enabled until the program first writes it: Daytona 2 takes
    /// frame interrupts before writing it). Bits survive status reads.
    pub video_irq_pending: u8,
    video_irq_enable: u8,
    /// Set once the program has programmed the 2D chip's timing
    /// (0xF118_0008); frame interrupts start then.
    video_timing_on: bool,
    /// Measurement: how the guest consumes the frame interrupt bit. `bit` is
    /// the status bit the frame sets (`Model3::set_vblank_bit`);
    /// `unacked` counts frames that started while the previous frame's bit
    /// was still set, `seen` controller status reads that returned it and
    /// `acked` ack writes that cleared it. `first` keeps the cycle offset of
    /// the first few acks inside their frame.
    vbl_bit: u8,
    vbl_unacked: u64,
    vbl_seen: u64,
    vbl_acked: u64,
    vbl_ack_offsets: Vec<u64>,
    vbl_frame_start: u64,
    irq_keep: bool,
    /// The two input bytes at I/O +0x08 / +0x0C (measured: read once a
    /// frame by the boot program; bit meanings under measurement).
    ports: [u8; 3],
    cabinet: crate::cabinet::Cabinet,
    /// Interrupt status bits a finished DMA transfer raises.
    dma_irq: u8,
    dma_at: u64,
    /// When the 3D chips report that they took the scene.
    scene_at: u64,
    dma_status: u8,
    /// The control byte at +0x0E (0x80 / 0x00 measured).
    dma_ctrl: u8,
    dma_kinds: BTreeMap<(u32, u32, u32, u8), u32>,
    dma_done: u8,
    dma_src: u32,
    dma_dst: u32,
    dma_count: u64,
    /// The first DMA transfers (source, destination, count word).
    dma_log: Vec<(u32, u32, u32)>,
    /// Measurement: transfers into the texture port (source, count, bank
    /// latch, control, CPU cycle), the first 96.
    tex_dma: Vec<(u32, u32, u8, u8, u64)>,
    /// The 0xC200_0000 device's indirect registers (as the CPU reads them).
    c2_index: u32,
    c2_regs: [u32; 64],
    dobit: u8,
    /// Measurement (M3_DUMP_AT): the last 6000 data accesses.
    long_recent: Option<std::collections::VecDeque<(u32, u32, u8, bool, u64)>>,
}

/// The JTAG chain (TDI side first), measured on Daytona USA 2 PE (black
/// box: the program's own chain table and the scans it drives): ten
/// devices, instruction lengths 4,4,4,5,5,4,5,5,5,5 from the TDO end
/// (every instruction scan is 46 bits). After Test-Logic-Reset the six
/// graphics chips select their ID and the other four a bypass bit, as the
/// standard says: 196 bits. Star Wars Trilogy reads exactly that many, and
/// Daytona finds 0x16C_4057 at stream bit 100.
/// `M3_JTAG` (IR lengths, TDI first) / `M3_JTAG_LEN` / `M3_JTAG_CAP`
/// override it for measurements.
fn jtag_chain(bridge: Bridge, step15: bool) -> crate::jtag::Jtag {
    use crate::jtag::{Device, Jtag};
    const IRS: [usize; 10] = [5, 5, 5, 5, 4, 5, 5, 4, 4, 4];
    // What instruction 3 reads back per device from TDO (measured one check
    // at a time; the program names the chips in its error messages):
    // Mars x2 (part 0x2D8C, version 3), Earth (0x2D8A, 4), Venus (0x2D88,
    // 3), Mercury (0x2D86, 4), Jupiter (0x2D8E, 4). The low 28 bits are
    // the IEEE ID without its marker bit (part << 11 | maker 0x057).
    // The early board revisions differ only in the version nibble.
    let chip_ids: [u32; 10] = match bridge {
        Bridge::Mpc105 if step15 => [0, 0, 0, 0x216C_6057, 0x216C_6057, 0, 0x316C_5057, 0x216C_4057, 0x316C_3057, 0x316C_7057],
        Bridge::Mpc105 => [0, 0, 0, 0x116C_6057, 0x116C_6057, 0, 0x216C_5057, 0x116C_4057, 0x216C_3057, 0x116C_7057],
        Bridge::Mpc106 => [0, 0, 0, 0x316C_6057, 0x316C_6057, 0, 0x416C_5057, 0x316C_4057, 0x416C_3057, 0x416C_7057],
    };
    let irs: Vec<usize> = std::env::var("M3_JTAG").ok()
        .and_then(|v| v.split(',').map(|x| x.trim().parse::<usize>().ok()).collect::<Option<Vec<_>>>())
        .filter(|v| !v.is_empty() && v.iter().all(|n| (1..64).contains(n)))
        .unwrap_or_else(|| IRS.to_vec());
    let lens: Vec<(u64, usize)> = std::env::var("M3_JTAG_LEN").ok()
        .map(|v| v.split(',').filter_map(|p| { let (a, b) = p.split_once(':')?; Some((a.parse().ok()?, b.parse().ok()?)) }).collect())
        .unwrap_or_default();
    let n = irs.len();
    Jtag::new(irs.iter().enumerate().map(|(i, &l)| {
        let from_tdo = n - 1 - i;
        // Measurement: M3_IDC = one hex IDCODE per device from TDO ("-" = none).
        let id = match std::env::var("M3_IDC").ok().and_then(|v| v.split(',').nth(from_tdo).map(str::to_string)) {
            Some(x) => u32::from_str_radix(&x, 16).ok(),
            None => chip_ids.get(from_tdo).copied().filter(|&v| v != 0),
        };
        let mut d = Device::new(l, id);
        // Instruction 3 reads the chip's ID word back (measured: the
        // program compares it with the same parts).
        if id.is_some() {
            // Measurement: M3_I3 = one hex value per device from TDO (d0..d9).
            let v = std::env::var("M3_I3").ok().and_then(|v| v.split(',').nth(from_tdo).and_then(|x| u64::from_str_radix(x, 16).ok()));
            d.preset(3, 32, v.unwrap_or_else(|| u64::from(chip_ids.get(from_tdo).copied().unwrap_or_default())));
        }
        d.lengths.extend(lens.iter().copied());
        // Measurement: M3_JTAG_CAP = "device:instr:len:hex".
        if let Ok(v) = std::env::var("M3_JTAG_CAP") {
            for p in v.split(',') {
                let f: Vec<&str> = p.split(':').collect();
                if f.len() == 4 && f[0].parse() == Ok(i) {
                    if let (Ok(ins), Ok(len), Ok(val)) = (f[1].parse(), f[2].parse(), u64::from_str_radix(f[3], 16)) {
                        d.preset(ins, len, val);
                    }
                }
            }
        }
        d
    }).collect())
}

/// The interrupt controller, measured: the interrupt handler reads a
/// status byte at +0x18 and firmware writes an enable mask to +0x14, at
/// 0xF010_0000 (512 KiB-chip boards) or 0xFE10_0000 (2 MiB-chip boards).
/// The CPU's external interrupt is (status & mask) != 0. Which source sets
/// which bit and how a bit is cleared are being measured (see
/// `Model3::set_vblank_bit`); a status read clears the bits it returns
/// (assumption).
#[derive(Clone, Copy, Debug, Default)]
pub struct Irq {
    pub base: u32,
    pub status: u8,
    pub mask: u8,
    pub reads: u64,
}

impl Irq {
    pub fn line(&self) -> bool {
        self.status & self.mask != 0
    }
}

impl Board {
    /// The bridge follows the program chips: 512 KiB chips (steps 1.x,
    /// 2 MiB of program) carry an MPC105, 2 MiB chips (steps 2.x) an MPC106.
    fn new(rom: Vec<u8>) -> Self {
        // The fixed 8 MiB window ends at the reset vectors. On step 1.x
        // the program occupies only its upper 2 MiB. The lower 6 MiB
        // come from the start of the data chips, including page tables.
        let rom_base = ROM_WINDOW;
        let bridge = if rom.len() <= 2 << 20 { Bridge::Mpc105 } else { Bridge::Mpc106 };
        Board { cpu_hz: if bridge == Bridge::Mpc106 { STEP2_CPU_HZ } else { CPU_HZ }, ram: vec![0; RAM_SIZE], rom, rom_base, pci: Pci::new(bridge), vram: vec![0; VRAM_SIZE], backup: vec![0; BACKUP_SIZE], touched: BTreeMap::new(), pc: 0, recent: Default::default(), capture: None,
            #[cfg(feature = "audio")]
            audio: None,
            irq: Irq { base: if bridge == Bridge::Mpc105 { 0xF010_0000 } else { 0xFE10_0000 }, ..Default::default() },
            eeprom: Default::default(),
            eeprom_base: if bridge == Bridge::Mpc105 { 0xF004_0000 } else { 0xFE04_0000 },
            eeprom_latch: 0,
            trace_block: std::env::var("M3_TRACE_BLOCK").ok().and_then(|v| u32::from_str_radix(v.trim_start_matches("0x"), 16).ok()),
            trace: Vec::new(),
            data: Vec::new(),
            // Step 1 starts with the bank lines high. The boot graphics
            // upload reads the last data bank before the first I/O write.
            data_bank: if bridge == Bridge::Mpc105 { 0xff } else { 0 },
            win_mode: std::env::var("M3_WIN").ok().and_then(|v| v.parse().ok()).unwrap_or(0),
            tracing: true,
            serial_cycle: 0,
            serial_ready: u64::MAX,
            sound_tx: uart::Tx::default(),
            scsi: scsi::Controller::default(),
            step15: false,
            link: None,
            security: None,
            clock: rtc::Clock::default(),
            irq10: std::env::var("M3_IRQ10").ok().and_then(|v| u8::from_str_radix(&v, 16).ok()).unwrap_or(0),
            watch_addrs: std::env::var("M3_WADDR").map(|v| v.split(',').filter_map(|a| u32::from_str_radix(a.trim(), 16).ok()).collect()).unwrap_or_default(),
            addr_log: Vec::new(),
            watch_writes_only: std::env::var("M3_WADDR_W").is_ok(),
            jtag: jtag_chain(bridge, false),
            real3d: Default::default(),
            diagnostics: 0,
            expansion_reads: 0,
            video_irq_pending: 0,
            video_timing_on: false,
            vbl_bit: 1,
            vbl_unacked: 0,
            vbl_seen: 0,
            vbl_acked: 0,
            vbl_ack_offsets: Vec::new(),
            vbl_frame_start: 0,
            video_irq_enable: std::env::var("M3_VIRQ_EN").ok().and_then(|v| u8::from_str_radix(&v, 16).ok()).unwrap_or(0xFF),
            irq_keep: std::env::var("M3_IRQ_KEEP").is_ok(),
            ports: [0xFF; 3],
            cabinet: Default::default(),
            // Provisional PCI line among sources enabled during transfer.
            // Independent of the done flag in the controller itself.
            dma_irq: std::env::var("M3_DMA_IRQ").ok().and_then(|v| u8::from_str_radix(&v, 16).ok()).unwrap_or(0x20),
            dma_at: u64::MAX,
            scene_at: u64::MAX,
            dma_status: 0,
            dma_ctrl: 0,
            dma_kinds: BTreeMap::new(),
            dma_done: std::env::var("M3_DMA_DONE").ok().and_then(|v| u8::from_str_radix(&v, 16).ok()).unwrap_or(1),
            dma_src: 0,
            dma_dst: 0,
            dma_count: 0,
            dma_log: Vec::new(),
            tex_dma: Vec::new(),
            c2_index: 0,
            c2_regs: {
                let mut r = [0u32; 64];
                // Measurement: M3_C2R = "index:hex,..." presets.
                if let Ok(v) = std::env::var("M3_C2R") {
                    for p in v.split(',') {
                        if let Some((i, x)) = p.split_once(':') && let (Ok(i), Ok(x)) = (u32::from_str_radix(i, 16), u32::from_str_radix(x, 16)) {
                            r[(i as usize / 4) & 63] = x;
                        }
                    }
                }
                r
            },
            dobit: std::env::var("M3_DOBIT").ok().and_then(|v| v.parse().ok()).filter(|b: &u8| *b < 8).unwrap_or(5),
            long_recent: std::env::var("M3_DUMP_AT").is_ok().then(Default::default) }
    }

    /// A data ROM byte offset for an address in the 8 MiB window.
    fn data_at(&self, a: u32) -> Option<usize> {
        if !(0xFF00_0000..0xFF80_0000).contains(&a) || self.data.is_empty() {
            return None;
        }
        let o = (a - 0xFF00_0000) as usize;
        // Measurement: M3_WIN=1 maps the upper 4 MiB to bank * 4 MiB.
        if self.win_mode == 1 && o >= 0x40_0000 {
            return Some(((self.data_bank as usize) << 22 | (o - 0x40_0000)) % self.data.len());
        }
        // Measurement: M3_WIN=3 maps the upper 4 MiB to the second ROM group
        // (16 MiB on) plus bank * 4 MiB.
        if matches!(self.win_mode, 3 | 4 | 5) && o >= 0x40_0000 {
            return Some((0x100_0000 + ((self.data_bank as usize) << 22) + (o - 0x40_0000)) % self.data.len());
        }
        let mut bank = self.data_bank as usize;
        if self.pci.bridge == Bridge::Mpc106 && self.win_mode == 0 {
            // Step 2 selects successive 8 MiB banks with line values
            // 0, 1, 4, 5. The second socket group starts at 16 MiB.
            // Keep the low address bits identical for CPU and PCI reads.
            // Measured: Daytona USA 2 PE's attract mode alternates latch FA
            // and F7 (line 3) and reads a table from the upper 32 MiB; with
            // line 3 ignored it read bank 0 and dereferenced 0x026B0309.
            // Line 1 also selects 16 MiB: Star Wars Trilogy finds the count
            // and pointer of its first scene there (Daytona never uses it).
            bank = (bank & 1) | (bank & 2) | ((bank & 4) >> 1) | ((bank & 8) >> 1);
        }
        Some(((bank << 23) | o) % self.data.len())
    }

    /// The bridge's CONFIG_ADDR / CONFIG_DATA windows: (is data, offset).
    fn pci_port(&self, a: u32) -> Option<(bool, u32)> {
        match (self.pci.bridge, a) {
            (Bridge::Mpc105, 0xF080_0000..=0xF0BF_FFFF) => Some((false, a & 3)),
            (Bridge::Mpc105, 0xF0C0_0000..=0xF0FF_FFFF) => Some((true, a & 3)),
            (Bridge::Mpc106, 0xFEC0_0000..=0xFEDF_FFFF) => Some((false, a & 3)),
            (Bridge::Mpc106, 0xFEE0_0000..=0xFEEF_FFFF) => Some((true, a & 3)),
            _ => None,
        }
    }

    fn other(&mut self, a: u32, write: Option<u64>) {
        if !self.tracing { return; }
        let pc = self.pc;
        if self.trace_block == Some(a & !0xFFFF) && self.trace.len() < 200000 {
            self.trace.push((pc, a, write.is_some(), write.unwrap_or(0)));
        }
        let t = self.touched.entry(a & !0xFFFF).or_insert(Touch { first_pc: pc, ..Default::default() });
        match write {
            Some(v) => { t.writes += 1; t.last_value = v; }
            None => t.reads += 1,
        }
        if t.regs.len() < 24 || t.regs.contains_key(&a) {
            let r = t.regs.entry(a).or_default();
            match write {
                Some(v) => { r.1 += 1; r.2 = v; }
                None => r.0 += 1,
            }
        }
    }

    fn note(&mut self, a: u32, n: usize, write: bool, v: u64) {
        if !self.tracing { return; }
        if self.recent.len() == 64 {
            self.recent.pop_front();
        }
        self.recent.push_back((self.pc, a, n as u8, write, v));
        if let Some(c) = self.capture.as_mut().filter(|c| c.len() < 100) {
            c.push((self.pc, a, n as u8, write, v));
        }
        if let Some(r) = self.long_recent.as_mut().filter(|_| !matches!(self.pc, 0x4C9A4 | 0x43C0..=0x43DC | 0x5A70..=0x5A80 | 0x14A58..=0x14AD0 | 0x3000..=0x3200)) {
            if r.len() == 80000 { r.pop_front(); }
            r.push_back((self.pc, a, n as u8, write, v));
        }
        if !self.watch_addrs.is_empty() && (write || !self.watch_writes_only) && self.watch_addrs.iter().any(|&w| a <= w && w < a + n as u32) && self.addr_log.len() < 400 {
            self.addr_log.push((self.pc, a, n as u8, write, v));
        }
    }

    #[inline]
    /// The 2D chip's interrupt bits as the interrupt controller sees them.
    fn video_irq(&self) -> u8 {
        self.video_irq_pending & self.video_irq_enable & 0x0F
    }

    fn pending_irq(&self) -> u8 {
        // The serial port holds its own request. Measured: Daytona USA 2
        // PE's frame handler reads this status twice, and a request ended
        // by its second read stops the sound queue and then the race. The
        // early bridge shows the ready pin itself.
        let tx = if self.pci.bridge == Bridge::Mpc105 { self.sound_tx.ready() } else { self.sound_tx.request() };
        let tx = u8::from(tx) << 6;
        self.irq.status | self.video_irq() | tx
    }

    /// The external interrupt line: any enabled source pending.
    pub fn irq_line(&self) -> bool {
        self.pending_irq() & self.irq.mask != 0
    }

    /// Ticks of the 66 MHz bus in cycles of the CPU.
    fn bus_cycles(&self, ticks: u64) -> u64 {
        (ticks * self.cpu_hz).div_ceil(CPU_HZ)
    }

    fn advance_serial(&mut self, cycles: u64) {
        self.serial_cycle = cycles;
        if self.dma_at != u64::MAX && cycles >= self.dma_at {
            self.dma_at = u64::MAX;
            // A pulse, latched until the interrupt status is read. Measured
            // on both bridges: with the source held high the handlers of
            // Star Wars Trilogy and the early games never return.
            self.irq.status |= self.dma_irq;
            if self.dma_status & 0x80 != 0 {
                self.dma_status = (self.dma_status & !0x80) | self.dma_done;
            }
        }
        if self.scene_at != u64::MAX && cycles >= self.scene_at {
            self.scene_at = u64::MAX;
            self.video_irq_pending |= 1 << self.vbl_bit;
        }
        if cycles >= self.scsi.next { self.service_scsi(); }
        while self.serial_ready != u64::MAX && cycles >= self.serial_ready {
            let byte = self.sound_tx.edge(&mut self.serial_ready, self.cpu_hz);
            #[cfg(feature = "audio")]
            if let (Some(audio), Some(byte)) = (&mut self.audio, byte) {
                audio.write(byte);
            }
            #[cfg(not(feature = "audio"))]
            let _ = byte;
        }
    }

    fn read_n(&mut self, a: u32, n: usize) -> u64 {
        let v = self.read_raw(a, n);
        self.note(a, n, false, v);
        v
    }

    // The guest can wait for both edges of bit 25 with CPU interrupts
    // masked. Compute the level on reads, so a poll within a refresh sees
    // the transition too. The blanking width is a provisional 10%.
    fn display_register(&self, index: usize) -> u32 {
        let value = self.c2_regs[index];
        if index != 0 {
            return value;
        }
        let period = self.cpu_hz / FRAME_HZ;
        let blank = self.serial_cycle % period < period / 10;
        (value & !2) | (u32::from(blank) << 1)
    }

    fn read_raw(&mut self, a: u32, n: usize) -> u64 {
        if (a as usize) + n <= self.ram.len() {
            return self.ram[a as usize..a as usize + n].iter().fold(0, |v, &b| v << 8 | b as u64);
        }
        if a >= self.rom_base {
            let window = (a - self.rom_base) as usize;
            if self.rom.len() == 0x20_0000 && window < 0x60_0000 && self.data.len() >= 0x80_0000 {
                return self.data[window..window+n].iter().fold(0, |v, &b| v << 8 | b as u64);
            }
            let o = window % self.rom.len();
            if o + n <= self.rom.len() {
                return self.rom[o..o + n].iter().fold(0, |v, &b| v << 8 | b as u64);
            }
        }
        if let Some((data, off)) = self.pci_port(a) {
            return if data { self.pci.read_data(off, n) } else { self.pci.read_addr(off, n) };
        }
        if let Some(o) = self.data_at(a) && o + n <= self.data.len() {
            // Measurement: M3_WIN=4 / 5 read the upper half's bytes reversed
            // within each 32-bit / 64-bit word.
            if matches!(self.win_mode, 4 | 5) && a >= 0xFF40_0000 {
                let span = if self.win_mode == 4 { 4 } else { 8 };
                return (0..n).fold(0, |v, i| {
                    let b = o + i;
                    let r = (b & !(span - 1)) + (span - 1 - (b & (span - 1)));
                    v << 8 | self.data[r % self.data.len()] as u64
                });
            }
            return self.data[o..o + n].iter().fold(0, |v, &b| v << 8 | b as u64);
        }
        if let Some(off) = crate::link::Link::offset(a, n) && let Some(link) = &mut self.link {
            link.sync(self.serial_cycle, self.cpu_hz);
            let value = link.read(off, n);
            self.other(a, None);
            return value;
        }
        if let Some(off) = scsi::offset(self.pci.bridge, self.step15, a, n) {
            self.other(a, None);
            let unread = self.scsi.waiting();
            let v = self.scsi.read(off, n);
            if unread && !self.scsi.waiting() {
                // The program has the news; its interrupt has no cause left.
                self.dma_at = u64::MAX;
            }
            return v;
        }
        let rtc_off = a.wrapping_sub(self.irq.base + 0x40000) as usize;
        if rtc_off < 64 && rtc_off + n <= 64 {
            return self.clock.read(rtc_off, n);
        }
        // Step 1 reads all nine display registers directly. The later
        // bridge reaches the same status words through the DMA port.
        let display = a.wrapping_sub(0x8400_0000) as usize;
        if self.pci.bridge == Bridge::Mpc105 && display < 36 && display + n <= 36 {
            self.other(a, None);
            return (display..display + n).fold(0, |v, i| {
                (v << 8) | u64::from(self.display_register(i / 4).to_be_bytes()[i & 3])
            });
        }
        if a & !3 == 0xC200_0014 {
            // The device's indirect register window: +0x10 selects (the
            // program writes 0x8000_00rr byte-swapped), +0x14 reads.
            self.other(a, None);
            let i = (self.c2_index as usize / 4) & 63;
            let v = self.display_register(i).to_be_bytes();
            let start = (a & 3) as usize;
            return v.iter().skip(start).take(n).fold(0, |acc, &b| (acc << 8) | u64::from(b));
        }
        if self.pci.bridge == Bridge::Mpc106 && a & !3 == self.irq.base + 8 {
            // Reads back what was written: Star Wars Trilogy waits for it.
            self.other(a, None);
            return u64::from(!self.data_bank) << (8 * (n - 1));
        }
        if a & !3 == self.irq.base + 0x14 {
            self.other(a, None);
            return (self.irq.mask as u64) << (8 * (n - 1));
        }
        if a == 0xC200_000C {
            // Measurement: the DMA engine's status byte (M3_C2C, hex).
            self.other(a, None);
            let b = (std::env::var("M3_C2C").ok().and_then(|v| u8::from_str_radix(&v, 16).ok()).unwrap_or(0) | self.dma_status) as u64;
            return (0..n).fold(0, |v, _| v << 8 | b);
        }
        if a & !3 == self.irq.base + 0x10 {
            self.other(a, None);
            let b = if self.irq10 != 0 { self.irq10 } else if self.jtag.tdo() { 0xFF } else { 0 };
            return (0..n).fold(0, |v, _| v << 8 | b as u64);
        }
        if let Some(o) = a.checked_sub(VRAM_BASE).map(|o| o as usize).filter(|o| o + n <= VRAM_SIZE) {
            return self.vram[o..o + n].iter().fold(0, |v, &b| v << 8 | b as u64);
        }
        if let Some(o) = a.checked_sub(self.eeprom_base + BACKUP_FROM_IO).map(|o| o as usize).filter(|o| o + n <= BACKUP_SIZE) {
            return self.backup[o..o + n].iter().fold(0, |v, &b| v << 8 | b as u64);
        }
        if a & !3 == self.eeprom_base {
            self.other(a, None);
            return (0..n).fold(0, |v, _| v << 8 | self.eeprom_latch as u64);
        }
        if a & !3 == self.eeprom_base + 0x40004 {
            self.other(a, None);
            return (self.sound_tx.read_status() as u64) << (8 * (n - 1));
        }
        if a & !3 == self.eeprom_base + 0x3c {
            self.other(a,None);
            let b = self.cabinet.read();
            return (0..n).fold(0, |v, _| v << 8 | b as u64);
        }
        if a & !3 == self.eeprom_base + 8 || a & !3 == self.eeprom_base + 0xC {
            self.other(a, None);
            let b = self.ports[((a - self.eeprom_base) / 4 - 2) as usize];
            return (0..n).fold(0, |v, _| v << 8 | b as u64);
        }
        if a & !3 == self.eeprom_base + 4 {
            self.other(a, None);
            // DO shares D5 with the cabinet connector. When deselected
            // the EEPROM releases the line, so it cannot hold Start down.
            let mut b = self.ports[2];
            if self.eeprom_latch & 0x40 != 0 {
                b = (b & !(1 << self.dobit)) | (self.eeprom.dout as u8) << self.dobit;
            }
            let b = u64::from(b);
            return (0..n).fold(0, |v, _| v << 8 | b);
        }
        if a & !3 == self.irq.base + 0x1C {
            self.other(a, None);
            return (self.diagnostics as u64) << (8 * (n - 1));
        }
        if a & !3 == self.irq.base + 0x18 {
            let v = self.pending_irq();
            if self.video_irq_pending & self.video_irq_enable & (1 << self.vbl_bit) != 0 {
                self.vbl_seen += 1;
            }
            // Measurement: M3_IRQ_KEEP=1 keeps the bits on a status read.
            if !self.irq_keep {
                // The script chip holds its line until its own status is
                // read. A program that restarts it and then acknowledges
                // here would otherwise wipe out a completion in between.
                if self.irq.status & self.dma_irq != 0 && self.dma_at == u64::MAX
                    && self.pci.bridge == Bridge::Mpc105 && self.scsi.waiting()
                {
                    self.dma_at = self.serial_cycle + self.bus_cycles(200);
                }
                self.irq.status = 0;
            }
            self.irq.reads += 1;
            self.other(a, None);
            return (v as u64) << (8 * (n - 1));
        }
        if crate::security::Security::contains(a) && n == 4
            && let Some(security) = &mut self.security
            && (security.has_key() || a >> 16 == 0xfe18)
        {
            let value = security.read(a);
            self.other(a, None);
            return value as u64;
        }
        if a >> 16 == 0xfe1a && self.pci.bridge == Bridge::Mpc106 {
            self.expansion_reads = self.expansion_reads.saturating_add(1);
        }
        self.other(a, None);
        0
    }

    fn write_n(&mut self, a: u32, n: usize, v: u64) {
        if crate::security::Security::contains(a) && n == 4 && let Some(security) = &mut self.security {
            security.write(a, v as u32);
        }
        if let Some(off) = crate::link::Link::offset(a, n) && let Some(link) = &mut self.link {
            link.sync(self.serial_cycle, self.cpu_hz);
            link.write(off, n, v);
            self.other(a, Some(v));
            return;
        }
        self.note(a, n, true, v);
        if (a as usize) + n <= self.ram.len() {
            for i in 0..n {
                self.ram[a as usize + i] = (v >> (8 * (n - 1 - i))) as u8;
            }
            return;
        }
        if let Some((data, off)) = self.pci_port(a) {
            if data { self.pci.write_data(off, n, v) } else { self.pci.write_addr(off, n, v) }
            return;
        }
        if let Some(o) = a.checked_sub(self.eeprom_base + BACKUP_FROM_IO).map(|o| o as usize).filter(|o| o + n <= BACKUP_SIZE) {
            for i in 0..n {
                self.backup[o + i] = (v >> (8 * (n - 1 - i))) as u8;
            }
            return;
        }
        if a & !3 == self.eeprom_base {
            self.other(a, Some(v));
            self.eeprom_latch = (v >> (8 * (n - 1))) as u8;
            let l = self.eeprom_latch;
            // A cabinet with the link board present reports its link state
            // through the EEPROM data line (Codex, 22:18 UTC: single mode
            // confirmed on Step 1.5 Scud Race too, so both bridges pass it).
            self.eeprom.set_cabinet_lines(
                l & 0x40 != 0,
                l & 0x80 != 0,
                l & 0x20 != 0,
                self.link.is_some(),
            );
            return;
        }
        if a & !7 == self.eeprom_base + 0x40000 {
            let byte = (v >> (8 * (n - 1))) as u8;
            if a & 4 != 0 {
                self.sound_tx.control(byte, &mut self.serial_ready, self.serial_cycle, self.cpu_hz);
            } else {
                self.sound_tx.data(byte, &mut self.serial_ready, self.serial_cycle, self.cpu_hz);
            }
            self.other(a, Some(v));
            return;
        }
        if a & !3 == self.eeprom_base + 0x3c {
            self.cabinet.channel = ((v >> (8 * (n - 1))) & 7) as u8;
            self.other(a,Some(v));
            return;
        }
        // Both controller revisions select CROM here. The cabinet writes
        // I/O +0x14 during input polling, independently of the ROM latch.
        if (self.pci.bridge == Bridge::Mpc105 || self.win_mode == 0) && a & !3 == self.irq.base + 8 {
            self.data_bank = !((v >> (8 * (n - 1))) as u8);
            self.other(a, Some(v));
            return;
        }
        if self.win_mode != 0 && self.pci.bridge == Bridge::Mpc106 && a & !3 == self.eeprom_base + 0x14 {
            self.data_bank = (v >> (8 * (n - 1))) as u8;
            // Measurement: M3_BANKINV=1 treats the lines as active low.
            if self.win_mode == 2 { self.data_bank = !self.data_bank; }
            self.other(a, Some(v));
            return;
        }
        if let Some(off) = scsi::offset(self.pci.bridge, self.step15, a, n) {
            self.other(a, Some(v));
            self.scsi.write(off, n, v, self.serial_cycle);
            return;
        }
        if (0xC200_0000..0xC200_000C).contains(&a) && n == 4 {
            // DMA controller (PCI device 13, Sega 0x1786; BAR0 measured at
            // 0xC200_0000): +0 source, +4 destination, +8 word count, all
            // little-endian. Writing the count runs the transfer.
            let le = (v as u32).swap_bytes();
            self.other(a, Some(v));
            match a & 0xF {
                0 => self.dma_src = le,
                4 => self.dma_dst = le,
                _ => {
                    self.dma_count += 1;
                    *self.dma_kinds.entry((self.dma_src >> 20, self.dma_dst >> 20, le, self.dma_ctrl)).or_insert(0) += 1;
                    if self.dma_log.len() == 64 { self.dma_log.remove(32); }
                    self.dma_log.push((self.dma_src, self.dma_dst, le));
                    if self.dma_dst >> 24 == 0x94 && self.tex_dma.len() < 96 {
                        self.tex_dma.push((self.dma_src, le, self.data_bank, self.dma_ctrl, self.serial_cycle));
                    }
                    let (mut s, mut d) = (self.dma_src, self.dma_dst);
                    for _ in 0..(le & 0x00FF_FFFF) {
                        let w = self.read_raw(s, 4);
                        // Control bit 7 swaps each word's bytes on the way
                        // (measured: with it, step 2.x RAM-built lists reach
                        // the video board in the same byte order as the step
                        // 1.x SCSI moves deliver them, e.g. 0xADDE_ADDE).
                        let w = if self.dma_ctrl & 0x80 != 0 { (w as u32).swap_bytes() as u64 } else { w };
                        // Never into the controller's own registers (a
                        // transfer would start transfers recursively).
                        if !(0xC200_0000..0xC200_0020).contains(&d) {
                            self.write_n(d, 4, w);
                        }
                        s = s.wrapping_add(4);
                        d = d.wrapping_add(4);
                    }
                    // Payload is copied synchronously. Schedule the busy-to-done
                    // transition separately so the host can arm its interrupt
                    // handler before even a one-word list flush completes.
                    // Provisional bus arbitration latency and word throughput.
                    let ticks = 200 + u64::from(le & 0x00ff_ffff);
                    self.dma_at = self.serial_cycle + self.bus_cycles(ticks);
                    self.dma_status = 0x80;
                }
            }
            return;
        }
        if a == 0xC200_000E && n == 1 {
            self.dma_ctrl = v as u8;
            self.other(a, Some(v));
            return;
        }
        if a == 0xC200_000D && n == 1 {
            // Writing ones clears status bits (measured: the kernel writes
            // 0xFF here around transfers).
            self.dma_status &= !(v as u8 & 0x7f);
            if self.dma_status & self.dma_done == 0 {
                self.irq.status &= !self.dma_irq;
            }
            self.other(a, Some(v));
            return;
        }
        let rtc_off = a.wrapping_sub(self.irq.base + 0x40000) as usize;
        if rtc_off < 64 && rtc_off + n <= 64 {
            self.clock.write(rtc_off, n, v);
            return;
        }
        if a == 0xC200_0010 && n == 4 {
            self.c2_index = (v as u32).swap_bytes() & 0xFF;
            self.other(a, Some(v));
            return;
        }
        if a == 0xC200_0014 && n == 4 {
            self.c2_regs[(self.c2_index as usize / 4) & 63] = v as u32;
            self.other(a, Some(v));
            return;
        }
        if a & !3 == self.irq.base + 0x0C {
            // The JTAG port: TCK 0x40, TMS 0x04, TDI 0x20 (measured).
            let p = (v >> (8 * (n - 1))) as u8;
            self.jtag.set_pins(p & 0x40 != 0, p & 0x04 != 0, p & 0x20 != 0);
            self.other(a, Some(v));
            return;
        }
        if a & !3 == self.irq.base + 0x14 {
            // Measured: programs write a byte here and read it back
            // (Star Wars Trilogy waits until it reads what it wrote).
            self.irq.mask = (v >> (8 * (n - 1))) as u8;
            self.other(a, Some(v));
            return;
        }
        if a & !3 == self.irq.base + 0x1C {
            self.diagnostics = (v >> (8 * (n - 1))) as u8;
            self.other(a, Some(v));
            return;
        }
        if let Some(o) = a.checked_sub(VRAM_BASE).map(|o| o as usize).filter(|o| o + n <= VRAM_SIZE) {
            for i in 0..n {
                self.vram[o + i] = (v >> (8 * (n - 1 - i))) as u8;
            }
            // The 2D chip's interrupt enable (+0x0C) and acknowledge (+0x10)
            // registers, top byte (measured: Daytona 2 enables 0x03 and
            // writes 0x02 to +0x10 in every frame interrupt; Star Wars
            // Trilogy enables 0x07).
            if a & !3 == 0xF118_000C {
                self.video_irq_enable = self.vram[0x18_000C];
            }
            if a & !3 == 0xF118_0008 {
                self.video_timing_on = true;
            }
            if a & !3 == 0xF118_0010 && a & 3 == 0 {
                let ack = (v >> (8 * (n - 1))) as u8;
                if ack & (1 << self.vbl_bit) != 0
                    && self.video_irq_pending & (1 << self.vbl_bit) != 0
                {
                    self.vbl_acked += 1;
                    if self.vbl_ack_offsets.len() < 8 {
                        self.vbl_ack_offsets
                            .push(self.serial_cycle.wrapping_sub(self.vbl_frame_start));
                    }
                }
                self.video_irq_pending &= !ack;
            }
            // Measurement: the 2D video registers show up in block traces.
            if a >= 0xF118_0000 && self.trace_block == Some(0xF118_0000) && self.trace.len() < 200_000 {
                self.trace.push((self.pc, a, true, v));
            }
            return;
        }
        if crate::real3d::Capture::contains(a) {
            self.real3d.write(a, n, v);
            if a >> 24 == 0x88 && self.video_timing_on && self.pci.bridge == Bridge::Mpc105 && !self.step15 {
                self.scene_at = self.serial_cycle + self.bus_cycles(SCENE_TICKS);
            }
            return;
        }
        self.other(a, Some(v));
    }
}

impl Bus for Board {
    fn read8(&mut self, a: u32) -> u8 { self.read_n(a, 1) as u8 }
    fn read16(&mut self, a: u32) -> u16 { self.read_n(a, 2) as u16 }
    fn read32(&mut self, a: u32) -> u32 { self.read_n(a, 4) as u32 }
    fn read64(&mut self, a: u32) -> u64 { self.read_n(a, 8) }
    fn write8(&mut self, a: u32, v: u8) { self.write_n(a, 1, v as u64) }
    fn write16(&mut self, a: u32, v: u16) { self.write_n(a, 2, v as u64) }
    fn write32(&mut self, a: u32, v: u32) { self.write_n(a, 4, v as u64) }
    fn write64(&mut self, a: u32, v: u64) { self.write_n(a, 8, v) }
    fn fetch32(&mut self, a: u32) -> u32 {
        self.pc = a;
        let offset = a as usize;
        if offset + 4 <= self.ram.len() {
            return u32::from_be_bytes(self.ram[offset..offset+4].try_into().unwrap());
        }
        self.read_raw(a, 4) as u32
    }
}

/// The run-loop hooks of the CPU (`Ppc603::run_jit` / `run_interp`): the
/// same per-instruction work as `Model3::run_frame`'s interpreter loop.
/// Any device that writes main RAM itself must change `ram_generation`.
impl crate::ppc::Host for Board {
    fn sync(&mut self, cycles: u64) { self.advance_serial(cycles) }
    fn next_event(&self) -> u64 { self.scsi.next.min(self.serial_ready).min(self.dma_at).min(self.scene_at) }
    fn irq_line(&self) -> Option<bool> { Some(Board::irq_line(self)) }
    fn ram(&mut self) -> (*mut u8, usize) { (self.ram.as_mut_ptr(), self.ram.len()) }
    fn ram_generation(&self) -> u64 { self.dma_count + self.scsi.moves }
    fn code_is_static(&self, pa: u32) -> bool { pa >= self.rom_base }
}

/// The 2D layer's view of video RAM: each 32-bit word (as the CPU writes
/// it) holds two 16-bit values, the low half first, each little-endian.
/// Measured on Daytona USA 2 PE's boot screen (text rows, glyphs, palette).
pub fn vram16(vram: &[u8], index: usize) -> u16 {
    let w = (index / 2) * 4;
    let half = if index % 2 == 0 { w + 2 } else { w };
    u16::from_le_bytes([vram[half], vram[half + 1]])
}

pub use crate::tilegen::render as draw_text_layer;

/// The socket number of a chip name ("mpr-19193.1" -> 1, ".01" -> 1).
pub fn socket(name: &str) -> Option<u32> {
    name.rsplit('.').next()?.parse().ok()
}

// The measured MPC105 driving cabinets carry both a 64 KiB motor
// controller and a separate 128 KiB sound controller. Their scan chain
// reports the intermediate graphics revision. Keep the early profile
// for unknown configurations until their hardware is identified.
fn has_motor_controller(extra: &[(String, Vec<u8>)]) -> bool {
    extra.iter().any(|(n, b)| b.len() == 65536 && n.rsplit('.').next().is_some_and(|s| s.eq_ignore_ascii_case("bin")))
}

fn step15_driving_board(extra: &[(String, Vec<u8>)]) -> bool {
    has_motor_controller(extra)
        && extra.iter().any(|(n, b)| b.len() == 131072 && socket(n) == Some(2))
}

/// The CPU data ROM from sockets 1-16: groups of four chips (1-4, 5-8,
/// ...) forming 64-bit words with the program's lane layout, one group
/// after the other, as far as the groups are complete.
fn data_rom(extra: &[(String, Vec<u8>)], layout: Layout) -> Vec<u8> {
    let mut chips: [Vec<u8>; 16] = Default::default();
    for (name, bytes) in extra {
        // Sockets 1-16 hold 4 MiB / 2 MiB data chips; the sound program
        // ("ic2" style names on the digital sound board) never has a plain
        // number below 17 with that size.
        if let Some(s @ 1..=16) = socket(name) && bytes.len() >= 1 << 20 {
            chips[s as usize - 1] = bytes.clone();
        }
    }
    let mut out = Vec::new();
    for g in chips.chunks(4) {
        let group: [Vec<u8>; 4] = [g[0].clone(), g[1].clone(), g[2].clone(), g[3].clone()];
        match assemble(&group, layout) {
            Ok(bytes) => out.extend(bytes),
            Err(_) => break,
        }
    }
    out
}

/// The ROM image for a layout: 64-bit bus words, big-endian.
pub fn assemble(chips: &[Vec<u8>; 4], layout: Layout) -> Result<Vec<u8>, String> {
    let n = chips[0].len();
    if n == 0 || n % 2 != 0 || chips.iter().any(|c| c.len() != n) {
        return Err("The four program chips must have one even size".into());
    }
    let mut out = Vec::with_capacity(4 * n);
    for off in (0..n).step_by(2) {
        for &c in &layout.lanes {
            let (hi, lo) = if layout.swap { (off + 1, off) } else { (off, off + 1) };
            out.push(chips[c][hi]);
            out.push(chips[c][lo]);
        }
    }
    Ok(out)
}

fn permutations() -> Vec<[usize; 4]> {
    let mut v = Vec::new();
    for a in 0..4 {
        for b in 0..4 {
            for c in 0..4 {
                for d in 0..4 {
                    let p = [a, b, c, d];
                    if (0..4).all(|i| p.contains(&i)) {
                        v.push(p);
                    }
                }
            }
        }
    }
    v
}

/// Black-box probe of one layout: (instructions executed from the reset
/// vector before the first program exception (an invalid instruction) or a
/// fetch outside ROM / RAM, distinct addresses among them).
fn probe(rom: Vec<u8>, steps: usize) -> (usize, usize) {
    let mut cpu = Ppc603::new(PVR_603E, 4);
    let mut b = Board::new(rom);
    let mut seen = HashSet::new();
    let mut survived = 0;
    for _ in 0..steps {
        let pc = cpu.pc;
        let in_rom = pc >= b.rom_base;
        let in_ram = (pc as usize) < b.ram.len();
        if !in_rom && !in_ram {
            break;
        }
        seen.insert(pc);
        cpu.step(&mut b);
        if cpu.pc & 0xFFFF == crate::ppc::EXC_PROGRAM && cpu.srr0 == pc {
            break;
        }
        survived += 1;
    }
    (survived, seen.len())
}

pub struct Model3 {
    cpu: Ppc603,
    board: Board,
    layout: Layout,
    scores: Vec<(Layout, (usize, usize))>,
    inputs: [Inputs; 2],
    frame: u64,
    framebuffer: Vec<u32>,
    output_scale: usize,
    fault_frames: u8,
    video_rom: std::sync::Arc<crate::geometry::VideoRom>,
    raster: Option<crate::raster::Raster>,
    /// The last exceptions taken: (vector address, SRR0, SRR1).
    exceptions: std::collections::VecDeque<(u32, u32, u32)>,
    /// Program counter samples (every 256 instructions).
    hot: std::collections::HashMap<u32, u64>,
    irq_raised: u64,
    irq_taken: u64,
    /// Instruction addresses (with MSR) after the first TLB miss, for the
    /// report: what the program's miss handler does with the registers.
    after_miss: Vec<(u32, u32)>,
    miss_regs: Option<[u32; 6]>,
    /// Measurement: the last TLB misses (vector, SRR0, DMISS, IMISS) and the
    /// instruction addresses (with MSR) that follow the latest one.
    last_misses: std::collections::VecDeque<(u32, u32, u32, u32)>,
    after_last_miss: Vec<(u32, u32)>,
    vblank_bit: u8,
    /// The data accesses just before the first TLB miss.
    before_miss: Vec<(u32, u32, u8, bool, u64)>,
    /// MSR[PR] changes: (pc before, pc after, MSR after, SRR1).
    pr_changes: Vec<(u32, u32, u32, u32)>,
    /// The last 64 instruction addresses, and a snapshot of them and of the
    /// data accesses when the last DSI was taken.
    pcs: std::collections::VecDeque<u32>,
    at_dsi: Option<(Vec<u32>, Vec<(u32, u32, u8, bool, u64)>, u32, u32, u64)>,
    /// Measurement (M3_WATCH=lo-hi, hex): register changes made by the
    /// instructions in that range, the last 300.
    watch: Option<(u32, u32)>,
    /// Measurement (M3_DUMP_AT=pc:reg:hex): when the instruction at pc runs
    /// with that register value, the last 6000 data accesses are kept.
    dump_at: Option<(u32, usize, u32)>,
    dumped: Option<Vec<(u32, u32, u8, bool, u64)>>,
    dumped_pcs: Vec<u32>,
    /// Measurement (M3_FOLLOW=pc:count): register changes of the `count`
    /// instructions from the first time `pc` runs (in the watch log).
    follow: Option<(u32, u32)>,
    follow_left: u32,
    followed: bool,
    follow_skip: u32,
    watch_log: std::collections::VecDeque<(u32, Vec<(u8, u32)>)>,
    /// CPU mode: the recompiler (default) or the instrumented interpreter
    /// loop (M3_CPU=interp or any per-instruction measurement variable).
    jit: bool,
}

/// Star Wars Trilogy's program.
const LEVER_CABINET: u64 = 0x1AED_6F16_8CAD_CC8B;

impl Model3 {
    /// Builds the board; the program chips' lane order is found by the
    /// black-box probe (the layout that executes longest from reset).
    pub fn new(roms: RomSet) -> Result<Self, String> {
        let mut scores = Vec::new();
        for lanes in permutations() {
            for swap in [false, true] {
                let layout = Layout { lanes, swap };
                let rom = assemble(&roms.program, layout)?;
                scores.push((layout, probe(rom, PROBE_STEPS)));
            }
        }
        // Most distinct addresses first (correct code runs deeper), then
        // the longest survival.
        scores.sort_by(|a, b| (b.1.1, b.1.0).cmp(&(a.1.1, a.1.0)));
        let layout = scores[0].0;
        let rom = assemble(&roms.program, layout)?;
        // Steps 1.x (512 KiB program chips) carry a 603e, steps 2.x a 603ev
        // (the boot screen prints the CPU version it reads).
        let pvr = if rom.len() <= 2 << 20 { PVR_603E } else { PVR_603EV };
        let mut board = Board::new(rom);
        let bridge_is_106 = board.pci.bridge == crate::pci::Bridge::Mpc106;
        if bridge_is_106 {
            let fingerprint = crate::security::fingerprint(&board.rom);
            // The key is never built in: it comes from a `.key` file in the set.
            let mut security = crate::security::Security::new(crate::security::key_from_set(&roms.extra));
            security.fingerprint = fingerprint;
            // The only known set for the feedback lever cabinet. Its ROMs
            // hold no trace of the lever's own controller.
            board.cabinet.lever = fingerprint == LEVER_CABINET;
            board.security = Some(security);
        }
        if !bridge_is_106 && step15_driving_board(&roms.extra) {
            board.step15 = true;
            board.cpu_hz = STEP15_CPU_HZ;
            board.jtag = jtag_chain(Bridge::Mpc105, true);
        }
        if board.step15 || (bridge_is_106 && has_motor_controller(&roms.extra)) {
            board.link = Some(Default::default());
        }
        board.data = data_rom(&roms.extra, layout);
        // Measured: step 2.x firmware probes PCI slots 16 and 13 for Sega
        // (vendor 0x11DB) devices 0x1827 and 0x1786 (found by comparing the
        // IDs it accepts); slot 13 is the DMA controller its BAR puts at
        // 0xC200_0000. What 0x1827 at 0xC300_0000 is remains to be measured.
        if bridge_is_106 {
            board.pci.devices.push((16, crate::pci::Config::device(0x11DB, 0x1827, 0xFF_0000, 16 << 20)));
            board.pci.devices.push((13, crate::pci::Config::device(0x11DB, 0x1786, 0xFF_0000, 16 << 20)));
        }
        // Measurement: M3_PCI = "dev:vendor:device:class:barsize;..." (hex).
        if let Ok(v) = std::env::var("M3_PCI") {
            for d in v.split(';') {
                let f: Vec<u32> = d.split(':').filter_map(|x| u32::from_str_radix(x, 16).ok()).collect();
                if let [dev, ven, id, class, bar] = f[..] {
                    board.pci.devices.push((dev, crate::pci::Config::device(ven as u16, id as u16, class, bar)));
                }
            }
        }
        #[cfg(feature = "audio")]
        { board.audio = crate::audio::Audio::from_roms(&roms.extra)?; }
        // Measurement (M3_CPU_MUL=n): n times the instructions per frame,
        // timers unchanged in real time, to test whether a game is starved.
        if let Some(mul) = std::env::var("M3_CPU_MUL").ok().and_then(|v| v.parse::<u64>().ok()).filter(|&m| m > 1) {
            board.cpu_hz *= mul;
        }
        let video_rom = std::sync::Arc::new(crate::geometry::VideoRom::from_extra(roms.extra));
        board.real3d.rom = Some(video_rom.clone());
        Ok(Model3 {
            cpu: Ppc603::new(pvr, tb_period(board.cpu_hz)),
            board,
            layout,
            scores,
            inputs: [Inputs::default(); 2],
            frame: 0,
            framebuffer: vec![0; 496 * 384],
            output_scale: 1,
            fault_frames: 0,
            video_rom,
            // Keep tile-only output available for isolation runs.
            raster: match std::env::var("M3_FLAT").as_deref() {
                Ok("0") => None,
                _ => Some(crate::raster::Raster::at_scale(1)),
            },
            exceptions: Default::default(),
            hot: Default::default(),
            irq_raised: 0,
            irq_taken: 0,
            after_miss: Vec::new(),
            miss_regs: None,
            last_misses: Default::default(),
            after_last_miss: Vec::new(),
            // Measured: Daytona USA 2 PE's main loop only runs with the frame
            // interrupt on status bit 1 (bits 0 and 2-7 leave it waiting).
            vblank_bit: 1,
            before_miss: Vec::new(),
            pr_changes: Vec::new(),
            pcs: Default::default(),
            at_dsi: None,
            watch: std::env::var("M3_WATCH").ok().and_then(|v| {
                let (a, b) = v.split_once('-')?;
                Some((u32::from_str_radix(a, 16).ok()?, u32::from_str_radix(b, 16).ok()?))
            }),
            watch_log: Default::default(),
            dump_at: std::env::var("M3_DUMP_AT").ok().and_then(|v| {
                let f: Vec<&str> = v.split(':').collect();
                Some((u32::from_str_radix(f.first()?, 16).ok()?, f.get(1)?.parse().ok()?, u32::from_str_radix(f.get(2)?, 16).ok()?))
            }),
            dumped: None,
            dumped_pcs: Vec::new(),
            follow: std::env::var("M3_FOLLOW").ok().and_then(|v| {
                let (a, b) = v.split_once(':')?;
                Some((u32::from_str_radix(a, 16).ok()?, b.parse().ok()?))
            }),
            follow_left: 0,
            followed: false,
            follow_skip: std::env::var("M3_FOLLOW_SKIP").ok().and_then(|v| v.parse().ok()).unwrap_or(0),
            jit: std::env::var("M3_CPU").map_or(true, |v| v != "interp")
                && ["M3_WATCH", "M3_FOLLOW", "M3_DUMP_AT", "M3_TRACE_BLOCK", "M3_WADDR"].iter().all(|k| std::env::var_os(k).is_none()),
        })
    }

    /// CPU mode switch: true = the recompiler, false = the interpreter loop
    /// (with the per-instruction measurements when tracing).
    pub fn set_jit(&mut self, enabled: bool) {
        self.jit = enabled;
    }

    /// The recompiler's counters (None while it has not run).
    pub fn jit_stats(&self) -> Option<crate::ppc::JitStats> {
        self.cpu.jit_stats()
    }

    /// Whether the cabinet is steered with a wheel.
    pub fn has_wheel(&self) -> bool { self.board.link.is_some() }

    /// Measurement hook: the interrupt status bit the frame interrupt sets.
    pub fn set_vblank_bit(&mut self, bit: u8) {
        self.vblank_bit = bit & 7;
        self.board.vbl_bit = bit & 7;
    }

    /// Measurement hook: page protection mode (see `Ppc603::prot_mode`).
    pub fn set_protection_mode(&mut self, mode: u8) {
        self.cpu.prot_mode = mode;
    }

    pub fn layout(&self) -> Layout {
        self.layout
    }

    /// Keep the full CPU and bus history for standalone measurement runs.
    /// AES can skip it without changing clock or interrupt delivery.
    pub fn set_tracing(&mut self, enabled: bool) {
        self.board.tracing = enabled;
    }

    /// Battery RAM and EEPROM only. Serial pin levels, scratch RAM and
    /// other transient state must not survive a power cycle.
    pub fn cabinet_memory(&self) -> Vec<u8> {
        let mut data = self.board.backup.clone();
        for word in self.board.eeprom.words { data.extend(word.to_be_bytes()); }
        data
    }

    pub fn restore_cabinet_memory(&mut self, data: &[u8]) -> Result<(), String> {
        if self.frame != 0 || data.len() != BACKUP_SIZE + 128 {
            return Err("Invalid Model 3 cabinet memory or board already running".into());
        }
        self.board.backup.copy_from_slice(&data[..BACKUP_SIZE]);
        for (word, pair) in self.board.eeprom.words.iter_mut().zip(data[BACKUP_SIZE..].chunks_exact(2)) {
            *word = u16::from_be_bytes([pair[0], pair[1]]);
        }
        Ok(())
    }

    pub fn set_inputs(&mut self, port: usize, input: Inputs) {
        if let Some(p) = self.inputs.get_mut(port) {
            *p = input;
        }
    }

    pub fn run_frame(&mut self) -> Result<(), String> {
        let end = self.cpu.cycles + self.board.cpu_hz / FRAME_HZ;
        // The frame interrupt (vertical blank) sets its status bit.
        self.board.clock.frame();
        self.board.vbl_frame_start = self.cpu.cycles;
        if self.board.video_timing_on || std::env::var("M3_VBL_ALWAYS").is_ok() {
            if self.board.video_irq_pending & (1 << self.vblank_bit) != 0 {
                self.board.vbl_unacked += 1;
            }
            self.board.video_irq_pending |= 1 << self.vblank_bit;
        }
        // Measurement: M3_VIRQ = more 2D chip interrupt bits at frame start.
        if let Some(b) = std::env::var("M3_VIRQ").ok().and_then(|v| u8::from_str_radix(&v, 16).ok()) {
            self.board.video_irq_pending |= b;
        }
        // Measurement: M3_ANALOG = eight comma-separated ADC values for
        // player 1 (scratch probes have no cabinet to drive the ADC).
        if let Ok(v) = std::env::var("M3_ANALOG") {
            for (i, s) in v.split(',').take(8).enumerate() {
                if let Ok(b) = s.trim().parse::<u8>() {
                    self.inputs[0].analog[i] = b;
                }
            }
        }
        self.board.ports = self.board.cabinet.sample(&self.inputs);
        // Measurement: M3_PORTS = "port:hex:from-to;..." input bytes by frame.
        if let Ok(v) = std::env::var("M3_PORTS") {
            for rule in v.split(';') {
                let f: Vec<&str> = rule.split(':').collect();
                if let [p, val, range] = f[..] && let Some((a, b)) = range.split_once('-')
                    && let (Ok(p), Ok(val), Ok(a), Ok(b)) = (p.parse::<usize>(), u8::from_str_radix(val, 16), a.parse::<u64>(), b.parse::<u64>())
                    && p < 3 {
                    if (a..=b).contains(&self.frame) { self.board.ports[p] = val; }

                }
            }
        }
        // Measurement: extra status bits raised with every frame.
        if let Some(b) = std::env::var("M3_IRQ_BITS").ok().and_then(|v| u8::from_str_radix(&v, 16).ok()) {
            let from: u64 = std::env::var("M3_IRQ_FROM").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
            if self.frame >= from {
                self.board.irq.status |= b;
            }
        }
        self.irq_raised += 1;
        self.run_cpu_until(end);
        // Flush the cabinet up to the exact CPU time at save boundaries.
        if let Some(link) = &mut self.board.link {
            link.sync(self.cpu.cycles, self.board.cpu_hz);
        }
        self.frame += 1;
        // Avoid reporting normal device probing or transient exceptions as a stall.
        let fault = self.board.expansion_reads != 0
            && self.cpu.srr1 & crate::ppc::PROG_ILLEGAL != 0
            && self.cpu.msr & crate::ppc::MSR_EE == 0
            && self.cpu.pc >= self.board.rom_base;
        self.fault_frames = if fault { self.fault_frames.saturating_add(1) } else { 0 };
        // The sound board has all bytes of this frame; it needs nothing from
        // the picture and the picture nothing from it.
        #[cfg(feature = "audio")]
        if let Some(mut audio) = self.board.audio.take() {
            let audio = std::thread::scope(|scope| {
                let sound = scope.spawn(move || {
                    audio.frame();
                    audio
                });
                self.render_frame();
                sound.join()
            });
            self.board.audio = Some(audio.map_err(|_| "The sound board stopped")?);
            return Ok(());
        }
        self.render_frame();
        Ok(())
    }

    fn run_cpu_until(&mut self, end: u64) {
        let mut n = 0u32;
        if self.jit {
            // Same sync points as the loop below (Host for Board).
            self.irq_taken += self.cpu.run_jit(&mut self.board, end);
        }
        while self.cpu.cycles < end {
            self.board.advance_serial(self.cpu.cycles);
            if !self.board.tracing {
                self.cpu.set_external_irq(self.board.irq_line());
                self.cpu.step(&mut self.board);
                if self.cpu.excepted && self.cpu.pc & 0xFFFF == crate::ppc::EXC_EXTERNAL {
                    self.irq_taken += 1;
                }
                continue;
            }
            if self.miss_regs.is_some() && self.after_miss.len() < 200 {
                self.after_miss.push((self.cpu.pc, self.cpu.msr));
            }
            self.cpu.set_external_irq(self.board.irq_line());
            let (pc0, pr0) = (self.cpu.pc, self.cpu.msr & crate::ppc::MSR_PR);
            if self.pcs.len() == 2000 { self.pcs.pop_front(); }
            self.pcs.push_back(pc0);
            if let Some((p, r, val)) = self.dump_at && p == pc0 && (r == 99 || (r == 98 && self.cpu.gpr.contains(&val)) || (r < 32 && self.cpu.gpr[r] == val)) && self.dumped.is_none() {
                self.dumped = self.board.long_recent.as_ref().map(|r| r.iter().copied().collect());
                self.dumped_pcs = self.pcs.iter().copied().collect();
            }
            if let Some((p, n)) = self.follow && p == pc0 && self.follow_left == 0 && !self.followed {
                if self.follow_skip == 0 {
                    self.follow_left = n;
                    self.followed = true;
                } else {
                    self.follow_skip -= 1;
                }
            }
            let following = self.follow_left > 0;
            if following { self.follow_left -= 1; }
            let before = (following || self.watch.is_some_and(|w| (w.0..=w.1).contains(&pc0))).then_some(self.cpu.gpr);
            self.cpu.step(&mut self.board);
            if let Some(g) = before {
                let mut d: Vec<(u8, u32)> = (0..32).filter(|&i| self.cpu.gpr[i] != g[i]).map(|i| (i as u8, self.cpu.gpr[i])).collect();
                // r32 = CR in the log.
                d.push((32, self.cpu.cr));
                if std::env::var("M3_WATCH_ALL").is_ok_and(|v| v == "2") || std::env::var("M3_WATCH_ALL").is_ok() && (self.watch_log.len() < 40 || g[31] == 0) {
                    d = (0..32).map(|i| (i as u8, self.cpu.gpr[i])).collect();
                    d.push((32, self.cpu.cr));
                }
                // M3_WATCH_LAST=1 keeps the latest 4000 instead of the first.
                if self.watch_log.len() == 4000 && std::env::var_os("M3_WATCH_LAST").is_some() {
                    self.watch_log.pop_front();
                }
                if self.watch_log.len() < 4000 { self.watch_log.push_back((pc0, d)); }
            }
            if self.cpu.excepted && self.cpu.pc & 0xFFFF == crate::ppc::EXC_DSI {
                self.at_dsi = Some((self.pcs.iter().copied().collect(), self.board.recent.iter().copied().collect(), self.cpu.dar, self.cpu.dsisr, self.frame));
            }
            if self.cpu.msr & crate::ppc::MSR_PR != pr0 && self.pr_changes.len() < 12 {
                self.pr_changes.push((pc0, self.cpu.pc, self.cpu.msr, self.cpu.srr1));
            }
            if self.cpu.excepted && self.miss_regs.is_none()
                && matches!(self.cpu.pc & 0xFFFF, 0x1000 | 0x1100 | 0x1200) {
                let c = &self.cpu;
                self.miss_regs = Some([c.dmiss, c.dcmp, c.hash1, c.hash2, c.imiss, c.icmp]);
                self.board.capture = Some(Vec::new());
                self.before_miss = self.board.recent.iter().copied().collect();
            }
            if self.after_last_miss.len() < 96 {
                self.after_last_miss.push((self.cpu.pc, self.cpu.msr));
            }
            if self.cpu.excepted && matches!(self.cpu.pc & 0xFFFF, 0x1000 | 0x1100 | 0x1200) {
                let c = &self.cpu;
                if self.last_misses.len() == 8 { self.last_misses.pop_front(); }
                self.last_misses.push_back((c.pc, c.srr0, c.dmiss, c.imiss));
                self.after_last_miss.clear();
            }
            if self.cpu.excepted && self.cpu.pc & 0xFFFF == crate::ppc::EXC_EXTERNAL {
                self.irq_taken += 1;
            }
            if self.cpu.excepted {
                let e = (self.cpu.pc, self.cpu.srr0, self.cpu.srr1);
                if self.exceptions.back() != Some(&e) {
                    if self.exceptions.len() == 32 { self.exceptions.pop_front(); }
                    self.exceptions.push_back(e);
                }
            }
            n = n.wrapping_add(1);
            if n & 255 == 0 {
                *self.hot.entry(self.cpu.pc).or_insert(0) += 1;
            }
        }
    }

    /// Diagnostic only. Leave the guest running so a trace or state can be captured.
    pub fn expansion_fault(&self) -> bool { self.fault_frames >= 60 }

    pub const MAX_SCALE: u8 = 4;

    /// Rebuild the current picture without advancing guest time. Resolution
    /// is host configuration, so loading a snapshot preserves the selection.
    pub fn set_resolution_scale(&mut self, scale: u8) {
        let scale = usize::from(scale.clamp(1, Self::MAX_SCALE));
        if self.output_scale == scale { return; }
        self.output_scale = scale;
        if self.raster.is_some() {
            self.raster = Some(crate::raster::Raster::at_scale(scale));
        }
        self.framebuffer.resize(496 * 384 * scale * scale, 0);
        self.render_frame();
    }

    fn render_frame(&mut self) {
        match self.output_scale {
            2 => self.render_scaled::<2>(),
            3 => self.render_scaled::<3>(),
            4 => self.render_scaled::<4>(),
            _ => self.render_scaled::<1>(),
        }
    }

    fn render_scaled<const S: usize>(&mut self) {
        let format = self.scene_format();
        self.framebuffer.fill(0xff000000);
        let planes = |pixels: &mut [u32], front| {
            crate::tilegen::paint_scaled::<S>(&self.board.vram, pixels, 496, 384, front);
        };
        if let Some(raster) = &mut self.raster {
            planes(&mut self.framebuffer, Some(false));
            raster.draw(&self.board.real3d, &self.video_rom, format, &mut self.framebuffer);
            planes(&mut self.framebuffer, Some(true));
        } else {
            planes(&mut self.framebuffer, None);
        }
    }

    /// Composited ARGB pixels and their current dimensions.
    pub fn framebuffer(&self) -> (&[u32], usize, usize) {
        (&self.framebuffer, 496 * self.output_scale, 384 * self.output_scale)
    }

    pub fn take_audio(&mut self) -> Vec<i16> {
        #[cfg(feature = "audio")]
        if let Some(audio) = &mut self.board.audio { return audio.take(); }
        Vec::new()
    }

    pub fn save_state(&self) -> Vec<u8> {
        let mut w = self.cpu.save_state();
        w.extend_from_slice(&self.frame.to_le_bytes());
        w.extend_from_slice(&self.board.ram);
        w.extend_from_slice(&self.board.vram);
        w.extend_from_slice(&self.board.backup);
        w.extend_from_slice(b"IO11");
        w.extend_from_slice(&[self.board.data_bank, self.board.cabinet.channel,
            self.board.irq.status, self.board.irq.mask]);
        w.extend_from_slice(&self.board.serial_ready.to_le_bytes());
        w.extend_from_slice(&self.board.scsi.regs);
        w.extend_from_slice(&self.board.scsi.next.to_le_bytes());
        self.board.clock.save(&mut w);
        w.extend([self.board.video_irq_pending, self.board.video_irq_enable]);
        w.push(self.board.eeprom_latch);
        self.board.eeprom.save(&mut w);
        w.extend([self.board.video_timing_on as u8, self.board.dma_status,
            self.board.dma_ctrl, self.board.c2_index as u8]);
        w.extend(self.board.dma_src.to_le_bytes());
        w.extend(self.board.dma_dst.to_le_bytes());
        for reg in &self.board.c2_regs { w.extend(reg.to_le_bytes()); }
        w.extend(self.board.dma_at.to_le_bytes());
        w.push(self.board.link.is_some() as u8);
        w.extend(self.board.sound_tx.save());
        w.push(self.board.diagnostics);
        self.board.real3d.save_pages(&mut w);
        self.board.jtag.save(&mut w);
        if let Some(link) = &self.board.link {
            let state = link.save();
            w.extend((state.len() as u32).to_le_bytes());
            w.extend(state);
        }
        // Optional tagged block; states without it load with a fresh device.
        if let Some(security) = &self.board.security {
            let state = security.save();
            w.extend(b"SC01");
            w.extend((state.len() as u32).to_le_bytes());
            w.extend(state);
        }
        #[cfg(feature = "audio")]
        if let Some(audio) = &self.board.audio { w.extend(audio.save()); }
        w
    }

    pub fn load_state(&mut self, data: &[u8]) -> Result<(), String> {
        let cpu_len = self.cpu.save_state().len();
        let end = cpu_len + 8 + RAM_SIZE + VRAM_SIZE + BACKUP_SIZE;
        let tail = data.get(end..).ok_or("Truncated Model 3 state")?;
        let (io,tail) = if matches!(tail.get(..4), Some(b"IO05" | b"IO06" | b"IO07" | b"IO08" | b"IO09" | b"IO10" | b"IO11")) && tail.len() >= IO_SIZE {
            tail.split_at(IO_SIZE)
        } else if tail.starts_with(b"IO04") && tail.len() >= IO_EEPROM_SIZE {
            tail.split_at(IO_EEPROM_SIZE)
        } else if tail.starts_with(b"IO03") && tail.len() >= IO_CLOCK_SIZE {
            tail.split_at(IO_CLOCK_SIZE)
        } else if tail.starts_with(b"IO02") && tail.len() >= 152 {
            tail.split_at(152)
        } else if tail.starts_with(b"IO01") && tail.len() >= 16 {
            tail.split_at(16)
        } else if tail.is_empty() { (&[][..], tail) }
        else { return Err("Invalid Model 3 I/O state".into()); };
        let (dma_at, has_link, tail) = if matches!(io.get(..4), Some(b"IO07" | b"IO08" | b"IO09" | b"IO10" | b"IO11")) {
            let (extra, rest) = tail.split_at_checked(9).ok_or("Missing DMA timing")?;
            if extra[8] != self.board.link.is_some() as u8 { return Err("Model 3 board mismatch".into()); }
            let at = u64::from_le_bytes(extra[..8].try_into().unwrap());
            // The early mover produces a delayed PCI interrupt pulse
            // without setting the later board's DMA busy register.
            let busy = io[IO_EEPROM_SIZE + 1] & 0x80 != 0;
            if (busy && at == u64::MAX)
                || (!busy && at != u64::MAX && self.board.pci.bridge == Bridge::Mpc106) {
                return Err("Inconsistent Model 3 DMA state".into());
            }
            (at, extra[8] != 0, rest)
        } else { (u64::MAX, io.starts_with(b"IO06"), tail) };
        let (sound_tx, tail) = if io.starts_with(b"IO08") || matches!(io.get(..4), Some(b"IO09" | b"IO10" | b"IO11")) {
            let (bytes, rest) = tail.split_at_checked(4).ok_or("Missing sound port")?;
            let deadline = u64::from_le_bytes(io[8..16].try_into().unwrap());
            (uart::Tx::restore(bytes, deadline)?, rest)
        } else {
            (uart::Tx::default(), tail)
        };
        let (diagnostics, tail) = if matches!(io.get(..4), Some(b"IO09" | b"IO10" | b"IO11")) {
            let (&value, rest) = tail.split_first().ok_or("Missing diagnostic port")?;
            (value, rest)
        } else {
            (io.get(7).copied().unwrap_or(0), tail)
        };
        let (video, tail) = if matches!(io.get(..4), Some(b"IO10" | b"IO11")) {
            crate::real3d::Capture::restore_pages(tail)?
        } else {
            (Default::default(), tail)
        };
        // The TAP can be partway through a scan at a frame boundary.
        // Legacy snapshots did not include it. Start them with power-on
        // pins instead of leaking the current session's shift registers.
        let mut jtag = jtag_chain(self.board.pci.bridge, self.board.step15);
        let mut tail = tail;
        if io.starts_with(b"IO11") {
            jtag.load(&mut tail)?;
        }
        let (link, tail) = if has_link {
            if self.board.link.is_none() { return Err("Missing Model 3 communication board".into()); }
            let (len, rest) = tail.split_at_checked(4).ok_or("Missing link size")?;
            let (bytes, rest) = rest.split_at_checked(u32::from_le_bytes(len.try_into().unwrap()) as usize)
                .ok_or("Truncated link state")?;
            (Some(crate::link::Link::restore(bytes)?), rest)
        } else { (self.board.link.as_ref().map(|_| Default::default()), tail) };
        let (bytes, tail) = match tail.strip_prefix(b"SC01") {
            Some(rest) => {
                let (len, rest) = rest.split_at_checked(4).ok_or("Missing security device size")?;
                let (bytes, rest) = rest.split_at_checked(u32::from_le_bytes(len.try_into().unwrap()) as usize)
                    .ok_or("Truncated security device state")?;
                (Some(bytes), rest)
            }
            None => (None, tail),
        };
        let security = match &self.board.security {
            Some(device) => {
                let mut fresh = crate::security::Security::new(device.key());
                fresh.fingerprint = device.fingerprint;
                if let Some(bytes) = bytes { fresh.restore(bytes)?; }
                Some(fresh)
            }
            None if bytes.is_some() => return Err("Model 3 board mismatch".into()),
            None => None,
        };
        let clock = if io.len() >= IO_CLOCK_SIZE { rtc::Clock::restore(&io[152..169])? } else { Default::default() };
        let eeprom = if io.len() >= IO_EEPROM_SIZE {
            Some(crate::eeprom::Eeprom::restore(&io[IO_CLOCK_SIZE + 1..IO_EEPROM_SIZE])?)
        } else { None };
        let mut next = Ppc603::new(self.cpu.pvr, self.cpu.tb_period);
        next.load_state(&data[..cpu_len])?;
        #[cfg(feature = "audio")]
        let device = self.board.audio.as_mut();
        #[cfg(feature = "audio")]
        let restored = if let Some(device) = device { device.load(tail)?; true } else { false };
        #[cfg(not(feature = "audio"))]
        let restored = false;
        if !restored && !tail.is_empty() {
            return Err("Model 3 state of another size".into());
        }
        self.cpu = next;
        self.board.serial_cycle = self.cpu.cycles;
        self.board.jtag = jtag;
        self.board.sound_tx = sound_tx;
        self.board.diagnostics = diagnostics;
        self.board.expansion_reads = 0;
        self.fault_frames = 0;
        self.board.scsi = Default::default();
        self.board.clock = clock;
        self.board.link = link;
        self.board.security = security;
        if let Some(link) = &mut self.board.link {
            link.rebase(self.cpu.cycles, self.board.cpu_hz);
        }
        self.board.dma_at = dma_at;
        // At worst the frame event at the start of the next frame stands in.
        self.board.scene_at = u64::MAX;
        if let Some(chip) = eeprom {
            self.board.eeprom = chip;
            self.board.eeprom_latch = io[IO_CLOCK_SIZE];
        }
        self.board.video_irq_pending = io.get(169).copied().unwrap_or(0);
        self.board.video_irq_enable = io.get(170).copied().unwrap_or(data[cpu_len + 8 + RAM_SIZE + 0x18000C]);
        if io.len() == IO_SIZE {
            let video = &io[IO_EEPROM_SIZE..];
            self.board.video_timing_on = video[0] != 0;
            self.board.dma_status = video[1];
            self.board.dma_ctrl = video[2];
            self.board.c2_index = u32::from(video[3]);
            self.board.dma_src = u32::from_le_bytes(video[4..8].try_into().unwrap());
            self.board.dma_dst = u32::from_le_bytes(video[8..12].try_into().unwrap());
            for (reg, bytes) in self.board.c2_regs.iter_mut().zip(video[12..].chunks_exact(4)) {
                *reg = u32::from_le_bytes(bytes.try_into().unwrap());
            }
        } else {
            self.board.video_timing_on = true;
            self.board.dma_status = 0;
            self.board.dma_ctrl = 0;
            self.board.dma_src = 0;
            self.board.dma_dst = 0;
            self.board.c2_index = 0;
            self.board.c2_regs.fill(0);
        }
        if io.len() >= 152 {
            self.board.scsi.regs.copy_from_slice(&io[16..144]);
            self.board.scsi.next = u64::from_le_bytes(io[144..152].try_into().unwrap());
        }
        if !io.is_empty() {
            self.board.data_bank = io[4];
            self.board.cabinet.channel = io[5] & 7;
            // Older states latched the transmitter's level (0x40) here.
            self.board.irq.status = io[6] & !0x40;
            // Older snapshots stored the diagnostic latch in this slot
            // and omitted +0x14. Keep all sources available on migration.
            self.board.irq.mask = if matches!(io.get(..4), Some(b"IO09" | b"IO10" | b"IO11")) { io[7] } else { 0xff };
            self.board.serial_ready = u64::from_le_bytes(io[8..16].try_into().unwrap());
        } else { self.board.serial_ready = u64::MAX; }
        self.frame = u64::from_le_bytes(data[cpu_len..cpu_len + 8].try_into().unwrap());
        let at = cpu_len + 8;
        self.board.ram.copy_from_slice(&data[at..at + RAM_SIZE]);
        self.board.vram.copy_from_slice(&data[at + RAM_SIZE..at + RAM_SIZE + VRAM_SIZE]);
        self.board.backup.copy_from_slice(&data[at + RAM_SIZE + VRAM_SIZE..end]);
        // Legacy states have no video board snapshot. Never retain a
        // later frame's display list or depth cache after rewinding.
        self.board.real3d = video;
        self.board.real3d.rom = Some(self.video_rom.clone());
        if self.raster.is_some() {
            self.raster = Some(crate::raster::Raster::at_scale(self.output_scale));
        }
        self.render_frame();
        Ok(())
    }

    /// The 2D layer's memory as the board holds it (for analysis tools).
    pub fn video_ram(&self) -> &[u8] {
        &self.board.vram
    }

    /// Everything captured from the video board's address range (for
    /// analysis tools).
    pub fn video_capture(&self) -> &crate::real3d::Capture {
        &self.board.real3d
    }

    /// Enumerate submitted model references without advancing emulation.
    pub fn visit_models(&self, visit: impl FnMut(crate::display_list::Instance)) -> crate::display_list::Stats {
        crate::display_list::walk(&self.board.real3d, self.scene_format(), visit)
    }

    fn scene_format(&self) -> crate::display_list::Format {
        use crate::display_list::Format;
        if self.board.step15 || self.board.pci.bridge == Bridge::Mpc106 {
            Format::Step15AndLater
        } else {
            Format::Step1
        }
    }

    /// Fetch one object's submitted primitives in model coordinates.
    pub fn visit_faces(&self, address: u32, visit: impl FnMut(&crate::geometry::Face)) -> Result<usize, crate::geometry::Error> {
        self.video_rom.faces(&self.board.real3d, address, visit)
    }

    /// Main RAM (for analysis tools).
    pub fn main_ram(&self) -> &[u8] {
        &self.board.ram
    }

    pub fn debug_report(&self) -> String {
        let c = &self.cpu;
        let mut s = format!(
            "Model 3 frame {} cycles {}\nPPC pc {:08X} msr {:08X} lr {:08X} ctr {:08X} cr {:08X} srr0 {:08X} srr1 {:08X} dec {:08X}\n",
            self.frame, c.cycles, c.pc, c.msr, c.lr, c.ctr, c.cr, c.srr0, c.srr1, c.dec
        );
        #[cfg(feature = "audio")]
        if let Some(audio) = &self.board.audio { s += &format!("{}\n",audio.report()); }
        s += &format!("{}\n", self.board.jtag.report());
        let scsi = &self.board.scsi;
        s += &format!("PCI mover: {} transfers {} faults, last {:x?}, DSTAT {:02X} cmd {:02X}\n",
            scsi.moves, scsi.faults, scsi.last_transfer, scsi.regs[12], scsi.regs[39]);
        s += &format!("hid0 {:08X} sdr1 {:08X} pvr {:08X} sprg {:08X?}\n", c.hid0, c.sdr1, c.pvr, c.sprg);
        s += &format!("ibat {:08X?}\ndbat {:08X?}\nsr {:08X?}\n", c.ibat, c.dbat, c.sr);
        for (i, g) in c.gpr.chunks(8).enumerate() {
            s += &format!("r{:<2}", i * 8);
            for v in g {
                s += &format!(" {v:08X}");
            }
            s += "\n";
        }
        s += &format!("program layout {:?} (probe: top scores", self.layout);
        for (l, n) in self.scores.iter().take(4) {
            s += &format!(" {:?}/{}={}:{}", l.lanes, l.swap as u8, n.0, n.1);
        }
        s += ")\nlast exceptions (vector, srr0, srr1):";
        for (v, a, b) in &self.exceptions {
            s += &format!(" {v:08X}/{a:08X}/{b:08X}");
        }
        // Report the board fault on either execution path. SRR0 may
        // point into RAM, so indexing the fixed ROM by it is misleading.
        if let Some(security) = &self.board.security {
            s += &format!("\nsecurity device: program fingerprint {:016X}, key {}, {} reads, {} undecoded",
                security.fingerprint, if security.has_key() { "known" } else { "unknown" },
                security.served, security.unsupported);
        }
        if self.board.expansion_reads != 0 {
            s += &format!("\nunimplemented expansion I/O at FE1A0000: {} reads (open bus)",
                self.board.expansion_reads);
        }
        if c.srr1 & crate::ppc::PROG_ILLEGAL != 0 {
            s += &format!("\nPPC illegal instruction at {:08X}, diagnostic latch {:02X}",
                c.srr0, self.board.diagnostics);
        }
        let mut hot: Vec<_> = self.hot.iter().collect();
        hot.sort_by(|a, b| b.1.cmp(a.1));
        s += "\nhot pcs:";
        for (pc, n) in hot.iter().take(12) {
            s += &format!(" {pc:08X}x{n}");
        }
        if !self.last_misses.is_empty() {
            s += "\nlast TLB misses (vector, srr0, dmiss, imiss):";
            for (v, a, d, i) in &self.last_misses {
                s += &format!(" {v:08X}/{a:08X}/{d:08X}/{i:08X}");
            }
            s += "\nthen pcs:";
            for (pc, msr) in &self.after_last_miss {
                s += &format!(" {pc:X}/{msr:X}");
            }
        }
        if let Some(r) = self.miss_regs {
            s += &format!("\nfirst TLB miss: dmiss {:08X} dcmp {:08X} hash1 {:08X} hash2 {:08X} imiss {:08X} icmp {:08X}\nthen pcs:", r[0], r[1], r[2], r[3], r[4], r[5]);
            for (pc, msr) in &self.after_miss {
                s += &format!(" {pc:X}/{msr:X}");
            }
            s += "\nbefore it, data accesses (pc: address size r/w value):";
            for (pc, a, n, w, v) in &self.before_miss {
                s += &format!(" {pc:X}:{a:X}/{n}{}{v:X}", if *w { 'w' } else { 'r' });
            }
            if let Some(c) = &self.board.capture {
                s += "\nthen data accesses (pc: address size r/w value):";
                for (pc, a, n, w, v) in c {
                    s += &format!(" {pc:X}:{a:X}/{n}{}{v:X}", if *w { 'w' } else { 'r' });
                }
            }
        }
        // Text the program wrote to the 2D layer's video RAM (character code
        // in the high byte of each 16-bit tile entry), until the layer is
        // drawn: rows of 64 entries with at least 3 printable characters.
        let mut text = String::new();
        for (r, row) in self.board.vram.chunks(128).enumerate() {
            // Each 32-bit word holds two entries, the left one in the low half.
            let line: String = row.chunks(4)
                .flat_map(|w| [w[2], w[0]])
                .map(|c| if (0x20..0x7F).contains(&c) { c as char } else { ' ' })
                .collect();
            if line.chars().filter(|c| c.is_ascii_alphanumeric()).count() >= 2 {
                text += &format!("\n  {:08X}: {}", VRAM_BASE + 128 * r as u32, line.trim_end());
            }
        }
        // Video RAM use: 4 KiB pages holding non-zero data, merged.
        s += "\nvideo RAM pages in use:";
        let mut start = None;
        for (i, page) in self.board.vram.chunks(4096).enumerate() {
            let used = page.iter().any(|&b| b != 0);
            match (used, start) {
                (true, None) => start = Some(i),
                (false, Some(st)) => {
                    s += &format!(" {:08X}-{:08X}", VRAM_BASE + 4096 * st as u32, VRAM_BASE + 4096 * i as u32 - 1);
                    start = None;
                }
                _ => {}
            }
        }
        if let Some(st) = start {
            s += &format!(" {:08X}-{:08X}", VRAM_BASE + 4096 * st as u32, VRAM_BASE + VRAM_SIZE as u32 - 1);
        }
        // Raw samples for working out the formats (map row 3 of the text,
        // tile 0x41, the first palette words).
        let hex = |r: &[u8]| r.chunks(4).map(|w| format!("{:08X}", u32::from_be_bytes(w.try_into().unwrap()))).collect::<Vec<_>>().join(" ");
        s += &format!("\nmap F10F8180: {}", hex(&self.board.vram[0xF_8180..0xF_81C0]));
        s += &format!("\ntile 41 at F1000820: {}", hex(&self.board.vram[0x820..0x840]));
        s += &format!("\npalette F1110000: {}", hex(&self.board.vram[0x11_0000..0x11_0040]));
        let regs = &self.board.vram[0x18_0000..0x18_0100];
        s += "\nvideo registers F1180000:";
        for (i, w) in regs.chunks(4).enumerate() {
            let v = u32::from_be_bytes(w.try_into().unwrap());
            if v != 0 {
                s += &format!(" +{:02X}={v:08X}", 4 * i);
            }
        }
        if !text.is_empty() {
            s += "\nvideo RAM text:";
            s += &text;
        }
        if let Some((ea, sr, tag, rpa, st)) = self.cpu.last_protection {
            s += &format!("\nlast page protection fault: ea {ea:08X} sr {sr:08X} tag {tag:016X} rpa {rpa:08X} store {st}");
        }
        if let Some((pcs, acc, dar, dsisr, fr)) = &self.at_dsi {
            s += &format!("\nlast DSI (frame {fr}): dar {dar:08X} dsisr {dsisr:08X}; pcs before:");
            for pc in pcs {
                s += &format!(" {pc:X}");
            }
            s += "\n  accesses before:";
            for (pc, a, n, w, v) in acc.iter().rev().take(40).rev() {
                s += &format!(" {pc:X}:{a:X}/{n}{}{v:X}", if *w { 'w' } else { 'r' });
            }
        }
        if let Some(d) = &self.dumped {
            s += "\npcs before the dump point:";
            for pc in &self.dumped_pcs {
                s += &format!(" {pc:X}");
            }
            s += "\naccesses before the dump point (pc: address size r/w value):";
            for (pc, a, n, w, v) in d {
                s += &format!("\n  {pc:X}:{a:X}/{n}{}{v:X}", if *w { 'w' } else { 'r' });
            }
        }
        if !self.board.addr_log.is_empty() {
            s += "\nwatched addresses (pc: address size r/w value):";
            for (pc, a, n, w, v) in &self.board.addr_log {
                s += &format!(" {pc:X}:{a:X}/{n}{}{v:X}", if *w { 'w' } else { 'r' });
            }
        }
        if !self.watch_log.is_empty() {
            s += "\nwatched pcs (pc: changed registers):";
            for (pc, d) in &self.watch_log {
                s += &format!("\n  {pc:X}:");
                for (r, v) in d {
                    s += &format!(" r{r}={v:X}");
                }
            }
        }
        s += "\nMSR[PR] changes (pc, next pc, msr, srr1):";
        for (a, b, m, r) in &self.pr_changes {
            s += &format!(" {a:X}->{b:X} {m:X} {r:X};");
        }
        s += "\nlast TLB loads (ea cmp rpa d/i):";
        for (ea, cmp, rpa, d) in &self.cpu.tlb_log {
            s += &format!(" {ea:08X}/{cmp:08X}/{rpa:08X}/{}", if *d { 'd' } else { 'i' });
        }
        s += &format!("\nframes {} external interrupts taken {} (status bit {}, mask {:02X}, status reads {})",
            self.irq_raised, self.irq_taken, self.vblank_bit, self.board.irq.mask, self.board.irq.reads);
        if self.board.vbl_unacked | self.board.vbl_seen | self.board.vbl_acked != 0 {
            s += &format!(
                "\nframe bit {}: still set at frame start {}, seen by status reads {}, acked {} (ack cycle offsets {:X?})",
                self.board.vbl_bit,
                self.board.vbl_unacked,
                self.board.vbl_seen,
                self.board.vbl_acked,
                self.board.vbl_ack_offsets
            );
        }
        s += &format!("\nPCI {:?}: CONFIG_ADDR {:08X}, {} data reads, {} data writes",
            self.board.pci.bridge, self.board.pci.addr, self.board.pci.reads, self.board.pci.writes);
        s += "\ntexture port transfers (src count bank ctrl frame):";
        for (src, n, bank, ctrl, at) in &self.board.tex_dma {
            s += &format!(" {src:08X}x{n:X}/{bank:02X}/{ctrl:02X}/f{}", at / 1_100_000);
        }
        s += &format!("\nDMA transfers {} (last: src dst count):", self.board.dma_count);
        for (a, b, n) in self.board.dma_log.iter() {
            s += &format!(" {a:08X}>{b:08X}x{n:X}");
        }
        s += "\n";
        s += &self.board.real3d.report();
        s += &format!("\nDisplay list: {:?}", self.visit_models(|_| {}));
        s += "\nDMA kinds (src MiB, dst MiB, count word, ctrl: transfers):";
        for ((a, b, n, k), c) in &self.board.dma_kinds {
            s += &format!(" {a:03X}>{b:03X} n{n:X} c{k:X}:{c}");
        }
        s += "\nPCI configuration data accesses (w/r CONFIG_ADDR value):";
        for (w, a, v) in &self.board.pci.log {
            s += &format!(" {}{a:08X}={v:X}", if *w { 'w' } else { 'r' });
        }
        if !self.board.trace.is_empty() {
            s += "\ntraced block accesses (pc: address r/w value):";
            for (pc, a, w, v) in &self.board.trace {
                s += &format!(" {pc:X}:{a:X}{}{v:X}", if *w { 'w' } else { 'r' });
            }
        }
        s += "\nlast data accesses (pc: address size r/w value):\n";
        for (pc, a, n, w, v) in self.board.recent.iter().rev().take(24) {
            s += &format!("  {pc:08X}: {a:08X} {n} {} {v:X}\n", if *w { 'w' } else { 'r' });
        }
        if let Some(link) = &self.board.link {
            s += &link.report();
        }
        s += "addresses outside RAM and ROM (64 KiB blocks):\n";
        for (a, t) in &self.board.touched {
            s += &format!(
                "  {:08X}: reads {} writes {} last write {:X} first at pc {:08X}\n",
                a, t.reads, t.writes, t.last_value, t.first_pc
            );
            for (r, (rd, wr, v)) in &t.regs {
                s += &format!("      {r:08X}: r{rd} w{wr} last {v:X}\n");
            }
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic_board() -> (Model3, Layout) {
        // A self-checking program from the reset vector: 200 additions, a
        // compare with their sum, a branch to itself when it matches and an
        // invalid instruction when not. It is split into four 16-bit chips in
        // a known lane order and byte-swapped; any other layout either hits
        // an invalid word or computes another sum.
        let mut image = vec![0u8; 2 << 20];
        let reset = 0x0010_0100usize; // 0xFFF0_0100 in a 2 MiB image at the top
        let mut prog = vec![0x3860_0000u32]; // li r3,0
        prog.extend((1..=200u32).map(|k| 0x3863_0000 | k)); // addi r3,r3,k
        prog.push(0x2C03_4E84); // cmpwi r3,20100
        prog.push(0x4082_0008); // bne +8
        prog.push(0x4800_0000); // b .
        prog.push(0); // invalid
        for (i, w) in prog.iter().enumerate() {
            image[reset + 4 * i..][..4].copy_from_slice(&w.to_be_bytes());
        }
        let truth = Layout { lanes: [2, 0, 3, 1], swap: true };
        let mut chips: [Vec<u8>; 4] = Default::default();
        for word in image.chunks(8) {
            for (lane, &chip) in truth.lanes.iter().enumerate() {
                let (a, b) = (word[2 * lane], word[2 * lane + 1]);
                if truth.swap { chips[chip].extend([b, a]) } else { chips[chip].extend([a, b]) }
            }
        }
        assert_eq!(assemble(&chips, truth).unwrap(), image);
        let m = Model3::new(RomSet { program: chips, extra: vec![] }).unwrap();
        (m, truth)
    }

    #[test]
    fn host_resolution_survives_state_restore_without_changing_machine_state() {
        let (mut m, _) = synthetic_board();
        let state = m.save_state();
        for scale in [0u8, 2, 3, 4, 255, 1] {
            m.set_resolution_scale(scale);
            m.load_state(&state).unwrap();
            let (p, w, h) = m.framebuffer();
            let s = usize::from(scale.clamp(1, Model3::MAX_SCALE));
            assert_eq!((w, h, p.len()), (496*s, 384*s, 496*384*s*s));
            assert!(m.save_state() == state);
        }
    }

    #[test]
    fn unimplemented_port_is_counted_even_without_tracing() {
        let mut b = Board::new(vec![0; 8 << 20]);
        b.tracing = false;
        assert_eq!(b.read16(0xfe1a_0000), 0);
        assert_eq!(b.read16(0xfe1b_0000), 0);
        assert_eq!(b.expansion_reads, 1);
    }

    #[test]
    fn keyed_security_device_streams_through_the_bus() {
        use crate::security::{PORT, STAGING, Security};
        let mut b = Board::new(vec![0; 8 << 20]);
        b.tracing = false;
        b.security = Some(Security::new(Some(0x456789)));
        for i in 0..32u32 {
            b.write32(STAGING + 4 * i, u32::from_be_bytes([2 * i as u8, 2 * i as u8 + 1, 0, 0]));
        }
        b.write32(PORT + 0x18, 0x0200 << 16);
        let words: Vec<u32> = (0..3).map(|_| b.read32(PORT + 0x1c)).collect();
        assert_eq!(words, [0, 0x1e29 << 16, 0x3ee3 << 16]);
        assert_eq!(b.expansion_reads, 0);
        // Without a key the port is still the counted open bus.
        b.security = Some(Security::new(None));
        assert_eq!(b.read32(PORT + 0x1c), 0);
        assert_eq!(b.expansion_reads, 1);
    }

    #[test]
    fn the_3d_chips_report_a_taken_scene_on_the_early_board_only() {
        for step15 in [false, true] {
            let (mut m, _) = synthetic_board();
            m.board.pci.bridge = Bridge::Mpc105;
            m.board.step15 = step15;
            m.board.video_timing_on = true;
            m.board.write32(0x8e000000, 1);
            assert_eq!(m.board.scene_at, u64::MAX);
            m.board.write32(0x88000000, 1);
            if step15 {
                assert_eq!(m.board.scene_at, u64::MAX);
                continue;
            }
            let at = m.board.serial_cycle + SCENE_TICKS;
            assert_eq!(crate::ppc::Host::next_event(&m.board), at);
            m.board.advance_serial(at - 1);
            assert_eq!(m.board.video_irq_pending, 0);
            m.board.advance_serial(at);
            assert_eq!(m.board.video_irq_pending, 1 << m.board.vbl_bit);
            assert_eq!(m.board.scene_at, u64::MAX);
        }
    }

    #[test]
    fn step_15_bus_delays_follow_its_faster_processor() {
        let (mut m, _) = synthetic_board();
        assert_eq!(m.board.bus_cycles(200), 200);
        m.board.cpu_hz = STEP15_CPU_HZ;
        assert_eq!(m.board.bus_cycles(200), 300);
    }

    #[test]
    fn cabinet_memory_survives_power_loss_without_live_io() {
        let (mut m, _) = synthetic_board();
        m.board.eeprom.words[11] = 0x9322;
        m.board.backup[BACKUP_SIZE-1] = 72;
        m.board.eeprom_latch = 0x40;
        let data = m.cabinet_memory();
        let (mut fresh, _) = synthetic_board();
        assert!(fresh.restore_cabinet_memory(&data[1..]).is_err());
        fresh.restore_cabinet_memory(&data).unwrap();
        assert_eq!(fresh.board.backup[BACKUP_SIZE-1], 72);
        assert_eq!(fresh.board.eeprom.words[11], 0x9322);
        assert_eq!(fresh.board.eeprom_latch & 0x40, 0);
        fresh.run_frame().unwrap();
        assert!(fresh.restore_cabinet_memory(&data).is_err());
    }

    #[test]
    fn upload_and_pci_pulse_survive_a_frame_boundary() {
        let (mut m, _) = synthetic_board();
        m.board.real3d.write(0x8e000000, 4, 0x12345678);
        m.board.real3d.write(0x88000000, 4, 0);
        let at = m.cpu.cycles + 80;
        m.board.dma_at = at;
        m.board.irq.mask = m.board.dma_irq;
        let saved = m.save_state();
        m.board.advance_serial(at);
        m.board.real3d.write(0x8e000000, 4, 0);
        m.load_state(&saved).unwrap();
        assert_eq!(m.board.real3d.word(0x8e000000), 0x12345678);
        assert_eq!(m.board.real3d.regions[&0x88].writes, 1);
        assert!(!m.board.irq_line());
        m.board.advance_serial(at);
        assert!(m.board.irq_line());
    }

    #[test]
    fn link_and_in_flight_dma_restore_at_the_same_instant() {
        let (mut m, _) = synthetic_board();
        m.board.step15 = true;
        m.board.link = Some(Default::default());
        m.board.irq.mask = m.board.dma_irq;
        m.board.write32(0xc000_0000, 0x3355_ccaa);
        m.board.write32(0xc200_0000, 0x1800_u32.swap_bytes());
        m.board.write32(0xc200_0004, 0x1c00_u32.swap_bytes());
        m.board.write32(0xc200_0008, 8_u32.swap_bytes());
        let at = m.board.dma_at;
        let snapshot = m.save_state();
        m.board.advance_serial(at);
        assert!(m.board.irq_line());
        m.board.write32(0xc000_0000, 0);
        assert!(m.load_state(&snapshot[..snapshot.len()-1]).is_err());
        m.load_state(&snapshot).unwrap();
        assert_eq!(m.board.read32(0xc000_0000), 0x3355_ccaa);
        assert_eq!(m.board.dma_at, at);
        m.board.advance_serial(at - 1);
        assert!(!m.board.irq_line());
        m.board.advance_serial(at);
        assert!(m.board.irq_line());
        m.board.write8(0xc200_000d, 1);
        assert!(!m.board.irq_line());
    }

    #[test]
    fn clock_and_video_phase_round_trip() {
        let (mut m, _) = synthetic_board();
        let clock = m.board.irq.base + 0x40000;
        m.board.write8(clock, 7);
        m.board.write8(0xf118_000c, 3);
        m.run_frame().unwrap();
        m.board.write32(0xc200_0010, 0x8000_0000u32.swap_bytes());
        assert_eq!(m.board.read32(0xc200_0014) & 2, 2);
        assert_eq!(m.board.read32(0x8400_0000) & 2, 2);
        assert_eq!(m.board.read8(0x8400_0003) & 2, 2);
        m.board.video_irq_pending = 2;
        m.board.write32(0xf118_0008, 0x01000000);
        m.board.write32(0xc200_0000, 0x2000u32.swap_bytes());
        m.board.eeprom.words[9] = 0x5432;
        let saved = m.save_state();
        m.board.eeprom.words[9] = 0;
        m.board.video_timing_on = false;
        m.board.dma_src = 0;
        m.board.c2_regs[0] = 0;
        m.board.write8(clock, 3);
        m.board.write8(0xf118_000c, 0);
        m.board.write8(0xf118_0010, 2);
        m.load_state(&saved).unwrap();
        assert_eq!(m.board.read32(clock), 0x0703_0000);
        assert_eq!(m.board.eeprom.words[9], 0x5432);
        assert!(m.board.video_timing_on);
        assert_eq!(m.board.dma_src, 0x2000);
        assert_eq!(m.board.read32(0xc200_0014) & 2, 2);
        assert_eq!(m.board.video_irq(), 2);
        let period = m.board.cpu_hz / FRAME_HZ;
        m.board.advance_serial(period + period / 10);
        assert_eq!(m.board.read32(0xc200_0014) & 2, 0);
        assert_eq!(m.board.read32(0x8400_0000) & 2, 0);
        m.board.advance_serial(period * 2);
        assert_eq!(m.board.read8(0xc200_0017) & 2, 2);
        assert_eq!(m.board.read32(0x8400_0000) & 2, 2);
    }

    #[test]
    fn reading_interrupt_mask_does_not_consume_pending_sources() {
        let (mut m, _) = synthetic_board();
        let b = &mut m.board;
        let mask = b.irq.base + 0x14;
        b.irq.status = 0x20;
        b.write8(mask, 0x05);
        assert!(!b.irq_line());
        let enabled = b.read8(mask);
        assert_eq!(enabled, 0x05);
        b.write8(mask, enabled | 0x20);
        assert_eq!(b.read32(mask), 0x2500_0000);
        assert!(b.irq_line());
        b.write8(b.irq.base + 0x1c, 0);
        assert!(b.irq_line());
        assert_eq!(b.read8(mask), 0x25);
        b.write8(b.irq.base + 0x1c, 0xfd);
        let state = m.save_state();
        m.board.write8(mask, 0);
        m.board.write8(mask + 8, 0);
        m.load_state(&state).unwrap();
        assert_eq!(m.board.read8(mask + 8), 0xfd);
        assert_eq!(m.board.read8(mask), 0x25);
        assert!(m.board.irq_line());
    }

    #[test]
    fn the_probe_finds_the_lane_order_of_a_synthetic_program() {
        let (m, truth) = synthetic_board();
        assert_eq!(m.layout(), truth);
        assert!(m.debug_report().contains("program layout"));
        assert_eq!(m.scores[0].1, (PROBE_STEPS, 204));
        assert!(m.scores[1].1 < m.scores[0].1, "the right layout wins clearly");
    }

    #[test]
    fn sound_checkpoint_preserves_both_serial_stages_and_the_next_edge() {
        let (mut m, _) = synthetic_board();
        let port = m.board.eeprom_base + 0x40000;
        m.board.write8(port + 4, 0x4e);
        m.board.write8(port + 4, 0x37);
        m.board.write8(port, 0x90);
        m.board.advance_serial(m.board.serial_ready);
        m.board.write8(port, 0x40);
        let at = m.board.serial_ready;
        let saved = m.save_state();
        m.board.advance_serial(at);
        let expected = m.board.sound_tx.save();
        m.board.write8(port + 4, 0x40);
        m.load_state(&saved).unwrap();
        assert_eq!(m.board.serial_ready, at);
        assert_eq!(m.board.read8(port + 4), 0x80);
        m.board.advance_serial(at);
        assert_eq!(m.board.sound_tx.save(), expected);
        assert_eq!(m.board.read8(port + 4), 0x81);
    }

    #[test]
    /// Daytona USA 2 PE reads the interrupt status twice in its frame
    /// handler. Only the serial chip's own status read ends the request.
    fn later_bridge_keeps_the_transmit_request_until_the_serial_status_is_read() {
        let mut b = Board::new(vec![0; 8 << 20]);
        b.write8(0xfe100014, 0x40);
        b.write8(0xfe080004, 0x4e);
        b.write8(0xfe080004, 0x37);
        b.advance_serial(b.serial_ready);
        assert!(b.irq_line());
        assert_eq!(b.read8(0xfe100018), 0x40);
        assert_eq!(b.read8(0xfe100018), 0x40);
        assert!(b.irq_line());
        assert_eq!(b.read8(0xfe080004), 0x85);
        assert!(!b.irq_line());
        b.write8(0xfe080000, 0x90);
        b.advance_serial(b.serial_ready);
        assert!(b.irq_line());
        assert_eq!(b.read8(0xfe080004), 0x81);
        b.advance_serial(b.serial_ready);
        assert!(!b.irq_line());
    }

    #[test]
    fn sound_control_is_not_midi_and_ready_irq_tracks_the_holding_register() {
        let mut b = Board::new(vec![0; 2 << 20]);
        b.advance_serial(87);
        for byte in [0, 0, 0, 0x40, 0x4e, 0x37] {
            b.write8(0xf0080004, byte);
        }
        assert_eq!(b.read8(0xf0100018), 0);
        b.advance_serial(87 + CPU_HZ / 31_250);
        assert_eq!(b.serial_ready, u64::MAX);
        assert_eq!(b.read8(0xf0100018), 0x40);
        b.write8(0xf0100014, 0x40);
        assert!(b.irq_line());
        assert_eq!(b.read8(0xf0100018), 0x40);
        assert!(b.irq_line());
        b.write8(0xf0080000, 0x90);
        assert!(!b.irq_line());
        let start = 87 + 2 * (CPU_HZ / 31_250);
        b.advance_serial(start - 1);
        assert_eq!(b.read8(0xf0100018), 0);
        b.advance_serial(start);
        assert_eq!(b.read8(0xf0100018), 0x40);
        b.write8(0xf0080000, 0x30);
        b.advance_serial(start + CPU_HZ / 3125 - 1);
        assert_eq!(b.irq.status, 0);
        b.advance_serial(start + CPU_HZ / 3125);
        assert_eq!(b.read8(0xf0100018), 0x40);
        b.advance_serial(100_000);
        assert_eq!(b.read8(0xf0080004), 0x85);
        assert!(b.irq_line());
        b.write8(0xf0080004, 6);
        assert!(!b.irq_line());
    }

    #[test]
    fn step_one_fixed_window_and_backup_are_independent_of_bank() {
        let mut b = Board::new(vec![0x46; 2 << 20]);
        b.data = vec![0x21; 16 << 20];
        b.data[8 << 20] = 0x65;
        assert_eq!(b.read8(0xff00_0000), 0x65);
        b.write8(0xf010_0008, 0xff);
        assert_eq!(b.read8(0xff00_0000), 0x21);
        b.write8(0xf010_0008, 0xfe);
        b.write8(0xf004_0014, 0);
        assert_eq!(b.read8(0xff00_0000), 0x65);
        assert_eq!(b.read8(0xff80_0000), 0x21);
        assert_eq!(b.read8(0xffdf_ffff), 0x21);
        assert_eq!(b.read8(0xffe0_0000), 0x46);
        assert_eq!(b.read8(0xfff0_0100), 0x46);
        b.write32(0xf00c_0000, 0x1234_5678);
        b.write32(0xf00d_fffc, 0xfedc_ba98);
        assert_eq!(b.read32(0xf00c_0000), 0x1234_5678);
        assert_eq!(b.read32(0xf00d_fffc), 0xfedc_ba98);
    }

    #[test]
    fn unmapped_accesses_are_recorded_by_block() {
        let mut b = Board::new(vec![0; 1 << 20]);
        b.pc = 0xFFF0_0104;
        b.write32(0xF000_0010, 5);
        b.read32(0xF000_0020);
        let t = b.touched[&0xF000_0000].clone();
        assert_eq!((t.reads, t.writes, t.last_value, t.first_pc), (1, 1, 5, 0xFFF0_0104));
    }

    /// Clocks the step 2.x JTAG port the way the program does (writes to
    /// the interrupt controller's +0x0C, TDO read at +0x10 between them).
    fn jtag_clock(b: &mut Board, tms: bool, tdi: bool) -> bool {
        let p = 0x80 | (tms as u8) << 2 | (tdi as u8) << 5;
        let base = b.irq.base;
        b.write8(base + 12, p);
        let out = b.read8(base + 16) != 0;
        b.write8(base + 12, p | 0x40);
        out
    }

    #[test]
    fn the_scan_chain_shows_the_same_ids_right_after_a_reset() {
        let mut b = Board::new(vec![0; 8 << 20]);
        for tms in [true, true, true, true, true, false, true, false, false] { jtag_clock(&mut b, tms, false); }
        let bits: Vec<bool> = (0..196).map(|i| jtag_clock(&mut b, i == 195, false)).collect();
        let word = |at: usize| bits[at..at + 32].iter().enumerate().fold(0u32, |v, (i, &x)| v | (x as u32) << i);
        assert_eq!([3, 35, 68, 100, 132, 164].map(word), scan_graphics_ids(Board::new(vec![0; 8 << 20])));
    }

    fn scan_graphics_ids(mut b: Board) -> [u32; 6] {
        for _ in 0..5 { jtag_clock(&mut b, true, false); }
        // Instruction 3 on every 5-bit device (46-bit scan, TDO end first:
        // three 4-bit BYPASS, two 5-bit, one 4-bit BYPASS, four 5-bit).
        for tms in [false, true, true, false, false] { jtag_clock(&mut b, tms, false); }
        let mut ir = Vec::new();
        for (len, code) in [(4, 0xF), (4, 0xF), (4, 0xF), (5, 3), (5, 3), (4, 0xF), (5, 3), (5, 3), (5, 3), (5, 3)] {
            ir.extend((0..len).map(|i| code >> i & 1 != 0));
        }
        let last = ir.len() - 1;
        for (i, &bit) in ir.iter().enumerate() { jtag_clock(&mut b, i == last, bit); }
        for tms in [true, false, true, false, false] { jtag_clock(&mut b, tms, false); } // UpdateIR, Idle, SelectDR, CaptureDR, ShiftDR
        let bits: Vec<bool> = (0..196).map(|i| jtag_clock(&mut b, i == 195, false)).collect();
        let word = |at: usize| bits[at..at + 32].iter().enumerate().fold(0u32, |v, (i, &x)| v | (x as u32) << i);
        // Bypass bits are 0; then Mars x2, bypass, Earth, Venus, Mercury, Jupiter.
        assert!(!bits[0] && !bits[1] && !bits[2]);
        assert!(!bits[67]);
        [word(3), word(35), word(68), word(100), word(132), word(164)]
    }

    #[test]
    fn checkpoint_restores_the_next_video_scan_bit() {
        let (mut m, _) = synthetic_board();
        for tms in [true, true, true, true, true, false, true, false, false] {
            jtag_clock(&mut m.board, tms, false);
        }
        for _ in 0..17 { jtag_clock(&mut m.board, false, false); }
        let mut state = m.save_state();
        let mut port = Vec::new();
        m.board.jtag.save(&mut port);
        let shift = |b: &mut Board| (0..64).map(|_| jtag_clock(b, false, true)).collect::<Vec<_>>();
        let expected = shift(&mut m.board);
        assert!(expected.contains(&true) && expected.contains(&false));
        m.load_state(&state).unwrap();
        assert_eq!(shift(&mut m.board), expected);

        // A pre-TAP checkpoint loaded in a running session must not
        // continue shifting data left in the live controller.
        let header = m.cpu.save_state().len() + 8 + RAM_SIZE + VRAM_SIZE + BACKUP_SIZE;
        assert!(state.ends_with(&port));
        state.truncate(state.len() - port.len());
        assert!(m.load_state(&state).is_err());
        state[header..header + 4].copy_from_slice(b"IO10");
        m.load_state(&state).unwrap();
        assert_eq!(shift(&mut m.board), vec![false; 64]);
    }

    #[test]
    fn step2_jtag_chain_answers_the_measured_asic_ids() {
        assert_eq!(scan_graphics_ids(Board::new(vec![0; 8 << 20])),
            [0x316C_6057, 0x316C_6057, 0x416C_5057, 0x316C_4057, 0x416C_3057, 0x416C_7057]);
    }

    #[test]
    fn driving_board_revision_needs_both_controllers() {
        let extra = [("motor.BIN".into(), vec![0; 65536]), ("sound.2".into(), vec![0; 131072])];
        assert!(!step15_driving_board(&extra[..1]));
        assert!(!step15_driving_board(&extra[1..]));
        assert!(step15_driving_board(&extra));
        let mut b = Board::new(vec![0; 2 << 20]);
        b.jtag = jtag_chain(Bridge::Mpc105, true);
        assert_eq!(scan_graphics_ids(b),
            [0x216C_6057, 0x216C_6057, 0x316C_5057, 0x216C_4057, 0x316C_3057, 0x316C_7057]);
    }

    #[test]
    fn step2_pci_slots_hold_the_sega_devices() {
        // 2 MiB program chips: the step 2.x board.
        let mut chips: [Vec<u8>; 4] = Default::default();
        for c in &mut chips { *c = vec![0; 2 << 20]; }
        let m = Model3::new(RomSet { program: chips, extra: vec![] }).unwrap();
        let ids: Vec<(u32, u16, u16)> = m.board.pci.devices.iter()
            .map(|(d, c)| (*d, u16::from_le_bytes([c.bytes[0], c.bytes[1]]), u16::from_le_bytes([c.bytes[2], c.bytes[3]])))
            .collect();
        assert!(ids.contains(&(16, 0x11DB, 0x1827)) && ids.contains(&(13, 0x11DB, 0x1786)));
    }

    #[test]
    fn cabinet_eeprom_reads_use_d5_only_while_selected() {
        let mut b = Board::new(vec![0; 8 << 20]);
        b.ports[2] = 0xef;
        b.eeprom.words[11] = 0xa529;
        assert_eq!(b.read8(0xfe04_0004), 0xef);
        for i in (0..9).rev() {
            let data = 0x40 | ((((0x180u16 | 11) >> i) & 1) as u8) << 5;
            b.write8(0xfe04_0000, data);
            b.write8(0xfe04_0000, data | 0x80);
        }
        let mut word = 0u16;
        for _ in 0..16 {
            b.write8(0xfe04_0000, 0x40);
            b.write8(0xfe04_0000, 0xc0);
            let switches = b.read8(0xfe04_0004);
            assert_eq!(switches & !0x20, 0xcf);
            word = (word << 1) | u16::from((switches >> 5) & 1);
        }
        assert_eq!(word, 0xa529);
        b.write8(0xfe04_0000, 0);
        assert_eq!(b.read8(0xfe04_0004), 0xef);
    }

    #[test]
    fn step_two_rom_lines_feed_both_cpu_and_dma() {
        let mut b = Board::new(vec![0; 8 << 20]);
        b.win_mode = 0;
        b.data = vec![0; 64 << 20];
        for (i, bank) in b.data.chunks_exact_mut(8 << 20).enumerate() {
            bank[0] = i as u8;
            bank[0x400000..0x400004].copy_from_slice(&[0x12, i as u8, 0x34, 0x56]);
        }
        let line1 = [0xff, 0xfe, 0xfb, 0xfa, 0xfd, 0xfc, 0xf9, 0xf8];
        let line3 = [0xff, 0xfe, 0xfb, 0xfa, 0xf7, 0xf6, 0xf3, 0xf2];
        // Lines 1 and 2 both select the second half of 32 MiB: Star Wars
        // Trilogy uses line 1, Daytona USA 2 line 2.
        let bank1 = [0, 1, 2, 3, 2, 3, 2, 3];
        for (i, select) in bank1.into_iter().zip(line1).chain(line3.into_iter().enumerate()) {
            b.write8(0xfe10_0008, select);
            assert_eq!(b.read8(0xfe10_0008), select, "reads back");
            b.write8(0xfe04_0014, 0);
            assert_eq!(b.read8(0xff00_0000), i as u8);
            let expected = 0x1200_3456 | ((i as u32) << 16);
            assert_eq!(b.read32(0xff40_0000), expected);
            b.write32(0xc200_0000, 0xff40_0000u32.swap_bytes());
            b.write32(0xc200_0004, 0x2000u32.swap_bytes());
            b.write32(0xc200_0008, 1u32.swap_bytes());
            assert_eq!(b.read32(0x2000), expected);
        }
    }

    /// Star Wars Trilogy re-reads the status for each source it tests, so
    /// a 2D chip interrupt must survive status reads; it is cleared by the
    /// acknowledge register and gated by the enable register.
    #[test]
    fn video_interrupts_survive_status_reads_until_acknowledged() {
        let mut b = Board::new(vec![0; 8 << 20]);
        b.irq.mask = 0xFF;
        b.video_irq_pending = 0x03;
        assert_eq!(b.read8(0xFE10_0018) & 3, 3);
        assert_eq!(b.read8(0xFE10_0018) & 3, 3, "still pending after a read");
        assert!(b.irq_line());
        b.write32(0xF118_0010, 0x0200_0000);
        assert_eq!(b.read8(0xFE10_0018) & 3, 1, "bit 1 acknowledged");
        b.write32(0xF118_000C, 0x0200_0000);
        assert_eq!(b.read8(0xFE10_0018) & 3, 0, "bit 0 not enabled");
        assert!(!b.irq_line());
        // The interrupt controller's +0x14 reads back what was written.
        b.write8(0xFE10_0014, 0x2F);
        assert_eq!(b.read8(0xFE10_0014), 0x2F);
    }

    #[test]
    fn frame_interrupt_starts_once_the_video_timing_is_programmed() {
        let mut chips: [Vec<u8>; 4] = Default::default();
        for c in &mut chips { *c = vec![0; 2 << 20]; }
        let mut m = Model3::new(RomSet { program: chips, extra: vec![] }).unwrap();
        m.run_frame().unwrap();
        assert_eq!(m.board.video_irq_pending & 2, 0, "no frame interrupt before setup");
        m.board.write32(0xF118_0008, 0x4F01_0000);
        m.run_frame().unwrap();
        assert_eq!(m.board.video_irq_pending & 2, 2);
    }
    #[test]
    fn dma_copies_reports_done_and_never_writes_its_own_registers() {
        let mut b = Board::new(vec![0; 8 << 20]);
        b.dma_done = 1;
        for i in 0..4u32 { b.write32(0x1000 + 4 * i, 0xA0 + i); }
        // Registers are little-endian: the program stores byte-reversed.
        b.write32(0xC200_0000, 0x1000u32.swap_bytes());
        b.write32(0xC200_0004, 0x2000u32.swap_bytes());
        b.write32(0xC200_0008, 4u32.swap_bytes());
        assert_eq!((0..4).map(|i| b.read32(0x2000 + 4 * i)).collect::<Vec<_>>(), [0xA0, 0xA1, 0xA2, 0xA3]);
        let at = b.dma_at;
        b.irq.mask = b.dma_irq;
        b.advance_serial(at - 1);
        b.write8(0xC200_000D, 0xFF);
        assert_eq!(b.read8(0xC200_000C), 0x80);
        assert!(!b.irq_line());
        b.advance_serial(at);
        assert_eq!(b.read8(0xC200_000C) & 1, 1, "done");
        assert!(b.irq_line());
        assert_eq!(b.read8(0xFE10_0018), b.dma_irq);
        assert!(!b.irq_line(), "a pulse, gone once it was seen");
        b.write8(0xC200_000D, 0xFF);
        assert_eq!(b.read8(0xC200_000C) & 1, 0, "write one to clear");
        // A transfer aimed at the controller itself must not start another.
        b.write32(0xC200_0004, 0xC200_0000u32.swap_bytes());
        b.write32(0xC200_0008, 4u32.swap_bytes());
        assert_eq!(b.dma_count, 2);
        // Control bit 7: words arrive byte-swapped.
        b.write8(0xC200_000E, 0x80);
        b.write32(0xC200_0004, 0x2000u32.swap_bytes());
        b.write32(0xC200_0008, 1u32.swap_bytes());
        assert_eq!(b.read32(0x2000), 0xA000_0000);
    }
}
