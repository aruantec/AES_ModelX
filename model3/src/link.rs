//! Model 3 driving-cabinet communication processor.
//!
//! The host uploads the 68000 program on the upper two byte lanes of each
//! 32-bit access, low byte first. The same wiring connects the command
//! mailbox at host offset 0x10110 to the coprocessor at 0xc0088.
//! No external link partner or packet forwarding is emulated.
use aruan_m68k::{Bus, M68000};
use std::collections::{BTreeMap, VecDeque};

const SIZE: usize = 65536;
const REQUEST: usize = 0x88;
const RESET: usize = 0xc0;
/// The host's mailbox word (register 0x88 on the coprocessor port page).
const MAILBOX: usize = SIZE + 0x110;
/// Measurement: how many early 68000 bus events and host events are kept.
const EVENTS: usize = 1024;
const HOST_EVENTS: usize = 256;

pub struct Link {
    cpu: M68000,
    bus: Memory,
    running: bool,
    budget: i32,
    through: u64,
    /// Measurement: 68000 instructions, accepted interrupts, the host
    /// writes that changed the mailbox or the reset line, host shared-RAM
    /// access counts by 256-byte block (reads, writes) and the last value
    /// the host read at each offset, to report only changes.
    steps: u64,
    irqs: u32,
    host: Vec<String>,
    last_read: BTreeMap<usize, u64>,
    shared_host: BTreeMap<u32, [u32; 2]>,
    /// Measurement (M3_LINK_LOG or M3_LINK_FROM set): collect the report
    /// data at all; M3_LINK_FROM also ignores everything before that tick.
    measure: bool,
    from: u64,
    /// Measurement: 68000 steps by PC in the measured window, and how many
    /// times the host has read the mailbox word (quoted in host events).
    hot: BTreeMap<u32, u64>,
    polls: u64,
    /// Measurement: the first and last host shared-RAM writes in the window.
    sw_first: Vec<(u64, usize, u8, u64)>,
    sw_last: VecDeque<(u64, usize, u8, u64)>,
    /// The cabinet program's frame service runs on interrupts 4 and 5.
    /// Raised once per refresh (160,000 ticks at the provisional 9.6 MHz
    /// communication clock, the same grid the host frame loop uses) the
    /// program leaves its parked poll of RAM 0x0608, services the port chip
    /// and advances the host mailbox counter once per frame. The host then
    /// stops resetting the board and reports the link status: on Daytona
    /// USA 2 PE a single MASTER cabinet shows NO CARRIER by frame 400
    /// instead of CANCELLED and a restart. Which hardware line drives each
    /// level is not identified in the available documentation, so the
    /// levels and the period stay provisional; M3_LINK_TICK overrides the
    /// levels ("0" disables the source) and M3_LINK_TICK_PERIOD the period.
    tick_mask: u8,
    tick_pending: u8,
    tick_period: u64,
    tick_from: u64,
    tick_frame: u64,
}

/// Interrupt levels 4 and 5: the cabinet program's per-frame service.
const FRAME_IRQ_LEVELS: u8 = 1 << 4 | 1 << 5;
struct Memory {
    ram: Vec<u8>,
    shared: Vec<u8>,
    ports: Vec<u8>,
    page: u8,
    done: bool,
    /// Measurement: the 68000's PC and board time during the current step.
    /// `away` counts accesses outside RAM, the page register, shared memory
    /// and the port page by address; `port` counts port-page accesses by
    /// offset (reads, writes, last value); `shared` counts shared-RAM
    /// accesses by page and 256-byte block; `events` keeps the first of
    /// the port, page and away accesses.
    pc: u32,
    tick: u64,
    measure: bool,
    from: u64,
    away: BTreeMap<u32, [u32; 2]>,
    port: BTreeMap<u32, [u32; 3]>,
    shared_map: BTreeMap<u32, [u32; 2]>,
    events: Vec<(u64, u32, bool, u32, u8)>,
}
impl Memory {
    fn event(&mut self, write: bool, addr: u32, value: u8) {
        if self.measure && self.tick >= self.from && self.events.len() < EVENTS {
            self.events.push((self.tick, self.pc, write, addr, value));
        }
    }
    fn shared_at(&mut self, offset: usize, write: bool) {
        if !self.measure || self.tick < self.from {
            return;
        }
        let key = u32::from(self.page) << 8 | ((offset & 0xffff) >> 8) as u32;
        self.shared_map.entry(key).or_insert([0; 2])[usize::from(write)] += 1;
    }
    fn touched(&mut self, write: bool, addr: u32, value: u8) {
        if !self.measure {
            return;
        }
        let e = self.port.entry(addr).or_insert([0; 3]);
        e[usize::from(write)] += 1;
        e[2] = u32::from(value);
        self.event(write, 0x0c_0000 | addr, value);
    }
    fn outside(&mut self, write: bool, addr: u32, value: u8) {
        if !self.measure {
            return;
        }
        let e = self.away.entry(addr).or_insert([0; 2]);
        e[usize::from(write)] += 1;
        self.event(write, addr, value);
    }
}
impl Bus for Memory {
    fn read8(&mut self, a: u32) -> u8 {
        let m = a & 0xff_ffff;
        match m {
            0..=0xffff => {
                let v = self.ram[m as usize];
                self.event(false, m, v);
                v
            }
            0x040001 => self.page,
            0x080000..=0x08ffff => {
                let o = m as usize & 0xffff;
                self.shared_at(o, false);
                self.shared[self.page as usize * SIZE + o]
            }
            0x0c0000..=0x0cffff => {
                let i = m as usize & 0xffff;
                let v = self.ports[i];
                self.touched(false, i as u32, v);
                v
            }
            _ => {
                self.outside(false, m, 0xff);
                0xff
            }
        }
    }
    fn write8(&mut self, a: u32, v: u8) {
        let m = a & 0xff_ffff;
        match m {
            0..=0xffff => {
                self.ram[m as usize] = v;
                self.event(true, m, v);
            }
            0x040001 => {
                self.page = v & 1;
                self.event(true, m, self.page);
            }
            0x080000..=0x08ffff => {
                let o = m as usize & 0xffff;
                self.shared_at(o, true);
                self.shared[self.page as usize * SIZE + o] = v;
            }
            // The cabinet program clears request bit 15 after it finishes
            // each command. Latch completion until acknowledged by the host.
            0x0c0088 => {
                self.done |= self.ports[REQUEST] & !v & 0x80 != 0;
                self.ports[REQUEST] = v;
                self.touched(true, REQUEST as u32, v);
            }
            0x0c0000..=0x0cffff => {
                let i = m as usize & 0xffff;
                self.ports[i] = v;
                self.touched(true, i as u32, v);
            }
            _ => self.outside(true, m, v),
        }
    }
    fn read16(&mut self, a: u32) -> u16 {
        u16::from_be_bytes([self.read8(a), self.read8(a.wrapping_add(1))])
    }
    fn write16(&mut self, a: u32, v: u16) {
        self.write8(a, (v >> 8) as u8);
        self.write8(a.wrapping_add(1), v as u8);
    }
}
impl Default for Link {
    fn default() -> Self {
        let measure = std::env::var_os("M3_LINK_FROM").is_some() || std::env::var_os("M3_LINK_LOG").is_some();
        let from = std::env::var("M3_LINK_FROM").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
        Self {
            cpu: M68000::new(),
            bus: Memory {
                ram: vec![0; SIZE],
                shared: vec![0; SIZE * 2],
                ports: vec![0; SIZE],
                page: 0,
                done: false,
                pc: 0,
                tick: 0,
                measure,
                from,
                away: BTreeMap::new(),
                port: BTreeMap::new(),
                shared_map: BTreeMap::new(),
                events: Vec::new(),
            },
            running: false,
            budget: 0,
            through: 0,
            steps: 0,
            irqs: 0,
            host: Vec::new(),
            last_read: BTreeMap::new(),
            shared_host: BTreeMap::new(),
            measure,
            from,
            hot: BTreeMap::new(),
            polls: 0,
            sw_first: Vec::new(),
            sw_last: VecDeque::new(),
            tick_mask: std::env::var("M3_LINK_TICK").map(|v| {
                v.split(',')
                    .filter_map(|x| x.trim().parse::<u8>().ok())
                    .filter(|l| (1..7).contains(l))
                    .fold(0u8, |m, l| m | (1u8 << l))
            }).unwrap_or(FRAME_IRQ_LEVELS),
            tick_pending: 0,
            tick_period: std::env::var("M3_LINK_TICK_PERIOD").ok().and_then(|v| v.parse().ok()).filter(|&p: &u64| p > 0).unwrap_or(160_000),
            tick_frame: u64::MAX,
            tick_from: std::env::var("M3_LINK_TICK_FROM").ok().and_then(|v| v.parse().ok()).unwrap_or(0),
        }
    }
}
impl Link {
    pub fn offset(a: u32, n: usize) -> Option<usize> {
        let off = a.wrapping_sub(0xc0000000) as usize;
        (off < 3 * SIZE && off + n <= 3 * SIZE).then_some(off)
    }
    fn lane(off: usize) -> usize {
        ((off & 0xfffc) >> 1) + ((off ^ 1) & 1)
    }
    pub fn read(&mut self, off: usize, n: usize) -> u64 {
        if self.measure && self.through >= self.from {
            if off == MAILBOX {
                self.polls += 1;
            }
            for o in off..off + n {
                if o / SIZE == 0 {
                    self.shared_host.entry((o >> 8) as u32).or_insert([0; 2])[0] += 1;
                }
            }
        }
        let value = (off..off + n).fold(0, |v, o| {
            let i = Self::lane(o);
            let b = match o / SIZE {
                0 => self.bus.shared[o ^ 3],
                1 if o == SIZE => u8::from(self.bus.done),
                1 if o < SIZE + 4 => 0,
                _ if o & 2 != 0 => 0,
                1 => self.bus.ports[i],
                _ => self.bus.ram[i],
            };
            v << 8 | u64::from(b)
        });
        // A polling loop reads one value many times: record only changes,
        // and only the port and CPU-RAM pages (shared-memory pattern tests
        // alternate two values at every word).
        if self.measure
            && off / SIZE != 0
            && self.through >= self.from
            && self.last_read.insert(off, value) != Some(value)
            && self.host.len() < HOST_EVENTS
        {
            self.host.push(format!("{} read {off:05X}={value:X}", self.through));
        }
        value
    }
    pub fn write(&mut self, off: usize, n: usize, v: u64) {
        let previous = self.bus.ports[REQUEST];
        let previous_word = u16::from(previous) << 8 | u16::from(self.bus.ports[REQUEST + 1]);
        if self.measure && self.through >= self.from && off / SIZE == 0 {
            let e = (self.through, off, n as u8, v);
            if self.sw_first.len() < 32 {
                self.sw_first.push(e);
            }
            if self.sw_last.len() == 32 {
                self.sw_last.pop_front();
            }
            self.sw_last.push_back(e);
        }
        for (o, &b) in (off..off + n).zip(&v.to_be_bytes()[8 - n..]) {
            if self.measure && o / SIZE == 0 && self.through >= self.from {
                self.shared_host.entry((o >> 8) as u32).or_insert([0; 2])[1] += 1;
            }
            let i = Self::lane(o);
            match o / SIZE {
                0 => self.bus.shared[o ^ 3] = b,
                1 if o == SIZE => self.bus.done &= b & 1 != 0,
                1 if o < SIZE + 4 => (),
                _ if o & 2 != 0 => (),
                1 => self.bus.ports[i] = b,
                _ => self.bus.ram[i] = b,
            }
        }
        let word = u16::from(self.bus.ports[REQUEST]) << 8 | u16::from(self.bus.ports[REQUEST + 1]);
        if self.measure && self.through >= self.from && word != previous_word && self.host.len() < HOST_EVENTS {
            self.host
                .push(format!("{} mailbox {previous_word:04X}->{word:04X} polls {}", self.through, self.polls));
        }
        // A new command strobes the IRQ once. Repeating the word during
        // the RAM test must not restart that test on each timeslice.
        if self.running && !previous & self.bus.ports[REQUEST] & 0x80 != 0 {
            self.cpu.set_irq(2);
        }
        let release = self.bus.ports[RESET] & 1 != 0;
        if release != self.running {
            if self.measure && self.through >= self.from && self.host.len() < HOST_EVENTS {
                self.host.push(format!("{} reset {} polls {}", self.through, release, self.polls));
            }
            self.budget = 0;
            self.bus.done = false;
            self.bus.page = 0;
            self.running = release;
            self.cpu = M68000::new();
            if release {
                self.cpu.reset(&mut self.bus);
            }
        }
    }
    // The provisional 9.6 MHz clock gives 160,000 ticks per refresh.
    // Convert absolute time, so polling several times during a single
    // coprocessor instruction cannot introduce additional ticks.
    fn ticks(cycles: u64, hz: u64) -> u64 {
        (u128::from(cycles) * 9_600_000 / u128::from(hz)) as u64
    }

    pub fn rebase(&mut self, cycles: u64, hz: u64) {
        self.through = Self::ticks(cycles, hz);
    }

    pub fn sync(&mut self, cycles: u64, hz: u64) {
        let now = Self::ticks(cycles, hz);
        let elapsed = now.saturating_sub(self.through);
        self.through = now;
        if elapsed == 0 {
            return;
        }
        if !self.running || self.cpu.halted {
            return;
        }
        // The per-frame service interrupt (levels 4 and 5, see fields).
        if self.tick_mask != 0 && now >= self.tick_from {
            let frame = now / self.tick_period;
            if frame != self.tick_frame {
                self.tick_frame = frame;
                self.tick_pending |= self.tick_mask;
            }
        }
        // The host synchronizes on each exchange and at every frame
        // boundary. Charge instruction overshoot to the next exchange.
        self.budget += elapsed.min(160_001) as i32;
        self.bus.tick = self.through;
        while self.budget > 0 && !self.cpu.halted {
            if self.tick_pending != 0 && self.cpu.irq_level == 0 {
                let lvl = (7 - self.tick_pending.leading_zeros()) as u8;
                self.cpu.set_irq(lvl);
            }
            let accepted = self.cpu.irq_level > 0
                && self.cpu.irq_level.min(7) > ((self.cpu.sr >> 8) & 7) as u8;
            self.bus.pc = self.cpu.pc;
            if self.measure && self.through >= self.from {
                *self.hot.entry(self.cpu.pc).or_insert(0) += 1;
            }
            self.budget -= self.cpu.step(&mut self.bus).max(1) as i32;
            self.steps += 1;
            if accepted {
                self.tick_pending &= !(1 << self.cpu.irq_level);
                self.cpu.set_irq(0);
                self.irqs += 1;
            }
        }
    }
    pub fn save(&self) -> Vec<u8> {
        let mut w = aruan_snap::Writer::new();
        w.i32(self.budget);
        w.u8(self.bus.page);
        w.bool(self.bus.done);
        self.cpu.save(&mut w);
        for bytes in [&self.bus.ram, &self.bus.ports, &self.bus.shared] {
            w.buf.extend_from_slice(bytes);
        }
        w.buf
    }
    pub fn restore(bytes: &[u8]) -> Result<Self, String> {
        let mut obj = Self::default();
        let header = bytes
            .len()
            .checked_sub(4 * SIZE)
            .ok_or("Truncated link RAM")?;
        let (fields, mem) = bytes.split_at(header);
        let mut r = aruan_snap::Reader::new(fields);
        obj.budget = r.i32()?;
        obj.bus.page = r.u8()?;
        obj.bus.done = r.bool()?;
        obj.cpu.load(&mut r)?;
        if r.remaining() != 0 || obj.bus.page > 1 || !(-4096..=160_000).contains(&obj.budget) {
            return Err("Invalid link state".into());
        }
        obj.bus.ram.copy_from_slice(&mem[..SIZE]);
        obj.bus.ports.copy_from_slice(&mem[SIZE..2 * SIZE]);
        obj.bus.shared.copy_from_slice(&mem[2 * SIZE..]);
        obj.running = obj.bus.ports[RESET] & 1 != 0;
        Ok(obj)
    }
    /// Measurement: the host's mailbox and reset writes and the 68000's
    /// port, page-register and outside accesses. Not part of the state.
    pub fn report(&self) -> String {
        let mut s = format!(
            "Link board: running {}, 68000 pc {:06X} sr {:04X} halted {} stopped {} irq {}, steps {}, irqs {}, budget {}, ticks {}, page {}, done {}\n",
            self.running,
            self.cpu.pc,
            self.cpu.sr,
            self.cpu.halted,
            self.cpu.stopped,
            self.cpu.irq_level,
            self.steps,
            self.irqs,
            self.budget,
            self.through,
            self.bus.page,
            self.bus.done
        );
        if !self.measure {
            return s;
        }
        let mut hot: Vec<_> = self.hot.iter().collect();
        hot.sort_by(|a, b| b.1.cmp(a.1));
        s += "  68000 hot pcs:";
        for (pc, n) in hot.iter().take(12) {
            s += &format!(" {pc:06X}x{n}");
        }
        s += "\n  host mailbox/reset events:";
        for h in &self.host {
            s += &format!(" [{h}]");
        }
        s += "\n  68000 port accesses (offset: reads/writes/last value):";
        for (a, c) in &self.bus.port {
            s += &format!(" {a:04X}:{}/{}/{:02X}", c[0], c[1], c[2]);
        }
        s += "\n  68000 accesses outside RAM/shared/ports (offset: reads/writes):";
        for (a, c) in &self.bus.away {
            s += &format!(" {a:06X}:{}/{}", c[0], c[1]);
        }
        s += "\n  shared RAM 68000 accesses (bank:offset reads/writes):";
        for (k, c) in &self.bus.shared_map {
            s += &format!(" {}:{:04X}/{}/{}", k >> 8, (k & 0xFF) << 8, c[0], c[1]);
        }
        s += "\n  shared RAM host accesses (offset reads/writes):";
        for (k, c) in &self.shared_host {
            s += &format!(" {:04X}/{}/{}", k << 8, c[0], c[1]);
        }
        s += "\n  host shared writes first (tick offset n=value):";
        for (t, o, n, v) in &self.sw_first {
            s += &format!(" {t} {o:04X} {n}={v:X}");
        }
        s += "\n  host shared writes last (tick offset n=value):";
        for (t, o, n, v) in &self.sw_last {
            s += &format!(" {t} {o:04X} {n}={v:X}");
        }
        s += "\n  68000 first bus events (tick pc:address r/w value):";
        for (t, pc, w, a, v) in &self.bus.events {
            s += &format!(" {t}:{pc:06X}:{a:06X}{}{v:02X}", if *w { 'w' } else { 'r' });
        }
        s += "\n  shared RAM in use (bank, 256-byte blocks):";
        for bank in 0..2 {
            let base = bank * SIZE;
            let blocks: Vec<usize> = (0..256)
                .filter(|b| self.bus.shared[base + b * 256..base + b * 256 + 256].iter().any(|&x| x != 0))
                .collect();
            s += &format!(" bank {bank}: {blocks:?}");
            for b in blocks.iter().take(4) {
                let at = base + b * 256;
                for (i, row) in self.bus.shared[at..at + 256].chunks(16).enumerate() {
                    if row.iter().any(|&x| x != 0) {
                        s += &format!("\n    {:04X}:", b * 256 + i * 16);
                        for x in row {
                            s += &format!("{x:02X}");
                        }
                    }
                }
            }
        }
        s += "\n";
        s
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn only_a_completed_request_sets_status() {
        let mut link = Link::default();
        link.write(0x10110, 4, 0xb0_0000);
        assert_eq!(link.read(0x10000, 4), 0);
        link.bus.write16(0xc0088, 0);
        assert_eq!(link.read(0x10000, 4), 0x0100_0000);
        link.write(0x10000, 4, 0xfeff_ffff);
        link.bus.write16(0xc0088, 0);
        assert_eq!(link.read(0x10000, 4), 0);
        link.write(0, 4, 0x1234_5678);
        assert_eq!(link.bus.read16(0x80000), 0x7856);
        link.bus.write16(0x40000, 1);
        link.bus.write16(0x80000, 0xabcd);
        assert_eq!(link.read(0, 4), 0x1234_5678);
        let mut saved = Link::restore(&link.save()).unwrap();
        assert_eq!(saved.bus.read16(0x80000), 0xabcd);
    }
    #[test]
    fn polling_does_not_change_cabinet_execution_or_replay_elapsed_time() {
        let mut link = Link::default();
        let hz = 165_000_000;
        // A held reset must not bank any execution credit.
        link.sync(hz, hz);
        link.write(0x20004, 4, 0x00fe_0000);
        link.write(0x2000c, 4, 0x0001_0000);
        link.write(0x20200, 4, 0xfe60_0000);
        link.write(0x10180, 4, 0xffff_ffff);
        let start = link.save();
        link.sync(hz + 1, hz);
        assert_eq!(link.save(), start);
        let mut single = Link::restore(&start).unwrap();
        single.rebase(hz, hz);
        for dt in (1..=16_500).step_by(13) {
            link.sync(hz + dt, hz);
        }
        single.sync(hz + 16_500, hz);
        link.sync(hz + 16_500, hz);
        assert_eq!(link.save(), single.save());
        assert_eq!(link.through, 9_600_960);
    }

    #[test]
    fn upload_and_reset_use_upper_halfwords() {
        let mut link = Link::default();
        // Synthetic stack and reset vectors, then an idle branch at 0x100.
        link.write(0x20004, 4, 0x00fe_0000);
        link.write(0x2000c, 4, 0x0001_0000);
        link.write(0x20200, 4, 0xfe60_a55a);
        assert_eq!(link.bus.read16(0x100), 0x60fe);
        assert_eq!(link.read(0x20200, 4), 0xfe60_0000);
        link.write(0x10180, 4, 0xffff_ffff);
        assert_eq!(link.cpu.pc, 0x100);
        link.sync(2_750_000, 165_000_000);
        assert_eq!(link.cpu.pc, 0x100);
        link.write(0x10110, 4, 0xb0_0000);
        assert_eq!(link.bus.read16(0xc0088), 0xb000);
        assert_eq!(link.cpu.irq_level, 2);
        // A masked request survives a checkpoint. Once accepted, another
        // host write of that same request must not assert the line again.
        assert_eq!(Link::restore(&link.save()).unwrap().cpu.irq_level, 2);
        link.cpu.set_irq(0);
        link.write(0x10110, 4, 0xb0_0000);
        assert_eq!(link.cpu.irq_level, 0);
        link.bus.write16(0xc0088, 0x3210);
        assert_eq!(link.read(0x10110, 4), 0x1032_0000);
        link.write(0, 4, 0x0123_4567);
        let saved = link.save();
        let restored = Link::restore(&saved).unwrap();
        assert_eq!(restored.save(), saved);
        assert!(restored.running);
        assert!(Link::restore(&saved[..saved.len() - 1]).is_err());
        link.write(0x10180, 4, 0);
        assert!(!link.running);
        assert_eq!(link.read(0, 4), 0x0123_4567);
        assert_eq!(Link::offset(0xc002ffff, 2), None);
    }
    #[test]
    fn frame_service_interrupt_rises_once_per_refresh_grid() {
        // 165 MHz CPU at the provisional 9.6 MHz communication clock:
        // 160,000 ticks (one 60 Hz refresh) = 2,750,000 CPU cycles.
        let hz = 165_000_000;
        if std::env::var_os("M3_LINK_TICK").is_none() {
            assert_eq!(Link::default().tick_mask, FRAME_IRQ_LEVELS);
        }
        let mut link = Link::default();
        link.tick_mask = FRAME_IRQ_LEVELS;
        link.tick_period = 160_000;
        link.tick_from = 0;
        // Synthetic reset vectors and an idle branch at 0x100 (SR mask 7).
        link.write(0x20004, 4, 0x00fe_0000);
        link.write(0x2000c, 4, 0x0001_0000);
        link.write(0x20200, 4, 0xfe60_a55a);
        link.write(0x10180, 4, 0xffff_ffff);
        // Both levels become pending; the highest (5) is presented first.
        link.sync(825_000, hz);
        assert_eq!(link.tick_pending, FRAME_IRQ_LEVELS);
        assert_eq!(link.cpu.irq_level, 5);
        // Nothing more inside the same refresh.
        link.cpu.set_irq(0);
        link.tick_pending = 0;
        link.sync(1_031_250, hz);
        assert_eq!(link.cpu.irq_level, 0);
        // The next refresh raises them again.
        link.sync(2_750_000, hz);
        assert_eq!(link.tick_pending, FRAME_IRQ_LEVELS);
        assert_eq!(link.cpu.irq_level, 5);
        // With the source disabled nothing is raised.
        let mut off = Link::default();
        off.tick_mask = 0;
        off.write(0x20004, 4, 0x00fe_0000);
        off.write(0x2000c, 4, 0x0001_0000);
        off.write(0x20200, 4, 0xfe60_a55a);
        off.write(0x10180, 4, 0xffff_ffff);
        off.sync(2_750_000, hz);
        assert_eq!((off.cpu.irq_level, off.tick_pending), (0, 0));
    }
}
