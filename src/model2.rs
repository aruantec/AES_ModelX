use crate::{
    i960::{Bus, Cpu},
    media::{Board, Set, interleave},
};
#[cfg(feature = "sound")]
pub use aruanmodel_sound::Sound;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
mod geometry;
pub use geometry::TextureFilter;
mod math;
#[cfg(test)]
mod tests;

fn word(data: &[u8], off: usize) -> Option<u32> {
    Some(u32::from_le_bytes(
        data.get(off..off.checked_add(4)?)?.try_into().ok()?,
    ))
}
/// Check the processor's reset structures instead of relying on a game's filename.
fn reset_valid(data: &[u8]) -> bool {
    let Some(sat) = word(data, 0) else {
        return false;
    };
    let Some(prcb) = word(data, 4) else {
        return false;
    };
    let Some(ip) = word(data, 12) else {
        return false;
    };
    ip != 0
        && ip & 3 == 0
        && (ip as usize) < data.len()
        && prcb & 3 == 0
        && (prcb as usize + 28) <= data.len()
        && word(data, sat as usize + 136) == Some(sat)
}
pub fn program(set: &mut Set, revision: usize) -> Result<Vec<u8>, String> {
    if set.board != Some(Board::Model2) {
        return Err("Expected Model 2 ROM layout".into());
    }
    let group = set
        .programs()
        .get(revision)
        .cloned()
        .ok_or("Missing program pair")?;
    let a = set.read(group[0])?;
    let b = set.read(group[1])?;
    for (idx, pair) in [[a.as_slice(), b.as_slice()], [b.as_slice(), a.as_slice()]]
        .into_iter()
        .enumerate()
    {
        for swap in [false, true] {
            let mut image = interleave(&pair, swap)?;
            if reset_valid(&image) {
                if let Some(extra) = set.continuation(group[0])? {
                    let x = set.read(extra[idx])?;
                    let y = set.read(extra[1 - idx])?;
                    image.extend(interleave(&[&x, &y], swap)?);
                }
                return Ok(image);
            }
        }
    }
    Err("No valid reset image in this socket pair".into())
}
/// SCSP daughterboards use SD0, socket 31 or socket 30. A neighbouring
/// program pair can occupy 29/30, so require a valid sound CPU reset.
#[cfg(feature = "sound")]
pub fn sound_board(
    s: &mut Set,
    revision: usize,
) -> Result<Option<aruanmodel_sound::Sound>, String> {
    if s.board != Some(Board::Model2) {
        return Err("Expected Model 2 layout".into());
    }
    let first = s
        .programs()
        .get(revision)
        .ok_or("Missing program revision")?[0];
    let dir = s.chips[first].directory.clone();
    let socket = |name: &str| {
        let ext = name.rsplit_once('.')?.1;
        if let Some(n) = ext.strip_prefix("sd") {
            return n.parse::<u8>().ok().filter(|n| *n < 8);
        }
        ext.trim_start_matches("ic")
            .parse::<u8>()
            .ok()
            .filter(|n| *n >= 30)
    };
    let mut candidates = Vec::new();
    for (i, c) in s.chips.iter().enumerate() {
        if !c.directory.is_empty() && c.directory != dir {
            continue;
        }
        let Some(slot @ (0 | 30 | 31)) = socket(&c.name) else {
            continue;
        };
        if matches!(c.bytes, 0x20000 | 0x40000 | 0x80000) {
            candidates.push((c.directory != dir, slot == 30, i, slot));
        }
    }
    candidates.sort_unstable();
    for (_, _, i, slot) in candidates {
        let program = s.read(i)?;
        // Reset PC is big-endian on the 68k bus, ROM words are byte-swapped.
        let pc = u32::from_be_bytes([program[5], program[4], program[7], program[6]]);
        if pc & 1 != 0 || !(0x600000..0x680000).contains(&pc) {
            continue;
        }
        let mut samples = Vec::new();
        for n in slot + 1..=slot + 7 {
            let id = s
                .chips
                .iter()
                .enumerate()
                .filter(|(_, c)| {
                    (c.directory.is_empty() || c.directory == dir)
                        && socket(&c.name) == Some(n)
                        && c.name.starts_with("mp")
                        && matches!(c.bytes, 0x100000 | 0x200000 | 0x400000)
                })
                .min_by_key(|(_, c)| c.directory != dir)
                .map(|(id, _)| id);
            if let Some(id) = id {
                if samples.len() + s.chips[id].bytes as usize > 0x1000000 {
                    return Err("Sample ROM capacity exceeded".into());
                }
                samples.extend_from_slice(&s.read(id)?);
            }
        }
        return aruanmodel_sound::Sound::new(program, samples, true).map(Some);
    }
    Ok(None)
}
// Provisional board layout from observed bus transactions. The memory
// regions are kept distinct. Register side effects are implemented separately.
const RANGES: [(u32, usize); 20] = [
    (0x00200000, 0x100000),
    (0x00500000, 0x100000),
    (0x00600000, 0x40000),
    (0x00800000, 0x40000),
    (0x00880000, 0x8000),
    (0x00900000, 0x20000),
    (0x01000000, 0x100000),
    (0x01800000, 0x20000),
    (0x01d00000, 0x4000),
    (0x00e00000, 0x38),
    (0x12200000, 0x200000),
    (0x12600000, 0x200000),
    (0x12800000, 0x20000),
    (0x10000000, 4),
    (0x01a14000, 8),
    (0x01c00000, 0x80),
    (0x00f00000, 0x24210),
    (0x00f80000, 4),
    (0x00980000, 0x40),
    (0x01a12000, 0x2000),
];
#[derive(Serialize, Deserialize)]
pub struct Memory {
    #[serde(skip)]
    rom: Vec<u8>,
    #[serde(skip)]
    banks: [Vec<u8>; 4],
    #[serde(skip)]
    bank_stride: usize,
    blocks: [Vec<u8>; 20],
    irq_pending: u32,
    irq_enable: u32,
    delivered: u32,
    #[serde(skip)]
    pub irq_writes: Vec<(u32, u32)>,
    geometry: geometry::Geometry,
    arithmetic: math::Arithmetic,
    eeprom: crate::microwire::Microwire,
    serial: crate::serial::Serial,
    sound_tx: Vec<u8>,
    #[serde(skip)]
    pub diagnostic: bool,
    /// Pressed bits per cabinet switch bank, inverted on the I/O bus.
    pub switches: [u8; 4],
    /// Raw ADC channels. The motorcycle cabinet uses throttle, brake, steering.
    pub analog: [u8; 8],
    adc_channel: u8,
    presentation: u32,
    tx_clocks: u32,
    #[serde(skip)]
    pub accesses: BTreeMap<u32, (u64, u64)>,
}
fn locate(a: u32, n: usize) -> Option<(usize, std::ops::Range<usize>)> {
    // The texture and shade uploads appear at two pairs of chip-select
    // windows. Smaller sheets repeat their address lines across the window.
    let sheet = match a {
        0x11000000..=0x111fffff | 0x12000000..=0x121fffff => Some(10),
        0x11200000..=0x113fffff | 0x12400000..=0x125fffff => Some(11),
        0x11400000..=0x1141ffff => Some(12),
        _ => None,
    };
    if let Some(id) = sheet {
        let len = RANGES[id].1;
        let off = a as usize & (len - 1);
        return (off + n <= len).then_some((id, off..off + n));
    }
    let id = match a >> 16 {
        0x20..=0x2f => 0,
        0x50..=0x5f => 1,
        0x60..=0x63 => 2,
        0x80..=0x83 => 3,
        0x88 => 4,
        0x90..=0x91 => 5,
        0x100..=0x10f => 6,
        0x180..=0x181 => 7,
        0x1d0 => 8,
        0xe0 => 9,
        0x1220..=0x123f => 10,
        0x1260..=0x127f => 11,
        0x1280..=0x1281 => 12,
        0x1000 => 13,
        0x1a1 if a < 0x1a14000 => 19,
        0x1a1 => 14,
        0x1c0 => 15,
        0xf0 if a < 0xf00010 => 16,
        0xf8 => 17,
        0x98 => 18,
        _ => return auxiliary(a, n),
    };
    let (base, len) = RANGES[id];
    let off = a.checked_sub(base)? as usize;
    (off + n <= len).then_some((id, off..off + n))
}
#[cfg(test)]
#[test]
fn work_ram_select_and_auxiliary_word_are_bounded() {
    assert!(locate(0x00300000, 4).is_none());
    assert!(locate(0x003fffff, 2).is_none());
    assert_eq!(locate(0x10200000, 2), Some((16, 16..18)));
    assert!(locate(0x10200002, 2).is_none());
}

fn auxiliary(a: u32, n: usize) -> Option<(usize, std::ops::Range<usize>)> {
    // Disjoint board latches, packed in the control block. Interrupt
    // and serial data accesses have side effects and are handled first.
    for (start, len, offset) in [
        // Separate halfword register observed at reset on the 0x10 bus.
        (0x10200000, 2, 0x10),
        (0x00840000, 0x1000, 0x100),
        (0x008c0000, 0x1000, 0x1100),
        (0x01c80004, 0x10, 0x2100),
        (0x01ce0000, 0x10, 0x2110),
        (0x01181000, 0x1000, 0x2200),
        (0x01d80000, 0x20000, 0x3200),
        (0x01400000, 0x10, 0x23200),
        (0x01419000, 0x1000, 0x23210),
    ] {
        let delta = a.wrapping_sub(start) as usize;
        if delta + n <= len {
            let at = offset + delta;
            return Some((16, at..at + n));
        }
    }
    None
}
fn trace_addr(a: u32) -> u32 {
    match a {
        0xe00000..=0xffffff
        | 0x1c00000..=0x1c00fff
        | 0x1c80000..=0x1c80fff
        | 0x980000..=0x980fff => a,
        _ => a & !0xfff,
    }
}
impl Memory {
    fn bank_data(&self, addr: u32, n: usize) -> Option<&[u8]> {
        let a = (addr & !0x04000000).checked_sub(0x02000000)? as usize;
        // The large data board exposes texture uploads and track/animation
        // data in different chip-select orders. The small pair repeats in
        // the top 4 MiB of the second aperture.
        let bank_id = a / self.bank_stride;
        let id = if self.bank_stride == 0x800000
            && self.banks[3].len() == 0x100000
            && addr & 0x04000000 != 0
        {
            match a {
                0..0x800000 => 2,
                0xc00000..0x1000000 => 3,
                0x1000000..0x1800000 => 0,
                _ => bank_id,
            }
        } else {
            bank_id
        };
        let bank = self.banks.get(id)?;
        let off = a & bank.len().checked_sub(1)?;
        bank.get(off..off + n)
    }
    fn identity(&self) -> u32 {
        let mut h = crc32fast::Hasher::new();
        for region in std::iter::once(&self.rom).chain(&self.banks) {
            h.update(&(region.len() as u32).to_le_bytes());
            h.update(region);
        }
        h.update(&self.geometry.rom.digest.to_le_bytes());
        h.update(&self.arithmetic.digest.to_le_bytes());
        h.finalize()
    }
    pub fn geometry_stats(&self) -> (usize, usize, usize, usize) {
        self.geometry.stats()
    }
    pub fn math_stats(&self) -> (u32, u32) {
        (self.arithmetic.unknown, self.arithmetic.underflows)
    }
    #[cfg(feature = "sound")]
    pub fn run_audio(
        &mut self,
        board: &mut aruanmodel_sound::Sound,
        out: &mut Vec<i16>,
    ) -> Result<usize, String> {
        let count = self.sound_tx.len();
        for byte in self.drain_sound() {
            if !board.midi(byte) {
                return Err("Sound board MIDI queue overflow".into());
            }
        }
        board.run_48k(out);
        Ok(count)
    }
    pub fn drain_sound(&mut self) -> impl Iterator<Item = u8> + '_ {
        self.sound_tx.drain(..)
    }
    pub fn receive_serial(&mut self, byte: u8) {
        self.serial.receive(byte);
    }
    pub fn irq_enable(&self) -> u32 {
        self.irq_enable
    }
    pub fn irq_pending(&self) -> u32 {
        self.irq_pending
    }
    pub fn backup_ram(&self) -> &[u8] {
        &self.blocks[8]
    }
    pub fn restore_backup(&mut self, data: &[u8]) -> Result<(), String> {
        if data.len() != self.blocks[8].len() {
            return Err("Invalid backup RAM size".into());
        }
        self.blocks[8].copy_from_slice(data);
        Ok(())
    }
    pub fn render_frame(&self, frame: &mut [u32]) -> Result<(), String> {
        self.render_frame_filtered(frame, TextureFilter::Bilinear)
    }
    pub fn render_frame_filtered(
        &self,
        frame: &mut [u32],
        filter: TextureFilter,
    ) -> Result<(), String> {
        let pass = |frame: &mut [u32], layers| {
            crate::video::tile_pass(
                self.video_ram(),
                &self.video_ram()[0x80000..],
                self.palette_ram(),
                frame,
                layers,
            )
        };
        pass(frame, 2..4)?;
        self.geometry.render(frame, &self.blocks, filter)?;
        pass(frame, 0..1)
    }
    pub fn render_tiles(&self, frame: &mut [u32]) -> Result<(), String> {
        crate::video::tile_layers(
            self.video_ram(),
            &self.video_ram()[0x80000..],
            self.palette_ram(),
            frame,
        )
    }
    pub fn video_ram(&self) -> &[u8] {
        &self.blocks[6]
    }
    pub fn palette_ram(&self) -> &[u8] {
        &self.blocks[7]
    }
}
fn normalize_port(address: u32) -> u32 {
    match address {
        0x9c0000..=0x9c003f => address - 0x40000,
        0x1820000..=0x1821fff => address - 0x20000,
        _ => address,
    }
}
impl Bus for Memory {
    fn read(&mut self, a: u32, n: usize) -> Result<u32, String> {
        let a = normalize_port(a);
        if !matches!(n, 1 | 2 | 4) {
            return Err("invalid transfer".into());
        }
        match a {
            0x1c00002 => {
                return Ok((0xdf & !self.switches[1] as u32) | (u32::from(self.eeprom.bit()) << 5));
            }
            0x1c00000 | 0x1c00004 | 0x1c00006 => {
                return Ok(u32::from(!self.switches[((a & 7) >> 1) as usize]));
            }
            0x1c80000 | 0x1c80002 | 0x1c00200 | 0x1c00202 => {
                return Ok(self.serial.read(a & 2 != 0) as u32);
            }
            0x980004 => return Ok(u32::from(self.blocks[18][3] & 0x80 == 0)), // idle outside upload mode
            0x98000c => return Ok(self.presentation),
            0x1c0001e => {
                let sample = self.analog[(self.adc_channel & 7) as usize];
                self.adc_channel = (self.adc_channel + 1) & 7;
                return Ok(u32::from(sample));
            }
            _ => {}
        }
        if (0x884000..0x888000).contains(&a) && n == 4 {
            return Ok(self.arithmetic.take());
        }
        let mut out = [0; 4];
        if let Some(data) = self.rom.get(a as usize..a as usize + n) {
            out[..n].copy_from_slice(data);
        } else if a < 0x200000 && self.rom.len().is_power_of_two() {
            // Smaller program pairs lack the upper address lines.
            for (i, b) in out[..n].iter_mut().enumerate() {
                *b = self.rom[(a as usize + i) & (self.rom.len() - 1)];
            }
        } else if let Some(data) = self.bank_data(a, n) {
            out[..n].copy_from_slice(data);
        } else if let Some((id, off)) = locate(a, n) {
            out[..n].copy_from_slice(&self.blocks[id][off]);
        } else if (0xe80000..0xe80008).contains(&a) && (a as usize & 3) + n <= 4 {
            let reg = if a & 4 == 0 {
                self.irq_pending
            } else {
                self.irq_enable
            };
            let off = a as usize & 3;
            out[..n].copy_from_slice(&reg.to_le_bytes()[off..off + n]);
        } else {
            self.accesses.entry(trace_addr(a)).or_default().0 += 1;
            if self.diagnostic {
                return Ok(0);
            }
            return Err(format!("unmapped read {a:08x}/{n}"));
        }
        Ok(u32::from_le_bytes(out))
    }
    fn write(&mut self, a: u32, n: usize, v: u32) -> Result<(), String> {
        let a = normalize_port(a);
        if !matches!(n, 1 | 2 | 4) {
            return Err("invalid transfer".into());
        }
        if a < 0x200000 {
            // Program EPROMs have no writable data strobe.
            return Ok(());
        }
        if (0x800000..0x808000).contains(&a) && n == 4 {
            self.geometry.write(a, v);
        }
        if (0x880000..0x880400).contains(&a) && a & 15 == 0 && n == 4 {
            self.arithmetic.start(((a - 0x880000) >> 4) as u8);
            return Ok(());
        }
        if (0x884000..0x888000).contains(&a) && n == 4 {
            self.arithmetic.push(v);
            return Ok(());
        }
        if a == 0x98000c {
            self.presentation = v;
            return Ok(());
        }
        if a == 0x1c0001e {
            self.adc_channel = v as u8 & 7;
            return Ok(());
        }
        if a == 0x1c00000 {
            self.eeprom.drive(v & 64 != 0, v & 128 != 0, v & 32 != 0);
            return Ok(());
        }
        if matches!(a, 0x1c80000 | 0x1c80002 | 0x1c00200 | 0x1c00202) {
            self.serial.write(a & 2 != 0, v as u8);
            if a & 2 == 0 {
                self.tx_clocks = RATE / 3125;
                if self.sound_tx.len() < 256 {
                    self.sound_tx.push(v as u8);
                }
            }
            return Ok(());
        }
        if let Some((id, off)) = locate(a, n) {
            self.blocks[id][off].copy_from_slice(&v.to_le_bytes()[..n]);
            return Ok(());
        }
        if (0xe80000..0xe80008).contains(&a) && (a as usize & 3) + n <= 4 {
            if self.diagnostic && self.irq_writes.len() < 16 {
                self.irq_writes.push((a, v));
            }
            let shift = (a & 3) * 8;
            let mask = (u32::MAX >> (32 - n * 8)) << shift;
            if a & 4 == 0 {
                self.irq_pending &= !mask | (v << shift);
                self.delivered &= self.irq_pending;
            } else {
                self.irq_enable = self.irq_enable & !mask | ((v << shift) & mask);
            }
            return Ok(());
        }
        self.accesses.entry(trace_addr(a)).or_default().1 += 1;
        if self.diagnostic {
            return Ok(());
        }
        Err(format!("unmapped write {a:08x}/{n}"))
    }
}
#[derive(Serialize, Deserialize)]
pub struct Machine {
    pub cpu: Cpu,
    pub mem: Memory,
    phase: u32,
    pub frames: u64,
    pub interrupts: u64,
}
// Average clock estimate until per-instruction timings are available.
const CLOCKS_PER_INSTRUCTION: u32 = 2;
const RATE: u32 = 25_000_000;
impl Machine {
    pub fn new(rom: Vec<u8>) -> Result<Self, String> {
        if !reset_valid(&rom) {
            return Err("Invalid i960 reset image".into());
        }
        let mut mem = Memory {
            rom,
            banks: Default::default(),
            bank_stride: 0x800000,
            blocks: RANGES.map(|(_, len)| vec![0; len]),
            irq_pending: 0,
            irq_enable: 0,
            delivered: 0,
            irq_writes: vec![],
            geometry: Default::default(),
            arithmetic: Default::default(),
            eeprom: Default::default(),
            serial: Default::default(),
            sound_tx: Vec::new(),
            diagnostic: false,
            switches: [0; 4],
            analog: [0, 0, 128, 0, 0, 0, 0, 0],
            adc_channel: 0,
            presentation: 0,
            tx_clocks: 0,
            accesses: BTreeMap::new(),
        };
        let cpu = Cpu::reset(&mut mem)?;
        Ok(Self {
            cpu,
            mem,
            phase: 0,
            frames: 0,
            interrupts: 0,
        })
    }
    pub fn from_set(set: &mut Set, revision: usize) -> Result<Self, String> {
        let mut m = Self::new(program(set, revision)?)?;
        m.mem.geometry.load(set, revision)?;
        m.mem.arithmetic.load(set, revision)?;
        m.mem.banks = set.data_banks(revision)?;
        m.mem.bank_stride = m
            .mem
            .banks
            .iter()
            .map(Vec::len)
            .max()
            .unwrap_or_default()
            .max(0x400000);
        Ok(m)
    }
    pub fn run_frame(&mut self) -> Result<(), String> {
        self.run((RATE - self.phase).div_ceil(60 * CLOCKS_PER_INSTRUCTION))
    }
    // Keep the fractional
    // remainder so a second always contains 60 frame boundaries.
    pub fn run(&mut self, cycles: u32) -> Result<(), String> {
        for _ in 0..cycles {
            let ready = self.mem.irq_pending & self.mem.irq_enable & !self.mem.delivered & 15;
            if ready != 0 {
                let line = ready.trailing_zeros();
                let vector = (self.cpu.icr >> (8 * line)) as u8;
                if self.cpu.interrupt(&mut self.mem, vector)? {
                    self.mem.delivered |= 1 << line;
                    self.interrupts = self.interrupts.wrapping_add(1);
                }
            }

            let ip = self.cpu.ip;
            if let Err(e) = self.cpu.step(&mut self.mem) {
                self.cpu.ip = ip;
                return Err(e);
            }
            if self.mem.tx_clocks != 0 {
                self.mem.tx_clocks = self.mem.tx_clocks.saturating_sub(CLOCKS_PER_INSTRUCTION);
                if self.mem.tx_clocks == 0 {
                    self.mem.serial.take_tx();
                }
            }
            self.phase += 60 * CLOCKS_PER_INSTRUCTION;
            if self.phase >= RATE {
                self.phase -= RATE;
                self.frames = self.frames.wrapping_add(1);
                // Observed bit 2 changes once per displayed frame. Use a word
                // counter so an idle wait cannot release once per scanline.
                self.mem.presentation = self.mem.presentation.wrapping_add(4);
                self.mem.irq_pending |= 1;
            }
        }
        Ok(())
    }
    pub fn save_state(&self) -> Result<Vec<u8>, String> {
        use bincode::Options;
        let payload = bincode::DefaultOptions::new()
            .with_fixint_encoding()
            .serialize(self)
            .map_err(|e| e.to_string())?;
        crate::state::pack(2, 4, self.mem.identity(), &payload)
    }
    pub fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        use bincode::Options;
        const MAX: usize = 16 * 1024 * 1024;
        let data = crate::state::unpack(2, 4, self.mem.identity(), bytes, MAX)?;
        let mut next: Self = bincode::DefaultOptions::new()
            .with_fixint_encoding()
            .with_limit(MAX as u64)
            .reject_trailing_bytes()
            .deserialize(data)
            .map_err(|e| e.to_string())?;
        // Earlier v4 snapshots stored only the low I/O latches.
        if next.mem.blocks[15].len() == 32 {
            next.mem.blocks[15].resize(RANGES[15].1, 0);
        }
        if matches!(next.mem.blocks[16].len(), 4 | 0x23220) {
            next.mem.blocks[16].resize(RANGES[16].1, 0);
        }
        if !next.cpu.valid_state()
            || !next.mem.arithmetic.valid()
            || next.mem.adc_channel > 7
            || next.mem.tx_clocks > RATE / 3125
            || next.phase >= RATE
            || next.mem.sound_tx.len() > 256
            || next
                .mem
                .blocks
                .iter()
                .zip(RANGES)
                .any(|(b, (_, len))| b.len() != len)
        {
            return Err("Invalid machine state".into());
        }

        if !next.mem.geometry.valid() {
            return Err("Invalid graphics state".into());
        }
        next.mem.arithmetic.digest = self.mem.arithmetic.digest;
        next.mem.arithmetic.track = std::mem::take(&mut self.mem.arithmetic.track);
        next.mem.geometry.rom = std::mem::take(&mut self.mem.geometry.rom);
        next.mem.rom = std::mem::take(&mut self.mem.rom);
        next.mem.banks = std::mem::take(&mut self.mem.banks);
        next.mem.bank_stride = self.mem.bank_stride;
        next.mem.diagnostic = self.mem.diagnostic;
        *self = next;
        Ok(())
    }
}
