//! Sound processor board for SCSP-equipped Model systems.
//! MC68000 and synthesis are supplied by the owner's CPU and sound libraries.
//! Board decode and ROM windows are provisional. External data arrives over MIDI.
mod music;
#[cfg(test)]
mod tests;
use aruan_m68k::{Bus, M68000};
use aruangen::saturn::scsp::{CPU_PER_SAMPLE, Scsp};
use music::Music;
use std::collections::{BTreeMap, VecDeque};

struct Board {
    program: Vec<u8>,
    samples: Vec<u8>,
    chip: Scsp,
    second: Option<Box<Scsp>>,
    bank: u8,
    // SCILV registers are write-only. Retain the interrupt wiring for
    // the external 68000, independent of the chip's private CPU.
    scilv: [u8; 3],
    rx: VecDeque<u8>,
    overrun: bool,
    unknown: BTreeMap<u32, u64>,
    writes: u64,
    consumed: u64,
}
impl Board {
    fn midi_read(&mut self, consume: bool) -> u16 {
        let mut flags = 1 << 11;
        if self.rx.is_empty() {
            flags |= 1 << 8;
        }
        if self.rx.len() == 4 {
            flags |= 1 << 9;
        }
        if self.overrun {
            flags |= 1 << 10;
        }
        let data = self.rx.front().copied().unwrap_or(0);
        if consume {
            self.overrun = false;
            if self.rx.pop_front().is_some() {
                self.consumed += 1;
            }
        }
        flags | u16::from(data)
    }
    fn pending(&mut self) -> u16 {
        self.chip.read16(0x100420) | if self.rx.is_empty() { 0 } else { 8 }
    }
    fn level(&mut self) -> u8 {
        let mask = self.chip.read16(0x10041e) & self.pending() & 0x7ff;
        if mask == 0 {
            return 0;
        }
        let mut highest = 0;
        for bit in 0..11 {
            if mask & (1 << bit) != 0 {
                let mut code = 0;
                for line in 0..3 {
                    code |= (((self.scilv[line as usize] >> bit.min(7)) & 1) as u8) << line;
                }
                highest = highest.max(code);
            }
        }
        highest
    }
    fn chip2(&mut self) -> &mut Scsp {
        self.second.get_or_insert_with(|| Box::new(Scsp::new()))
    }
    fn miss(&mut self, a: u32) {
        *self.unknown.entry(a & 0xff0000).or_default() += 1;
    }
}
impl Bus for Board {
    fn read8(&mut self, a: u32) -> u8 {
        match a {
            0x200000..=0x300fff => self.chip2().read8(a - 0x200000),
            0x400000..=0x400001 => self.bank,
            0x100404 => (self.midi_read(false) >> 8) as u8,
            0x100405 => self.midi_read(true) as u8,
            0x100421 => self.pending() as u8,
            0..=0xfffff | 0x100000..=0x100fff => self.chip.read8(a),
            0x600000..=0x67ffff => self.program[(a as usize - 0x600000) % self.program.len()],
            0x800000..=0xffffff => self
                .samples
                .get(a as usize - 0x800000)
                .copied()
                .unwrap_or(0xff),
            _ => {
                self.miss(a);
                0xff
            }
        }
    }
    fn read16(&mut self, a: u32) -> u16 {
        match a {
            0x200000..=0x300fff => self.chip2().read16(a - 0x200000),
            0x100404 => self.midi_read(true),
            0x100420 => self.pending(),
            0..=0xfffff | 0x100000..=0x100fff => self.chip.read16(a),
            _ => u16::from_be_bytes([self.read8(a), self.read8(a.wrapping_add(1))]),
        }
    }
    fn write8(&mut self, a: u32, v: u8) {
        if matches!(a, 0x100425 | 0x100427 | 0x100429) {
            self.scilv[((a - 0x100425) / 2) as usize] = v;
        }
        if (0x200000..=0x300fff).contains(&a) {
            self.chip2().write8(a - 0x200000, v);
        } else if a & !1 == 0x400000 {
            self.bank = v;
        } else if a <= 0x100fff {
            self.writes += u64::from(a >= 0x100000);
            self.chip.write8(a, v);
        } else {
            self.miss(a);
        }
    }
    fn write16(&mut self, a: u32, v: u16) {
        if matches!(a, 0x100424 | 0x100426 | 0x100428) {
            self.scilv[((a - 0x100424) / 2) as usize] = v as u8;
        }
        if (0x200000..=0x300fff).contains(&a) {
            self.chip2().write16(a - 0x200000, v);
        } else if a == 0x400000 {
            self.bank = v as u8;
        } else if a <= 0x100fff {
            self.writes += u64::from(a >= 0x100000);
            self.chip.write16(a, v);
        } else {
            self.miss(a);
        }
    }
}
pub struct Sound {
    cpu: M68000,
    board: Board,
    debt: i32,
    elapsed: u64,
    pending: VecDeque<u8>,
    serial_phase: u32,
    prev: [i16; 2],
    scratch: Vec<i16>,
    extra: Vec<i16>,
    music: Option<Music>,
    music_pcm: Vec<i32>,
}
impl Sound {
    pub fn new(mut program: Vec<u8>, mut samples: Vec<u8>, swap: bool) -> Result<Self, String> {
        if !matches!(program.len(), 0x20000 | 0x40000 | 0x80000)
            || samples.len() > 0x1000000
            || samples.len() % 2 != 0
        {
            return Err("Invalid sound ROM sizes".into());
        }
        if swap {
            for w in program
                .chunks_exact_mut(2)
                .chain(samples.chunks_exact_mut(2))
            {
                w.swap(0, 1);
            }
        }
        let mut board = Board {
            program,
            samples,
            chip: Scsp::new(),
            second: None,
            bank: 0,
            scilv: [0; 3],
            rx: VecDeque::new(),
            overrun: false,
            unknown: BTreeMap::new(),
            writes: 0,
            consumed: 0,
        };
        board.chip.ram[..8].copy_from_slice(&board.program[..8]);
        let mut cpu = M68000::new();
        cpu.reset(&mut board);
        if cpu.pc & 1 != 0 || !(0x600000..0x680000).contains(&cpu.pc) {
            return Err("68000 reset outside program window".into());
        }
        Ok(Self {
            cpu,
            board,
            debt: 0,
            elapsed: 0,
            pending: VecDeque::new(),
            serial_phase: 0,
            prev: [0; 2],
            scratch: Vec::new(),
            extra: Vec::new(),
            music: None,
            music_pcm: Vec::new(),
        })
    }
    /// Adds the digital music board: its CPU's program and the track ROM.
    pub fn add_music(&mut self, program: Vec<u8>, tracks: Vec<u8>) -> Result<(), String> {
        self.music = Some(Music::new(program, tracks)?);
        Ok(())
    }
    pub fn midi(&mut self, byte: u8) -> bool {
        if self.pending.len() >= 256 {
            return false;
        }
        self.pending.push_back(byte);
        true
    }
    fn tick(&mut self) {
        if !self.pending.is_empty() {
            // 31.25 kbit/s, ten serial bits per byte at 44100 samples/s.
            self.serial_phase += 3125;
            if self.serial_phase >= 44100 {
                self.serial_phase -= 44100;
                let b = self.pending.pop_front().unwrap();
                if let Some(music) = &mut self.music {
                    music.receive(b);
                }
                if self.board.rx.len() == 4 {
                    self.board.overrun = true;
                } else {
                    self.board.rx.push_back(b);
                }
            }
        } else {
            self.serial_phase = 0;
        }
        self.debt += CPU_PER_SAMPLE;
        while self.debt > 0 {
            let level = self.board.level();
            if level != self.cpu.irq_level {
                self.cpu.set_irq(level);
            }
            if self.cpu.halted || self.cpu.stopped && self.cpu.int_mask() >= level && level < 7 {
                self.debt = 0;
                break;
            }
            self.debt -= self.cpu.step(&mut self.board).max(1) as i32;
        }
        self.board.chip.run(1, &[]);
        if let Some(second) = &mut self.board.second {
            second.run(1, &[]);
        }
        if let Some(music) = &mut self.music {
            self.music_pcm.extend(music.tick());
        }
        self.elapsed += 1;
    }
    /// Stereo signed 16-bit, 44100 Hz. The caller owns rate conversion.
    pub fn run(&mut self, samples: u32, out: &mut Vec<i16>) {
        for _ in 0..samples {
            self.tick();
        }
        self.scratch.clear();
        self.board.chip.take_audio(&mut self.scratch);
        if let Some(second) = &mut self.board.second {
            self.extra.clear();
            second.take_audio(&mut self.extra);
            for (p, q) in self.scratch.iter_mut().rev().zip(self.extra.iter().rev()) {
                *p = p.saturating_add(*q);
            }
        }
        for (p, m) in self
            .scratch
            .iter_mut()
            .rev()
            .zip(self.music_pcm.iter().rev())
        {
            *p = (i32::from(*p) + m).clamp(i16::MIN.into(), i16::MAX.into()) as i16;
        }
        self.music_pcm.clear();
        out.extend_from_slice(&self.scratch);
    }
    /// One 60 Hz frame. Interpolate from the preceding sample at the boundary.
    pub fn run_48k(&mut self, out: &mut Vec<i16>) {
        let mut raw = Vec::with_capacity(1470);
        self.run(735, &mut raw);
        for n in 0..800 {
            let at = n * 147;
            let index = at / 160;
            let f = (at % 160) as i32;
            for channel in 0..2 {
                let left = if index == 0 {
                    self.prev[channel]
                } else {
                    raw[2 * (index - 1) + channel]
                };
                let right = raw[2 * index + channel];
                out.push(((i32::from(left) * (160 - f) + i32::from(right) * f) / 160) as i16);
            }
        }
        self.prev.copy_from_slice(&raw[1468..]);
    }
    pub fn save_state(&self) -> Vec<u8> {
        let mut w = aruan_snap::Writer::new();
        w.u32(3);
        w.u32(crc32fast::hash(&self.board.program));
        w.u32(crc32fast::hash(&self.board.samples));
        self.cpu.save(&mut w);
        self.board.chip.save(&mut w);
        w.bool(self.board.second.is_some());
        if let Some(chip) = &self.board.second {
            chip.save(&mut w);
        }
        w.u8(self.board.bank);
        for b in self.board.scilv {
            w.u8(b);
        }
        w.u64(self.elapsed);
        w.i32(self.debt);
        w.u32(self.serial_phase);
        w.u16(self.prev[0] as u16);
        w.u16(self.prev[1] as u16);
        w.bool(self.board.overrun);
        w.bytes(&self.pending.iter().copied().collect::<Vec<_>>());
        w.bytes(&self.board.rx.iter().copied().collect::<Vec<_>>());
        w.u64(self.board.consumed);
        w.u64(self.board.writes);
        w.bool(self.music.is_some());
        if let Some(music) = &self.music {
            music.save(&mut w);
        }
        w.u32(crc32fast::hash(&w.buf));
        w.buf
    }
    pub fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        if bytes.len() < 16 || bytes.len() > 4 * 1024 * 1024 {
            return Err("Bad audio state size".into());
        }
        let (payload, check) = bytes.split_at(bytes.len() - 4);
        if crc32fast::hash(payload).to_le_bytes() != check {
            return Err("Damaged audio state".into());
        }
        let mut r = aruan_snap::Reader::new(payload);
        let version = r.u32()?;
        if !(2..=3).contains(&version)
            || r.u32()? != crc32fast::hash(&self.board.program)
            || r.u32()? != crc32fast::hash(&self.board.samples)
        {
            return Err("Audio state mismatch".into());
        }
        let mut cpu = M68000::new();
        cpu.load(&mut r)?;
        let mut chip = Scsp::new();
        chip.load(&mut r)?;
        let second = if r.bool()? {
            let mut other = Box::new(Scsp::new());
            other.load(&mut r)?;
            Some(other)
        } else {
            None
        };
        let bank = r.u8()?;
        let scilv = [r.u8()?, r.u8()?, r.u8()?];
        let elapsed = r.u64()?;
        let debt = r.i32()?;
        let phase = r.u32()?;
        let prev = [r.u16()? as i16, r.u16()? as i16];
        let overrun = r.bool()?;
        let pending = r.bytes()?;
        let rx = r.bytes()?;
        let consumed = r.u64()?;
        let writes = r.u64()?;
        // States from before the music board leave it as it is.
        let music = if version >= 3 && r.bool()? {
            Some(
                self.music
                    .as_ref()
                    .ok_or("Audio state mismatch")?
                    .load(&mut r)?,
            )
        } else {
            None
        };
        if r.remaining() != 0
            || pending.len() > 256
            || rx.len() > 4
            || phase >= 44100
            || !(-4096..=0).contains(&debt)
        {
            return Err("Invalid audio state".into());
        }
        if music.is_some() {
            self.music = music;
        }
        self.cpu = cpu;
        self.board.chip = chip;
        self.board.second = second;
        self.board.bank = bank;
        self.board.scilv = scilv;
        self.board.rx = rx.into();
        self.board.consumed = consumed;
        self.board.writes = writes;
        self.board.overrun = overrun;
        self.board.unknown.clear();
        self.pending = pending.into();
        self.elapsed = elapsed;
        self.debt = debt;
        self.serial_phase = phase;
        self.prev = prev;
        Ok(())
    }
    pub fn report(&self) -> String {
        let mut s = format!(
            "pc={:06x} halted={} writes={} MIDI={} time={}",
            self.cpu.pc, self.cpu.halted, self.board.writes, self.board.consumed, self.elapsed
        );
        for (addr, count) in self.board.unknown.iter().take(6) {
            s += &format!(" {addr:x}/{count}");
        }
        if let Some(music) = &self.music {
            s += &music.report();
        }
        s
    }
}
