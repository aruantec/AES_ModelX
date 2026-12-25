//! Digital music board: a small CPU that takes its share of the serial
//! commands and has a decoder chip play MPEG-1 Layer II tracks from ROM.
//!
//! Measured by running the boards' own programs against logged addresses:
//! the early board (Scud Race) is a Z80 with everything in I/O space, the
//! later one (Daytona USA 2, Star Wars Trilogy) a 68000 with the chip behind
//! a byte command port. Both pass other boards' commands on. The sound board
//! gets the line directly here, so what they send is dropped.
use aruan_m68k::M68000;
use aruan_snap::{Reader, Writer};
use aruan_z80::Z80;
use std::collections::VecDeque;
use symphonia::core::codecs::audio::well_known::CODEC_ID_MP2;
use symphonia::core::codecs::audio::{AudioCodecParameters, AudioDecoder, AudioDecoderOptions};
use symphonia::core::packet::Packet;

const HOST_RATE: u32 = 44_100;
const Z80_HZ: u32 = 4_000_000;
/// Not measured. Only the start-up delays depend on it.
const M68K_HZ: u32 = 10_000_000;
/// The later board's timer interrupt. Its fades take 720 of these at the
/// fastest setting and some 60,000 at the slowest, so a millisecond fits.
const TICK_HZ: u32 = 1_000;
/// Bits of the serial chip's status that never change here: partner ready,
/// transmitter empty and ready.
const LINE_READY: u8 = 0x85;

/// Samples and bytes of the Layer II frame that starts with these bytes.
fn frame(head: &[u8]) -> Option<(u32, usize)> {
    const KBITS: [usize; 15] = [
        0, 32, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 384,
    ];
    let &[0xff, b, c, _] = head else { return None };
    if b & 0xfe != 0xfc {
        return None;
    }
    let rate = *[44_100, 48_000, 32_000].get(usize::from(c >> 2 & 3))?;
    let kbits = *KBITS.get(usize::from(c >> 4)).filter(|k| **k > 0)?;
    Some((
        rate,
        144_000 * kbits / rate as usize + usize::from(c >> 1 & 1),
    ))
}

/// One stream of the decoder chip.
struct Voice {
    start: u32,
    end: u32,
    /// `end` as it was when this pass began. Later values wait for the next.
    until: u32,
    playing: bool,
    repeat: bool,
    /// Next frame to decode, and the two before it. Their samples depend
    /// on no more than that, so savestates decode them again.
    at: u32,
    before: u32,
    earlier: u32,
    decoder: Option<symphonia::default::codecs::MpaDecoder>,
    rate: u32,
    pcm: Vec<i16>,
    /// Position in `pcm`, in 44,100ths of a sample.
    phase: u64,
    last: [[i32; 2]; 3],
}

impl Default for Voice {
    fn default() -> Self {
        Self {
            start: 0,
            end: 0,
            until: 0,
            playing: false,
            repeat: false,
            at: 0,
            before: 0,
            earlier: 0,
            decoder: None,
            rate: 32_000,
            pcm: Vec::new(),
            phase: 0,
            last: [[0; 2]; 3],
        }
    }
}

impl Voice {
    fn play(&mut self) {
        *self = Self {
            start: self.start,
            end: self.end,
            until: self.end,
            repeat: self.repeat,
            playing: true,
            at: self.start,
            before: self.start,
            earlier: self.start,
            ..Self::default()
        };
    }

    fn stop(&mut self) {
        self.playing = false;
        self.pcm.clear();
        self.phase = 0;
        self.last = [[0; 2]; 3];
    }

    /// Decodes the frame at `at`. False when there is none.
    fn decode(&mut self, data: &[u8]) -> bool {
        // Some addresses are a byte short of the frame: look for a header
        // that has another one behind it.
        let found = (self.at as usize..).take(2 * 1728).find_map(|at| {
            let (rate, len) = data.get(at..at + 4).and_then(frame)?;
            let next = data.get(at + len..at + len + 4);
            (at + len <= data.len()
                && next.is_none_or(|n| frame(n).is_some() || at == self.at as usize))
            .then_some((at, rate, len))
        });
        let Some((at, rate, len)) = found else {
            return false;
        };
        let bytes = &data[at..at + len];
        self.at = at as u32;
        self.rate = rate;
        self.earlier = self.before;
        self.before = self.at;
        self.at += len as u32;
        self.pcm.clear();
        if self.decoder.is_none() {
            let mut kind = AudioCodecParameters::new();
            kind.for_codec(CODEC_ID_MP2);
            self.decoder = symphonia::default::codecs::MpaDecoder::try_new(
                &kind,
                &AudioDecoderOptions::default(),
            )
            .ok();
        }
        let packet = Packet::new(0, 0.into(), 1152u32.into(), bytes);
        if let Some(out) = self.decoder.as_mut().and_then(|d| d.decode(&packet).ok()) {
            let mono = out.spec().channels().count() == 1;
            out.copy_to_vec_interleaved(&mut self.pcm);
            if mono {
                self.pcm = self.pcm.iter().flat_map(|s| [*s; 2]).collect();
            }
        }
        // A damaged frame is silence of the same length.
        self.pcm.resize(1152 * 2, 0);
        true
    }

    /// The next pair of samples at the host rate.
    fn next(&mut self, data: &[u8]) -> [i32; 2] {
        if !self.playing {
            return [0; 2];
        }
        while self.phase >= u64::from(HOST_RATE) * (self.pcm.len() / 2) as u64 {
            self.phase -= u64::from(HOST_RATE) * (self.pcm.len() / 2) as u64;
            if let Some(tail) = self.pcm.last_chunk::<6>() {
                self.last = std::array::from_fn(|n| [tail[2 * n].into(), tail[2 * n + 1].into()]);
            }
            // Tracks end with their last whole frame. What the registers
            // hold by then plays next, which is how the early board joins
            // an introduction to the part that repeats.
            if self.at + 4 > self.until || !self.decode(data) {
                if self.repeat && self.start + 4 <= self.end {
                    (self.at, self.until) = (self.start, self.end);
                    if self.decode(data) {
                        continue;
                    }
                }
                self.stop();
                return [0; 2];
            }
        }
        // Four-point interpolation, from the last three samples of the frame
        // before on.
        let i = (self.phase / u64::from(HOST_RATE)) as usize;
        let f = (self.phase % u64::from(HOST_RATE)) as f32 / HOST_RATE as f32;
        let out = std::array::from_fn(|c| {
            let get = |n: usize| -> f32 {
                match n.checked_sub(3) {
                    Some(n) => self.pcm[2 * n + c].into(),
                    None => self.last[n][c] as f32,
                }
            };
            let [a, b, d, e] = [get(i), get(i + 1), get(i + 2), get(i + 3)];
            let k = [
                b,
                (d - a) / 2.,
                a - 2.5 * b + 2. * d - e / 2.,
                (e - a) / 2. + 1.5 * (b - d),
            ];
            (((k[3] * f + k[2]) * f + k[1]) * f + k[0]) as i32
        });
        self.phase += u64::from(self.rate);
        out
    }

    fn save(&self, w: &mut Writer) {
        for v in [
            self.start,
            self.end,
            self.until,
            self.at,
            self.before,
            self.earlier,
        ] {
            w.u32(v);
        }
        w.bool(self.playing);
        w.bool(self.repeat);
        w.bool(!self.pcm.is_empty());
        w.u64(self.phase);
        for v in self.last.iter().flatten() {
            w.i32(*v);
        }
    }

    fn load(r: &mut Reader, data: &[u8]) -> Result<Self, String> {
        let [start, end, until, at, before, earlier] =
            [r.u32()?, r.u32()?, r.u32()?, r.u32()?, r.u32()?, r.u32()?];
        let (playing, repeat, decoded, phase) = (r.bool()?, r.bool()?, r.bool()?, r.u64()?);
        let mut v = Self {
            start,
            end,
            until,
            playing,
            repeat,
            at: earlier,
            ..Self::default()
        };
        if decoded && earlier != before {
            v.decode(data);
        }
        v.at = before;
        if decoded && !v.decode(data) || phase > u64::from(HOST_RATE) * 1200 {
            return Err("Invalid music state".into());
        }
        (v.phase, v.at, v.before, v.earlier) = (phase, at, before, earlier);
        for s in v.last.iter_mut().flatten() {
            *s = r.i32()?;
        }
        Ok(v)
    }
}

struct Board {
    program: Vec<u8>,
    data: Vec<u8>,
    ram: Vec<u8>,
    rx: VecDeque<u8>,
    voices: [Voice; 2],
    /// Early board: the chip's registers E0 to EF.
    regs: [u8; 16],
    /// Later board: gains of both streams' channels at the outputs (first
    /// half the B, second half the A commands), and the command being read.
    gains: [u8; 16],
    command: Vec<u8>,
    tick: bool,
}

impl Board {
    fn line_status(&self) -> u8 {
        LINE_READY | u8::from(!self.rx.is_empty()) << 1
    }

    /// A byte for the later board's decoder chip: a command with its kind
    /// in the upper half and the stream in bit 0, then its arguments.
    fn chip_command(&mut self, v: u8) {
        self.command.push(v);
        let op = self.command[0];
        let n = usize::from(op & 1);
        match (op >> 4, self.command.len()) {
            (1 | 2, 1..=3) | (0xa | 0xb, 1) => return,
            (1 | 2, _) => {
                let at = u32::from_be_bytes([0, self.command[1], self.command[2], self.command[3]]);
                if op >> 4 == 1 {
                    self.voices[n].start = at
                } else {
                    self.voices[n].end = at
                }
            }
            (0xa | 0xb, _) => {
                self.gains[usize::from(op & 7) | usize::from(op & 0x10 == 0) << 3] = v
            }
            (6, _) => self.voices[n].repeat = true,
            (7, _) => self.voices[n].play(),
            (8, _) => {
                self.voices[n].stop();
                self.voices[n].repeat = false;
            }
            _ => {}
        }
        self.command.clear();
    }

    fn mix(&mut self, early: bool) -> [i32; 2] {
        if early {
            let [l, r] = self.voices[0].next(&self.data);
            // Counts from loud to silent: fades end at 7F. Even steps are an
            // assumption. Half decibels would put the race music at -48 dB.
            let gain = 0x7f - i32::from(self.regs[8] & 0x7f);
            return [l, r].map(|s| s * gain / 0x7f);
        }
        let mut out = [0; 2];
        for (n, voice) in self.voices.iter_mut().enumerate() {
            let input = voice.next(&self.data);
            for (side, out) in out.iter_mut().enumerate() {
                for (channel, s) in input.iter().enumerate() {
                    // Two pairs of outputs; a stereo cabinet hears the louder.
                    let at = side * 8 + n * 2 + channel;
                    let gain = self.gains[at].max(self.gains[at + 4]);
                    *out += s * i32::from(gain) / 254;
                }
            }
        }
        out
    }
}

impl aruan_z80::Bus for Board {
    fn read(&mut self, a: u16) -> u8 {
        if a < 0x8000 {
            self.program[a as usize]
        } else {
            self.ram[a as usize - 0x8000]
        }
    }
    fn write(&mut self, a: u16, v: u8) {
        if a >= 0x8000 {
            self.ram[a as usize - 0x8000] = v;
        }
    }
    fn port_in(&mut self, port: u16) -> u8 {
        match port as u8 {
            0xf0 => self.rx.pop_front().unwrap_or(0),
            0xf1 => self.line_status(),
            // The address the chip has reached.
            p @ 0xe2..=0xe4 => self.voices[0].before.to_be_bytes()[usize::from(p - 0xe1)],
            _ => 0,
        }
    }
    fn port_out(&mut self, port: u16, v: u8) {
        let p = port as u8;
        if !(0xe0..=0xef).contains(&p) {
            return;
        }
        self.regs[usize::from(p & 15)] = v;
        let r = &self.regs;
        let voice = &mut self.voices[0];
        match p {
            0xe0 if v & 2 != 0 => {
                voice.repeat = true;
                voice.play();
            }
            0xe0 => voice.stop(),
            0xe2..=0xe7 => {
                voice.start = u32::from_be_bytes([0, r[2], r[3], r[4]]);
                voice.end = u32::from_be_bytes([0, r[5], r[6], r[7]]);
            }
            _ => {}
        }
    }
}

impl aruan_m68k::Bus for Board {
    fn read8(&mut self, a: u32) -> u8 {
        match a & 0xff_ffff {
            a @ 0..=0x01_ffff => self.program[a as usize],
            a @ 0xf0_0000..=0xff_ffff => self.ram[a as usize & 0xffff],
            0xc0_0001 => self.rx.pop_front().unwrap_or(0),
            0xc0_0003 => self.line_status(),
            // Bit 1 of E80001 would be "busy".
            _ => 0,
        }
    }
    fn read16(&mut self, a: u32) -> u16 {
        u16::from_be_bytes([self.read8(a), self.read8(a.wrapping_add(1))])
    }
    fn write8(&mut self, a: u32, v: u8) {
        match a & 0xff_ffff {
            a @ 0xf0_0000..=0xff_ffff => self.ram[a as usize & 0xffff] = v,
            // Bit 4 low acknowledges the timer.
            0xd0_0001 if v & 0x10 == 0 => self.tick = false,
            // Setup data for the chip. It uses the command port too, so a
            // write here means that what came before was no command.
            0xe0_0001 => self.command.clear(),
            0xe0_0003 => self.chip_command(v),
            _ => {}
        }
    }
    fn write16(&mut self, a: u32, v: u16) {
        self.write8(a, (v >> 8) as u8);
        self.write8(a.wrapping_add(1), v as u8);
    }
}

enum Cpu {
    Early(Box<Z80>),
    Later(Box<M68000>),
}

pub struct Music {
    cpu: Cpu,
    board: Board,
    clock: u32,
    debt: i32,
    timer: u32,
}

impl Music {
    /// `program` in the order of the CPU's bytes. The boards differ in the
    /// reset vectors that only a 68000 program starts with.
    pub fn new(program: Vec<u8>, data: Vec<u8>) -> Result<Self, String> {
        if program.len() != 0x20000 || data.is_empty() || data.len() > 0x100_0000 {
            return Err("Invalid music ROM sizes".into());
        }
        let word = |i: usize| {
            u32::from_be_bytes([program[i], program[i + 1], program[i + 2], program[i + 3]])
        };
        let later = word(0) >> 20 == 0xf && word(4) < 0x20000 && word(4) & 1 == 0;
        let mut board = Board {
            program,
            data,
            ram: vec![0; if later { 0x10000 } else { 0x8000 }],
            rx: VecDeque::new(),
            voices: Default::default(),
            regs: [0; 16],
            gains: [0; 16],
            command: Vec::new(),
            tick: false,
        };
        let cpu = if later {
            let mut cpu = M68000::new();
            cpu.reset(&mut board);
            Cpu::Later(Box::new(cpu))
        } else {
            let mut cpu = Z80::new();
            cpu.reset();
            Cpu::Early(Box::new(cpu))
        };
        Ok(Self {
            cpu,
            board,
            clock: 0,
            debt: 0,
            timer: 0,
        })
    }

    /// A byte has arrived on the serial line.
    pub fn receive(&mut self, byte: u8) {
        // The programs answer each byte at once. The room is for the
        // start-up, when they wait for the lamps to finish.
        if self.board.rx.len() < 256 {
            self.board.rx.push_back(byte);
        }
    }

    /// One sample at 44,100 Hz.
    pub fn tick(&mut self) -> [i32; 2] {
        self.clock += match self.cpu {
            Cpu::Early(_) => Z80_HZ,
            Cpu::Later(_) => M68K_HZ,
        };
        self.debt += (self.clock / HOST_RATE) as i32;
        self.clock %= HOST_RATE;
        self.timer += TICK_HZ;
        if self.timer >= HOST_RATE {
            self.timer -= HOST_RATE;
            self.board.tick = true;
        }
        while self.debt > 0 {
            let waiting = !self.board.rx.is_empty();
            match &mut self.cpu {
                Cpu::Early(cpu) => {
                    cpu.set_irq(waiting);
                    self.debt -= cpu.step(&mut self.board).max(1) as i32;
                }
                Cpu::Later(cpu) => {
                    let level = if self.board.tick {
                        2
                    } else {
                        u8::from(waiting)
                    };
                    if level != cpu.irq_level {
                        cpu.set_irq(level);
                    }
                    if cpu.halted {
                        self.debt = 0;
                        break;
                    }
                    self.debt -= cpu.step(&mut self.board).max(1) as i32;
                }
            }
        }
        self.board.mix(matches!(self.cpu, Cpu::Early(_)))
    }

    pub fn save(&self, w: &mut Writer) {
        w.u32(crc32fast::hash(&self.board.program));
        w.u32(crc32fast::hash(&self.board.data));
        match &self.cpu {
            Cpu::Early(cpu) => cpu.save(w),
            Cpu::Later(cpu) => cpu.save(w),
        }
        let b = &self.board;
        w.bytes(&b.ram);
        w.bytes(&b.rx.iter().copied().collect::<Vec<_>>());
        w.bytes(&b.regs);
        w.bytes(&b.gains);
        w.bytes(&b.command);
        w.bool(b.tick);
        b.voices.iter().for_each(|v| v.save(w));
        w.u32(self.clock);
        w.i32(self.debt);
        w.u32(self.timer);
    }

    pub fn load(&self, r: &mut Reader) -> Result<Self, String> {
        let mut new = Self::new(self.board.program.clone(), self.board.data.clone())?;
        if r.u32()? != crc32fast::hash(&new.board.program)
            || r.u32()? != crc32fast::hash(&new.board.data)
        {
            return Err("Music state mismatch".into());
        }
        match &mut new.cpu {
            Cpu::Early(cpu) => cpu.load(r)?,
            Cpu::Later(cpu) => cpu.load(r)?,
        }
        let b = &mut new.board;
        let ram = r.bytes()?;
        b.rx = r.bytes()?.into();
        let (regs, gains) = (r.bytes()?, r.bytes()?);
        b.command = r.bytes()?;
        b.tick = r.bool()?;
        let bad = || "Invalid music state".to_string();
        if ram.len() != b.ram.len() || b.rx.len() > 256 || b.command.len() > 3 {
            return Err(bad());
        }
        b.ram = ram;
        b.regs = regs.try_into().map_err(|_| bad())?;
        b.gains = gains.try_into().map_err(|_| bad())?;
        b.voices = [Voice::load(r, &b.data)?, Voice::load(r, &b.data)?];
        new.clock = r.u32()?;
        new.debt = r.i32()?;
        new.timer = r.u32()?;
        if new.clock >= HOST_RATE || new.timer >= HOST_RATE || !(-4096..=0).contains(&new.debt) {
            return Err(bad());
        }
        Ok(new)
    }

    pub fn report(&self) -> String {
        self.board
            .voices
            .iter()
            .map(|v| {
                format!(
                    " music {:06X}-{:06X} at {:06X} playing={} repeat={}",
                    v.start, v.end, v.at, v.playing, v.repeat
                )
            })
            .collect::<String>()
            + &format!(
                " regs={:02X?} gains={:02X?}",
                self.board.regs, self.board.gains
            )
    }
}

#[cfg(test)]
#[path = "music_tests.rs"]
mod tests;
