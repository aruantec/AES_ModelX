//! Step 2 security device (Sega 315-5881 family). Owner-approved exception
//! (AGENTS.md): the substitution and wiring tables in security_tables.rs are
//! BSD-3-Clause data; this engine is our own, shared with AruanGEN's NAOMI
//! port (src/dc/m2.rs).
//!
//! Measured on Daytona USA 2 Power Edition (all 32-bit accesses, the 16-bit
//! value in the upper half of the CPU's word):
//! - 0xFE180000: staging RAM, one halfword per 32-bit word (270 written),
//!   taken as written;
//! - 0xFE1A0010 / +14: stream address (both 0 there, so the stream starts
//!   at the first staged halfword); +18: program value, byte-reversed
//!   (written 0x7166, used 0x6671), starts a stream;
//! - 0xFE1A001C: decrypted halfwords, byte-reversed in the upper half, one
//!   read behind: the first read after a program is a dummy (the game reads
//!   269 times and stores 268 words, the whole stream); +00: status (polled,
//!   0 accepted).
//! The key and these orders were confirmed together: only this combination
//! puts the stream's first word at the start of the game's buffer.
//!
//! The key is a per-board parameter. Like CPS-2 keys, it is never built in:
//! it comes from a `.key` file the user adds to the game's ROM set (see
//! `key_from_set`). Without one the port reads as open bus, as before.
use crate::security_tables::*;

pub const STAGING: u32 = 0xfe18_0000;
pub const PORT: u32 = 0xfe1a_0000;
const STAGING_WORDS: usize = 0x8000;

type BoxData = ([u8; 64], [i8; 6], [u8; 2]);

fn route(bits: u32, layout: &[(u8, u8)]) -> u128 {
    layout.iter().fold(0, |v, &(from, to)| {
        v ^ (u128::from((bits >> from) & 1) << to)
    })
}

fn wire(input: u16, layout: &[u8; 16]) -> u16 {
    layout
        .iter()
        .enumerate()
        .fold(0, |v, (dst, src)| v | (((input >> src) & 1) << dst))
}

/// Each 8-bit half expanded once into the four parallel six-bit input
/// lanes; values include output routing so a lookup XORs straight into the
/// opposite half.
struct Network {
    select: [[u32; 256]; 4],
    maps: [[u8; 64]; 16],
}

impl Network {
    fn build(data: &[BoxData; 16]) -> Self {
        let mut select = [[0; 256]; 4];
        let mut maps = [[0; 64]; 16];
        for (i, (values, inputs, outputs)) in data.iter().enumerate() {
            for (lane, &src) in inputs.iter().enumerate() {
                if src >= 0 {
                    for (n, x) in select[i / 4].iter_mut().enumerate() {
                        *x |= ((n as u32 >> src) & 1) << (6 * (i % 4) + lane);
                    }
                }
            }
            for (dst, &v) in maps[i].iter_mut().zip(values) {
                *dst = (v & 1) << outputs[0] | ((v >> 1) & 1) << outputs[1];
            }
        }
        Self { select, maps }
    }

    fn apply(&self, x: u16, key: u128) -> u16 {
        let mut pair = x.to_be_bytes();
        for r in 0..4 {
            let lanes = self.select[r][pair[r & 1] as usize] ^ (key >> (24 * r)) as u32;
            for i in 0..4 {
                pair[1 - (r & 1)] ^= self.maps[4 * r + i][((lanes >> (6 * i)) & 63) as usize];
            }
        }
        u16::from_be_bytes(pair)
    }
}

fn networks() -> &'static [Network; 2] {
    static NETWORKS: std::sync::LazyLock<[Network; 2]> =
        std::sync::LazyLock::new(|| [Network::build(&ADDRESS), Network::build(&DATA)]);
    &NETWORKS
}

/// One decryption stream over halfword-addressed input.
#[derive(Clone, Default)]
pub struct Stream {
    address: u32,
    sequence: u16,
    keys: [u128; 2],
    tail: u16,
    left: u32,
}

impl Stream {
    pub fn program(&mut self, key: u32, seq: u16) {
        self.sequence = seq;
        self.keys = [
            route(key, ADDRESS_KEY) ^ route(seq as u32, ADDRESS_SEQ),
            route(key, DATA_KEY) ^ route(seq as u32, DATA_SEQ),
        ];
        self.left = 0;
    }

    pub fn seek(&mut self, address: u32) {
        self.address = address;
        self.left = 0;
    }

    /// One decrypted word with no descriptor handling (for key searches).
    pub fn next_word(&mut self, input: impl Fn(u32) -> Option<u16>) -> Option<u16> {
        let [address, data] = networks();
        let raw = input(self.address)?;
        let tag = address.apply(wire(self.address as u16, &COUNTER), self.keys[0]);
        let k = self.keys[1] ^ route(tag as u32, LINK);
        let value = data.apply(wire(raw, &PAYLOAD), k);
        self.address += 1;
        Some(wire(value, &OUTPUT))
    }

    /// The next decrypted halfword. An 18-bit descriptor precedes each
    /// stream; only raw (uncompressed) streams are supported.
    pub fn read(&mut self, input: impl Fn(u32) -> Option<u16> + Copy) -> Option<u16> {
        if self.left == 0 {
            let high = self.next_word(input)?;
            self.tail = self.next_word(input)?;
            if high & 2 != 0 {
                return None;
            }
            let size =
                (u32::from(high & 1) << 16) | u32::from(high & !3) | u32::from(self.tail & 3);
            self.left = (((size >> 8) + 1) * ((size & 255) + 1)).div_ceil(2);
        }
        let next = self.next_word(input)?;
        self.left -= 1;
        let data = (self.tail & !3) | (next & 3);
        self.tail = next;
        Some(data)
    }
}

/// The board-side device: staging RAM, the port registers and the stream.
pub struct Security {
    key: Option<u32>,
    stream: Stream,
    address: [u16; 2],
    staging: Vec<u16>,
    /// Highest staged word written, plus one.
    staged: usize,
    /// The next data read is the dummy read after a program write.
    primed: bool,
    /// Diagnostic (M3_SEC_DUMP=file): the raw register values and staged
    /// words of every program write, one line each.
    dump: Option<String>,
    /// The program fingerprint (for reports).
    pub fingerprint: u64,
    /// Measurement: data reads served, and reads with no decoded word
    /// (compressed descriptors or input past the staging RAM).
    pub served: u64,
    pub unsupported: u64,
}

/// FNV-1a over the assembled program ROM: the exact board fingerprint.
pub fn fingerprint(program: &[u8]) -> u64 {
    program.iter().fold(0xcbf2_9ce4_8422_2325, |h, &b| {
        (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3)
    })
}

/// The key from a `.key` entry of the ROM set: 8 hexadecimal digits as
/// text (whitespace and an optional 0x prefix allowed), or 4 bytes,
/// most significant first. No entry, or an unreadable one, means no key.
pub fn key_from_set(extra: &[(String, Vec<u8>)]) -> Option<u32> {
    let (_, bytes) = extra
        .iter()
        .find(|(name, _)| name.to_ascii_lowercase().ends_with(".key"))?;
    if let Ok(text) = std::str::from_utf8(bytes) {
        let t = text.trim();
        let t = t
            .strip_prefix("0x")
            .or_else(|| t.strip_prefix("0X"))
            .unwrap_or(t);
        if (1..=8).contains(&t.len()) && t.chars().all(|c| c.is_ascii_hexdigit()) {
            return u32::from_str_radix(t, 16).ok();
        }
    }
    <[u8; 4]>::try_from(bytes.as_slice())
        .ok()
        .map(u32::from_be_bytes)
}

impl Security {
    pub fn new(key: Option<u32>) -> Self {
        Self {
            key,
            stream: Stream::default(),
            address: [0; 2],
            staging: vec![0; STAGING_WORDS],
            staged: 0,
            primed: false,
            dump: std::env::var("M3_SEC_DUMP").ok(),
            fingerprint: 0,
            served: 0,
            unsupported: 0,
        }
    }

    pub fn has_key(&self) -> bool {
        self.key.is_some()
    }

    /// The board's key (save states rebuild the device with it).
    pub fn key(&self) -> Option<u32> {
        self.key
    }

    /// Save-state block: the registers, the stream position and the staged
    /// words. The derived keys are rebuilt from the board key on restore.
    pub fn save(&self) -> Vec<u8> {
        let s = &self.stream;
        let mut w = Vec::new();
        for v in [self.address[0], self.address[1], s.sequence, s.tail] {
            w.extend(v.to_le_bytes());
        }
        for v in [s.address, s.left, self.staged as u32] {
            w.extend(v.to_le_bytes());
        }
        w.push(self.primed as u8);
        for v in &self.staging[..self.staged] {
            w.extend(v.to_le_bytes());
        }
        w
    }

    pub fn restore(&mut self, b: &[u8]) -> Result<(), String> {
        let half = |i: usize| b.get(i..i + 2).map(|x| u16::from_le_bytes([x[0], x[1]]));
        let word = |i: usize| {
            b.get(i..i + 4)
                .map(|x| u32::from_le_bytes(x.try_into().unwrap()))
        };
        let err = || "Truncated security device state".to_string();
        let staged = word(16).ok_or_else(err)? as usize;
        if staged > STAGING_WORDS || b.len() != 21 + 2 * staged {
            return Err(err());
        }
        self.address = [half(0).ok_or_else(err)?, half(2).ok_or_else(err)?];
        self.stream
            .program(self.key.unwrap_or(0), half(4).ok_or_else(err)?);
        self.stream.tail = half(6).ok_or_else(err)?;
        self.stream.address = word(8).ok_or_else(err)?;
        self.stream.left = word(12).ok_or_else(err)?;
        self.primed = b[20] != 0;
        self.staging.fill(0);
        for i in 0..staged {
            self.staging[i] = half(21 + 2 * i).ok_or_else(err)?;
        }
        self.staged = staged;
        Ok(())
    }

    pub fn contains(a: u32) -> bool {
        a >> 16 == STAGING >> 16 || a >> 16 == PORT >> 16
    }

    /// A 32-bit CPU write; the halfword is in the upper half.
    pub fn write(&mut self, a: u32, value: u32) {
        let half = (value >> 16) as u16;
        if a >> 16 == STAGING >> 16 {
            let i = (a & 0xffff) as usize / 4 % STAGING_WORDS;
            self.staging[i] = half;
            self.staged = self.staged.max(i + 1);
            return;
        }
        match a & 0xffff {
            0x10 => self.address[0] = half,
            0x14 => self.address[1] = half,
            0x18 => {
                if let Some(path) = &self.dump {
                    use std::io::Write;
                    let [lo, hi] = self.address;
                    let mut line = format!("{lo:04X} {hi:04X} {value:08X}");
                    for w in &self.staging[..self.staged] {
                        line += &format!(" {w:04X}");
                    }
                    let file = std::fs::OpenOptions::new()
                        .create(true)
                        .append(true)
                        .open(path);
                    if let Ok(mut f) = file {
                        let _ = writeln!(f, "{line}");
                    }
                }
                self.stream
                    .seek(u32::from(self.address[1]) << 16 | u32::from(self.address[0]));
                self.stream
                    .program(self.key.unwrap_or(0), half.swap_bytes());
                self.primed = true;
            }
            _ => {}
        }
    }

    /// A 32-bit CPU read; the halfword is returned in the upper half.
    pub fn read(&mut self, a: u32) -> u32 {
        if a >> 16 == STAGING >> 16 {
            // The RAM reads back: Star Wars Trilogy writes 1234 to it and
            // reports "check ram failed" when it finds something else. The
            // lower half is not connected; its level is an assumption.
            let i = (a & 0xffff) as usize / 4 % STAGING_WORDS;
            return u32::from(self.staging[i]) << 16 | 0xffff;
        }
        if a & 0xffff != 0x1c || a >> 16 != PORT >> 16 || self.key.is_none() {
            return 0;
        }
        if std::mem::take(&mut self.primed) {
            return 0;
        }
        let staging = &self.staging;
        let input = |i: u32| staging.get(i as usize).copied();
        let word = self.stream.read(input);
        self.served += 1;
        self.unsupported += u64::from(word.is_none());
        u32::from(word.unwrap_or(0).swap_bytes()) << 16
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_staging_ram_reads_back_with_or_without_a_key() {
        for key in [None, Some(1)] {
            let mut device = Security::new(key);
            device.write(STAGING + 8, 0x1234_ffff);
            assert_eq!(device.read(STAGING + 8) >> 16, 0x1234);
            assert_eq!(device.read(STAGING + 4) >> 16, 0);
        }
    }

    // The same synthetic vector as AruanGEN's NAOMI port test: input
    // halfwords 0x0001, 0x0203, ..., key 0x456789, sequence 2.
    fn counting(i: u32) -> Option<u16> {
        (i < 32).then(|| u16::from_be_bytes([2 * i as u8, 2 * i as u8 + 1]))
    }

    #[test]
    fn engine_matches_the_shared_naomi_vector() {
        let mut s = Stream::default();
        s.program(0x456789, 2);
        let words: Vec<u16> = (0..4).map(|_| s.read(counting).unwrap()).collect();
        assert_eq!(words, [0x291e, 0xe33e, 0x5661, 0x0fde]);
    }

    #[test]
    fn the_key_comes_only_from_a_key_file_in_the_set() {
        let set = |name: &str, bytes: &[u8]| {
            vec![
                ("epr-00000.20".to_string(), vec![0; 16]),
                (name.to_string(), bytes.to_vec()),
            ]
        };
        assert_eq!(
            key_from_set(&set("game.key", b"00456789\r\n")),
            Some(0x456789)
        );
        assert_eq!(
            key_from_set(&set("GAME.KEY", b" 0x00ABCDEF ")),
            Some(0xABCDEF)
        );
        assert_eq!(
            key_from_set(&set("game.key", &[0x00, 0x45, 0x67, 0x89])),
            Some(0x456789)
        );
        // No key file, or one that is neither form: no key, port stays open bus.
        assert_eq!(key_from_set(&set("notes.txt", b"00456789")), None);
        assert_eq!(key_from_set(&set("game.key", b"not a key")), None);
        assert_eq!(key_from_set(&[]), None);
    }

    #[test]
    fn staged_words_stream_through_the_port_registers() {
        let mut d = Security::new(Some(0x456789));
        for i in 0..32 {
            d.write(STAGING + 4 * i, u32::from(counting(i).unwrap()) << 16);
        }
        d.write(PORT + 0x10, 0);
        d.write(PORT + 0x14, 0);
        // The program value and the data are byte-reversed on this port.
        d.write(PORT + 0x18, 0x0200 << 16);
        // One dummy read, then the stream.
        let words: Vec<u32> = (0..5).map(|_| d.read(PORT + 0x1c) >> 16).collect();
        assert_eq!(words, [0, 0x1e29, 0x3ee3, 0x6156, 0xde0f]);
        // A new program restarts the stream, again one read behind.
        d.write(PORT + 0x18, 0x0200 << 16);
        assert_eq!(d.read(PORT + 0x1c), 0);
        assert_eq!(d.read(PORT + 0x1c), 0x1e29 << 16);
        assert_eq!(d.read(PORT), 0);
        // A save taken mid-stream resumes at the same word.
        let mut copy = Security::new(Some(0x456789));
        copy.restore(&d.save()).unwrap();
        assert_eq!(copy.read(PORT + 0x1c), d.read(PORT + 0x1c));
        assert!(copy.restore(&d.save()[..10]).is_err());
        // Without a key the port stays open bus.
        let mut none = Security::new(None);
        none.write(PORT + 0x18, 0x0200 << 16);
        assert_eq!([none.read(PORT + 0x1c), none.read(PORT + 0x1c)], [0, 0]);
    }
}
