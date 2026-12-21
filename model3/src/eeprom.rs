//! A three-wire (Microwire) serial EEPROM of the 93C46 kind, 64 x 16 bits,
//! from the public 93C46 datasheets: chip select, clock and data in are
//! driven by the CPU, data out is read back. A command is a start bit,
//! a 2-bit opcode and a 6-bit address, sampled on rising clock edges:
//!
//! - 10 READ: a dummy 0, then the word's 16 bits, MSB first.
//! - 01 WRITE: 16 data bits follow; written when chip select drops.
//! - 11 ERASE: the word becomes 0xFFFF.
//! - 00 + address 11xxxx EWEN / 00xxxx EWDS (write enable / disable),
//!   10xxxx ERAL (all 0xFFFF), 01xxxx WRAL (16 data bits to every word).
//!
//! Programming is instant (assumption): after a write command, data out
//! reads 1 (ready) while chip select is high.
//!
//! Measured on Model 3 (Daytona USA 2 PE boot): the latch at +0 holds chip
//! select (0x40), data in (0x20) and clock (0x80) and reads back what was
//! written; data out is read at +4.

// A local cabinet has no network peers. Present a standalone Link ID to
// the operator program without rewriting either battery-backed copy.
// Only handle the mirrored 58-byte operator format on linked driving boards.
fn settings_crc(words: &[u16]) -> u16 {
    let mut crc = 0u16;
    for &word in words {
        crc ^= word;
        for _ in 0..16 {
            crc = (crc << 1) ^ if crc & 0x8000 != 0 { 0x1021 } else { 0 };
        }
    }
    crc
}

fn single_cabinet(words: &[u16; 64]) -> Option<[u16; 64]> {
    const FIRST: usize = 6;
    const SECOND: usize = 35;
    const LINK: usize = 9;
    if words[..3] != [0x4d33, 0x5345, 0x4741] // M3SEGA
        || words[FIRST + LINK] >> 8 != 1
        || words[FIRST..SECOND] != words[SECOND..]
        || settings_crc(&words[FIRST..SECOND]) != words[3]
    {
        return None;
    }
    let mut local = *words;
    // The car number occupies the low byte.
    local[FIRST + LINK] &= 0xff;
    local[SECOND + LINK] &= 0xff;
    local[3] = settings_crc(&local[FIRST..SECOND]);
    Some(local)
}

#[derive(Clone)]
pub struct Eeprom {
    pub words: [u16; 64],
    cs: bool,
    clk: bool,
    /// Bits shifted in since the start bit (start bit included).
    shift: u32,
    count: u32,
    write_enabled: bool,
    /// Output bits still to send, MSB first, and how many.
    out: u32,
    out_count: u32,
    /// A pending WRITE / WRAL: (address or None for all, bits gathered).
    pending: Option<(Option<usize>, u32, u32)>,
    ready: bool,
    pub dout: bool,
}

impl Default for Eeprom {
    fn default() -> Self {
        Eeprom {
            words: [0xFFFF; 64],
            cs: false,
            clk: false,
            shift: 0,
            count: 0,
            write_enabled: false,
            out: 0,
            out_count: 0,
            pending: None,
            ready: false,
            dout: false,
        }
    }
}

impl Eeprom {
    // The guest can save during a serial command. Preserve shift state as
    // well as the nonvolatile words so the next clock edge is repeatable.
    pub(crate) const STATE_SIZE: usize = 149;
    pub(crate) fn save(&self, out: &mut Vec<u8>) {
        for word in self.words {
            out.extend(word.to_le_bytes());
        }
        out.extend([
            self.cs as u8,
            self.clk as u8,
            self.write_enabled as u8,
            self.ready as u8,
            self.dout as u8,
        ]);
        out.extend(self.shift.to_le_bytes());
        out.push(self.count as u8);
        out.extend(self.out.to_le_bytes());
        out.push(self.out_count as u8);
        let (addr, bits, n) = match self.pending {
            Some((addr, bits, n)) => (addr.unwrap_or(64) as u8, bits, n),
            None => (255, 0, 0),
        };
        out.push(addr);
        out.extend(bits.to_le_bytes());
        out.push(n.min(32) as u8);
    }

    pub(crate) fn restore(src: &[u8]) -> Result<Self, String> {
        if src.len() != Self::STATE_SIZE
            || src[128..133].iter().any(|b| *b > 1)
            || src[137] > 8
            || src[142] > 16
            || src[148] > 32
        {
            return Err("Invalid serial EEPROM state".into());
        }
        let mut words = [0; 64];
        for (word, bytes) in words.iter_mut().zip(src[..128].chunks_exact(2)) {
            *word = u16::from_le_bytes(bytes.try_into().unwrap());
        }
        let bits = u32::from_le_bytes(src[144..148].try_into().unwrap());
        let n = src[148] as u32;
        let pending = match src[143] {
            0..=63 => Some((Some(src[143] as usize), bits, n)),
            64 => Some((None, bits, n)),
            255 => None,
            _ => return Err("Invalid serial EEPROM address".into()),
        };
        Ok(Self {
            words,
            cs: src[128] != 0,
            clk: src[129] != 0,
            write_enabled: src[130] != 0,
            ready: src[131] != 0,
            dout: src[132] != 0,
            shift: u32::from_le_bytes(src[133..137].try_into().unwrap()),
            count: src[137] as u32,
            out: u32::from_le_bytes(src[138..142].try_into().unwrap()),
            out_count: src[142] as u32,
            pending,
        })
    }

    /// The CPU drives the three inputs.
    pub fn set_lines(&mut self, cs: bool, clk: bool, din: bool) {
        self.set_cabinet_lines(cs, clk, din, false);
    }

    pub(crate) fn set_cabinet_lines(&mut self, cs: bool, clk: bool, din: bool, linked: bool) {
        if !cs {
            if self.cs {
                self.finish();
            }
            self.cs = false;
            self.clk = clk;
            self.shift = 0;
            self.count = 0;
            self.out_count = 0;
            self.dout = false;
            return;
        }
        if !self.cs {
            // Chip select rising: data out shows ready after a write.
            self.cs = true;
            self.dout = self.ready;
        }
        let rising = clk && !self.clk;
        self.clk = clk;
        if !rising {
            return;
        }
        self.ready = false;
        if self.out_count > 0 {
            self.out_count -= 1;
            self.dout = (self.out >> self.out_count) & 1 != 0;
            return;
        }
        if let Some((addr, bits, n)) = self.pending.as_mut() {
            *bits = (*bits << 1) | din as u32;
            *n = (*n + 1).min(32);
            let _ = addr;
            return;
        }
        if self.count == 0 && !din {
            return; // waiting for the start bit
        }
        self.shift = (self.shift << 1) | din as u32;
        self.count += 1;
        if self.count == 9 {
            self.command(linked);
        }
    }

    fn command(&mut self, linked: bool) {
        let op = (self.shift >> 6) & 3;
        let addr = (self.shift & 63) as usize;
        match op {
            2 => {
                // READ: a dummy 0, then 16 bits.
                let mut word = self.words[addr];
                if linked
                    && matches!(addr, 3 | 15 | 44)
                    && let Some(local) = single_cabinet(&self.words)
                    && std::env::var("M3_LINK_MODE").as_deref() != Ok("native")
                {
                    word = local[addr];
                }
                self.out = word as u32;
                self.out_count = 16;
                self.dout = false;
            }
            1 => self.pending = Some((Some(addr), 0, 0)),
            3 => {
                if self.write_enabled {
                    self.words[addr] = 0xFFFF;
                }
                self.ready = true;
            }
            _ => match addr >> 4 {
                3 => self.write_enabled = true,
                0 => self.write_enabled = false,
                2 => {
                    if self.write_enabled {
                        self.words = [0xFFFF; 64];
                    }
                    self.ready = true;
                }
                _ => self.pending = Some((None, 0, 0)),
            },
        }
        self.count = 0;
        self.shift = 0;
    }

    /// Chip select dropped: a gathered WRITE / WRAL is programmed.
    fn finish(&mut self) {
        if let Some((addr, bits, n)) = self.pending.take()
            && n >= 16
        {
            let v = (bits >> (n - 16)) as u16;
            if self.write_enabled {
                match addr {
                    Some(a) => self.words[a] = v,
                    None => self.words = [v; 64],
                }
            }
            self.ready = true;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn send(e: &mut Eeprom, bits: &[u8]) {
        for &b in bits {
            e.set_lines(true, false, b != 0);
            e.set_lines(true, true, b != 0);
        }
    }

    fn read_word(e: &mut Eeprom, addr: u8) -> u16 {
        e.set_lines(false, false, false);
        let mut cmd = vec![1, 1, 0];
        cmd.extend((0..6).rev().map(|i| (addr >> i) & 1));
        send(e, &cmd);
        let mut v = 0u16;
        for _ in 0..16 {
            e.set_lines(true, false, false);
            e.set_lines(true, true, false);
            v = v << 1 | e.dout as u16;
        }
        e.set_lines(false, false, false);
        v
    }

    #[test]
    fn single_cabinet_preserves_operator_data() {
        let mut e = Eeprom::default();
        e.words[..3].copy_from_slice(&[0x4d33, 0x5345, 0x4741]);
        e.words[15] = 0x0107;
        e.words[16] = 0x0102;
        e.words.copy_within(6..35, 35);
        e.words[3] = settings_crc(&e.words[6..35]);
        let original = e.words;
        let local = single_cabinet(&original).unwrap();
        assert_eq!(local[15], 7);
        assert_eq!(local[44], 7);
        assert_eq!(local[3], settings_crc(&local[6..35]));
        assert_eq!(local[6..35], local[35..]);
        assert!(single_cabinet(&local).is_none());
        for addr in 0..64 {
            assert_eq!(read_word(&mut e, addr as u8), original[addr]);
            if !matches!(addr, 3 | 15 | 44) {
                assert_eq!(original[addr], local[addr]);
            }
        }
        assert_eq!(e.words, original);
        for i in [0, 3, 10, 44] {
            let mut bad = original;
            bad[i] ^= 1;
            assert!(single_cabinet(&bad).is_none());
        }
        assert!(single_cabinet(&[0xffff; 64]).is_none());
    }

    #[test]
    fn operator_checksum_matches_xmodem() {
        // Standard check string with a leading zero to fill the first word.
        assert_eq!(
            settings_crc(&[0x0031, 0x3233, 0x3435, 0x3637, 0x3839]),
            0x31c3
        );
    }

    #[test]
    fn snapshot_preserves_partial_words() {
        let mut e = Eeprom::default();
        send(&mut e, &[1, 0, 0, 1, 1, 0, 0, 0, 0]);
        e.set_lines(false, false, false);
        send(&mut e, &[1, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0, 1, 0]);
        let mut data = Vec::new();
        e.save(&mut data);
        let mut loaded = Eeprom::restore(&data).unwrap();
        send(&mut loaded, &[0; 12]);
        loaded.set_lines(false, false, false);
        assert_eq!(read_word(&mut loaded, 5), 0xa000);
        data[143] = 128;
        assert!(Eeprom::restore(&data).is_err());
    }

    #[test]
    fn write_enable_write_and_read_back() {
        let mut e = Eeprom::default();
        // EWEN: 1 00 11xxxx.
        e.set_lines(false, false, false);
        send(&mut e, &[1, 0, 0, 1, 1, 0, 0, 0, 0]);
        e.set_lines(false, false, false);
        // WRITE address 5 = 0xBEEF.
        let mut cmd = vec![1, 0, 1, 0, 0, 0, 1, 0, 1];
        cmd.extend((0..16).rev().map(|i| ((0xBEEFu16 >> i) & 1) as u8));
        send(&mut e, &cmd);
        e.set_lines(false, false, false);
        // Ready shows on the next chip select.
        e.set_lines(true, false, false);
        assert!(e.dout, "ready after the write");
        e.set_lines(false, false, false);
        assert_eq!(read_word(&mut e, 5), 0xBEEF);
        assert_eq!(read_word(&mut e, 6), 0xFFFF);
        // Without EWEN a write is ignored.
        let mut f = Eeprom::default();
        send(&mut f, &cmd);
        f.set_lines(false, false, false);
        assert_eq!(f.words[5], 0xFFFF);
    }
}
