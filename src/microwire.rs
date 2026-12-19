//! Serial 64x16 configuration memory. Microchip 21749D, table 1-3.
//! Clocked on rising edges. Writes commit on deselect, without a busy delay.
use serde::{Deserialize, Serialize};
#[derive(Serialize, Deserialize)]
pub(crate) struct Microwire {
    words: [[u16; 32]; 2],
    enabled: bool,
    clk: bool,
    output: bool,
    phase: Phase,
}
#[derive(Serialize, Deserialize)]
enum Phase {
    Command(u16),
    Read {
        word: u8,
        bit: u8,
    },
    Data {
        word: Option<u8>,
        bits: u8,
        value: u16,
    },
    Commit {
        word: Option<u8>,
        value: u16,
    },
    Idle,
}
impl Default for Microwire {
    fn default() -> Self {
        Self {
            words: [[0xffff; 32]; 2],
            enabled: false,
            clk: false,
            output: true,
            phase: Phase::Command(0),
        }
    }
}
impl Microwire {
    pub(crate) fn bit(&self) -> bool {
        self.output
    }
    fn word(&mut self, addr: u8) -> &mut u16 {
        &mut self.words[((addr >> 5) & 1) as usize][(addr & 31) as usize]
    }
    pub(crate) fn drive(&mut self, cs: bool, clk: bool, input: bool) {
        let rise = clk && !self.clk;
        self.clk = clk;
        if !cs {
            if self.enabled
                && let Phase::Commit { word, value } = self.phase
            {
                if let Some(addr) = word {
                    *self.word(addr) = value;
                } else {
                    self.words = [[value; 32]; 2];
                }
            }
            self.phase = Phase::Command(0);
            self.output = true;
            return;
        }
        if !rise {
            return;
        }
        self.phase = match self.phase {
            Phase::Command(code) => {
                let code = code.wrapping_shl(1) | u16::from(input);
                let word = code as u8 & 63;
                match code >> 6 {
                    4 => match word >> 4 {
                        0 => {
                            self.enabled = false;
                            Phase::Idle
                        }
                        1 => Phase::Data {
                            word: None,
                            bits: 0,
                            value: 0,
                        },
                        2 => Phase::Commit {
                            word: None,
                            value: 0xffff,
                        },
                        _ => {
                            self.enabled = true;
                            Phase::Idle
                        }
                    },
                    5 => Phase::Data {
                        word: Some(word),
                        bits: 0,
                        value: 0,
                    },
                    6 => {
                        self.output = false;
                        Phase::Read { word, bit: 15 }
                    }
                    7 => Phase::Commit {
                        word: Some(word),
                        value: 0xffff,
                    },
                    _ => Phase::Command(code),
                }
            }
            Phase::Read { word, bit } => {
                self.output = (*self.word(word) >> (bit & 15)) & 1 != 0;
                if bit == 0 {
                    Phase::Read {
                        word: word.wrapping_add(1) & 63,
                        bit: 15,
                    }
                } else {
                    Phase::Read { word, bit: bit - 1 }
                }
            }
            Phase::Data { word, bits, value } => {
                let value = value << 1 | u16::from(input);
                if bits >= 15 {
                    Phase::Commit { word, value }
                } else {
                    Phase::Data {
                        word,
                        bits: bits + 1,
                        value,
                    }
                }
            }
            _ => return,
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn shift(m: &mut Microwire, value: u32, n: u32) -> u32 {
        let mut r = 0;
        for i in (0..n).rev() {
            let b = value & (1 << i) != 0;
            m.drive(true, false, b);
            m.drive(true, true, b);
            r = r << 1 | u32::from(m.bit());
        }
        r
    }
    #[test]
    fn enable_write_and_read_across_wrap() {
        let mut m = Microwire::default();
        for (command, length) in [(0x17f1234, 25), (0x130, 9), (0x17f4567, 25)] {
            shift(&mut m, command, length);
            m.drive(false, false, false);
            if command == 0x17f1234 {
                assert_eq!(*m.word(63), 0xffff);
            }
        }
        shift(&mut m, 0x1bf, 9);
        assert!(!m.bit());
        assert_eq!(shift(&mut m, 0, 32), 0x4567ffff);
    }
}
