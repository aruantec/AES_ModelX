//! Model 3 cabinet clock. Each digit occupies the high byte of a bus
//! word. The next byte carries the two battery voltage comparator outputs.
//! Start at a fixed epoch and advance only on emulated frames.

const POWER: u32 = 3 << 16;
const HOLD: u8 = 1;
const STOP: u8 = 2;

#[derive(Clone)]
pub(super) struct Clock {
    digits: [u8; 16],
    phase: u8,
}

fn month_days(year: u64, month: u8) -> u8 {
    match month {
        2 if year.is_multiple_of(4) && (!year.is_multiple_of(100) || year.is_multiple_of(400)) => {
            29
        }
        2 => 28,
        4 | 6 | 9 | 11 => 30,
        _ => 31,
    }
}

impl Default for Clock {
    fn default() -> Self {
        // Repeatable epoch for interpreter vs JIT comparisons.
        if let Some(epoch) = std::env::var("M3_RTC_UTC")
            .ok()
            .and_then(|v| v.parse().ok())
        {
            return Self::at(epoch);
        }
        Self::at(946_684_800) // 2000-01-01 00:00:00 UTC
    }
}

impl Clock {
    fn at(seconds: u64) -> Self {
        let mut c = Self {
            digits: [0; 16],
            phase: 0,
        };
        c.set(0, (seconds % 60) as u8);
        c.set(2, (seconds / 60 % 60) as u8);
        c.set(4, (seconds / 3600 % 24) as u8);
        let mut days = seconds / 86400;
        c.digits[12] = ((days + 4) % 7) as u8;
        c.digits[15] = 4;
        days %= 146097;
        let (mut year, mut month) = (1970, 1);
        while days >= month_days(year, month) as u64 {
            days -= month_days(year, month) as u64;
            month += 1;
            if month == 13 {
                year += 1;
                month = 1;
            }
        }
        c.set(6, days as u8 + 1);
        c.set(8, month);
        c.set(10, (year % 100) as u8);
        c
    }
    fn set(&mut self, i: usize, v: u8) {
        self.digits[i] = v % 10;
        self.digits[i + 1] = v / 10;
    }
    fn get(&self, i: usize) -> u8 {
        self.digits[i] + 10 * self.digits[i + 1]
    }
    fn second(&mut self) {
        for (i, max) in [(0, 60), (2, 60), (4, 24)] {
            let v = self.get(i) + 1;
            if v < max {
                self.set(i, v);
                return;
            }
            self.set(i, 0);
        }
        self.digits[12] = (self.digits[12] + 1) % 7;
        let (year, month, day) = (self.get(10), self.get(8), self.get(6));
        if day < month_days(2000 + year as u64, month) {
            self.set(6, day + 1);
            return;
        }
        self.set(6, 1);
        if month < 12 {
            self.set(8, month + 1);
            return;
        }
        self.set(8, 1);
        self.set(10, (year + 1) % 100);
    }
    pub(super) fn frame(&mut self) {
        if self.digits[15] & STOP != 0 {
            return;
        }
        self.phase += 1;
        if self.phase >= super::FRAME_HZ as u8 && self.digits[13] & HOLD == 0 {
            self.phase = 0;
            self.second();
        } else {
            self.phase = self.phase.min(super::FRAME_HZ as u8);
        }
    }
    pub(super) fn read(&self, off: usize, n: usize) -> u64 {
        (0..n).fold(0, |v, i| {
            let pos = off + i;
            let word = u32::from(self.digits[pos / 4]) << 24 | POWER;
            (v << 8) | u64::from(word.to_be_bytes()[pos % 4])
        })
    }
    pub(super) fn write(&mut self, off: usize, n: usize, v: u64) {
        for i in 0..n {
            let pos = off + i;
            if pos % 4 != 0 {
                continue;
            }
            let digit = (v >> (8 * (n - 1 - i))) as u8 & 15;
            self.digits[pos / 4] = digit;
            if pos == 60 && digit & 1 != 0 {
                self.phase = 0;
            }
        }
    }
    pub(super) fn save(&self, out: &mut Vec<u8>) {
        out.extend(self.digits);
        out.push(self.phase);
    }
    pub(super) fn restore(data: &[u8]) -> Result<Self, String> {
        if data.len() != 17
            || data[16] > super::FRAME_HZ as u8
            || data[..16].iter().any(|d| *d > 15)
        {
            return Err("Invalid Model 3 clock state".into());
        }
        Ok(Self {
            digits: data[..16].try_into().unwrap(),
            phase: data[16],
        })
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn clock_lanes_and_hold() {
        let mut c = Clock::at(9);
        assert_eq!(c.read(0, 4), 0x09030000);
        c.write(1, 1, 0);
        assert_eq!(c.read(1, 1), 3);
        c.write(52, 4, 0x01000000);
        for _ in 0..60 {
            c.frame();
        }
        assert_eq!(c.get(0), 9);
        c.write(52, 1, 0);
        c.frame();
        assert_eq!(c.get(0), 10);
    }
    #[test]
    fn clock_advance_across_leap_day_and_snapshot() {
        let mut c = Clock::at(1709164799);
        assert_eq!((c.get(6), c.get(8), c.get(10)), (28, 2, 24));
        for _ in 0..59 {
            c.frame();
        }
        let mut saved = vec![];
        c.save(&mut saved);
        let mut restored = Clock::restore(&saved).unwrap();
        restored.frame();
        assert_eq!(
            (restored.get(6), restored.get(4), restored.get(0)),
            (29, 0, 0)
        );
        c.set(6, 29);
        c.frame();
        assert_eq!((c.get(6), c.get(8)), (1, 3));
    }
}
