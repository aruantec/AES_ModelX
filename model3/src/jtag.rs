//! An IEEE 1149.1 (JTAG) test access port with a chain of devices, as the
//! public standard describes it: the 16-state TAP controller driven by TMS
//! on the rising edge of TCK, instruction registers that capture `...01`,
//! BYPASS (all ones) as a 1-bit register that captures 0, and IDCODE (the
//! state after Test-Logic-Reset) as a 32-bit register with bit 0 set.
//!
//! Model 3 step 2.x boards drive such a chain through the interrupt
//! controller's +0x0C (TCK 0x40, TMS 0x04, TDI 0x20; measured: pulses of
//! 0x80/0xC0 with TMS / TDI set on the low phase) and read TDO at +0x10.
//! Which devices sit on the chain and what their private registers hold is
//! not documented: every other instruction selects a plain shift register
//! that keeps what was shifted into it (lengths are configurable), so the
//! program at least reads back consistent data.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Reset, Idle,
    SelectDr, CaptureDr, ShiftDr, Exit1Dr, PauseDr, Exit2Dr, UpdateDr,
    SelectIr, CaptureIr, ShiftIr, Exit1Ir, PauseIr, Exit2Ir, UpdateIr,
}

impl State {
    fn next(self, tms: bool) -> State {
        use State::*;
        match (self, tms) {
            (Reset, false) => Idle, (Reset, true) => Reset,
            (Idle, false) => Idle, (Idle, true) => SelectDr,
            (SelectDr, false) => CaptureDr, (SelectDr, true) => SelectIr,
            (CaptureDr, false) => ShiftDr, (CaptureDr, true) => Exit1Dr,
            (ShiftDr, false) => ShiftDr, (ShiftDr, true) => Exit1Dr,
            (Exit1Dr, false) => PauseDr, (Exit1Dr, true) => UpdateDr,
            (PauseDr, false) => PauseDr, (PauseDr, true) => Exit2Dr,
            (Exit2Dr, false) => ShiftDr, (Exit2Dr, true) => UpdateDr,
            (UpdateDr, false) => Idle, (UpdateDr, true) => SelectDr,
            (SelectIr, false) => CaptureIr, (SelectIr, true) => Reset,
            (CaptureIr, false) => ShiftIr, (CaptureIr, true) => Exit1Ir,
            (ShiftIr, false) => ShiftIr, (ShiftIr, true) => Exit1Ir,
            (Exit1Ir, false) => PauseIr, (Exit1Ir, true) => UpdateIr,
            (PauseIr, false) => PauseIr, (PauseIr, true) => Exit2Ir,
            (Exit2Ir, false) => ShiftIr, (Exit2Ir, true) => UpdateIr,
            (UpdateIr, false) => Idle, (UpdateIr, true) => SelectDr,
        }
    }
}

/// One device on the chain.
#[derive(Clone, Debug)]
pub struct Device {
    pub ir_len: usize,
    pub idcode: Option<u32>,
    /// The instruction in effect; None = IDCODE (after reset).
    instr: Option<u64>,
    ir_shift: Vec<bool>,
    /// The data register in the shift path (index 0 = next bit out).
    dr: Vec<bool>,
    /// What each private register holds after an update, by instruction.
    regs: std::collections::BTreeMap<u64, Vec<bool>>,
    /// Length of private registers by instruction (default `default_len`).
    pub lengths: std::collections::BTreeMap<u64, usize>,
    pub default_len: usize,
}

impl Device {
    pub fn new(ir_len: usize, idcode: Option<u32>) -> Self {
        Device { ir_len, idcode, instr: None, ir_shift: Vec::new(), dr: Vec::new(), regs: Default::default(), lengths: Default::default(), default_len: 32 }
    }

    /// Presets what a private register holds (bit 0 shifts out first).
    pub fn preset(&mut self, instr: u64, len: usize, value: u64) {
        self.lengths.insert(instr, len);
        self.regs.insert(instr, (0..len).map(|b| b < 64 && value >> b & 1 != 0).collect());
    }

    fn bypass(&self) -> bool {
        match self.instr {
            None => self.idcode.is_none(),
            Some(i) => i == (1u64 << self.ir_len) - 1,
        }
    }

    fn capture_dr(&mut self) {
        self.dr = if self.bypass() {
            vec![false]
        } else if let (None, Some(id)) = (self.instr, self.idcode) {
            (0..32).map(|b| id >> b & 1 != 0).collect()
        } else {
            let i = self.instr.unwrap();
            let len = self.lengths.get(&i).copied().unwrap_or(self.default_len);
            self.regs.get(&i).cloned().unwrap_or_else(|| vec![false; len])
        };
    }

    fn update_dr(&mut self) {
        if let Some(i) = self.instr.filter(|_| !self.bypass()) {
            self.regs.insert(i, self.dr.clone());
        }
    }
}

#[derive(Clone, Debug)]
pub struct Jtag {
    state: State,
    /// Index 0 is nearest TDI, the last device drives TDO.
    pub devices: Vec<Device>,
    tck: bool,
    /// Number of bits shifted since power on (diagnostic only).
    pub scans: u64,
    /// Observations only. Restoring a checkpoint starts a fresh interval.
    stats: Scans,
}

#[derive(Clone, Debug, Default)]
struct Scans {
    bits: Option<usize>,
    counts: [u64; 2],
    first: [Option<(bool, usize)>; 8],
}

impl Scans {
    fn edge(&mut self, current: State, next: State) {
        if matches!(current, State::ShiftDr | State::ShiftIr) {
            if let Some(bits) = &mut self.bits {
                *bits += 1;
            }
        }
        match next {
            State::CaptureIr | State::CaptureDr => self.bits = Some(0),
            State::UpdateIr | State::UpdateDr => {
                // A scan can pause several times. Count it only on update
                // and discard the partial one if a checkpoint was loaded.
                if let Some(bits) = self.bits.take() {
                    let ir = next == State::UpdateIr;
                    let index = self.counts[0] + self.counts[1];
                    if let Some(slot) = self.first.get_mut(index as usize) {
                        *slot = Some((ir, bits));
                    }
                    self.counts[ir as usize] += 1;
                }
            }
            State::Reset => self.bits = None,
            _ => {}
        }
    }
}

impl Jtag {
    pub fn new(devices: Vec<Device>) -> Self {
        let mut j = Jtag { state: State::Reset, devices, tck: false, scans: 0, stats: Scans::default() };
        j.reset();
        j
    }

    fn reset(&mut self) {
        for d in &mut self.devices {
            d.instr = None;
        }
    }

    /// TDO: the next bit out of the last device's register while shifting.
    pub fn tdo(&self) -> bool {
        let Some(d) = self.devices.last() else { return false };
        match self.state {
            State::ShiftDr => d.dr.first().copied().unwrap_or(false),
            State::ShiftIr => d.ir_shift.first().copied().unwrap_or(false),
            _ => false,
        }
    }

    /// Drives the pins; a rising TCK edge clocks the TAP.
    pub fn set_pins(&mut self, tck: bool, tms: bool, tdi: bool) {
        let rising = tck && !self.tck;
        self.tck = tck;
        if !rising {
            return;
        }
        match self.state {
            State::ShiftDr => {
                let mut carry = tdi;
                for d in &mut self.devices {
                    d.dr.push(carry);
                    carry = d.dr.remove(0);
                }
            }
            State::ShiftIr => {
                let mut carry = tdi;
                for d in &mut self.devices {
                    d.ir_shift.push(carry);
                    carry = d.ir_shift.remove(0);
                }
            }
            _ => {}
        }
        let next = self.state.next(tms);
        match next {
            State::Reset => self.reset(),
            State::CaptureDr => self.devices.iter_mut().for_each(Device::capture_dr),
            State::CaptureIr => {
                for d in &mut self.devices {
                    d.ir_shift = (0..d.ir_len).map(|b| b == 0).collect();
                }
            }
            State::UpdateDr => self.devices.iter_mut().for_each(Device::update_dr),
            State::UpdateIr => {
                for d in &mut self.devices {
                    d.instr = Some(d.ir_shift.iter().enumerate().fold(0, |v, (i, &b)| v | (b as u64) << i));
                }
            }
            _ => {}
        }
        if matches!(self.state, State::ShiftDr | State::ShiftIr) {
            self.scans += 1;
        }
        self.stats.edge(self.state, next);
        self.state = next;
    }

    pub fn report(&self) -> String {
        let [dr, ir] = self.stats.counts;
        let mut summary = format!("Video TAP DR={dr} IR={ir}");
        for &(instruction, bits) in self.stats.first.iter().flatten() {
            summary.push_str(if instruction { " IR" } else { " DR" });
            summary.push_str(&bits.to_string());
        }
        summary
    }

    pub fn save(&self, w: &mut Vec<u8>) {
        w.push(self.state as u8);
        w.push(self.tck as u8);
        for d in &self.devices {
            w.extend(d.instr.map_or(u64::MAX, |i| i).to_le_bytes());
            for v in [&d.ir_shift, &d.dr] {
                w.extend((v.len() as u32).to_le_bytes());
                w.extend(v.iter().map(|&b| b as u8));
            }
            w.extend((d.regs.len() as u32).to_le_bytes());
            for (k, v) in &d.regs {
                w.extend(k.to_le_bytes());
                w.extend((v.len() as u32).to_le_bytes());
                w.extend(v.iter().map(|&b| b as u8));
            }
        }
    }

    pub fn load(&mut self, r: &mut &[u8]) -> Result<(), String> {
        fn take<'a>(r: &mut &'a [u8], n: usize) -> Result<&'a [u8], String> {
            if r.len() < n { return Err("JTAG state truncated".into()); }
            let (a, b) = r.split_at(n);
            *r = b;
            Ok(a)
        }
        fn bits(r: &mut &[u8]) -> Result<Vec<bool>, String> {
            let n = u32::from_le_bytes(take(r, 4)?.try_into().unwrap()) as usize;
            Ok(take(r, n)?.iter().map(|&b| b != 0).collect())
        }
        let s = take(r, 2)?;
        use State::*;
        const ALL: [State; 16] = [Reset, Idle, SelectDr, CaptureDr, ShiftDr, Exit1Dr, PauseDr, Exit2Dr, UpdateDr, SelectIr, CaptureIr, ShiftIr, Exit1Ir, PauseIr, Exit2Ir, UpdateIr];
        self.stats = Scans::default();
        self.state = *ALL.get(s[0] as usize).ok_or("JTAG state")?;
        if s[1] > 1 { return Err("Invalid TAP clock".into()); }
        self.tck = s[1] != 0;
        for d in &mut self.devices {
            let i = u64::from_le_bytes(take(r, 8)?.try_into().unwrap());
            if i != u64::MAX && i.checked_shr(d.ir_len as u32).unwrap_or(0) != 0 {
                return Err("Invalid TAP instruction".into());
            }
            d.instr = (i != u64::MAX).then_some(i);
            d.ir_shift = bits(r)?;
            if (!d.ir_shift.is_empty() || matches!(self.state, CaptureIr | ShiftIr | PauseIr | Exit1Ir | Exit2Ir))
                && d.ir_shift.len() != d.ir_len {
                return Err("Invalid TAP instruction width".into());
            }
            d.dr = bits(r)?;
            if matches!(self.state, CaptureDr | ShiftDr | PauseDr | Exit1Dr | Exit2Dr) {
                let width = if d.bypass() { 1 } else if let Some(i) = d.instr {
                    d.lengths.get(&i).copied().unwrap_or(d.default_len)
                } else { 32 };
                if d.dr.len() != width { return Err("Invalid TAP data width".into()); }
            }
            let n = u32::from_le_bytes(take(r, 4)?.try_into().unwrap());
            d.regs.clear();
            for _ in 0..n {
                let k = u64::from_le_bytes(take(r, 8)?.try_into().unwrap());
                d.regs.insert(k, bits(r)?);
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn clock(j: &mut Jtag, tms: bool, tdi: bool) -> bool {
        j.set_pins(false, tms, tdi);
        let out = j.tdo();
        j.set_pins(true, tms, tdi);
        out
    }

    #[test]
    fn report_counts_only_clocked_bits_and_complete_scans() {
        let mut j = Jtag::new(vec![Device::new(4, None)]);
        // DR: shift one, pause two cycles, resume and shift two.
        for tms in [false, true, false, false, true, false, false, false, true, false, false, true, true] {
            clock(&mut j, tms, false);
        }
        assert_eq!(j.report(), "Video TAP DR=1 IR=0 DR3");
        // IR: save after one bit, finish with three more.
        for tms in [true, true, false, false, false] { clock(&mut j, tms, true); }
        let mut checkpoint = Vec::new();
        j.save(&mut checkpoint);
        for tms in [false, false, true, true] { clock(&mut j, tms, true); }
        assert_eq!(j.report(), "Video TAP DR=1 IR=1 DR3 IR4");
        let mut complete = Vec::new();
        j.save(&mut complete);
        j.load(&mut checkpoint.as_slice()).unwrap();
        for tms in [false, false, true, true] { clock(&mut j, tms, true); }
        assert_eq!(j.report(), "Video TAP DR=0 IR=0");
        let mut replay = Vec::new();
        j.save(&mut replay);
        assert_eq!(complete, replay);
    }

    #[test]
    fn idcodes_and_bypass_come_out_in_chain_order() {
        // TDI -> A (IDCODE 0x1234_5679) -> B (no IDCODE, BYPASS) -> TDO.
        let mut j = Jtag::new(vec![Device::new(4, Some(0x1234_5679)), Device::new(3, None)]);
        for _ in 0..5 { clock(&mut j, true, false); }
        for tms in [false, true, false, false] { clock(&mut j, tms, false); } // Idle, SelectDR, CaptureDR, ShiftDR
        let bits: Vec<bool> = (0..40).map(|_| clock(&mut j, false, true)).collect();
        assert!(!bits[0], "B's bypass bit captures 0");
        let id = bits[1..33].iter().enumerate().fold(0u32, |v, (i, &b)| v | (b as u32) << i);
        assert_eq!(id, 0x1234_5679);
        assert!(bits[33..].iter().all(|&b| b), "then TDI comes through");
    }

    #[test]
    fn instruction_capture_and_private_registers_keep_their_data() {
        let mut j = Jtag::new(vec![Device::new(5, Some(1))]);
        j.devices[0].lengths.insert(3, 8);
        for _ in 0..5 { clock(&mut j, true, false); }
        // To Shift-IR: Idle, SelectDR, SelectIR, CaptureIR, ShiftIR.
        for tms in [false, true, true, false, false] { clock(&mut j, tms, false); }
        let cap: Vec<bool> = (0..5).map(|i| clock(&mut j, i == 4, [true, true, false, false, false][i])).collect();
        assert_eq!(cap, [true, false, false, false, false], "IR captures ...01");
        for tms in [true, false] { clock(&mut j, tms, false); } // UpdateIR, Idle
        // Write 0xA5 into the 8-bit register of instruction 3, read it back.
        let scan = |j: &mut Jtag, v: u8| -> u8 {
            for tms in [true, false, false] { clock(j, tms, false); }
            let mut out = 0;
            for i in 0..8 {
                out |= (clock(j, i == 7, v >> i & 1 != 0) as u8) << i;
            }
            for tms in [true, false] { clock(j, tms, false); }
            out
        };
        scan(&mut j, 0xA5);
        assert_eq!(scan(&mut j, 0), 0xA5);
        let mut s = Vec::new();
        j.save(&mut s);
        let mut k = Jtag::new(vec![Device::new(5, Some(1))]);
        k.load(&mut s.as_slice()).unwrap();
        k.devices[0].lengths.insert(3, 8);
        assert_eq!(scan(&mut k, 0), 0);
    }
}
