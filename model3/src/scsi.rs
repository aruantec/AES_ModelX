//! Step 1 PCI transfer controller. Reference: NCR 53C810 Data Manual
//! (May 1993), chapters 5 and 6. Only the local memory mover and its
//! interrupt/status interface are implemented. No attached SCSI targets.
use super::{Board, Bridge, VRAM_BASE};
const DSTAT: usize = 0x0c;
const ISTAT: usize = 0x14;
const DSP: usize = 0x2c;
const DMODE: usize = 0x38;
const DCNTL: usize = 0x3b;
const SSI: u8 = 8;
const SIR: u8 = 4;
const INVALID: u8 = 1;
const FAULT: u8 = 32;

pub(super) struct Controller {
    pub regs: [u8; 128],
    pub next: u64,
    pub moves: u64,
    pub faults: u64,
    pub last_transfer: Option<(u32, u32, usize)>,
}
impl Default for Controller {
    fn default() -> Self {
        Self {
            regs: [0; 128],
            next: u64::MAX,
            moves: 0,
            faults: 0,
            last_transfer: None,
        }
    }
}
impl Controller {
    pub fn read(&mut self, offset: usize, n: usize) -> u64 {
        let mut out = 0;
        for i in offset..offset + n {
            let b = match i {
                DSTAT => std::mem::take(&mut self.regs[DSTAT]) | 0x80,
                ISTAT => self.regs[ISTAT] | u8::from(self.regs[DSTAT] != 0),
                _ => self.regs[i],
            };
            out = out << 8 | u64::from(b);
        }
        out
    }
    /// An interrupt whose cause (DSTAT) the program has not read.
    pub fn waiting(&self) -> bool {
        self.regs[DSTAT] != 0
    }
    pub fn write(&mut self, offset: usize, n: usize, v: u64, clock: u64) {
        for j in 0..n {
            let i = offset + j;
            let b = (v >> (8 * (n - 1 - j))) as u8;
            match i {
                DSTAT => continue,
                ISTAT => {
                    if b & 0x40 != 0 {
                        *self = Self::default();
                    }
                    if b & 0x80 != 0 {
                        self.next = u64::MAX;
                        self.regs[DSTAT] |= 0x10;
                    }
                    self.regs[ISTAT] = b & 0x40;
                }
                DCNTL => {
                    self.regs[i] = b & !4;
                    if b & 4 != 0 {
                        self.next = clock.saturating_add(8);
                    }
                }
                _ => {
                    self.regs[i] = b;
                    if i == DSP + 3 && self.regs[DMODE] & 1 == 0 && self.regs[DCNTL] & 16 == 0 {
                        // Allow the programmed PCI fetch to complete. DCNTL
                        // can still switch to single step before it retires.
                        self.next = clock.saturating_add(64);
                    }
                }
            }
        }
    }
}
pub(super) fn offset(bridge: Bridge, step15: bool, a: u32, n: usize) -> Option<usize> {
    if bridge != Bridge::Mpc105 {
        return None;
    }
    // The early driving board exposes the script registers through
    // both the PCI memory aperture and the host I/O aperture. The latter
    // carries the same DSP, DCNTL and ISTAT accesses on older revisions.
    let base = match (step15, a >> 24) {
        (true, 0xf9) => 0xf900_0000,
        (true, _) => 0xc100_0000,
        _ => 0xc000_0000,
    };
    let off = a.checked_sub(base)? as usize;
    (off + n <= 128).then_some(off)
}

fn word(mem: &[u8], p: usize) -> u32 {
    u32::from_le_bytes(mem[p..p + 4].try_into().unwrap())
}
impl Board {
    // Limit each service to a single request. A bad chain can never
    // spin the host, and programmed single-stepping waits for another STD.
    #[cold]
    pub(super) fn service_scsi(&mut self) {
        self.scsi.next = u64::MAX;
        let p = word(&self.scsi.regs, DSP) as usize;
        let status = if p & 3 != 0 || p + 8 > self.ram.len() {
            FAULT
        } else {
            let command = word(&self.ram, p);
            let arg = word(&self.ram, p + 4);
            let opcode = command >> 24;
            let size = if opcode == 0xc0 { 12 } else { 8 };
            self.scsi.regs[DSP..DSP + 4].copy_from_slice(&((p + size) as u32).to_le_bytes());
            self.scsi.regs[0x24..0x28].copy_from_slice(&command.to_le_bytes());
            self.scsi.regs[0x30..0x34].copy_from_slice(&arg.to_le_bytes());
            match opcode {
                0xc0 if p + 12 <= self.ram.len() => {
                    let dst = word(&self.ram, p + 8);
                    let n = (command & 0xff_ffff) as usize;
                    self.scsi.last_transfer = Some((arg, dst, n));
                    if self.transfer(arg, dst, n) {
                        self.scsi.moves += 1;
                        self.scsi.regs[0x24..0x27].fill(0);
                        self.scsi.regs[0x28..0x2c]
                            .copy_from_slice(&dst.wrapping_add(n as u32).to_le_bytes());
                        0
                    } else {
                        FAULT
                    }
                }
                0xc0 => FAULT,
                0x98 if command & 0x00ff_ffff == 0x080000 => SIR,
                _ => INVALID,
            }
        };
        if status & (FAULT | INVALID) != 0 {
            self.scsi.faults += 1;
        }
        if status != 0 {
            self.scsi.regs[DSTAT] |= status;
        } else if self.scsi.regs[DCNTL] & 16 != 0 {
            self.scsi.regs[DSTAT] |= SSI;
            // Single-step completions are seen at the host bridge even
            // when the script interrupt enable is clear. Use the same
            // provisional PCI burst latency as the later DMA engine.
            let words = self
                .scsi
                .last_transfer
                .map_or(0, |(_, _, n)| (n as u64).div_ceil(4));
            self.dma_at = self.serial_cycle + self.bus_cycles(200 + words);
        } else {
            self.scsi.next = self.serial_cycle.saturating_add(8);
        }
    }
    fn transfer(&mut self, src: u32, dst: u32, n: usize) -> bool {
        let source = src as usize;
        let dest = dst as usize;
        if source + n <= self.ram.len() && dest + n <= self.ram.len() {
            self.ram.copy_within(source..source + n, dest);
            return true;
        }
        // Forward aligned PCI bursts through the same device decode as
        // CPU writes. Treat the transfer as bytes, independent of DSP endianness.
        if (0x80000000..0xa0000000).contains(&dest)
            && dest + n <= 0xa0000000
            && source + n <= self.ram.len()
            && (dest | source | n) & 3 == 0
        {
            for i in (0..n).step_by(4) {
                let v =
                    u32::from_be_bytes(self.ram[source + i..source + i + 4].try_into().unwrap());
                self.write_n(dst + i as u32, 4, u64::from(v));
            }
            return true;
        }
        let Some(off) = dst.checked_sub(VRAM_BASE).map(|v| v as usize) else {
            return false;
        };
        let Some(from) = self.ram.get(source..source + n) else {
            return false;
        };
        let Some(to) = self.vram.get_mut(off..off + n) else {
            return false;
        };
        to.copy_from_slice(from);
        true
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::ppc::Bus;
    #[test]
    fn step15_controller_does_not_alias_link_ram() {
        let mut b = Board::new(vec![0; 2 << 20]);
        b.step15 = true;
        b.write32(0xc100002c, 0x80051000);
        b.write32(0xc000002c, 0);
        assert_eq!(b.read32(0xc100002c), 0x80051000);
        assert_eq!(b.read32(0xf900002c), 0x80051000);
        b.write8(0xf900003b, 0x14);
        assert_eq!(b.read8(0xc100003b), 0x10);
        assert_eq!(offset(Bridge::Mpc105, true, 0xf900007f, 2), None);
        assert_eq!(offset(Bridge::Mpc106, true, 0xf9000000, 4), None);
        assert_eq!(offset(Bridge::Mpc105, false, 0xf9000000, 4), None);
        assert_eq!(offset(Bridge::Mpc105, true, 0xc100007f, 2), None);
        assert_eq!(offset(Bridge::Mpc106, false, 0xc1000000, 4), None);
    }
    #[test]
    fn step_mode_can_be_armed_during_the_first_fetch() {
        let mut b = Board::new(vec![0; 2 << 20]);
        b.ram[..4].copy_from_slice(&0xc0000004_u32.to_le_bytes());
        b.ram[4..8].copy_from_slice(&0x100_u32.to_le_bytes());
        b.ram[8..12].copy_from_slice(&0x200_u32.to_le_bytes());
        b.write32(0xc000002c, 0);
        b.advance_serial(16);
        b.write8(0xc000003b, 0x14);
        b.advance_serial(32);
        b.advance_serial(100);
        assert_eq!(b.scsi.moves, 1);
        assert_eq!(b.scsi.faults, 0);
        assert_eq!(b.read8(0xc000000c), 0x88);
        assert_eq!(b.read32(0xc000002c), 12_u32.swap_bytes());
    }
    #[test]
    fn bridge_signals_burst_completion_once_even_with_script_irq_masked() {
        let mut b = Board::new(vec![0; 2 << 20]);
        b.irq.mask = b.dma_irq;
        b.ram[..4].copy_from_slice(&0xc0000040_u32.to_le_bytes());
        b.ram[4..8].copy_from_slice(&0x100_u32.to_le_bytes());
        b.ram[8..12].copy_from_slice(&0x200_u32.to_le_bytes());
        b.write32(0xc000002c, 0);
        b.write8(0xc000003b, 0x14);
        b.advance_serial(8);
        b.advance_serial(223);
        assert!(!b.irq_line());
        b.advance_serial(224);
        assert!(b.irq_line());
        assert_eq!(b.read8(0xf0100018), b.dma_irq);
        b.advance_serial(225);
        assert!(!b.irq_line());
        assert_eq!(b.read8(0xc000000c), 0x88);
    }
    #[test]
    fn a_late_acknowledge_does_not_lose_the_next_completion() {
        // Scud Race restarts the chip and reads the interrupt status of the
        // transfer before only when the new one is already done.
        let mut b = Board::new(vec![0; 2 << 20]);
        b.irq.mask = b.dma_irq;
        b.ram[..4].copy_from_slice(&0xc0000040_u32.to_le_bytes());
        b.ram[4..8].copy_from_slice(&0x100_u32.to_le_bytes());
        b.ram[8..12].copy_from_slice(&0x200_u32.to_le_bytes());
        b.write32(0xc000002c, 0);
        b.write8(0xc000003b, 0x14);
        b.advance_serial(8);
        b.advance_serial(224);
        assert_eq!(b.read8(0xf0100018), b.dma_irq);
        assert!(!b.irq_line());
        b.advance_serial(424);
        assert!(b.irq_line(), "still unread at the chip");
        // Once the program has read the chip there is nothing to repeat.
        assert_eq!(b.read8(0xf0100018), b.dma_irq);
        assert_eq!(b.read8(0xc000000c), 0x88);
        b.advance_serial(900);
        assert!(!b.irq_line());
    }
    #[test]
    fn pci_single_step_moves_bytes_then_acknowledges_interrupt() {
        let mut b = Board::new(vec![0; 2 << 20]);
        let base = 0xc0000000;
        b.ram[0x100..0x104].copy_from_slice(&0xc0000004_u32.to_le_bytes());
        b.ram[0x104..0x108].copy_from_slice(&0x200_u32.to_le_bytes());
        b.ram[0x108..0x10c].copy_from_slice(&0x300_u32.to_le_bytes());
        b.ram[0x10c..0x110].copy_from_slice(&0x98080000_u32.to_le_bytes());
        b.write32(0x200, 0x12345678);
        b.write8(base + 0x38, 1);
        b.write32(base + 0x2c, 0x00010000);
        b.advance_serial(50);
        assert_eq!(b.read32(0x300), 0);
        b.write8(base + 0x3b, 0x14);
        b.advance_serial(100);
        assert_eq!(b.read32(0x300), 0x12345678);
        assert_eq!(b.read8(base + 0x14), 1);
        assert_eq!(b.read8(base + 0x0c), 0x88);
        assert_eq!(b.read8(base + 0x14), 0);
        b.write8(base + 0x3b, 0x14);
        b.advance_serial(200);
        assert_eq!(b.read8(base + 0x0c), 0x84);
        b.write32(base + 0x2c, 0xffffffff);
        b.write8(base + 0x3b, 0x14);
        b.advance_serial(300);
        assert_eq!(b.read8(base + 0x0c), 0xa0);
        assert!(b.transfer(0x200, 0x9c000000, 4));
        // Video board writes are kept by the Real3D capture.
        assert_eq!(b.real3d.word(0x9c000000), 0x12345678);
        assert!(!b.transfer(0x200, 0x9ffffffc, 8));
    }
}
