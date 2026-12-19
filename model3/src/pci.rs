//! The PCI host bridge's configuration mechanism, from Motorola's public
//! MPC105 and MPC106 user's manuals: a CONFIG_ADDR register (bit 31
//! enable, bus 23-16, device 15-11, function 10-8, register 7-2) and a
//! CONFIG_DATA window through which the selected device's configuration
//! space is read and written. PCI is little-endian: the register's byte
//! at offset n of the window is configuration byte (register + n), so the
//! big-endian CPU sees a 32-bit value byte-swapped (software uses the
//! byte-reversed loads and stores).
//!
//! Measured (black-box reset runs, see `board`): the 512 KiB-chip boards
//! (steps 1.x) use a CONFIG_ADDR / CONFIG_DATA pair at 0xF080_0000 /
//! 0xF0C0_0000, the 2 MiB-chip boards (steps 2.x) the MPC106's address
//! map B pair at 0xFEC0_0000 / 0xFEE0_0000; boards try both.
//!
//! The bridge itself answers as bus 0 device 0. Other devices are added
//! as they are measured; an empty slot reads 0xFFFF_FFFF.

/// Which bridge the board carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bridge {
    /// MPC105 (device ID 0x0001).
    Mpc105,
    /// MPC106 (device ID 0x0002).
    Mpc106,
}

/// One device's 256-byte configuration space with a write mask (bits
/// software may change).
#[derive(Clone)]
pub struct Config {
    pub bytes: [u8; 256],
    pub writable: [u8; 256],
}

impl Config {
    fn set16(&mut self, at: usize, v: u16) {
        self.bytes[at..at + 2].copy_from_slice(&v.to_le_bytes());
    }
}

#[derive(Clone)]
pub struct Pci {
    pub bridge: Bridge,
    /// CONFIG_ADDR as the bridge holds it (little-endian value).
    pub addr: u32,
    pub host: Config,
    /// Configuration accesses seen (for the debug report).
    pub reads: u64,
    pub writes: u64,
    /// The first configuration data accesses: (write, CONFIG_ADDR, value).
    pub log: Vec<(bool, u32, u64)>,
    /// Other devices on bus 0: (device number, configuration space).
    pub devices: Vec<(u32, Config)>,
}

impl Config {
    /// A plain device: vendor / device ID, class code, one memory BAR the
    /// size of `bar_size` (power of two), command register writable.
    pub fn device(vendor: u16, device: u16, class: u32, bar_size: u32) -> Self {
        let mut c = Config { bytes: [0; 256], writable: [0; 256] };
        c.set16(0x00, vendor);
        c.set16(0x02, device);
        c.bytes[0x09..0x0C].copy_from_slice(&class.to_le_bytes()[..3]);
        for i in [0x04, 0x05, 0x0C, 0x0D, 0x3C] {
            c.writable[i] = 0xFF;
        }
        if bar_size != 0 {
            let mask = !(bar_size - 1);
            c.writable[0x10..0x14].copy_from_slice(&(mask & !0xF).to_le_bytes());
        }
        c
    }
}

const MOTOROLA: u16 = 0x1057;

impl Pci {
    pub fn new(bridge: Bridge) -> Self {
        let mut host = Config { bytes: [0; 256], writable: [0; 256] };
        host.set16(0x00, MOTOROLA);
        host.set16(0x02, if bridge == Bridge::Mpc105 { 0x0001 } else { 0x0002 });
        // Command: memory space + bus master; status: per the manuals'
        // reset values (fast back-to-back capable).
        host.set16(0x04, 0x0006);
        host.set16(0x06, 0x0080);
        // Class code: host bridge (0x06_00_00).
        host.bytes[0x0B] = 0x06;
        // Writable: command / status (low bytes), cache line size, latency
        // timer, and the memory-controller / processor-interface block at
        // 0x40-0xFF that firmware programs.
        for i in [0x04, 0x05, 0x0C, 0x0D] {
            host.writable[i] = 0xFF;
        }
        for i in 0x40..0x100 {
            host.writable[i] = 0xFF;
        }
        Pci { bridge, addr: 0, host, reads: 0, writes: 0, log: Vec::new(), devices: Vec::new() }
    }

    /// The configuration space selected by CONFIG_ADDR, if a device is
    /// there (bus 0 device 0 = the bridge).
    fn selected(&mut self) -> Option<&mut Config> {
        if self.addr & 0x8000_0000 == 0 {
            return None;
        }
        let bus = (self.addr >> 16) & 0xFF;
        let device = (self.addr >> 11) & 31;
        let function = (self.addr >> 8) & 7;
        if bus != 0 || function != 0 {
            return None;
        }
        if device == 0 {
            return Some(&mut self.host);
        }
        self.devices.iter_mut().find(|d| d.0 == device).map(|d| &mut d.1)
    }

    /// CPU write of `n` bytes (big-endian value `v`) at offset `off` of the
    /// CONFIG_ADDR register.
    pub fn write_addr(&mut self, off: u32, n: usize, v: u64) {
        let mut b = self.addr.to_le_bytes();
        for i in 0..n {
            let at = (off as usize + i) & 3;
            b[at] = (v >> (8 * (n - 1 - i))) as u8;
        }
        self.addr = u32::from_le_bytes(b) & !3;
    }

    pub fn read_addr(&self, off: u32, n: usize) -> u64 {
        let b = self.addr.to_le_bytes();
        (0..n).fold(0, |v, i| v << 8 | b[(off as usize + i) & 3] as u64)
    }

    /// CPU read of `n` bytes at offset `off` of the CONFIG_DATA window.
    pub fn read_data(&mut self, off: u32, n: usize) -> u64 {
        self.reads += 1;
        let reg = (self.addr & 0xFC) as usize;
        let v = match self.selected() {
            Some(c) => (0..n).fold(0, |v, i| v << 8 | c.bytes[(reg + ((off as usize + i) & 3)) & 0xFF] as u64),
            None => (0..n).fold(0, |v, _| v << 8 | 0xFF),
        };
        if self.log.len() < 200 {
            self.log.push((false, self.addr | off, v));
        }
        v
    }

    pub fn write_data(&mut self, off: u32, n: usize, v: u64) {
        self.writes += 1;
        if self.log.len() < 200 {
            self.log.push((true, self.addr | off, v));
        }
        let reg = (self.addr & 0xFC) as usize;
        if let Some(c) = self.selected() {
            for i in 0..n {
                let at = (reg + ((off as usize + i) & 3)) & 0xFF;
                let byte = (v >> (8 * (n - 1 - i))) as u8;
                c.bytes[at] = (c.bytes[at] & !c.writable[at]) | (byte & c.writable[at]);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_bridge_answers_as_device_0_byte_swapped() {
        let mut p = Pci::new(Bridge::Mpc106);
        // Software writes 0x8000_0000 with a byte-reversed store: the CPU
        // puts 0x0000_0080 on the bus.
        p.write_addr(0, 4, 0x0000_0080);
        assert_eq!(p.addr, 0x8000_0000);
        // A plain 32-bit load of CONFIG_DATA sees vendor / device swapped.
        assert_eq!(p.read_data(0, 4), 0x5710_0200);
        assert_eq!(u32::swap_bytes(p.read_data(0, 4) as u32), 0x0002_1057);
        // Byte reads walk the little-endian register.
        assert_eq!(p.read_data(2, 1), 0x02);
        // Another device slot is empty.
        p.write_addr(0, 4, u32::swap_bytes(0x8000_0800) as u64);
        assert_eq!(p.read_data(0, 4), 0xFFFF_FFFF);
        // Writable registers keep what software writes, read-only ones not.
        p.write_addr(0, 4, u32::swap_bytes(0x8000_00A8) as u64);
        p.write_data(0, 4, u32::swap_bytes(0x1234_5678) as u64);
        assert_eq!(u32::swap_bytes(p.read_data(0, 4) as u32), 0x1234_5678);
        p.write_addr(0, 4, u32::swap_bytes(0x8000_0000) as u64);
        p.write_data(0, 4, 0);
        assert_eq!(u32::swap_bytes(p.read_data(0, 4) as u32), 0x0002_1057);
        assert_eq!(Pci::new(Bridge::Mpc105).host.bytes[2], 0x01);
    }
}
