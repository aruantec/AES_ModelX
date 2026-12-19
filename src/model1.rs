//! V60 reset board. Shares the owner's CPU through its public interface.
use crate::media::{Board, Set};
use aruanarcade::v60::{Bus, Cpu};
pub fn program(set: &mut Set, revision: usize) -> Result<Vec<u8>, String> {
    if set.board != Some(Board::Model1) {
        return Err("Expected Model 1 layout".into());
    }
    let candidates = set.programs();
    let ids = candidates.get(revision).ok_or("Missing Model 1 program")?;
    let a = set.read(ids[0])?;
    if ids.len() == 1 {
        return Ok(a);
    }
    let b = set.read(ids[1])?;
    if a.len() != b.len() {
        return Err("Different lane sizes".into());
    }
    Ok([a, b].concat())
}
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Memory {
    #[serde(skip)]
    rom: Vec<u8>,
    ram: Vec<u8>,
    video: Vec<u8>,
    tile_ram: Vec<u8>,
    secondary: Vec<u8>,
    outputs: Vec<u8>,
    map: Vec<u8>,
    palette: Vec<u8>,
    lists: Vec<u8>,
    #[serde(skip)]
    banks: Vec<Vec<u8>>,

    cabinet: [u8; 32],
    // Register writes observed during reset. IRQ timing still needs verification.
    control: [u8; 32],
    serial: crate::serial::Serial,
    io: [u8; 32],
    #[serde(skip)]
    vblank: bool,
    #[serde(skip)]
    probe_blank_pin: bool,
}
impl Bus for Memory {
    fn read_port(&mut self, port: u32, width: u8) -> Result<u32, String> {
        match port & 0xffffff {
            a @ (0xc10000 | 0xc10002) => Ok(self.serial.read(a & 2 != 0) as u32),
            0xd80000..=0xd8001f => Ok(self.io[(port & 31) as usize] as u32),
            0x400000..=0x43ffff => {
                let mut value = 0;
                for i in 0..width {
                    value |= u32::from(self.read_byte(port.wrapping_add(i as u32))?) << (i * 8);
                }
                Ok(value)
            }
            _ => Err(format!("unmapped input {port:08x}")),
        }
    }
    fn write_port(&mut self, port: u32, width: u8, value: u32) -> Result<(), String> {
        match port & 0xffffff {
            a @ (0xc10000 | 0xc10002) => {
                self.serial.write(a & 2 != 0, value as u8);
                Ok(())
            }
            0xd80000..=0xd8001f => {
                self.io[(port & 31) as usize] = value as u8;
                Ok(())
            }
            0x400000..=0x43ffff => {
                for i in 0..width {
                    self.write_byte(port.wrapping_add(i as u32), (value >> (i * 8)) as u8)?;
                }
                Ok(())
            }
            _ => Err(format!("unmapped output {port:08x}")),
        }
    }
    fn read_byte(&mut self, addr: u32) -> Result<u8, String> {
        let a = addr & 0xffffff;
        if (0xc00200..0xc00400).contains(&a) {
            return Ok(self.outputs[0x80 + (a - 0xc00200) as usize]);
        }
        if a >= 0xf00000 || a < 0x100000 {
            return Ok(self.rom[(a as usize) & (self.rom.len() - 1)]);
        }
        if (0x600000..0x620000).contains(&a) {
            return Ok(self.lists[(a - 0x600000) as usize]);
        }
        if (0x100000..0x400000).contains(&a) {
            let bank = ((a >> 20) - 1) as usize;
            if let Some(b) = self
                .banks
                .get(bank)
                .and_then(|b| b.get((a & 0xfffff) as usize))
            {
                return Ok(*b);
            }
            // An unpopulated pair leaves both data lanes high.
            return Ok(0xff);
        }
        if (0x700000..0x710000).contains(&a) {
            return Ok(self.palette[(a - 0x700000) as usize]);
        }
        if (0x400000..0x440000).contains(&a) {
            return Ok(self.ram[(a - 0x400000) as usize]);
        }
        if self.probe_blank_pin && a == 0xdc0000 {
            return Ok((self.outputs[0x60] & !1) | u8::from(self.vblank));
        }
        if (0xdc0000..0xdc0020).contains(&a) {
            return Ok(self.outputs[0x60 + (a & 31) as usize]);
        }
        if (0xe00000..0xe00020).contains(&a) {
            return Ok(self.control[(a & 31) as usize]);
        }
        if (0xc40000..0xc40020).contains(&a) || (0xd80000..0xd80020).contains(&a) {
            return Ok(self.io[(a & 31) as usize]);
        }
        if (0x680000..0x700000).contains(&a) {
            return Ok(self.video[(a - 0x680000) as usize]);
        }
        if (0xc00000..0xc00020).contains(&a) {
            return Ok(self.cabinet[(a & 31) as usize]);
        }
        if (0x900000..0xa00000).contains(&a) {
            return Ok(self.tile_ram[(a & 0xfffff) as usize]);
        }
        if (0x500000..0x580000).contains(&a) {
            return Ok(self.secondary[(a - 0x500000) as usize]);
        }
        if (0xc00020..0xc00080).contains(&a) {
            return Ok(self.outputs[(a - 0xc00020) as usize]);
        }
        if (0x740000..0x800000).contains(&a) {
            return Ok(self.map[(a & 0x3ffff) as usize]);
        }
        Err(format!("unmapped read {a:06x}"))
    }
    fn write_byte(&mut self, addr: u32, value: u8) -> Result<(), String> {
        let a = addr & 0xffffff;
        if (0xc00200..0xc00400).contains(&a) {
            self.outputs[0x80 + (a - 0xc00200) as usize] = value;
            return Ok(());
        }
        if a >= 0xf00000 || a < 0x400000 {
            // ROM data lanes do not accept writes.
            return Ok(());
        }
        if (0x600000..0x620000).contains(&a) {
            self.lists[(a - 0x600000) as usize] = value;
            return Ok(());
        }
        if (0x700000..0x710000).contains(&a) {
            self.palette[(a - 0x700000) as usize] = value;
            return Ok(());
        }
        if (0x400000..0x440000).contains(&a) {
            self.ram[(a - 0x400000) as usize] = value;
            return Ok(());
        }
        if (0xdc0000..0xdc0020).contains(&a) {
            self.outputs[0x60 + (a & 31) as usize] = value;
            return Ok(());
        }
        if (0xe00000..0xe00020).contains(&a) {
            self.control[(a & 31) as usize] = value;
            return Ok(());
        }
        if (0xc40000..0xc40020).contains(&a) || (0xd80000..0xd80020).contains(&a) {
            self.io[(a & 31) as usize] = value;
            return Ok(());
        }
        if (0x680000..0x700000).contains(&a) {
            self.video[(a - 0x680000) as usize] = value;
            return Ok(());
        }
        if (0xc00000..0xc00020).contains(&a) {
            self.cabinet[(a & 31) as usize] = value;
            return Ok(());
        }
        if (0x900000..0xa00000).contains(&a) {
            self.tile_ram[(a & 0xfffff) as usize] = value;
            return Ok(());
        }
        if (0x500000..0x580000).contains(&a) {
            self.secondary[(a - 0x500000) as usize] = value;
            return Ok(());
        }
        if (0xc00020..0xc00080).contains(&a) {
            self.outputs[(a - 0xc00020) as usize] = value;
            return Ok(());
        }
        if (0x740000..0x800000).contains(&a) {
            self.map[(a & 0x3ffff) as usize] = value;
            return Ok(());
        }
        Err(format!("unmapped write {:06x}", addr & 0xffffff))
    }
}
// Provisional active and blank intervals in retired V60 instructions.
const FRAME_TICKS: u64 = 266_667;
const ACTIVE_TICKS: u64 = 240_000;
pub struct Machine {
    pub cpu: Cpu,
    pub mem: Memory,
    pub retired: u64,
}
impl Machine {
    pub fn new(rom: Vec<u8>) -> Result<Self, String> {
        if !matches!(rom.len(), 0x40000 | 0x80000 | 0x100000) {
            return Err("Invalid boot ROM size".into());
        }
        Ok(Self {
            cpu: Cpu::default(),
            mem: Memory {
                rom,
                ram: vec![0; 0x40000],
                video: vec![0; 0x80000],
                tile_ram: vec![0; 0x100000],
                secondary: vec![0; 0x80000],
                outputs: vec![0; 0x280],
                map: vec![0; 0x40000],
                palette: vec![0; 0x10000],
                lists: vec![0; 0x20000],
                banks: Vec::new(),
                cabinet: [0xff; 32],
                control: [0; 32],
                serial: Default::default(),
                io: [0; 32],
                vblank: false,
                probe_blank_pin: false,
            },
            retired: 0,
        })
    }
    pub fn from_set(set: &mut Set, revision: usize) -> Result<Self, String> {
        let mut m = Self::new(program(set, revision)?)?;
        for (prefix, slot) in [
            ("epr", 14),
            ("mpr", 6),
            ("mpr", 8),
            ("mpr", 10),
            ("mpr", 12),
        ] {
            let lane = |id| {
                set.chips.iter().position(|c| {
                    c.name.starts_with(prefix)
                        && c.name.ends_with(&format!(".{id}"))
                        && c.bytes == 0x80000
                })
            };
            let bank = match (lane(slot), lane(slot + 1)) {
                (Some(i), Some(j)) => set
                    .read(i)?
                    .into_iter()
                    .zip(set.read(j)?)
                    .flat_map(|(lo, hi)| [lo, hi])
                    .collect(),
                _ => Vec::new(),
            };
            m.mem.banks.push(bank);
        }
        Ok(m)
    }
    pub fn render_tiles(&self, frame: &mut [u32]) -> Result<(), String> {
        let (chars, map) = self.mem.tile_ram.split_at(0x80000);
        crate::video::tile_layers(map, chars, &self.mem.palette, frame)
    }
    fn media_id(&self) -> u32 {
        let mut h = crc32fast::Hasher::new();
        for bank in std::iter::once(&self.mem.rom).chain(&self.mem.banks) {
            h.update(&(bank.len() as u32).to_le_bytes());
            h.update(bank);
        }
        h.finalize()
    }
    pub fn save_state(&self) -> Result<Vec<u8>, String> {
        use bincode::Options;
        let words = self.cpu.snapshot_words();
        let data = bincode::DefaultOptions::new()
            .with_fixint_encoding()
            .serialize(&(words.as_slice(), self.retired, &self.mem))
            .map_err(|e| e.to_string())?;
        crate::state::pack(1, 1, self.media_id(), &data)
    }
    pub fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        use bincode::Options;
        const MAX: usize = 4 * 1024 * 1024;
        let data = crate::state::unpack(1, 1, self.media_id(), bytes, MAX)?;
        let (words, retired, mut mem): (Vec<u32>, u64, Memory) = bincode::DefaultOptions::new()
            .with_fixint_encoding()
            .with_limit(MAX as u64)
            .reject_trailing_bytes()
            .deserialize(data)
            .map_err(|e| e.to_string())?;
        let regs: &[u32; 63] = words
            .as_slice()
            .try_into()
            .map_err(|_| "Invalid V60 register set")?;
        let sizes = |m: &Memory| {
            [
                m.ram.len(),
                m.video.len(),
                m.tile_ram.len(),
                m.secondary.len(),
                m.outputs.len(),
                m.map.len(),
                m.palette.len(),
                m.lists.len(),
            ]
        };
        if mem.tile_ram.len() == 0x40000 && mem.outputs.len() == 0x60 {
            mem.tile_ram.resize(0x80000, 0);
            mem.outputs.resize(0x80, 0);
        }
        if mem.tile_ram.len() == 0x80000 {
            mem.tile_ram.resize(0x100000, 0);
        }
        if mem.outputs.len() == 0x80 {
            mem.outputs.resize(0x280, 0);
        }
        if sizes(&mem) != sizes(&self.mem) {
            return Err("Invalid board memory sizes".into());
        }
        mem.rom = std::mem::take(&mut self.mem.rom);
        mem.banks = std::mem::take(&mut self.mem.banks);
        self.cpu.restore_words(regs);
        self.retired = retired;
        mem.probe_blank_pin = self.mem.probe_blank_pin;
        mem.vblank = retired % FRAME_TICKS >= ACTIVE_TICKS;
        self.mem = mem;
        Ok(())
    }
    pub fn debug_report(&self) -> String {
        let m = &self.mem;
        let mut out = format!("pc={:08x} tx={}", self.cpu.pc, m.serial.transmitted);
        out += &format!(
            " psw={:x} irq={:x?} io={:x?}",
            self.cpu.psw, m.control, m.io
        );
        for (addr, block) in [
            (0x500000, &m.secondary),
            (0x600000, &m.lists),
            (0x680000, &m.video),
            (0x700000, &m.palette),
            (0x740000, &m.map),
            (0x900000, &m.tile_ram),
        ] {
            for (i, p) in block.chunks(0x10000).enumerate() {
                let n = p.iter().filter(|v| **v != 0).count();
                if n > 0 {
                    out += &format!(" {:x}={n}", addr + i * 0x10000);
                }
            }
        }
        out
    }
    pub fn set_inputs(&mut self, keys: u16, steering: u8) {
        self.mem.cabinet[0] = !(keys as u8);
        self.mem.cabinet[2] = !((keys >> 8) as u8);
        self.mem.cabinet[4] = steering;
    }
    /// Timing probe only. This bit releases reset polling, but the
    /// downstream bus sequence is inconsistent with a simple VBLANK.
    pub fn probe_blank_pin(&mut self, enable: bool) {
        self.mem.probe_blank_pin = enable;
    }
    pub fn run_frame(&mut self) -> Result<(), String> {
        self.run(FRAME_TICKS as u32)
    }
    pub fn run(&mut self, steps: u32) -> Result<(), String> {
        let mut left = u64::from(steps);
        while left > 0 {
            let at = self.retired % FRAME_TICKS;
            self.mem.vblank = at >= ACTIVE_TICKS;
            let end = if self.mem.vblank {
                FRAME_TICKS
            } else {
                ACTIVE_TICKS
            };
            let count = left.min(end - at);
            for _ in 0..count {
                self.cpu.step(&mut self.mem)?;
                self.retired += 1;
                self.mem.serial.take_tx();
            }
            left -= count;
        }
        self.mem.vblank = self.retired % FRAME_TICKS >= ACTIVE_TICKS;
        Ok(())
    }
}
#[cfg(test)]
#[test]
fn shared_io_and_ram_ports() {
    let mut m = Machine::new(vec![0; 0x40000]).unwrap();
    m.mem.write_port(0x40001c, 4, 0x44332211).unwrap();
    assert_eq!(m.mem.read_port(0x40001d, 2).unwrap(), 0x3322);
    m.mem.write_port(0xd80010, 1, 6).unwrap();
    assert_eq!(m.mem.read_byte(0xd80010).unwrap(), 6);
    m.probe_blank_pin(true);
    m.mem.vblank = true;
    assert_eq!(m.mem.read_byte(0xdc0000).unwrap() & 1, 1);
    m.mem.vblank = false;
    assert_eq!(m.mem.read_byte(0xdc0000).unwrap() & 1, 0);
    m.mem.write_byte(0xdc0001, 7).unwrap();
    assert_eq!(m.mem.read_byte(0xdc0001).unwrap(), 7);
    assert_eq!(m.mem.read_byte(0x100000).unwrap(), 0xff);
    m.mem.write_byte(0x900001, 0x33).unwrap();
    m.mem.write_byte(0x980001, 0xab).unwrap();
    assert_eq!(m.mem.read_byte(0x900001).unwrap(), 0x33);
    assert_eq!(m.mem.read_byte(0x980001).unwrap(), 0xab);
    m.set_inputs(0x401, 127);
    assert_eq!(m.mem.read_byte(0xc00000).unwrap(), 0xfe);
    assert_eq!(m.mem.read_byte(0xc00002).unwrap(), 0xfb);
}

#[cfg(test)]
#[test]
fn restores_cpu_and_board_only_for_same_media() {
    let mut m = Machine::new(vec![0; 0x40000]).unwrap();
    m.mem.banks.push(vec![1; 0x100000]);
    m.mem.write_byte(0x680010, 0x33).unwrap();
    m.cpu.pc = 0x40;
    m.retired = 60;
    let state = m.save_state().unwrap();
    m.mem.write_byte(0x680010, 0x44).unwrap();
    m.cpu.pc = 0x100;
    m.retired = 61;
    m.mem.banks[0][0] = 2;
    assert!(m.load_state(&state).is_err());
    m.mem.banks[0][0] = 1;
    assert!(m.load_state(&state[0..state.len() - 1]).is_err());
    assert_eq!(m.cpu.pc, 0x100);
    assert_eq!(m.mem.read_byte(0x680010).unwrap(), 0x44);
    m.load_state(&state).unwrap();
    assert_eq!(m.cpu.pc, 0x40);
    assert_eq!(m.retired, 60);
    assert_eq!(m.mem.read_byte(0x680010).unwrap(), 0x33);
    assert_eq!(m.save_state().unwrap(), state);
}
