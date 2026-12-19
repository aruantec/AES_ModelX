use aruanarcade::v60::Bus;
use aruanmodelx::{media::Set, model1::Machine};
use std::collections::BTreeMap;

struct Monitor<'a> {
    mem: &'a mut aruanmodelx::model1::Memory,
    stats: BTreeMap<(&'static str, u32), usize>,
}
impl Bus for Monitor<'_> {
    fn read_byte(&mut self, a: u32) -> Result<u8, String> {
        if (0xc00000..0xe00100).contains(&(a & 0xffffff)) {
            *self.stats.entry(("read", a)).or_default() += 1;
        }
        self.mem.read_byte(a)
    }
    fn write_byte(&mut self, a: u32, v: u8) -> Result<(), String> {
        if (0xc00000..0xe00100).contains(&(a & 0xffffff)) {
            *self.stats.entry(("write", a)).or_default() += 1;
        }
        self.mem.write_byte(a, v)
    }
    fn read_port(&mut self, a: u32, n: u8) -> Result<u32, String> {
        *self.stats.entry(("in", a)).or_default() += 1;
        self.mem.read_port(a, n)
    }
    fn write_port(&mut self, a: u32, n: u8, v: u32) -> Result<(), String> {
        *self.stats.entry(("out", a)).or_default() += 1;
        self.mem.write_port(a, n, v)
    }
}
fn main() -> Result<(), String> {
    let dir = std::env::args_os()
        .nth(1)
        .ok_or("expected Model1 directory")?;
    for entry in std::fs::read_dir(dir).map_err(|e| e.to_string())? {
        let p = entry.map_err(|e| e.to_string())?.path();
        if !p.extension().is_some_and(|s| s.eq_ignore_ascii_case("zip")) {
            continue;
        }
        let mut s = Set::open(&p)?;
        let name = p.file_stem().unwrap().to_string_lossy();
        let mut m = Machine::from_set(&mut s, 0)?;
        m.probe_blank_pin(std::env::var_os("MODELX_TEST_BLANK_PIN").is_some());
        let result = m.run(5_000_000);
        println!("{}", m.debug_report());
        if result.is_ok() && std::env::var_os("MODELX_IO").is_some() {
            let mut monitor = Monitor {
                mem: &mut m.mem,
                stats: BTreeMap::new(),
            };
            for _ in 0..100_000 {
                m.cpu.step(&mut monitor)?;
            }
            let mut events = monitor.stats.into_iter().collect::<Vec<_>>();
            events.sort_by_key(|e| std::cmp::Reverse(e.1));
            for ((op, address), count) in events.into_iter().take(6) {
                println!("{op} {address:08x} {count}");
            }
        }
        println!(
            "{name} retired {} stop {}",
            m.retired,
            result.err().unwrap_or_else(|| "instruction budget".into())
        );
    }
    Ok(())
}
