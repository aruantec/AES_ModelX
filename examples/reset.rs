use aruanmodelx::{media::Set, model2::*};
fn main() {
    let cycles = std::env::var("MODELX_BUDGET")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(2000000);
    for path in std::env::args_os().skip(1) {
        let dir = std::path::Path::new(&path);
        for entry in std::fs::read_dir(dir).unwrap().flatten() {
            let p = entry.path();
            if !p.extension().is_some_and(|s| s.eq_ignore_ascii_case("zip")) {
                continue;
            }
            let mut s = Set::open(&p).unwrap();
            let mut failed = 0;
            let name = p.file_stem().unwrap().to_string_lossy();
            if let Ok(only) = std::env::var("MODELX_ONLY")
                && !only.split(',').any(|s| s == name)
            {
                continue;
            }
            for i in 0..s.programs().len() {
                match Machine::from_set(&mut s, i) {
                    Ok(mut m) => {
                        m.mem.diagnostic = std::env::var_os("MODELX_TRACE").is_some();
                        if std::env::var_os("MODELX_REBOOT").is_some() {
                            let _ = m.run(cycles);
                            let mut next = Machine::from_set(&mut s, i).unwrap();
                            next.mem.restore_backup(m.mem.backup_ram()).unwrap();
                            next.mem.diagnostic = m.mem.diagnostic;
                            m = next;
                        }
                        let result = m.run(cycles);
                        if std::env::var_os("MODELX_IRQ").is_some() {
                            eprintln!(
                                "{name} frames={} accepted={} pcctl={:x} irq={:x}/{:x} bram={} writes={:x?}",
                                m.frames,
                                m.interrupts,
                                m.cpu.pc,
                                m.mem.irq_pending(),
                                m.mem.irq_enable(),
                                m.mem.backup_ram().iter().filter(|v| **v != 0).count(),
                                m.mem.irq_writes
                            );
                        }
                        if std::env::var_os("MODELX_VIDEO").is_some() {
                            let ram = m.mem.video_ram();
                            if let Some(dir) = std::env::var_os("MODELX_CAPTURE") {
                                use aruanmodelx::video::*;
                                let mut pixels = vec![0; WIDTH * HEIGHT];
                                m.mem.render_frame(&mut pixels).unwrap();
                                let out = std::path::Path::new(&dir).join(format!("{name}.png"));
                                png_frame(
                                    std::fs::File::create_new(out).unwrap(),
                                    &pixels,
                                    WIDTH,
                                    HEIGHT,
                                )
                                .unwrap();
                            }
                            if std::env::var_os("MODELX_LAYER").is_some() {
                                let used = |data: &[u8]| {
                                    data.chunks_exact(2)
                                        .enumerate()
                                        .map(|(i, b)| (i, u16::from_le_bytes([b[0], b[1]])))
                                        .filter(|(_, v)| *v != 0)
                                        .take(16)
                                        .map(|(i, v)| format!("{i:x}/{v:x}"))
                                        .collect::<Vec<_>>()
                                        .join(" ")
                                };
                                eprintln!(
                                    "{name} map {} pal {}",
                                    used(&ram[..65536]),
                                    used(m.mem.palette_ram())
                                );
                            }
                            eprintln!(
                                "{name} vram {:?} palette {}",
                                ram.chunks(0x10000)
                                    .map(|p| p.iter().filter(|v| **v != 0).count())
                                    .collect::<Vec<_>>(),
                                m.mem.palette_ram().iter().filter(|v| **v != 0).count()
                            );
                        }
                        if m.mem.diagnostic {
                            if std::env::var_os("MODELX_STATS").is_some() {
                                use std::collections::BTreeMap;
                                let mut hits = BTreeMap::<u32, (u64, u64, u32, u32)>::new();
                                for (&addr, &(r, w)) in &m.mem.accesses {
                                    let v = hits.entry(addr >> 20).or_insert((0, 0, u32::MAX, 0));
                                    v.0 += r;
                                    v.1 += w;
                                    v.2 = v.2.min(addr);
                                    v.3 = v.3.max(addr);
                                }
                                eprintln!(
                                    "{name} ticks={} irq={:x} icr={:x} {}",
                                    m.interrupts,
                                    m.mem.irq_enable(),
                                    m.cpu.icr,
                                    hits.values()
                                        .map(|(r, w, a, b)| format!("{a:x}-{b:x}:{r}/{w}"))
                                        .collect::<Vec<_>>()
                                        .join(" ")
                                );
                            }
                            let mut pages: Vec<_> = m.mem.accesses.iter().collect();
                            pages.sort_by_key(|(_, (r, w))| std::cmp::Reverse(r + w));
                            print!(
                                "{} ",
                                pages
                                    .into_iter()
                                    .take(7)
                                    .map(|(a, (r, w))| format!("{a:x}:{r}/{w}"))
                                    .collect::<Vec<_>>()
                                    .join(" ")
                            );
                        }
                        println!(
                            "{name} {i} {} {:08x} {}",
                            m.cpu.retired,
                            m.cpu.ip,
                            result.err().unwrap_or_default()
                        );
                        break;
                    }
                    Err(_) => failed += 1,
                }
            }
            if failed == s.programs().len() {
                println!("{name} no reset ({failed})")
            }
        }
    }
}
