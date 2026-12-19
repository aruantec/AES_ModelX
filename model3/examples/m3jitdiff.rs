//! `m3jitdiff <set.zip> [frames]`: runs the set twice side by side, the
//! interpreter loop and the recompiler, compares the complete savestate
//! (CPU, RAM, video RAM, backup RAM, I/O) after every frame and reports the
//! first divergence; then times each mode alone. Env: the usual M3_*
//! input scripts (e.g. `M3_DOBIT=0 M3_PORTS=2:FB:1300-1330`);
//! M3_TRACING=1 keeps the board's access logs on.

use aruanmodel3::{Model3, RomSet};
use aruanmodelx::media::Set;

fn load(path: &str) -> Result<Model3, String> {
    let mut set = Set::open(std::path::Path::new(path))?;
    let groups = set.programs();
    let group = groups
        .first()
        .ok_or("no Model 3 program group (sockets 17-20)")?
        .clone();
    let mut program: [Vec<u8>; 4] = Default::default();
    for (lane, &i) in group.iter().enumerate() {
        program[lane] = set.read(i)?;
    }
    let programs: Vec<usize> = groups.iter().flatten().copied().collect();
    let mut extra = Vec::new();
    for i in 0..set.chips.len() {
        if !programs.contains(&i) {
            extra.push((set.chips[i].name.clone(), set.read(i)?));
        }
    }
    let mut m = Model3::new(RomSet { program, extra })?;
    m.set_tracing(std::env::var("M3_TRACING").is_ok_and(|v| v == "1"));
    Ok(m)
}

fn main() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let path = args.next().ok_or("usage: m3jitdiff <set.zip> [frames]")?;
    let frames: u64 = args
        .next()
        .map_or(Ok(600), |f| f.parse().map_err(|_| "frames"))?;
    let cpu_len = aruanmodel3::ppc::Ppc603::new(aruanmodel3::ppc::PVR_603E, 4)
        .save_state()
        .len();
    let mut a = load(&path)?;
    let mut b = load(&path)?;
    a.set_jit(false);
    b.set_jit(true);
    let mut diverged = false;
    for f in 0..frames {
        a.run_frame()?;
        b.run_frame()?;
        let (sa, sb) = (a.save_state(), b.save_state());
        if sa != sb {
            let at = sa
                .iter()
                .zip(&sb)
                .position(|(x, y)| x != y)
                .unwrap_or(sa.len().min(sb.len()));
            let what = if at < cpu_len {
                format!("CPU state byte {at} (u32 #{})", at / 4)
            } else if at < cpu_len + 8 {
                "frame counter".into()
            } else if at < cpu_len + 8 + (8 << 20) {
                format!("RAM {:08X}", at - cpu_len - 8)
            } else {
                format!("after RAM, state byte {at}")
            };
            println!("DIVERGED after frame {f}: first difference in {what}");
            let cpu = |s: &[u8]| {
                (0..cpu_len / 4)
                    .map(|i| u32::from_le_bytes(s[4 * i..4 * i + 4].try_into().unwrap()))
                    .collect::<Vec<u32>>()
            };
            let (ca, cb) = (cpu(&sa), cpu(&sb));
            let d: Vec<(usize, u32, u32)> = (0..ca.len())
                .filter(|&i| ca[i] != cb[i])
                .map(|i| (i, ca[i], cb[i]))
                .take(24)
                .collect();
            println!("CPU words differing (index, interp, jit): {d:08X?}");
            println!(
                "interp: {}",
                a.debug_report()
                    .lines()
                    .take(2)
                    .collect::<Vec<_>>()
                    .join(" | ")
            );
            println!(
                "jit:    {}",
                b.debug_report()
                    .lines()
                    .take(2)
                    .collect::<Vec<_>>()
                    .join(" | ")
            );
            diverged = true;
            break;
        }
    }
    if !diverged {
        println!("IDENTICAL: complete state equal after each of {frames} frames");
    }
    for jit in [false, true] {
        let mut m = load(&path)?;
        m.set_jit(jit);
        let t = std::time::Instant::now();
        for _ in 0..frames {
            m.run_frame()?;
        }
        let s = t.elapsed().as_secs_f64();
        let st = m.save_state();
        let h = st.iter().fold(0xCBF2_9CE4_8422_2325u64, |h, &x| {
            (h ^ x as u64).wrapping_mul(0x100_0000_01B3)
        });
        println!(
            "{}: {frames} frames in {s:.2} s = {:.0} frames/s (final state {h:016X})",
            if jit { "jit   " } else { "interp" },
            frames as f64 / s
        );
        if let Some(st) = m.jit_stats() {
            println!("        {st:?}");
        }
    }
    Ok(())
}
