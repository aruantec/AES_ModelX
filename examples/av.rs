//! Native diagnostic captures. Only issue commands actually sent by the main board.
use aruanmodelx::{
    Board,
    media::Set,
    model1, model2, model3,
    video::{HEIGHT, WIDTH, png_frame},
};
use std::{
    fs::File,
    io::{self, BufWriter, Write},
    path::Path,
};
fn wav(p: &Path, pcm: &[i16]) -> io::Result<()> {
    let mut out = BufWriter::new(File::create_new(p)?);
    let bytes = 2 * pcm.len() as u32;
    out.write_all(b"RIFF")?;
    out.write_all(&(36 + bytes).to_le_bytes())?;
    out.write_all(b"WAVEfmt ")?;
    for v in [16u32, 0x20001, 48000, 192000, 0x100004] {
        out.write_all(&v.to_le_bytes())?;
    }
    out.write_all(b"data")?;
    out.write_all(&bytes.to_le_bytes())?;
    for sample in pcm {
        out.write_all(&sample.to_le_bytes())?;
    }
    out.flush()
}
// Inclusive frame range, switch mask, throttle, brake, steering.
// No injected controls unless a replay is explicitly requested.
struct Input {
    range: std::ops::RangeInclusive<usize>,
    buttons: [u8; 4],
    axes: [u8; 3],
}
fn replay() -> Result<Vec<Input>, String> {
    let mut inputs = vec![];
    if let Ok(script) = std::env::var("MODELX_INPUT") {
        for line in script.split(';') {
            let values = line
                .split(',')
                .map(|s| s.trim().parse::<u32>().map_err(|e| e.to_string()))
                .collect::<Result<Vec<_>, _>>()?;
            let [start, end, buttons, a, b, c] = values[..] else {
                return Err("Expected first,last,mask,throttle,brake,steer".into());
            };
            if start > end || start == 0 || a.max(b).max(c) > 255 {
                return Err("Invalid frame range or axis".into());
            }
            inputs.push(Input {
                range: start as usize..=end as usize,
                buttons: buttons.to_le_bytes(),
                axes: [a as u8, b as u8, c as u8],
            });
        }
    }
    Ok(inputs)
}
fn run(p: &Path, out: &Path, frames: usize) -> Result<(), String> {
    let mut s = Set::open(p)?;
    let name = p.file_stem().unwrap().to_string_lossy();
    let mut pcm = Vec::new();
    let mut pixels = vec![0; WIDTH * HEIGHT];
    let mut done = 0;
    let mut stop = None;
    let mut tx = 0;
    let mut audio = String::new();
    let capture = |i: usize, (buf, w, h): (&[u32], usize, usize)| {
        let f =
            File::create_new(out.join(format!("{name}-{i:04}.png"))).map_err(|e| e.to_string())?;
        png_frame(f, buf, w, h)
    };
    match s.board.ok_or("unknown board")? {
        Board::Model1 => {
            let mut m = model1::Machine::from_set(&mut s, 0)?;
            for i in 1..=frames {
                stop = m.run_frame().err();
                done = i;
                if stop.is_some() || i == frames || i % 60 == 0 {
                    m.render_tiles(&mut pixels)?;
                    capture(i, (&pixels, WIDTH, HEIGHT))?;
                }
                if stop.is_some() {
                    break;
                }
            }
        }
        Board::Model2 => {
            let mut m = model2::Machine::from_set(&mut s, 0)?;
            m.mem.diagnostic = std::env::var_os("MODELX_TRACE").is_some();
            let mut board = model2::sound_board(&mut s, 0)?;
            let script = replay()?;
            let render_all = std::env::var_os("MODELX_RENDER_ALL").is_some();
            // Optional native BGRA stream for lossless frame-by-frame inspection.
            let mut raw = if let Ok(range) = std::env::var("MODELX_VIDEO") {
                let (lo, hi) = range
                    .split_once('-')
                    .ok_or("Expected MODELX_VIDEO=first-last")?;
                let lo: usize = lo.parse().map_err(|_| "Bad first frame")?;
                let hi: usize = hi.parse().map_err(|_| "Bad last frame")?;
                if lo == 0 || hi < lo || hi > frames {
                    return Err("Video range outside frame budget".into());
                }
                Some((
                    lo..=hi,
                    BufWriter::new(
                        File::create_new(out.join(format!("{name}.bgra")))
                            .map_err(|e| e.to_string())?,
                    ),
                ))
            } else {
                None
            };
            let mut row = [0u8; WIDTH * 4];
            let start = std::time::Instant::now();
            let mut race_start = start;
            for i in 1..=frames {
                if let Some(input) = script.iter().rev().find(|ev| ev.range.contains(&i)) {
                    m.mem.switches = input.buttons;
                    m.mem.analog[..3].copy_from_slice(&input.axes);
                } else {
                    m.mem.switches = [0; 4];
                    m.mem.analog[..3].copy_from_slice(&[0, 0, 128]);
                }
                stop = m.run_frame().err();
                done = i;
                if let Some(b) = &mut board {
                    tx += m.mem.run_audio(b, &mut pcm)?;
                }
                let dump = stop.is_some() || i == frames || i % 60 == 0;
                let record = raw.as_mut().filter(|(range, _)| range.contains(&i));
                if render_all || dump || record.is_some() {
                    m.mem.render_frame(&mut pixels)?;
                }
                if let Some((_, file)) = record {
                    for scan in pixels.chunks_exact(WIDTH) {
                        for (dst, src) in row.chunks_exact_mut(4).zip(scan) {
                            dst.copy_from_slice(&src.to_le_bytes());
                        }
                        file.write_all(&row).map_err(|e| e.to_string())?;
                    }
                }
                if dump {
                    capture(i, (&pixels, WIDTH, HEIGHT))?;
                }
                if render_all && i % 600 == 0 {
                    println!(
                        "{name} frames {}-{i} {:.1} fps, including PNG capture",
                        i - 599,
                        600. / race_start.elapsed().as_secs_f64()
                    );
                    race_start = std::time::Instant::now();
                }
                if stop.is_some() {
                    break;
                }
            }
            if let Some((_, mut file)) = raw {
                file.flush().map_err(|e| e.to_string())?;
            }
            if let Some(b) = board {
                audio = b.report();
            }
            audio += &format!(
                " geometry={:?} math={:?}",
                m.mem.geometry_stats(),
                m.mem.math_stats()
            );
        }
        Board::Model3 => {
            let mut m = model3::Model3::new(model3::roms(&mut s, 0, true)?)?;
            for i in 1..=frames {
                stop = m.run_frame().err();
                done = i;
                pcm.extend(m.take_audio());
                if stop.is_some() || i == frames || i % 60 == 0 {
                    capture(i, m.framebuffer())?;
                }
                if stop.is_some() {
                    break;
                }
            }
            let report = m.debug_report();
            audio = report
                .lines()
                .find(|line| line.starts_with("sound "))
                .unwrap_or_default()
                .into();
            if std::env::var_os("MODELX_TRACE").is_some() {
                let vram = m.video_ram();
                let word = |a: usize| {
                    let a = a ^ 2;
                    u16::from_le_bytes([vram[a], vram[a + 1]])
                };
                for layer in 0..4 {
                    let mut tiles = std::collections::BTreeMap::new();
                    for i in 0..4096 {
                        let entry = word(0xf8000 + 0x2000 * layer + 2 * i);
                        *tiles.entry(entry).or_insert(0u32) += 1;
                    }
                    if tiles.len() > 1 {
                        let mut counts = [0u32; 256];
                        for &entry in tiles.keys() {
                            let address = usize::from(entry & 0x3fff) * 64;
                            for &b in &vram[address..address + 64] {
                                counts[b as usize] += 1;
                            }
                        }
                        let mut pens = counts
                            .iter()
                            .enumerate()
                            .filter(|(_, count)| **count > 0)
                            .map(|(i, count)| {
                                (i, *count, word(0x100000 + 2 * i), word(0x110000 + 2 * i))
                            })
                            .collect::<Vec<_>>();
                        pens.sort_by_key(|v| std::cmp::Reverse(v.1));
                        pens.truncate(8);
                        println!(
                            "{name} layer={layer} entries={} first={:x?} pens={pens:x?}",
                            tiles.len(),
                            tiles.keys().take(6).collect::<Vec<_>>()
                        );
                    }
                }
                std::fs::write(out.join(format!("{name}.log")), report)
                    .map_err(|e| e.to_string())?;
            }
        }
    }
    let peak = pcm
        .iter()
        .map(|x| x.unsigned_abs())
        .max()
        .unwrap_or_default();
    if peak > 0 {
        wav(&out.join(format!("{name}.wav")), &pcm).map_err(|e| e.to_string())?;
    }
    println!(
        "{name} steps={done} tx={tx} samples={} peak={peak} {} {audio}",
        pcm.len() / 2,
        stop.as_deref().unwrap_or("budget")
    );
    Ok(())
}
fn main() -> Result<(), String> {
    let mut args = std::env::args_os().skip(1);
    let out = args.next().ok_or("expected new output folder")?;
    let frames = args
        .next()
        .ok_or("expected frame budget")?
        .to_string_lossy()
        .parse::<usize>()
        .map_err(|e| e.to_string())?;
    if !(1..=10800).contains(&frames) || args.len() == 0 {
        return Err("expected 1..10800 steps and media folders".into());
    }
    std::fs::create_dir(&out).map_err(|e| e.to_string())?;
    let mut count = 0;
    let mut failed = 0;
    for dir in args {
        for entry in std::fs::read_dir(dir).map_err(|e| e.to_string())? {
            let p = entry.map_err(|e| e.to_string())?.path();
            if !p.extension().is_some_and(|s| s.eq_ignore_ascii_case("zip")) {
                continue;
            }
            if let Ok(only) = std::env::var("MODELX_ONLY")
                && !only.split(',').any(|n| Some(n.as_ref()) == p.file_stem())
            {
                continue;
            }
            count += 1;
            if let Err(e) = run(&p, Path::new(&out), frames) {
                eprintln!("{} {e}", p.display());
                failed += 1;
            }
        }
    }
    if count == 0 || failed > 0 {
        return Err(format!("{failed} errors in {count} sets"));
    }
    Ok(())
}
