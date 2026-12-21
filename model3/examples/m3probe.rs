//! `m3probe <set.zip> [frames]`: the black-box reset test on a real set
//! (read through the root crate's loader): finds the program layout, runs
//! frames and prints the debug report (addresses touched outside RAM / ROM).

use aruanmodel3::{Model3, RomSet};
use aruanmodelx::media::Set;

fn main() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let path = args.next().ok_or("usage: m3probe <set.zip> [frames]")?;
    let frames: u64 = args.next().map_or(Ok(60), |f| f.parse().map_err(|_| "frames"))?;
    let mut set = Set::open(std::path::Path::new(&path))?;
    let groups = set.programs();
    let group = groups.first().ok_or("no Model 3 program group (sockets 17-20)")?.clone();
    let mut program: [Vec<u8>; 4] = Default::default();
    for (lane, &i) in group.iter().enumerate() {
        program[lane] = set.read(i)?;
    }
    let names: Vec<String> = group.iter().map(|&i| set.chips[i].name.clone()).collect();
    println!("program chips {names:?}, {} bytes each", program[0].len());
    // Every other chip by lower-case name, as the root loader passes them
    // (other revisions of the program excepted).
    let programs: Vec<usize> = groups.iter().flatten().copied().collect();
    let mut extra = Vec::new();
    for i in 0..set.chips.len() {
        if !programs.contains(&i) {
            extra.push((set.chips[i].name.clone(), set.read(i)?));
        }
    }
    let mut m = Model3::new(RomSet { program, extra })?;
    if let Ok(value) = std::env::var("M3_SCALE") {
        m.set_resolution_scale(value.parse().map_err(|_| "M3_SCALE must be numeric")?);
    }
    if let Some(p) = std::env::var("M3_PROT").ok().and_then(|v| v.parse().ok()) {
        m.set_protection_mode(p);
    }
    if let Some(b) = std::env::var("M3_VBL_BIT").ok().and_then(|v| v.parse().ok()) {
        m.set_vblank_bit(b);
    }
    // M3_HASHLOG=path: one line per frame (CPU registers, hashes of the CPU
    // state and of the whole savestate) to diff an M3_CPU=interp run
    // against an M3_CPU=jit run.
    let mut hashlog = std::env::var("M3_HASHLOG").ok().map(|p| std::fs::File::create(p).map(std::io::BufWriter::new)).transpose().map_err(|e| e.to_string())?;
    let cpu_len = aruanmodel3::ppc::Ppc603::new(aruanmodel3::ppc::PVR_603E, 4).save_state().len();
    let t = std::time::Instant::now();
    #[cfg(feature = "audio")]
    let (mut peak, mut nonzero, mut first) = ([0u16; 2], 0u64, None);
    // M3_CADENCE=first frame (one-based). Count actual image changes in
    // the playfield separately from the top and bottom HUD. Inspect the
    // final timer as well, since background motion can hide slow gameplay.
    let cadence_from = std::env::var("M3_CADENCE").ok().and_then(|v| v.parse::<u64>().ok());
    let mut frame_times = Vec::new();
    let mut previous = Vec::new();
    let mut changes = 0;
    let mut busy = 0;
    let mut repeats = 0;
    let mut longest = 0;
    let mut comparisons = 0;
    for f in 0..frames {
        let start = cadence_from.filter(|&first| f + 1 >= first).map(|_| std::time::Instant::now());
        m.run_frame()?;
        if let Some(start) = start {
            frame_times.push(start.elapsed().as_micros());
            let (pixels, width, height) = m.framebuffer();
            let field = &pixels[width * (height / 5)..width * (height * 4 / 5)];
            if previous.len() == field.len() {
                let count = previous.iter().zip(field).filter(|(a, b)| a != b).count();
                comparisons += 1;
                changes += u64::from(count > 0);
                busy += u64::from(count > field.len() / 100);
                repeats = if count == 0 { repeats + 1 } else { 0 };
                longest = longest.max(repeats);
            }
            previous.clear();
            previous.extend_from_slice(field);
        }
        // A running 68000 and consumed serial bytes do not establish that
        // the player hears anything. Measure the stereo samples AES receives.
        #[cfg(feature = "audio")]
        for pair in m.take_audio().chunks_exact(2) {
            if pair[0] != 0 || pair[1] != 0 {
                first.get_or_insert(f + 1);
                nonzero += 1;
                for ch in 0..2 {
                    peak[ch] = peak[ch].max(pair[ch].unsigned_abs());
                }
            }
        }
        if let Some(w) = hashlog.as_mut() {
            use std::io::Write;
            let s = m.save_state();
            let cpu = &s[..cpu_len];
            let words: Vec<u32> = cpu.chunks(4).take(2 + 32 + 4 + 64 + 9).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect();
            writeln!(w, "{f} cpu {:016X} all {:016X} pc {:08X} msr {:08X} cr {:08X} xer {:08X} lr {:08X} ctr {:08X} gpr {:08X?}",
                hash(cpu), hash(&s), words[106], words[107], words[102], words[103], words[104], words[105], &words[2..34]).map_err(|e| e.to_string())?;
        }
    }
    if comparisons != 0 {
        frame_times.sort_unstable();
        let count = frame_times.len();
        let mean = frame_times.iter().sum::<u128>() as f64 / count as f64;
        let over = frame_times.iter().filter(|&&us| us > 16_666).count();
        println!("core frames {count}, mean {mean:.0} us, p95 {} us, p99 {} us, over 60 Hz budget {over}",
            frame_times[count * 95 / 100], frame_times[count * 99 / 100]);
        println!("playfield changes {changes}/{comparisons}, over 1% {busy}, longest repeat {longest}");
    }
    println!("{frames} frames in {:?}", t.elapsed());
    #[cfg(feature = "audio")]
    println!("PCM peak={peak:?} nonzero_pairs={nonzero} first_frame={first:?}");
    if let Some(s) = m.jit_stats() {
        println!("jit: {s:?}");
    }
    if let Ok(path) = std::env::var("M3_PNG") {
        let (px, w, h) = m.framebuffer();
        let mut rgb = Vec::with_capacity(w * h * 3);
        for p in px {
            rgb.extend([(p >> 16) as u8, (p >> 8) as u8, *p as u8]);
        }
        let f = std::fs::File::create(&path).map_err(|e| e.to_string())?;
        let mut e = png::Encoder::new(std::io::BufWriter::new(f), w as u32, h as u32);
        e.set_color(png::ColorType::Rgb);
        e.write_header().and_then(|mut wr| wr.write_image_data(&rgb)).map_err(|e| e.to_string())?;
    }
    // M3_TEX_PNG=<file>: the decoded texture memory (2048 x 2048, page 1
    // below page 0), at half size.
    // M3_TEX_RAW=<file>: the same memory as raw little-endian 16-bit texels.
    if let Ok(path) = std::env::var("M3_TEX_RAW") {
        let tex = &m.video_capture().textures;
        let mut raw = Vec::with_capacity(2 * aruanmodel3::texture::SHEET_W * aruanmodel3::texture::SHEET_H);
        for y in 0..aruanmodel3::texture::SHEET_H {
            for x in 0..aruanmodel3::texture::SHEET_W {
                raw.extend(tex.texel(x, y).to_le_bytes());
            }
        }
        std::fs::write(&path, raw).map_err(|e| e.to_string())?;
    }
    if let Ok(path) = std::env::var("M3_TEX_PNG") {
        let tex = &m.video_capture().textures;
        let (w, h) = (aruanmodel3::texture::SHEET_W / 2, aruanmodel3::texture::SHEET_H / 2);
        let mut rgb = Vec::with_capacity(w * h * 3);
        for y in 0..h {
            for x in 0..w {
                let [r, g, b] = aruanmodel3::texture::rgb(tex.texel(2 * x, 2 * y));
                rgb.extend([r as u8, g as u8, b as u8]);
            }
        }
        let f = std::fs::File::create(&path).map_err(|e| e.to_string())?;
        let mut e = png::Encoder::new(std::io::BufWriter::new(f), w as u32, h as u32);
        e.set_color(png::ColorType::Rgb);
        e.write_header().and_then(|mut wr| wr.write_image_data(&rgb)).map_err(|e| e.to_string())?;
    }
    if let Ok(path) = std::env::var("M3_RAM_DUMP") {
        std::fs::write(&path, m.main_ram()).map_err(|e| e.to_string())?;
    }
    if let Ok(dir) = std::env::var("M3_R3D_DUMP") {
        for f in m.video_capture().dump_to(std::path::Path::new(&dir)).map_err(|e| e.to_string())? {
            println!("video board dump: {}", f.display());
        }
    }
    if let Ok(path) = std::env::var("M3_VRAM_DUMP") {
        std::fs::write(&path, m.video_ram()).map_err(|e| e.to_string())?;
    }
    println!("{}", m.debug_report());
    if std::env::var_os("M3_GEOMETRY").is_some() {
        let mut seen = std::collections::BTreeSet::new();
        let (mut complete, mut faces) = (0, 0);
        let mut errors = [0usize; 4];
        m.visit_models(|instance| {
            if seen.insert(instance.model) {
                use aruanmodel3::geometry::Error::*;
                match m.visit_faces(instance.model, |_| {}) {
                    Ok(n) => { complete += 1; faces += n; }
                    Err(Unmapped) => errors[0] += 1,
                    Err(Empty) => errors[1] += 1,
                    Err(BadReuse) => errors[2] += 1,
                    Err(Limit) => errors[3] += 1,
                }
            }
        });
        println!("Geometry: {complete}/{} unique models complete, {faces} faces, unmapped/empty/reuse/limit {errors:?}", seen.len());
    }
    // M3_FACES=<file>: one line per face of every model drawn this frame
    // (model, material words, then each vertex's texture coordinates).
    if let Ok(path) = std::env::var("M3_FACES") {
        use std::io::Write;
        let mut out = std::io::BufWriter::new(std::fs::File::create(&path).map_err(|e| e.to_string())?);
        let mut seen = std::collections::BTreeSet::new();
        let mut lines = Vec::new();
        m.visit_models(|instance| {
            if seen.insert(instance.model) {
                let _ = m.visit_faces(instance.model, |f| {
                    let mut s = format!("{:08X}", instance.model);
                    for w in f.header {
                        s += &format!(" {w:08X}");
                    }
                    for v in &f.vertices[..f.count] {
                        s += &format!(" {:04X},{:04X}", v.uv[0], v.uv[1]);
                    }
                    lines.push(s);
                });
            }
        });
        for l in lines {
            writeln!(out, "{l}").map_err(|e| e.to_string())?;
        }
    }
    Ok(())
}

/// FNV-1a over 64-bit words (a fingerprint, not cryptographic).
fn hash(b: &[u8]) -> u64 {
    let mut h = 0xCBF2_9CE4_8422_2325u64;
    let mut chunks = b.chunks_exact(8);
    for c in &mut chunks {
        h = (h ^ u64::from_le_bytes(c.try_into().unwrap())).wrapping_mul(0x100_0000_01B3);
    }
    for &x in chunks.remainder() {
        h = (h ^ x as u64).wrapping_mul(0x100_0000_01B3);
    }
    h
}
