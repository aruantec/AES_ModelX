use aruanmodelx::{
    media::Set,
    model3::{Model3, roms},
};
fn main() -> Result<(), String> {
    let mut args = std::env::args_os().skip(1);
    let dir = args
        .next()
        .ok_or("expected Model3 directory and optional frame count")?;
    let frames = args
        .next()
        .map(|n| n.to_string_lossy().parse::<usize>())
        .transpose()
        .map_err(|e| e.to_string())?
        .unwrap_or(1);
    let mut paths = std::fs::read_dir(dir)
        .map_err(|e| e.to_string())?
        .map(|e| e.map(|e| e.path()))
        .collect::<Result<Vec<_>, _>>()
        .map_err(|e| e.to_string())?;
    paths.sort();
    let mut failed = 0;
    for p in paths {
        if !p.extension().is_some_and(|s| s.eq_ignore_ascii_case("zip")) {
            continue;
        }
        let mut s = Set::open(&p)?;
        let name = p.file_stem().unwrap().to_string_lossy();
        let count = s.programs().len();
        if count == 0 {
            eprintln!("{name} no program groups");
            failed += 1;
        }
        for rev in 0..count {
            let result = (|| -> Result<(), String> {
                let mut m = Model3::new(roms(
                    &mut s,
                    rev,
                    std::env::var_os("MODELX_EXTRA").is_some(),
                )?)?;
                for _ in 0..frames {
                    m.run_frame()?;
                }
                let report = m.debug_report();
                let state = m.save_state();
                m.run_frame()?;
                m.load_state(&state)?;
                if m.save_state() != state {
                    return Err("State did not round-trip".into());
                }
                println!(
                    "{name} rev {rev} {:?} {}",
                    m.layout(),
                    report.lines().next().unwrap_or_default()
                );
                if std::env::var_os("MODELX_TRACE").is_some() {
                    println!("{report}");
                }
                Ok(())
            })();
            if let Err(e) = result {
                failed += 1;
                eprintln!("{name} rev {rev} {e}");
            }
        }
    }
    if failed > 0 {
        return Err(format!("{failed} reset failures"));
    }
    Ok(())
}
