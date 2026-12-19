use aruanmodel_sound::Sound;
use aruanmodelx::{Board, media::Set};
fn main() -> Result<(), String> {
    for dir in std::env::args_os().skip(1) {
        for entry in std::fs::read_dir(dir).map_err(|e| e.to_string())?.flatten() {
            let p = entry.path();
            if !p.extension().is_some_and(|s| s.eq_ignore_ascii_case("zip")) {
                continue;
            }
            let name = p.file_stem().unwrap().to_string_lossy();
            if let Ok(only) = std::env::var("MODELX_ONLY")
                && !only.split(',').any(|n| n == name)
            {
                continue;
            }
            let mut s = Set::open(&p)?;
            let slot = |name: &str| {
                name.rsplit_once('.')?
                    .1
                    .trim_start_matches("ic")
                    .parse::<u8>()
                    .ok()
            };
            let ids: Vec<_> = s
                .chips
                .iter()
                .enumerate()
                .filter(|(_, c)| {
                    let Some(n) = slot(&c.name) else { return false };
                    c.name.starts_with("ep")
                        && match s.board {
                            Some(Board::Model3) => n == 21,
                            Some(Board::Model2) => matches!(n, 30 | 31),
                            _ => false,
                        }
                })
                .map(|(i, _)| i)
                .collect();
            for id in ids {
                let data = s.read(id)?;
                for swap in [false, true] {
                    if let Ok(mut board) = Sound::new(data.clone(), vec![], swap) {
                        let mut out = vec![];
                        board.run(44100, &mut out);
                        println!(
                            "{name} id={id} swap={swap} {} peak={}",
                            board.report(),
                            out.iter()
                                .map(|x| x.unsigned_abs())
                                .max()
                                .unwrap_or_default()
                        );
                    }
                }
            }
        }
    }
    Ok(())
}
