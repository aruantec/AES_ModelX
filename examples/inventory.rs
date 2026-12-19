fn main() {
    for path in std::env::args_os().skip(1) {
        let dir = std::path::Path::new(&path);
        for entry in std::fs::read_dir(dir).unwrap().flatten() {
            let p = entry.path();
            if !p.extension().is_some_and(|s| s.eq_ignore_ascii_case("zip")) {
                continue;
            }
            match aruanmodelx::media::Set::open(&p) {
                Ok(s) => println!(
                    "{} {:?} {} program groups",
                    p.file_stem().unwrap().to_string_lossy(),
                    s.board,
                    s.programs().len()
                ),
                Err(e) => eprintln!("{} {e}", p.display()),
            }
        }
    }
}
