use std::{fs::File, io::Read, path::Path};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Board {
    Model1,
    Model2,
    Model3,
}
impl Board {
    pub fn name(self) -> &'static str {
        match self {
            Self::Model1 => "Sega Model 1",
            Self::Model2 => "Sega Model 2",
            Self::Model3 => "Sega Model 3",
        }
    }
}
fn socket(name: &str) -> Option<u8> {
    let (label, num) = name.rsplit_once('.')?;
    if !(label.starts_with("epr") || label.starts_with("ep1") || label.starts_with("e19")) {
        return None;
    }
    num.trim_start_matches("ic").parse().ok()
}
// Preserve word order inside each pair. The small pair at 4/5 belongs
// at the high end of the data window, including the startup character set.
fn data_sockets(first: &str) -> Result<[u8; 4], String> {
    match socket(first) {
        Some(12) => Ok([10, 8, 6, 4]),
        Some(15) => Ok([11, 9, 7, 5]),
        _ => Err("Unknown Model 2 data layout".into()),
    }
}
// On boards labelled by bus, DA0/DA1 form the first pair and
// DA2/DA3 the next. Translate those lane names to physical sockets.
fn data_socket(name: &str, first: u8) -> Option<u8> {
    let ext = name.rsplit_once('.')?.1;
    if let Some(lane) = ext.strip_prefix("da") {
        let n = lane.parse::<u8>().ok()?;
        return (n < 8).then(|| first - (n & !1) + (n & 1));
    }
    ext.trim_start_matches("ic").parse().ok()
}
/// Conservative hints for library display only. Launch also needs correct
/// chip sizes, lane order and matching program revisions.
pub fn identify(names: &[String]) -> Option<Board> {
    let has = |slot| names.iter().any(|n| socket(n) == Some(slot));
    let masks = names
        .iter()
        .filter(|n| n.starts_with("mpr") || n.starts_with("mp1"))
        .count();
    if masks < 2 {
        return None;
    }
    if has(5)
        && has(14)
        && has(15)
        && has(17)
        && names.iter().filter(|n| n.starts_with("opr")).count() >= 4
    {
        return Some(Board::Model1);
    }
    if (17..=20).all(has) {
        return Some(Board::Model3);
    }
    if (has(12) && has(13)) || (has(15) && has(16)) {
        return Some(Board::Model2);
    }
    None
}

#[derive(Debug)]
pub struct Chip {
    pub name: String,
    pub bytes: u64,
    pub crc: u32,
    index: usize,
    pub(crate) directory: String,
}
pub(crate) fn numbers(chip: &Chip) -> Option<(u32, &str)> {
    let digits = chip
        .name
        .split('.')
        .next()?
        .trim_start_matches(|c: char| !c.is_ascii_digit());
    let n = digits.bytes().take_while(u8::is_ascii_digit).count();
    Some((digits[..n].parse().ok()?, &digits[n..]))
}
pub struct Set {
    file: zip::ZipArchive<File>,
    pub chips: Vec<Chip>,
    pub board: Option<Board>,
    /// The security key from a file next to the set, for sets without one.
    #[cfg_attr(not(feature = "model3"), allow(dead_code))]
    pub(crate) key: Option<Vec<u8>>,
}
impl Set {
    pub fn open(path: &Path) -> Result<Self, String> {
        let mut file = zip::ZipArchive::new(File::open(path).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?;
        if file.len() > 4096 {
            return Err("Too many archive entries".into());
        }
        let mut chips = Vec::new();
        for index in 0..file.len() {
            let f = file.by_index_raw(index).map_err(|e| e.to_string())?;
            if !f.is_file() {
                continue;
            }
            let full = f.name().map_err(|e| e.to_string())?;
            let name = full
                .rsplit(['/', '\\'])
                .next()
                .unwrap()
                .to_ascii_lowercase();
            chips.push(Chip {
                name,
                bytes: f.size(),
                crc: f.crc32(),
                index,
                directory: full.rsplit_once(['/', '\\']).map_or("", |v| v.0).to_owned(),
            })
        }
        let board = identify(&chips.iter().map(|c| c.name.clone()).collect::<Vec<_>>());
        // `name.key` beside `name.zip`. A key has 4 bytes or a few digits.
        let key = path.with_extension("key");
        let small =
            std::fs::metadata(&key).is_ok_and(|m| m.is_file() && (4..=64).contains(&m.len()));
        let key = small.then(|| std::fs::read(&key).ok()).flatten();
        Ok(Self {
            file,
            chips,
            board,
            key,
        })
    }
    pub fn read(&mut self, chip: usize) -> Result<Vec<u8>, String> {
        let info = self.chips.get(chip).ok_or("Unknown socket")?;
        if !(1..=16 * 1024 * 1024).contains(&info.bytes) {
            return Err("Invalid ROM size".into());
        }
        let mut bytes = Vec::with_capacity(info.bytes as usize);
        self.file
            .by_index(info.index)
            .map_err(|e| e.to_string())?
            .take(info.bytes + 1)
            .read_to_end(&mut bytes)
            .map_err(|e| e.to_string())?;
        if bytes.len() as u64 != info.bytes || crc32fast::hash(&bytes) != info.crc {
            return Err("Bad chip length or CRC".into());
        }
        Ok(bytes)
    }
    // The CPU sees pairs in descending socket order on both layouts.
    pub(crate) fn data_banks(&mut self, revision: usize) -> Result<[Vec<u8>; 4], String> {
        let id = self.programs().get(revision).ok_or("Missing revision")?[0];
        let first = &self.chips[id];
        let (part, rev) = numbers(first).ok_or("Invalid label")?;
        let slots = data_sockets(&first.name)?;
        let mut pairs = [None; 4];
        let label = |c: &Chip| data_socket(&c.name, slots[0]);
        for (bank, slot) in slots.into_iter().enumerate() {
            let mut candidates = vec![];
            for (i, c) in self.chips.iter().enumerate() {
                if label(c) != Some(slot)
                    || !(c.directory.is_empty() || c.directory == first.directory)
                    || !matches!(c.bytes, 524288 | 1048576 | 2097152 | 4194304)
                {
                    continue;
                }
                let Some((num, r)) = numbers(c) else { continue };
                let Some(j) = self.chips.iter().position(|o| {
                    o.bytes == c.bytes
                        && o.directory == c.directory
                        && label(o) == Some(slot + 1)
                        && numbers(o).is_some_and(|(m, s)| num.abs_diff(m) == 1 && s == r)
                }) else {
                    continue;
                };
                candidates.push((
                    (
                        c.directory != first.directory,
                        std::cmp::Reverse(c.bytes),
                        r != rev,
                        num.abs_diff(part),
                    ),
                    i,
                    j,
                ));
            }
            candidates.sort_unstable();
            if let Some(&(_, i, j)) = candidates.first() {
                pairs[bank] = Some((i, j));
            }
        }
        let mut images = std::array::from_fn(|_| Vec::new());
        for (i, pair) in pairs.into_iter().enumerate() {
            if let Some((a, b)) = pair {
                images[i] = interleave(&[&self.read(a)?, &self.read(b)?], false)?;
            }
        }
        Ok(images)
    }
    // Some CPU boards carry a second pair. Prefer consecutive part numbers
    // and matching revisions, and leave genuinely ambiguous sets unresolved.
    pub(crate) fn continuation(&self, first: usize) -> Result<Option<[usize; 2]>, String> {
        let base = &self.chips[first];
        let (start, delta) = match socket(&base.name) {
            Some(12) => (14, 2),
            Some(15) => (13, -2),
            _ => return Ok(None),
        };
        let (part, revision) = numbers(base).ok_or("Unknown program label")?;
        let mut options = vec![];
        for (i, c) in self.chips.iter().enumerate() {
            if c.directory != base.directory
                || c.bytes != base.bytes
                || socket(&c.name) != Some(start)
            {
                continue;
            }
            let Some((num, rev)) = numbers(c) else {
                continue;
            };
            let Some(j) = self.chips.iter().position(|o| {
                o.directory == base.directory
                    && o.bytes == base.bytes
                    && socket(&o.name) == Some(start + 1)
                    && numbers(o).is_some_and(|(p, r)| num.checked_add(1) == Some(p) && r == rev)
            }) else {
                continue;
            };
            options.push((
                (
                    part.checked_add_signed(delta) != Some(num),
                    rev != revision,
                    num.abs_diff(part),
                ),
                [i, j],
            ));
        }
        options.sort_unstable();
        if options.len() > 1 && options[0].0 == options[1].0 {
            return Err("Ambiguous continuation ROMs".into());
        }
        Ok(options.first().map(|o| o.1))
    }
    /// Candidate program groups. Multiple revisions in one ZIP are kept separate.
    pub fn programs(&self) -> Vec<Vec<usize>> {
        if self.board == Some(Board::Model1) {
            let mut programs = Vec::new();
            for (i, c) in self.chips.iter().enumerate() {
                if socket(&c.name) != Some(5) {
                    continue;
                }
                match c.bytes {
                    0x80000 => programs.push(vec![i]),
                    0x20000 => {
                        if let Some(j) = self.chips.iter().position(|o| {
                            o.bytes == c.bytes
                                && socket(&o.name) == Some(4)
                                && o.directory == c.directory
                                && numbers(o)
                                    .zip(numbers(c))
                                    .is_some_and(|((l, r), (p, s))| l.abs_diff(p) == 1 && r == s)
                        }) {
                            programs.push(vec![j, i]);
                        }
                    }
                    _ => {}
                }
            }
            programs.sort_by_key(|g| !self.chips[g[0]].directory.is_empty());
            return programs;
        }
        let slots: &[u8] = match self.board {
            Some(Board::Model2) => &[12, 15],
            Some(Board::Model3) => &[17],
            _ => return vec![],
        };
        let width = if self.board == Some(Board::Model3) {
            4
        } else {
            2
        };
        let mut groups = Vec::new();
        for (i, c) in self.chips.iter().enumerate() {
            let Some(slot) = socket(&c.name).filter(|s| slots.contains(s)) else {
                continue;
            };
            if !matches!(c.bytes, 131072 | 262144 | 524288 | 1048576 | 2097152) {
                continue;
            }
            let Some((part, rev)) = numbers(c) else {
                continue;
            };
            let mut group = vec![i];
            for lane in 1..width {
                let Some(next) = self.chips.iter().position(|other| {
                    other.directory == c.directory
                        && other.bytes == c.bytes
                        && socket(&other.name) == Some(slot + lane)
                        && numbers(other).is_some_and(|(p, r)| {
                            part.checked_add(lane as u32) == Some(p) && rev == r
                        })
                }) else {
                    break;
                };
                group.push(next)
            }
            if group.len() == width as usize {
                groups.push(group)
            }
        }
        // A merged set can contain two CPU board variants but only
        // one matching set of populated data sockets. Prefer that bus.
        groups.sort_by_key(|g| {
            let first = &self.chips[g[0]];
            let populated = data_sockets(&first.name).ok().map_or(0, |slots| {
                slots
                    .into_iter()
                    .filter(|&slot| {
                        [slot, slot + 1].into_iter().all(|id| {
                            self.chips.iter().any(|c| {
                                (c.directory.is_empty() || c.directory == first.directory)
                                    && c.bytes >= 524288
                                    && data_socket(&c.name, slots[0]) == Some(id)
                                    && (c.name.starts_with("mpr") || c.name.starts_with("mp1"))
                            })
                        })
                    })
                    .count()
            });
            (
                !first.directory.is_empty(),
                std::cmp::Reverse(populated),
                socket(&first.name),
            )
        });
        groups
    }
}
/// Assemble a word-wide lane from each chip at every bus address.
pub fn interleave(chips: &[&[u8]], swap: bool) -> Result<Vec<u8>, String> {
    let n = chips.first().ok_or("No program chips")?.len();
    if !matches!(chips.len(), 2 | 4)
        || n == 0
        || n % 2 != 0
        || n > 0x1000000
        || chips.iter().any(|c| c.len() != n)
    {
        return Err("Inconsistent lane sizes".into());
    }
    let mut out = Vec::with_capacity(n * chips.len());
    for off in (0..n).step_by(2) {
        for c in chips {
            out.push(c[off + usize::from(swap)]);
            out.push(c[off + usize::from(!swap)]);
        }
    }
    Ok(out)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn a_key_can_lie_next_to_the_set() {
        use std::io::Write;
        let dir = std::env::temp_dir().join(format!("modelx-key-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("board.zip");
        let mut zip = zip::ZipWriter::new(File::create(&path).unwrap());
        zip.start_file("ep-1.1", zip::write::SimpleFileOptions::default())
            .unwrap();
        zip.write_all(&[1; 16]).unwrap();
        zip.finish().unwrap();
        assert_eq!(Set::open(&path).unwrap().key, None);
        std::fs::write(dir.join("board.key"), "0011AAFF").unwrap();
        assert_eq!(
            Set::open(&path).unwrap().key.as_deref(),
            Some(&b"0011AAFF"[..])
        );
        // Anything longer is some other file.
        std::fs::write(dir.join("board.key"), [b'0'; 65]).unwrap();
        assert_eq!(Set::open(&path).unwrap().key, None);
        std::fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn wide_bus() {
        let a = &[1, 2, 3, 4][..];
        let b = &[5, 6, 7, 8][..];
        assert_eq!(
            interleave(&[a, b], false).unwrap(),
            [1, 2, 5, 6, 3, 4, 7, 8]
        );
        assert_eq!(
            interleave(&[a, b, b, a], true).unwrap()[..8],
            [2, 1, 6, 5, 6, 5, 2, 1]
        );
        assert!(interleave(&[a, &b[..2]], false).is_err());
    }
    #[test]
    fn data_window_high_bank_is_lowest_pair() {
        assert_eq!(data_sockets("epr-12345.12").unwrap(), [10, 8, 6, 4]);
        assert_eq!(data_sockets("epr-12345.ic15").unwrap(), [11, 9, 7, 5]);
        assert!(data_sockets("epr-12345.17").is_err());
        assert_eq!(data_socket("mpr-12345.da0", 11), Some(11));
        assert_eq!(data_socket("mpr-12346.da1", 11), Some(12));
        assert_eq!(data_socket("mpr-12347.da2", 11), Some(9));
        assert_eq!(data_socket("mpr-12347.da8", 11), None);
    }
    #[test]
    fn socket_groups() {
        let mut labels = vec!["mpr-a".into(), "mpr-b".into(), "epr-11111.15".into()];
        assert_eq!(identify(&labels), None);
        labels.push("epr-11112.ic16".into());
        assert_eq!(identify(&labels), Some(Board::Model2));
        labels.extend((17..=20).map(|s| format!("epr-12345.{s}")));
        assert_eq!(identify(&labels), Some(Board::Model3));
    }
}
