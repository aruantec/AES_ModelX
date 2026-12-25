//! Bridge from the common ZIP reader into the Model 3 board.
use crate::media::{Board, Set};
pub use aruanmodel3::{Inputs, Model3, RomSet};
pub fn roms(set: &mut Set, revision: usize, include_extra: bool) -> Result<RomSet, String> {
    if set.board != Some(Board::Model3) {
        return Err("Expected Model 3 chip layout".into());
    }
    let candidates = set.programs();
    let ids = candidates.get(revision).ok_or("Missing program revision")?;
    let program = [
        set.read(ids[0])?,
        set.read(ids[1])?,
        set.read(ids[2])?,
        set.read(ids[3])?,
    ];
    let mut extra = Vec::new();
    if include_extra {
        let dir = &set.chips[ids[0]].directory;
        let mut selected = std::collections::BTreeMap::new();
        for (i, c) in set.chips.iter().enumerate() {
            if candidates.iter().flatten().any(|id| *id == i)
                || (!c.directory.is_empty() && c.directory != *dir)
            {
                continue;
            }
            if !c.directory.is_empty() || !selected.contains_key(&c.name) {
                selected.insert(c.name.clone(), i);
            }
        }
        let mut total = 0;
        for (name, i) in selected {
            total += set.chips[i].bytes.min(u32::MAX as u64);
            if total > 512 * 1024 * 1024 {
                return Err("Model 3 extra ROMs exceed memory budget".into());
            }
            extra.push((name, set.read(i)?));
        }
        if let Some(key) = &set.key
            && !extra.iter().any(|(name, _)| name.ends_with(".key"))
        {
            extra.push(("set.key".into(), key.clone()));
        }
    }
    Ok(RomSet { program, extra })
}
