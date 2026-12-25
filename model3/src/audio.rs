//! Model 3 sound CPU, sample sockets and serial transmitter.
use crate::board::socket;
use aruanmodel_sound::Sound;

pub struct Audio {
    cpu: Sound,
    pcm: Vec<i16>,
    sent: u64,
    lost: u64,
}

fn number(name: &str) -> Option<u32> {
    name.split('.')
        .next()?
        .chars()
        .filter(char::is_ascii_digit)
        .collect::<String>()
        .parse()
        .ok()
}

/// The digital music board's program and its four track chips in order.
fn music(extra: &[(String, Vec<u8>)]) -> Option<(&[u8], Vec<&(String, Vec<u8>)>)> {
    // Some sets write the later board's sockets as ".ic18".
    let at = |name: &str| {
        let end = name.rsplit('.').next()?;
        end.strip_prefix("ic").unwrap_or(end).parse::<u32>().ok()
    };
    let (_, program) = extra
        .iter()
        .find(|(n, b)| b.len() == 0x20000 && n.starts_with("ep") && at(n) == Some(2))?;
    // Early board: 57 to 60. Later board: 18, 20, 22 and 24, which the
    // sample chips use as well. The part numbers follow one another.
    for (first, step, size) in [(57, 1, 0x200000), (18, 2, 0x400000)] {
        let chip = |i: u32, part| {
            extra.iter().find(|(n, b)| {
                b.len() == size && at(n) == Some(first + step * i) && number(n) == Some(part)
            })
        };
        for (name, _) in extra
            .iter()
            .filter(|(n, b)| b.len() == size && at(n) == Some(first))
        {
            let part = number(name)?;
            if let Some(chips) = (0..4).map(|i| chip(i, part + i)).collect() {
                return Some((program, chips));
            }
        }
    }
    None
}

fn samples(extra: &[(String, Vec<u8>)]) -> Vec<u8> {
    // The sample sockets use either four consecutive positions, or
    // two alternate ones. Exclude the smaller graphics chips and separate
    // digital music board. For overlapping socket numbers prefer the
    // contiguous set of sample part numbers.
    let tracks: Vec<&str> = music(extra)
        .into_iter()
        .flat_map(|m| m.1)
        .map(|c| c.0.as_str())
        .collect();
    let chips = |pos| {
        extra
            .iter()
            .filter(|(n, _)| !tracks.contains(&n.as_str()))
            .filter(move |(n, b)| socket(n) == Some(pos) && b.len() == 0x400000)
    };
    let stride = if chips(23).next().is_some() { 1 } else { 2 };
    let mut pcm = Vec::new();
    let mut last = None;
    for pos in (22..=25).step_by(stride) {
        let Some((name, data)) = chips(pos).min_by_key(|(name, _)| {
            let part = number(name).unwrap_or_default();
            if let Some(prev) = last {
                part.abs_diff(prev + 1)
            } else {
                let seq = chips(pos + stride as u32).any(|(n, _)| number(n) == part.checked_add(1));
                u32::from(!seq)
            }
        }) else {
            break;
        };
        last = number(name);
        pcm.extend_from_slice(data);
    }
    pcm
}

impl Audio {
    pub fn from_roms(extra: &[(String, Vec<u8>)]) -> Result<Option<Self>, String> {
        let Some((_, program)) = extra
            .iter()
            .find(|(n, _)| socket(n) == Some(21) && n.starts_with("ep"))
        else {
            return Ok(None);
        };
        let mut cpu = Sound::new(program.clone(), samples(extra), true)?;
        if let Some((program, chips)) = music(extra) {
            let mut program = program.to_vec();
            // The later board's 16-bit CPU has its program ROM byte-swapped.
            if chips[0].1.len() == 0x400000 {
                program.chunks_exact_mut(2).for_each(|w| w.swap(0, 1));
            }
            cpu.add_music(program, chips.iter().flat_map(|c| &c.1).copied().collect())?;
        }
        Ok(Some(Self {
            cpu,
            pcm: Vec::new(),
            sent: 0,
            lost: 0,
        }))
    }
    pub fn write(&mut self, data: u8) {
        if self.cpu.midi(data) {
            self.sent += 1
        } else {
            self.lost += 1
        }
    }
    pub fn frame(&mut self) {
        // Only retain the most recent audio block if the host skips polling.
        self.pcm.clear();
        self.cpu.run_48k(&mut self.pcm);
    }
    pub fn take(&mut self) -> Vec<i16> {
        std::mem::take(&mut self.pcm)
    }
    pub fn save(&self) -> Vec<u8> {
        self.cpu.save_state()
    }
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        self.cpu.load_state(bytes)?;
        self.pcm.clear();
        Ok(())
    }
    pub fn report(&self) -> String {
        format!(
            "sound sent={} dropped={} {}",
            self.sent,
            self.lost,
            self.cpu.report()
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn separate_sample_and_music_sockets() {
        let chips = vec![
            ("mpr-110.22".into(), vec![1; 0x400000]),
            ("mpr-120.22".into(), vec![2; 0x400000]),
            ("mpr-121.24".into(), vec![3; 0x400000]),
            ("mpr-122.26".into(), vec![4; 0x200000]),
        ];
        let buf = samples(&chips);
        assert_eq!((buf.len(), buf[0], buf[0x400000]), (0x800000, 2, 3));
        assert!(music(&chips).is_none());
    }
    #[test]
    fn the_music_board_keeps_its_chips_out_of_the_samples() {
        // Star Wars Trilogy's sockets: 22 and 24 exist on both boards.
        let chip = |name: &str, fill| (name.to_string(), vec![fill; 0x400000]);
        let mut chips = vec![
            chip("mpr-377.22", 3),
            chip("mpr-378.24", 4),
            chip("mpr-375.18", 1),
            chip("mpr-376.20", 2),
        ];
        chips.extend([
            chip("mpr-355.22", 5),
            chip("mpr-357.24", 6),
            ("epr-384.2".into(), vec![9; 0x20000]),
        ]);
        let (program, tracks) = music(&chips).unwrap();
        assert_eq!(program[0], 9);
        assert_eq!(
            tracks.iter().map(|c| c.1[0]).collect::<Vec<_>>(),
            [1, 2, 3, 4]
        );
        let pcm = samples(&chips);
        assert_eq!((pcm.len(), pcm[0], pcm[0x400000]), (0x800000, 5, 6));
        // Daytona USA 2 names the sockets ".ic18"; Scud Race has four of
        // half the size at 57.
        let early = (0..4)
            .map(|n| {
                (
                    format!("mpr-{}.{}", 603 + n, 57 + n),
                    vec![n as u8; 0x200000],
                )
            })
            .collect::<Vec<_>>();
        let mut early = [early, vec![("epr-612.2".to_string(), vec![0; 0x20000])]].concat();
        assert_eq!(music(&early).unwrap().1.len(), 4);
        early.remove(2);
        assert!(music(&early).is_none());
        chips.iter_mut().for_each(|c| c.0 = c.0.replace('.', ".ic"));
        assert!(music(&chips).is_some());
    }
}
