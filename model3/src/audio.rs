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

fn samples(extra: &[(String, Vec<u8>)]) -> Vec<u8> {
    // The sample sockets use either four consecutive positions, or
    // two alternate ones. Exclude the smaller graphics chips and separate
    // digital music board. For overlapping socket numbers prefer the
    // contiguous set of sample part numbers.
    let chips = |pos| {
        extra
            .iter()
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
        let cpu = Sound::new(program.clone(), samples(extra), true)?;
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
    }
}
