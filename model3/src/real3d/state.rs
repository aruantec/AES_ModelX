//! Resident graphics memory survives frame boundaries. Only populated
//! pages and the submission counter affect drawing. Tracing is transient.
use super::{BASE, Capture, END, PAGE};

const TEXTURES: &[u8; 4] = b"TX01";

impl Capture {
    pub(crate) fn save_pages(&self, out: &mut Vec<u8>) {
        out.extend(
            self.regions
                .get(&0x88)
                .map_or(0, |r| r.writes)
                .to_le_bytes(),
        );
        out.extend((self.pages.len() as u32).to_le_bytes());
        for (&addr, words) in &self.pages {
            out.extend(addr.to_le_bytes());
            for word in words.iter() {
                out.extend(word.to_be_bytes());
            }
        }
        // Texture memory (optional block: states without it still load).
        out.extend(TEXTURES);
        let (h0, h1) = self.pending.unwrap_or((0, 0));
        out.push(self.pending.is_some() as u8);
        out.extend(h0.to_le_bytes());
        out.extend(h1.to_le_bytes());
        self.textures.save(out);
        self.textures.save_small(out);
    }

    pub(crate) fn restore_pages(input: &[u8]) -> Result<(Self, &[u8]), String> {
        let (header, bytes) = input.split_at_checked(12).ok_or("Missing video memory")?;
        let submissions = u64::from_le_bytes(header[..8].try_into().unwrap());
        let count = u32::from_le_bytes(header[8..].try_into().unwrap());
        if count > (END - BASE) / PAGE || submissions == u64::MAX {
            return Err("Invalid graphics state header".into());
        }
        let stride = PAGE as usize + 4;
        let (pages, tail) = bytes
            .split_at_checked(count as usize * stride)
            .ok_or("Truncated video memory")?;
        let mut next = Self::default();
        let mut prev = BASE - PAGE;
        for page in pages.chunks_exact(stride) {
            let addr = u32::from_le_bytes(page[..4].try_into().unwrap());
            if !Self::contains(addr) || addr % PAGE != 0 || addr <= prev {
                return Err("Invalid graphics page address".into());
            }
            prev = addr;
            let mut words = Box::new([0; 1024]);
            for (dst, src) in words.iter_mut().zip(page[4..].chunks_exact(4)) {
                *dst = u32::from_be_bytes(src.try_into().unwrap());
            }
            next.pages.insert(addr, words);
        }
        if submissions != 0 {
            next.regions.entry(0x88).or_default().writes = submissions;
        }
        let Some(rest) = tail.strip_prefix(TEXTURES) else {
            return Ok((next, tail));
        };
        let (head, rest) = rest.split_at_checked(9).ok_or("Truncated texture header")?;
        let word = |i: usize| u32::from_le_bytes(head[i..i + 4].try_into().unwrap());
        next.pending = match head[0] {
            0 => None,
            1 => Some((word(1), word(5))),
            _ => return Err("Invalid texture upload state".into()),
        };
        let (mut textures, rest) = crate::texture::Textures::restore(rest)?;
        let rest = textures.restore_small(rest)?;
        next.textures = textures;
        Ok((next, rest))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn pages_round_trip_with_partial_writes_and_submission() {
        let mut bus = Capture::default();
        bus.write(0x8e000ffe, 4, 0x12345678);
        bus.write(0x88000000, 4, 0);
        let mut b = vec![];
        bus.save_pages(&mut b);
        assert!(Capture::restore_pages(&b[..b.len() - 1]).is_err());
        b.push(5);
        let (mut video, tail) = Capture::restore_pages(&b).unwrap();
        assert_eq!(video.read(0x8e000ffe, 4), 0x12345678);
        assert_eq!(video.regions[&0x88].writes, 1);
        assert_eq!(tail, &[5]);
        for addr in [0x88000000_u32, 0x8e000001, END, 0] {
            b[4112..4116].copy_from_slice(&addr.to_le_bytes());
            assert!(Capture::restore_pages(&b).is_err());
        }
    }
}
