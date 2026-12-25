//! Capture side of the video board (Real3D Pro-1000). Nothing here is
//! interpreted yet: every word the CPU or the DMA controller writes to
//! the video board's address range (0x8400_0000-0x9FFF_FFFF, measured: the
//! step 2.x program's DMA destinations 0x8800_0000, 0x8Cxx_xxxx,
//! 0x9C00_0000) is kept in a sparse word store, and each 16 MiB region
//! counts its writes, so the command and data formats can be worked out
//! from real traffic (black box) before a renderer is written.

use std::collections::BTreeMap;

mod state;

/// Base and size of the captured window.
pub const BASE: u32 = 0x8400_0000;
pub const END: u32 = 0xA000_0000;
const PAGE: u32 = 4096;

#[derive(Clone, Default)]
pub struct Region {
    pub writes: u64,
    pub first: Option<(u32, u32)>,
    pub last: Option<(u32, u32)>,
    /// Lowest and highest address written.
    pub span: Option<(u32, u32)>,
}

#[derive(Clone, Default)]
pub struct Capture {
    /// 4 KiB pages of 32-bit words (big-endian CPU view), by page address.
    pages: BTreeMap<u32, Box<[u32; 1024]>>,
    /// Per 16 MiB region (address >> 24).
    pub regions: BTreeMap<u32, Region>,
    pub reads: u64,
    /// Texture port uploads (diagnostic, not saved): both header words in
    /// the device's byte order and the highest word offset written.
    pub uploads: Vec<(u32, u32, u32)>,
    upload_open: bool,
    /// Decoded texture memory.
    pub textures: crate::texture::Textures,
    /// Header words of the upload still in the port, placed when the next
    /// upload starts or the frame is submitted.
    pending: Option<(u32, u32)>,
    /// The graphics ROM, the source of uploads through the ROM port.
    pub(crate) rom: Option<std::sync::Arc<crate::geometry::VideoRom>>,
    /// ROM port requests (diagnostic, not saved): source, header, length.
    pub rom_uploads: Vec<[u32; 3]>,
}

/// The texture port: every upload starts again at its first word.
const TEXTURE_PORT: u32 = 0x9400_0000;
/// The ROM port: three words copy a texture straight from the graphics
/// ROM. Measured (Daytona USA 2 PE loads every course this way): the word
/// address in the ROM, the same header word as the texture port's second,
/// then the kind and length like its first; the last word starts the copy.
const ROM_PORT: u32 = 0x9000_0000;
const MAX_UPLOAD_LOG: usize = 4096;

impl Capture {
    pub fn contains(a: u32) -> bool {
        (BASE..END).contains(&a)
    }

    /// A write of `n` bytes (value as the CPU sees it, big-endian).
    pub fn write(&mut self, a: u32, n: usize, v: u64) {
        // Both DMA engines issue aligned words. Look up their page once,
        // keeping byte merging for narrow and cross-page accesses.
        let word = if n == 4 && a & 3 == 0 {
            let page = self.pages.entry(a & !(PAGE - 1)).or_insert_with(|| Box::new([0; 1024]));
            page[((a & (PAGE - 1)) / 4) as usize] = v as u32;
            v as u32
        } else {
            for i in 0..n as u32 {
                let byte = (v >> (8 * (n as u32 - 1 - i))) as u8;
                let at = a.wrapping_add(i);
                let page = self.pages.entry(at & !(PAGE - 1)).or_insert_with(|| Box::new([0; 1024]));
                let w = &mut page[((at & (PAGE - 1)) / 4) as usize];
                let shift = 8 * (3 - (at & 3));
                *w = (*w & !(0xFF << shift)) | (byte as u32) << shift;
            }
            self.word(a & !3)
        };
        match a >> 24 {
            0x94 => self.note_upload(a, n),
            0x88 => self.place_texture(),
            0x90 if (a..a + n as u32).contains(&(ROM_PORT + 8)) => self.copy_from_rom(),
            _ => {}
        }
        let r = self.regions.entry(a >> 24).or_default();
        r.writes += 1;
        r.first.get_or_insert((a, word));
        r.last = Some((a, word));
        r.span = Some(r.span.map_or((a, a), |(lo, hi)| (lo.min(a), hi.max(a))));
    }

    fn note_upload(&mut self, a: u32, n: usize) {
        let header = TEXTURE_PORT + 4;
        if (a..a + n as u32).contains(&header) {
            self.place_texture();
            let head = (self.word(TEXTURE_PORT).swap_bytes(), self.word(header).swap_bytes());
            self.pending = Some(head);
            if self.uploads.len() < MAX_UPLOAD_LOG {
                self.uploads.push((head.0, head.1, 1));
                self.upload_open = true;
            } else {
                self.upload_open = false;
            }
        } else if self.upload_open {
            if let Some(last) = self.uploads.last_mut() {
                last.2 = last.2.max((a + n as u32 - 1 - TEXTURE_PORT) / 4);
            }
        }
    }

    fn copy_from_rom(&mut self) {
        // Uploads take effect in the order the program makes them.
        self.place_texture();
        let [from, h1, h0] = [0, 4, 8].map(|o| self.word(ROM_PORT + o).swap_bytes());
        if self.rom_uploads.len() < MAX_UPLOAD_LOG {
            self.rom_uploads.push([from, h1, h0]);
        }
        if let (Some(rom), Some(up)) = (&self.rom, crate::texture::Upload::parse(h1)) {
            self.textures.place(&up, |n| rom.word(from.wrapping_add(n as u32)).unwrap_or(0));
        }
    }

    /// Places the upload in the port into texture memory (once).
    pub fn place_texture(&mut self) {
        let Some((_, h1)) = self.pending.take() else { return };
        if let Some(up) = crate::texture::Upload::parse(h1) {
            let pages = &self.pages;
            let word = |n: usize| {
                let a = TEXTURE_PORT + 8 + 4 * n as u32;
                pages.get(&(a & !(PAGE - 1))).map_or(0, |p| p[((a & (PAGE - 1)) / 4) as usize]).swap_bytes()
            };
            self.textures.place(&up, word);
        }
    }

    pub fn word(&self, a: u32) -> u32 {
        self.pages.get(&(a & !(PAGE - 1))).map_or(0, |p| p[((a & (PAGE - 1)) / 4) as usize])
    }

    /// Reads return what was written (status registers are added as they
    /// are measured).
    pub fn read(&mut self, a: u32, n: usize) -> u64 {
        self.reads += 1;
        (0..n as u32).fold(0, |v, i| {
            let at = a.wrapping_add(i);
            v << 8 | (self.word(at & !3) >> (8 * (3 - (at & 3)))) as u8 as u64
        })
    }

    /// All captured words of a region in address order (for analysis tools).
    pub fn dump(&self, lo: u32, hi: u32) -> Vec<(u32, u32)> {
        let mut out = Vec::new();
        for (&page, words) in self.pages.range(lo & !(PAGE - 1)..hi) {
            for (i, &w) in words.iter().enumerate() {
                let a = page + 4 * i as u32;
                if (lo..hi).contains(&a) && w != 0 {
                    out.push((a, w));
                }
            }
        }
        out
    }

    /// Writes each region's span as a dense big-endian image to `dir`
    /// (`<region base>.bin`, starting at the lowest written word) for
    /// offline analysis; returns the files written.
    pub fn dump_to(&self, dir: &std::path::Path) -> std::io::Result<Vec<std::path::PathBuf>> {
        std::fs::create_dir_all(dir)?;
        let mut files = Vec::new();
        for (r, g) in &self.regions {
            let Some((lo, hi)) = g.span else { continue };
            let (lo, hi) = (lo & !3, (hi | 3) + 1);
            let mut bytes = Vec::with_capacity((hi - lo) as usize);
            let mut a = lo;
            while a < hi {
                bytes.extend(self.word(a).to_be_bytes());
                a += 4;
            }
            let path = dir.join(format!("{:08X}_{:08X}.bin", r << 24, lo));
            std::fs::write(&path, bytes)?;
            files.push(path);
        }
        Ok(files)
    }

    pub fn report(&self) -> String {
        let mut s = format!("video board capture: {} pages, {} reads", self.pages.len(), self.reads);
        for (r, g) in &self.regions {
            s += &format!(
                "\n  {:08X}: {} writes, span {:08X?}, first {:08X?}, last {:08X?}",
                r << 24, g.writes, g.span, g.first, g.last
            );
        }
        if !self.rom_uploads.is_empty() {
            s += &format!("\n  uploads from the graphics ROM: {} (address header1 header0)", self.rom_uploads.len());
            for [a, h1, h0] in self.rom_uploads.iter().take(400) {
                s += &format!("\n    {a:08X} {h1:08X} {h0:08X}");
            }
        }
        if !self.uploads.is_empty() {
            s += &format!("\n  texture uploads: {} (header0 header1 last word)", self.uploads.len());
            for (i, (h0, h1, last)) in self.uploads.iter().enumerate().take(400) {
                s += &format!("\n    {i:4}: {h0:08X} {h1:08X} {last:6}");
            }
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn writes_of_any_size_land_in_their_words_and_regions() {
        let mut c = Capture::default();
        c.write(0x8800_0000, 4, 0x1122_3344);
        c.write(0x8800_0005, 1, 0xAB);
        c.write(0x8C00_0002, 2, 0xBEEF);
        assert_eq!(c.word(0x8800_0000), 0x1122_3344);
        assert_eq!(c.word(0x8800_0004), 0x00AB_0000);
        assert_eq!(c.read(0x8C00_0002, 2), 0xBEEF);
        assert_eq!(c.regions[&0x88].writes, 2);
        assert_eq!(c.regions[&0x8C].span, Some((0x8C00_0002, 0x8C00_0002)));
        assert_eq!(c.dump(0x8800_0000, 0x8800_0010), [(0x8800_0000, 0x1122_3344), (0x8800_0004, 0x00AB_0000)]);
        assert!(Capture::contains(0x9C00_0000) && !Capture::contains(0xA000_0000));
    }

    #[test]
    fn each_texture_upload_logs_its_header_and_length() {
        let mut c = Capture::default();
        for (h0, h1, words) in [(0x0005_555Cu32, 0x00F6_F060u32, 10u32), (0x0000_1234, 0x0000_0040, 3)] {
            c.write(TEXTURE_PORT, 4, h0.swap_bytes() as u64);
            c.write(TEXTURE_PORT + 4, 4, h1.swap_bytes() as u64);
            for i in 2..words {
                c.write(TEXTURE_PORT + 4 * i, 4, 0x7AE2_7AE2);
            }
        }
        assert_eq!(c.uploads, [(0x0005_555C, 0x00F6_F060, 9), (0x0000_1234, 0x0000_0040, 2)]);
    }

    #[test]
    fn uploads_reach_texture_memory_at_submission_and_survive_a_save() {
        let mut c = Capture::default();
        // A 32 x 32 texture at (64, 32) on page 0, every texel 0x1234.
        c.write(TEXTURE_PORT, 4, 0x0005_555Cu32.swap_bytes() as u64);
        c.write(TEXTURE_PORT + 4, 4, 0x00E0_0082u32.swap_bytes() as u64);
        for n in 0..512 {
            c.write(TEXTURE_PORT + 8 + 4 * n, 4, 0x1234_1234u32.swap_bytes() as u64);
        }
        assert_eq!(c.textures.texel(64, 32), 0);
        // Save with the upload still in the port: the state carries it.
        let mut state = vec![];
        c.save_pages(&mut state);
        c.write(0x8800_0000, 4, 0xADDE_ADDE);
        assert_eq!((c.textures.texel(64, 32), c.textures.texel(95, 63)), (0x1234, 0x1234));
        assert_eq!(c.textures.texel(96, 32), 0);
        let (mut back, tail) = Capture::restore_pages(&state).unwrap();
        assert!(tail.is_empty());
        back.place_texture();
        assert_eq!(back.textures.texel(95, 63), 0x1234);
        // Placed once only: a second submission changes nothing.
        let g = c.textures.generation;
        c.write(0x8800_0000, 4, 0xADDE_ADDE);
        assert_eq!(c.textures.generation, g);
    }

    #[test]
    fn the_program_can_have_textures_copied_from_the_graphics_rom() {
        let mut c = Capture::default();
        let chips = (26..42).map(|n| (format!("mpr-1.{n}"), vec![0x5a; 0x20_0000])).collect();
        let rom = std::sync::Arc::new(crate::geometry::VideoRom::from_extra(chips));
        // Sixteen 2 MB chips end at word 1000000.
        let from = 0x80_0100u32;
        assert_eq!(rom.word(from), Some(0x5a5a_5a5a));
        c.rom = Some(rom);
        // 32 x 32 at (64, 32); the last of the three words starts it.
        c.write(ROM_PORT, 4, from.swap_bytes() as u64);
        c.write(ROM_PORT + 4, 4, 0x00E0_0082u32.swap_bytes() as u64);
        assert_eq!(c.textures.texel(64, 32), 0);
        c.write(ROM_PORT + 8, 4, 0x0000_155Cu32.swap_bytes() as u64);
        assert_eq!((c.textures.texel(64, 32), c.textures.texel(95, 63)), (0x5a5a, 0x5a5a));
        assert_eq!(c.textures.texel(96, 32), 0);
    }
}
