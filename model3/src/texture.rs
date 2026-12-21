//! Texture memory of the video board, worked out from the uploads of
//! Scud Race and Virtua Fighter 3 (black box: the upload stream and the
//! pictures it forms, compared with the polygons that use them).
//!
//! Uploads go through the texture port (0x9400_0000, the stream starts
//! again at the port's first word each time). Two header words in the
//! device's byte order, then 16-bit texels, two per word, high half first:
//! - word 0: 0x0005_555C for every texture seen (kind and length).
//! - word 1: x = bits 0-5 x 32 texels, y = bits 7-11 x 32 texels, page =
//!   bit 20 (two 2048 x 1024 pages), width = 32 << bits 14-15, height =
//!   32 << bits 12-13, bit 6 = the smaller copies (mipmaps) follow.
//! The texels of a level come in 8 x 8 tiles in row order; within a tile
//! the index bits are x0, y0, x1, x2, y1, y2 (all four 2 x 2 quads of a
//! 4 x 4 block, then the next block). Texels are 1-5-5-5 (bit 15 a flag,
//! then red, green, blue).
//!
//! A polygon names its texture in the low bytes of its header words:
//! word 3 = size (width 32 << bits 3-5, height 32 << bits 0-2), word 4 =
//! x / 64 (bits 0-4) and the page (bit 6), word 5 = y / 32 (bits 0-4) and
//! the odd 32 of x (bit 7). Measured: with this layout every textured
//! polygon of both captures (17251 Scud, 11658 VF3) lies inside one
//! uploaded 256 x 256 slot; with the page in word 5 bit 7, 93% / 67%. VF3
//! shows it plainly: fighter polygons all name one page, the stage the
//! other. Word 5 bit 7's role is the open part (seen on 32-wide textures
//! only). Word 6 bit 10 turns texturing on, bits 7-9 = 7 read the texels
//! as 4-4-4-4 red, green, blue, alpha (else 1-5-5-5), bit 31 cuts out
//! 1-5-5-5 texels with bit 15 set (VF3's palm leaves: 0x8000 around the
//! leaves). Vertex texture coordinates wrap; they are 1/8 texel, or whole
//! texels when header word 1 bit 6 is set. Measured: per texture, the
//! coordinates the polygons use span exactly the texture at those scales
//! (a quarter of it at 1/16), and VF3's faces only show right with them.

pub const SHEET_W: usize = 2048;
pub const SHEET_H: usize = 2048;
/// Each page is 2048 x 1024; page 1 is stored below page 0.
const PAGE_H: usize = 1024;
const BLOCK: usize = 32;
const BLOCKS_X: usize = SHEET_W / BLOCK;
const BLOCKS: usize = BLOCKS_X * (SHEET_H / BLOCK);

/// One upload's header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Upload {
    pub x: usize,
    pub y: usize,
    pub width: usize,
    pub height: usize,
    pub mipmaps: bool,
}

impl Upload {
    /// Parses the two header words (device byte order).
    pub fn parse(word0: u32, word1: u32) -> Option<Self> {
        // Only the texture kind is understood (the 0x080C kind carries 256
        // words of another table).
        if word0 & 0xFF != 0x5C {
            return None;
        }
        let page = (word1 >> 20 & 1) as usize;
        let up = Self {
            x: (word1 & 0x3F) as usize * 32,
            y: page * PAGE_H + (word1 >> 7 & 0x1F) as usize * 32,
            width: 32 << (word1 >> 14 & 3),
            height: 32 << (word1 >> 12 & 3),
            mipmaps: word1 & 0x40 != 0,
        };
        (up.x + up.width <= SHEET_W && up.y + up.height <= (page + 1) * PAGE_H).then_some(up)
    }

    /// Words of texel data after the header (the first level only is
    /// placed; the smaller copies follow it).
    pub fn level0_words(&self) -> usize {
        self.width * self.height / 2
    }
}

/// Position of texel `i` of a level `width` texels wide.
#[inline]
pub fn untile(i: usize, width: usize) -> (usize, usize) {
    let tile = i >> 6;
    let tiles_x = width / 8;
    let x = (tile % tiles_x) * 8 | (i & 1) | (i >> 2 & 3) << 1;
    let y = (tile / tiles_x) * 8 | (i >> 1 & 1) | (i >> 4 & 3) << 1;
    (x, y)
}

#[derive(Clone)]
pub struct Textures {
    texels: Vec<u16>,
    /// 32 x 32 blocks that hold uploaded texels (for savestates).
    used: Vec<bool>,
    /// Bumped by every upload placed.
    pub generation: u64,
}

impl Default for Textures {
    fn default() -> Self {
        Self { texels: vec![0; SHEET_W * SHEET_H], used: vec![false; BLOCKS], generation: 0 }
    }
}

impl Textures {
    /// Places an upload's first level; `word(n)` is data word n (0 = the
    /// first word after the header), in the device's byte order.
    pub fn place(&mut self, up: &Upload, word: impl Fn(usize) -> u32) {
        for n in 0..up.level0_words() {
            let w = word(n);
            for (half, texel) in [(0, (w >> 16) as u16), (1, w as u16)] {
                let (x, y) = untile(2 * n + half, up.width);
                self.texels[(up.y + y) * SHEET_W + up.x + x] = texel;
            }
        }
        for by in up.y / BLOCK..(up.y + up.height).div_ceil(BLOCK) {
            for bx in up.x / BLOCK..(up.x + up.width).div_ceil(BLOCK) {
                self.used[by * BLOCKS_X + bx] = true;
            }
        }
        self.generation += 1;
    }

    #[inline]
    pub fn texel(&self, x: usize, y: usize) -> u16 {
        self.texels[y * SHEET_W + x]
    }

    pub(crate) fn save(&self, out: &mut Vec<u8>) {
        let used: Vec<usize> = (0..BLOCKS).filter(|&b| self.used[b]).collect();
        out.extend((used.len() as u32).to_le_bytes());
        for b in used {
            out.extend((b as u16).to_le_bytes());
            let (x0, y0) = (b % BLOCKS_X * BLOCK, b / BLOCKS_X * BLOCK);
            for y in y0..y0 + BLOCK {
                for t in &self.texels[y * SHEET_W + x0..y * SHEET_W + x0 + BLOCK] {
                    out.extend(t.to_le_bytes());
                }
            }
        }
    }

    pub(crate) fn restore(input: &[u8]) -> Result<(Self, &[u8]), String> {
        let (count, mut rest) = input.split_at_checked(4).ok_or("Missing texture memory")?;
        let count = u32::from_le_bytes(count.try_into().unwrap()) as usize;
        if count > BLOCKS {
            return Err("Invalid texture memory".into());
        }
        let mut t = Self::default();
        let stride = 2 + 2 * BLOCK * BLOCK;
        for _ in 0..count {
            let (block, tail) = rest.split_at_checked(stride).ok_or("Truncated texture memory")?;
            rest = tail;
            let b = u16::from_le_bytes([block[0], block[1]]) as usize;
            if b >= BLOCKS || t.used[b] {
                return Err("Invalid texture block".into());
            }
            t.used[b] = true;
            let (x0, y0) = (b % BLOCKS_X * BLOCK, b / BLOCKS_X * BLOCK);
            for (i, px) in block[2..].chunks_exact(2).enumerate() {
                t.texels[(y0 + i / BLOCK) * SHEET_W + x0 + i % BLOCK] = u16::from_le_bytes([px[0], px[1]]);
            }
        }
        Ok((t, rest))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// Bit 15 a flag (transparent where the polygon allows it), then
    /// 5-bit red, green, blue.
    Rgb1555,
    /// 4-bit red, green, blue, alpha (alpha in the low bits).
    Rgba4444,
    /// One 4-bit intensity plane of the 16-bit texel (the shift selects the
    /// nibble), used as coverage over the polygon's shaded color. Measured on
    /// Daytona USA 2 PE: its smoke and flame slots hold four independent
    /// 4-bit images, one per nibble, and word 6 formats 1-4 select them.
    Nibble(u8),
}

/// A polygon's texture: where it sits in the sheet, its size and format.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Binding {
    pub x: usize,
    pub y: usize,
    pub width: usize,
    pub height: usize,
    pub format: Format,
    /// Texels with bit 15 set are not drawn (1-5-5-5 only).
    pub contour: bool,
    /// Texels per unit of the vertex texture coordinates.
    pub uv_scale: f32,
}

/// Fraction bits of the vertex texture coordinates: header word 1 bit 6
/// clear / set. M3_UV=<clear>,<set> overrides (diagnostic).
fn uv_bits() -> (u32, u32) {
    static BITS: std::sync::OnceLock<(u32, u32)> = std::sync::OnceLock::new();
    *BITS.get_or_init(|| {
        std::env::var("M3_UV")
            .ok()
            .and_then(|v| {
                let (a, b) = v.split_once(',')?;
                Some((a.trim().parse().ok()?, b.trim().parse().ok()?))
            })
            .unwrap_or((3, 0))
    })
}

impl Binding {
    /// From a polygon's seven header words; None when it is not textured.
    pub fn from_header(h: &[u32; 7]) -> Option<Self> {
        if h[6] & 0x400 == 0 {
            return None;
        }
        let size = h[3] & 0xFF;
        let x = ((h[4] & 0x1F) << 1 | (h[5] >> 7 & 1)) as usize * 32;
        let y = (h[5] & 0x1F) as usize * 32 + (h[4] >> 6 & 1) as usize * PAGE_H;
        let width = 32usize << (size >> 3 & 7);
        let height = 32usize << (size & 7);
        let format = match h[6] >> 7 & 7 {
            7 => Format::Rgba4444,
            n @ 1..=4 => Format::Nibble(nibble_shift(n as u8)),
            _ => Format::Rgb1555,
        };
        let contour = h[6] >> 31 != 0;
        let (fine, coarse) = uv_bits();
        let uv_scale = 1.0 / (1u32 << if h[1] & 0x40 != 0 { coarse } else { fine }) as f32;
        (width <= SHEET_W && height <= PAGE_H).then_some(Self { x, y, width, height, format, contour, uv_scale })
    }

    /// The texel for vertex texture coordinates (wrapping).
    #[inline]
    pub fn sample(&self, tex: &Textures, u: f32, v: f32) -> u16 {
        // Hardware texture sizes are powers of two. Masking the signed
        // texel index also wraps negative coordinates across the seam.
        let wrap = |v: f32, size: usize| {
            let at = (v * self.uv_scale).floor() as i64;
            if size.is_power_of_two() {
                at as usize & (size - 1)
            } else {
                at.rem_euclid(size as i64) as usize
            }
        };
        let tx = wrap(u, self.width);
        let ty = wrap(v, self.height);
        tex.texel((self.x + tx) % SHEET_W, (self.y + ty) % SHEET_H)
    }
}

impl Binding {
    /// A texel as 8-bit red, green, blue and alpha (0 = not drawn).
    #[inline]
    pub fn rgba(&self, t: u16) -> ([u32; 3], u32) {
        match self.format {
            Format::Rgb1555 => (rgb(t), if self.contour && t & 0x8000 != 0 { 0 } else { 255 }),
            Format::Rgba4444 => {
                let n = |s: u16| (t >> s & 15) as u32 * 17;
                ([n(12), n(8), n(4)], n(0))
            }
            Format::Nibble(shift) => ([255; 3], (t >> shift & 15) as u32 * 17),
        }
    }

    /// Formats whose texels carry coverage (drawn after the opaque scene).
    pub fn has_alpha(&self) -> bool {
        matches!(self.format, Format::Rgba4444 | Format::Nibble(_))
    }
}

/// The nibble that 4-bit format `n` (1-4) reads: format 1 the top nibble.
/// Measured: with this order Daytona USA 2 PE's tyre smoke draws as soft
/// puffs; the reverse order draws the slot's flat gray planes as squares.
fn nibble_shift(n: u8) -> u8 {
    4 * (4 - n)
}

/// 1-5-5-5 texel to 8-bit RGB channels.
#[inline]
pub fn rgb(t: u16) -> [u32; 3] {
    let c = |s: u16| {
        let v = (t >> s & 31) as u32;
        v << 3 | v >> 2
    };
    [c(10), c(5), c(0)]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn upload_headers_place_textures_on_both_pages() {
        let a = Upload::parse(0x0005_555C, 0x00E6_F040).unwrap();
        assert_eq!(a, Upload { x: 0, y: 0, width: 256, height: 256, mipmaps: true });
        let b = Upload::parse(0x0005_555C, 0x00F6_FC58).unwrap();
        assert_eq!((b.x, b.y), (24 * 32, PAGE_H + 24 * 32));
        assert_eq!(a.level0_words(), 32768);
        assert!(Upload::parse(0x0000_080C, 0x8000_0000).is_none());
    }

    #[test]
    fn tiles_hold_two_by_two_quads_in_four_by_four_blocks() {
        let order: Vec<_> = (0..8).map(|i| untile(i, 256)).collect();
        assert_eq!(order, [(0, 0), (1, 0), (0, 1), (1, 1), (2, 0), (3, 0), (2, 1), (3, 1)]);
        assert_eq!(untile(16, 256), (0, 2));
        assert_eq!(untile(63, 256), (7, 7));
        assert_eq!(untile(64, 256), (8, 0));
        assert_eq!(untile(64 * 32, 256), (0, 8));
    }

    #[test]
    fn placed_texels_sample_with_wrapping_and_survive_a_save() {
        let mut t = Textures::default();
        let up = Upload::parse(0x0005_555C, 0x0010_0041).unwrap(); // 32 x 32 at (32, 1024)
        assert_eq!((up.x, up.y, up.width, up.height), (32, PAGE_H, 32, 32));
        t.place(&up, |n| ((2 * n as u32) << 16) | (2 * n as u32 + 1));
        let bind = Binding::from_header(&[0, 0, 0, 0, 0x60, 0x80, 0x400]).unwrap();
        assert_eq!((bind.x, bind.y, bind.width, bind.height, bind.format, bind.contour), (32, PAGE_H, 32, 32, Format::Rgb1555, false));
        // Texel index 3 is (1, 1); 8ths of a texel, wrapping by 32 texels.
        assert_eq!(bind.sample(&t, 8.0, 8.0), 3);
        assert_eq!(bind.sample(&t, 8.0 + 32.0 * 8.0, -31.0 * 8.0), 3);
        assert_eq!(bind.sample(&t, -0.5, -0.5), bind.sample(&t, 31.0 * 8.0, 31.0 * 8.0));
        // Word 1 bit 6: whole texels.
        let coarse = Binding::from_header(&[0, 0x40, 0, 0, 0x60, 0x80, 0x400]).unwrap();
        assert_eq!((coarse.uv_scale, coarse.sample(&t, 1.0, 1.0)), (1.0, 3));
        let mut saved = vec![];
        t.save(&mut saved);
        saved.push(9);
        let (back, tail) = Textures::restore(&saved).unwrap();
        assert_eq!(tail, [9]);
        assert_eq!(bind.sample(&back, 8.0, 8.0), 3);
        assert!(Textures::restore(&saved[..saved.len() - 2]).is_err());
        assert_eq!(rgb(0x7FFF), [255, 255, 255]);
        assert!(Binding::from_header(&[0; 7]).is_none());
    }

    #[test]
    fn word6_selects_the_texel_format_and_cut_outs() {
        let plain = Binding::from_header(&[0, 0, 0, 0, 0, 0, 0x0480_8400]).unwrap();
        assert_eq!(plain.rgba(0x8000), ([0; 3], 255));
        let palm = Binding::from_header(&[0, 0, 0, 0, 0, 0, 0x8480_8400]).unwrap();
        assert!(palm.contour);
        assert_eq!(palm.rgba(0x8000).1, 0);
        assert_eq!(palm.rgba(0x03E0), ([0, 255, 0], 255));
        let grate = Binding::from_header(&[0, 0, 0, 0, 0, 0, 0x0480_8781]).unwrap();
        assert_eq!(grate.format, Format::Rgba4444);
        assert_eq!(grate.rgba(0xBB3F), ([187, 187, 51], 255));
        assert_eq!(grate.rgba(0xF008).1, 136);
    }

    #[test]
    fn formats_one_to_four_read_one_nibble_as_coverage() {
        // Measured on Daytona USA 2 PE's smoke: word 6 bits 7-9 = 1 .. 4
        // select the nibbles from the top down (0x482 = 1, 0x584 = 3).
        let texel = 0x9C30;
        let alpha = |w6: u32| {
            let b = Binding::from_header(&[0, 0, 0, 0, 0, 0, w6]).unwrap();
            assert!(b.has_alpha());
            assert_eq!(b.rgba(texel).0, [255; 3]);
            b.rgba(texel).1
        };
        assert_eq!(alpha(0x0481_8482), 9 * 17);
        assert_eq!(alpha(0x0481_8504), 12 * 17);
        assert_eq!(alpha(0x0481_8584), 3 * 17);
        assert_eq!(alpha(0x0481_8604), 0);
        let plain = Binding::from_header(&[0, 0, 0, 0, 0, 0, 0x0480_8400]).unwrap();
        assert!(!plain.has_alpha());
    }
}
