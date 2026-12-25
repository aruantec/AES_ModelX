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
const SMALL: &[u8; 4] = b"MIP1";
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
    /// Parses the second header word (device byte order).
    pub fn parse(word1: u32) -> Option<Self> {
        // The first word tells the length (word count times 8, plus 4).
        // Textures have these bits in the second; the other kind seen, with
        // 0x80000000 there, carries 256 words of another table.
        if word1 >> 21 != 7 {
            return None;
        }
        let page = (word1 >> 20 & 1) as usize;
        let up = Self {
            x: (word1 & 0x3F) as usize * 32,
            y: page * PAGE_H + (word1 >> 7 & 0x1F) as usize * 32,
            // Bits 12 and 13 are set in every upload seen; the distance between
            // pictures in the ROM fits a height from bits 17 to 19.
            width: 32 << (word1 >> 14 & 7),
            height: 32 << (word1 >> 17 & 7),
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

/// Level 0 and the seven smaller copies, 256 x 256 down to 2 x 2.
pub const LEVELS: usize = 8;

#[derive(Clone)]
pub struct Textures {
    texels: Vec<u16>,
    /// The smaller copies, each a sheet of half the size of the one before.
    /// Uploads bring them along; they are rebuilt from level 0 after a load.
    small: Vec<Vec<u16>>,
    /// 32 x 32 blocks that hold uploaded texels (for savestates).
    used: Vec<bool>,
    /// Bumped by every upload placed.
    pub generation: u64,
}

impl Default for Textures {
    fn default() -> Self {
        let small = (1..LEVELS).map(|n| vec![0; (SHEET_W >> n) * (SHEET_H >> n)]).collect();
        Self { texels: vec![0; SHEET_W * SHEET_H], small, used: vec![false; BLOCKS], generation: 0 }
    }
}

impl Textures {
    /// Places an upload's first level; `word(n)` is data word n (0 = the
    /// first word after the header), in the device's byte order.
    pub fn place(&mut self, up: &Upload, word: impl Fn(usize) -> u32) {
        // Texel `i` of the stream: two in a word, the first on top.
        let data = |i: usize| (word(i / 2) >> (16 * (!i & 1))) as u16;
        for i in 0..up.width * up.height {
            let (x, y) = untile(i, up.width);
            self.texels[(up.y + y) * SHEET_W + up.x + x] = data(i);
        }
        let mut first = up.width * up.height;
        for (n, sheet) in self.small.iter_mut().enumerate().map(|(i, s)| (i + 1, s)) {
            let (width, height) = (up.width >> n, up.height >> n);
            if width < 2 || height < 2 {
                break;
            }
            let (x0, y0, stride) = (up.x >> n, up.y >> n, SHEET_W >> n);
            if up.mipmaps {
                for i in 0..width * height {
                    let (x, y) = if width >= 8 && height >= 8 {
                        untile(i, width)
                    } else {
                        // Smaller than a tile. The order is an assumption; few pixels show it.
                        (i % width, i / width)
                    };
                    sheet[(y0 + y) * stride + x0 + x] = data(first + i);
                }
                first += width * height;
            } else {
                // No copies: take every second texel, which is right for any format.
                for y in 0..height {
                    for x in 0..width {
                        sheet[(y0 + y) * stride + x0 + x] = self.texels[((up.y + (y << n)) * SHEET_W) + up.x + (x << n)];
                    }
                }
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

    /// One level's texels and its row length.
    #[inline]
    pub fn level(&self, n: usize) -> (&[u16], usize) {
        if n == 0 { (&self.texels, SHEET_W) } else { (&self.small[n - 1], SHEET_W >> n) }
    }

    /// Fills the smaller copies of the used blocks from level 0.
    fn rebuild_small(&mut self) {
        for b in (0..BLOCKS).filter(|&b| self.used[b]) {
            let (x0, y0) = (b % BLOCKS_X * BLOCK, b / BLOCKS_X * BLOCK);
            for (i, sheet) in self.small.iter_mut().enumerate() {
                let n = i + 1;
                for y in 0..BLOCK >> n {
                    for x in 0..BLOCK >> n {
                        sheet[((y0 >> n) + y) * (SHEET_W >> n) + (x0 >> n) + x] =
                            self.texels[(y0 + (y << n)) * SHEET_W + x0 + (x << n)];
                    }
                }
            }
        }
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

    /// The smaller copies as an optional block after the texels.
    pub(crate) fn save_small(&self, out: &mut Vec<u8>) {
        out.extend(SMALL);
        for b in (0..BLOCKS).filter(|&b| self.used[b]) {
            for (i, sheet) in self.small.iter().take(5).enumerate() {
                for at in Self::small_block(b, i + 1) {
                    out.extend(sheet[at].to_le_bytes());
                }
            }
        }
        for t in self.small[5..].iter().flatten() {
            out.extend(t.to_le_bytes());
        }
    }

    /// Texel positions of a 32 x 32 block in copy `n` (1 to 5).
    fn small_block(b: usize, n: usize) -> impl Iterator<Item = usize> {
        let (x0, y0) = (b % BLOCKS_X * BLOCK >> n, b / BLOCKS_X * BLOCK >> n);
        let (side, stride) = (BLOCK >> n, SHEET_W >> n);
        (0..side * side).map(move |i| (y0 + i / side) * stride + x0 + i % side)
    }

    /// States from before the copies were kept do not have the block.
    pub(crate) fn restore_small<'a>(&mut self, input: &'a [u8]) -> Result<&'a [u8], String> {
        let Some(mut rest) = input.strip_prefix(SMALL) else {
            return Ok(input);
        };
        let mut next = || {
            let (v, tail) = rest.split_first_chunk::<2>().ok_or("Truncated texture copies")?;
            rest = tail;
            Ok::<_, String>(u16::from_le_bytes(*v))
        };
        for b in (0..BLOCKS).filter(|&b| self.used[b]) {
            for (i, sheet) in self.small.iter_mut().take(5).enumerate() {
                for at in Self::small_block(b, i + 1) {
                    sheet[at] = next()?;
                }
            }
        }
        for t in self.small[5..].iter_mut().flatten() {
            *t = next()?;
        }
        Ok(rest)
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
        t.rebuild_small();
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
    /// Every second repeat runs backwards, across and down.
    pub mirror: [bool; 2],
    /// Filtering reaches over the edge to the next repeat, across and down.
    pub repeat: [bool; 2],
    /// Smallest copy that still holds this texture.
    levels: u32,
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
        (width <= SHEET_W && height <= PAGE_H).then_some(Self {
            x,
            y,
            width,
            height,
            format,
            contour,
            uv_scale,
            mirror: [h[2] & 2 != 0, h[2] & 1 != 0],
            repeat: [h[3] & 0x80 != 0, h[3] & 0x40 != 0],
            levels: (width.min(height).trailing_zeros() - 1).min(LEVELS as u32 - 1),
        })
    }

    /// The column or row in the sheet for texel `i` of a copy with `size` texels.
    #[inline(always)]
    fn place(i: i32, size: i32, mirror: bool) -> usize {
        let at = i & (size - 1);
        (if mirror && i & size != 0 { size - 1 - at } else { at }) as usize
    }

    /// Four texels around a point, in 16-bit lanes: red, green, blue, alpha.
    /// Cut out texels count as nothing, so that they do not darken an edge.
    #[inline(always)]
    fn smooth(&self, tex: &Textures, u: f32, v: f32, level: u32) -> u64 {
        let (texels, stride) = tex.level(level as usize);
        let k = 256. / (1u32 << level) as f32;
        // Saturating: coordinates come from guest memory.
        let at = [(u * k - 128.).floor() as i32, (v * k - 128.).floor() as i32];
        let size = [(self.width >> level) as i32, (self.height >> level) as i32];
        let mut near = [[0usize; 2]; 2];
        for i in 0..2 {
            let a = at[i] >> 8;
            let mut b = a + 1;
            let mut a2 = a;
            if !self.repeat[i] {
                // Stay in the repeat that the point itself is in.
                let own = (at[i].wrapping_add(128)) >> 8 & !(size[i] - 1);
                a2 = a.max(own);
                b = b.min(own + size[i] - 1);
            }
            near[i] = [Self::place(a2, size[i], self.mirror[i]), Self::place(b, size[i], self.mirror[i])];
        }
        let [fu, fv] = at.map(|a| (a & 255) as u64);
        let both = fu * fv >> 8;
        let weights = [256 - fu - fv + both, fu - both, fv - both, both];
        let (x0, y0) = (self.x >> level, self.y >> level);
        let mut sum = 0;
        for (n, w) in weights.into_iter().enumerate() {
            let x = (x0 + near[0][n & 1]) & (stride - 1);
            let y = (y0 + near[1][n >> 1]) & ((SHEET_H >> level) - 1);
            let t = texels[y * stride + x];
            sum += self.lanes(t) * w;
        }
        sum >> 8 & 0x00ff_00ff_00ff_00ff
    }

    /// The color at a point (texels from the texture's corner) for a level
    /// of detail in 256ths: red, green, blue and coverage. None: cut out.
    #[inline]
    pub fn sample(&self, tex: &Textures, u: f32, v: f32, detail: i32) -> Option<[u32; 4]> {
        let detail = detail.clamp(0, (self.levels * 256) as i32) as u32;
        let (level, part) = (detail >> 8, (detail & 255) as u64);
        let mut c = self.smooth(tex, u, v, level);
        if part != 0 {
            let far = self.smooth(tex, u, v, level + 1);
            c = (c * (256 - part) + far * part) >> 8 & 0x00ff_00ff_00ff_00ff;
        }
        let [r, g, b, a] = [48, 32, 16, 0].map(|s| (c >> s) as u32 & 255);
        if self.contour {
            if a < 128 {
                return None;
            }
            let full = |c: u32| (c * 255 / a).min(255);
            let alpha = if self.has_alpha() { a } else { 255 };
            return Some([full(r), full(g), full(b), alpha]);
        }
        Some([r, g, b, a])
    }
}

impl Binding {
    /// A texel spread over 16-bit lanes (see `smooth`).
    #[inline(always)]
    fn lanes(&self, t: u16) -> u64 {
        let t = t as u64;
        match self.format {
            Format::Rgb1555 => {
                if self.contour && t & 0x8000 != 0 {
                    return 0;
                }
                let c = (t & 0x7c00) << 38 | (t & 0x3e0) << 27 | (t & 0x1f) << 16;
                (c * 33 >> 2) & 0x00ff_00ff_00ff_0000 | 255
            }
            Format::Rgba4444 => {
                ((t & 0xf000) << 36 | (t & 0xf00) << 24 | (t & 0xf0) << 12 | t & 15) * 17
            }
            Format::Nibble(shift) => 0x00ff_00ff_00ff_0000 | (t >> shift & 15) * 17,
        }
    }

    /// A texel as 8-bit red, green, blue and alpha (0 = not drawn).
    #[cfg(test)]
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
        let a = Upload::parse(0x00E6_F040).unwrap();
        assert_eq!(a, Upload { x: 0, y: 0, width: 256, height: 256, mipmaps: true });
        let b = Upload::parse(0x00F6_FC58).unwrap();
        assert_eq!((b.x, b.y), (24 * 32, PAGE_H + 24 * 32));
        assert_eq!(a.level0_words(), 32768);
        // Measured in Star Wars Trilogy: 128 x 128 pictures lie 0x2AAC words
        // apart in the ROM, and sizes need not be square.
        let c = Upload::parse(0x00E4_B664).unwrap();
        assert_eq!((c.x, c.y, c.width, c.height), (1152, 384, 128, 128));
        let d = Upload::parse(0x00F2_B460).unwrap();
        assert_eq!((d.y, d.width, d.height), (PAGE_H + 8 * 32, 128, 64));
        assert!(Upload::parse(0x8000_0000).is_none());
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
        let up = Upload::parse(0x00F0_0041).unwrap(); // 32 x 32 at (32, 1024), with copies
        assert_eq!((up.x, up.y, up.width, up.height), (32, PAGE_H, 32, 32));
        // Level 0 counts up in blue and green, the first copy is all red.
        t.place(&up, |n| if n < 512 { ((2 * n as u32) << 16) | (2 * n as u32 + 1) } else { 0x7c00_7c00 });
        let bind = Binding::from_header(&[0, 0, 0, 0, 0x60, 0x80, 0x400]).unwrap();
        assert_eq!((bind.x, bind.y, bind.width, bind.height, bind.format, bind.contour), (32, PAGE_H, 32, 32, Format::Rgb1555, false));
        // The middle of a texel shows it alone. Index 3 is (1, 1).
        let three = Some([0, 0, 24, 255]);
        assert_eq!(bind.sample(&t, 1.5, 1.5, 0), three);
        assert_eq!(bind.sample(&t, 1.5 + 32., 1.5 - 64., 0), three);
        // Between texels 0 and 1; and the smaller copy further away.
        assert_eq!(bind.sample(&t, 1.0, 0.5, 0).unwrap()[2], 4);
        assert_eq!(bind.sample(&t, 1.5, 1.5, 256), Some([255, 0, 0, 255]));
        assert_eq!(bind.sample(&t, 1.5, 1.5, 128).unwrap()[0], 127);
        // Word 1 bit 6: whole texels instead of eighths.
        let coarse = Binding::from_header(&[0, 0x40, 0, 0, 0x60, 0x80, 0x400]).unwrap();
        assert_eq!((bind.uv_scale, coarse.uv_scale), (0.125, 1.0));
        // Mirrored: the second copy runs backward.
        let mirror = Binding::from_header(&[0, 0, 3, 0xc0, 0x60, 0x80, 0x400]).unwrap();
        assert_eq!(mirror.sample(&t, 62.5, 1.5, 0), three);
        let mut saved = vec![];
        t.save(&mut saved);
        saved.push(9);
        let (back, tail) = Textures::restore(&saved).unwrap();
        assert_eq!(tail, [9]);
        assert_eq!(bind.sample(&back, 1.5, 1.5, 0), three);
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
