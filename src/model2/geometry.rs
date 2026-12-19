//! Model 2 display-list front end. Socket layout and strip connectivity
//! inferred from bus transfers. Rendering conventions are provisional.
use super::math::{ID, Matrix, transform};
use crate::{
    media::Set,
    video::{HEIGHT, WIDTH},
};
use serde::{Deserialize, Serialize};
#[derive(Default)]
pub(super) struct Rom {
    polys: Vec<u32>,
    uv: Vec<u16>,
    pub(super) digest: u32,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TextureFilter {
    Nearest,
    Bilinear,
    Bilinear4x,
}
const RAM: usize = 65536;
const LIMIT: usize = 262144;
#[derive(Serialize, Deserialize, Default)]
struct List {
    commands: Vec<(u8, usize)>,
    data: Vec<u32>,
}
impl List {
    fn iter(&self) -> impl Iterator<Item = (u8, &[u32])> {
        self.commands.iter().enumerate().map(|(i, &(c, start))| {
            let end = self.commands.get(i + 1).map_or(self.data.len(), |x| x.1);
            (c, &self.data[start..end])
        })
    }
    fn valid(&self) -> bool {
        self.data.len() <= LIMIT
            && self.commands.len() <= LIMIT
            && self.commands.windows(2).all(|p| p[0].1 <= p[1].1)
            && self.commands.last().is_none_or(|x| x.1 <= self.data.len())
    }
}
#[derive(Serialize, Deserialize)]
pub(super) struct Geometry {
    #[serde(skip)]
    pub(super) rom: Rom,
    polys: Vec<u32>,
    uv: Vec<u16>,
    build: List,
    display: List,
}
impl Default for Geometry {
    fn default() -> Self {
        Self {
            rom: Rom::default(),
            polys: vec![0; RAM],
            uv: vec![0; RAM],
            build: List::default(),
            display: List::default(),
        }
    }
}
fn socket_layout(early: bool) -> [(bool, usize, usize); 6] {
    if early {
        [
            (false, 16, 20),
            (false, 17, 21),
            (false, 18, 22),
            (false, 19, 23),
            (true, 25, 24),
            (true, 27, 26),
        ]
    } else {
        [
            (false, 17, 21),
            (false, 18, 22),
            (false, 19, 23),
            (false, 20, 24),
            (true, 27, 25),
            (true, 28, 26),
        ]
    }
}
#[test]
fn separate_polygon_and_texture_pairs() {
    for early in [true, false] {
        let sockets = socket_layout(early);
        let mut seen = std::collections::BTreeSet::new();
        for (uv, a, b) in sockets {
            assert!(seen.insert(a) && seen.insert(b));
            if !uv {
                assert_eq!(a + 4, b);
            }
        }
    }
    assert_eq!(socket_layout(true)[4], (true, 25, 24));
}
impl Geometry {
    pub(super) fn stats(&self) -> (usize, usize, usize, usize) {
        (
            self.rom.polys.len(),
            self.rom.uv.len(),
            self.display.commands.len(),
            self.display
                .commands
                .iter()
                .filter(|(cmd, _)| cmd & 31 == 1)
                .count(),
        )
    }
    pub(super) fn valid(&self) -> bool {
        self.polys.len() == RAM
            && self.uv.len() == RAM
            && self.display.valid()
            && self.build.valid()
    }
    pub(super) fn load(&mut self, s: &mut Set, rev: usize) -> Result<(), String> {
        let dir = s.chips[s.programs()[rev][0]].directory.clone();
        // Preserve the physical gap between the two 16-bit lanes.
        // Some boards populate just one pair or use smaller mask ROMs.
        let socket = |id: usize| {
            s.chips
                .iter()
                .enumerate()
                .filter(|(_, c)| {
                    let slot = c
                        .name
                        .rsplit_once('.')
                        .and_then(|(_, ext)| ext.trim_start_matches("ic").parse::<usize>().ok());
                    slot == Some(id)
                        && matches!(c.bytes, 1048576 | 2097152 | 4194304)
                        && (c.directory.is_empty() || c.directory == dir)
                        && (c.name.starts_with("mpr") || c.name.starts_with("mp1"))
                })
                .min_by_key(|(_, c)| c.directory != dir)
                .map(|p| p.0)
        };
        let pairs = socket_layout(socket(16).is_some());
        let mut selected = Vec::new();
        for (is_uv, a, b) in pairs {
            if let (Some(i), Some(j)) = (socket(a), socket(b)) {
                if s.chips[i].bytes == s.chips[j].bytes {
                    selected.push((is_uv, i, j));
                }
            }
        }
        let mut h = crc32fast::Hasher::new();
        for (is_uv, lo, hi) in selected {
            let l = s.read(lo)?;
            let r = s.read(hi)?;
            h.update(&l);
            h.update(&r);
            let words = l.chunks_exact(2).zip(r.chunks_exact(2));
            if is_uv {
                self.rom.uv.extend(words.flat_map(|(a, b)| {
                    [
                        u16::from_le_bytes([a[0], a[1]]),
                        u16::from_le_bytes([b[0], b[1]]),
                    ]
                }));
            } else {
                self.rom
                    .polys
                    .extend(words.map(|(a, b)| u32::from_le_bytes([a[0], a[1], b[0], b[1]])));
            }
        }
        self.rom.digest = h.finalize();
        Ok(())
    }
    pub(super) fn write(&mut self, addr: u32, v: u32) {
        match addr {
            0x801008 => {
                self.build.commands.clear();
                self.build.data.clear();
            }
            0x803008 => {
                for (cmd, args) in self.display.iter() {
                    upload(cmd, args, &mut self.polys, &mut self.uv);
                }
                std::mem::swap(&mut self.build, &mut self.display);
            }
            0x800000..=0x800fff if addr & 15 == 0 && self.build.commands.len() < LIMIT => {
                self.build
                    .commands
                    .push((((addr >> 4) & 255) as u8, self.build.data.len()));
            }
            0x804000..=0x807fff if self.build.data.len() < LIMIT => self.build.data.push(v),
            _ => {}
        }
    }
    pub(super) fn render(
        &self,
        dst: &mut [u32],
        blocks: &[Vec<u8>],
        mode: TextureFilter,
    ) -> Result<(), String> {
        if mode != TextureFilter::Bilinear4x
            || self.display.commands.is_empty()
            || std::thread::available_parallelism().is_ok_and(|n| n.get() < 4)
        {
            return self.render_sample(dst, blocks, [0.5; 2], mode != TextureFilter::Nearest);
        }
        // Rotated-grid supersampling. Each lane sees identical state and a
        // different subpixel centre. Only the polygon edges and texture
        // samples move. Tile planes remain aligned to native scanout.
        let mut sample_a = dst.to_vec();
        let mut sample_b = dst.to_vec();
        let mut sample_c = dst.to_vec();
        std::thread::scope(|scope| -> Result<(), String> {
            let a = scope.spawn(|| self.render_sample(&mut sample_a, blocks, [0.125, 0.625], true));
            let b = scope.spawn(|| self.render_sample(&mut sample_b, blocks, [0.625, 0.875], true));
            let c = scope.spawn(|| self.render_sample(&mut sample_c, blocks, [0.875, 0.375], true));
            self.render_sample(dst, blocks, [0.375, 0.125], true)?;
            for worker in [a, b, c] {
                worker
                    .join()
                    .map_err(|_| "Model 2 raster worker failed")??;
            }
            Ok(())
        })?;
        for (((p, a), b), c) in dst.iter_mut().zip(sample_a).zip(sample_b).zip(sample_c) {
            *p = resolve([*p, a, b, c]);
        }
        Ok(())
    }
    fn render_sample(
        &self,
        dst: &mut [u32],
        blocks: &[Vec<u8>],
        sample: [f32; 2],
        smooth: bool,
    ) -> Result<(), String> {
        let mut ram = self.polys.clone();
        let mut tex = self.uv.clone();
        let mut r = Raster {
            dst,
            sample,
            smooth,
            blocks,
            depth: vec![0.; WIDTH * HEIGHT],
            m: ID,
            zoom: [248.; 2],
            center: [248., 192.],
            near: 0.1,
            clip: [0, 0, WIDTH, HEIGHT],
        };

        let mut overlay = false;
        let pass = |buf: &mut [u32]| {
            crate::video::tile_pass(&blocks[6], &blocks[6][0x80000..], &blocks[7], buf, 1..2)
        };
        let mut centers = [r.center; 4];
        for (c, p) in self.display.iter() {
            let f = |i: usize| f32::from_bits(p[i]);
            match (c & 31, p.len()) {
                (1, 4..) => {
                    let src = if p[2] & 0x800000 != 0 {
                        &self.rom.polys
                    } else {
                        &ram
                    };
                    let uv = if p[0] & 0x800000 != 0 {
                        &tex
                    } else {
                        &self.rom.uv
                    };
                    let hd = if p[1] & 0x800000 != 0 {
                        &tex
                    } else {
                        &self.rom.uv
                    };
                    if let Some(data) = src.get((p[2] & 0x7fffff) as usize..) {
                        r.center = centers[(c >> 6) as usize];
                        r.object(data, uv, hd, p);
                        for chunk in p[4..].chunks_exact(4) {
                            if chunk[0] == 0x06000c0c {
                                for (dst, word) in r.m[9..].iter_mut().zip(&chunk[1..]) {
                                    *dst = f32::from_bits(*word);
                                }
                            }
                        }
                    }
                }
                (3, 6..) => {
                    let xy = |w: u32| [(w >> 16) as i16 as f32 - 8., 474. - (w as i16 as f32)];
                    r.depth.fill(0.);
                    let [x, b] = xy(p[0]);
                    let [a, y] = xy(p[1]);
                    centers = std::array::from_fn(|i| xy(p[i + 2]));
                    if !overlay && a - x < WIDTH as f32 && b - y < HEIGHT as f32 {
                        pass(r.dst)?;
                        overlay = true;
                    }
                    r.clip = [
                        x as usize,
                        y as usize,
                        (a as usize).min(WIDTH),
                        (b as usize).min(HEIGHT),
                    ];
                }
                (4 | 5, _) => upload(c, p, &mut ram, &mut tex),
                (9, 2..) => r.zoom = [f(0), f(1)],
                (11, 12..) => {
                    r.m = std::array::from_fn(f);
                    if p.len() >= 16 && p[12] == 0x06000c0c {
                        r.m[9..].copy_from_slice(&[f(13), f(14), f(15)]);
                    }
                }
                (12, 3..) => r.m[9..].copy_from_slice(&[f(0), f(1), f(2)]),
                (22, 1..) => r.near = f(0).max(0.001),
                _ => {}
            }
        }
        if !overlay {
            pass(r.dst)?;
        }
        Ok(())
    }
}
fn upload(c: u8, p: &[u32], ram: &mut [u32], tex: &mut [u16]) {
    if !matches!(c, 4 | 5) || p.len() < 2 {
        return;
    }
    let start = p[0] as usize & (RAM - 1);
    let len = (p[1] as usize).min(p.len() - 2).min(RAM - start);
    if c == 4 {
        for (o, &v) in tex[start..].iter_mut().zip(&p[2..2 + len]) {
            *o = v as u16;
        }
    } else {
        ram[start..start + len].copy_from_slice(&p[2..2 + len]);
    }
}
// The texture store contains 4-bit shade selectors. Interpolate only
// after the colour table, with separate 20-bit lanes for the RGB sums.
struct Texture<'a> {
    bytes: &'a [u8],
    base: [usize; 2],
    mask: [usize; 2],
    cutout: bool,
}
impl Texture<'_> {
    #[inline(always)]
    fn ink(&self, x: usize, y: usize) -> usize {
        let tx = (self.base[0] + (x & self.mask[0])) & 1023;
        let ty = (self.base[1] + (y & self.mask[1])) & 2047;
        let off = (ty / 2) * 2048 + (tx / 4) * 8 + (tx & 2) + (1 - (ty & 1));
        ((self.bytes[off] >> (4 * (1 - (tx & 1)))) & 15) as usize
    }

    #[inline(always)]
    fn sample(&self, u: f32, v: f32, palette: &[u64; 16]) -> Option<u32> {
        // Texel centres are at half-integers. Wrap each tap locally
        // before mapping to the interleaved sheet to avoid atlas seams.
        let axis = |t: f32| {
            let fixed = (t * 64.0).floor() as i32;
            let centred = fixed.wrapping_sub(32);
            ((centred >> 6) as usize, (centred & 63) as u64)
        };
        let (x, fx) = axis(u);
        let (y, fy) = axis(v);
        let x1 = x.wrapping_add(1);
        let y1 = y.wrapping_add(1);
        let inks = [
            self.ink(x, y),
            self.ink(x1, y),
            self.ink(x, y1),
            self.ink(x1, y1),
        ];
        let mut taps = inks.map(|ink| palette[ink]);
        if self.cutout && inks.contains(&15) {
            // Preserve the original silhouette and depth test. Extend
            // the nearest opaque colour into any missing neighbours.
            let nearest = usize::from(fx >= 32) + 2 * usize::from(fy >= 32);
            if inks[nearest] == 15 {
                return None;
            }
            for i in 0..4 {
                if inks[i] == 15 {
                    taps[i] = taps[nearest];
                }
            }
        }
        let [a, b, c, d] = taps;
        let sum = (a * (64 - fx) + b * fx) * (64 - fy)
            + (c * (64 - fx) + d * fx) * fy
            + lanes(1, 1, 1) * 2048;
        Some(
            0xff000000
                | ((sum >> 36) as u32 & 0xff0000)
                | ((sum >> 24) as u32 & 0xff00)
                | ((sum >> 12) as u32 & 255),
        )
    }
}
const fn lanes(r: u32, g: u32, b: u32) -> u64 {
    ((r as u64) << 40) | ((g as u64) << 20) | b as u64
}

fn unpack(c: u64) -> u32 {
    0xff000000 | ((c >> 24) as u32 & 0xff0000) | ((c >> 12) as u32 & 0xff00) | (c as u32 & 255)
}
fn resolve(samples: [u32; 4]) -> u32 {
    // Split each channel into high six and low two bits so no sum
    // overflows into the next channel.
    let hi = samples.map(|c| (c >> 2) & 0x3f3f3f).iter().sum::<u32>();
    let lo = samples.map(|c| c & 0x030303).iter().sum::<u32>() + 0x020202;
    0xff000000 | (hi + ((lo >> 2) & 0x030303))
}
struct Raster<'a> {
    smooth: bool,
    sample: [f32; 2],
    dst: &'a mut [u32],
    blocks: &'a [Vec<u8>],
    depth: Vec<f32>,
    m: Matrix,
    zoom: [f32; 2],
    center: [f32; 2],
    near: f32,
    clip: [usize; 4],
}
type Vertex = [f32; 5];
impl Raster<'_> {
    fn object(&mut self, src: &[u32], uv: &[u16], hd: &[u16], p: &[u32]) {
        if src.len() < 6 {
            return;
        }
        let m = self.m;
        let pos = |v: &[u32]| transform(&m, std::array::from_fn(|i| f32::from_bits(v[i])));
        let mut edge = [pos(src), pos(&src[3..])];
        let mut t = (p[0] & 0x7fffff) as usize;
        let mut h = (p[1] & 0x7fffff) as i32;
        for data in src[6..].chunks_exact(10).take(p[3] as usize) {
            let flags = data[0];
            let n = match flags & 3 {
                1 => 4,
                2 => 3,
                _ => break,
            };
            let v = [edge[0], edge[1], pos(&data[4..]), pos(&data[7..])];
            let link = flags >> 8 & 3;
            edge = match link {
                1 => [v[2], v[1]],
                3 => [v[0], v[n - 1]],
                // The fourth slot seeds the next edge even when only
                // three vertices are drawn for this face.
                _ => [v[3], v[2]],
            };
            h += ((flags as i32) << 15 >> 27) * 4;
            let base = t;
            t += n * 2;
            if link == 0 {
                continue;
            }
            let mut verts = [[0.; 5]; 4];
            for i in 0..n {
                verts[i][..3].copy_from_slice(&v[i]);
                for j in 0..2 {
                    verts[i][3 + j] = uv.get(base + i * 2 + j).copied().unwrap_or(0) as i16 as f32;
                }
            }
            let head: [u16; 4] =
                std::array::from_fn(|k| hd.get((h + k as i32) as usize).copied().unwrap_or(0));
            let normal: [f32; 3] = std::array::from_fn(|i| {
                (0..3)
                    .map(|k| m[3 * k + i] * f32::from_bits(data[1 + k]))
                    .sum::<f32>()
            });
            let nz = normal[2];
            if (0..3).map(|i| normal[i] * v[0][i]).sum::<f32>() < -0.0001 {
                continue;
            }
            let l = 0.36 + 0.64 * nz.abs().min(1.);
            self.face(&verts[..n], head, l);
        }
    }
    fn face(&mut self, vs: &[Vertex], head: [u16; 4], l: f32) {
        let mut out = [[0.; 5]; 8];
        let mut len = 0;
        let mut a = vs[vs.len() - 1];
        for &b in vs {
            if (a[2] < self.near) != (b[2] < self.near) {
                let t = (self.near - a[2]) / (b[2] - a[2]);
                out[len] = std::array::from_fn(|k| a[k] + (b[k] - a[k]) * t);
                out[len][2] = self.near;
                len += 1;
            }
            if b[2] >= self.near {
                out[len] = b;
                len += 1;
            }
            a = b;
        }
        if len < 3 {
            return;
        }
        for v in &mut out[..len] {
            let z = v[2].recip();
            *v = [
                self.center[0] + self.zoom[0] * v[0] * z,
                self.center[1] - self.zoom[1] * v[1] * z,
                z,
                v[3] * z,
                v[4] * z,
            ];
        }
        for i in 2..len {
            self.triangle(out[0], out[i - 1], out[i], head, l);
        }
    }
    fn triangle(&mut self, a: Vertex, b: Vertex, c: Vertex, head: [u16; 4], l: f32) {
        let [x0, y0, x1, y1] = self.clip;
        let span = |i: usize, start: usize, end: usize| {
            (a[i].min(b[i]).min(c[i]) as usize).max(start)
                ..(a[i].max(b[i]).max(c[i]).ceil() as usize).min(end)
        };
        let xs = span(0, x0, x1);
        let ys = span(1, y0, y1);
        if xs.is_empty() || ys.is_empty() {
            return;
        }
        let [bx, by] = [b[0] - a[0], b[1] - a[1]];
        let [cx, cy] = [c[0] - a[0], c[1] - a[1]];
        let area = bx * cy - cx * by;
        if !area.is_finite() || area.abs() < 0.00001 {
            return;
        }
        let scale = area.recip();
        let pal = &self.blocks[7];
        let offset = 0x2000 + 2 * (head[3] as usize >> 6);
        let rgb = u16::from_le_bytes([pal[offset], pal[offset + 1]]) as usize;
        let mut colors = [0u64; 16];
        for (ink, color) in colors.iter_mut().enumerate() {
            let shade = if head[0] & 0x4000 == 0 {
                (l * 47.) as usize
            } else {
                let idx = ((head[1] as usize & 255) << 9) + (ink * 8 + (l * 7.) as usize) * 4;
                self.blocks[12][idx] as usize
            };
            let channel = |k: usize| {
                let index = 0x10000 + k * 0x4000 + ((rgb >> (k * 5)) & 31) * 512 + 2 * shade;
                pal[index] as u32
            };
            *color = lanes(channel(0), channel(1), channel(2));
        }
        let tex = &self.blocks[10 + ((head[2] as usize >> 12) & 1)];
        let h = 32usize << (head[0] & 7);
        let width = 32usize << ((head[0] >> 3) & 7);
        let sx = (head[2] as usize & 31) * 32;
        let sy = (head[2] as usize >> 5 & 63) * 32;
        let texture = Texture {
            bytes: tex,
            base: [sx, sy],
            mask: [width - 1, h - 1],
            cutout: head[0] & 0x2000 != 0,
        };
        let solid = unpack(colors[0]);
        // Restrict work to the triangle's scanline span. Keep a guard
        // pixel and the barycentric test at both ends for shared edges.
        let line = |p: Vertex, q: Vertex| {
            let slope = (q[0] - p[0]) / (q[1] - p[1]);
            (p[1].min(q[1]), p[1].max(q[1]), p[0], p[1], slope)
        };
        let edges = [line(a, b), line(b, c), line(c, a)];
        let narrow = xs.len() > 24;
        for y in ys {
            let py = y as f32 + self.sample[1];
            let dy = py - a[1];
            let mut range = xs.clone();
            if narrow {
                let mut low = f32::INFINITY;
                let mut high = f32::NEG_INFINITY;
                for (first, last, x0, y0, slope) in edges {
                    if py >= first && py <= last && slope.is_finite() {
                        let cross = x0 + (py - y0) * slope;
                        low = low.min(cross);
                        high = high.max(cross);
                    }
                }
                range.start = range.start.max((low - 1.) as usize);
                range.end = range.end.min((high + 2.) as usize);
            }
            for x in range {
                let dx = x as f32 + self.sample[0] - a[0];
                let u = (cy * dx - cx * dy) * scale;
                let v = (bx * dy - by * dx) * scale;
                let w = 1. - u - v;
                if u < 0. || v < 0. || w < 0. {
                    continue;
                }
                let i = y * WIDTH + x;
                let lerp = |k: usize| a[k] * w + b[k] * u + c[k] * v;
                let z = lerp(2);
                if z <= self.depth[i] {
                    continue;
                }
                let color = if head[0] & 0x4000 == 0 {
                    solid
                } else if !self.smooth {
                    let inv = 0.125 / z;
                    let ink = texture.ink(
                        (lerp(3) * inv).floor() as i32 as usize,
                        (lerp(4) * inv).floor() as i32 as usize,
                    );
                    if texture.cutout && ink == 15 {
                        continue;
                    }
                    unpack(colors[ink])
                } else {
                    let inv = 0.125 / z;
                    let Some(color) = texture.sample(lerp(3) * inv, lerp(4) * inv, &colors) else {
                        continue;
                    };
                    color
                };
                self.depth[i] = z;
                self.dst[i] = color;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn translation_and_triangle_seed_are_used_by_the_next_strip_face() {
        let mut g = Geometry::default();
        let f = f32::to_bits;
        // Two triangles sharing the strip. After a link-2 triangle the
        // fourth point is carried into the next face, not drawn yet.
        g.polys[..26].copy_from_slice(&[
            0,
            0,
            f(1.),
            0,
            f(-6.),
            f(1.),
            0x202,
            0,
            0,
            f(1.),
            f(6.),
            f(-6.),
            f(1.),
            f(6.),
            0,
            f(1.),
            0x202,
            0,
            0,
            f(1.),
            f(12.),
            f(-6.),
            f(1.),
            0,
            0,
            0,
        ]);
        g.display.commands = vec![(9, 0), (12, 2), (1, 5)];
        g.display.data = vec![f(1.), f(1.), f(16.), 0, 0, 0, 0, 0, 2];
        let mut blocks = vec![Vec::<u8>::new(); 13];
        blocks[6] = vec![0; 0x100000];
        blocks[7] = vec![0; 0x20000];
        blocks[7][0x10000 + 2 * 47] = 255;
        let mut frame = vec![0; WIDTH * HEIGHT];
        g.render(&mut frame, &blocks, TextureFilter::Bilinear)
            .unwrap();
        assert_eq!(frame[196 * WIDTH + 249], 0);
        assert_eq!(frame[196 * WIDTH + 265], 0xffff0000);
        assert_eq!(frame[196 * WIDTH + 271], 0xffff0000);
    }
    #[test]
    fn filtered_texels_wrap_and_do_not_mix_transparency_into_edges() {
        let mut bytes = [0u8; 8];
        bytes[1] = 0x12;
        bytes[0] = 0x34;
        let mut tex = Texture {
            bytes: &bytes,
            base: [0, 0],
            mask: [1, 1],
            cutout: false,
        };
        let mut colors = [0u64; 16];
        colors[1] = lanes(255, 0, 0);
        colors[2] = lanes(0, 255, 0);
        colors[3] = lanes(0, 0, 255);
        colors[4] = lanes(255, 255, 255);
        assert_eq!(tex.sample(0.5, 0.5, &colors), Some(0xffff0000));
        assert_eq!(tex.sample(-0.5, 1.5, &colors), Some(0xffffffff));
        assert_eq!(tex.sample(1., 1., &colors), Some(0xff808080));
        assert_eq!(tex.sample(0., 0.5, &colors), Some(0xff808000));
        let keyed = [0x34, 0x1f];
        tex.bytes = &keyed;
        tex.cutout = true;
        assert_eq!(tex.sample(0.875, 0.5, &colors), Some(0xffff0000));
        assert_eq!(tex.sample(1.0, 0.5, &colors), None);
    }
    #[test]
    fn subpixel_resolve_preserves_sharp_tiles_and_rounds_channels_independently() {
        for i in 0..=255 {
            let c = 0xff000000 | (i << 16) | ((255 - i) << 8) | i;
            assert_eq!(resolve([c; 4]), c);
        }
        assert_eq!(
            resolve([0xff000000, 0xffffffff, 0xffff0000, 0xff00ff00]),
            0xff808040
        );
    }
}
