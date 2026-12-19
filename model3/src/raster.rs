//! Experimental direct-color geometry pass. Draw only the scene graph
//! referenced by a live viewport. Textured (texture.rs); fog, translucency
//! and priority are incomplete.
use crate::{
    display_list::{self, Format, Instance},
    geometry::{Face, VideoRom},
    real3d::Capture,
    texture::{self, Binding, Textures},
};
const W: usize = 496;
const H: usize = 384;
const NEAR: f32 = 0.1;
type Point = [f32; 3];
/// Position then texture coordinates (1/16 texel); after projection the
/// screen position, 1/w and both coordinates divided by w.
type Vert = [f32; 5];
#[derive(Clone, Copy)]
struct Camera {
    bounds: [usize; 4],
    focal: [f32; 2],
    center: [f32; 2],
    sun: Point,
    light: f32,
}
impl Camera {
    fn new(bus: &Capture, instance: Instance) -> Option<Self> {
        let v = instance.viewport;
        let get = |i: u32| display_list::word(bus, v + i).unwrap_or_default();
        let size = get(20);
        let origin = get(26);
        let [fx, fy, cx, cy] = instance.projection;
        if !instance.projection.iter().all(|v| v.is_finite()) || fx <= 0. || fy <= 0. {
            return None;
        }
        let width = (size & 65535).div_ceil(4) as usize;
        let height = (size >> 16).div_ceil(4) as usize;
        let x = (origin & 65535) as usize / 16;
        let y = (origin >> 16) as usize / 16;
        if width == 0 || height == 0 || x >= W || y >= H {
            return None;
        }
        let sun = std::array::from_fn(|i| f32::from_bits(get(4 + i as u32)));
        let light = f32::from_bits(get(7));
        Some(Self {
            bounds: [x, y, (x + width).min(W), (y + height).min(H)],
            focal: [fx * width as f32, fy * height as f32],
            center: [x as f32 + cx * width as f32, y as f32 + cy * height as f32],
            sun,
            light,
        })
    }

    fn project(self, [x, y, z, u, v]: Vert) -> Vert {
        let d = 1.0 / -z;
        [
            self.center[0] + x * self.focal[0] * d,
            self.center[1] - y * self.focal[1] * d,
            d,
            u * d,
            v * d,
        ]
    }
    fn shade(self, normal: Point, color: u32) -> u32 {
        let dot = self.sun[0] * normal[0] + self.sun[1] * normal[1] + self.sun[2] * normal[2];
        let k = (0.35 - dot * self.light).clamp(0.05, 1.);
        let channel = |s: u32| (((color >> s) & 255) as f32 * k) as u32;
        0xff000000 | channel(24) << 16 | channel(16) << 8 | channel(8)
    }
}

/// Opacity in 32nds from header word 6 bits 18-23 (measured: 0x80xxxx on
/// solid polygons, 0x41xxxx on VF3's fighter shadows, Scud's tyre-track
/// decals fading through 0x80 .. 0x0D). 32 and above = opaque.
fn opacity(header: &[u32; 7]) -> u32 {
    (header[6] >> 18 & 0x3F).min(32)
}

/// A translucent triangle, drawn after every opaque one.
struct Deferred {
    bounds: [usize; 4],
    tri: [Vert; 3],
    color: u32,
    texture: Option<Binding>,
    opacity: u32,
    source: (u32, [u32; 7]),
}

pub struct Raster {
    /// Premultiplied 0xAARRGGBB; alpha 0 = nothing drawn there.
    color: Vec<u32>,
    depth: Vec<f32>,
    last: Option<u64>,
    remaining: usize,
    deferred: Vec<Deferred>,
    /// Diagnostic (M3_PICK=x,y): report every polygon that writes that pixel.
    pick: Option<usize>,
    current: (u32, [u32; 7]),
}

impl Raster {
    pub fn new() -> Self {
        Self {
            color: vec![0; W * H],
            depth: vec![0.; W * H],
            last: None,
            remaining: 0,
            deferred: Vec::new(),
            pick: std::env::var("M3_PICK").ok().and_then(|v| {
                let (x, y) = v.split_once(',')?;
                Some(y.trim().parse::<usize>().ok()? * W + x.trim().parse::<usize>().ok()?)
            }),
            current: (0, [0; 7]),
        }
    }
    pub fn draw(&mut self, bus: &Capture, rom: &VideoRom, format: Format, dst: &mut [u32]) {
        let Some(command) = bus.regions.get(&0x88) else {
            return;
        };
        if self.last != Some(command.writes) {
            self.last = Some(command.writes);
            self.depth.fill(0.);
            self.color.fill(0);
            self.deferred.clear();
            self.remaining = 100_000;
            let scale = if format == Format::Step1 {
                1. / 128.
            } else {
                1. / 2048.
            };
            // The boot catalog lists every object with no placements.
            // Live viewport roots reference transform nodes instead.
            if display_list::word(bus, SECOND + 2).unwrap_or_default() >> 24 == 0 {
                display_list::walk(bus, format, |instance| {
                    if self.remaining == 0 {
                        return;
                    }
                    let Some(camera) = Camera::new(bus, instance) else {
                        return;
                    };
                    let _ = rom.faces(bus, instance.model, |face| {
                        if self.remaining > 0 {
                            self.remaining -= 1;
                            self.face(&bus.textures, instance, camera, scale, face);
                        }
                    });
                });
            }
            // Translucent polygons over the finished opaque scene, in the
            // order they were submitted; they test depth but don't set it.
            for d in std::mem::take(&mut self.deferred) {
                let texture = d.texture.map(|b| (b, &bus.textures));
                self.current = d.source;
                self.triangle(d.bounds, d.tri, d.color, texture, d.opacity);
            }
        }
        for (p, &c) in dst.iter_mut().zip(self.color.iter()) {
            *p = over(c, *p);
        }
    }

    fn face(&mut self, textures: &Textures, instance: Instance, camera: Camera, scale: f32, face: &Face) {
        let mut points = [[0.; 5]; 4];
        for (p, v) in points.iter_mut().zip(&face.vertices).take(face.count) {
            let [x, y, z] = instance
                .transform
                .point(v.position.map(|q| q as f32 * scale));
            *p = [x, y, z, v.uv[0] as f32, v.uv[1] as f32];
            if !p.iter().all(|q| q.is_finite()) {
                return;
            }
        }
        let color = camera.shade(instance.transform.direction(face.normal), face.material[0]);
        self.current = (instance.model, face.header);
        let binding = Binding::from_header(&face.header);
        let opacity = opacity(&face.header);
        if opacity == 0 {
            return;
        }
        let translucent = opacity < 32 || binding.is_some_and(|b| b.format == texture::Format::Rgba4444);
        let mut clipped = [[0.; 5]; 8];
        let len = clip(&points[..face.count], &mut clipped);
        for p in &mut clipped[..len] {
            *p = camera.project(*p);
        }
        for i in 2..len {
            let tri = [clipped[0], clipped[i - 1], clipped[i]];
            if translucent {
                self.deferred.push(Deferred { bounds: camera.bounds, tri, color, texture: binding, opacity, source: self.current });
            } else {
                self.triangle(camera.bounds, tri, color, binding.map(|b| (b, textures)), opacity);
            }
        }
    }

    fn triangle(
        &mut self,
        bounds: [usize; 4],
        [a, b, c]: [Vert; 3],
        color: u32,
        texture: Option<(Binding, &Textures)>,
        opacity: u32,
    ) {
        let edge = |a: Vert, b: Vert, x: f32, y: f32| {
            (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])
        };
        let area = edge(a, b, c[0], c[1]);
        if !area.is_finite() || area.abs() < 0.0001 {
            return;
        }
        let low = |i: usize| (a[i].min(b[i]).min(c[i]) as usize).max(bounds[i]);
        let high = |i: usize| (a[i].max(b[i]).max(c[i]).ceil() as usize).min(bounds[i + 2]);
        let x0 = low(0);
        let x1 = high(0);
        if x1 <= x0 {
            return;
        }
        let inv = area.recip();
        for y in low(1)..high(1) {
            for x in x0..x1 {
                let j = y * W + x;
                let x = x as f32 + 0.5;
                let y = y as f32 + 0.5;
                let u = edge(b, c, x, y) * inv;
                let v = edge(c, a, x, y) * inv;
                let r = 1. - u - v;
                if u.min(v).min(r) < 0. {
                    continue;
                }
                let z = u * a[2] + v * b[2] + r * c[2];
                if z <= self.depth[j] {
                    continue;
                }
                let (rgb, alpha) = match texture {
                    // Perspective correct: u/w and v/w are linear on screen.
                    Some((bind, tex)) => {
                        let w = z.recip();
                        let tu = (u * a[3] + v * b[3] + r * c[3]) * w;
                        let tv = (u * a[4] + v * b[4] + r * c[4]) * w;
                        let (texel, alpha) = bind.rgba(bind.sample(tex, tu, tv));
                        (modulate(texel, color), alpha)
                    }
                    None => (color & 0xFFFFFF, 255),
                };
                let alpha = alpha * opacity / 32;
                if alpha == 0 {
                    continue;
                }
                if self.pick == Some(j) {
                    let w = z.recip();
                    let (model, h) = self.current;
                    eprintln!(
                        "pick: model {model:08X} header {h:08X?} uv {:.1},{:.1} rgb {rgb:06X} alpha {alpha} texture {:?}",
                        (u * a[3] + v * b[3] + r * c[3]) * w * texture.map_or(1., |t| t.0.uv_scale),
                        (u * a[4] + v * b[4] + r * c[4]) * w * texture.map_or(1., |t| t.0.uv_scale),
                        texture.map(|t| t.0)
                    );
                }
                if alpha >= 255 {
                    self.depth[j] = z;
                    self.color[j] = 0xff000000 | rgb;
                } else {
                    self.color[j] = over(premultiply(rgb, alpha), self.color[j]);
                }
            }
        }
    }
}

/// A texel lit by the polygon's shaded color (0xRRGGBB result).
#[inline]
fn modulate([r, g, b]: [u32; 3], shade: u32) -> u32 {
    let m = |t: u32, s: u32| t * (shade >> s & 255) / 255;
    m(r, 16) << 16 | m(g, 8) << 8 | m(b, 0)
}

#[inline]
fn premultiply(rgb: u32, alpha: u32) -> u32 {
    let m = |s: u32| (rgb >> s & 255) * alpha / 255;
    alpha << 24 | m(16) << 16 | m(8) << 8 | m(0)
}

/// Premultiplied `src` over `dst` (both 0xAARRGGBB).
#[inline]
fn over(src: u32, dst: u32) -> u32 {
    let a = src >> 24;
    match a {
        0 => dst,
        255 => src,
        _ => {
            let k = 255 - a;
            let ch = |s: u32| ((src >> s & 255) + (dst >> s & 255) * k / 255).min(255) << s;
            ch(24) | ch(16) | ch(8) | ch(0)
        }
    }
}
const SECOND: u32 = 0x800000;
fn clip(input: &[Vert], out: &mut [Vert; 8]) -> usize {
    let mut prev = input[input.len() - 1];
    let mut n = 0;
    for &p in input {
        if (p[2] <= -NEAR) != (prev[2] <= -NEAR) {
            let t = (-NEAR - prev[2]) / (p[2] - prev[2]);
            out[n] = std::array::from_fn(|i| prev[i] + t * (p[i] - prev[i]));
            out[n][2] = -NEAR;
            n += 1;
        }
        if p[2] <= -NEAR {
            out[n] = p;
            n += 1;
        }
        prev = p;
    }
    n
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn clips_before_perspective_division() {
        let mut out = [[0.; 5]; 8];
        assert_eq!(
            clip(&[[0., 0., 1., 0., 0.], [1., 0., -2., 0., 0.], [0., 1., -2., 0., 0.]], &mut out),
            4
        );
        assert!(out[..4].iter().all(|p| p[2] <= -NEAR));
        assert_eq!(clip(&[[0.; 5]; 4], &mut out), 0);
    }
    #[test]
    fn restricts_depth_and_coverage_to_the_viewport() {
        let mut r = Raster::new();
        for (d, c) in [(0.8, 1), (0.5, 2)] {
            let p = |x, y| [x, y, d, 0., 0.];
            r.triangle([1, 1, 3, 3], [p(0., 0.), p(0., 10.), p(10., 0.)], c, None, 32);
        }
        assert_eq!(r.color[W + 1], 0xff000001);
        assert_eq!(r.color.iter().filter(|&&c| c != 0).count(), 4);
    }
    #[test]
    fn textures_are_sampled_perspective_correct_and_lit() {
        // A 32 x 32 texture: left half red, right half blue.
        let mut tex = Textures::default();
        let up = texture::Upload::parse(0x0005_555C, 0).unwrap();
        let texel = |i: usize| if texture::untile(i, 32).0 < 16 { 0x7C00u32 } else { 0x001F };
        tex.place(&up, |n| texel(2 * n) << 16 | texel(2 * n + 1));
        let bind = Binding::from_header(&[0, 0, 0, 0, 0x20, 0, 0x400]).unwrap(); // x = 0
        // A quad leaning away: the near edge (1/w = 1) is at x = 0, the far
        // one (1/w = 1/3) at x = 40. Texture u runs 0..32 texels across.
        let near = |y: f32, u: f32| [0., y, 1., u * 8., 0.];
        let far = |y: f32, u: f32| [40., y, 1. / 3., u * 8. / 3., 0.];
        let mut r = Raster::new();
        let quad = [near(0., 0.), far(0., 32.), far(40., 32.), near(40., 0.)];
        for t in [[quad[0], quad[1], quad[2]], [quad[0], quad[2], quad[3]]] {
            r.triangle([0, 0, W, H], t, 0xff808080, Some((bind, &tex)), 32);
        }
        // u = (32 t / 3) / (1 - 2 t / 3) texels at t = x / 40: the texture's
        // middle (u = 16) lands at t = 3/4, x = 30. Affine mapping would
        // put it at x = 20. Texels are lit by the half-bright shade.
        let at = |x: usize| r.color[20 * W + x];
        assert_eq!([at(5), at(25), at(29)], [0xff800000; 3]);
        assert_eq!([at(31), at(38)], [0xff000080; 2]);
    }
    #[test]
    fn translucent_polygons_blend_without_hiding_what_is_behind() {
        let mut r = Raster::new();
        let p = |x, y, d| [x, y, d, 0., 0.];
        let tri = |d| [p(0., 0., d), p(0., 20., d), p(20., 0., d)];
        // Opaque red far away, then a half-opaque (16/32) white in front.
        r.triangle([0, 0, W, H], tri(0.2), 0xffff0000, None, 32);
        r.triangle([0, 0, W, H], tri(0.8), 0xffffffff, None, 16);
        let c = r.color[2 * W + 2];
        assert_eq!(c >> 24, 255);
        assert!((0x7e..=0x81).contains(&(c & 255)) && c >> 16 & 255 == 255, "{c:08X}");
        // It did not take the depth: an opaque green between them wins.
        r.triangle([0, 0, W, H], tri(0.5), 0xff00ff00, None, 32);
        assert_eq!(r.color[2 * W + 2], 0xff00ff00);
        // Alone over the 2D layer it keeps its coverage until composited.
        let mut r = Raster::new();
        r.triangle([0, 0, W, H], tri(0.8), 0xffffffff, None, 16);
        let c = r.color[2 * W + 2];
        assert!((0x7e..=0x81).contains(&(c >> 24)), "{c:08X}");
        let out = over(c, 0xff0000ff);
        assert_eq!(out >> 24, 255);
        assert!(out & 255 >= 0xfd && (0x7e..=0x81).contains(&(out >> 16 & 255)), "{out:08X}");
        assert_eq!(opacity(&[0, 0, 0, 0, 0, 0, 0x0041_8000]), 16);
        assert_eq!(opacity(&[0, 0, 0, 0, 0, 0, 0x0482_8400]), 32);
    }
}
