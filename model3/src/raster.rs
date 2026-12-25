//! Scene renderer: walks the display list of a submission, lights and
//! projects its polygons and fills them on several threads. The meaning of
//! the header fields comes from comparing them with the pictures they form.
use crate::{
    display_list::{self, Format, Instance},
    geometry::{Face, VideoRom},
    real3d::Capture,
    texture::{Binding, Textures},
};
use std::sync::Mutex;

const W: usize = 496;
const H: usize = 384;
const NEAR: f32 = 0.1;
const SECOND: u32 = 0x800000;
/// Rows of a band at native size. Threads take one band after the other.
const ROWS: usize = 16;
const MAX_FACES: usize = 200_000;
type Point = [f32; 3];
/// Position, texture coordinates in texels and light. After projection the
/// screen position, 1/w and the other three divided by w.
type Vert = [f32; 6];

fn dot(a: Point, b: Point) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// What a viewport says about its picture and light.
#[derive(Clone, Copy)]
struct View {
    bounds: [usize; 4],
    /// Views with a higher number cover those with a lower one, at any depth.
    layer: usize,
    focal: [f32; 2],
    center: [f32; 2],
    /// Direction to the sun, as the camera sees it, times its strength.
    sun: Point,
    ambient: f32,
    fog: Fog,
}

#[derive(Clone, Copy, Default)]
struct Fog {
    color: [f32; 3],
    /// Share of the fog color right at the camera. Below zero, the fog
    /// begins at a distance.
    start: f32,
    /// More of it for each unit of distance.
    density: f32,
}

impl View {
    fn new(bus: &Capture, instance: Instance) -> Option<Self> {
        let get = |i: u32| display_list::word(bus, instance.viewport + i).unwrap_or_default();
        let float = |i: u32| {
            Some(f32::from_bits(get(i)))
                .filter(|v| v.is_finite())
                .unwrap_or(0.)
        };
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
        // The board's own axes are forward, right and down: matrix 0 of all
        // titles turns their right, up and backward into them.
        let power = float(7);
        let sun = [float(5) * power, -float(6) * power, -float(4) * power];
        let color = get(34);
        Some(Self {
            bounds: [x, y, (x + width).min(W), (y + height).min(H)],
            layer: (get(0) >> 3 & 3) as usize,
            focal: [fx * width as f32, fy * height as f32],
            center: [x as f32 + cx * width as f32, y as f32 + cy * height as f32],
            sun,
            ambient: (get(36) >> 8 & 255) as f32 / 255.,
            fog: Fog {
                color: [16, 8, 0].map(|s| (color >> s & 255) as f32),
                // Word 37 has a signed offset in whole units. Measured: Daytona
                // USA 2 has -14 at a density of 0.5 and -10 at 25.7 in its
                // small windows, whose models stand just before that distance.
                start: (get(32) & 255) as f32 / 255. + f32::from((get(37) >> 8) as i8),
                density: float(35).max(0.),
            },
        })
    }

    fn project(&self, [x, y, z, u, v, light]: Vert) -> Vert {
        let d = 1.0 / -z;
        [
            self.center[0] + x * self.focal[0] * d,
            self.center[1] - y * self.focal[1] * d,
            d,
            u * d,
            v * d,
            light * d,
        ]
    }
}

/// Opacity in 32nds from header word 6 bits 18-23 (measured: 0x80xxxx on
/// solid polygons, 0x41xxxx on VF3's fighter shadows, Scud's tyre-track
/// decals fading through 0x80 .. 0x0D). 32 and above = opaque.
fn opacity(header: &[u32; 7]) -> u32 {
    (header[6] >> 18 & 0x3F).min(32)
}

/// Ads on walls, skid marks and the shadows on a floor are see-through
/// polygons in the plane of a solid one, and rounding alone would decide
/// which of the two is in front. They lie on top as long as the solid one is
/// closer by no more than this part of the distance.
const ON_TOP: f32 = 1. / 256.;

/// How the pixels of a polygon get their color.
#[derive(Clone, Copy)]
struct Surface {
    color: [f32; 3],
    texture: Option<Binding>,
    /// Texture coordinates between those of the corners. Rounding at an
    /// edge would otherwise reach the next repeat, and a light line from the
    /// opposite side of the texture runs along dark walls (Daytona USA 2).
    texels: [[f32; 2]; 2],
    opacity: u32,
    fog: Fog,
    source: (u32, [u32; 7]),
}

impl Surface {
    /// Drawn after the solid polygons of its layer.
    fn blends(&self) -> bool {
        self.opacity < 32 || self.texture.is_some_and(|b| b.has_alpha())
    }
}

#[derive(Clone, Copy)]
struct Triangle {
    bounds: [usize; 4],
    tri: [Vert; 3],
    surface: u32,
}

pub struct Raster {
    scale: usize,
    /// Premultiplied 0xAARRGGBB; alpha 0 = nothing drawn there.
    color: Vec<u32>,
    depth: Vec<f32>,
    last: Option<u64>,
    remaining: usize,
    surfaces: Vec<Surface>,
    /// For each layer the solid triangles and those that blend.
    layers: [[Vec<Triangle>; 2]; 4],
    workers: usize,
    /// Diagnostic (M3_PICK=x,y): report every polygon that writes that pixel.
    pick: Option<usize>,
}

impl Raster {
    pub fn at_scale(scale: usize) -> Self {
        debug_assert!((1..=4).contains(&scale));
        let pick = std::env::var("M3_PICK").ok().and_then(|v| {
            let (x, y) = v.split_once(',')?;
            Some(y.trim().parse::<usize>().ok()? * W * scale + x.trim().parse::<usize>().ok()?)
        });
        Self {
            scale,
            color: vec![0; W * H * scale * scale],
            depth: vec![0.; W * H * scale * scale],
            last: None,
            remaining: 0,
            surfaces: Vec::new(),
            layers: Default::default(),
            workers: std::thread::available_parallelism()
                .map_or(1, |n| (n.get() * 3 / 4).clamp(1, 12)),
            pick,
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
            self.surfaces.clear();
            self.layers.iter_mut().flatten().for_each(Vec::clear);
            self.remaining = MAX_FACES;
            let scale = if format == Format::Step1 {
                1. / 128.
            } else {
                1. / 2048.
            };
            // The boot catalog lists every object with no placements.
            // Live viewport roots reference transform nodes instead.
            if display_list::word(bus, SECOND + 2).unwrap_or_default() >> 24 == 0 {
                let mut view = (u32::MAX, None);
                display_list::walk(bus, format, |instance| {
                    if view.0 != instance.viewport {
                        view = (instance.viewport, View::new(bus, instance));
                    }
                    let (Some(view), true) = (&view.1, self.remaining > 0) else {
                        return;
                    };
                    let _ = rom.faces(bus, instance.model, |face| {
                        if self.remaining > 0 {
                            self.remaining -= 1;
                            self.face(&instance, view, scale, face);
                        }
                    });
                });
            }
            self.rasterize(&bus.textures);
        }
        for (p, &c) in dst.iter_mut().zip(self.color.iter()) {
            *p = over(c, *p);
        }
    }

    fn face(&mut self, instance: &Instance, view: &View, scale: f32, face: &Face) {
        let h = &face.header;
        let opacity = opacity(h);
        if opacity == 0 {
            return;
        }
        let texture = Binding::from_header(h);
        let texels = texture.map_or(1., |t| t.uv_scale);
        // Matrices can scale; light needs unit normals.
        let unit = |n: Point| {
            let n = instance.transform.direction(n);
            let len = dot(n, n).sqrt();
            if len > 1e-6 { n.map(|c| c / len) } else { n }
        };
        let mut points = [[0.; 6]; 4];
        for (p, v) in points.iter_mut().zip(&face.vertices).take(face.count) {
            let [x, y, z] = instance
                .transform
                .point(v.position.map(|q| q as f32 * scale));
            *p = [
                x,
                y,
                z,
                v.uv[0] as f32 * texels,
                v.uv[1] as f32 * texels,
                1.,
            ];
            if !p.iter().all(|q| q.is_finite()) {
                return;
            }
        }
        let [x, y, z, ..] = points[0];
        let away = dot(unit(face.normal), [x, y, z]) > 0.;
        if away && h[1] & 0x10 == 0 {
            return;
        }
        if h[6] & 0x1_0000 == 0 {
            for (p, v) in points.iter_mut().zip(&face.vertices).take(face.count) {
                p[5] = if h[1] & 0x20 != 0 {
                    // The vertex carries its light instead of a normal.
                    f32::from(v.attributes[0]) / 255.
                } else {
                    let n = if h[1] & 8 != 0 {
                        v.attributes.map(|b| f32::from(b as i8) / 127.)
                    } else {
                        face.normal
                    };
                    let k = dot(unit(n), view.sun);
                    (view.ambient + if away { -k } else { k }.max(0.)).min(1.)
                };
            }
        }
        let color = [24, 16, 8].map(|s| (h[4] >> s & 255) as f32);
        let mut clipped = [[0.; 6]; 8];
        let len = clip(&points[..face.count], &mut clipped);
        for p in &mut clipped[..len] {
            *p = view.project(*p);
            // Increase sample density in screen space only. The native
            // projection, inverse depth and texture coordinates stay intact.
            p[0] *= self.scale as f32;
            p[1] *= self.scale as f32;
        }
        let limits = view.bounds.map(|v| v * self.scale);
        let mut surface = None;
        for i in 2..len {
            let tri = [clipped[0], clipped[i - 1], clipped[i]];
            let [a, b, c] = tri;
            let low = |i: usize| (a[i].min(b[i]).min(c[i]) as usize).max(limits[i]);
            let high = |i: usize| (a[i].max(b[i]).max(c[i]).ceil() as usize).min(limits[i + 2]);
            let bounds = [low(0), low(1), high(0), high(1)];
            if bounds[2] <= bounds[0] || bounds[3] <= bounds[1] {
                continue;
            }
            let surface = *surface.get_or_insert_with(|| {
                let source = (instance.model, *h);
                self.surfaces.push(Surface {
                    color,
                    texture,
                    texels: [3, 4].map(|i| {
                        let of = |f: fn(f32, f32) -> f32| {
                            points[1..face.count]
                                .iter()
                                .fold(points[0][i], |a, p| f(a, p[i]))
                        };
                        let (low, high) = (of(f32::min), of(f32::max));
                        let edge = ((high - low) / 2.).min(1. / 16.);
                        [low + edge, high - edge]
                    }),
                    opacity,
                    fog: view.fog,
                    source,
                });
                self.surfaces.len() as u32 - 1
            });
            let blends = self.surfaces[surface as usize].blends();
            let pass = &mut self.layers[view.layer][usize::from(blends)];
            pass.push(Triangle {
                bounds,
                tri,
                surface,
            });
        }
    }

    fn rasterize(&mut self, textures: &Textures) {
        let (width, height, rows) = (W * self.scale, H * self.scale, ROWS * self.scale);
        // Ordered traversal keeps depth ties and blending the same for any
        // number of threads.
        let mut bins: Vec<[Vec<&Triangle>; 4]> = vec![Default::default(); height.div_ceil(rows)];
        for (layer, passes) in self.layers.iter().enumerate() {
            for t in passes.iter().flatten() {
                for bin in &mut bins[t.bounds[1] / rows..=(t.bounds[3] - 1) / rows] {
                    bin[layer].push(t);
                }
            }
        }
        // Do not pay for worker threads on small or empty submissions.
        let small = self.layers.iter().flatten().map(Vec::len).sum::<usize>() < 256;
        let workers = if small { 1 } else { self.workers };
        let bands = self
            .color
            .chunks_mut(rows * width)
            .zip(self.depth.chunks_mut(rows * width));
        let bands = Mutex::new(bands.zip(&bins).enumerate());
        let (surfaces, pick) = (&self.surfaces, self.pick);
        let work = || {
            loop {
                let next = bands.lock().unwrap_or_else(|e| e.into_inner()).next();
                let Some((n, ((color, depth), bin))) = next else {
                    return;
                };
                let mut band = Band {
                    stride: width,
                    start: n * rows,
                    color,
                    depth,
                    pick,
                };
                let mut below = false;
                for layer in bin.iter().filter(|l| !l.is_empty()) {
                    if below {
                        band.depth.fill(0.);
                    }
                    below = true;
                    for t in layer {
                        band.triangle(t, &surfaces[t.surface as usize], textures);
                    }
                }
            }
        };
        std::thread::scope(|scope| {
            for _ in 1..workers {
                scope.spawn(work);
            }
            work();
        });
    }
}

struct Band<'a> {
    stride: usize,
    color: &'a mut [u32],
    depth: &'a mut [f32],
    start: usize,
    pick: Option<usize>,
}

impl Band<'_> {
    fn triangle(&mut self, t: &Triangle, s: &Surface, textures: &Textures) {
        let [a, b, c] = t.tri;
        let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        if !area.is_finite() || area.abs() < 0.0001 {
            return;
        }
        // Everything after the position is linear on the screen.
        let inv = area.recip();
        let slope: [[f32; 2]; 4] = std::array::from_fn(|i| {
            let (p, q) = (b[i + 2] - a[i + 2], c[i + 2] - a[i + 2]);
            [
                (p * (c[1] - a[1]) - q * (b[1] - a[1])) * inv,
                (q * (b[0] - a[0]) - p * (c[0] - a[0])) * inv,
            ]
        });
        // Texels for each pixel grow with the third power of the distance.
        let m = |i: usize, j: usize| slope[i][0] * slope[j][1] - slope[i][1] * slope[j][0];
        let k = |i: usize| a[i + 2] - slope[i][0] * a[0] - slope[i][1] * a[1];
        let spread = (m(1, 2) * k(0) - m(0, 2) * k(1) + m(0, 1) * k(2)).abs();
        let reach = if s.blends() { 1. + ON_TOP } else { 1. };
        let rows = self.start + self.color.len() / self.stride;
        for y in t.bounds[1].max(self.start)..t.bounds[3].min(rows) {
            let cy = y as f32 + 0.5;
            // Where the row crosses the edges. Half open, so that polygons
            // side by side neither overlap nor leave a gap.
            let (mut left, mut right) = (f32::MAX, f32::MIN);
            for (p, q) in [(a, b), (b, c), (c, a)] {
                let (p, q) = if p[1] <= q[1] { (p, q) } else { (q, p) };
                if p[1] <= cy && cy < q[1] {
                    let x = p[0] + (q[0] - p[0]) * ((cy - p[1]) / (q[1] - p[1]));
                    left = left.min(x);
                    right = right.max(x);
                }
            }
            if left >= right {
                continue;
            }
            let x0 = ((left - 0.5).ceil().max(0.) as usize).max(t.bounds[0]);
            let x1 = ((right - 0.5).ceil().max(0.) as usize).min(t.bounds[2]);
            if x0 >= x1 {
                continue;
            }
            let row = (y - self.start) * self.stride;
            let at = |i: usize| {
                a[i + 2] + slope[i][0] * (x0 as f32 + 0.5 - a[0]) + slope[i][1] * (cy - a[1])
            };
            let mut p = [at(0), at(1), at(2), at(3)];
            let (color, depth) = (
                &mut self.color[row + x0..row + x1],
                &mut self.depth[row + x0..row + x1],
            );
            for (n, (color, depth)) in color.iter_mut().zip(depth).enumerate() {
                let [z, u, v, light] = p;
                for (p, s) in p.iter_mut().zip(&slope) {
                    *p += s[0];
                }
                if z * reach <= *depth {
                    continue;
                }
                let w = z.recip();
                let light = (light * w).clamp(0., 1.);
                let (mut rgb, mut alpha) = (s.color, 255);
                if let Some(bind) = &s.texture {
                    let area = spread * w * w * w;
                    // Half the binary logarithm, in 256ths. The bits of a
                    // number are close enough to it.
                    let detail = ((area.to_bits() as i32) - (127 << 23)) >> 16;
                    let Some([r, g, b, a]) = bind.sample(
                        textures,
                        (u * w).max(s.texels[0][0]).min(s.texels[0][1]),
                        (v * w).max(s.texels[1][0]).min(s.texels[1][1]),
                        detail,
                    ) else {
                        continue;
                    };
                    alpha = a;
                    const K: f32 = 1. / 255.;
                    rgb = [
                        rgb[0] * r as f32 * K,
                        rgb[1] * g as f32 * K,
                        rgb[2] * b as f32 * K,
                    ];
                }
                let alpha = alpha * s.opacity / 32;
                if alpha == 0 {
                    continue;
                }
                let fog = (s.fog.start + s.fog.density * w).clamp(0., 1.);
                let k = light * (1. - fog);
                let ch = |i: usize| (rgb[i] * k + s.fog.color[i] * fog) as u32;
                let rgb = ch(0) << 16 | ch(1) << 8 | ch(2);
                if self.pick == Some(self.start * self.stride + row + x0 + n) {
                    let (model, h) = s.source;
                    eprintln!(
                        "pick: model {model:08X} header {h:08X?} uv {:.1},{:.1} w {w:.1} light {light:.2} rgb {rgb:06X} alpha {alpha} texture {:?}",
                        u * w,
                        v * w,
                        s.texture
                    );
                }
                if alpha >= 255 {
                    *depth = depth.max(z);
                    *color = 0xff000000 | rgb;
                } else {
                    *color = over(premultiply(rgb, alpha), *color);
                }
            }
        }
    }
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
    use crate::display_list::Transform;
    use crate::geometry::Vertex;

    fn view() -> View {
        View {
            bounds: [0, 0, W, H],
            layer: 0,
            focal: [W as f32; 2],
            center: [W as f32 / 2., H as f32 / 2.],
            sun: [0., 0., 0.75],
            ambient: 0.25,
            fog: Fog::default(),
        }
    }

    /// A square facing the camera, `depth` units in front of it.
    fn square(depth: i32, size: i32, header: [u32; 7]) -> Face {
        let corner = |x, y| Vertex {
            position: [x, y, -depth],
            uv: [0; 2],
            attributes: [0; 3],
        };
        Face {
            normal: [0., 0., 1.],
            vertices: [
                corner(-size, -size),
                corner(size, -size),
                corner(size, size),
                corner(-size, size),
            ],
            count: 4,
            material: [0; 3],
            header,
        }
    }

    const SOLID: u32 = 32 << 18;
    fn header(rgb: u32, word6: u32) -> [u32; 7] {
        [0, 0, 0, 0, rgb << 8, 0, word6]
    }

    fn draw(raster: &mut Raster, view: &View, transform: Transform, face: &Face) {
        let instance = Instance {
            viewport: 0,
            node: 0,
            model: 0,
            transform,
            projection: [1.; 4],
        };
        raster.face(&instance, view, 1., face);
    }

    fn center(raster: &mut Raster) -> u32 {
        raster.color.fill(0);
        raster.depth.fill(0.);
        raster.rasterize(&Textures::default());
        raster.color[raster.scale * raster.scale * W * H / 2 + raster.scale * W / 2]
    }

    #[test]
    fn clips_before_perspective_division() {
        let mut out = [[0.; 6]; 8];
        let p = |x, y, z| [x, y, z, 0., 0., 0.];
        assert_eq!(
            clip(&[p(0., 0., 1.), p(1., 0., -2.), p(0., 1., -2.)], &mut out),
            4
        );
        assert!(out[..4].iter().all(|p| p[2] <= -NEAR));
        assert_eq!(clip(&[[0.; 6]; 4], &mut out), 0);
    }

    #[test]
    fn higher_layers_cover_lower_ones_at_any_depth() {
        // Star Wars Trilogy: stars on layer 0 in front of ships on layer 2.
        for near_first in [false, true] {
            let mut r = Raster::at_scale(1);
            let near = square(2, 1, header(0xff0000, SOLID));
            let far = square(50, 20, header(0x00ff00, SOLID));
            let (low, high) = (view(), View { layer: 2, ..view() });
            if near_first {
                draw(&mut r, &low, Transform::default(), &near);
            }
            draw(&mut r, &high, Transform::default(), &far);
            if !near_first {
                draw(&mut r, &low, Transform::default(), &near);
            }
            assert_eq!(center(&mut r), 0xff00ff00);
            // On one layer the nearer polygon wins.
            draw(&mut r, &high, Transform::default(), &near);
            assert_eq!(center(&mut r), 0xffff0000);
        }
    }

    #[test]
    fn back_faces_are_left_out_unless_marked_two_sided() {
        let turned = Transform {
            axes: [[-1., 0., 0.], [0., 1., 0.], [0., 0., -1.]],
            origin: [0., 0., -8.],
        };
        for (flags, seen) in [(0, false), (0x10, true)] {
            let mut r = Raster::at_scale(1);
            let mut face = square(0, 2, header(0xffffff, SOLID));
            face.header[1] = flags;
            draw(&mut r, &view(), turned, &face);
            assert_eq!(center(&mut r) != 0, seen);
        }
    }

    #[test]
    fn light_is_ambient_plus_sun_and_fog_grows_with_distance() {
        let mut r = Raster::at_scale(1);
        draw(
            &mut r,
            &view(),
            Transform::default(),
            &square(4, 2, header(0xc86400, SOLID)),
        );
        assert_eq!(center(&mut r), 0xffc86400);
        let mut r = Raster::at_scale(1);
        let shade = View {
            sun: [0.; 3],
            ..view()
        };
        draw(
            &mut r,
            &shade,
            Transform::default(),
            &square(4, 2, header(0xc86400, SOLID)),
        );
        assert_eq!(center(&mut r), 0xff321900);
        // Word 6 bit 16: the plain color.
        let mut r = Raster::at_scale(1);
        draw(
            &mut r,
            &shade,
            Transform::default(),
            &square(4, 2, header(0xc86400, SOLID | 0x1_0000)),
        );
        assert_eq!(center(&mut r), 0xffc86400);
        let fog = View {
            fog: Fog {
                color: [0., 0., 200.],
                start: 0.,
                density: 0.125,
            },
            ..view()
        };
        let mut r = Raster::at_scale(1);
        draw(
            &mut r,
            &fog,
            Transform::default(),
            &square(4, 2, header(0xc86400, SOLID)),
        );
        assert_eq!(center(&mut r), 0xff643264);
    }

    #[test]
    fn fog_can_begin_at_a_distance() {
        let mut bus = Capture::default();
        let mut put = |n: u32, v: u32| bus.write(0x8e00_0000 + 4 * n, 4, u64::from(v.swap_bytes()));
        put(20, 1536 << 16 | 1984);
        put(34, 0x8c28f0);
        put(35, 0.5f32.to_bits());
        put(37, 0xff_f200);
        let instance = |transform| Instance {
            viewport: 0x80_0000,
            node: 0,
            model: 0,
            projection: [1., 1., 0.5, 0.5],
            transform,
        };
        let fog = View::new(&bus, instance(Transform::default())).unwrap().fog;
        assert_eq!((fog.start, fog.density), (-14., 0.5));
        for (depth, color) in [(15, 0xffc86400u32), (29, 0xffaa4678), (31, 0xff8c28f0)] {
            let mut r = Raster::at_scale(1);
            let square = square(depth, 40, header(0xc86400, SOLID | 0x1_0000));
            draw(
                &mut r,
                &View { fog, ..view() },
                Transform::default(),
                &square,
            );
            assert_eq!(center(&mut r), color, "at {depth}");
        }
    }

    #[test]
    fn a_see_through_polygon_lies_on_top_of_the_wall_it_is_painted_on() {
        // The white line is behind the wall by a rounding error, then by more.
        for (behind, on_top) in [(0, true), (1, true), (40, false)] {
            let mut r = Raster::at_scale(1);
            for (depth, h) in [
                (4000, header(0xff0000, SOLID)),
                (4000 + behind, header(0xffffff, 16 << 18)),
            ] {
                draw(
                    &mut r,
                    &view(),
                    Transform::default(),
                    &square(depth, 2000, h),
                );
            }
            let c = center(&mut r);
            assert_eq!(c & 255 > 0, on_top, "{behind}: {c:08X}");
        }
        // A solid polygon gets no such help.
        let mut r = Raster::at_scale(1);
        for (depth, color) in [(4000, 0xff0000), (4001, 0x00ff00)] {
            let h = header(color, SOLID);
            draw(
                &mut r,
                &view(),
                Transform::default(),
                &square(depth, 2000, h),
            );
        }
        assert_eq!(center(&mut r) & 0xffff, 0);
    }

    #[test]
    fn a_texture_does_not_begin_again_at_the_edge_of_its_polygon() {
        let mut face = square(4, 2, header(0xffffff, SOLID | 0x400));
        let to = Binding::from_header(&face.header).unwrap().uv_scale.recip() * 64.;
        for (n, v) in face.vertices.iter_mut().enumerate() {
            v.uv = [n & 1, n >> 1].map(|far| if far == 1 { to as _ } else { 0 });
        }
        let mut r = Raster::at_scale(1);
        draw(&mut r, &view(), Transform::default(), &face);
        for [low, high] in r.surfaces[0].texels {
            assert!(low > 0. && low < 0.1, "{low}");
            assert!(high < 64. && high > 63.9, "{high}");
        }
    }

    #[test]
    fn translucent_polygons_blend_and_take_no_depth() {
        let mut r = Raster::at_scale(1);
        draw(
            &mut r,
            &view(),
            Transform::default(),
            &square(2, 1, header(0xffffff, 16 << 18)),
        );
        draw(
            &mut r,
            &view(),
            Transform::default(),
            &square(4, 2, header(0xff0000, SOLID)),
        );
        let c = center(&mut r);
        assert_eq!(c >> 16, 0xffff);
        assert!((0x7e..=0x81).contains(&(c & 255)), "{c:08X}");
        assert!((r.depth[H / 2 * W + W / 2] - 0.25).abs() < 1e-6);
        // Alone it keeps its coverage for the 2D layers behind.
        let mut r = Raster::at_scale(1);
        draw(
            &mut r,
            &view(),
            Transform::default(),
            &square(2, 1, header(0xffffff, 16 << 18)),
        );
        assert_eq!(center(&mut r) >> 24, 127);
        // Nothing at all without opacity.
        let mut r = Raster::at_scale(1);
        draw(
            &mut r,
            &view(),
            Transform::default(),
            &square(2, 1, header(0xffffff, 0)),
        );
        assert_eq!(center(&mut r), 0);
    }

    #[test]
    fn neighbors_share_their_edge_and_any_number_of_threads_gives_one_picture() {
        let picture = |workers, scale| {
            let mut r = Raster::at_scale(scale);
            r.workers = workers;
            for n in 0..200 {
                let at = Transform {
                    origin: [(n % 20) as f32 - 10., (n / 20) as f32 - 5., -12.],
                    ..Transform::default()
                };
                let cell = Vertex {
                    position: [0; 3],
                    uv: [0; 2],
                    attributes: [0; 3],
                };
                let mut face = square(0, 1, header(0x010101 * (n as u32 + 40), 16 << 18));
                face.vertices = [[0, 0], [1, 0], [1, 1], [0, 1]].map(|[x, y]| Vertex {
                    position: [x, y, 0],
                    ..cell
                });
                draw(&mut r, &view(), at, &face);
            }
            center(&mut r);
            (r.color, r.depth)
        };
        let one = picture(1, 1);
        assert!(one == picture(4, 1));
        // Translucent cells: a gap or an overlap would change the alpha.
        for scale in [1, 3] {
            let (color, _) = picture(2, scale);
            let row = &color[scale * scale * W * H / 2 + scale * 60..][..scale * 300];
            assert!(row.iter().all(|c| c >> 24 == 127));
        }
    }
}
