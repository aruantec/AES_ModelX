//! Arithmetic port on the Model 2 board. Packet sizes inferred from
//! writes to the command decoder and consumption of result words.
//! Operation numbers and angle conventions are provisional.
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
pub(super) type Matrix = [f32; 12];
pub(super) const ID: Matrix = [1., 0., 0., 0., 1., 0., 0., 0., 1., 0., 0., 0.];
pub(super) fn transform(m: &Matrix, p: [f32; 3]) -> [f32; 3] {
    std::array::from_fn(|k| m[9 + k] + m[k] * p[0] + m[3 + k] * p[1] + m[6 + k] * p[2])
}
fn compose(parent: &Matrix, local: &Matrix) -> Matrix {
    std::array::from_fn(|i| {
        let k = i % 3;
        let j = i - k;
        let origin = if j == 9 { parent[9 + k] } else { 0. };
        origin + parent[k] * local[j] + parent[k + 3] * local[j + 1] + parent[k + 6] * local[j + 2]
    })
}
#[derive(Serialize, Deserialize)]
pub(super) struct Arithmetic {
    matrix: Matrix,
    stack: Vec<Matrix>,
    command: u8,
    args: [u32; 12],
    count: u8,
    output: VecDeque<u32>,
    #[serde(skip)]
    pub(super) track: Vec<u32>,
    course: u32,
    #[serde(skip)]
    pub(super) digest: u32,
    pub(super) unknown: u32,
    pub(super) underflows: u32,
}
impl Default for Arithmetic {
    fn default() -> Self {
        Self {
            matrix: ID,
            stack: Vec::new(),
            command: 255,
            args: [0; 12],
            count: 0,
            output: VecDeque::new(),
            course: 0,
            digest: 0,
            track: vec![],
            unknown: 0,
            underflows: 0,
        }
    }
}
const TURN: f32 = std::f32::consts::TAU / 65536.;
fn angle(y: f32, x: f32) -> u32 {
    ((y.atan2(x) / TURN).round() as i32) as i16 as i32 as u32
}
impl Arithmetic {
    pub(super) fn load(
        &mut self,
        s: &mut crate::media::Set,
        revision: usize,
    ) -> Result<(), String> {
        let dir = &s.chips[s.programs()[revision][0]].directory;
        let slot = |slot: &str| {
            s.chips
                .iter()
                .enumerate()
                .filter(|(_, c)| {
                    c.bytes == 1048576
                        && c.name.ends_with(slot)
                        && (c.directory.is_empty() || &c.directory == dir)
                })
                .min_by_key(|(_, c)| &c.directory != dir)
                .map(|p| p.0)
        };
        if let (Some(a), Some(b)) = (slot(".28"), slot(".29")) {
            let data = crate::media::interleave(&[&s.read(a)?, &s.read(b)?], false)?;
            self.digest = crc32fast::hash(&data);
            self.track = data
                .chunks_exact(4)
                .map(|p| u32::from_le_bytes(p.try_into().unwrap()))
                .collect();
        }
        Ok(())
    }
    // A cell selects a count-prefixed list of quads. Search in XZ
    // and interpolate the two triangles, allowing overlapping roads.
    fn surface(
        &self,
        cell: usize,
        x: f32,
        z: f32,
        previous: u32,
        route: bool,
    ) -> Option<(f32, u32)> {
        let i = self.course as usize + if route { 64 } else { 0 };
        let start = *self.track.get(i)? as usize + cell;
        let base = *self.track.get(i + 16)? as usize;
        let count = (*self.track.get(start)? as usize).min(256);
        let mut hit = None;
        let y = self
            .track
            .get(base + 16 * previous as usize + 1)
            .copied()
            .map(f32::from_bits)
            .unwrap_or_default();
        for &idx in self.track.get(start + 1..start + 1 + count)? {
            let addr = base + 16 * idx as usize;
            let Some(data) = self.track.get(addr..addr + 16) else {
                continue;
            };
            let v = |p: usize| f32::from_bits(data[p]);
            for k in [3, 6] {
                let (dx, dz) = (x - v(0), z - v(2));
                let (bx, bz) = (v(k) - v(0), v(k + 2) - v(2));
                let (cx, cz) = (v(k + 3) - v(0), v(k + 5) - v(2));
                let det = bx * cz - cx * bz;
                if det.abs() < 1e-8 {
                    continue;
                }
                let u = (cz * dx - cx * dz) / det;
                let w = (bx * dz - bz * dx) / det;
                if u >= -0.00001 && w >= -0.00001 && u + w <= 1.00001 {
                    let val = v(1) + (v(k + 1) - v(1)) * u + (v(k + 4) - v(1)) * w;
                    if val.is_finite()
                        && hit.is_none_or(|(old, _): (f32, u32)| (old - y).abs() > (val - y).abs())
                    {
                        hit = Some((val, idx));
                    }
                }
            }
        }
        hit
    }
    // Sweep in the horizontal plane against the segment list for a cell.
    // The pair of endpoints is followed by elevation, heading and normal.
    fn barrier(&self, cell: usize, p: [f32; 4]) -> Option<(u32, f32, f32)> {
        let course = self.course as usize;
        let list = *self.track.get(32 + course)? as usize + cell;
        let base = *self.track.get(48 + course)? as usize;
        let count = (*self.track.get(list)? as usize).min(256);
        let [x, z, x1, z1] = p;
        let (dx, dz) = (x1 - x, z1 - z);
        let mut nearest = 1.00001;
        let mut hit = None;
        for &idx in self.track.get(list + 1..list + 1 + count)? {
            let addr = base + 8 * idx as usize;
            let Some(data) = self.track.get(addr..addr + 8) else {
                continue;
            };
            let [ax, az, bx, bz] = std::array::from_fn(|k| f32::from_bits(data[k]));
            let (sx, sz) = (bx - ax, bz - az);
            let d = dx * sz - dz * sx;
            if d.abs() < 1e-8 {
                continue;
            }
            let t = ((ax - x) * sz - (az - z) * sx) / d;
            let u = ((ax - x) * dz - (az - z) * dx) / d;
            // Only a sweep leaving the drivable side should trigger a collision.
            let (sin, cos) = (data[5] as i16 as f32 * TURN).sin_cos();
            if dz * cos - dx * sin < 0.
                && t >= -0.0001
                && t <= 1.
                && t < nearest
                && (-0.00001..=1.00001).contains(&u)
            {
                let t = t.max(0.);
                nearest = t;
                hit = Some((idx, x + t * dx, z + t * dz));
            }
        }
        hit
    }
    pub(super) fn valid(&self) -> bool {
        self.course < 16 && self.stack.len() <= 32 && self.output.len() <= 128 && self.count < 12
    }
    pub(super) fn take(&mut self) -> u32 {
        self.output.pop_front().unwrap_or_else(|| {
            self.underflows = self.underflows.wrapping_add(1);
            0
        })
    }
    pub(super) fn start(&mut self, code: u8) {
        self.command = code;
        self.count = 0;
        if self.size() == 0 {
            self.execute();
        }
    }
    fn size(&self) -> u8 {
        match self.command {
            0..=3 | 10 | 29 | 30 => 2,
            7 | 9 => 12,
            15 | 31 => 6,
            12 | 18 | 19 | 23 | 26 | 77 => 3,
            78 => 4,
            59 => 5,
            13 | 72 | 73 | 20..=22 | 24 | 27 | 28 => 1,
            _ => 0,
        }
    }
    pub(super) fn push(&mut self, v: u32) {
        if self.command == 255 {
            // Inline commands carry the same selector as port bits 4..9.
            let sel = (v >> 23) as u8;
            if v & 0xffff == u32::from(sel) * 257 {
                self.start(sel);
            } else {
                self.unknown = self.unknown.wrapping_add(1);
            }
        } else {
            self.args[self.count as usize] = v;
            self.count += 1;
            if self.count >= self.size() {
                self.execute();
            }
        }
    }
    fn send(&mut self, w: u32) {
        if self.output.len() < 128 {
            self.output.push_back(w);
        }
    }
    fn floats<const N: usize>(&mut self, values: [f32; N]) {
        for v in values {
            self.send(v.to_bits());
        }
    }
    fn execute(&mut self) {
        let cmd = self.command;
        self.command = 255;
        self.count = 0;
        let p = self.args.map(f32::from_bits);
        let m = self.matrix;
        let radians = (self.args[0] as i16 as f32) * TURN;
        match cmd {
            0 => self.floats([p[0] + p[1]]),
            1 => self.floats([p[0] - p[1]]),
            2 => self.floats([p[0] * p[1]]),
            3 => self.floats([p[0] / p[1]]),
            5 | 33 => {
                if self.stack.len() < 32 {
                    self.stack.push(m);
                }
                if cmd == 33 {
                    self.matrix = ID;
                }
            }
            6 => {
                if let Some(top) = self.stack.pop() {
                    self.matrix = top;
                }
            }
            7 => self.matrix = p,
            8 => self.stack.clear(),
            9 => self.matrix = compose(&m, &p),
            10 => self.send(angle(p[1], p[0])),
            12 => {
                let len = p[0].hypot(p[1]).hypot(p[2]);
                if len > 0. {
                    self.floats([p[0] / len, p[1] / len, p[2] / len]);
                } else {
                    self.floats([0.; 3]);
                }
            }
            13 => self.course = self.args[0] & 15,
            // Face attributes or normal and attributes.
            72 | 73 => {
                let base = self
                    .track
                    .get(16 + self.course as usize)
                    .copied()
                    .unwrap_or_default() as usize;
                let start = base + 16 * self.args[0] as usize;
                let attr = |k| self.track.get(start + k).copied().unwrap_or_default();
                if cmd == 72 {
                    self.send(attr(15usize));
                } else {
                    let data: [u32; 4] = std::array::from_fn(|i| attr(12 + i));
                    for v in data {
                        self.send(v);
                    }
                }
            }
            59 => {
                let hit = self.barrier(self.args[0] as usize, [p[1], p[2], p[3], p[4]]);
                self.send(u32::from(hit.is_some()));
                if let Some((idx, x, z)) = hit {
                    let wall = self.track[48 + self.course as usize] as usize + 8 * idx as usize;
                    let angle = self.track[wall + 5] as i16;
                    // The board returns a sign-extended turn value.
                    self.send(angle as i32 as u32);
                    self.floats([x, z]);
                }
            }
            77 => {
                let hit = self.surface(0, p[0], p[1], self.args[2], true);
                self.send(hit.map_or(self.args[2], |(_, idx)| idx));
            }
            23 | 78 => {
                let previous = if cmd == 78 { self.args[3] } else { 0 };
                let y = self.surface(self.args[0] as usize, p[1], p[2], previous, false);
                self.send(u32::from(y.is_some()));
                if let Some((height, index)) = y {
                    self.floats([height]);
                    self.send(index);
                }
            }
            15 | 31 => {
                let [x, y, z] = [p[3] - p[0], p[4] - p[1], p[5] - p[2]];
                let d = x.hypot(z);
                if cmd == 31 {
                    self.floats([d.hypot(y)]);
                } else {
                    self.send(angle(-x, z));
                    self.send(angle(y, d));
                }
            }
            16 => self.matrix = ID,
            17 => self.floats(m),
            18 => self.matrix[9..].copy_from_slice(&transform(&m, [p[0], p[1], p[2]])),
            19 => {
                for i in 0..9 {
                    self.matrix[i] *= p[i / 3];
                }
            }
            20..=22 => {
                let (s, c) = (-radians).sin_cos();
                let a = 3 * ((cmd as usize - 19) % 3);
                let b = (a + 3) % 9;
                for i in 0..3 {
                    self.matrix[a + i] = m[a + i] * c + m[b + i] * s;
                    self.matrix[b + i] = m[b + i] * c - m[a + i] * s;
                }
            }
            25 => self.send(0),
            26 => self.floats(transform(&m, [p[0], p[1], p[2]])),
            27..=30 => {
                let v = if cmd & 1 != 0 {
                    radians.sin()
                } else {
                    radians.cos()
                };
                self.floats([if cmd >= 29 { v * p[1] } else { v }]);
            }
            32 => self.floats([m[9], m[10], m[11]]),
            34 => self.floats([m[6], m[7], m[8]]),
            _ => self.unknown = self.unknown.wrapping_add(1),
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn inline_translation_rotation_and_pop() {
        let mut a = Arithmetic::default();
        a.start(5);
        a.push(0x09001212);
        for n in [2f32, 4., 6.] {
            a.push(n.to_bits());
        }
        a.start(22);
        a.push(0x4000);
        a.start(26);
        for n in [2f32, 0., 0.] {
            a.push(n.to_bits());
        }
        for v in [2f32, 2., 6.] {
            assert!((f32::from_bits(a.take()) - v).abs() < 0.0001);
        }
        a.start(6);
        a.start(17);
        for v in ID {
            assert_eq!(a.take(), v.to_bits());
        }
        assert_eq!((a.unknown, a.underflows), (0, 0));
    }

    #[test]
    fn loaded_matrix_consumes_trailing_zeroes_before_the_next_query() {
        let mut a = Arithmetic::default();
        a.start(7);
        for v in ID {
            a.push(v.to_bits());
        }
        a.start(21);
        a.push(0x4000);
        a.start(34);
        for v in [-1., 0., 0.] {
            assert!((f32::from_bits(a.take()) - v).abs() < 0.0001);
        }
        a.push(0x26804d4d);
        for v in [0, 0, 9] {
            a.push(v);
        }
        assert_eq!(a.take(), 9);
        assert!(a.output.is_empty());
        assert_eq!((a.unknown, a.underflows), (0, 0));
    }
    #[test]
    fn local_animation_retains_the_parent_transform() {
        let mut parent = ID;
        parent[9] = 10.;
        parent[4] = 2.;
        let mut local = ID;
        local[10] = 3.;
        assert_eq!(
            transform(&compose(&parent, &local), [0., 1., 0.]),
            [10., 8., 0.]
        );
    }
    #[test]
    fn cell_lookup_interpolates_a_banked_lane_and_reports_barrier_crossing() {
        let mut a = Arithmetic::default();
        a.track = vec![0; 180];
        a.track[0] = 100;
        a.track[16] = 110;
        a.track[100] = 1;
        a.track[32] = 140;
        a.track[48] = 150;
        a.track[140] = 1;
        for (i, p) in [0f32, 1., 0., 4., 3., 0., 4., 3., 4., 0., 1., 4.]
            .into_iter()
            .enumerate()
        {
            a.track[110 + i] = p.to_bits();
        }
        for (i, p) in [0f32, 2., 4., 2.].into_iter().enumerate() {
            a.track[150 + i] = p.to_bits();
        }
        a.track[155] = 0x8000;
        assert_eq!(a.surface(0, 2., 3., 0, false), Some((2., 0)));
        assert_eq!(a.surface(0, 4.1, 3., 0, false), None);
        a.push(0x0b801717);
        for n in [0u32, 2f32.to_bits(), 3f32.to_bits()] {
            a.push(n);
        }
        assert_eq!([a.take(), a.take(), a.take()], [1, 2f32.to_bits(), 0]);
        assert_eq!((a.unknown, a.underflows), (0, 0));
        a.start(59);
        a.push(0);
        for v in [2f32, 0., 2., 4.] {
            a.push(v.to_bits());
        }
        assert_eq!(
            [a.take(), a.take(), a.take(), a.take()],
            [1, 0xffff8000, 2f32.to_bits(), 2f32.to_bits()]
        );
        assert_eq!(a.barrier(0, [2., 4., 2., 0.]), None);
        assert!(a.barrier(0, [2., 2., 2., 4.]).is_some());
        assert_eq!(a.barrier(0, [6., 0., 6., 4.]), None);
    }
}
