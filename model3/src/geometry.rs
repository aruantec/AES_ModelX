//! Model fetch and primitive assembly. Measurements use submitted graphics
//! addresses, shared vertex counts, unit normals and adjacent model starts.
//! Only the geometry stage is covered here. Shading and texture formats
//! need separate observations.
use crate::{board::socket, real3d::Capture};

const POLYGON_WORDS: u32 = 0x100000;
const LIMIT: u32 = 0x1000000;
const MAX_FACES: usize = 8192;

pub(crate) struct VideoRom {
    chips: [Vec<u8>; 16],
    start: u32,
}

impl VideoRom {
    pub fn from_extra(extra: Vec<(String, Vec<u8>)>) -> Self {
        let mut chips: [Vec<u8>; 16] = Default::default();
        for (name, data) in extra {
            if let Some(pos @ 26..=41) = socket(&name) {
                chips[pos as usize - 26] = data;
            }
        }
        let size = chips[0].len();
        let start = if matches!(size, 0x200000 | 0x400000) && chips.iter().all(|c| c.len() == size)
        {
            LIMIT - 4 * size as u32
        } else {
            LIMIT
        };
        Self { chips, start }
    }

    /// The two successive sockets in each pair supply low and high halves.
    /// Keep the native 256-bit layout rather than duplicating the ROM.
    #[inline]
    pub(crate) fn word(&self, addr: u32) -> Option<u32> {
        if addr >= LIMIT {
            return None;
        }
        let loc = addr.checked_sub(self.start)? as usize;
        let lo = (loc & 7) * 2;
        let byte = loc / 8 * 2;
        let a = &self.chips[lo];
        let b = &self.chips[lo + 1];
        Some(u32::from_le_bytes([
            a[byte],
            a[byte + 1],
            b[byte],
            b[byte + 1],
        ]))
    }

    pub fn faces(
        &self,
        bus: &Capture,
        addr: u32,
        visit: impl FnMut(&Face),
    ) -> Result<usize, Error> {
        if addr < POLYGON_WORDS {
            assemble(
                addr,
                |a| (a < POLYGON_WORDS).then(|| bus.word(0x9800_0000 + a * 4).swap_bytes()),
                visit,
            )
        } else {
            assemble(addr, |a| self.word(a), visit)
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Vertex {
    /// Signed fixed point coordinates before the board scale is applied.
    pub position: [i32; 3],
    pub uv: [u16; 2],
    pub attributes: [u8; 3],
}

#[derive(Clone, Copy, Debug)]
pub struct Face {
    pub normal: [f32; 3],
    pub vertices: [Vertex; 4],
    pub count: usize,
    pub material: [u32; 3],
    /// The raw header words: flags, the three plane words, the three material words.
    pub header: [u32; 7],
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Error {
    Unmapped,
    Empty,
    BadReuse,
    Limit,
}

fn assemble(
    mut a: u32,
    read: impl Fn(u32) -> Option<u32>,
    mut visit: impl FnMut(&Face),
) -> Result<usize, Error> {
    let mut previous = [Vertex::default(); 4];
    let mut available = 0;
    for face in 1..=MAX_FACES {
        let mut take = || {
            let result = read(a).ok_or(Error::Unmapped);
            a += 1;
            result
        };
        let flags = take()?;
        let plane = [take()?, take()?, take()?];
        let material = [take()?, take()?, take()?];
        if flags == 0 && plane == [0; 3] && material == [0; 3] {
            return Err(Error::Empty);
        }
        let normal = plane.map(|w| (w as i32 >> 8) as f32 / 4194304.);
        let count = 3 + ((flags >> 6) & 1) as usize;
        let reuse = flags & 15;
        if reuse >> available != 0 || reuse.count_ones() as usize > count {
            return Err(Error::BadReuse);
        }
        let mut vertices = [Vertex::default(); 4];
        let mut used = 0;
        for (bit, &vertex) in previous.iter().enumerate() {
            if reuse & (1 << bit) != 0 {
                vertices[used] = vertex;
                used += 1;
            }
        }
        for vertex in &mut vertices[used..count] {
            let xyz = [take()?, take()?, take()?];
            let uv = take()?;
            *vertex = Vertex {
                position: xyz.map(|w| w as i32 >> 8),
                uv: [(uv >> 16) as u16, uv as u16],
                attributes: xyz.map(|w| w as u8),
            };
        }
        visit(&Face {
            normal,
            vertices,
            count,
            material,
            header: [flags, plane[0], plane[1], plane[2], material[0], material[1], material[2]],
        });
        if plane[0] & 4 != 0 {
            return Ok(face);
        }
        previous = vertices;
        available = count;
    }
    Err(Error::Limit)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn socket_pairs_wrap_after_eight_words_and_do_not_alias_missing_banks() {
        let rom = VideoRom {
            chips: std::array::from_fn(|i| vec![i as u8, 1, i as u8, 2]),
            start: LIMIT - 16,
        };
        assert_eq!(rom.word(LIMIT - 16), Some(0x01010100));
        assert_eq!(rom.word(LIMIT - 9), Some(0x010f010e));
        assert_eq!(rom.word(LIMIT - 8), Some(0x02010200));
        assert_eq!(rom.word(LIMIT - 17), None);
        assert_eq!(rom.word(LIMIT), None);
    }
    #[test]
    fn quad_to_triangle_with_two_shared_vertices_and_signed_position() {
        let mut words = vec![64, 0x40000000, 0, 0, 1, 2, 3];
        for i in 0..4 {
            words.extend([i << 8, 0xfffffe01, 0, 0x00030004]);
        }
        words.extend([10, 4, 0xc0000000, 0, 4, 5, 6, 9 << 8, 0, 0, 0]);
        let mut out = vec![];
        assert_eq!(
            assemble(0, |i| words.get(i as usize).copied(), |f| out.push(*f)),
            Ok(2)
        );
        assert_eq!(out[0].count, 4);
        assert_eq!(out[1].count, 3);
        assert_eq!(out[1].normal, [0., -1., 0.]);
        assert_eq!(out[1].vertices[0].position, [1, -2, 0]);
        assert_eq!(out[1].vertices[1].position, [3, -2, 0]);
        assert_eq!(out[1].vertices[2].position, [9, 0, 0]);
        assert_eq!(out[0].vertices[0].uv, [3, 4]);
    }
    #[test]
    fn incomplete_model_cannot_reuse_another_models_vertices() {
        assert_eq!(assemble(0, |_| Some(1), |_| panic!()), Err(Error::BadReuse));
        assert_eq!(
            assemble(0, |i| (i < 11).then_some(0x40), |_| panic!()),
            Err(Error::Unmapped)
        );
        assert_eq!(assemble(0, |_| Some(0), |_| panic!()), Err(Error::Empty));
    }
}
