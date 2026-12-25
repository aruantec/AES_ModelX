//! Read the Real3D side of transfers, without touching live CPU bus state.
//! The field offsets here come from comparing hardware traffic on both
//! PCI bridges. This walks references, not the visibility or polygon stage.
use crate::real3d::Capture;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Format {
    Step1,
    Step15AndLater,
}

const LOW: u32 = 0x8c00_0000;
const HIGH: u32 = 0x8e00_0000;
const SECOND: u32 = 0x0080_0000;
const END: u32 = 0x0100_0000;
const LAST: u32 = 0x0200_0000;
const ADDRESS: u32 = 0x00ff_ffff;
const MAX_VISITS: usize = 131072;
const MAX_DEPTH: usize = 128;

/// The two observed memory banks are word addressed. Resolve on the device
/// side so that DMA byte reversal happens exactly once, in the controller.
pub(crate) fn word(bus: &Capture, index: u32) -> Option<u32> {
    let (base, offset) = match index {
        0..=0x0f_ffff => (LOW, index),
        0x80_0000..=0x8f_ffff => (HIGH, index - SECOND),
        _ => return None,
    };
    Some(bus.word(base + 4 * offset).swap_bytes())
}

#[derive(Default, Debug)]
pub struct Stats {
    pub viewports: usize,
    pub list_entries: usize,
    pub nodes: usize,
    pub models: usize,
    pub unsupported: usize,
    pub invalid: usize,
    pub truncated: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct Transform {
    pub axes: [[f32; 3]; 3],
    pub origin: [f32; 3],
}
impl Default for Transform {
    fn default() -> Self {
        Self {
            axes: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
            origin: [0.; 3],
        }
    }
}
impl Transform {
    pub fn direction(&self, v: [f32; 3]) -> [f32; 3] {
        std::array::from_fn(|i| {
            self.axes[0][i] * v[0] + self.axes[1][i] * v[1] + self.axes[2][i] * v[2]
        })
    }
    pub fn point(&self, v: [f32; 3]) -> [f32; 3] {
        let d = self.direction(v);
        std::array::from_fn(|i| d[i] + self.origin[i])
    }
    fn then_local(&self, local: Self) -> Self {
        Self {
            axes: local.axes.map(|v| self.direction(v)),
            origin: self.point(local.origin),
        }
    }
    /// Matrix 0 of a view turns the title's own axes into the board's, which
    /// are forward, right and down. Most titles look along their negative z
    /// axis and Star Wars Trilogy along its positive one, so the camera (x
    /// right, y up, z backward) has to start from what the view supplies.
    fn camera(bus: &Capture, at: u32) -> Self {
        let turn = |[forward, right, down]: [f32; 3]| [right, -down, -forward];
        match Self::matrix(bus, at) {
            Some(m) if m.axes.iter().all(|a| a.iter().any(|v| *v != 0.)) => Self {
                axes: m.axes.map(turn),
                origin: turn(m.origin),
            },
            _ => Self::default(),
        }
    }
    fn matrix(bus: &Capture, at: u32) -> Option<Self> {
        let mut v = [0.; 12];
        for (i, d) in v.iter_mut().enumerate() {
            *d = f32::from_bits(word(bus, at + i as u32)?);
        }
        if !v.iter().all(|d| d.is_finite()) {
            return None;
        }
        Some(Self {
            origin: [v[0], v[1], v[2]],
            axes: [[v[3], v[6], v[9]], [v[4], v[7], v[10]], [v[5], v[8], v[11]]],
        })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Instance {
    pub viewport: u32,
    pub node: u32,
    pub model: u32,
    pub transform: Transform,
    pub projection: [f32; 4],
}

#[derive(Clone, Copy, Default)]
struct Parent {
    node: u32,
    transform: Transform,
}

struct Walk<'a, F> {
    bus: &'a Capture,
    node_len: u32,
    viewport: u32,
    matrices: u32,
    projection: [f32; 4],
    remaining: usize,
    stats: Stats,
    visit: F,
}

impl<F: FnMut(Instance)> Walk<'_, F> {
    // Limit both work and nesting, including cyclic lists during uploads.
    // Shared children must be visited again for each parent transform.
    fn consume(&mut self, depth: usize) -> bool {
        if depth >= MAX_DEPTH || self.remaining == 0 {
            self.stats.truncated = true;
            return false;
        }
        self.remaining -= 1;
        true
    }

    fn resolve(&mut self, mut link: u32, parent: Parent, depth: usize) {
        while link != 0 && link != END && self.consume(depth) {
            let at = link & ADDRESS;
            match link >> 24 {
                0 => {
                    let child = at + self.node_len - 3;
                    let (Some(head), Some(down), Some(next)) = (
                        word(self.bus, at),
                        word(self.bus, child),
                        word(self.bus, child + 1),
                    ) else {
                        self.stats.invalid += 1;
                        return;
                    };
                    if head == 0 && down == 0 && next == 0 {
                        self.stats.invalid += 1;
                        return;
                    }
                    self.stats.nodes += 1;
                    let mut transform = parent.transform;
                    // In the observed translation form, three IEEE-754
                    // values precede the child and sibling references.
                    if head & 0x10 != 0 {
                        let local = std::array::from_fn(|i| {
                            f32::from_bits(word(self.bus, child - 3 + i as u32).unwrap_or(0))
                        });
                        transform.origin = parent.transform.point(local);
                    } else {
                        let index = word(self.bus, child - 4).unwrap_or(0) & 0xfff;
                        if index != 0 {
                            if let Some(local) =
                                Transform::matrix(self.bus, self.matrices + 12 * index)
                            {
                                transform = parent.transform.then_local(local);
                            } else {
                                self.stats.invalid += 1;
                            }
                        }
                    }
                    self.resolve(
                        down,
                        Parent {
                            node: at,
                            transform,
                        },
                        depth + 1,
                    );
                    if next == link {
                        self.stats.invalid += 1;
                        return;
                    }
                    link = next;
                }
                1 => {
                    self.stats.models += 1;
                    (self.visit)(Instance {
                        viewport: self.viewport,
                        node: parent.node,
                        model: at,
                        transform: parent.transform,
                        projection: self.projection,
                    });
                    return;
                }
                4 => {
                    let mut cursor = at;
                    while self.consume(depth) {
                        let Some(entry) = word(self.bus, cursor) else {
                            self.stats.invalid += 1;
                            return;
                        };
                        if entry == 0 {
                            self.stats.invalid += 1;
                            return;
                        }
                        self.stats.list_entries += 1;
                        self.resolve(entry & !LAST, parent, depth + 1);
                        if entry & LAST != 0 {
                            return;
                        }
                        cursor += 1;
                    }
                    return;
                }
                _ => {
                    self.stats.unsupported += 1;
                    return;
                }
            }
        }
    }
}

/// Read the viewport chain and enumerate the submitted model references.
/// The output is useful to compare paths even with no rasterizer attached.
pub fn walk(bus: &Capture, format: Format, visit: impl FnMut(Instance)) -> Stats {
    let mut walk = Walk {
        bus,
        node_len: if format == Format::Step1 { 8 } else { 10 },
        viewport: SECOND,
        matrices: 0,
        projection: [0.; 4],
        remaining: MAX_VISITS,
        stats: Stats::default(),
        visit,
    };
    while walk.consume(0) {
        let v = walk.viewport;
        let (Some(next), Some(root), Some(size)) =
            (word(bus, v + 1), word(bus, v + 2), word(bus, v + 20))
        else {
            walk.stats.invalid += 1;
            break;
        };
        if root == 0 && size == 0 {
            break;
        }
        walk.stats.viewports += 1;
        walk.matrices = word(bus, v + 22).unwrap_or(0) & ADDRESS;
        walk.projection =
            std::array::from_fn(|i| f32::from_bits(word(bus, v + 8 + i as u32).unwrap_or(0)));
        let transform = Transform::camera(bus, walk.matrices);
        walk.resolve(
            root,
            Parent {
                transform,
                ..Parent::default()
            },
            0,
        );
        if next == 0 || next == END {
            break;
        }
        if next == v || next & !ADDRESS != 0 || walk.stats.viewports >= 256 {
            walk.stats.truncated = true;
            break;
        }
        walk.viewport = next;
    }
    walk.stats
}

#[cfg(test)]
mod tests {
    use super::*;
    fn put(bus: &mut Capture, bank: u32, idx: u32, value: u32) {
        bus.write(bank + idx * 4, 4, value.swap_bytes() as u64);
    }
    #[test]
    fn both_node_widths_follow_child_sibling_and_final_list_element() {
        for (bridge, len) in [(Format::Step1, 8), (Format::Step15AndLater, 10)] {
            let mut bus = Capture::default();
            put(&mut bus, HIGH, 1, END);
            put(&mut bus, HIGH, 2, 0x04000000 | SECOND | 0x80);
            put(&mut bus, HIGH, 0x80, 0x40);
            put(&mut bus, HIGH, 0x81, LAST | 0x60);
            for (addr, child, sibling, x) in [
                (0x40, 0x50, 0x60, 5.0f32),
                (0x50, END | 0x1234, END, 2.0),
                (0x60, END | 0x4567, END, 3.0),
            ] {
                put(&mut bus, LOW, addr, 0x10);
                put(&mut bus, LOW, addr + len - 6, x.to_bits());
                put(&mut bus, LOW, addr + len - 3, child);
                put(&mut bus, LOW, addr + len - 2, sibling);
            }
            let mut seen = Vec::new();
            let stats = walk(&bus, bridge, |i| {
                seen.push((i.model, i.transform.origin[0]))
            });
            assert_eq!(seen, [(0x1234, 7.0), (0x4567, 3.0), (0x4567, 3.0)]);
            assert_eq!(
                (
                    stats.viewports,
                    stats.list_entries,
                    stats.nodes,
                    stats.models
                ),
                (1, 2, 4, 3)
            );
            assert_eq!(stats.invalid + stats.unsupported, 0);
            assert!(!stats.truncated);
        }
    }
    #[test]
    fn matrix_zero_says_where_a_view_looks() {
        for (forward, point) in [(-1f32, [5., 6., -7.]), (1., [5., 6., 7.])] {
            let mut bus = Capture::default();
            // Rows of the board's forward, right and down after the origin.
            let m = [0., 0., 0., 0., 0., forward, 1., 0., 0., 0., -1., 0.];
            for (i, v) in m.into_iter().enumerate() {
                put(&mut bus, HIGH, 0x1000 + i as u32, v.to_bits());
            }
            let t = Transform::camera(&bus, SECOND + 0x1000);
            assert_eq!(t.point(point), [5., 6., -7.]);
        }
        // Nothing there yet: the usual axes.
        assert_eq!(
            Transform::camera(&Capture::default(), SECOND).point([1., 2., 3.]),
            [1., 2., 3.]
        );
    }
    #[test]
    fn partial_transfers_out_of_range_and_recursion_are_bounded() {
        let mut bus = Capture::default();
        let stats = |b: &Capture| walk(b, Format::Step15AndLater, |_| panic!("unexpected model"));
        assert_eq!(stats(&bus).viewports, 0);
        put(&mut bus, HIGH, 2, 0x7f_ffff);
        assert_eq!(stats(&bus).invalid, 1);
        put(&mut bus, HIGH, 2, 0x40);
        assert_eq!(stats(&bus).invalid, 1);
        put(&mut bus, LOW, 0x47, 0x40);
        assert!(stats(&bus).truncated);
    }
}
