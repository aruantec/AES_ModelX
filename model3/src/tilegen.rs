//! Scrolling 64x64 name tables. The low half of each bus word is the
//! leftmost pair of bytes. The scroll/control interpretation is provisional.
use super::board::vram16;
const MAP: usize = 0xf8000;
const MASK: usize = 0xf7000;
const SCROLL: usize = 0xf6000;
const REG: usize = 0x180000;
const PALETTE: usize = 0x100000;
const BLACK: u32 = 0xff000000;

fn reg(v: &[u8], address: usize) -> u32 {
    let a = REG + address;
    u32::from_le_bytes(v[a..a + 4].try_into().unwrap())
}
fn rgb15(c: u16) -> u32 {
    let ex = |v: u16| ((v & 31) << 3 | (v & 31) >> 2) as u32;
    BLACK | ex(c) << 16 | ex(c >> 5) << 8 | ex(c >> 10)
}

pub fn render(v: &[u8], dst: &mut [u32], width: usize, height: usize) {
    dst.fill(BLACK);
    paint(v, dst, width, height, None);
}

/// When the 3D pass is active, only paint the requested group of planes.
pub(crate) fn paint(v: &[u8], dst: &mut [u32], width: usize, height: usize, front: Option<bool>) {
    paint_scaled::<1>(v, dst, width, height, front);
}

/// Several threads share the lines: the planes took more time than all
/// polygons of a scene.
pub(crate) fn paint_scaled<const S: usize>(v: &[u8], dst: &mut [u32], width: usize, height: usize, front: Option<bool>) {
    if width == 0 || height == 0 || v.len() < REG + 0x70 {
        return;
    }
    let lines = height.div_ceil(if height < 64 { 1 } else { 4 });
    std::thread::scope(|scope| {
        let mut parts = dst.chunks_mut(lines * width * S * S).take(height.div_ceil(lines)).enumerate();
        let first = parts.next();
        for (n, part) in parts {
            let top = n * lines;
            scope.spawn(move || paint_lines::<S>(v, part, width, top..(top + lines).min(height), front));
        }
        if let Some((_, part)) = first {
            paint_lines::<S>(v, part, width, 0..lines, front);
        }
    });
}

// Decode the native name tables and window bits once per source pixel.
// Preserve transparency across every subsample of the foreground HUD.
fn paint_lines<const S: usize>(v: &[u8], dst: &mut [u32], width: usize, shown: std::ops::Range<usize>, front: Option<bool>) {
    let modes = reg(v, 0x20);
    for layer in (0..4).rev() {
        if front.is_some_and(|wanted| wanted != (modes & (0x100 << layer) != 0)) {
            continue;
        }
        let control = reg(v, 0x60 + 4 * layer);
        let map = MAP + 0x2000 * layer;
        if control & (1 << 31) == 0 {
            continue;
        }
        // Bit 15 takes the horizontal scroll from a table with one value for
        // each line. Measured: Scud Race moves its ROLLING START line so.
        let lines = control & 0x8000 != 0;
        let dy = (control >> 16) as usize & 511;
        // The priority and pixel format fields change independently.
        // Byte planes retain their format when moved over the 3D layer.
        let packed = modes & (0x1000 << layer) != 0;
        for (y, row) in shown.clone().zip(dst.chunks_exact_mut(width * S * S)) {
            // Screen-space window RAM selects between the two pages of
            // each pair, in 32-pixel columns. It does not scroll with tiles.
            let at = MASK + (y & 511) * 4;
            let mask = u32::from_le_bytes(v[at..at + 4].try_into().unwrap());
            let bits = if layer < 2 {
                (mask >> 16) as u16
            } else {
                mask as u16
            };
            let visible = if layer & 1 == 0 { bits } else { !bits };
            if visible == 0 {
                continue;
            }
            let sy = (y + dy) & 511;
            let dx = if lines {
                vram16(v, SCROLL / 2 + 512 * layer + (y & 511)) as usize & 511
            } else {
                control as usize & 511
            };
            let base = map / 2 + (sy / 8) * 64;
            let mut x = 0;
            while x < width {
                if visible & (0x8000 >> ((x & 511) / 32)) == 0 {
                    x += 32 - (x & 31);
                    continue;
                }
                let sx = (x + dx) & 511;
                let entry = vram16(v, base + sx / 8) as usize;
                let skip = sx & 7;
                let count = (8 - skip).min(width - x).min(32 - (x & 31));
                let mut address = (entry & 0x3fff) * 64;
                let palette = if packed {
                    address += ((entry >> 15) & 1) * 32 + (sy & 7) * 4;
                    entry & 0x7ff0
                } else {
                    address += (sy & 7) * 8;
                    entry & 0x7f00
                };
                for i in 0..count {
                    let col = skip + i;
                    let pen = if packed {
                        (vram16(v, address / 2 + col / 4) >> (12 - 4 * (col & 3))) & 15
                    } else {
                        (vram16(v, address / 2 + col / 2) >> (8 - 8 * (col & 1))) & 255
                    };
                    // The palette is a single 32K-word table. Each RGB555
                    // entry occupies the first two bytes of a little-endian
                    // 32-bit slot, unlike the name tables. Only its bit 15
                    // makes a pixel transparent: Scud Race and Daytona USA 2
                    // draw with pen 0 like with any other.
                    let at = PALETTE + (palette + pen as usize) * 4;
                    let c = u16::from_le_bytes([v[at], v[at + 1]]);
                    if c & 0x8000 == 0 {
                        let pixel = rgb15(c);
                        for sy in 0..S {
                            let offset = (sy * width + x + i) * S;
                            row[offset..offset + S].fill(pixel);
                        }
                    }
                }
                x += count;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn half(v: &mut [u8], offset: usize, w: u16) {
        let at = offset ^ 2;
        v[at..at + 2].copy_from_slice(&w.to_le_bytes());
    }
    fn word(v: &mut [u8], r: usize, w: u32) {
        v[REG + r..REG + r + 4].copy_from_slice(&w.to_le_bytes());
    }
    #[test]
    fn four_planes_transparency_enable_scroll_wrap_and_partial_tiles() {
        let mut v = vec![0; 0x200000];
        word(&mut v, 0x20, 0xf000);
        for layer in 0..4 {
            word(&mut v, 0x60 + layer * 4, 0x80000000);
            half(&mut v, MAP + layer * 0x2000, 1 + layer as u16);
            half(
                &mut v,
                64 * (layer + 1),
                (layer as u16 + 1) << (12 - layer * 4),
            );
            half(&mut v, PALETTE + 4 * (layer + 1) + 2, (layer + 1) as u16);
        }
        // Color 0 is clear here; see the test of the transparency bit.
        half(&mut v, PALETTE + 2, 0x8000);
        v[MASK..MASK + 4].fill(255);
        let mut line = [0; 5];
        render(&v, &mut line, 5, 1);
        assert_eq!(line, [rgb15(1), BLACK, rgb15(3), BLACK, BLACK]);
        let mut scaled = [0x12345678; 80];
        paint_scaled::<4>(&v, &mut scaled, 5, 1, None);
        for row in scaled.chunks_exact(20) {
            assert_eq!(&row[..4], &[rgb15(1); 4]);
            assert_eq!(&row[4..8], &[0x12345678; 4]);
            assert_eq!(&row[8..12], &[rgb15(3); 4]);
        }
        v[MASK..MASK + 4].fill(0);
        render(&v, &mut line, 5, 1);
        assert_eq!(line, [BLACK, rgb15(2), BLACK, rgb15(4), BLACK]);
        v[MASK + 2..MASK + 4].fill(255);
        word(&mut v, 0x60, 0x800001ff);
        word(&mut v, 0x68, 0);
        render(&v, &mut line, 5, 1);
        assert_eq!(line, [BLACK, rgb15(1), BLACK, rgb15(4), BLACK]);
    }
    #[test]
    fn shared_lines_give_the_same_picture_as_one_thread() {
        // Every byte differs from its neighbors, so do tiles and colors.
        let mut v: Vec<u8> = (0..0x200000u32).map(|i| (i.wrapping_mul(2654435761) >> 24) as u8).collect();
        word(&mut v, 0x20, 0x5500);
        for layer in 0..4 {
            word(&mut v, 0x60 + layer * 4, 0x80030005 + layer as u32);
        }
        let mut whole = vec![1; 496 * 384 * 4];
        paint_lines::<2>(&v, &mut whole, 496, 0..384, Some(true));
        let mut shared = vec![1; 496 * 384 * 4];
        paint_scaled::<2>(&v, &mut shared, 496, 384, Some(true));
        assert!(whole.iter().any(|&p| p != 1));
        assert!(whole == shared);
    }
    #[test]
    fn windows_cut_scrolled_tiles_on_screen_columns() {
        let mut v = vec![0; 0x200000];
        word(&mut v, 0x60, 0x80000003);
        word(&mut v, 0x64, 0x80000002);
        for i in 0..6 {
            half(&mut v, MAP + i * 2, 1);
            half(&mut v, MAP + 0x2000 + i * 2, 2);
        }
        v[64..128].fill(1);
        v[128..192].fill(2);
        half(&mut v, PALETTE + 6, 31);
        half(&mut v, PALETTE + 10, 0x03e0);
        v[MASK..MASK + 4].copy_from_slice(&0x80000000_u32.to_le_bytes());
        v[MASK + 4..MASK + 8].copy_from_slice(&0x40000000_u32.to_le_bytes());
        let mut lines = [0; 72];
        render(&v, &mut lines, 36, 2);
        assert_eq!(&lines[..32], &[0xffff0000; 32]);
        assert_eq!(&lines[32..68], &[0xff00ff00; 36]);
        assert_eq!(&lines[68..], &[0xffff0000; 4]);
    }

    #[test]
    fn byte_pixels_wrap_vertical_scroll() {
        let mut v = vec![0; 0x200000];
        v[MASK..MASK + 8].fill(255);
        word(&mut v, 0x60, 0x81ff0000);
        half(&mut v, MAP, 1);
        half(&mut v, 64, 0x2155);
        half(&mut v, PALETTE + 4 * 0x21 + 2, 31);
        half(&mut v, PALETTE + 4 * 0x55 + 2, 0x03e0);
        let mut lines = [0; 4];
        render(&v, &mut lines, 2, 2);
        assert_eq!(lines, [BLACK, BLACK, 0xffff0000, 0xff00ff00]);
    }

    #[test]
    fn adjacent_colors_use_word_stride_and_share_the_palette_across_formats() {
        let mut v = vec![0; 0x200000];
        v[MASK..MASK + 4].fill(255);
        word(&mut v, 0x20, 0x4000);
        word(&mut v, 0x60, 0x80000000);
        word(&mut v, 0x68, 0x80000000);
        half(&mut v, MAP, 0x201);
        half(&mut v, MAP + 0x4000, 0x202);
        half(&mut v, 0x201 * 64, 0x0102);
        half(&mut v, 0x202 * 64, 0x0010);
        let p = PALETTE + 4 * 0x201;
        v[p..p + 8].copy_from_slice(&[31, 0, 0, 0, 0xe0, 3, 0, 0]);
        half(&mut v, p - 4 + 2, 0x8000);
        let mut row = [0; 4];
        render(&v, &mut row, 4, 1);
        assert_eq!(row, [0xffff0000, 0xff00ff00, 0xffff0000, BLACK]);
    }

    #[test]
    fn only_the_color_word_makes_a_pixel_transparent() {
        let mut v = vec![0; 0x200000];
        v[MASK..MASK + 4].fill(255);
        word(&mut v, 0x60, 0x80000000);
        half(&mut v, MAP, 1);
        half(&mut v, 64, 0x0001);
        half(&mut v, PALETTE + 2, 31);
        half(&mut v, PALETTE + 6, 0x8000 | 0x03e0);
        let mut row = [0; 2];
        render(&v, &mut row, 2, 1);
        assert_eq!(row, [0xffff0000, BLACK], "pen 0 draws, a marked color does not");
    }

    #[test]
    fn a_layer_can_scroll_each_line_by_itself() {
        let mut v = vec![0; 0x200000];
        v[MASK..MASK + 8].fill(255);
        word(&mut v, 0x20, 0x1000);
        word(&mut v, 0x60, 0x80008000);
        half(&mut v, MAP, 1);
        half(&mut v, 64, 0x0123);
        half(&mut v, 68, 0x0123);
        for pen in 0..4 {
            half(&mut v, PALETTE + 4 * pen + 2, pen as u16);
        }
        half(&mut v, SCROLL + 2, 2);
        let mut rows = [0; 4];
        render(&v, &mut rows, 2, 2);
        assert_eq!(rows, [rgb15(0), rgb15(1), rgb15(2), rgb15(3)]);
    }
}
