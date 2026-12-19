//! First pass over the shared scrolling tile hardware. Native, unscaled
//! 496x384 scanout. Priority within each layer is provisional.
use std::io::Write;
pub const WIDTH: usize = 496;
pub const HEIGHT: usize = 384;

fn rgb(word: u16) -> u32 {
    let channel = |shift: u32| {
        let v = ((word as u32) >> shift) & 31;
        (v << 3) | (v >> 2)
    };
    0xff000000 | (channel(0) << 16) | (channel(5) << 8) | channel(10)
}
fn read16(data: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([data[2 * i], data[2 * i + 1]])
}
pub fn tile_layers(
    map: &[u8],
    chars: &[u8],
    palette: &[u8],
    dst: &mut [u32],
) -> Result<(), String> {
    tile_pass(map, chars, palette, dst, 0..4)
}
pub(crate) fn tile_pass(
    map: &[u8],
    chars: &[u8],
    palette: &[u8],
    dst: &mut [u32],
    layers: std::ops::Range<usize>,
) -> Result<(), String> {
    if map.len() < 32768
        || chars.len() < 0x80000
        || palette.len() < 8192
        || dst.len() != WIDTH * HEIGHT
    {
        return Err("Invalid layer or destination size".into());
    }
    if layers.end == 4 {
        dst.fill(rgb(read16(palette, 0)));
    }
    let layers_wide = map.len() >= 0xa00e && read16(map, 0xa00c / 2) & 0x4000 != 0;
    for layer in layers.rev() {
        // Wide scrolling backgrounds use two adjoining 64-column maps.
        // Pen zero is a sky color here, unlike the overlay tiles.
        if layers_wide && layer >= 2 {
            if layer == 3 {
                continue;
            }
            let dx = read16(map, 0xa004 / 2) as usize & 1023;
            let dy = read16(map, 0xa00c / 2) as usize & 511;
            for y in 0..HEIGHT {
                let sy = (y + dy) & 511;
                for x in 0..WIDTH {
                    let sx = (x + dx) & 1023;
                    let desc =
                        read16(map, (2 + sx / 512) * 4096 + (sy / 8) * 64 + (sx / 8) % 64) as usize;
                    let off = (desc & 0x3fff) * 32 + (sy & 7) * 4 + ((sx / 2 & 3) ^ 1);
                    let ink = (chars[off] >> ((1 - sx % 2) * 4)) & 15;
                    dst[y * WIDTH + x] = rgb(read16(palette, (desc >> 3 & 0xff0) | ink as usize));
                }
            }
            continue;
        }
        for y in 0..HEIGHT / 8 {
            for x in 0..WIDTH / 8 {
                let desc = read16(map, layer * 4096 + y * 64 + x) as usize;
                if desc == 0 {
                    continue;
                }
                let base = (desc & 0x3fff) * 32;
                let group = (desc >> 3) & 0xff0;
                for line in 0..8 {
                    let start = (y * 8 + line) * WIDTH + x * 8;
                    let off = base + line * 4;
                    for col in 0..8 {
                        let byte = chars[off + (col / 2 ^ 1)];
                        let ink = (byte >> ((1 - col % 2) * 4)) & 15;
                        if ink != 0 {
                            dst[start + col] = rgb(read16(palette, group | ink as usize));
                        }
                    }
                }
            }
        }
    }
    Ok(())
}
pub fn png_frame(out: impl Write, pixels: &[u32], w: usize, h: usize) -> Result<(), String> {
    if w == 0 || h == 0 || w > 8192 || h > 8192 || w * h != pixels.len() {
        return Err("Invalid capture dimensions".into());
    }
    let mut enc = png::Encoder::new(out, w as u32, h as u32);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    let mut writer = enc.write_header().map_err(|e| e.to_string())?;
    let rgb: Vec<_> = pixels
        .iter()
        .flat_map(|x| {
            let [_, r, g, b] = x.to_be_bytes();
            [r, g, b]
        })
        .collect();
    writer.write_image_data(&rgb).map_err(|e| e.to_string())?;
    writer.finish().map_err(|e| e.to_string())
}

#[cfg(test)]
#[test]
fn tile_order_transparency_and_palette_group() {
    let mut map = vec![0; 32768];
    let mut chars = vec![0; 0x80000];
    let mut pal = vec![0; 8192];
    let mut frame = vec![0; WIDTH * HEIGHT];
    map[0..2].copy_from_slice(&0x81u16.to_le_bytes());
    map[8192] = 2;
    chars[129 * 32..129 * 32 + 4].copy_from_slice(&[0x03, 0x12, 0, 0]);
    chars[64..68].fill(0x44);
    for (n, v) in [(17, 31u16), (18, 31 << 5), (19, 31 << 10), (4, 0x7fff)] {
        pal[n * 2..n * 2 + 2].copy_from_slice(&v.to_le_bytes());
    }
    tile_layers(&map, &chars, &pal, &mut frame).unwrap();
    assert_eq!(
        &frame[..5],
        &[0xffff0000, 0xff00ff00, 0xffffffff, 0xff0000ff, 0xffffffff]
    );
    assert_eq!(frame[WIDTH], 0xff000000);
}

#[test]
fn wide_panorama_wraps_and_preserves_background_ink_zero() {
    let mut ram = vec![0; 0xa010];
    ram[0xa004..0xa006].copy_from_slice(&511u16.to_le_bytes());
    ram[0xa00c..0xa00e].copy_from_slice(&0x4000u16.to_le_bytes());
    ram[2 * 8192 + 126] = 128;
    ram[3 * 8192] = 0;
    let mut pal = vec![0; 8192];
    pal[32] = 31;
    let mut out = vec![0; WIDTH * HEIGHT];
    tile_layers(&ram, &vec![0; 0x80000], &pal, &mut out).unwrap();
    assert_eq!(&out[..2], &[0xffff0000, 0xff000000]);
}
