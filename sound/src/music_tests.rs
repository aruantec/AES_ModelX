use super::*;

/// A 128 kbit/s, 32 kHz stereo frame with a steady tone in the lowest band
/// of the left channel (ISO 11172-3, 2.4.1.6) and nothing in the right one.
fn tone() -> Vec<u8> {
    let mut bits = Vec::new();
    let mut put = |v: u32, n: u32| bits.extend((0..n).rev().map(|i| v >> i & 1 != 0));
    put(0xfffd_8800, 32);
    // Allocation: three levels for the first band on the left. The other
    // bands and the right channel (172 bits in all) get nothing.
    put(1, 4);
    (0..43).for_each(|_| put(0, 4));
    put(2, 2); // one scale factor for the frame
    put(3, 6);
    (0..12).for_each(|_| put(26, 5)); // three samples at the highest level
    bits.resize(576 * 8, false);
    bits.chunks(8)
        .map(|b| b.iter().fold(0, |v, &b| v << 1 | u8::from(b)))
        .collect()
}

fn tracks() -> Vec<u8> {
    let mut data = vec![0; 0x1000];
    (0..40).for_each(|_| data.extend(tone()));
    data
}
const START: u32 = 0x1000;
const END: u32 = START + 10 * 576 - 1;

fn early(code: &[u8]) -> Music {
    let mut program = vec![0; 0x20000];
    program[..code.len()].copy_from_slice(code);
    Music::new(program, tracks()).unwrap()
}

/// OUT to a list of ports, then wait.
fn outs(list: &[(u8, u8)]) -> Vec<u8> {
    let mut code: Vec<u8> = list
        .iter()
        .flat_map(|&(port, v)| [0x3e, v, 0xd3, port])
        .collect();
    code.extend([0x18, 0xfe]);
    code
}

fn play(volume: u8) -> Vec<(u8, u8)> {
    let (s, e) = (START.to_be_bytes(), END.to_be_bytes());
    vec![
        (0xe2, s[1]),
        (0xe3, s[2]),
        (0xe4, s[3]),
        (0xe5, e[1]),
        (0xe6, e[2]),
        (0xe7, e[3]),
        (0xe8, volume),
        (0xe0, 2),
    ]
}

fn later(commands: &[(u32, u8)]) -> Music {
    let mut program = vec![0; 0x20000];
    program[..4].copy_from_slice(&0xf0_fffeu32.to_be_bytes());
    program[4..8].copy_from_slice(&0x100u32.to_be_bytes());
    let mut at = 0x100;
    for &(port, v) in commands {
        // MOVE.B #v,(port).L
        program[at..at + 4].copy_from_slice(&[0x13, 0xfc, 0, v]);
        program[at + 4..at + 8].copy_from_slice(&port.to_be_bytes());
        at += 8;
    }
    program[at..at + 2].copy_from_slice(&[0x60, 0xfe]);
    Music::new(program, tracks()).unwrap()
}

fn loudest(music: &mut Music, samples: usize) -> [i32; 2] {
    (0..samples)
        .map(|_| music.tick())
        .fold([0; 2], |m, s| [m[0].max(s[0].abs()), m[1].max(s[1].abs())])
}

#[test]
fn the_early_board_plays_registers_at_a_volume_that_counts_down() {
    let [loud, right] = loudest(&mut early(&outs(&play(0))), 8000);
    assert!(loud > 1000 && right == 0, "{loud} {right}");
    let [half, _] = loudest(&mut early(&outs(&play(0x40))), 8000);
    assert!((loud * 63 / 127 - half).abs() < 3);
    assert_eq!(loudest(&mut early(&outs(&play(0x7f))), 8000), [0; 2]);
}

#[test]
fn the_early_board_goes_on_with_the_addresses_it_finds_at_the_end() {
    let mut list = play(0);
    // Introduction first, then another part, as Scud Race's program does.
    let next = START + 20 * 576;
    let (s, e) = ((next - 1).to_be_bytes(), (next + 3 * 576).to_be_bytes());
    list.extend([
        (0xe2, s[1]),
        (0xe3, s[2]),
        (0xe4, s[3]),
        (0xe5, e[1]),
        (0xe6, e[2]),
        (0xe7, e[3]),
    ]);
    let mut music = early(&outs(&list));
    let frame = 1152 * 44_100 / 32_000;
    loudest(&mut music, 9 * frame);
    assert!((START..=END).contains(&music.board.voices[0].before));
    for _ in 0..3 {
        loudest(&mut music, 2 * frame);
        // One byte short of the frame, and the chip finds it.
        assert!(music.board.voices[0].before >= next);
        assert_eq!((music.board.voices[0].before - next) % 576, 0);
    }
    assert!(music.board.voices[0].playing);
}

#[test]
fn the_early_program_gets_serial_bytes_by_interrupt_and_reads_the_position() {
    // EI, IM 1 and wait; at 0038: status to 8000, data to 8001, position
    // byte to 8002.
    let mut code = vec![0; 0x60];
    code[..9].copy_from_slice(&[0x31, 0, 0xff, 0xed, 0x56, 0xfb, 0x76, 0x18, 0xfd]);
    code[0x38..0x4c].copy_from_slice(&[
        0xdb, 0xf1, 0x32, 0, 0x80, 0xdb, 0xf0, 0x32, 1, 0x80, 0xdb, 0xe3, 0x32, 2, 0x80, 0xfb,
        0xc9, 0, 0, 0,
    ]);
    let mut music = early(&code);
    music.board.voices[0].before = 0x12_3456;
    loudest(&mut music, 10);
    assert_eq!(music.board.ram[..3], [0; 3]);
    music.receive(0xae);
    loudest(&mut music, 10);
    assert_eq!(music.board.ram[..3], [0x87, 0xae, 0x34]);
    assert!(music.board.rx.is_empty());
}

const CHIP: u32 = 0xe0_0003;
fn start(n: u8, repeat: bool) -> Vec<(u32, u8)> {
    let (s, e) = (START.to_be_bytes(), END.to_be_bytes());
    let mut list = vec![
        0x84 | n,
        0x14 | n,
        s[1],
        s[2],
        s[3],
        0x24 | n,
        e[1],
        e[2],
        e[3],
        0xb0 | 2 * n,
        0xfe,
        0xa1 | 2 * n,
        0xfe,
    ];
    list.extend(repeat.then_some(0x64 | n));
    list.push(0x74 | n);
    list.into_iter().map(|v| (CHIP, v)).collect()
}

#[test]
fn the_later_board_plays_either_stream_once_or_over_and_over() {
    let length = 10 * 1152 * 44_100 / 32_000;
    for n in 0..2 {
        let mut once = later(&start(n, false));
        let [left, right] = loudest(&mut once, length);
        assert!(left > 1000 && right == 0, "{left} {right}");
        loudest(&mut once, 100);
        assert_eq!(loudest(&mut once, 2000), [0; 2]);
        let mut again = later(&start(n, true));
        loudest(&mut again, 3 * length);
        assert!(loudest(&mut again, 2000)[0] > 1000);
    }
}

#[test]
fn setup_data_for_the_later_chip_is_not_taken_for_commands() {
    // The setup ends in the middle of what would be an address.
    let mut list = vec![(CHIP, 0x26), (CHIP, 0x12), (0xe0_0001, 0x26)];
    list.extend(start(0, true));
    assert!(loudest(&mut later(&list), 4000)[0] > 1000);
}

#[test]
fn a_state_goes_on_with_the_same_samples() {
    for mut music in [early(&outs(&play(0x20))), later(&start(1, true))] {
        for warm in [500, 9000] {
            loudest(&mut music, warm);
            music.receive(0xa0);
            let mut w = Writer::new();
            music.save(&mut w);
            let mut back = music.load(&mut Reader::new(&w.buf)).unwrap();
            let next: Vec<_> = (0..5000).map(|_| music.tick()).collect();
            assert!(next == (0..5000).map(|_| back.tick()).collect::<Vec<_>>());
            assert!(
                music
                    .load(&mut Reader::new(&w.buf[..w.buf.len() - 9]))
                    .is_err()
            );
        }
    }
}

#[test]
fn frame_headers_give_rate_and_length() {
    assert_eq!(frame(&[0xff, 0xfd, 0x88, 0]), Some((32_000, 576)));
    assert_eq!(frame(&[0xff, 0xfc, 0x82, 0]), Some((44_100, 418)));
    for bad in [
        [0xff, 0xfb, 0x88, 0],
        [0xff, 0xfd, 0xf8, 0],
        [0xff, 0xfd, 0x8c, 0],
        [0xff, 0xfd, 0x08, 0],
        [0; 4],
    ] {
        assert_eq!(frame(&bad), None);
    }
}
