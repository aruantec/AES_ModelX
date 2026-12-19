use super::*;
fn fixture() -> Sound {
    let mut program = vec![0; 0x20000];
    // Synthetic reset vector and BRA.S to self.
    program[0..4].copy_from_slice(&0x70000u32.to_be_bytes());
    program[4..8].copy_from_slice(&0x600008u32.to_be_bytes());
    program[8..10].copy_from_slice(&[0x60, 0xfe]);
    Sound::new(program, Vec::new(), false).unwrap()
}
#[test]
fn interrupt_priority_survives_write_only_registers_and_snapshot() {
    let mut s = fixture();
    s.board.write16(0x10041e, 8);
    s.board.write16(0x100424, 8);
    s.board.write8(0x100429, 8);
    s.board.rx.push_back(0x51);
    assert_eq!(s.board.read16(0x100424), 0);
    assert_eq!(s.board.level(), 5);
    let snap = s.save_state();
    s.board.write16(0x100428, 0);
    assert_eq!(s.board.level(), 1);
    s.load_state(&snap).unwrap();
    assert_eq!(s.board.level(), 5);
    assert_eq!(s.board.read8(0x100405), 0x51);
    assert_eq!(s.board.level(), 0);
}
#[test]
fn midi_status_byte_does_not_consume_data() {
    let mut sound = fixture();
    sound.midi(0x55);
    assert_eq!(sound.board.read8(0x100404) & 1, 1);
    let mut pcm = Vec::new();
    sound.run(15, &mut pcm);
    assert_eq!(sound.board.read8(0x100404) & 1, 0);
    assert_eq!(sound.board.read16(0x100420) & 8, 8);
    assert_eq!(sound.board.read8(0x100405), 0x55);
    assert_eq!(sound.board.read16(0x100420) & 8, 0);
}
#[test]
fn dual_chip_ram_and_frame_boundary() {
    let mut sound = fixture();
    sound.board.write16(0x432, 0x1234);
    sound.board.write16(0x200432, 0xabcd);
    assert_eq!(sound.board.read16(0x432), 0x1234);
    assert_eq!(sound.board.read16(0x200432), 0xabcd);
    let mut out = vec![];
    sound.run_48k(&mut out);
    sound.run_48k(&mut out);
    let snapshot = sound.save_state();
    sound.midi(0x33);
    sound.run_48k(&mut vec![]);
    sound.load_state(&snapshot).unwrap();
    assert_eq!(sound.save_state(), snapshot);
    assert_eq!(out.len(), 3200);
    assert!(out.iter().all(|v| *v == 0));
}

#[test]
fn active_pcm_on_either_chip_survives_resampling_and_restore() {
    for base in [0u32, 0x200000] {
        let mut sound = fixture();
        for n in 0..96 {
            let v = if n < 48 { 0x2000 } else { 0xe000 };
            sound.board.write16(base + 0x8000 + n * 2, v);
        }
        // PCM16, forward loop, direct output to left and right.
        for (reg, value) in [
            (0x400, 0x20f),
            (2, 0x8000),
            (6, 96),
            (8, 31),
            (10, 0x3c0f),
            (22, 0xe000),
            (0, 0x1820),
        ] {
            sound.board.write16(base + 0x100000 + reg, value);
        }
        sound.run_48k(&mut vec![]);
        let saved = sound.save_state();
        let mut a = vec![];
        sound.run_48k(&mut a);
        assert!(a.chunks_exact(2).all(|c| c[0] == c[1]));
        assert!(a.iter().any(|v| *v > 100) && a.iter().any(|v| *v < -100));
        sound.load_state(&saved).unwrap();
        let mut b = vec![];
        sound.run_48k(&mut b);
        assert_eq!(a, b);
    }
}
