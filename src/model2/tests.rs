use super::*;
fn image() -> Vec<u8> {
    let mut r = vec![0; 0x800];
    for (offset, word) in [
        (0usize, 0x100u32),
        (4, 0x200),
        (12, 0x300),
        (0x188, 0x100),
        (0x214, 0x400),
        (0x218, 0x500000),
        (0x300, 0x08000000),
        (0x404 + 4 * 40, 0x340),
        (0x340, 0x0a000000),
    ] {
        r[offset..offset + 4].copy_from_slice(&word.to_le_bytes());
    }
    r
}
#[test]
fn chip_selects_and_auxiliary_latches() {
    let mut m = Machine::new(image()).unwrap();
    for (a, b) in [
        (0x11000004, 0x12200004),
        (0x12400008, 0x12600008),
        (0x1820004, 0x1800004),
        (0x1419100, 0x1419100),
    ] {
        m.mem.write(a, 4, 0x1234abcd).unwrap();
        assert_eq!(m.mem.read(b, 4).unwrap(), 0x1234abcd);
    }
    assert!(m.mem.read(0x1419fff, 2).is_err());
    assert_eq!(m.mem.read(0x9c0004, 4).unwrap(), 1);
    m.mem.write(0, 4, 0).unwrap();
    assert_eq!(m.mem.read(0x100000, 4).unwrap(), 0x100);
}
#[test]
fn irq_ack_and_state() {
    let mut m = Machine::new(image()).unwrap();
    m.cpu.icr = 40;
    m.cpu.pc = 0;
    m.mem.write(0xe80004, 4, 1).unwrap();
    m.run_frame().unwrap();
    assert_eq!(m.mem.irq_pending(), 1);
    m.run(1).unwrap();
    assert_eq!(m.interrupts, 1);
    assert_eq!(m.cpu.ip, 0x300);
    m.mem.write(0xe80000, 1, 0xfe).unwrap();
    assert_eq!(m.mem.irq_pending(), 0);
    m.mem.write(0x1080000, 4, 0x12345678).unwrap();
    let state = m.save_state().unwrap();
    m.run_frame().unwrap();
    m.run(1).unwrap();
    assert_eq!(m.interrupts, 2);
    m.mem.write(0x1080000, 2, 0xffff).unwrap();
    m.load_state(&state).unwrap();
    assert_eq!(m.interrupts, 1);
    assert_eq!(m.mem.read(0x1080000, 4).unwrap(), 0x12345678);
    assert_eq!(m.save_state().unwrap(), state);
    m.run_frame().unwrap();
    m.run(1).unwrap();
    assert_eq!(m.interrupts, 2);
}
#[test]
fn state_failure_is_atomic() {
    let mut m = Machine::new(image()).unwrap();
    let mut data = m.save_state().unwrap();
    let mut wrong = image();
    wrong[90] = 1;
    let mut other = Machine::new(wrong).unwrap();
    assert!(other.load_state(&data).is_err());
    m.run(37).unwrap();
    data[60] ^= 1;
    assert!(m.load_state(&data).is_err());
    assert!(m.load_state(&data[..12]).is_err());
    assert_eq!(m.cpu.retired, 37);
    assert!(m.mem.write(0x5fffff, 2, 0).is_err());
    assert!(m.mem.read(0xffffffff, 4).is_err());
}

#[test]
fn sound_link_and_adc_follow_board_timing() {
    let mut m = Machine::new(image()).unwrap();
    m.mem.write(0x1c80002, 1, 0x4e).unwrap();
    m.mem.write(0x1c80002, 1, 5).unwrap();
    m.mem.write(0x1c80000, 1, 0x90).unwrap();
    assert_eq!(m.mem.read(0x1c80002, 1).unwrap() & 1, 0);
    m.run(RATE / 3125 / CLOCKS_PER_INSTRUCTION - 1).unwrap();
    assert_eq!(m.mem.read(0x1c80002, 1).unwrap() & 1, 0);
    m.run(1).unwrap();
    assert_eq!(m.mem.read(0x1c80002, 1).unwrap() & 1, 1);
    assert_eq!(m.mem.drain_sound().collect::<Vec<_>>(), [0x90]);
    m.mem.switches[1] = 1;
    assert_eq!(m.mem.read(0x1c00002, 1).unwrap() & 1, 0);
    m.mem.analog[0] = 201;
    m.mem.write(0x1c0001e, 1, 0).unwrap();
    for sample in [201, 0, 128] {
        assert_eq!(m.mem.read(0x1c0001e, 1).unwrap(), sample);
    }
    let before = m.mem.read(0x98000c, 4).unwrap();
    m.run_frame().unwrap();
    assert_eq!(m.mem.read(0x98000c, 4).unwrap(), before + 4);
}

#[test]
fn display_list_survives_a_partial_upload_and_restore() {
    use crate::video::{HEIGHT, WIDTH};
    let mut m = Machine::new(image()).unwrap();
    let mut frame = vec![0; WIDTH * HEIGHT];
    m.mem.write(0x801008, 4, 0).unwrap();
    m.mem.write(0x800050, 4, 0).unwrap();
    for v in [0u32, 16] {
        m.mem.write(0x804000, 4, v).unwrap();
    }
    let state = m.save_state().unwrap();
    m.load_state(&state).unwrap();
    for v in [
        -1f32,
        -1.,
        4.,
        1.,
        -1.,
        4.,
        f32::from_bits(0x102),
        0.,
        0.,
        1.,
        0.,
        1.,
        4.,
        0.,
        0.,
        0.,
    ] {
        m.mem.write(0x804000, 4, v.to_bits()).unwrap();
    }
    m.mem.write(0x800010, 4, 0).unwrap();
    for v in [0x800000, 0x800000, 0, 1] {
        m.mem.write(0x804000, 4, v).unwrap();
    }
    m.mem.write(0x181005e, 2, 127).unwrap();
    m.mem.write(0x803008, 4, 0).unwrap();
    m.mem.render_frame(&mut frame).unwrap();
    assert_eq!(frame[192 * WIDTH + 248], 0xff7f0000);
    assert_eq!(frame[0], 0xff000000);
}
