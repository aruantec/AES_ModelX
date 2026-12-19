//! Interactive Model 2 motorcycle cabinet. All device access stays here.
use aruanmodelx::{
    media::Set,
    model2,
    video::{self, HEIGHT, WIDTH},
};
use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use gilrs::{Axis, Button, Gilrs};
use minifb::{Key, KeyRepeat, Window, WindowOptions};
use std::{
    collections::VecDeque,
    error::Error,
    path::Path,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};
type Audio = Arc<Mutex<VecDeque<i16>>>;
fn output(queue: Audio) -> Result<cpal::Stream, Box<dyn Error>> {
    let device = cpal::default_host()
        .default_output_device()
        .ok_or("No audio device")?;
    let config = device.default_output_config()?;
    let channels = config.channels() as usize;
    let rate = config.sample_rate().0;
    let mut phase = 0;
    let mut next = move |values: &mut [f32]| {
        let Ok(mut pcm) = queue.lock() else {
            values.fill(0.);
            return;
        };
        for frame in values.chunks_mut(channels) {
            let sample = |i| pcm.get(i).copied().unwrap_or(0) as f32 / 32768.;
            let l = sample(0);
            let r = sample(1);
            frame.fill(0.);
            if channels == 1 {
                frame[0] = (l + r) * 0.5;
            } else {
                frame[0] = l;
                frame[1] = r;
            }
            phase += 48000;
            while phase >= rate {
                phase -= rate;
                pcm.pop_front();
                pcm.pop_front();
            }
        }
    };
    let err = |e| eprintln!("Audio device error {e}");
    let cfg = config.config();
    let stream = match config.sample_format() {
        cpal::SampleFormat::F32 => {
            device.build_output_stream(&cfg, move |v: &mut [f32], _| next(v), err, None)?
        }
        cpal::SampleFormat::I16 => device.build_output_stream(
            &cfg,
            move |v: &mut [i16], _| {
                let mut tmp = [0.; 2048];
                let chunk = 2048 / channels * channels;
                for dst in v.chunks_mut(chunk) {
                    next(&mut tmp[..dst.len()]);
                    for (out, &sample) in dst.iter_mut().zip(&tmp) {
                        *out = (sample * 32767.) as i16;
                    }
                }
            },
            err,
            None,
        )?,
        _ => return Err("Audio output needs float or signed 16-bit PCM".into()),
    };
    stream.play()?;
    Ok(stream)
}
fn main() -> Result<(), Box<dyn Error>> {
    let path = std::env::args_os()
        .nth(1)
        .ok_or("Pass a Model 2 motorcycle cabinet ZIP")?;
    let mut set = Set::open(Path::new(&path))?;
    let mut game = model2::Machine::from_set(&mut set, 0)?;
    let mut sound = model2::sound_board(&mut set, 0)?.ok_or("No compatible sound board")?;
    let mut window = Window::new(
        "AruanModelX   |   5 coin    Arrows steer    Up gas / select    Down brake    Z/X attack    F9 capture    Esc exit",
        WIDTH,
        HEIGHT,
        WindowOptions {
            scale: minifb::Scale::X2,
            resize: true,
            scale_mode: minifb::ScaleMode::AspectRatioStretch,
            ..Default::default()
        },
    )?;
    window.set_target_fps(0);
    let mut pads = Gilrs::new()
        .map_err(|e| eprintln!("Gamepad unavailable {e}"))
        .ok();
    let queue = Arc::new(Mutex::new(VecDeque::with_capacity(16384)));
    let _audio = output(queue.clone())?;
    let mut pixels = vec![0; WIDTH * HEIGHT];
    let mut pcm = Vec::with_capacity(1600);
    let mut steer = 128i32;
    let mut state = None;
    let mut at = Instant::now();
    let step = Duration::from_secs_f64(1. / 60.);
    let limit = std::env::var("MODELX_FRAMES")
        .ok()
        .and_then(|s| s.parse::<u64>().ok());
    while window.is_open()
        && !window.is_key_down(Key::Escape)
        && limit.is_none_or(|n| game.frames < n)
    {
        if let Some(p) = &mut pads {
            while p.next_event().is_some() {}
        }
        let pad = pads
            .as_ref()
            .and_then(|p| p.gamepads().next().map(|(_, g)| g));
        let focused = window.is_active();
        let pressed = |key, button| {
            focused
                && (window.is_key_down(key) || pad.as_ref().is_some_and(|p| p.is_pressed(button)))
        };
        let stick = pad.as_ref().map_or(0., |p| p.value(Axis::LeftStickX));
        let target = if pressed(Key::Left, Button::DPadLeft) {
            16
        } else if pressed(Key::Right, Button::DPadRight) {
            240
        } else if focused && stick.abs() > 0.12 {
            (128. + stick * 115.) as i32
        } else {
            128
        };
        steer += (target - steer).clamp(-8, 8);
        let gas = pressed(Key::Up, Button::South) || pressed(Key::Space, Button::RightTrigger2);
        let brake =
            pressed(Key::Down, Button::West) || pressed(Key::LeftShift, Button::LeftTrigger2);
        game.mem.analog[..3].copy_from_slice(&[
            u8::from(gas) * 255,
            u8::from(brake) * 255,
            steer as u8,
        ]);
        game.mem.switches[1] = u8::from(pressed(Key::Key5, Button::Select))
            | (u8::from(pressed(Key::Enter, Button::Start)) << 4);
        game.mem.switches[2] = (u8::from(pressed(Key::Z, Button::North)) << 4)
            | (u8::from(pressed(Key::X, Button::East)) << 5);
        game.run_frame()?;
        pcm.clear();
        game.mem.run_audio(&mut sound, &mut pcm)?;
        game.mem.render_frame(&mut pixels)?;
        window.update_with_buffer(&pixels, WIDTH, HEIGHT)?;
        {
            let mut q = queue.lock().unwrap();
            q.extend(pcm.iter().copied());
            if q.len() > 12800 {
                let drop = q.len() - 9600;
                q.drain(..drop);
            }
        }
        if window.is_key_pressed(Key::F5, KeyRepeat::No) {
            state = Some((game.save_state()?, sound.save_state(), steer));
        }
        if window.is_key_pressed(Key::F8, KeyRepeat::No)
            && let Some((cpu, board, value)) = &state
        {
            game.load_state(cpu)?;
            sound.load_state(board)?;
            steer = *value;
            queue.lock().unwrap().clear();
        }
        if window.is_key_pressed(Key::F9, KeyRepeat::No) {
            let time = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)?
                .as_millis();
            let name = format!("model2-{time}-{}.png", game.frames);
            video::png_frame(std::fs::File::create_new(&name)?, &pixels, WIDTH, HEIGHT)?;
            println!("Captured {name}");
        }
        at += step;
        let now = Instant::now();
        if at > now {
            std::thread::sleep(at - now);
        } else if now - at > step * 2 {
            at = now;
        }
    }
    println!("{} frames, {}", game.frames, sound.report());
    Ok(())
}
