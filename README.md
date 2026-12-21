# AruanModelX

Experimental Rust board emulation for the Sega Model 1, 2 and 3 arcade families.
## Launching in AES Oxide

Choose the built-in Arcade handler and open a ZIP in the Arcade library.
AES reads the chip labels to route Model 1, 2 and 3 boards to AruanModelX.
The Systems filter and cover search operate independently of the loader.
A title in the library or a successful board reset does not imply playability.

The embedded session displays a startup message until the board produces
a nonuniform frame. Press Esc to leave a stalled game. Model 1 and Model 3
remain at bring-up stage. Other Model 2 games can show menus, incomplete
scenes, board errors or blank screens. Motor Raid is the only title with
a verified two-lap replay.

## Model 3 diagnostics

The driving cabinets can display their own 2D diagnostics while the
Real3D board is still receiving data. A transfer count measures traffic.
Check the picture, response to controls and stereo samples separately.
External cabinet linking and digital music playback remain incomplete.

On Model 3 in AES, hold the left shoulder and tap Select for Service,
or hold the right shoulder and tap Select for Test. Hold both shoulders
and tap Select to press both contacts together. Select by itself inserts
a coin. A cabinet may restart or enter its operator settings when you
press Test. Exit settings through the cabinet menu before closing AES.

For one Scud Race cabinet, enter **Test Menu** during startup. Use Service
to move the arrow to **Game Assignments**, then Test to open it. Move to
**Link ID** and press Test until **Single** appears. Select **Exit** on
both screens and wait for the cabinet to restart. Insert credits and
press Start. Steer with the left stick and use the right trigger for
the accelerator and the left trigger for the brake.

This procedure reached a race in the AES embedded worker with the
`scuda`, `scudp` and `scudplusa` archives. For merged sets the check
covers only the default CPU program group. The `vf3` run reached Stage 1.
These runs used scripted controller contacts and had stereo mixer output.
The texture pass adds surface detail but the race sky is black, some
materials are incorrect and fighters have noisy dark patches. These short
checks used simulated inputs. No full race or physical pad was verified.
`dayto2pe` repeats cabinet startup after the graphics transfer. Its short
coin sound does not establish race audio. `swtrilgy` has no visible output
yet. The video TAP line in the board report counts completed data (DR)
and instruction (IR) scans and lists the first eight scan lengths.
New checkpoints preserve a scan in progress. Older files use reset scan
state because those snapshots did not record the serial pins.

AES stores Model 3 battery RAM and serial EEPROM under
`Emulators/Arcade/AruanModelX/nvram` in the AES data directory on normal
session shutdown. Each ROM combination gets a separate file. The embedded
test worker starts with clean memory and leaves these files alone.

For a reproducible local check, set `M3_PNG` to an output PNG path and run
the probe with a local cabinet archive and frame count.

```powershell
cargo run --manifest-path model3/Cargo.toml --release --features audio --example m3probe -- "path/to/set.zip" 850
```

The probe reports the first nonzero audio frame, peak sample magnitude for
each channel, PCI transfers and interrupt activity. The emulated clock starts
at 2000-01-01 UTC by default. Set `M3_RTC_UTC` to a Unix timestamp to exercise
a different start date.

The sound report counts bytes delivered to the sound processor after
transmission. The control port follows the mode, command and status formats
in the [Intel 8251A manual](https://deramp.com/downloads/intel/8251A.pdf).
Setup writes no longer contribute to the MIDI count. A single data byte
at reset is insufficient evidence of music playback.

Set `M3_GEOMETRY=1` for the final frame's model fetch report. The walker
follows the board's viewport, child, sibling and list references. The
geometry check counts each unique model once and reports complete polygon
streams separately from missing memory or invalid reuse masks. These
numbers include startup data and do not measure rendered triangles.

The early PCI bridge uses an experimental untextured renderer by default.
It reads the live viewport chains, clips polygons and composites the
result between the tile layers. Many surfaces appear white or gray. Set
`M3_FLAT=0` for tile output alone or `M3_FLAT=1` to try the geometry path
on the later bridge too. Texture sampling, material decoding, lighting
and layer priority still need work.

New Model 3 snapshots include resident graphics pages and the pending
transfer interrupt. Earlier snapshots can still load but must wait for
the game to upload its next scene.

For driving boards, compare the transfer count with the cabinet screen
over more than one boot cycle. A repeated startup sequence can double
the transfer count without advancing to a race. The local link processor
now runs up to the host clock on mailbox access. Its cabinet program is
served by a per-frame interrupt pair (levels 4 and 5, once per refresh at
the provisional communication clock), so a cabinet left at its default
MASTER link setting reports NO CARRIER instead of cancelling and
restarting; a single cabinet needs **Link ID: Single** in the operator
settings to boot alone. The optical network and the Real3D scene renderer
are still incomplete.

## Motor Raid in AES Oxide

Insert two coins with Select or 5. Use the accelerator to confirm a choice.
Steer with the left stick, D-pad or arrow keys. The right trigger accelerates
and the left trigger brakes. The north and east face buttons trigger weapon
and kick attacks. The keyboard equivalents are Up, Down, Z and X.

The in-game **Model 2 Texture Filter** menu controls 3D sampling. Nearest
preserves the source texels. Bilinear blends the shaded colors of four
neighbors. Bilinear + 4× AA also combines four subpixel samples on hosts
with at least four logical CPUs. This is the default in AES. All modes
preserve the tile grid and output 496 × 384. The separate 2D Filter applies
to the whole displayed picture.

In AES, F5 saves, F6 cycles slots and F7 restores. F9 captures the image,
board report and combined CPU and sound state in `%TEMP%\aes_arcade_dumps`.
The filter is a display preference and can change between saves and loads.

## Standalone Model 2 motorcycle player

```powershell
cargo run --release --example ride --features player -- "path/to/motoraid.zip"
```

On Windows you can also drop the ZIP on the release executable. Give the
board time to initialize, then tap 5 twice for credits. Use the accelerator
to confirm a menu choice. Keep the player window focused for input.

| Function | Keyboard | Gamepad |
| --- | --- | --- |
| Insert coin / start | 5 / Enter | Select / Start |
| Steer | Left / Right | Left stick or D-pad |
| Accelerate / brake | Up / Down | South / West or right / left trigger |
| Weapon / kick | Z / X | North / East |
| Save / restore one in-memory slot | F5 / F8 | |
| Capture native PNG in working directory | F9 | |
| Quit | Esc | |

The slot includes the CPU, graphics state and external sound board. It
expires on exit. The player requires a default audio output device.

## Status

* Model 1 runs the V60 reset path. Some bus accesses stop execution. Tile output
  is provisional. The CPU and board state can be saved and restored together.
* Model 2 runs Motor Raid from reset through both laps of Stage 1 and
  reaches Stage 2 in the embedded AES input replay.
  The i960 talks to cabinet inputs, a serial EEPROM and a separate sound
  board. A software renderer draws textured polygons and scrolling tiles
  at 496 by 384. Collision response, opponent movement, camera behavior,
  lighting, transparency and timing remain provisional. Other Model 2
  board variants and games require separate verification.
* Model 3 runs the PowerPC reset path, including early and late PCI board
  variants. The display combines scrolling tiles with experimental
  geometry on the early boards. Later boards can show diagnostics while
  the 3D processor is still waiting for hardware.
  The early board's PCI mover supports local copies and single stepping.
  Its register model follows chapters 5 and 6 of the
  [NCR 53C810 data manual](https://www.bitsavers.org/components/ncr_symbios/scsi/53C810/53C810_PCI-SCSI_IO_Processor_Data_Manual_May1993.pdf).
  Transfer timing and cabinet wiring remain provisional. The built-in
  sound tests on `scudp` and `vf3` produce nonzero stereo samples. The
  separate digital soundtrack board is incomplete. Measure gameplay audio
  separately since a coin chime can produce a nonzero startup peak.
* The sound crate runs a 68000 and SCSP synthesis, accepts serial data and can
  save its own state. PCM tests exercise each chip and 48 kHz resampling.
  Motor Raid sends sound commands during selection and racing.

Higher output resolutions remain outstanding. The starting camera can
show a track surface across the lower part of a bike. Some distant
surfaces still show aliasing.

## Development

Use Rust 2024. The `model1` feature uses the V60 implementation from
[AES Arcade](https://github.com/aruantec/AES_Arcade). Cargo fetches this
dependency and the shared AES_CPS-X and AES_GEN crates from GitHub.
No media or
firmware is distributed here.

```powershell
cargo test --release --all-features
cargo test --release --manifest-path sound/Cargo.toml
cargo test --release --manifest-path model3/Cargo.toml --features audio --lib
cargo run --release --example inventory -- <directory>
cargo run --release --all-features --example av -- target/capture01 120 <directory>
```

Replace the directory placeholder with one or more board folders. Use a new
output directory for every capture. Set MODELX_ONLY to comma-separated ZIP
stems to select titles. The AV diagnostic uses the first program revision.
It writes PNGs at 60-step intervals and at the end or an emulation stop,
and writes a stereo WAV only when nonzero samples were produced. Model 1 uses
an instruction budget per step pending proper frame timing. A run reaching
its step budget can still be waiting for hardware.

By default Model 2 stops on unknown bus accesses. Setting MODELX_TRACE=1 in
the diagnostic runner records missing accesses and lets reads return zero.
Such runs are for isolating boot and video issues and cannot validate gameplay.

For Model 2, MODELX_RENDER_ALL=1 renders every frame while keeping the same
PNG capture interval. MODELX_INPUT accepts semicolon-separated records
of first frame, last frame, decimal switch mask, accelerator, brake and
steering ADC values, separated by commas. Frames start at 1 and both limits
are inclusive. The last matching record wins. Steering centers at 128.

Set MODELX_VIDEO=2581-3300 to also capture those Model 2 frames to a raw
BGRA file. Each 496 by 384 frame takes 761,856 bytes. At 60 frames per
second this example starts 43 seconds into the corresponding audio file.

## License

Copyright (c) 2026 aruantec

The original code in this revision is available under the
[PolyForm Noncommercial License 1.0.0](LICENSE). You can use, modify
and share it for noncommercial purposes under those terms. Include the
[license text or its URL](https://polyformproject.org/licenses/noncommercial/1.0.0)
and any required notices when sharing copies.

For commercial use outside the license, contact [aruantec](https://www.aruantec.com/).
Earlier releases retain their original terms. Third-party material remains
under its own licenses.

The [third-party notices](model3/THIRD_PARTY_NOTICES.md) list the BSD-3-Clause material
and the notices to include when redistributing it.
