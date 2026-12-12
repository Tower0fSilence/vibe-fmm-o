# FMM-O))) for Vibe FM

A drone/doom instrument for the VIBE FM — one `.wasm` that runs as a
VST3/AU/CLAP plugin, in the browser, and on the VIBE FM hardware. It's a
native port of the M-VAVE FM-1 firmware of the same name, rebuilt around
what the Vibe platform affords: media loading, real-time parameter
automation, a touch display with a cheat sheet beside the device, and
enough CPU for the DSP the FM-1 silicon couldn't spare.

![FMM-O))) PLAY page](docs/gui.png)

**[Cheat sheet](cheatsheet.html)** — pads = chord, keyboard = Solo A | Solo B,
EXT banks for audio-in/granular/saturation/IR loading, FOCUS and touch tips.
(The same sheet shows beside the device in the emulator, web player and plugin.)

**Try it in the hosted emulator** (no hardware, DAW or install needed):

### ▶ https://tower0fsilence.github.io/vibe-fmm-o/

Pick **FMM-O)))** in the top bar, enable the **Cheat sheet** panel, and use
the **Media** button to offer IR WAV files to load in EXT bank 4. Click pads
for chords, keys for solos — audio starts on your first click. (First load
reloads itself once: the service worker adds the cross-origin-isolation
headers the shared-memory wasm needs on GitHub Pages.)

Prefer the local SDK emulator? Clone
[github.com/Vibe-FM-SDK/vibe-fm-sdk](https://github.com/Vibe-FM-SDK/vibe-fm-sdk),
build this folder with `sh tools/build.sh ../vibe-fmm-o`, then
`python3 tools/emulator.py` → http://127.0.0.1:8766.

## Vibe FM additions

Built specifically for this platform, on top of the FM-1 engine:

- **Three instruments, one surface:** the **chord lives on the pads**
  (0–11 fundamentals, 12 engage structure, 13 sub division, 14 cabinet,
  15 mute), and the **keyboard splits into two solo sections** — left
  12 keys = Solo A, right 13 = Solo B. MIDI channel 2 plays Solo B;
  DAW channel 1 keeps the FM-1 split (low = chord, high = Solo A).
- **Audio-in channel (IN 1/2)** through a cabinet convolver, wah,
  modulated filter and vibrato bus — your guitar, synth or mic through
  the same amp/cabinet world as the internal voices.
- **Media IR loader:** browse the host's media folders (SD card, USB,
  plugin folder, browser folder — or drag & drop a WAV onto the window),
  load any impulse response (PCM/float, any sample rate), and it becomes
  a 1024-tap **USER IR** for the input channel: onset-trimmed, resampled
  to quarter rate and level-matched automatically.
- **Oversampled saturation section** (EXT bank 3): TUBE, FUZZ (with
  octave-up), DIODE and FOLD (wavefolder) algorithms at 2× oversampling,
  each with DRIVE / TONE / MIX — the complex amp abuse the FM-1 had no
  cycles for.
- **Granular reverb in its original design** (EXT bank 2): SIZE /
  DENSITY / PITCH / SPREAD / DAMP grain controls, as originally planned
  for the FM-1 and dropped there for CPU. Plus shimmer (octave-up
  feedback) and reverse-delay sends, and a dedicated drone layer.
- **House workflow throughout:** SOUND·CHORD·SOLO·FX·DRONE·EXT pages on
  K1–K6 with tappable tabs, HOME shows each page's controls, RETURN
  always comes home, FOCUS (hold ENTER) walks every on-screen control
  with DATA, the cheat sheet sits beside the device in the emulator and
  web player, and all 54 parameters are DAW-automatable with grouped
  Editor cards. Settings save themselves.

## The instrument

- **Chord (pads):** 12 fundamentals × 36 structures (doom/gagaku/jazz/
  prog palettes). A pad never changes the structure — DATA *stages* one
  and the next chord pad engages it. 9 timbres (SLUDGE, E.BASS, PAD,
  FUZZ GTR, ORG PAD, BLACK ONE, LIFE METAL, STONER, FUNERAL) over an
  always-on sub-bass at f/2 or f/4.
- **Solo A (keyboard left):** 12 sustaining instruments (HARP, CELLO,
  BAR.SAX, SUNN BOW, TREM PICK, FUZZ DOOM, ORGAN, SITAR, SCREAM, ANGEL
  CHOIR, ETHEREAL, MDB CLEAN), duophonic, hit or slide, each with its
  own saved panel (TONE/DRIVE/DETUNE/VIB/AM/BREATH/FORMANT). Its pitch
  never derives from the chord.
- **Solo B (keyboard right / MIDI ch 2):** a second, independent solo
  instrument — BOW BASS, REED, FUZZ LEAD, PLUCK, ORGAN 2, WHALE.
- Same key or pad again fades that side out; boot is silent until each
  side is first touched.

**Sound:** real CC0/public-domain attack recordings layered over
Karplus-Strong + sustained-oscillator drone voices (attacks level-matched
to the sustain), multistage cubic saturation with per-timbre tone stacks,
sag and an AC-coupled octave term, six real CC0 cabinet IRs convoluted
per section, one shared FDN reverb tank with separate chord/solo sends,
and generative drift — held chords slowly evolve detune, tuning, voicing
and room feedback without ever changing identity. Every preset and
instrument is loudness-matched to its neighbours.

## Controls at a glance

| | |
|---|---|
| Pads 0–11 / 12–15 | chord fundamentals / engage · sub div · cabinet · mute |
| Keys left / right | Solo A / Solo B (same key fades out) |
| K1–K6 (+ tab tap) | SOUND · CHORD · SOLO · FX · DRONE · EXT |
| Encoders 1–4 | the four values shown on the page |
| A / B / DATA | chord timbre / Solo A (SHIFT+B: Solo B) / staged structure |
| EXT F6 banks | input+FX · granular · saturation · media IR loader |
| HOME / RETURN | page controls overview / back to PLAY |
| SHIFT+K1–K6 | scale notes on Solo A (SHIFT+RETURN locks) |
| STOP | fade both chord and solos out |

## Build & test

Needs Zig 0.13.0 and the [Vibe FM SDK](https://github.com/Vibe-FM-SDK/vibe-fm-sdk):

```sh
sh tools/build.sh vibe-fmm-o     # in the SDK — or .\build.ps1 on Windows
node tools/vibe-check.mjs build/vibe-fmm-o.wasm
```

`build.ps1` replicates the SDK's `tools/build.sh` on Windows (set `ZIG` /
`VIBE_SDK` if needed). Drop `build/vibe-fmm-o.zip` on the VIBE FM VST
window to install. `vibe-check` PASSED (stage 1, incl. the media tests);
scripted renders in `tests/` (`t1`–`t11`, incl. a media-IR load) verify
audio at 44.1/48/96 kHz. The hosted emulator (top of this page) is the
SDK's own web player served from `docs/` (Apache-2.0, see `docs/LICENSE`)
with a COOP/COEP service worker; use its **Media** button to offer it a
folder of IR WAVs.

## Layout

- `main.c` — Vibe shell: parameters, pages, events, two-flow audio glue,
  media IR loader state machine.
- `fx.c` — audio-in chain, oversampled saturation section, shimmer /
  granular / reverse-delay sends, drone layer, user-IR convolution.
- `solo2.c` — Solo B voices.
- `engine/drone.c` — the FM-1 drone engine (runtime sample rate; second
  core stubbed to its inline fallback via the `plat.h` shim; float
  feedback rings). `engine/*_data.h` — embedded CC0/public-domain
  samples and cabinet IRs, credited in their headers.
- `cheatsheet.html` — the beside-the-device cheat sheet.
- `firmware.json` / `icon.png` — hub identity.

MPL-2.0, like the FM-1 original. "VIBE FM" is a trademark; this firmware
is built with the VIBE FM SDK.
