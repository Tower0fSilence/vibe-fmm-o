# FMM-O))) for Vibe FM

A drone/doom instrument for the VIBE FM (plugin, browser and hardware — one
`.wasm`), ported natively from the M-VAVE FM-1 firmware of the same name.
Three instruments in one box: the chord on the pads, two solos split across
the keyboard:

- **Chord (pads 0–11):** 12 fundamentals, 36 chord structures. A pad never
  changes the structure; a structure chosen with DATA is *staged* and engages
  on the next chord pad (or pad 12). 9 chord timbres (SLUDGE, E.BASS, PAD,
  FUZZ GTR, ORG PAD, BLACK ONE, LIFE METAL, STONER, FUNERAL), always with a
  sub-bass oscillator at f/2 or f/4 underneath. Pads 12–15: engage structure,
  sub division, chord cabinet, chord mute.
- **Solo A (keyboard left 12 keys):** a sustaining lead in its own register
  that chord changes never retune. 12 instruments (HARP … MDB CLEAN),
  duophonic, hit or slide, each with its own saved timbre panel
  (TONE/DRIVE/DETUNE/VIB/AM/BREATH/FORMANT).
- **Solo B (keyboard right 13 keys, or MIDI channel 2):** a second,
  independent solo instrument (6 timbres: BOW BASS, REED, FUZZ LEAD, PLUCK,
  ORGAN 2, WHALE).
- Pressing the same key/pad again fades that side out; any key/pad on the
  side fades it back in. Boot is silent until the first trigger on each side.
  (DAW/MIDI channel 1 keeps the FM-1 split: low notes = chord, high = Solo A.)

## Sound

- Real recorded attack transients (CC0/public domain) layered over sustaining
  Karplus-Strong + oscillator drone voices — attacks match the sustain level.
- Multistage cubic saturation with per-timbre tone stacks, sag and an
  AC-coupled octave term; real CC0 cabinet impulse responses (6) convoluted
  per section at quarter rate.
- One shared FDN reverb tank with separate chord/solo sends (SIZE/DAMP/
  DIFFUSER), solo delay, room-air feedback that breathes over minutes, and
  generative drift: a held chord slowly evolves detune, tuning and voicing
  without ever changing its identity.
- **Audio in (IN 1/2):** line input through a cabinet IR (same 6 IRs),
  wah, modulated filter and vibrato bus, plus master sends — shimmer
  (octave-up feedback pitch shift), a granular reverb with the original
  SIZE/DENSITY/PITCH/SPREAD/DAMP grain controls (EXT page, bank 2 — the
  design the FM-1 couldn't afford CPU for), and reverse delay — plus a
  wrapper drone layer. All extra FX are depth-controlled (0 = bypass).
  A separate oversampled (2×) saturation section (EXT bank 3) adds four
  algorithms the FM-1 had no CPU for: TUBE (asymmetric multistage), FUZZ
  (soft-clip wall + octave-up), DIODE (asymmetric hard clip) and FOLD
  (wavefolder), each with DRIVE/TONE/MIX. A media IR loader (EXT bank 4)
  browses the host's media folders (SD/USB/plugin/browser, or drag-and-drop)
  and loads WAV captures (PCM/float, any sample rate) as a 1024-tap user IR
  for the input channel — trimmed, resampled and level-matched, selectable
  as "USER IR" in the Input IR slot.

Every preset and instrument is level-matched to its neighbours; the chord
section sits at the same loudness as the solo at equal knobs.

## Controls (house layout)

K1–K6: SOUND · CHORD · SOLO · FX · DRONE · EXT. Encoders 1–4 are the four
values on screen; A = chord timbre, B = solo instrument (SHIFT+B = Solo B),
DATA = staged structure. HOME shows the controls of the open page, RETURN
returns to PLAY. SHIFT+K1–K6 (or locked with SHIFT+RETURN) play scale notes
on Solo A. Pads are the chord side (see above); the keyboard is the two solos.
Everything is also a DAW-automatable parameter, reachable with FOCUS
(hold ENTER 0.6 s) and by touch.

## Build

Needs Zig 0.13.0 and the [Vibe FM SDK](https://github.com/Vibe-FM-SDK/vibe-fm-sdk):

```sh
sh tools/build.sh vibe-fmm-o        # in the SDK, or use build.ps1 here (Windows)
node tools/vibe-check.mjs build/vibe-fmm-o.wasm
```

`build.ps1` replicates `tools/build.sh` on Windows (set `ZIG`/`VIBE_SDK` if
needed). Drop `build/vibe-fmm-o.zip` on the VIBE FM VST window to install.
`vibe-check` PASSED (stage 1) at 48 kHz; renders verified at 44.1/48/96 kHz
with `wasmtest` (scripts in `tests/`).

## Layout

- `main.c` — Vibe shell: parameters, pages, events, two-flow audio glue.
- `engine/drone.c` — the FM-1 drone engine (runtime sample rate; second core
  stubbed to its inline fallback; `plat.h`/`fastmath.h` are shims).
- `fx.c` — audio-in chain + shimmer/granular/reverse-delay/drone layer.
- `solo2.c` — Solo B voices.
- `engine/*_data.h` — embedded CC0/public-domain samples and cabinet IRs
  (see the FM-1 project's `docs/SAMPLE_SOURCES.md` for provenance).

Roadmap: longer/higher-rate embedded attack and loop samples on Vibe's
extra CPU headroom, media-folder sample overrides, more Solo B presets.
