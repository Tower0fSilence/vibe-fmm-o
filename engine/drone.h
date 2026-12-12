/* SPDX-License-Identifier: MPL-2.0
 * FMM-O))): the drone engine, v2.
 *
 * Split keyboard, two sections, separate instrument palettes:
 *  - CHORD (left keys): the 12 keys select the FUNDAMENTAL (chromatic,
 *    E1 + key index). The chord STRUCTURE (voicing intervals, 36 in
 *    DRONE_NSTRUCT across doom/gagaku/jazz/prog palettes) stays the
 *    same; the ALGO knob cycles it immediately, OCT-/OCT+ shift the
 *    SOLO octave (stock FM-1 semantics). Every chord note
 *    follows the fundamental, so a
 *    left-key press moves the whole stack and nothing else changes.
 *    9 profile timbres from 3 families (electric guitar, electric bass
 *    guitar, pad), plus a permanent sine sub-bass oscillator tracking the
 *    fundamental at f/2 or f/4 (switchable). Sustains until changed;
 *    changes morph slowly per voice.
 *  - SOLO (right keys): a sustaining lead in one of 15 preset timbres
 *    (see docs/SOUND_PROFILES.md for the research behind each). It is a
 *    separate instrument with its own fixed pitch base (B3, MIDI 59):
 *        solo = 59 + key_index + 12*solo_oct        (solo_oct 0..2)
 *    Chord changes and chord structure never move it.
 * Both feed one shared amp (physical coupling only): drive -> soft clip -> sag -> clip -> cabinet IR
 * (mono FIR, switchable) -> 20 Hz highpass -> stereo tremolo -> room air.
 *
 * Generative chord evolution: a held chord is never static. Over minutes,
 * three incommensurate long LFOs (47/83/131 s) and slow random-walk drifts
 * move detune, brightness, drive and per-voice tuning; every ~18-50 s an
 * extension voice steps a semitone or two and glides there; and the room-air
 * feedback gain fades slowly in and out over the hold (triangle cycle of
 * fb_time seconds up, fb_time down; fb_time adjustable, 30 s minimum) —
 * feedback after some time, ebbing and swelling as in a real amp/room.
 * The chord identity never changes on its own: root and palette stay put
 * until the next key.
 */
#pragma once
#include <stdint.h>

#define DRONE_SR 44100.0f
#define DRONE_NFUND 12           /* fundamentals: E1 + 0..11 semitones */
#define DRONE_NSTRUCT 36         /* chord structures by genre, doom-usage order */
#define DRONE_LEFT_KEYS 12u        /* keys 0..11 fundamentals, 12..26 solo */
#define DRONE_NCAB 6
#define DRONE_CAB_TAPS 64u   /* 5.8 ms @11025 Hz (quarter-rate conv): first 64 taps of the IR, RMS-matched; halved from 128 for core headroom (128-tap job could miss its 8 ms deadline when both sections sound -> core 2 barred -> inline starvation crackle) */
#define DRONE_NCHORD_INST 11   /* 9 original (2 hidden: SUNN/SHO) + STONER + FUNERAL */
#define DRONE_NSOLO_INST 15
#define DRONE_GROWL_INST 4         /* index of GROWL in drone_solo_inst_name */
#define DRONE_SCREAM_INST 11       /* index of SCREAM in drone_solo_inst_name */
#define DRONE_FUZZDOOM_INST 8      /* index of FUZZ DOOM in drone_solo_inst_name */
#define DRONE_MDB_CLEAN_INST 14    /* index of MDB CLEAN in drone_solo_inst_name */

extern const char *const drone_fund_name[DRONE_NFUND];     /* E F F# ... */
extern const char *const drone_struct_name[DRONE_NSTRUCT];   /* 5 m 5 sus4 m9 ... */
extern const char *const drone_struct_cat[DRONE_NSTRUCT];
extern const char *const drone_cab_name[DRONE_NCAB];
extern const char *const drone_chord_inst_name[DRONE_NCHORD_INST];
extern const char *const drone_solo_inst_name[DRONE_NSOLO_INST];

typedef struct {
    float gain;        /* 0..1 amp drive */
    float detune;      /* 0..1 spread of detuned pairs, cents */
    float trem_rate;   /* 0..1 -> 0.02..0.8 Hz (very slow swell only) */
    float trem_depth;  /* 0..1 */
    float sub_vol;     /* 0..1 sub-bass oscillator level (0.5 = half, the default) */
    float rev_wet;     /* 0..0.4 chord granular reverb wet gain (0.12 = subtle, the default) */
    float solo_rev;    /* 0..0.4 solo granular reverb wet gain (separate level, same engine) */
    float gran_size;     /* grain length scale 0.3..2.5 (reverb page) */
    float gran_density;  /* grain spawn interval, samples 40..600 */
    float gran_pitch;    /* grain playback rate multiplier 0.9..1.1 */
    float gran_spread;   /* grain pan width 0..1 */
    float gran_damp;     /* wet lowpass coefficient 0.02..0.5 */
    float fb_time;     /* seconds for room feedback to fade fully in (and out), >= 30 */
    float solo_vol;    /* 0..1 solo voice level into the amp */
    float chord_vol;   /* 0..1 chord stack level (SELECT knob) */
    float fb_density;  /* 0..1 room feedback amount (K3 knob) */
    float dist;        /* 0..1 distortion drive after the gain stage (FX page) */
    float ch_pan;      /* chord pan, -0.5..0.5 (max 50% travel) */
    float so_pan;      /* solo pan, -0.5..0.5 */
    float dly_time;    /* solo delay time, seconds (0.03..0.44) */
    float dly_lvl;     /* solo delay wet level 0..1 */
} drone_params_t;

void drone_init(void);
void drone_params(const drone_params_t *p);
void drone_set_fundamental(int idx);      /* 0..DRONE_NFUND-1, wraps; structure unchanged */
void drone_set_structure(int idx);        /* 0..DRONE_NSTRUCT-1, wraps; fundamental unchanged */
void drone_set_solo_key(int idx);         /* right-key index 0..28 from the fixed base (note-on) */
void drone_solo_restore_key(int idx);     /* panel restore: retarget without touching held/duo state */
void drone_solo_note_on(int idx);         /* key press: hit attack or slide glide per mode, duophonic allocation */
void drone_solo_note_off(int idx);        /* key release: second voice releases / legato return / ring-out */
void drone_solo_note_off_abs(float midi); /* MIDI note-off by absolute pitch */
void drone_set_glide_mode(int on);        /* 0 = hit (re-attack per key), 1 = slide (legato glide, mono) */
void drone_set_duo(int on);               /* duophonic second voice on/off (hit mode) */
void drone_set_solo_oct(int oct);         /* 0..2, solo's own octave steps */
void drone_set_solo_abs(float midi);      /* MIDI: converted to a key index */
void drone_set_cab(int idx);              /* chord cabinet IR 0..DRONE_NCAB-1, crossfaded */
void drone_set_cab_solo(int idx);         /* solo cabinet IR 0..DRONE_NCAB-1, crossfaded */
void drone_set_chord_inst(int idx);       /* 0..DRONE_NCHORD_INST-1 */
void drone_set_solo_inst(int idx);        /* 0..DRONE_NSOLO_INST-1 */
void drone_set_chord_mute(int on);        /* same-key fade-out toggle (app-owned state) */
void drone_set_solo_mute(int on);
void drone_set_solo_params(const uint8_t ipar[7]);   /* per-instrument timbre panels (FX page) */
void drone_set_sub_div(int down_oct);     /* 1 = f/2, 2 = f/4 */
int drone_solo_oct(void);
int drone_solo_key(void);
float drone_solo_midi(void);              /* current solo target */
float drone_chord_root(void);             /* current fundamental (MIDI) */
float drone_hold_sec(void);               /* seconds the current chord has been held */
float drone_air_eff(void);                /* current effective air feedback gain 0..0.82 */
float drone_level(void);
/* render n stereo frames into interleaved float lr[2n], nominal range about -1..1 */
void drone_render(float *lr, uint32_t n);

void drone_set_sr(float sr);   /* Vibe port: host sample rate (FM-1 baked 44100) */
