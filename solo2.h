/* FMM-O))) Vibe port: SOLO B, the second solo instrument.
 * Independent of the engine's solo section: two voices (Karplus-Strong pluck
 * and/or detuned oscillator pair through a per-voice SVF), own preset list,
 * playable from MIDI channel 2, SHIFT+pads 12-15, and stored alongside.
 * Called from the audio flow only (plus fx-style init). */
#pragma once
#define S2_PRESETS 6
void s2_init(float sr);
void s2_note_on(int midi, float vel);
void s2_note_off(int midi);
int s2_toggle(int midi, float vel);   /* sounding -> stop it (0), silent -> start it (1) */
int s2_is_on(int midi);
int s2_mono_key(int midi, float vel); /* physical keyboard: one legato voice; same pitch again stops it (0) */
void s2_block(float *l, float *r, int frames, int inst, float vol, float pan);
