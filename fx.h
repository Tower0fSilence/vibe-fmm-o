/* FMM-O))) Vibe port: audio-in channel + extra FX (wrapper around the engine).
 * Input: level -> tone -> cabinet IR (quarter-rate convolution) dry/wet ->
 * wah -> modulated filter -> vibrato bus. Master sends: shimmer (octave-up
 * feedback pitch shift), granular reverb cloud, reverse delay. Plus a small
 * wrapper drone layer (fundamental + fifth) for the DRONE page.
 * All extra FX are depth-controlled: 0 = true bypass. Sends run at sr/4. */
#pragma once
typedef struct {
  float in_lvl, in_ir, in_slot;
  float wah_dep, wah_rate, mod_dep, mod_rate, vib_amt;
  float shim, gran, revdly;
  float g_size, g_dens_ms, g_pitch, g_spread, g_damp;   /* granular reverb (original FM-1 parameter set) */
  float sat_mode, sat_drive, sat_tone, sat_mix;         /* oversampled saturation section: 0 off 1 tube 2 fuzz 3 diode 4 fold */
  float drone_amt, fund_midi, sub_div;   /* sub_div 1 or 2 */
} fx_params_t;
#define FX_IR_MAX 1024
void fx_init(float sr);
/* control flow: publish a user IR (taps at sr/4, <= FX_IR_MAX); audio swaps double-buffered */
void fx_ir_publish(const float *taps, int len);
void fx_block(const float *inl, const float *inr, float *l, float *r, int frames, const fx_params_t *p);
