/* FMM-O))) Vibe port: SOLO B. See solo2.h. vd_* only, no libc. */
#include "vibe.h"
#include "vibe_dsp.h"
#include "solo2.h"

static float SR = 48000.0f;
typedef struct {
  int wave;          /* 0 saw 1 square 2 sine(+harmonics) 3 tri-ish sine+saw */
  float lp_hz, q;
  float drive;       /* soft-clip amount before the filter (0 = clean) */
  float det_cents;
  float atk, rel;
  float glide_t;     /* legato portamento seconds */
  int ks;            /* 1 = KS pluck body under the oscillators */
  float ks_damp, ks_mix;
  float breath;      /* bow/reed noise amount */
  float vib_cents, vib_hz;
} s2prof_t;
static const s2prof_t PROF[S2_PRESETS] = {
  /* BOW BASS */   { 0, 900.0f, 0.7f, 0.0f, 6.0f, 0.35f, 1.2f, 0.06f, 0, 0.996f, 0.0f, 0.10f, 4.0f, 4.5f },
  /* REED */       { 1, 2400.0f, 2.0f, 0.4f, 9.0f, 0.08f, 0.6f, 0.03f, 0, 0.996f, 0.0f, 0.03f, 6.0f, 5.0f },
  /* FUZZ LEAD */  { 0, 3200.0f, 0.8f, 3.2f, 12.0f, 0.02f, 0.8f, 0.02f, 1, 0.998f, 0.55f, 0.0f, 0.0f, 5.0f },
  /* PLUCK */      { 0, 4600.0f, 0.7f, 0.0f, 4.0f, 0.01f, 2.5f, 0.01f, 1, 0.9965f, 0.85f, 0.0f, 0.0f, 5.0f },
  /* ORGAN 2 */    { 2, 6000.0f, 0.7f, 0.0f, 3.0f, 0.03f, 0.5f, 0.01f, 0, 0.996f, 0.0f, 0.0f, 0.0f, 5.0f },
  /* WHALE */      { 3, 1800.0f, 0.9f, 0.15f, 2.0f, 0.5f, 1.8f, 0.45f, 0, 0.996f, 0.0f, 0.02f, 28.0f, 0.9f },
};
#define S2_KS_N 1024
typedef struct {
  int midi, on;
  float cur_midi, vel;
  float ph1, ph2, vib_ph;
  vd_env env;
  vd_svf f;
  float ks[S2_KS_N];
  float ks_wr;
  unsigned age;
} s2voice_t;
static s2voice_t V2[2];
static unsigned s2_age;
static vd_noise nz = { 0x2545F491u };
static float flush_(float v) { return (v > -1e-14f && v < 1e-14f) ? 0.0f : v; }

void s2_init(float sr)
{
  SR = sr > 0 ? sr : 48000.0f;
  for (int i = 0; i < 2; i++) { V2[i].midi = -1; V2[i].cur_midi = 59.0f; }
}
static void ks_burst(s2voice_t *v, float midi)
{
  float per = SR / vd_mtof(midi);
  if (per < 2.0f) per = 2.0f;
  if (per > (float)S2_KS_N - 2.0f) per = (float)S2_KS_N - 2.0f;
  for (int i = 0; i < S2_KS_N; i++) {
    float env = i < (int)per ? 1.0f - 0.6f * ((float)i / per) : 0.25f;
    v->ks[i] = vd_noise_next(&nz) * env * 0.8f;
  }
  v->ks_wr = 0.0f;
}
void s2_note_on(int midi, float vel)
{
  if (midi < 0) midi = 0; if (midi > 127) midi = 127;
  s2voice_t *v = 0;
  for (int i = 0; i < 2; i++) if (V2[i].midi == midi && V2[i].on) { v = &V2[i]; break; }
  if (!v) {
    for (int i = 0; i < 2; i++) if (!V2[i].on || V2[i].env.stage == 0) { v = &V2[i]; break; }
    if (!v) {
      v = &V2[0];
      for (int i = 1; i < 2; i++) if (V2[i].age < v->age) v = &V2[i];
    }
  }
  int fresh = v->midi != midi;
  v->midi = midi; v->on = 1; v->vel = vel > 0.01f ? vel : 0.8f; v->age = ++s2_age;
  if (fresh) v->cur_midi = (float)midi;
  /* envelope times come from the live preset at block time; here just gate */
  vd_env_gate(&v->env, 1);
  /* KS burst uses preset 0 times until block sets real ones; refill now */
  ks_burst(v, (float)midi);
}
int s2_is_on(int midi)
{
  for (int i = 0; i < 2; i++) if (V2[i].midi == midi && V2[i].on) return 1;
  return 0;
}
int s2_toggle(int midi, float vel)
{
  if (s2_is_on(midi)) { s2_note_off(midi); return 0; }
  s2_note_on(midi, vel);
  return 1;
}
int s2_mono_key(int midi, float vel)
{
  s2voice_t *v = &V2[0];
  if (v->on && v->midi == midi && v->env.stage != 3) {   /* same pitch sounding: stop */
    s2_note_off(midi);
    return 0;
  }
  if (V2[1].on) s2_note_off(V2[1].midi);                  /* mono: the other voice gives way */
  int fresh = !v->on || v->env.stage == 0 || v->env.stage == 3 || v->midi != midi;
  int retrigger = !v->on || v->env.stage == 0 || v->env.stage == 3;
  v->midi = midi; v->on = 1; v->vel = vel > 0.01f ? vel : 0.8f; v->age = ++s2_age;
  if (retrigger) v->cur_midi = (float)midi;               /* fresh attack snaps; glide keeps cur_midi */
  vd_env_gate(&v->env, 1);
  if (fresh) ks_burst(v, (float)midi);
  return 1;
}
void s2_note_off(int midi)
{
  for (int i = 0; i < 2; i++)
    if (V2[i].midi == midi && V2[i].on) { V2[i].on = 0; vd_env_gate(&V2[i].env, 0); }
}
void s2_block(float *l, float *r, int frames, int inst, float vol, float pan)
{
  if (vol <= 0.0005f) return;
  if (inst < 0) inst = 0; if (inst >= S2_PRESETS) inst = S2_PRESETS - 1;
  const s2prof_t *p = &PROF[inst];
  vd_svf_c fc;
  vd_svf_set(&fc, p->lp_hz, p->q, SR);
  float glide_c = vd_coef(p->glide_t, SR);
  float gl = 1.0f - 0.5f * pan, grr = 1.0f + 0.5f * pan;
  float g = vol * 0.42f;
  for (int i = 0; i < 2; i++) {
    s2voice_t *v = &V2[i];
    vd_env_set(&v->env, p->atk, 0.25f, 1.0f, p->rel, SR);
  }
  for (int n = 0; n < frames; n++) {
    float mix = 0.0f;
    for (int i = 0; i < 2; i++) {
      s2voice_t *v = &V2[i];
      if (v->env.stage == 0 && !v->on) continue;
      float env = vd_env_next(&v->env);
      v->cur_midi += ((float)v->midi - v->cur_midi) * glide_c;
      float vib_semi = 0.0f;
      if (p->vib_cents > 0.0f) {
        v->vib_ph += p->vib_hz / SR; if (v->vib_ph >= 1.0f) v->vib_ph -= 1.0f;
        vib_semi = vd_sin(v->vib_ph) * p->vib_cents * env / 100.0f;
      }
      float m1 = v->cur_midi - p->det_cents * 0.01f + vib_semi;
      float m2 = v->cur_midi + p->det_cents * 0.01f + vib_semi;
      float f1 = vd_mtof(m1), f2 = vd_mtof(m2);
      float dt1 = f1 / SR, dt2 = f2 / SR;
      v->ph1 += dt1; if (v->ph1 >= 1.0f) v->ph1 -= 1.0f;
      v->ph2 += dt2; if (v->ph2 >= 1.0f) v->ph2 -= 1.0f;
      float s = 0.0f;
      if (p->wave == 0) s = 0.5f * (vd_saw(v->ph1, dt1) + vd_saw(v->ph2, dt2));
      else if (p->wave == 1) s = 0.5f * (vd_square(v->ph1, dt1) + vd_square(v->ph2, dt2));
      else if (p->wave == 2) {
        s = vd_sin(v->ph1) * 0.62f + vd_sin(v->ph1 * 2.0f >= 1.0f ? v->ph1 * 2.0f - 1.0f : v->ph1 * 2.0f) * 0.24f
          + vd_sin(v->ph2) * 0.30f;
        float p3 = v->ph1 * 3.0f; p3 -= (int)p3;
        s += vd_sin(p3) * 0.12f;
      } else {
        s = vd_sin(v->ph1 + vib_semi * 0.0f) * 0.8f + vd_saw(v->ph2, dt2) * 0.22f;
      }
      if (p->ks) {
        float per = f1 > 20.0f ? SR / f1 : 512.0f;
        if (per > (float)S2_KS_N - 2.0f) per = (float)S2_KS_N - 2.0f;
        float rp = v->ks_wr - per; while (rp < 0) rp += (float)S2_KS_N;
        int i0 = (int)rp; float fr = rp - (float)i0;
        float s0 = v->ks[i0], s1 = v->ks[i0 + 1 >= S2_KS_N ? 0 : i0 + 1];
        float kss = s0 + (s1 - s0) * fr;
        v->ks[(int)v->ks_wr] = flush_(p->ks_damp * 0.5f * (s0 + s1));
        v->ks_wr += 1.0f; if (v->ks_wr >= (float)S2_KS_N) v->ks_wr -= (float)S2_KS_N;
        s = s * (1.0f - p->ks_mix) + kss * p->ks_mix * 1.4f;
      }
      if (p->breath > 0.0f) s += vd_noise_next(&nz) * p->breath * env;
      if (p->drive > 0.0f) s = vd_tanh(s * p->drive) * (0.55f + 0.45f / p->drive);
      s = vd_svf_tick(&v->f, &fc, s).lp;
      mix += s * env * v->vel;
    }
    l[n] += mix * g * gl;
    r[n] += mix * g * grr;
  }
}
