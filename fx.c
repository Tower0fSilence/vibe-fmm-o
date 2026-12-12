/* FMM-O))) Vibe port: audio-in + extra FX. See fx.h. No libc: vd_* only. */
#include "vibe.h"
#include "vibe_dsp.h"
#include "drone.h"
#include "cab_ir_data.h"
#include "fx.h"

static float SR;
static float clpf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
static float flushf_(float v) { return (v > -1e-15f && v < 1e-15f) ? 0.0f : v; }

/* ---- input tone + cabinet IR (quarter rate) ---- */
static float in_lp_l, in_lp_r, in_lp_c;
static float ir_tab[DRONE_NCAB][DRONE_CAB_TAPS];
static float ir_hist[FX_IR_MAX];
static int ir_wr, ir_ph;
static float ir_acc, ir_out, ir_sm;
/* user IR (media loader): double-buffered, published from control flow */
static float ir_user[2][FX_IR_MAX];
static int ir_user_len[2];
static volatile uint32_t ir_pub_req;
static volatile int ir_ready_sel;
static int ir_next_sel, ir_cur_sel = -1, ir_cur_len;
static uint32_t ir_act_req;
void fx_ir_publish(const float *taps, int len)
{
  int s = ir_next_sel;
  if (len < 0) len = 0;
  if (len > FX_IR_MAX) len = FX_IR_MAX;
  for (int i = 0; i < len; i++) ir_user[s][i] = taps[i];
  ir_user_len[s] = len;
  ir_ready_sel = s;
  VIBE_RELEASE();
  ir_pub_req++;
  ir_next_sel = 1 - s;
}

/* ---- wah + modulated filter (block-rate SVF coefficients) ---- */
static vd_svf wah_l, wah_r, mod_l, mod_r;
static vd_svf_c wah_c, mod_c;
static float wah_ph, mod_ph;

/* ---- vibrato bus (modulated delay, per channel) ---- */
#define VIB_N 2048
static float vib_buf[2][VIB_N];
static int vib_wr;
static float vib_ph;

/* ---- sends at quarter rate ---- */
static int q_ph;
static float q_acc;              /* decimation accumulator for sends */
#define SH_N 8192
static float sh_buf[SH_N];
static int sh_wr;
static float sh_rp, sh_rp2, sh_wet;
#define GR_N 16384
static float gr_buf[GR_N];
static int gr_wr;
typedef struct { float pos, rate, len, age, pan; } grain_t;
static grain_t gr[24];
static float gran_wet_l, gran_wet_r, gran_spawn_ctr;
#define RV_N 4096
static float rv_ring[RV_N * 2];
static float rv_buf[2][RV_N];
static int rv_wr, rv_pos, rv_active;
static float rv_wet;

/* ---- wrapper drone layer ---- */
static float dr_midi, dr_ph1, dr_ph2, dr_lfo, dr_gain;

static float ring_rd(const float *b, float pos, int n)
{
  int i = (int)pos;
  float fr = pos - (float)i;
  int i0 = i % n; if (i0 < 0) i0 += n;
  int i1 = i0 + 1 >= n ? 0 : i0 + 1;
  return b[i0] + (b[i1] - b[i0]) * fr;
}

void fx_init(float sr)
{
  SR = sr;
  in_lp_c = vd_coef(0.0000226f * 44100.0f / (sr > 0 ? sr : 44100.0f), sr); /* ~6.5 kHz tone LP */
  for (int c = 0; c < DRONE_NCAB; c++)
    for (int t = 0; t < DRONE_CAB_TAPS; t++)
      ir_tab[c][t] = (float)cab_ir_data[c][t] * (1.0f / 32768.0f);
  dr_midi = 28.0f;
}

static float qstep(float mono, const fx_params_t *p)
{
  /* shimmer: twin varispeed readers crossfaded around the write head */
  sh_buf[sh_wr] = flushf_(mono * 0.72f + sh_wet * 0.42f);
  sh_rp += 2.0f; if (sh_rp >= (float)SH_N) sh_rp -= (float)SH_N;
  sh_rp2 = sh_rp + 0.5f * (float)SH_N; if (sh_rp2 >= (float)SH_N) sh_rp2 -= (float)SH_N;
  float d1 = (float)sh_wr - sh_rp; while (d1 < 0) d1 += (float)SH_N; while (d1 >= (float)SH_N) d1 -= (float)SH_N;
  float g1 = d1 / (float)SH_N;                 /* 0 at write head, 1 just behind */
  float tri1 = g1 < 0.5f ? g1 * 2.0f : (1.0f - g1) * 2.0f;
  float tri2 = 1.0f - tri1;
  sh_wet = (ring_rd(sh_buf, sh_rp, SH_N) * tri1 + ring_rd(sh_buf, sh_rp2, SH_N) * tri2) * 0.9f;
  sh_wr = (sh_wr + 1) % SH_N;
  /* granular reverb (original design): grains spawn from the recent ring at
   * DENSITY intervals, length SIZE, playback PITCH (with octave/reverse
   * variants), pans within SPREAD, wet path damped by DAMP. Runs at sr/4. */
  gr_buf[gr_wr] = flushf_(mono * 0.85f + (gran_wet_l + gran_wet_r) * 0.12f);
  float gl = 0.0f, grr = 0.0f;
  float qsr = SR * 0.25f;
  float glen = p->g_size * qsr;
  if (glen < 64.0f) glen = 64.0f;
  float interval = p->g_dens_ms * 0.001f * qsr;
  if (interval < 1.0f) interval = 1.0f;
  gran_spawn_ctr -= 1.0f;
  if (gran_spawn_ctr <= 0.0f) {
    gran_spawn_ctr = interval;
    for (int i = 0; i < 24; i++) {
      grain_t *g = &gr[i];
      if (g->age >= g->len || g->len <= 0.0f) {
        g->pos = (float)gr_wr - (float)(vd_rand() % 8192); while (g->pos < 0) g->pos += (float)GR_N;
        float r = (float)(vd_rand() % 10);
        float mult = r < 2 ? 0.5f : r < 7 ? 1.0f : r < 9 ? 2.0f : -1.0f;
        g->rate = p->g_pitch * mult;
        g->len = glen * (0.7f + 0.6f * ((float)(vd_rand() % 1000) / 1000.0f));
        g->age = 0.0f;
        g->pan = (((float)(vd_rand() % 1000) / 1000.0f) * 2.0f - 1.0f) * p->g_spread;
        break;
      }
    }
  }
  for (int i = 0; i < 24; i++) {
    grain_t *g = &gr[i];
    if (g->len <= 0.0f || g->age >= g->len) continue;
    g->age += 1.0f;
    g->pos += g->rate;
    float env = vd_sin(0.5f * g->age / g->len);
    float s = ring_rd(gr_buf, g->pos, GR_N) * env * env;
    gl += s * (0.5f - 0.5f * g->pan);
    grr += s * (0.5f + 0.5f * g->pan);
  }
  gran_wet_l += (gl * 0.22f - gran_wet_l) * p->g_damp;
  gran_wet_r += (grr * 0.22f - gran_wet_r) * p->g_damp;
  gr_wr = (gr_wr + 1) % GR_N;
  /* reverse delay: alternate chunks played backwards into a ping buffer */
  rv_ring[rv_wr] = flushf_(mono * 0.8f + rv_wet * 0.30f);
  rv_wr = (rv_wr + 1) % (RV_N * 2);
  if (rv_wr == 0) {
    int src = rv_active;
    for (int i = 0; i < RV_N; i++) {
      int idx = rv_wr - 1 - i; while (idx < 0) idx += RV_N * 2;
      rv_buf[src][i] = rv_ring[idx];
    }
    rv_active = 1 - rv_active;
    rv_pos = 0;
  }
  float rvs = rv_buf[rv_active][rv_pos];
  float env = 1.0f;
  if (rv_pos < 256) env = (float)rv_pos / 256.0f;
  else if (rv_pos > RV_N - 256) env = (float)(RV_N - rv_pos) / 256.0f;
  rv_wet = rvs * env;
  rv_pos++; if (rv_pos >= RV_N) rv_pos = 0;
  (void)p;
  return mono;
}

/* ---- oversampled saturation section (2x cubic-up, waveshape, pair-average down) ---- */
typedef struct { float h0, h1, h2, h3, dd0, dd1, lp1, lpo, lpd, t1, t2; int fade, mode_prev; } satst_t;
static satst_t satst[2];
static float sat_shape(satst_t *s, float x, const fx_params_t *p, float g)
{
  int mode = (int)(p->sat_mode + 0.5f);
  float y = x;
  if (mode == 1) {           /* TUBE: asymmetric multistage, even-order warmth */
    float bias = 0.22f * p->sat_drive;
    y = vd_tanh(x * g * 0.42f + bias);
    s->lp1 += (y - s->lp1) * 0.18f;                    /* inter-stage tone (at 2x rate) */
    y = vd_tanh(s->lp1 * 1.7f - bias * 0.5f) * 0.82f;
  } else if (mode == 2) {    /* FUZZ: soft-clip wall + AC-coupled octave-up (FZ-2 mechanism) */
    float hp = x - (s->lpo += (x - s->lpo) * 0.012f);
    float base = vd_tanh(x * g * 0.38f);
    float oct = vd_tanh(hp * g * 0.30f);
    oct = oct < 0 ? -oct : oct;
    y = base * 0.72f + oct * 0.34f;
  } else if (mode == 3) {    /* DIODE: asymmetric hard clip (LED-style) + cap smoothing */
    float c = x * g;
    float cl = c > 0.55f ? 0.55f : c < -0.30f ? -0.30f : c;
    s->lpd += (cl - s->lpd) * 0.35f;
    y = s->lpd * 1.2f;
  } else if (mode == 4) {    /* FOLD: bounded wavefolder */
    y = x * g * 0.30f;
    for (int k = 0; k < 3; k++) {
      if (y > 1.0f) y = 2.0f - y;
      else if (y < -1.0f) y = -2.0f - y;
    }
    y *= 0.7f;
  }
  return flushf_(y);
}
static float sat_push(satst_t *s, float x, const fx_params_t *p)
{
  float mix = p->sat_mix;
  if (mix < 0.001f || p->sat_mode < 0.5f) return x;
  float g = 1.0f + 38.0f * p->sat_drive * p->sat_drive;
  float dryd = s->dd1; s->dd1 = s->dd0; s->dd0 = x;    /* dry delayed to match wet path latency */
  float s0 = s->h0, s1 = s->h1, s2 = s->h2, s3 = s->h3;
  s->h3 = s2; s->h2 = s1; s->h1 = s0; s->h0 = x;
  /* Catmull-Rom midpoint between s2 and s1 (points s3,s2,s1,s0) */
  float odd = 0.5f * (2.0f * s2 + (-s3 + s1) * 0.5f + (2.0f * s3 - 5.0f * s2 + 4.0f * s1 - s0) * 0.25f
               + (-s3 + 3.0f * s2 - 3.0f * s1 + s0) * 0.125f);
  float w0 = sat_shape(s, s2, p, g);
  float w1 = sat_shape(s, odd, p, g);
  float wet = (w0 + w1) * 0.5f;
  if ((int)(p->sat_mode + 0.5f) != s->mode_prev) { s->mode_prev = (int)(p->sat_mode + 0.5f); s->fade = 240; }
  if (s->fade > 0) { wet *= 0.35f + 0.65f * (1.0f - (float)s->fade / 240.0f); s->fade--; }   /* mask algorithm-switch transient */
  float fc = 700.0f * vd_exp2(p->sat_tone * 4.0f);
  float tc = vd_coef(0.159f / fc, SR);
  s->t1 += (wet - s->t1) * tc;
  s->t2 += (s->t1 - s->t2) * tc;
  return dryd * (1.0f - mix) + s->t2 * mix;
}

void fx_block(const float *inl, const float *inr, float *l, float *r, int frames, const fx_params_t *p)
{
  float in_lvl = p->in_lvl, in_ir = p->in_ir;
  int slot = (int)(p->in_slot + 0.5f); if (slot < 0) slot = 0; if (slot > 6) slot = 6;
  {
    uint32_t rq = ir_pub_req;
    if (rq != ir_act_req) {
      VIBE_ACQUIRE();
      ir_cur_sel = ir_ready_sel;
      ir_cur_len = ir_cur_sel >= 0 ? ir_user_len[ir_cur_sel] : 0;
      ir_act_req = rq;
    }
  }
  float wdepth = p->wah_dep > 0.001f ? 1.0f : 0.0f;
  /* block-rate coefficients */
  float wf = 700.0f * vd_exp2((vd_sin(wah_ph) * 0.5f + 0.5f) * 2.0f - 1.0f); /* 350..1400 Hz sweep */
  if (p->wah_dep > 0.001f) vd_svf_set(&wah_c, wf, 4.0f, SR);
  float mf = 900.0f * vd_exp2((vd_sin(mod_ph) * 0.5f + 0.5f) * 2.2f - 1.1f);
  if (p->mod_dep > 0.001f) vd_svf_set(&mod_c, mf, 0.9f, SR);
  float shim_g = p->shim, gran_g = p->gran * 0.8f, rev_g = p->revdly;
  float dr_g = p->drone_amt * 0.16f;
  float vib_base = 620.0f, vib_depth = p->vib_amt * 26.0f;
  float target_midi = p->fund_midi - 12.0f * p->sub_div;
  for (int i = 0; i < frames; i++) {
    float il = inl ? inl[i] : 0.0f;
    float ir = inr ? inr[i] : il;
    in_lp_l += (il - in_lp_l) * in_lp_c;
    in_lp_r += (ir - in_lp_r) * in_lp_c;
    il = in_lp_l; ir = in_lp_r;
    /* IR: box-decimate mono input, convolve 64 taps, hold + smooth */
    ir_acc += (il + ir) * 0.5f;
    if (++ir_ph >= 4) {
      ir_ph = 0;
      ir_hist[ir_wr] = ir_acc * 0.25f;
      ir_acc = 0.0f;
      float acc = 0.0f;
      if (slot == 6 && ir_cur_sel >= 0 && ir_cur_len > 0) {
        const float *ut = ir_user[ir_cur_sel];
        for (int t = 0; t < ir_cur_len; t++) acc += ir_hist[(ir_wr - t) & (FX_IR_MAX - 1)] * ut[t];
      } else {
        int es = slot > 5 ? 0 : slot;
        for (int t = 0; t < DRONE_CAB_TAPS; t++) {
          int idx = ir_wr - t; while (idx < 0) idx += FX_IR_MAX;
          acc += ir_hist[idx] * ir_tab[es][t];
        }
      }
      ir_out = acc * 2.2f;
      ir_wr = (ir_wr + 1) & (FX_IR_MAX - 1);
    }
    ir_sm += (ir_out - ir_sm) * 0.22f;
    float yl = il * (1.0f - in_ir * 0.55f) + ir_sm * in_ir;
    float yr = ir * (1.0f - in_ir * 0.55f) + ir_sm * in_ir;
    /* wah (bandpass blend) */
    if (wdepth > 0.0f) {
      float bl = vd_svf_tick(&wah_l, &wah_c, yl).bp * 1.6f;
      float br = vd_svf_tick(&wah_r, &wah_c, yr).bp * 1.6f;
      float m = p->wah_dep;
      yl += (bl - yl) * m; yr += (br - yr) * m;
    }
    /* modulated lowpass blend */
    if (p->mod_dep > 0.001f) {
      float ml = vd_svf_tick(&mod_l, &mod_c, yl).lp;
      float mr = vd_svf_tick(&mod_r, &mod_c, yr).lp;
      yl += (ml - yl) * p->mod_dep * 0.85f;
      yr += (mr - yr) * p->mod_dep * 0.85f;
    }
    /* vibrato bus */
    vib_buf[0][vib_wr] = yl; vib_buf[1][vib_wr] = yr;
    if (p->vib_amt > 0.001f) {
      float off = vib_base + vd_sin(vib_ph) * vib_depth;
      float pl = (float)vib_wr - off; while (pl < 0) pl += (float)VIB_N;
      float pr = pl;
      yl += (ring_rd(vib_buf[0], pl, VIB_N) - yl) * p->vib_amt;
      yr += (ring_rd(vib_buf[1], pr, VIB_N) - yr) * p->vib_amt;
    }
    vib_wr = (vib_wr + 1) % VIB_N;
    vib_ph += 5.2f / SR; if (vib_ph >= 1.0f) vib_ph -= 1.0f;
    wah_ph += p->wah_rate / SR; if (wah_ph >= 1.0f) wah_ph -= 1.0f;
    mod_ph += p->mod_rate / SR; if (mod_ph >= 1.0f) mod_ph -= 1.0f;
    l[i] += yl * in_lvl * 1.15f;
    r[i] += yr * in_lvl * 1.15f;
    /* sends tap: post-input master mono, quarter rate */
    q_acc += (l[i] + r[i]) * 0.25f;
    if (++q_ph >= 4) { q_ph = 0; qstep(q_acc, p); q_acc = 0.0f; }
    l[i] += sh_wet * shim_g * 0.5f + rv_wet * rev_g * 0.6f + gran_wet_l * gran_g;
    r[i] += sh_wet * shim_g * 0.5f + rv_wet * rev_g * 0.6f + gran_wet_r * gran_g;
    /* wrapper drone layer */
    if (dr_g > 0.0005f) {
      dr_midi += (target_midi - dr_midi) * 0.0004f;
      float f1 = vd_mtof(dr_midi);
      dr_ph1 += f1 / SR; if (dr_ph1 >= 1.0f) dr_ph1 -= 1.0f;
      dr_ph2 += vd_mtof(dr_midi + 7.0f) / SR; if (dr_ph2 >= 1.0f) dr_ph2 -= 1.0f;
      dr_lfo += 0.08f / SR; if (dr_lfo >= 1.0f) dr_lfo -= 1.0f;
      float trem = 0.75f + 0.25f * vd_sin(dr_lfo);
      float d = (vd_sin(dr_ph1) * 0.75f + vd_sin(dr_ph2) * 0.30f) * trem;
      dr_gain += (dr_g - dr_gain) * 0.002f;
      l[i] += d * dr_gain; r[i] += d * dr_gain;
    } else {
      dr_gain += (0.0f - dr_gain) * 0.002f;
      if (dr_gain > 0.00001f) { l[i] += vd_sin(dr_ph1) * dr_gain; r[i] += vd_sin(dr_ph1) * dr_gain; }
    }
  }
  if (p->sat_mix > 0.001f && p->sat_mode > 0.5f) {
    for (int i = 0; i < frames; i++) {
      l[i] = sat_push(&satst[0], l[i], p);
      r[i] = sat_push(&satst[1], r[i], p);
    }
  }
}
