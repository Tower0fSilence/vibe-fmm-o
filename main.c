/* FMM-O))) for Vibe FM (MPL-2.0 family): the FM-1 drone/doom instrument ported
 * native. Engine (engine/drone.c) unchanged in spirit; this file is the Vibe
 * shell: parameters, pages, events, two-flow audio glue, audio-in + extra FX.
 *
 * Layout: the chord lives on the pads (0-11 fundamentals, 12 engage /
 * 13 subdiv / 14 cabinet / 15 mute); the keyboard splits into two solo
 * sections (left 12 keys = Solo A, right 13 = Solo B). Same key/pad again
 * fades that side out; a staged structure engages on the next chord pad.
 * Boot is silent until the first key/pad on each side. DAW/MIDI ch1 keeps
 * the FM-1 split (low = chord, high = Solo A); MIDI ch2 = Solo B.
 * SHIFT+K1-K6 (or locked) play scale degrees on Solo A. */
#include "vibe.h"
#include "vibe_dsp.h"
#include "vibe_gfx.h"
#include "drone.h"
#include "fx.h"
#include "solo2.h"
#include <stddef.h>
void *memcpy(void *d, const void *s, size_t n);
int memcmp(const void *a, const void *b, size_t n);

VIBE_PARALLEL_AUDIO

static float SR;
static float clpf_(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
static void scat(char *d, const char *s) { while (*s) *d++ = *s++; *d = 0; }
static void scat2(char *d, const char *s) { while (*d) d++; scat(d, s); }

/* ------------------------------------------------------------------ params */
enum {
  P_MASTER, P_CHVOL, P_SOVOL, P_GAIN, P_DIST,
  P_DETUNE, P_TREMR, P_TREMD, P_SUBVOL, P_SUBDIV,
  P_REVCH, P_REVSO, P_DLYT, P_DLYL,
  P_FBDEN, P_FBTIME, P_CHPAN, P_SOPAN,
  P_CHINST, P_SOINST, P_STRUCT, P_FUND, P_CABCH, P_CABSO, P_GLIDE, P_DUO, P_SOLOCT,
  P_FBSIZE, P_REVDAMP, P_REVDIFF,
  P_INLVL, P_INIR, P_INSLOT,
  P_WAHDEP, P_WAHRATE, P_MODDEP, P_MODRATE, P_VIBAMT,
  P_SHIM, P_GRAN, P_REVDLY, P_DRONEAMT,
  P_S2INST, P_S2VOL, P_S2PAN,
  P_GSIZE, P_GPITCH, P_GSPREAD, P_GDENS, P_GDAMP,
  P_SATMODE, P_SATDRIVE, P_SATTONE, P_SATMIX,
  P_IRGAIN,
  P_COUNT
};
static const char *const SUBDIV_CH[] = { "F/2", "F/4" };
static const char *const ONOFF_CH[] = { "OFF", "ON" };
static const char *const GLIDE_CH[] = { "HIT", "SLIDE" };
static const char *const OCT_CH[] = { "+0", "+1", "+2" };
static const char *const S2_CH[] = { "BOW BASS", "REED", "FUZZ LEAD", "PLUCK", "ORGAN 2", "WHALE" };
static const char *const SAT_CH[] = { "OFF", "TUBE", "FUZZ", "DIODE", "FOLD" };
static const char *const INSLOT_CH[] = { "COOKIE MONSTER", "OCTOBER 32TH", "KITTEN SLAYER", "KAIJU TAMER", "WORLD COLLIDER", "BIG BUBBA", "USER IR" };
static const vibe_param PARAMS[P_COUNT] = {
  { "master", "Master", 0.0f, 1.0f, 0.85f, "", 0, 0 },
  { "chord_vol", "Chord Vol", 0.0f, 1.0f, 1.0f, "", 0, 0 },
  { "solo_vol", "Solo Vol", 0.0f, 1.0f, 0.756f, "", 0, 0 },
  { "gain", "Amp Gain", 0.0f, 1.0f, 0.693f, "", 0, 0 },
  { "dist", "Saturation", 0.0f, 1.0f, 0.693f, "", 0, 0 },
  { "detune", "Detune", 0.0f, 1.0f, 0.354f, "", 0, 0 },
  { "trem_rate", "Trem Rate", 0.0f, 1.0f, 0.299f, "", 0, 0 },
  { "trem_depth", "Trem Depth", 0.0f, 1.0f, 0.10f, "", 0, 0 },
  { "sub_vol", "Sub Level", 0.0f, 1.0f, 0.504f, "", 0, 0 },
  { "sub_div", "Sub Division", 1.0f, 2.0f, 1.0f, "", 2, SUBDIV_CH },
  { "rev_chord", "Chord Reverb", 0.0f, 0.4f, 0.12f, "", 0, 0 },
  { "rev_solo", "Solo Reverb", 0.0f, 0.4f, 0.12f, "", 0, 0 },
  { "dly_time", "Delay Time", 0.03f, 0.44f, 0.127f, "s", 0, 0 },
  { "dly_lvl", "Delay Level", 0.0f, 0.9f, 0.283f, "", 0, 0 },
  { "fb_density", "Air Density", 0.0f, 1.0f, 1.0f, "", 0, 0 },
  { "fb_time", "Feedback Fade", 30.0f, 480.0f, 120.0f, "s", 0, 0 },
  { "ch_pan", "Chord Pan", -0.5f, 0.5f, 0.0f, "", 0, 0 },
  { "so_pan", "Solo Pan", -0.5f, 0.5f, 0.0f, "", 0, 0 },
  { "chord_inst", "Chord Timbre", 0.0f, 10.0f, 0.0f, "", 11, drone_chord_inst_name },
  { "solo_inst", "Solo Instrument", 0.0f, 14.0f, 0.0f, "", 15, drone_solo_inst_name },
  { "structure", "Structure", 0.0f, 35.0f, 0.0f, "", 36, drone_struct_name },
  { "fundamental", "Fundamental", 0.0f, 11.0f, 0.0f, "", 12, drone_fund_name },
  { "cab_chord", "Chord Cabinet", 0.0f, 5.0f, 0.0f, "", 6, drone_cab_name },
  { "cab_solo", "Solo Cabinet", 0.0f, 5.0f, 0.0f, "", 6, drone_cab_name },
  { "glide", "Solo Glide", 0.0f, 1.0f, 0.0f, "", 2, GLIDE_CH },
  { "duo", "Duophonic", 0.0f, 1.0f, 1.0f, "", 2, ONOFF_CH },
  { "solo_oct", "Solo Octave", 0.0f, 2.0f, 0.0f, "", 3, OCT_CH },
  { "rev_size", "Reverb Size", 0.55f, 0.85f, 0.67f, "", 0, 0 },
  { "rev_damp", "Reverb Damp", 0.02f, 0.5f, 0.179f, "", 0, 0 },
  { "rev_diff", "Reverb Diffuser", 0.0f, 1.0f, 0.85f, "", 0, 0 },
  { "in_level", "Input Level", 0.0f, 1.0f, 0.0f, "", 0, 0 },
  { "in_ir", "Input Cabinet", 0.0f, 1.0f, 0.6f, "", 0, 0 },
  { "in_slot", "Input IR", 0.0f, 6.0f, 0.0f, "", 7, INSLOT_CH },
  { "wah_depth", "Wah Depth", 0.0f, 1.0f, 0.0f, "", 0, 0 },
  { "wah_rate", "Wah Rate", 0.05f, 8.0f, 0.8f, "Hz", 0, 0 },
  { "mod_depth", "Mod Filter", 0.0f, 1.0f, 0.0f, "", 0, 0 },
  { "mod_rate", "Mod Rate", 0.02f, 4.0f, 0.3f, "Hz", 0, 0 },
  { "vib_amt", "Vibrato", 0.0f, 1.0f, 0.0f, "", 0, 0 },
  { "shimmer", "Shimmer", 0.0f, 1.0f, 0.0f, "", 0, 0 },
  { "granular", "Granular Rev", 0.0f, 1.0f, 0.0f, "", 0, 0 },
  { "rev_delay", "Reverse Delay", 0.0f, 1.0f, 0.0f, "", 0, 0 },
  { "drone_amt", "Drone Layer", 0.0f, 1.0f, 0.0f, "", 0, 0 },
  { "solo2_inst", "Solo B Timbre", 0.0f, 5.0f, 2.0f, "", 6, S2_CH },
  { "solo2_vol", "Solo B Vol", 0.0f, 1.0f, 0.85f, "", 0, 0 },
  { "solo2_pan", "Solo B Pan", -0.5f, 0.5f, 0.0f, "", 0, 0 },
  { "gran_size", "Gran Size", 0.02f, 0.4f, 0.12f, "s", 0, 0 },
  { "gran_pitch", "Gran Pitch", 0.5f, 2.0f, 1.0f, "", 0, 0 },
  { "gran_spread", "Gran Spread", 0.0f, 1.0f, 0.8f, "", 0, 0 },
  { "gran_density", "Gran Density", 2.0f, 40.0f, 12.0f, "ms", 0, 0 },
  { "gran_damp", "Gran Damp", 0.02f, 0.5f, 0.18f, "", 0, 0 },
  { "sat_mode", "Sat Algorithm", 0.0f, 4.0f, 0.0f, "", 5, SAT_CH },
  { "sat_drive", "Sat Drive", 0.0f, 1.0f, 0.45f, "", 0, 0 },
  { "sat_tone", "Sat Tone", 0.0f, 1.0f, 0.55f, "", 0, 0 },
  { "sat_mix", "Sat Mix", 0.0f, 1.0f, 0.0f, "", 0, 0 },
  { "ir_gain", "User IR Gain", 0.0f, 2.0f, 1.0f, "", 0, 0 },
};
static const char *const GROUPS[P_COUNT] = {
  "OUTPUT", "OUTPUT", "OUTPUT", "AMP", "AMP",
  "DRONE", "DRONE", "DRONE", "CHORD", "CHORD",
  "REVERB", "REVERB", "DELAY", "DELAY",
  "DRONE", "DRONE", "OUTPUT", "OUTPUT",
  "CHORD", "SOLO", "STRUCTURE", "CHORD", "CHORD", "SOLO", "SOLO", "SOLO", "SOLO",
  "REVERB", "REVERB", "REVERB",
  "INPUT", "INPUT", "INPUT",
  "FX", "FX", "FX", "FX", "FX",
  "FX", "FX", "FX", "DRONE",
  "SOLO", "SOLO", "OUTPUT",
  "FX", "FX", "FX", "FX", "FX",
  "FX", "FX", "FX", "FX",
  "INPUT",
};

/* ------------------------------------------------------------- control side */
static int page, help_on, shift_c, k_lock, k_held[6];
static int bank_[8];
static int ipar_bank;
static uint8_t ipar_b[DRONE_NSOLO_INST][7];
static float ipar_f[DRONE_NSOLO_INST][7];
static volatile uint32_t ipar_req;          /* control writes, audio reads */
static int save_dirty, in_req_done;
static uint64_t last_save_fr;
static float in_prev = 0.5f, dly_prev = 0.283f;
static vibe_scale_info sc_info;
/* display mirrors (audio state is authoritative; these only feed LEDs/text) */
static int fund_c, struct_c, applied_c = -1, chmut_c = 1, somut_c = 1, last_solo_midi = -1, pad_held[16];
static int akey_c = -1, bkey_c = -1, bmut_c;

static float pget(int p) { return vibe_param_get(p); }
static void pset(int p, float v)
{
  const vibe_param *d = &PARAMS[p];
  vibe_param_set(p, clpf_(v, d->min, d->max));
  save_dirty = 1;
}
static void adj(int p, float detents)
{
  const vibe_param *d = &PARAMS[p];
  pset(p, pget(p) + detents * (d->max - d->min) / 100.0f);
}
static void adj_choice(int p, int steps)
{
  const vibe_param *d = &PARAMS[p];
  int cur = (int)(pget(p) + 0.5f), n = d->steps > 0 ? d->steps : 0;
  if (n <= 0) return;
  int v = cur + steps; if (v < 0) v = 0; if (v > n - 1) v = n - 1;
  pset(p, (float)v);
}
static int chord_hidden(int i) { return i == 3 || i == 5; }
static int solo_hidden(int i) { return i == 1 || i == 4 || i == 5; }
static int steps_abs(int d) { return d < 0 ? -d : d; }
static int cycle_skip(int cur, int steps, int n, int which)
{
  int dir = steps < 0 ? -1 : 1, cnt = steps_abs(steps), i = cur;
  if (cnt > 64) cnt = 64;
  while (i >= 0 && i < n && (which ? solo_hidden(i) : chord_hidden(i))) i = (i + 1) % n;
  while (cnt-- > 0) { do { i += dir; i %= n; if (i < 0) i += n; } while (which ? solo_hidden(i) : chord_hidden(i)); }
  return i;
}
static int det_steps(float d)
{
  int n = d > 0 ? (int)(d + 0.5f) : (int)(d - 0.5f);
  return n == 0 && d != 0.0f ? (d > 0 ? 1 : -1) : n;
}
static void tog(int p, float offv, float onv)
{
  float mid = (offv + onv) * 0.5f;
  pset(p, pget(p) > mid ? offv : onv);
}
static void ipar_touch(void) { VIBE_RELEASE(); ipar_req++; }

/* note/command queue to the audio flow (one writer: events; one reader: audio) */
enum { Q_NOTEON = 1, Q_NOTEOFF, Q_PADON, Q_PADOFF, Q_ENGAGE, Q_ALLMUTE, Q_SOMUTE, Q_S2ON, Q_S2OFF, Q_S2KEY, Q_KEYON, Q_CHMUTE };
static const int PAD_SOLO[4] = { 0, 4, 7, 12 };
typedef struct { uint8_t type, id; float val; } qev_t;
#define QN 64
static qev_t qq[QN];
static volatile uint32_t qw_, qr_;
static void queue_ev(int type, int id, float val)
{
  uint32_t w = qw_;
  if (w - qr_ >= QN) return;
  qq[w % QN].type = (uint8_t)type; qq[w % QN].id = (uint8_t)id; qq[w % QN].val = val;
  VIBE_RELEASE();
  qw_ = w + 1;
}

/* ------------------------------------------------------------------ storage */
typedef struct { uint32_t magic; float v[P_COUNT]; uint8_t ipar[DRONE_NSOLO_INST][7]; } blob_t;
#define BLOB_MAGIC 0x4F4D4D56u
static void store_save(void)
{
  blob_t b;
  b.magic = BLOB_MAGIC;
  for (int p = 0; p < P_COUNT; p++) b.v[p] = pget(p);
  for (int i = 0; i < DRONE_NSOLO_INST; i++)
    for (int j = 0; j < 7; j++) {
      int x = (int)(ipar_f[i][j] * 127.0f + 0.5f);
      b.ipar[i][j] = (uint8_t)(x < 0 ? 0 : x > 127 ? 127 : x);
    }
  vibe_store_write("state.bin", &b, (int)sizeof b);
  save_dirty = 0;
  last_save_fr = vibe_frames();
}
static void store_load(void)
{
  blob_t b;
  int n = vibe_store_read("state.bin", &b, (int)sizeof b);
  if (n != (int)sizeof b || b.magic != BLOB_MAGIC) return;
  for (int p = 0; p < P_COUNT; p++) {
    const vibe_param *d = &PARAMS[p];
    float v = b.v[p];
    if (v >= d->min && v <= d->max) vibe_param_set(p, v);
  }
  for (int i = 0; i < DRONE_NSOLO_INST; i++)
    for (int j = 0; j < 7; j++) {
      ipar_b[i][j] = b.ipar[i][j] > 127 ? 127 : b.ipar[i][j];
      ipar_f[i][j] = (float)ipar_b[i][j] / 127.0f;
    }
  fund_c = (int)(pget(P_FUND) + 0.5f);
  struct_c = (int)(pget(P_STRUCT) + 0.5f);
  applied_c = struct_c;
}
/* ------------------------------------------------------------ media IR loader
 * Sources/files via vibe_media_* (SDK 13), pumped from draw/event (never audio):
 * list -> chunked read into RAM -> WAV parse (PCM 8/16/24/32 + float32, any rate)
 * -> onset trim -> linear resample to sr/4, <=1024 taps -> RMS-matched publish. */
#define ML_NSRC 6
#define ML_NF 24
#define ML_WAVCAP (256 * 1024)
static char ml_src_key[ML_NSRC][48];
static char ml_src_label[ML_NSRC][48];
static int ml_nsrc, ml_src;
static char ml_files[ML_NF][64];
static int ml_nf, ml_file;
static uint8_t ml_buf[ML_WAVCAP];
static int ml_len, ml_state;             /* 0 idle 1 sources 2 list 3 load */
static char ml_path[1024];
static char ml_status[48] = "IR: EXT BANK, F6 x4";
static float ml_raw[FX_IR_MAX];
static int ml_raw_len;
static void ml_set_status(const char *s) { int i = 0; while (s[i] && i < 46) { ml_status[i] = s[i]; i++; } ml_status[i] = 0; }
static void ml_republish(void)
{
  static float pub[FX_IR_MAX];
  float g = pget(P_IRGAIN);
  for (int i = 0; i < ml_raw_len; i++) pub[i] = ml_raw[i] * g;
  fx_ir_publish(pub, ml_raw_len);
}
static int ml_endswith_wav(const char *s)
{
  int n = 0; while (s[n]) n++;
  if (n < 4) return 0;
  const char *e = s + n - 4;
  return (e[0] == '.' ) && (e[1] == 'w' || e[1] == 'W') && (e[2] == 'a' || e[2] == 'A') && (e[3] == 'v' || e[3] == 'V');
}
static void ml_parse_sources(char *b, int r)
{
  ml_nsrc = 0;
  if (r > 1023) r = 1023;
  b[r] = 0;
  char *p = b;
  while (*p && ml_nsrc < ML_NSRC) {
    char *eol = p; while (*eol && *eol != '\n') eol++;
    int had_nl = (*eol == '\n');
    if (had_nl) *eol = 0;
    char *t1 = p; while (*t1 && *t1 != '\t') t1++;
    if (*t1 == '\t') {
      *t1 = 0;
      char *t2 = t1 + 1; while (*t2 && *t2 != '\t') t2++;
      const char *label = *t2 == '\t' ? t2 + 1 : t1 + 1;
      int i = 0; while (p[i] && i < 47) { ml_src_key[ml_nsrc][i] = p[i]; i++; } ml_src_key[ml_nsrc][i] = 0;
      i = 0; while (label[i] && i < 47) { ml_src_label[ml_nsrc][i] = label[i]; i++; } ml_src_label[ml_nsrc][i] = 0;
      if (ml_src_key[ml_nsrc][0]) ml_nsrc++;
    }
    p = had_nl ? eol + 1 : eol;
    if (!had_nl) break;
  }
  if (ml_src >= ml_nsrc) ml_src = 0;
}
static void ml_parse_files(char *b, int r)
{
  ml_nf = 0;
  if (r > 2047) r = 2047;
  b[r] = 0;
  char *p = b;
  while (*p && ml_nf < ML_NF) {
    char *eol = p; while (*eol && *eol != '\n') eol++;
    char save = *eol; *eol = 0;
    if (p[0] == 'f') {
      char *t1 = p; while (*t1 && *t1 != '\t') t1++;
      if (*t1 == '\t') { t1++; char *t2 = t1; while (*t2 && *t2 != '\t') t2++; const char *name = *t2 == '\t' ? t2 + 1 : t1; if (ml_endswith_wav(name)) { int i = 0; while (name[i] && i < 63) { ml_files[ml_nf][i] = name[i]; i++; } ml_files[ml_nf][i] = 0; ml_nf++; } }
    }
    p = save ? eol + 1 : eol;
    if (!save) break;
  }
  if (ml_file >= ml_nf) ml_file = 0;
}
static uint32_t ml_rd32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static int ml_rd16(const uint8_t *p) { return p[0] | (p[1] << 8); }
static float ml_sample(const uint8_t *d, int fmt, int bits, int ch, int frame)
{
  int bpf = ch * (bits / 8);
  const uint8_t *p = d + frame * bpf;
  float acc = 0.0f;
  for (int c = 0; c < ch; c++) {
    const uint8_t *q = p + c * (bits / 8);
    float v = 0.0f;
    if (fmt == 3) { float f; memcpy(&f, q, 4); v = f; }
    else if (bits == 8) v = ((float)q[0] - 128.0f) / 128.0f;
    else if (bits == 16) v = (float)(int16_t)ml_rd16(q) / 32768.0f;
    else if (bits == 24) { int32_t x = q[0] | (q[1] << 8) | (q[2] << 16); if (x & 0x800000) x -= 0x1000000; v = (float)x / 8388608.0f; }
    else if (bits == 32) v = (float)(int32_t)ml_rd32(q) / 2147483648.0f;
    acc += v;
  }
  return acc / (float)(ch > 0 ? ch : 1);
}
static void ml_parse_wav(void)
{
  int fmt = -1, ch = 0, rate = 0, bits = 0, doff = -1, dlen = 0;
  if (ml_len < 44 || memcmp(ml_buf, "RIFF", 4) != 0 || memcmp(ml_buf + 8, "WAVE", 4) != 0) { ml_set_status("IR ERR: NOT WAV"); return; }
  for (int off = 12; off + 8 <= ml_len;) {
    uint32_t sz = ml_rd32(ml_buf + off + 4);
    int body = off + 8;
    if (memcmp(ml_buf + off, "fmt ", 4) == 0 && body + 16 <= ml_len) {
      fmt = ml_rd16(ml_buf + body); ch = ml_rd16(ml_buf + body + 2);
      rate = (int)ml_rd32(ml_buf + body + 4); bits = ml_rd16(ml_buf + body + 14);
    } else if (memcmp(ml_buf + off, "data", 4) == 0) {
      doff = body;
      dlen = (int)sz;
      if (dlen > ml_len - body) dlen = ml_len - body;
      break;
    }
    off = body + (int)sz + (sz & 1u);
  }
  if (fmt < 0 || doff < 0 || ch < 1 || ch > 8 || rate < 4000 || bits < 8 || bits > 32 || (fmt != 1 && fmt != 3) || (fmt == 3 && bits != 32)) { ml_set_status("IR ERR: FORMAT"); return; }
  int bpf = ch * (bits / 8);
  int frames = dlen / bpf;
  if (frames < 64) { ml_set_status("IR ERR: SHORT"); return; }
  float peak = 0.0f;
  for (int i = 0; i < frames; i++) { float v = ml_sample(ml_buf + doff, fmt, bits, ch, i); float a = v < 0 ? -v : v; if (a > peak) peak = a; }
  if (peak <= 0.0001f) { ml_set_status("IR ERR: SILENT"); return; }
  int trim = 0;
  float thr = peak * 0.02f;
  while (trim < frames) { float v = ml_sample(ml_buf + doff, fmt, bits, ch, trim); float a = v < 0 ? -v : v; if (a > thr) break; trim++; }
  float step = (float)rate / (SR * 0.25f);
  int outn = (int)((float)(frames - trim) / step);
  if (outn > FX_IR_MAX) outn = FX_IR_MAX;
  if (outn < 16) { ml_set_status("IR ERR: SHORT"); return; }
  double esum = 0.0;
  for (int i = 0; i < outn; i++) {
    float pos = (float)trim + (float)i * step;
    int i0 = (int)pos;
    float fr = pos - (float)i0;
    float a = ml_sample(ml_buf + doff, fmt, bits, ch, i0);
    float b = i0 + 1 < frames ? ml_sample(ml_buf + doff, fmt, bits, ch, i0 + 1) : a;
    float v = a + (b - a) * fr;
    ml_raw[i] = v;
    esum += (double)v * (double)v;
  }
  ml_raw_len = outn;
  float rms = (float)(esum / (double)outn);
  rms = rms > 0.0f ? (float)vd_sqrt(rms) : 1.0f;
  float sc = 0.045f / rms;   /* match embedded cabinet RMS */
  for (int i = 0; i < outn; i++) ml_raw[i] *= sc;
  ml_republish();
  {
    char nb[12];
    vg_itoa(outn, nb);
    ml_set_status("IR OK ");
    scat2(ml_status, nb);
    scat2(ml_status, " taps USER");
  }
}
static void ml_start_load(void)
{
  if (ml_nsrc == 0) { ml_state = 1; ml_set_status("IR: FIND SOURCE"); return; }
  if (ml_nf == 0 || ml_file >= ml_nf) { ml_set_status("IR ERR: NO FILE"); return; }
  ml_path[0] = 0;
  scat(ml_path, ml_src_key[ml_src]);
  scat2(ml_path, "/");
  scat2(ml_path, ml_files[ml_file]);
  ml_len = 0;
  ml_state = 3;
  ml_set_status("IR LOADING...");
}
static void ml_pump(void)
{
  if (ml_state == 1) {
    char b[1024];
    int r = vibe_media_sources(b, (int)sizeof b);
    if (r == VIBE_MEDIA_PENDING || r == 0) return;
    if (r < 0) { ml_nsrc = 0; ml_set_status("IR: NO MEDIA HOST"); ml_state = 0; return; }
    ml_parse_sources(b, r);
    ml_state = ml_nsrc > 0 ? 2 : 0;
    if (ml_nsrc == 0) ml_set_status("IR: NO SOURCE");
    return;
  }
  if (ml_state == 2) {
    char lb[2048];
    int r = ml_nsrc > 0 ? vibe_media_list(ml_src_key[ml_src], 0, lb, (int)sizeof lb) : -1;
    if (r == VIBE_MEDIA_PENDING) return;
    ml_nf = 0;
    if (r >= 0) ml_parse_files(lb, r);
    ml_state = 0;
    if (r < 0) ml_set_status("IR: SOURCE GONE");
    else if (ml_nf == 0) ml_set_status("IR: NO .WAV FILES");
    else ml_set_status("IR FILES READY");
    return;
  }
  if (ml_state == 3) {
    if (ml_len >= ML_WAVCAP) { ml_state = 0; ml_parse_wav(); return; }
    int want = 16384;
    int r = vibe_media_read(ml_path, (uint64_t)ml_len, ml_buf + ml_len, want);
    if (r == VIBE_MEDIA_PENDING) return;
    if (r < 0) { ml_state = 0; ml_set_status("IR READ ERR"); return; }
    if (r == 0) { ml_state = 0; ml_parse_wav(); return; }
    ml_len += r;
    return;
  }
}
static void ipar_defaults(void)
{
  static const uint8_t gen[7] = { 120, 52, 0, 0, 0, 0, 0 };
  for (int i = 0; i < DRONE_NSOLO_INST; i++)
    for (int j = 0; j < 7; j++) {
      ipar_b[i][j] = gen[j];
      ipar_f[i][j] = (float)gen[j] / 127.0f;
    }
  /* factory panels (same voicings as the FM-1) */
  static const struct { int inst; uint8_t v[7]; } FT[] = {
    { 11, { 100, 70, 20, 30, 100, 118, 127 } },
    { 12, { 68, 38, 62, 55, 45, 8, 45 } },
    { 13, { 85, 40, 110, 35, 55, 40, 45 } },
    { 3, { 64, 38, 12, 25, 127, 70, 90 } },
    { 5, { 70, 45, 8, 20, 25, 55, 80 } },
    { 7, { 120, 52, 0, 0, 127, 0, 0 } },
    { 8, { 65, 110, 55, 0, 30, 20, 80 } },
    { 14, { 64, 16, 118, 20, 0, 3, 30 } },
  };
  for (unsigned k = 0; k < sizeof FT / sizeof FT[0]; k++)
    for (int j = 0; j < 7; j++) {
      ipar_b[FT[k].inst][j] = FT[k].v[j];
      ipar_f[FT[k].inst][j] = (float)FT[k].v[j] / 127.0f;
    }
}

/* --------------------------------------------------------------- page logic */
static const char *const PAGE_NAMES[7] = { "PLAY", "SOUND", "CHORD", "SOLO", "FX", "DRONE", "EXT" };
static const char *const IPAR_NAMES[7] = { "TONE", "DRIVE", "DETUNE", "VIB", "AM", "BREATH", "FORMANT" };
/* encoder slot -> param index, or -1 = ipar trio (SOLO), -2 = chord-inst cycle, -3 = solo-inst cycle */
static int slot_param(int pg, int slot)
{
  static const int8_t M[7][4] = {
    { P_MASTER, P_CHVOL, P_SOVOL, P_GAIN },
    { -2, -3, P_CABCH, P_CABSO },
    { P_FUND, P_STRUCT, P_SUBVOL, P_DETUNE },
    { P_SOLOCT, -1, -1, -1 },
    { P_DIST, P_REVCH, P_REVSO, P_FBSIZE },
    { P_DETUNE, P_TREMR, P_TREMD, P_FBTIME },
    { P_INLVL, P_WAHDEP, P_SHIM, P_GRAN },
  };
  static const int8_t M1[7][4] = {
    { P_MASTER, P_CHVOL, P_SOVOL, P_GAIN },
    { -2, -3, P_CABCH, P_CABSO },
    { P_FUND, P_STRUCT, P_SUBVOL, P_DETUNE },
    { P_SOLOCT, -1, -1, -1 },
    { P_DIST, P_REVCH, P_REVSO, P_REVDAMP },
    { P_FBDEN, P_SUBVOL, P_CHPAN, P_SOPAN },
    { P_INIR, P_MODDEP, P_VIBAMT, P_GDAMP },
  };
  static const int8_t M2[4] = { P_GSIZE, P_GPITCH, P_GSPREAD, P_GDENS };   /* EXT bank 2: granular reverb */
  static const int8_t M3[4] = { P_SATDRIVE, P_SATTONE, P_SATMIX, P_SATMODE };   /* EXT bank 3: saturation algorithms */
  if (pg == 6 && bank_[pg] == 2) return M2[slot];
  if (pg == 6 && bank_[pg] == 3) return M3[slot];
  static const int8_t M4[4] = { -4, P_IRGAIN, -5, P_INSLOT };   /* EXT bank 4: media IR loader */
  if (pg == 6 && bank_[pg] == 4) return M4[slot];
  return bank_[pg] ? M1[pg][slot] : M[pg][slot];
}
static const char *slot_name(int pg, int slot, char *buf)
{
  int p = slot_param(pg, slot);
  if (p == -1) { scat(buf, IPAR_NAMES[ipar_bank + slot - 1]); return buf; }
  if (p == -2) { scat(buf, "CH TIMBRE"); return buf; }
  if (p == -3) { scat(buf, "SO INST"); return buf; }
  if (p == -4) { scat(buf, "IR FILE"); return buf; }
  if (p == -5) { scat(buf, "SOURCE"); return buf; }
  scat(buf, PARAMS[p].name);
  return buf;
}
static float slot_norm(int pg, int slot)
{
  int p = slot_param(pg, slot);
  if (p == -1) return ipar_f[(int)(pget(P_SOINST) + 0.5f)][ipar_bank + slot - 1];
  if (p == -4) return ml_nf > 1 ? (float)ml_file / (float)(ml_nf - 1) : 0.0f;
  if (p == -5) return ml_nsrc > 1 ? (float)ml_src / (float)(ml_nsrc - 1) : 0.0f;
  if (p < 0) p = p == -2 ? P_CHINST : P_SOINST;
  const vibe_param *d = &PARAMS[p];
  return (pget(p) - d->min) / (d->max - d->min);
}
static void slot_value_text(int pg, int slot, char *buf)
{
  int p = slot_param(pg, slot);
  if (p == -1) {
    int cur = (int)(pget(P_SOINST) + 0.5f);
    vg_itoa((int)(ipar_f[cur][ipar_bank + slot - 1] * 100.0f + 0.5f), buf);
    scat2(buf, "%");
    return;
  }
  if (p == -2) { scat(buf, drone_chord_inst_name[(int)(pget(P_CHINST) + 0.5f)]); return; }
  if (p == -3) { scat(buf, drone_solo_inst_name[(int)(pget(P_SOINST) + 0.5f)]); return; }
  if (p == -4) {
    if (ml_nf == 0) { scat(buf, "-"); return; }
    char n1[8], n2[8], tn[20];
    vg_itoa(ml_file + 1, n1); vg_itoa(ml_nf, n2);
    int i = 0; while (ml_files[ml_file][i] && i < 11) { tn[i] = ml_files[ml_file][i]; i++; } tn[i] = 0;
    scat(buf, n1); scat2(buf, "/"); scat2(buf, n2); scat2(buf, " "); scat2(buf, tn);
    return;
  }
  if (p == -5) {
    if (ml_nsrc == 0) { scat(buf, "-"); return; }
    const char *lb = ml_src_label[ml_src][0] ? ml_src_label[ml_src] : ml_src_key[ml_src];
    int i = 0; while (lb[i] && i < 24) { buf[i] = lb[i]; i++; } buf[i] = 0;
    return;
  }
  const vibe_param *d = &PARAMS[p];
  float v = pget(p);
  if (d->steps > 0 && d->choices) {
    const char *cs = d->choices[(int)(v - d->min + 0.5f)];
    int i = 0; while (cs[i] && i < 14) { buf[i] = cs[i]; i++; } buf[i] = 0;
    return;
  }
  float range = d->max - d->min;
  if (range >= 100.0f) vg_ftoa(v, 0, buf);
  else if (range >= 1.0f) vg_ftoa(v, 2, buf);
  else vg_ftoa(v, 2, buf);
  if (d->unit[0]) { scat2(buf, " "); scat2(buf, d->unit); }
}
static void enc_turn(int pg, int slot, float detents)
{
  int p = slot_param(pg, slot);
  if (p == -1) {
    int cur = (int)(pget(P_SOINST) + 0.5f);
    float *f = &ipar_f[cur][ipar_bank + slot - 1];
    *f = clpf_(*f + detents * 0.02f, 0.0f, 1.0f);
    ipar_touch();
    save_dirty = 1;
    return;
  }
  if (p == -4) { if (ml_nf > 0) { int n = ml_nf; ml_file = (ml_file + det_steps(detents)) % n; if (ml_file < 0) ml_file += n; } return; }
  if (p == -5) { if (ml_nsrc > 0) { int n = ml_nsrc; ml_src = (ml_src + det_steps(detents)) % n; if (ml_src < 0) ml_src += n; ml_state = 2; ml_nf = 0; } return; }
  if (p == -2) { pset(P_CHINST, (float)cycle_skip((int)(pget(P_CHINST) + 0.5f), det_steps(detents), DRONE_NCHORD_INST, 0)); return; }
  if (p == -3) {
    pset(P_SOINST, (float)cycle_skip((int)(pget(P_SOINST) + 0.5f), det_steps(detents), DRONE_NSOLO_INST, 1));
    ipar_touch();
    return;
  }
  if (PARAMS[p].steps > 0) adj_choice(p, det_steps(detents));
  else adj(p, detents);
  if (p == P_IRGAIN && ml_raw_len > 0) ml_republish();
  if (p == P_FUND) fund_c = (int)(pget(P_FUND) + 0.5f);
  if (p == P_STRUCT) struct_c = (int)(pget(P_STRUCT) + 0.5f);
  if (p == P_INLVL && pget(P_INLVL) > 0.0f && !in_req_done) { vibe_request(VIBE_REQ_AUDIO_INPUT); in_req_done = 1; }
}
static const char *const FCAP_EXT4[6] = { "LOAD", "RESCAN", "USER IR", "CLEAR", "IR>", "BANK" };
static const char *const FCAP[7][6] = {
  { "SUBDIV", "DUO", "GLIDE", "CAB CH", "CAB SO", "INPUT" },
  { "CH-", "CH+", "SO-", "SO+", "CAB CH", "CAB SO" },
  { "SUBDIV", "ST-", "ST+", "ENGAGE", "FUND+", "CAB CH" },
  { "GLIDE", "DUO", "OCT-", "OCT+", "IPAR>", "SOLO2>" },
  { "DELAY", "SAT>", "REV CH", "REV SO", "SIZE>", "INPUT" },
  { "SUBDIV", "DUO", "GLIDE", "ENGAGE", "FUND+", "BANK" },
  { "INPUT", "WAH", "MODFILT", "SHIMMER", "GRANULR", "BANK" },
};
static void fkey_action(int pg, int f)
{
  switch (pg) {
  case 0:
    if (f == 0) tog(P_SUBDIV, 1, 2);
    else if (f == 1) tog(P_DUO, 0, 1);
    else if (f == 2) tog(P_GLIDE, 0, 1);
    else if (f == 3) adj_choice(P_CABCH, 1);
    else if (f == 4) adj_choice(P_CABSO, 1);
    else if (f == 5) {
      if (pget(P_INLVL) > 0.01f) { in_prev = pget(P_INLVL); pset(P_INLVL, 0); }
      else { pset(P_INLVL, in_prev); if (!in_req_done) { vibe_request(VIBE_REQ_AUDIO_INPUT); in_req_done = 1; } }
    }
    break;
  case 1:
    if (f == 0) pset(P_CHINST, (float)cycle_skip((int)(pget(P_CHINST) + 0.5f), -1, DRONE_NCHORD_INST, 0));
    else if (f == 1) pset(P_CHINST, (float)cycle_skip((int)(pget(P_CHINST) + 0.5f), 1, DRONE_NCHORD_INST, 0));
    else if (f == 2) { pset(P_SOINST, (float)cycle_skip((int)(pget(P_SOINST) + 0.5f), -1, DRONE_NSOLO_INST, 1)); ipar_touch(); }
    else if (f == 3) { pset(P_SOINST, (float)cycle_skip((int)(pget(P_SOINST) + 0.5f), 1, DRONE_NSOLO_INST, 1)); ipar_touch(); }
    else if (f == 4) adj_choice(P_CABCH, 1);
    else if (f == 5) adj_choice(P_CABSO, 1);
    break;
  case 2:
    if (f == 0) tog(P_SUBDIV, 1, 2);
    else if (f == 1) { adj_choice(P_STRUCT, -1); struct_c = (int)(pget(P_STRUCT) + 0.5f); }
    else if (f == 2) { adj_choice(P_STRUCT, 1); struct_c = (int)(pget(P_STRUCT) + 0.5f); }
    else if (f == 3) queue_ev(Q_ENGAGE, 0, 0);
    else if (f == 4) { adj_choice(P_FUND, 1); fund_c = (int)(pget(P_FUND) + 0.5f); }
    else if (f == 5) adj_choice(P_CABCH, 1);
    break;
  case 3:
    if (f == 0) tog(P_GLIDE, 0, 1);
    else if (f == 1) tog(P_DUO, 0, 1);
    else if (f == 2) adj_choice(P_SOLOCT, -1);
    else if (f == 3) adj_choice(P_SOLOCT, 1);
    else if (f == 4) ipar_bank = (ipar_bank + 1) % 5;
    else if (f == 5) { int x = (int)(pget(P_S2INST) + 0.5f); pset(P_S2INST, (float)((x + 1) % 6)); }
    break;
  case 4:
    if (f == 0) {
      if (pget(P_DLYL) > 0.01f) { dly_prev = pget(P_DLYL); pset(P_DLYL, 0); }
      else pset(P_DLYL, dly_prev);
    } else if (f == 1) { float v = pget(P_DIST); pset(P_DIST, v < 0.35f ? 0.45f : v < 0.65f ? 0.8f : v < 0.9f ? 1.0f : 0.15f); }
    else if (f == 2) tog(P_REVCH, 0.0f, 0.12f);
    else if (f == 3) tog(P_REVSO, 0.0f, 0.12f);
    else if (f == 4) { float v = pget(P_FBSIZE); pset(P_FBSIZE, v < 0.63f ? 0.67f : v < 0.71f ? 0.75f : v < 0.79f ? 0.82f : 0.58f); }
    else if (f == 5) { tog(P_INLVL, 0.0f, in_prev); if (pget(P_INLVL) > 0 && !in_req_done) { vibe_request(VIBE_REQ_AUDIO_INPUT); in_req_done = 1; } }
    break;
  case 5:
    if (f == 0) tog(P_SUBDIV, 1, 2);
    else if (f == 1) tog(P_DUO, 0, 1);
    else if (f == 2) tog(P_GLIDE, 0, 1);
    else if (f == 3) queue_ev(Q_ENGAGE, 0, 0);
    else if (f == 4) { adj_choice(P_FUND, 1); fund_c = (int)(pget(P_FUND) + 0.5f); }
    else if (f == 5) bank_[pg] = !bank_[pg];
    break;
  default: /* EXT */
    if (f == 5) bank_[pg] = (bank_[pg] + 1) % 5;
    else if (!bank_[pg]) {
      if (f == 0) {
        if (pget(P_INLVL) > 0.01f) { in_prev = pget(P_INLVL); pset(P_INLVL, 0); }
        else { pset(P_INLVL, in_prev); if (!in_req_done) { vibe_request(VIBE_REQ_AUDIO_INPUT); in_req_done = 1; } }
      } else if (f == 1) tog(P_WAHDEP, 0.0f, 0.65f);
      else if (f == 2) tog(P_MODDEP, 0.0f, 0.6f);
      else if (f == 3) tog(P_SHIM, 0.0f, 0.5f);
      else if (f == 4) tog(P_GRAN, 0.0f, 0.45f);
    } else if (bank_[pg] == 4) {
      if (f == 0) ml_start_load();
      else if (f == 1) { ml_state = 1; ml_nsrc = 0; }
      else if (f == 2) pset(P_INSLOT, 6.0f);
      else if (f == 3) fx_ir_publish(ml_raw, 0);
      else if (f == 4) adj_choice(P_INSLOT, 1);
    } else {
      if (f == 0) adj_choice(P_INSLOT, 1);
      else if (f == 1) { float v = pget(P_WAHRATE); pset(P_WAHRATE, v < 0.6f ? 0.8f : v < 1.2f ? 1.6f : v < 2.4f ? 3.2f : 0.4f); }
      else if (f == 2) { float v = pget(P_MODRATE); pset(P_MODRATE, v < 0.15f ? 0.3f : v < 0.6f ? 1.0f : v < 2.0f ? 0.06f : 2.5f); }
      else if (f == 3) tog(P_REVDLY, 0.0f, 0.5f);
      else if (f == 4) tog(P_VIBAMT, 0.0f, 0.5f);
    }
    break;
  }
}

/* -------------------------------------------------------------------- init */
void vibe_on_init(float sr)
{
  SR = sr;
  drone_set_sr(sr);
  drone_init();
  drone_set_chord_mute(1);
  drone_set_solo_mute(1);
  vibe_notes(VIBE_NOTES | VIBE_NOTES_OWN_OCTAVE);
  vibe_keys_octave(0);
  vibe_play_keys(0);
  vibe_params(PARAMS, P_COUNT);
  vibe_param_groups(GROUPS);
  vibe_scale(&sc_info);
  vf_mode(VF_ON_HOLD);
  vf_clicks(1);
  ipar_defaults();
  store_load();
  fx_init(sr);
  s2_init(sr);
  ml_state = 1;   /* fetch media sources on the first draw pump */
  { char dp[64]; int dpad, dx, dy; vibe_media_dropped(dp, (int)sizeof dp, &dpad, &dx, &dy); }   /* enable drag-&-drop IR files */
  vibe_input_mode(0, VIBE_IN_LINE);
  vibe_input_mode(1, VIBE_IN_LINE);
  vibe_input_link(0);
}

/* ------------------------------------------------------------------ events */
static void mirror_chord_key(int f)
{
  f = ((f % 12) + 12) % 12;
  if (f == fund_c && !chmut_c) { chmut_c = 1; return; }
  applied_c = struct_c;
  fund_c = f;
  chmut_c = 0;
}
static void mirror_solo_key(int midi)
{
  if (midi == last_solo_midi && !somut_c) { somut_c = 1; return; }
  last_solo_midi = midi;
  somut_c = 0;
}
void vibe_on_event(const vibe_event *e)
{
  ml_pump();
  int id, fr = vf_event(e, &id);
  if (fr == VF_CHANGED) { ipar_touch(); save_dirty = 1; return; }
  if (fr == VF_PRESS || fr == VF_MOVED) return;
  switch (e->type) {
  case VIBE_EV_BUTTON:
    if (e->id == VB_HOME) { if (e->down) help_on = !help_on; return; }
    if (e->id == VB_RETURN) {
      if (e->down) {
        if (shift_c) { k_lock = !k_lock; return; }
        if (help_on) help_on = 0; else page = 0;
      }
      return;
    }
    if (e->id == VB_SHIFT) { shift_c = e->down ? 1 : 0; return; }
    if (e->id >= VB_K1 && e->id <= VB_K6) {
      int k = e->id - VB_K1;
      if (shift_c || k_lock) {
        if (e->down && !k_held[k]) {
          int note = vibe_scale_note(&sc_info, k, 48);
          k_held[k] = note + 1;
          mirror_solo_key(note);
          queue_ev(Q_NOTEON, note, 0.8f);
        } else if (!e->down && k_held[k]) {
          queue_ev(Q_NOTEOFF, k_held[k] - 1, 0);
          k_held[k] = 0;
        }
      } else if (e->down) {
        page = k + 1;
      }
      return;
    }
    if (!e->down) return;
    if (e->id >= VB_F1 && e->id <= VB_F6) { fkey_action(page, e->id - VB_F1); return; }
    if (e->id == VB_OCT_DOWN) { adj_choice(P_SOLOCT, -1); return; }
    if (e->id == VB_OCT_UP) { adj_choice(P_SOLOCT, 1); return; }
    if (e->id == VB_MENU) { page = (page + 1) % 7; return; }
    if (e->id == VB_LEFT) { page = (page + 6) % 7; return; }
    if (e->id == VB_RIGHT) { page = (page + 1) % 7; return; }
    if (e->id == VB_REC) { fkey_action(0, 5); return; }
    if (e->id == VB_STOP) { queue_ev(Q_ALLMUTE, 0, 0); chmut_c = 1; somut_c = 1; return; }
    return;
  case VIBE_EV_NOTE:
    if (e->midi[1] == VIBE_NOTE_KEYS) { /* physical keyboard: left 12 = Solo A, right 13 = Solo B (chord lives on the pads) */
      if (e->down) {
        queue_ev(Q_KEYON, e->id, e->value);
        if (e->id < 48) {
          int k = e->id - 36; if (k < 0) k = 0; if (k > 11) k = 11;
          akey_c = k; somut_c = 0;
        } else {
          int k = e->id - 48; if (k < 0) k = 0; if (k > 12) k = 12;
          if (k == bkey_c && !bmut_c) bmut_c = 1;
          else { bkey_c = k; bmut_c = 0; }
        }
      }
      return; /* key-up: sustain concept (same key fades out), ignored */
    }
    if (e->midi[0] == 1) { /* MIDI channel 2 = SOLO B */
      queue_ev(e->down ? Q_S2ON : Q_S2OFF, e->id, e->value);
      if (e->down) bmut_c = 0;
      return;
    }
    /* DAW / MIDI ch1: FM-1 split (low = chord fundamental, high = Solo A) */
    if (e->id < 48) {
      if (e->down) { mirror_chord_key(e->id - 36); queue_ev(Q_NOTEON, e->id, e->value); }
    } else {
      if (e->down) {
        mirror_solo_key(e->id);
        int k = e->id - 48; akey_c = k < 0 ? 0 : k > 11 ? 11 : k;
        queue_ev(Q_NOTEON, e->id, e->value);
      } else queue_ev(Q_NOTEOFF, e->id, 0);
    }
    return;
  case VIBE_EV_PAD:
    if (e->id < 16) {
      pad_held[e->id] = e->down ? 1 : 0;
      if (e->down) {
        if (e->id < 12) { mirror_chord_key(e->id); queue_ev(Q_PADON, e->id, e->value > 0 ? e->value : 0.8f); }
        else if (e->id == 12) queue_ev(Q_ENGAGE, 0, 0);
        else if (e->id == 13) tog(P_SUBDIV, 1, 2);
        else if (e->id == 14) adj_choice(P_CABCH, 1);
        else if (e->id == 15) { queue_ev(Q_CHMUTE, 0, 0); chmut_c = !chmut_c; }
      } else queue_ev(Q_PADOFF, e->id, 0);
    }
    return;
  case VIBE_EV_ENCODER:
    if (e->id == VE_A) {
      pset(P_CHINST, (float)cycle_skip((int)(pget(P_CHINST) + 0.5f), det_steps(e->value), DRONE_NCHORD_INST, 0));
    } else if (e->id == VE_B && shift_c) {
      adj_choice(P_S2INST, det_steps(e->value));
    } else if (e->id == VE_B) {
      pset(P_SOINST, (float)cycle_skip((int)(pget(P_SOINST) + 0.5f), det_steps(e->value), DRONE_NSOLO_INST, 1));
      ipar_touch();
    } else if (e->id == VE_DATA) {
      if (page == 6) adj_choice(P_INSLOT, det_steps(e->value));
      else { adj_choice(P_STRUCT, det_steps(e->value)); struct_c = (int)(pget(P_STRUCT) + 0.5f); }
    } else if (e->id >= VE_1 && e->id <= VE_4) {
      enc_turn(page, e->id - VE_1, e->value);
    }
    return;
  case VIBE_EV_PARAM:
    save_dirty = 1;
    if (e->id == P_FUND) fund_c = (int)(pget(P_FUND) + 0.5f);
    if (e->id == P_STRUCT) struct_c = (int)(pget(P_STRUCT) + 0.5f);
    if (e->id == P_SOINST) ipar_touch();
    return;
  case VIBE_EV_TOUCH:
    if (e->id == VIBE_TOUCH_DOWN) {
      int x = VIBE_TOUCH_X(e), y = VIBE_TOUCH_Y(e);
      if (y >= 40 && y < 68) {
        int t = (x - 8) / 66;
        if (t >= 0 && t < 7) page = t;
      }
    }
    return;
  case VIBE_EV_MEDIA:
    if (e->id == VIBE_MEDIA_EV_SOURCES) { ml_state = 1; ml_nsrc = 0; }
    else if (e->id == VIBE_MEDIA_EV_DROPPED) {
      char p[1024]; int pad, dx, dy;
      if (vibe_media_dropped(p, (int)sizeof p, &pad, &dx, &dy) == 1) {
        int i = 0; while (p[i] && i < 1023) { ml_path[i] = p[i]; i++; } ml_path[i] = 0;
        ml_len = 0; ml_state = 3;
        ml_set_status("IR DROPPED LOADING");
      }
    }
    return;
  case VIBE_EV_SAVE:
    store_save();
    return;
  default:
    return;
  }
}

/* -------------------------------------------------------------------- audio */
static float a_last[P_COUNT];
static int a_init_done, a_fund = -1, a_struct = -1, a_staged, a_chmut = 1, a_somut = 1, a_solokey = -1;
static uint32_t a_ipar_done;
static float eng_buf[512];

static void a_engage(void)
{
  if (a_struct != a_staged) { a_struct = a_staged; drone_set_structure(a_struct); }
}
static void a_chord_trigger(int f)
{
  f = ((f % 12) + 12) % 12;
  if (f == a_fund && !a_chmut) { a_chmut = 1; drone_set_chord_mute(1); return; }
  a_engage();
  a_fund = f;
  a_chmut = 0;
  drone_set_chord_mute(0);
  drone_set_fundamental(f);
}
static void a_solo_abs(int midi)
{
  drone_set_solo_abs((float)midi);
  int idx = drone_solo_key();
  if (idx == a_solokey && !a_somut) { a_somut = 1; drone_set_solo_mute(1); }
  else { a_solokey = idx; a_somut = 0; drone_set_solo_mute(0); }
}
static void a_solo_key(int k)
{
  if (k < 0) k = 0; if (k > 28) k = 28;
  if (k == a_solokey && !a_somut) { a_somut = 1; drone_set_solo_mute(1); return; }
  a_solokey = k; a_somut = 0;
  drone_set_solo_mute(0);
  drone_set_solo_key(k);
}
static void a_apply_ipar(int inst)
{
  uint8_t b[7];
  if (inst < 0) inst = 0; if (inst > 14) inst = 14;
  for (int j = 0; j < 7; j++) {
    int x = (int)(ipar_f[inst][j] * 127.0f + 0.5f);
    b[j] = (uint8_t)(x < 0 ? 0 : x > 127 ? 127 : x);
  }
  drone_set_solo_params(b);
}
static int b_last_k = -1, b_last_midi = -1, b_muted;
static void a_s2_key_k(int k, float vel)   /* physical-key Solo B: same KEY again fades it out (key-based, octave-proof) */
{
  int oct = (int)(vibe_param_get(P_SOLOCT) + 0.5f);
  int midi = 59 + k + 12 * oct;
  if (k == b_last_k && !b_muted) { b_muted = 1; s2_note_off(b_last_midi); }
  else { b_last_k = k; b_last_midi = midi; b_muted = 0; s2_note_on(midi, vel); }
}
static void a_dispatch(const qev_t *q)
{
  switch (q->type) {
  case Q_NOTEON:
    if (q->id < 48) a_chord_trigger(q->id - 36);
    else a_solo_abs(q->id);
    break;
  case Q_NOTEOFF:
    if (q->id >= 48) drone_solo_note_off_abs((float)q->id);
    break;
  case Q_PADON:
    if (q->id < 12) a_chord_trigger(q->id);
    break;
  case Q_PADOFF:
    break; /* pads 12-15 are momentary chord functions; chord sustains */
  case Q_ENGAGE:
    a_engage();
    break;
  case Q_ALLMUTE:
    a_chmut = 1; a_somut = 1;
    drone_set_chord_mute(1);
    drone_set_solo_mute(1);
    break;
  case Q_SOMUTE:
    if (!a_somut) { a_somut = 1; drone_set_solo_mute(1); }
    else { a_somut = 0; drone_set_solo_mute(0); }
    break;
  case Q_S2ON:
    b_last_k = -2; b_last_midi = q->id; b_muted = 0;
    s2_note_on(q->id, q->val);
    break;
  case Q_S2OFF:
    s2_note_off(q->id);
    break;
  case Q_S2KEY: { /* legacy shift+pad path (no longer queued from pads) */
    int slot = q->id - 12;
    if (slot >= 0 && slot < 4) a_s2_key_k(PAD_SOLO[slot], q->val);
    break;
  }
  case Q_KEYON: /* physical keyboard: <48 Solo A key, >=48 Solo B key */
    if (q->id < 48) {
      int k = q->id - 36; if (k < 0) k = 0; if (k > 11) k = 11;
      a_solo_key(k);
    } else {
      int k = q->id - 48; if (k < 0) k = 0; if (k > 12) k = 12;
      a_s2_key_k(k, q->val);
    }
    break;
  case Q_CHMUTE:
    if (!a_chmut) { a_chmut = 1; drone_set_chord_mute(1); }
    else { a_engage(); a_chmut = 0; drone_set_chord_mute(0); }
    break;
  default:
    break;
  }
}
static float soft_knee(float x)
{
  float a = x < 0 ? -x : x;
  if (a <= 0.85f) return x;
  float y = 0.85f + 0.15f * vd_tanh((a - 0.85f) / 0.15f);
  return x < 0 ? -y : y;
}
void vibe_on_audio(const float *in, float *out_l, float *out_r, int frames)
{
  (void)in;
  float v[P_COUNT];
  for (int p = 0; p < P_COUNT; p++) v[p] = vibe_param_get(p);
  int inst_changed = 0;
  if (!a_init_done) {
    a_init_done = 1;
    for (int p = 0; p < P_COUNT; p++) a_last[p] = v[p];
    drone_set_chord_inst((int)(v[P_CHINST] + 0.5f));
    drone_set_solo_inst((int)(v[P_SOINST] + 0.5f));
    drone_set_cab((int)(v[P_CABCH] + 0.5f));
    drone_set_cab_solo((int)(v[P_CABSO] + 0.5f));
    drone_set_sub_div((int)(v[P_SUBDIV] + 0.5f));
    drone_set_glide_mode((int)(v[P_GLIDE] + 0.5f));
    drone_set_duo((int)(v[P_DUO] + 0.5f));
    drone_set_solo_oct((int)(v[P_SOLOCT] + 0.5f));
    a_staged = (int)(v[P_STRUCT] + 0.5f);
    a_struct = a_staged;
    drone_set_structure(a_staged);
    a_fund = (int)(v[P_FUND] + 0.5f);
    drone_set_fundamental(a_fund);
    a_solokey = drone_solo_key();
    a_apply_ipar((int)(v[P_SOINST] + 0.5f));
  } else {
    if (v[P_STRUCT] != a_last[P_STRUCT]) a_staged = (int)(v[P_STRUCT] + 0.5f);
    if (v[P_FUND] != a_last[P_FUND]) {
      int f = (int)(v[P_FUND] + 0.5f);
      if (f != a_fund || a_chmut) { a_engage(); a_fund = f; a_chmut = 0; drone_set_chord_mute(0); }
      drone_set_fundamental(f);
    }
    if (v[P_CHINST] != a_last[P_CHINST]) drone_set_chord_inst((int)(v[P_CHINST] + 0.5f));
    if (v[P_SOINST] != a_last[P_SOINST]) {
      drone_set_solo_inst((int)(v[P_SOINST] + 0.5f));
      inst_changed = 1;
      a_solokey = drone_solo_key();
    }
    if (v[P_CABCH] != a_last[P_CABCH]) drone_set_cab((int)(v[P_CABCH] + 0.5f));
    if (v[P_CABSO] != a_last[P_CABSO]) drone_set_cab_solo((int)(v[P_CABSO] + 0.5f));
    if (v[P_SUBDIV] != a_last[P_SUBDIV]) drone_set_sub_div((int)(v[P_SUBDIV] + 0.5f));
    if (v[P_GLIDE] != a_last[P_GLIDE]) drone_set_glide_mode((int)(v[P_GLIDE] + 0.5f));
    if (v[P_DUO] != a_last[P_DUO]) drone_set_duo((int)(v[P_DUO] + 0.5f));
    if (v[P_SOLOCT] != a_last[P_SOLOCT]) {
      int o = (int)(v[P_SOLOCT] + 0.5f);
      if (o != drone_solo_oct()) drone_set_solo_oct(o);
    }
    for (int p = 0; p < P_COUNT; p++) a_last[p] = v[p];
  }
  {
    uint32_t rq = ipar_req;
    VIBE_ACQUIRE();
    if (rq != a_ipar_done || inst_changed) {
      a_apply_ipar((int)(v[P_SOINST] + 0.5f));
      a_ipar_done = rq;
    }
  }
  {
    uint32_t w = qw_;
    VIBE_ACQUIRE();
    for (uint32_t k = qr_; k != w; k++) a_dispatch(&qq[k % QN]);
    VIBE_RELEASE();
    qr_ = w;
  }
  {
    drone_params_t dp;
    dp.gain = v[P_GAIN];
    dp.detune = v[P_DETUNE];
    dp.trem_rate = v[P_TREMR];
    dp.trem_depth = v[P_TREMD];
    dp.sub_vol = v[P_SUBVOL];
    dp.rev_wet = v[P_REVCH];
    dp.solo_rev = v[P_REVSO];
    dp.gran_size = clpf_((v[P_FBSIZE] - 0.55f) / 0.15f, 0.3f, 2.5f);
    dp.gran_density = clpf_(40.0f + (1.0f - (v[P_REVDIFF] - 0.3f) / 0.7f) * 560.0f, 40.0f, 600.0f);
    dp.gran_pitch = 1.0f;
    dp.gran_spread = 0.85f;
    dp.gran_damp = v[P_REVDAMP];
    dp.fb_time = v[P_FBTIME];
    dp.solo_vol = v[P_SOVOL];
    dp.chord_vol = v[P_CHVOL];
    dp.fb_density = v[P_FBDEN];
    dp.dist = v[P_DIST];
    dp.ch_pan = v[P_CHPAN];
    dp.so_pan = v[P_SOPAN];
    dp.dly_time = v[P_DLYT];
    dp.dly_lvl = v[P_DLYL];
    drone_params(&dp);
  }
  drone_render(eng_buf, (uint32_t)frames);
  for (int i = 0; i < frames; i++) { out_l[i] = eng_buf[2 * i]; out_r[i] = eng_buf[2 * i + 1]; }
  {
    /* wrapper gains smoothed per block (30 ms): unsmoothed steps crackle when
     * encoders/drags move Master, Input or any FX depth in the emulator/DAW */
    static fx_params_t fp_sm;
    static float m_sm = -1.0f, s2v_sm, s2p_sm;
    float cb = vd_coef(0.03f, SR / (float)(frames > 0 ? frames : 128));
    if (m_sm < 0.0f) {
      m_sm = v[P_MASTER]; s2v_sm = v[P_S2VOL]; s2p_sm = v[P_S2PAN];
      fp_sm.in_lvl = v[P_INLVL]; fp_sm.in_ir = v[P_INIR]; fp_sm.in_slot = v[P_INSLOT];
      fp_sm.wah_dep = v[P_WAHDEP]; fp_sm.wah_rate = v[P_WAHRATE];
      fp_sm.mod_dep = v[P_MODDEP]; fp_sm.mod_rate = v[P_MODRATE]; fp_sm.vib_amt = v[P_VIBAMT];
      fp_sm.shim = v[P_SHIM]; fp_sm.gran = v[P_GRAN]; fp_sm.revdly = v[P_REVDLY];
      fp_sm.drone_amt = v[P_DRONEAMT];
      fp_sm.g_size = v[P_GSIZE]; fp_sm.g_dens_ms = v[P_GDENS]; fp_sm.g_pitch = v[P_GPITCH];
      fp_sm.g_spread = v[P_GSPREAD]; fp_sm.g_damp = v[P_GDAMP];
      fp_sm.sat_drive = v[P_SATDRIVE]; fp_sm.sat_tone = v[P_SATTONE]; fp_sm.sat_mix = v[P_SATMIX];
    }
    fp_sm.sat_mode = v[P_SATMODE];
    m_sm += (v[P_MASTER] - m_sm) * cb;
    s2v_sm += (v[P_S2VOL] - s2v_sm) * cb;
    s2p_sm += (v[P_S2PAN] - s2p_sm) * cb;
    fp_sm.in_lvl += (v[P_INLVL] - fp_sm.in_lvl) * cb;
    fp_sm.in_ir += (v[P_INIR] - fp_sm.in_ir) * cb;
    fp_sm.wah_dep += (v[P_WAHDEP] - fp_sm.wah_dep) * cb;
    fp_sm.wah_rate += (v[P_WAHRATE] - fp_sm.wah_rate) * cb;
    fp_sm.mod_dep += (v[P_MODDEP] - fp_sm.mod_dep) * cb;
    fp_sm.mod_rate += (v[P_MODRATE] - fp_sm.mod_rate) * cb;
    fp_sm.vib_amt += (v[P_VIBAMT] - fp_sm.vib_amt) * cb;
    fp_sm.shim += (v[P_SHIM] - fp_sm.shim) * cb;
    fp_sm.gran += (v[P_GRAN] - fp_sm.gran) * cb;
    fp_sm.revdly += (v[P_REVDLY] - fp_sm.revdly) * cb;
    fp_sm.drone_amt += (v[P_DRONEAMT] - fp_sm.drone_amt) * cb;
    fp_sm.g_size += (v[P_GSIZE] - fp_sm.g_size) * cb;
    fp_sm.g_dens_ms += (v[P_GDENS] - fp_sm.g_dens_ms) * cb;
    fp_sm.g_pitch += (v[P_GPITCH] - fp_sm.g_pitch) * cb;
    fp_sm.g_spread += (v[P_GSPREAD] - fp_sm.g_spread) * cb;
    fp_sm.g_damp += (v[P_GDAMP] - fp_sm.g_damp) * cb;
    fp_sm.sat_drive += (v[P_SATDRIVE] - fp_sm.sat_drive) * cb;
    fp_sm.sat_tone += (v[P_SATTONE] - fp_sm.sat_tone) * cb;
    fp_sm.sat_mix += (v[P_SATMIX] - fp_sm.sat_mix) * cb;
    fp_sm.in_slot = v[P_INSLOT];
    fp_sm.fund_midi = 28.0f + v[P_FUND];
    fp_sm.sub_div = v[P_SUBDIV];
    const float *in1 = vibe_input(0);
    const float *in2 = vibe_input(1);
    fx_block(in1, in2, out_l, out_r, frames, &fp_sm);
    s2_block(out_l, out_r, frames, (int)(v[P_S2INST] + 0.5f), s2v_sm, s2p_sm);
    for (int i = 0; i < frames; i++) {
      out_l[i] = soft_knee(out_l[i] * m_sm);
      out_r[i] = soft_knee(out_r[i] * m_sm);
    }
  }
}

/* -------------------------------------------------------------------- draw */
static const char *const HELP_PLAY[] = { "KEYS LEFT 12", "Solo A notes", "KEYS RIGHT 13", "Solo B notes", "PADS 0-11", "chord fundamentals", "PADS 12-15", "engage / subdiv / cab / mute", "SAME KEY OR PAD", "fade that side out", "DATA", "stage structure (a pad engages)", "A / B", "chord timbre / Solo A", "SHIFT+K1-K6", "Solo A scale notes", "HOME", "this overview" };
static const char *const HELP_SOUND[] = { "ENC 1 / A", "chord timbre", "ENC 2 / B", "Solo A instrument", "ENC 3 / 4", "chord / solo cabinet IR", "DATA", "stage structure", "F1-F4", "cycle timbres", "PADS / KEYS", "chord pads · Solo A | Solo B keys", "RETURN", "play page" };
static const char *const HELP_CHORD[] = { "ENC 1", "fundamental (engages)", "ENC 2 / DATA", "structure (staged)", "ENGAGE (F4 / pad 12)", "apply structure", "ENC 3", "sub-bass level", "ENC 4", "detune spread", "F1", "sub f/2 - f/4", "PADS 0-11", "fundamentals", "RETURN", "play page" };
static const char *const HELP_SOLO[] = { "ENC 1", "solo octave", "ENC 2-4", "timbre panel (TONE..)", "F5", "panel bank >", "F1 / F2", "glide / duophonic", "OCT -/+", "solo octave", "F6 / SHIFT+B", "solo B timbre", "KEYS RIGHT / MIDI CH2", "play Solo B", "KEYS LEFT", "Solo A notes", "RETURN", "play page" };
static const char *const HELP_FX[] = { "ENC 1", "amp saturation", "ENC 2 / 3", "chord / solo reverb", "ENC 4 + F6 bank", "reverb size / damp", "F1", "solo delay on/off", "F5", "reverb size presets", "RETURN", "play page" };
static const char *const HELP_DRONE[] = { "ENC 1-4", "detune, tremolo, fb fade", "F6 BANK", "air, sub, pans", "F4 / chord key", "engage structure", "GENERATIVE", "slow drift evolves the held chord", "RETURN", "play page" };
static const char *const HELP_EXT[] = { "ENC 1", "audio-in level (IN 1/2)", "ENC 2-4", "wah, shimmer, granular amount", "F6 BANK", "banks: input/FX, granular, saturation, IR loader", "F1", "input on/off", "DATA", "input IR cabinet", "RETURN", "play page" };
static const char *const *const HELP_PAGES[7] = { HELP_PLAY, HELP_SOUND, HELP_CHORD, HELP_SOLO, HELP_FX, HELP_DRONE, HELP_EXT };
static const int HELP_N[7] = { 9, 7, 8, 9, 6, 5, 6 };

void vibe_on_draw(uint16_t *fb)
{
  (void)fb;
  ml_pump();
  if (save_dirty && vibe_frames() - last_save_fr > (uint64_t)(2.0f * SR) && SR > 0) store_save();
  if (help_on) {
    vg_controls(PAGE_NAMES[page], HELP_PAGES[page], HELP_N[page]);
    return;
  }
  vg_clear(0x0B0B0E);
  vg_text("FMM-O)))", 12, 8, VG_BIG, 0xEDEDF0, VG_LEFT);
  vg_text(PAGE_NAMES[page], 468, 8, VG_BIG, 0xFF8A1F, VG_RIGHT);
  for (int t = 0; t < 7; t++) {
    int x = 8 + t * 66;
    vg_round(x, 40, 62, 26, 4, t == page ? 0x8A4A12 : 0x1C1D24);
    vg_text(PAGE_NAMES[t], x + 31, 45, VG_BOLD, t == page ? 0xFFFFFF : 0x9A9AA6, VG_CENTER);
  }
  {
    char line[64];
    line[0] = 0;
    scat(line, "CH ");
    scat2(line, drone_fund_name[fund_c]);
    scat2(line, drone_struct_name[applied_c >= 0 ? applied_c : struct_c]);
    if (applied_c >= 0 && applied_c != struct_c) { scat2(line, " staged "); scat2(line, drone_struct_name[struct_c]); }
    if (chmut_c) scat2(line, " (off)");
    vg_text(line, 12, 76, VG_MED, 0xD8D8DE, VG_LEFT);
    line[0] = 0;
    scat(line, "SO ");
    scat2(line, drone_solo_inst_name[(int)(pget(P_SOINST) + 0.5f)]);
    scat2(line, "  B:");
    scat2(line, S2_CH[(int)(pget(P_S2INST) + 0.5f)]);
    if (somut_c) scat2(line, " (off)");
    vg_text(line, 468, 76, VG_MED, 0xD8D8DE, VG_RIGHT);
  }
  {
    char nm[24], vl[40];
    for (int s = 0; s < 4; s++) {
      int x = 16 + s * 116;
      slot_name(page, s, nm);
      slot_value_text(page, s, vl);
      vg_text(nm, x, 112, VG_BOLD, 0x9A9AA6, VG_LEFT);
      vg_text(vl, x, 132, VG_BIG, 0xEDEDF0, VG_LEFT);
      vg_rect(x, 168, 100, 10, 0x23242E);
      float n01 = slot_norm(page, s);
      if (n01 < 0) n01 = 0; if (n01 > 1) n01 = 1;
      vg_rect(x, 168, (int)(100.0f * n01), 10, 0xFF8A1F);
      vibe_led_ring(VE_1 + s, n01, PARAMS[slot_param(page, s) >= 0 ? slot_param(page, s) : P_MASTER].min < 0.0f ? 1 : 0);
    }
    /* pads = chord (12 fundamentals + engage/subdiv/cab/mute); keyboard = Solo A | Solo B */
    {
      for (int p = 0; p < 16; p++) {
        int x = 12 + p * 29;
        uint32_t c;
        if (p < 12) c = (p == fund_c && !chmut_c) ? 0xFF8A1F : 0x3A2410;
        else if (p == 13) c = (int)(pget(P_SUBDIV) + 0.5f) == 2 ? 0xFF8A1F : 0x2A2D35;
        else if (p == 15) c = chmut_c ? 0x3A1A1A : 0x1E4A2E;
        else c = 0x2A2D35;
        vg_rect(x, 186, 26, 16, c);
      }
      for (int k = 0; k < 25; k++) {
        int x = 12 + k * 18;
        uint32_t c;
        if (k < 12) c = (k == akey_c && !somut_c) ? 0x3FA9F5 : 0x14202E;
        else c = (k - 12 == bkey_c && !bmut_c) ? 0x2FD5B5 : 0x0E2422;
        vg_rect(x, 210, 15, 26, c);
      }
      vg_text(page == 6 && bank_[6] == 4 ? ml_status : "PADS: CHORD   KEYS: SOLO A | SOLO B", 12, 240, VG_SMALL, page == 6 && bank_[6] == 4 ? 0xFF8A1F : 0x8A8A96, VG_LEFT);
    }
    /* F-key captions row (host also labels the buttons) */
    for (int f = 0; f < 6; f++) {
      int x = 8 + f * 78;
      vg_round(x, 254, 74, 26, 4, 0x17181F);
      vg_text(page == 6 && bank_[6] == 4 ? FCAP_EXT4[f] : FCAP[page][f], x + 37, 259, VG_BOLD, 0xC8C8D2, VG_CENTER);
    }
  }
  vibe_label(VB_K1, "SOUND"); vibe_label(VB_K2, "CHORD"); vibe_label(VB_K3, "SOLO");
  vibe_label(VB_K4, "FX"); vibe_label(VB_K5, "DRONE"); vibe_label(VB_K6, "EXT");
  for (int f = 0; f < 6; f++) vibe_label(VB_F1 + f, page == 6 && bank_[6] == 4 ? FCAP_EXT4[f] : FCAP[page][f]);
  for (int p = 0; p < 12; p++)
    vibe_led_pad(p, 0xFF8A1F, p == fund_c && !chmut_c ? 0.9f : 0.05f);
  vibe_led_pad(12, 0xFF8A1F, 0.15f);
  vibe_led_pad(13, 0xFF8A1F, (int)(pget(P_SUBDIV) + 0.5f) == 2 ? 0.85f : 0.12f);
  vibe_led_pad(14, 0xFF8A1F, 0.12f);
  vibe_led_pad(15, 0x38D977, chmut_c ? 0.06f : 0.85f);
  vf_begin();
  if (page == 3) {
    int cur = (int)(pget(P_SOINST) + 0.5f);
    vf_encoder(VE_1, 16, 112, 100, 66);
    for (int s = 1; s < 4; s++)
      vf_value(10 + s, 16 + s * 116, 112, 100, 66, &ipar_f[cur][ipar_bank + s - 1], 0.0f, 1.0f, 0.02f);
  } else {
    for (int s = 0; s < 4; s++) vf_encoder(VE_1 + s, 16 + s * 116, 112, 100, 66);
  }
  for (int f = 0; f < 6; f++) vf_key(VB_F1 + f, 8 + f * 78, 254, 74, 26);
  vf_end(0xFF8A1F);
}
