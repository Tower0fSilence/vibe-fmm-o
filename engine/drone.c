/* Vibe FM port of the FMM-O))) drone engine (from M-VAVE FM-1, MPL-2.0 family).
 * Changes vs FM-1 source: DRONE_SR -> g_sr (runtime rate), quarter-rate delay tap
 * follows g_sr, plat.h shim stubs the second core off (chord job runs inline). */
/* SPDX-License-Identifier: MPL-2.0
 * FMM-O))): drone engine v2. See drone.h for the graph; chord and solo are
 * separate instruments (the solo pitch never derives from the chord).
 * Timbres are parameterised profiles (waveform, lowpass, drive, detune scale,
 * attack, vibrato, noise, AM growl, two formant peaks for the solo voice) so
 * the 15 solo instruments and 9 chord instruments share one voice code.
 * Cabinet: real measured IRs (Jester Dyne Brutal Pack, CC0) converted by
 * tools/convert_ir.py into cab_ir_data.h: 512 taps @22050 Hz, decimated
 * to 256 taps @11025 Hz at boot (pair-averaged), onset-trimmed,
 * tapered, RMS-matched across slots, int16; pre-converted to float at boot.
 * See docs/IR_SOURCES.md. */
#include "drone.h"
#include "fastmath.h"
#include "plat.h"   /* Vibe port shim: PLAT_RAM_CODE/PLAT_FAR empty, cpu2 stubbed off (inline chord job) */
static float g_sr = 44100.0f;   /* Vibe port: runtime sample rate via drone_set_sr() */

/* RAM-path fastmath: exact copies of fm1-base fastmath.h's polynomials (MPL-2.0,
 * same project family), as always_inline locals. The linker keeps one outlined
 * XIP copy of fm_exp2f that RAM code cannot reach (call range), so the render
 * path must never call out of RAM for maths. Identical results to fm_* - these
 * are the same code, inlined at every site in this TU. */
/* NO union punning anywhere below: pi32 clang can keep the float member in
 * the FPU register across the int-member write and return stale bits
 * (host GCC evaluates the punned version correctly, device does not -
 * exp2/fabs/sqrt then silently return wrong values: wrong LP coeffs,
 * asymmetric tanh distortion. Hardware captures proved the divergence.) */
static __attribute__((always_inline)) inline float ram_fabsf(float x) { return x < 0.0f ? -x : x; }
static __attribute__((always_inline)) inline float ram_flushf(float x) { return (x < 1e-12f && x > -1e-12f) ? 0.0f : x; }   /* denormal guard (fm1-amb flushes per block too): decaying LP states must not crawl */
static __attribute__((always_inline)) inline float ram_floorf(float x)
{
    int32_t i = (int32_t)x;
    float f = (float)i;
    return f > x ? f - 1.0f : f;
}
/* exact powers of two for ram_exp2_nf scaling (was multiply loops up to 127 iterations,
 * hit on every tanh-exp2 in the amp paths) */
static const float RAM_POW2[129] = {
    5.421010862427522e-20f, 1.0842021724855044e-19f, 2.168404344971009e-19f, 4.336808689942018e-19f, 8.673617379884035e-19f, 1.734723475976807e-18f,
    3.469446951953614e-18f, 6.938893903907228e-18f, 1.3877787807814457e-17f, 2.7755575615628914e-17f, 5.551115123125783e-17f, 1.1102230246251565e-16f,
    2.220446049250313e-16f, 4.440892098500626e-16f, 8.881784197001252e-16f, 1.7763568394002505e-15f, 3.552713678800501e-15f, 7.105427357601002e-15f,
    1.4210854715202004e-14f, 2.842170943040401e-14f, 5.684341886080802e-14f, 1.1368683772161603e-13f, 2.2737367544323206e-13f, 4.547473508864641e-13f,
    9.094947017729282e-13f, 1.8189894035458565e-12f, 3.637978807091713e-12f, 7.275957614183426e-12f, 1.4551915228366852e-11f, 2.9103830456733704e-11f,
    5.820766091346741e-11f, 1.1641532182693481e-10f, 2.3283064365386963e-10f, 4.656612873077393e-10f, 9.313225746154785e-10f, 1.862645149230957e-09f,
    3.725290298461914e-09f, 7.450580596923828e-09f, 1.4901161193847656e-08f, 2.9802322387695312e-08f, 5.960464477539063e-08f, 1.1920928955078125e-07f,
    2.384185791015625e-07f, 4.76837158203125e-07f, 9.5367431640625e-07f, 1.9073486328125e-06f, 3.814697265625e-06f, 7.62939453125e-06f,
    1.52587890625e-05f, 3.0517578125e-05f, 6.103515625e-05f, 0.0001220703125f, 0.000244140625f, 0.00048828125f,
    0.0009765625f, 0.001953125f, 0.00390625f, 0.0078125f, 0.015625f, 0.03125f,
    0.0625f, 0.125f, 0.25f, 0.5f, 1.0f, 2.0f,
    4.0f, 8.0f, 16.0f, 32.0f, 64.0f, 128.0f,
    256.0f, 512.0f, 1024.0f, 2048.0f, 4096.0f, 8192.0f,
    16384.0f, 32768.0f, 65536.0f, 131072.0f, 262144.0f, 524288.0f,
    1048576.0f, 2097152.0f, 4194304.0f, 8388608.0f, 16777216.0f, 33554432.0f,
    67108864.0f, 134217728.0f, 268435456.0f, 536870912.0f, 1073741824.0f, 2147483648.0f,
    4294967296.0f, 8589934592.0f, 17179869184.0f, 34359738368.0f, 68719476736.0f, 137438953472.0f,
    274877906944.0f, 549755813888.0f, 1099511627776.0f, 2199023255552.0f, 4398046511104.0f, 8796093022208.0f,
    17592186044416.0f, 35184372088832.0f, 70368744177664.0f, 140737488355328.0f, 281474976710656.0f, 562949953421312.0f,
    1125899906842624.0f, 2251799813685248.0f, 4503599627370496.0f, 9007199254740992.0f, 1.8014398509481984e+16f, 3.602879701896397e+16f,
    7.205759403792794e+16f, 1.4411518807585587e+17f, 2.8823037615171174e+17f, 5.764607523034235e+17f, 1.152921504606847e+18f, 2.305843009213694e+18f,
    4.611686018427388e+18f, 9.223372036854776e+18f, 1.8446744073709552e+19f,
};
static __attribute__((always_inline)) inline float ram_exp2_nf(int32_t n, float f)
{
    float p;
    if (n < -126)
        return 0.0f;
    p = 1.534580891e-04f;
    p = p * f + 1.339993158e-03f;
    p = p * f + 9.618488972e-03f;
    p = p * f + 5.550328776e-02f;
    p = p * f + 2.402264689e-01f;
    p = p * f + 6.931472057e-01f;
    p = p * f + 1.0f;
    if (n >= -64 && n <= 64) p *= RAM_POW2[n + 64];   /* exact scaling (powers of two are exact in binary FP) */
    else if (n > 0) p *= RAM_POW2[128] * RAM_POW2[n];   /* n in 65..127: 2^64 * 2^(n-64), index n = (n-64)+64 */
    else p *= RAM_POW2[0] * RAM_POW2[n + 128];          /* n in -126..-65 */
    return p;
}
static __attribute__((always_inline)) inline float ram_exp2f(float x)
{
    float fl;
    if (x < -126.0f)
        return 0.0f;
    if (x > 127.0f)
        x = 127.0f;
    fl = ram_floorf(x + 0.5f);
    return ram_exp2_nf((int32_t)fl, x - fl);
}
static __attribute__((always_inline)) inline float ram_tanhf(float x)
{
    float a = ram_fabsf(x), e, r;
    if (a < 0.0004f)
        return x;
    if (a < 0.5f) {
        float z = x * x;
        return x * (1.0f + z * (-0.333333333f + z * (0.133333333f + z * (-0.0539682540f + z * (0.0218694885f +
                    z * (-0.00886323552f + z * 0.00359212803f))))));
    }
    if (a > 9.0f)
        return x > 0.0f ? 1.0f : -1.0f;
    e = ram_exp2f(2.0f * FM_LOG2E * a);
    r = 1.0f - 2.0f / (e + 1.0f);
    return x > 0.0f ? r : -r;
}
static __attribute__((always_inline)) inline float ram_sin_pi(float x)
{
    float x2 = x * x, p;
    p = 1.345176048e-10f;
    p = p * x2 - 2.467706523e-08f;
    p = p * x2 + 2.752946668e-06f;
    p = p * x2 - 1.984015614e-04f;
    p = p * x2 + 8.333310417e-03f;
    p = p * x2 - 1.666666459e-01f;
    p = p * x2 + 9.999999946e-01f;
    return p * x;
}
static __attribute__((always_inline)) inline float ram_wrap_pi(float x)
{
    float k = ram_floorf(x * (1.0f / FM_TWO_PI) + 0.5f);
    return ((x - k * 6.28125f) - k * 1.9353071693331003e-3f) - k * 1.0253131561401567e-11f;
}
static __attribute__((always_inline)) inline float ram_sinf(float x) { return ram_sin_pi(ram_wrap_pi(x)); }
static __attribute__((always_inline)) inline float ram_cosf(float x)
{
    float r = ram_wrap_pi(x) + 0.5f * FM_PI;
    if (r >= FM_PI)
        r -= FM_TWO_PI;
    return ram_sin_pi(r);
}
static __attribute__((always_inline)) inline float ram_sqrtf(float x)
{
    float y, scale = 1.0f;
    if (x <= 0.0f)
        return 0.0f;
    while (x >= 4.0f) { x *= 0.25f; scale *= 2.0f; }   /* scale to [0.25, 4): seed by linear approx */
    while (x < 0.25f) { x *= 4.0f; scale *= 0.5f; }
    y = 0.5f + 0.5f * x;   /* sqrt([1,4)) seed-ish; Newton converges in 4 iterations from here */
    y = y * (1.5f - 0.5f * x * y * y);
    y = y * (1.5f - 0.5f * x * y * y);
    y = y * (1.5f - 0.5f * x * y * y);
    y = y * (1.5f - 0.5f * x * y * y);
    return y * scale;
}
#define fm_exp2f ram_exp2f
#define fm_sinf ram_sinf
#define fm_cosf ram_cosf
#define fm_tanhf ram_tanhf
#define fm_sqrtf ram_sqrtf
#define fm_fabsf ram_fabsf

/* Chord name on screen/speech = fundamental name + structure suffix. */
const char *const drone_fund_name[DRONE_NFUND] = {
    "E", "F", "F#", "G", "G#", "A", "A#", "B", "C", "C#", "D", "D#",
};
const char *const drone_struct_name[DRONE_NSTRUCT] = {
    "5", "m", "mpent", "phr", "blues", "m7b5",
    "mb5", "5b5", "dor", "sus4", "sus2", "-Yo5",
    "-Yo", "-In", "dim", "aug", "m#5", "7b5",
    "-Yo9", "m9", "m13", "maj9", "maj7#11", "-Clus1",
    "-In5", "7#9", "7b9", "maj#11", "7#5", "maj9#11",
    "quart", "m11", "-Clus2", "-Clus3", "wtone", "clus",
};
const char *const drone_struct_cat[DRONE_NSTRUCT] = {
    "DOOM METAL", "DOOM METAL", "STONER", "SLUDGE", "SLUDGE", "DOOM METAL",
    "DOOM METAL", "DOOM METAL", "STONER", "DOOM METAL", "SPIRITUAL", "GAGAKU",
    "GAGAKU", "GAGAKU", "DEATH METAL", "DEATH METAL", "DOOM METAL", "DOOM METAL",
    "GAGAKU", "DOOM JAZZ", "DOOM JAZZ", "DOOM JAZZ", "DOOM JAZZ", "GAGAKU",
    "GAGAKU", "PSYCH", "PSYCH", "PROG", "PROG", "SPIRITUAL",
    "FUSION", "FUSION", "GAGAKU", "GAGAKU", "FREE JAZZ", "FREE JAZZ",
};
const char *const drone_cab_name[DRONE_NCAB] = {
    "COOKIE MONSTER", "OCTOBER 32TH", "KITTEN SLAYER",
    "KAIJU TAMER", "WORLD COLLIDER", "BIG BUBBA",
};
const char *const drone_chord_inst_name[DRONE_NCHORD_INST] = {
    "SLUDGE", "E.BASS", "PAD", "SUNN GTR", "FUZZ GTR", "SHO PAD", "ORG PAD", "BLACK ONE", "LIFE METAL", "STONER", "FUNERAL",
};
const char *const drone_solo_inst_name[DRONE_NSOLO_INST] = {
    "HARP", "E.BASS", "CELLO", "BAR.SAX", "GROWL", "BASSOON", "SUNN BOW",
    "TREM PICK", "FUZZ DOOM", "ORGAN", "SITAR", "SCREAM",
    "ANGEL CHOIR", "ETHEREAL", "MDB CLEAN",
};

/* structure (voicing) intervals above the fundamental, per structure */
static const int8_t STRUCT_OFF[DRONE_NSTRUCT][4] = {
    {0, 7, 12, 19}, {0, 3, 7, 12}, {0, 3, 5, 7}, {0, 1, 3, 7},
    {0, 3, 6, 7}, {0, 3, 6, 10}, {0, 3, 6, 12}, {0, 6, 7, 12},
    {0, 3, 7, 14}, {0, 5, 7, 12}, {0, 2, 7, 12}, {0, 2, 7, 12},
    {0, 2, 9, 12}, {0, 2, 3, 10}, {0, 3, 6, 9}, {0, 4, 8, 12},
    {0, 3, 8, 12}, {0, 6, 10, 18}, {0, 2, 4, 9}, {0, 3, 10, 14},
    {0, 3, 10, 21}, {0, 4, 7, 14}, {0, 4, 11, 18}, {0, 1, 7, 12},
    {0, 1, 7, 10}, {0, 4, 10, 15}, {0, 4, 7, 13}, {0, 4, 7, 18},
    {0, 4, 8, 10}, {0, 4, 11, 18}, {0, 5, 10, 15}, {0, 3, 10, 17},
    {0, 2, 6, 12}, {0, 1, 2, 5}, {0, 2, 4, 6}, {0, 1, 2, 7},
};   /* 36 voicings ordered by doom-metal usage (power/minor doom first, free-jazz clusters last) */   /* Yo5 Yo In Yo9 Clus1 In5 Clus2 Clus3 - doom usage order */
/* per-chord-timbre playback offset on the shared sample (E.BASS plays it an octave down) */
static const int8_t CHORD_INST_OFF[DRONE_NCHORD_INST] = {0, -12, 12, -12, 0, 0, 12, 0, 12, 0, 12};   /* FUNERAL up an octave (separates register from SLUDGE) */   /* per-timbre register: shifts the whole spectrum between timbres (EGTR/FUZZ/SHO/BLACK at pitch, EBASS/SUNN down, PAD/ORG/LIFE up) */
static const float CHORD_GAIN[5] = {0.58f, 0.55f, 0.60f, 0.52f, 0.46f};   /* sub down, upper voices up: note separation (was single-note blur) */
/* Each solo instrument plays in its own register: semitone offset on the
 * fixed B3 key base (bass family down an octave, hichiriki/ryuteki up one). */
static const int8_t SOLO_SEMI_OFF[DRONE_NSOLO_INST] = {
    0, -12, -12, -6, -12, -12, 0,    /* E.GUITAR E.BASS CELLO BAR.SAX GROWL BASSOON SUNN BOW (sax: actual bari register) */
    0, -12, 0, -12, 12,             /* TREM PICK FUZZ DOOM ORGAN SITAR SCREAM (fuzz doom: riff register, not lead) */
    12, 0, -12,                      /* ANGEL CHOIR (soprano register) ETHEREAL MDB CLEAN (down-tuned guitar register, Your River) */
};
/* Karplus-Strong plucked voices: excitation brightness (finger dark -> pick bright)
 * and loop damping (sustain length), per instrument */
static const uint8_t SOLO_KS[DRONE_NSOLO_INST] = {1, 1, 0, 0, 0, 0, 0, 1, 1, 0, 1, 0, 0, 0, 1};
/* sustained wave body blended under KS pluck voices: the KS supplies the
 * picked attack and natural harmonic decay, the wave body drones indefinitely
 * while the key is held (EBow/sustainiac guitar practice). Hardware verdict:
 * pure KS reads as "really long sustain, no drone" - this is the drone layer. */
static const float SOLO_DRONE_BLD[DRONE_NSOLO_INST] = {
    0.08f, 0.20f, 0, 0, 0, 0, 0, 0.20f, 0.30f, 0, 0.06f, 0, 0, 0, 0.22f,   /* HARP drone body down (natural decay) */   /* HARP EBASS .. TREM FUZZ .. SITAR(drone body nearly off: natural decay) .. MDB */
};
static const float SOLO_KS_DAMP[DRONE_NSOLO_INST] = {
    0.9975f, 0.9975f, 0, 0, 0, 0, 0, 0.995f, 0.9985f, 0, 0.992f, 0, 0, 0, 0.9970f,   /* FUZZ DOOM (idx8): near-infinite sustain - fuzz compression wall, not a decaying pluck; MDB CLEAN (idx14): longer natural ring than E.GUITAR */
};
/* per-instrument loudness compensation (solo): measured RMS at the same key
 * on host, factory panels; every solo instrument normalised to the median
 * (spread was 11 dB: TREM/MDB/EGTR quiet, FUZZ/SCREAM hot). Removed
 * instruments (1,4,5) keep unity (unreachable). */
static const float SOLO_POSTGAIN[DRONE_NSOLO_INST] = {
    3.52f, 1.0f, 0.60f, 0.94f, 1.0f, 1.0f, 0.70f, 3.90f, 0.41f, 1.06f, 1.26f, 0.78f, 1.56f, 0.69f, 2.43f,   /* re-normalised after 3-stage saturation (host) */
};
/* KS delay lines stored int16: frees RAM vs float lines. Air ring keeps the
 * old scale-6000 sat16; KS buffers use sat16ks at scale 20000 (finer-grained:
 * the 1/6000 staircase through the saturating amp read as crackle/grit on
 * sustained LF drones, worse at high SAT - hardware report). */
static __attribute__((always_inline)) inline int16_t sat16(float v)
{
    int32_t q = (int32_t)(v * 6000.0f);
    if (q > 32767) q = 32767;
    if (q < -32768) q = -32768;
    return (int16_t)q;
}
static __attribute__((always_inline)) inline int16_t sat16ks(float v)   /* KS lines: scale 20000 (clip at +-1.64, loop signals stay well under) */
{
    int32_t q = (int32_t)(v * 20000.0f);
    if (q > 32767) q = 32767;
    if (q < -32768) q = -32768;
    return (int16_t)q;
}
#define SOLO_KS_N 768
static int16_t ks_buf[2][SOLO_KS_N];
static float ks_wr[2];
/* solo release tail: the previous note, snapshot at retarget, rings under
 * the new note and decays (legato overlap, as on strings/amps) */
static int16_t tks_buf[2][SOLO_KS_N];
static float tks_wr[2];
static float tail_phase[2], tail_lp[2], tail_dt[2], tail_per[2];
static float tail_gain;
static int tail_inst;
static uint8_t tail_on, solo_started;
static uint32_t render_samp_total, tail_last_samp;
static uint8_t tail_last_valid;
/* duophonic solo: held-key tracking + second voice (the tail snapshot held sustained) */
static uint32_t solo_held;
static int slot1_idx = -1;
static uint8_t tail_held, glide_mode, duo_on = 1;
static float main_gain = 1.0f, main_gain_tgt = 1.0f;
static float fuzz_sub_phase;   /* FUZZ DOOM clean sub layer (EW rule: fundamental protected under the fuzz) */
static float chorus_phase;     /* MDB CLEAN chorus LFO (0.85 Hz detune sweep) */
/* solo delay: mono ring at half rate (22050 Hz), tapped post-cabinet */
#define DLY_N 4851u   /* 0.44 s max at quarter rate (11025 Hz) */
static float dly_buf[DLY_N];   /* Vibe port: float ring (was int16 scale 9000) */
static uint32_t dly_wr;
static float dly_lp, dly_in_acc, dly_tap_cur;
static uint8_t dly_phase;
static const float SOLO_TAIL_TAU[DRONE_NSOLO_INST] = {
    1.4f, 1.8f, 2.5f, 1.2f, 0.8f, 1.8f,
    2.5f, 1.2f, 1.2f, 2.0f, 2.2f, 0.8f,
    2.2f, 2.8f, 3.2f,
};  /* EGTR EBASS CELLO SAX GROWL BASSOON / SUNN BOW TREM FUZZ ORGAN SITAR SCREAM / ANGEL CHOIR ETHEREAL MDB CLEAN (longest ring: arpeggio notes overlap) */
/* per-instrument pitch glide rates (Hz) and sympathetic-resonance amounts */
static const float SOLO_GLIDE[DRONE_NSOLO_INST] = {
    9.0f, 7.0f, 2.5f, 5.0f, 3.0f, 5.0f, 1.2f,   /* E.GUITAR E.BASS CELLO BAR.SAX GROWL BASSOON SUNN BOW */
    9.0f, 6.0f, 3.0f, 7.0f, 4.0f,               /* TREM PICK FUZZ DOOM ORGAN SITAR SCREAM */
    2.5f, 1.5f, 9.0f,                           /* ANGEL CHOIR ETHEREAL MDB CLEAN (string retarget like E.GUITAR) */
};
static const float SOLO_SYMP[DRONE_NSOLO_INST] = {
    0.20f, 0.05f, 0.18f, 0.05f, 0.0f, 0.06f, 0.10f,
    0.10f, 0.08f, 0.04f, 0.45f, 0.0f,
    0.12f, 0.06f, 0.16f,
};   /* MDB CLEAN last: clean-guitar body resonance bloom */

/* waveform codes */
enum { WV_SAW = 0, WV_SQUARE = 1, WV_TRI = 2, WV_SINE_SAW = 3, WV_SAW_SQUARE = 4 };

typedef struct {
    float lp_hz, drive, det_scale;
    int wave;
    float atk_tau, atk_start, sub_scale;
    float vib_cents, vib_hz, noise;
    float am_depth, am_hz;
    float f1_hz, f1_db, f1_q, f2_hz, f2_db, f2_q;
} prof_t;

static const prof_t CHORD_PROF[DRONE_NCHORD_INST] = {
    /* lp, drive, det, wave, atk_tau, atk_start, sub, vib_c, vib_hz, noise(pick), am_d, am_hz, formants... */
    {3400, 1.65f, 1.40f, WV_SAW,      0.08f, 0.90f, 0.90f, 0, 5, 0.30f, 0, 0, 600, -6, 1.0f, 2500, 8, 1.2f},   /* SLUDGE (Crowbar ref): Randall voicing - mid scoop, bass weight (interstage), presence */
    {550,  1.50f, 0.45f, WV_SINE_SAW, 0.12f, 0.80f, 1.45f, 0, 5, 0.15f, 0, 0, 1000, 0, 1, 1000, 0, 1},   /* E.BASS: drive up (was clean even at full SAT after headroom cut) */
    {200,  0.85f, 2.20f, WV_TRI,      2.20f, 0.12f, 1.60f, 0, 5, 0.00f, 0, 0, 350, 10, 1.0f, 140, -6, 1.0f},   /* PAD: mid-low pad (formant 350 up / 140 down), sub-heavy; drive up */
    {120,  1.05f, 1.40f, WV_SAW,      1.30f, 0.30f, 1.00f, 0, 5, 0.18f, 0, 0, 70, 12, 0.7f, 220, -14, 1.0f},  /* SUNN GTR: sub-band wall (formant boost 70 / cut 220), wide beating, slow bloom; drive up */
    {1500, 1.80f, 0.90f, WV_SQUARE,   0.15f, 0.85f, 1.50f, 0, 5, 0.25f, 0, 0, 140, 10, 1.0f, 1600, 9, 1.0f},  /* FUZZ GTR (Electric Wizard + Melvins ref): EW sagging fuzz wall with Buzz Osborne pick articulation/bite */
    {750,  1.00f, 2.00f, WV_TRI,      2.20f, 0.05f, 0.90f, 0, 5, 0.00f, 0, 0, 1000, 0, 1, 1000, 0, 1},  /* SHO PAD: aitake breath, te-utsuri slow; drive up slightly */
    {1600, 1.30f, 1.60f, WV_TRI,      0.50f, 0.35f, 0.95f, 0, 5, 0.00f, 0.28f, 6.2f, 800, 8, 1.0f, 1600, 8, 1.0f},  /* ORG PAD (Hammond rock ref): driven, Leslie-pulse AM 6.2 Hz, percussive swell */
    {7500, 1.30f, 1.30f, WV_SAW,      0.04f, 0.85f, 0.15f, 0, 5, 0.35f, 0.32f, 12.5f, 500, -10, 1.0f, 5200, 18, 1.4f},  /* BLACK ONE (Emperor ref): bass thinned again (sub 0.15, drive down) */
    {3000, 0.65f, 0.90f, WV_SAW,      1.10f, 0.18f, 1.60f, 0, 5, 0.15f, 0, 0, 500, 8, 1.0f, 2600, 9, 1.0f},  /* LIFE METAL (SUNN-O))) ref): cleaner/heavier/focused drone, soft strike */
    {1500, 1.20f, 1.20f, WV_SAW,      0.45f, 0.50f, 1.30f, 0, 5, 0.18f, 0, 0, 180, 12, 1.0f, 900, 6, 1.0f},   /* STONER (Sleep ref): huge low body, warm edge-of-breakup, slow bloom */
    {2600, 0.85f, 1.80f, WV_SAW,      1.20f, 0.25f, 0.80f, 0, 5, 0.10f, 0, 0, 500, 10, 1.0f, 1600, 4, 1.0f},  /* FUNERAL (Funeral band ref): midrange lament, darker/less sub than LIFE, wide detune */
};
static const prof_t SOLO_PROF[DRONE_NSOLO_INST] = {
    {5000, 1.00f, 0.00f, WV_SAW, 0.03f, 0.85f, 1.00f, 0, 5.5f, 0.00f, 0.00f, 0, 500, 0, 1, 2400, 0, 1},   /* HARP: bright pluck, resonant body (500/2400 formant anchors), fast nail attack */
    {5000, 1.00f, 0.00f, WV_SINE_SAW, 0.10f, 0.85f, 1.20f, 0, 4.5f, 0.00f, 0.00f, 0, 250, 0, 1, 900, 0, 1},   /* E.BASS: clean factory base */
    {5000, 1.00f, 0.00f, WV_SAW, 0.35f, 0.20f, 0.90f, 0, 5.0f, 0.00f, 0.00f, 0, 450, 0, 1, 2400, 0, 1},   /* CELLO (atk_start up: attack nearer sustain) */
    {5000, 1.00f, 0.00f, WV_SINE_SAW, 0.10f, 0.30f, 0.80f, 0, 5.0f, 0.00f, 0.00f, 85.0f, 1000, 0, 1, 2100, 0, 1},   /* BAR.SAX (atk_tau sped: attack was -10 dB under sustain) */
    {5000, 1.00f, 0.00f, WV_SAW_SQUARE, 0.10f, 0.40f, 0.70f, 0, 6.0f, 0.00f, 0.00f, 27, 700, 0, 1, 1150, 0, 1},   /* GROWL: clean factory base */
    {5000, 1.00f, 0.00f, WV_SAW, 0.22f, 0.12f, 0.80f, 0, 4.8f, 0.00f, 0.00f, 5.0f, 600, 0, 1, 1400, 0, 1},   /* BASSOON: saw reed through nasal formants (factory panels), slow breath AM */
    {5000, 1.00f, 0.00f, WV_SAW, 0.80f, 0.22f, 0.90f, 0, 4.5f, 0.00f, 0.00f, 0, 1200, 0, 1, 1000, 0, 1},   /* SUNN BOW (atk_start up) */
    {5000, 1.00f, 0.00f, WV_SAW, 0.06f, 0.90f, 1.00f, 0, 5.5f, 0.00f, 0.00f, 11, 1000, 0, 1, 1000, 0, 1},   /* TREM PICK: clean factory base */
    {5000, 1.00f, 0.00f, WV_SQUARE, 0.08f, 0.85f, 1.10f, 0, 5.0f, 0.00f, 0.00f, 19, 350, 0, 1, 1800, 0, 1},   /* FUZZ DOOM: low formant 350 (factory panels: dark LP, wide detune) */
    {5000, 1.00f, 0.00f, WV_SINE_SAW, 0.30f, 0.15f, 0.85f, 0, 4.0f, 0.00f, 0.00f, 0, 500, 0, 1, 2800, 0, 1},   /* ORGAN: clean factory base */
    {5000, 1.00f, 0.00f, WV_SAW, 0.04f, 0.90f, 0.70f, 0, 5.0f, 0.00f, 0.00f, 9, 2800, 0, 1, 4200, 0, 1},   /* SITAR: clean factory base */
    {5000, 1.00f, 0.00f, WV_SAW_SQUARE, 0.30f, 0.40f, 0.70f, 0, 6.5f, 0.00f, 0.00f, 53, 2600, 0, 1, 3400, 0, 1},   /* SCREAM (atk_start up) */
    {3400, 0.70f, 0.80f, WV_SINE_SAW, 0.85f, 0.18f, 0.80f, 20, 5.0f, 0.02f, 0.30f, 0.2f, 730, 0, 1, 1090, 0, 1},   /* ANGEL CHOIR (atk_start up a touch) */
    {1600, 0.65f, 1.20f, WV_TRI,      1.40f, 0.15f, 0.90f, 8, 4.5f, 0.03f, 0.25f, 0.13f, 500, 0, 1, 1400, 0, 1},   /* ETHEREAL (atk_start up a touch) */
    {5000, 1.00f, 0.00f, WV_SAW, 0.18f, 0.35f, 1.00f, 0, 4.8f, 0.00f, 0.00f, 0, 750, 0, 1, 2400, 0, 1},   /* MDB CLEAN: clean factory base (neck formants 750/2400; slow bloom onset, fingerpicked Cry of Mankind ref) */
};

/* Per-instrument attacks (docs/SOUND_PROFILES.md section 9): transient noise
 * burst level + decay tau, brightness boost while the burst rings, pitch
 * scoop (cents, settles to 0) and pluck decay to a sustain level. */
typedef struct { float burst, burst_tau, bright, scoop_c, scoop_tau, decay_to, decay_tau, rise_tau; } atk_t;
/* live solo profile: clean factory row shaped by the per-instrument FX-page panels */
static prof_t solo_live;
static uint8_t solo_ipar[7];
static const atk_t SOLO_ATK[DRONE_NSOLO_INST] = {
    {0.25f, 0.025f, 0.7f, 0.0f, 0.05f, 0.85f, 0.90f, 0.004f},   /* HARP: soft nail transient, long natural ring */
    {0.40f, 0.030f, 0.6f, -4.0f, 0.08f, 0.80f, 0.35f, 0.010f},   /* E.BASS */
    {0.80f, 0.060f, 0.5f, -10.0f, 0.12f, 1.00f, 0.20f, 0.030f},   /* CELLO (burst up: attack was under sustain) */
    {0.90f, 0.025f, 0.4f, -14.0f, 0.09f, 1.00f, 0.20f, 0.012f},   /* BAR.SAX (burst up: attack was -12 dB under sustain) */
    {0.80f, 0.080f, 0.3f, 50.0f, 0.45f, 1.00f, 0.20f, 0.020f},   /* GROWL: grunt onset, pitch falls +50c and locks (supraglottic ~77 Hz under perceived pitch) */
    {0.25f, 0.025f, 0.3f, -12.0f, 0.10f, 1.00f, 0.20f, 0.015f},   /* BASSOON */
    {0.25f, 0.300f, 0.1f, -8.0f, 0.40f, 1.00f, 0.20f, 0.150f},   /* SUNN BOW (burst up a touch) */
    {0.45f, 0.020f, 1.0f, -6.0f, 0.05f, 0.80f, 0.25f, 0.004f},   /* TREM PICK */
    {0.50f, 0.025f, 0.4f, -5.0f, 0.08f, 0.97f, 0.25f, 0.008f},   /* FUZZ DOOM: settle to sustaining wall (decay_to 0.97) */
    {0.05f, 0.030f, 0.1f, 0.0f, 0.05f, 1.00f, 0.20f, 0.020f},   /* ORGAN */
    {0.70f, 0.050f, 1.4f, -4.0f, 0.05f, 0.62f, 0.70f, 0.006f},   /* SITAR */
    {1.00f, 0.050f, 0.5f, 25.0f, 0.18f, 1.00f, 0.20f, 0.015f},   /* SCREAM (burst up: attack under sustain) */
    {0.06f, 0.300f, 0.2f, 0.0f, 0.10f, 1.00f, 0.20f, 0.250f},   /* ANGEL CHOIR: breathy swell, no transient */
    {0.04f, 0.400f, 0.1f, 0.0f, 0.10f, 1.00f, 0.20f, 0.400f},   /* ETHEREAL: slow bloom */
    {0.16f, 0.035f, 0.15f, -10.0f, 0.10f, 0.80f, 1.40f, 0.012f},   /* MDB CLEAN: finger-soft attack (Cry of Mankind ref: low burst, bright ~off so LP stays rolled, slow onset) */
};
static const atk_t CHORD_ATK[DRONE_NCHORD_INST] = {
    {1.00f, 0.015f, 1.2f, 0.0f, 0.05f, 1.00f, 0.20f, 0.004f},   /* E.GUITAR */
    {0.70f, 0.030f, 0.5f, 0.0f, 0.05f, 1.00f, 0.20f, 0.008f},   /* E.BASS */
    {0.08f, 0.500f, 0.1f, 0.0f, 0.05f, 1.00f, 0.20f, 0.200f},   /* PAD */
    {0.35f, 0.300f, 0.4f, 0.0f, 0.05f, 1.00f, 0.20f, 0.100f},   /* SUNN GTR */
    {0.90f, 0.020f, 0.8f, 0.0f, 0.05f, 1.00f, 0.20f, 0.004f},   /* FUZZ GTR */
    {0.04f, 0.800f, 0.05f, 0.0f, 0.05f, 1.00f, 0.20f, 0.300f},   /* SHO PAD */
    {0.06f, 0.600f, 0.08f, 0.0f, 0.05f, 1.00f, 0.20f, 0.250f},   /* ORG PAD */
    {0.80f, 0.020f, 1.0f, 0.0f, 0.05f, 1.00f, 0.20f, 0.004f},   /* BLACK ONE */
    {0.35f, 0.025f, 1.1f, 0.0f, 0.05f, 1.00f, 0.20f, 0.004f},   /* LIFE METAL (strike softened: amp bloom, not pick attack) */
    {0.80f, 0.020f, 0.9f, 0.0f, 0.05f, 1.00f, 0.20f, 0.010f},   /* STONER */
    {0.45f, 0.040f, 0.6f, 0.0f, 0.05f, 1.00f, 0.20f, 0.060f},   /* FUNERAL */
};

typedef struct {
    float phase;    /* 0..1 (sub sine + solo oscillators) */
    float lp;       /* voice lowpass state */
    float semi;     /* current (gliding) semitone position */
    float spos;     /* chord sample playback position (source samples) */
} voice_t;

static voice_t chord_v[5], solo_v[3];
static int fund_idx, struct_idx;
static int chord_inst, solo_inst, sub_down = 1;    /* sub oscillator: 1 = f/2, 2 = f/4 */
static int solo_key_idx, solo_oct;
static float solo_vib_env, solo_env, chord_env, pick_env;
static float strike_env;   /* picked-chord bloom on the voices themselves (guitar timbres) */
static uint8_t chord_started;
static float atk_burst, atk_burst2, atk_scoop, atk_decay;   /* per-note attack envelopes (solo): burst = rise x decay */
static float fade_ch = 1.0f, fade_so = 1.0f;   /* same-key fade-out gains (1 = sounding) */
static uint8_t chord_muted, solo_muted;
static float atk_hum_burst = 1.0f, atk_hum_bright = 1.0f, atk_det_jit = 0.0f, atk_lp_jit = 1.0f;   /* round-robin humanisation */
static float symp_ph2, symp_ph3, symp_ph4, symp_env;   /* sympathetic resonance partials */
static float jit_c, jit_a;   /* growl/scream pitch + amplitude jitter (OU walks) */
static drone_params_t par, par_tgt;
/* generative chord evolution state (see drone.h) */
static float hold_sec;                     /* time since the chord was set */
static float gen_ph[3];                    /* long LFO phases, periods 47/83/131 s */
static float drift_det, drift_lp, drift_drv;         /* OU random walks, unit-ish */
static float bow_ph[5];                              /* per-voice bow phases (slow swell) */
static float org_ph;                                 /* ORG Leslie rotation phase */
/* (BLACK tremolo-pick retrigger removed: buffer refills caused LF clicks - see commit history) */
static float sax_hum_ph;                             /* BAR.SAX growl hum phase */
static float scream_ph;                              /* SCREAM false-cord AM phase */
static uint32_t bow_rng_state = 0x2545F491u ^ 0xB04Du;   /* core-1 bow-noise RNG (local, no FAR call) */
static float drift_amp[5];                           /* per-voice amplitude wander */
static float gen_ph_slow[3];                         /* 13/23/37 s swell LFO phases */
static float drift_cents[5];               /* per-voice tuning drift, cents */
static int gen_delta[2];                   /* generative steps for chord voices 3,4 */
static uint32_t gen_timer;                 /* samples until the next voicing step */
static float air_eff_cur;                  /* effective air feedback, for the UI/tests */
static float fb_phase;                     /* feedback fade cycle position 0..2 (in, out) */
static float env_well, sag, sag_so, trem_phase;
static float spk_hp_l, spk_hp_r;   /* stereo speaker highpass (per-section pan) */
static float vib_phase_g, am_phase_g;
static float ch_am_phase;   /* chord tremolo AM (BLACK ONE) */
static float ch_post_lp;    /* per-timbre post-clip lowpass state */
static float clip_lp_ch, clip_lp_ch2, post_lp_ch, post_lp_ch2, ch_hp_lp, ch_mid_lp, oct_dc;    /* chord pre-clip 2-pole LP + post-tanh anti-alias states (core 2) */
static float ch_pres_lp, ch_pres_lp2;    /* chord post-clip presence-shelf LP states (core 2) */
static float clip_lp_so, clip_lp_so2, post_lp_so, post_lp_so2, so_mid_lp;    /* solo pre-clip 2-pole LP + post-tanh anti-alias states (core 1) */
static float air_lp_l, air_lp_r, level_env;
#define AIR_FIXED 0.22f   /* internal room-air amount (K3 density scales it); reduced: air wash dominated the E.BASS drone (user report) */
static uint32_t rng_state = 0x2545F491u;
#define AIR_N 4096u
static float air_buf[2][AIR_N];   /* Vibe port: float ring (FM-1 int16 scale 6000: staircase crackle as air feedback rises) */
static uint32_t air_w;

/* feedback-delay-network reverb (replaces granular, lighter on core 1 and
 * in RAM): one tank at quarter rate (11025 Hz) - 4 delay lines (197/211/233/
 * 251 samples) with per-line damping, Hadamard mixing, 2 series-allpass
 * input diffuser, stereo taps. Three sends feed it: chord (job buffer),
 * solo (pass temps), master mix (small fixed send). Panel knobs remapped:
 * SIZE -> feedback decay, DAMP -> line damping, DENSITY -> diffuser amount,
 * PITCH/SPREAD unused by the tank (fields kept for panel compatibility). */
static float fdn_line[4][256];
static float fdn_damp[4];
static float fdn_ap1x[53], fdn_ap1y[53], fdn_ap2x[29], fdn_ap2y[29];
static uint32_t fdn_wr;
static uint8_t fdn_ph;
static float fdn_acc, fdn_out_l, fdn_out_r;
static float rev_up_l1, rev_up_l2, rev_up_r1, rev_up_r2;
static float rev_gate;
static uint8_t fdn_cleared;

/* solo formant biquads (state x1 x2 y1 y2 per section) */
typedef struct { float b0, b1, b2, a1, a2; } biquad_t;
static biquad_t form_bq[2];
static float form_st[2][4];
static uint8_t form_active;   /* both formant gains 0 dB -> identity, skip the biquads (CPU) */

#include "cab_ir_data.h"   /* int16 real IRs (CC0 Jester Dyne) */
#include "chord_sample_data.h"   /* int16 EBow guitar loop (CC0), see docs/SAMPLE_SOURCES.md */
#include "attack_sample_data.h"   /* int16 real attack transients (CC0/public domain), docs/SAMPLE_SOURCES.md */
static float cab_ir[DRONE_NCAB][DRONE_CAB_TAPS];
typedef struct {
    float hist[DRONE_CAB_TAPS];
    float out_cur, fade;
    float d1a, d1b, d2a, d2b;   /* cascaded [1,2,1] halfband decimation shift states */
    float up1, up2, up_c;       /* reconstruction ZOH + 2-pole LP states/coeff */
    uint32_t pos, quiet;   /* decimated steps since last nonzero input (conv skip when flushed) */
    uint8_t phase, phase2;
    int idx, prev;
} cabst_t;
static cabst_t cab_ch, cab_so;   /* per-section cabinet state: chord IR, solo IR */

/* ---------------------------------------------------------------- helpers --- */
static __attribute__((always_inline)) inline float lp_coeff(float hz) { return 1.0f - fm_exp2f(-6.2831853f * hz / g_sr * 1.442695f); }
static __attribute__((always_inline)) inline float tau_coeff(float tau) { return lp_coeff(1.0f / (6.2831853f * tau)); }

static float rng_noise(void)   /* bipolar white, for pick/bow/breath */
{
    uint32_t x = rng_state;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    rng_state = x;
    return (float)((int32_t)(x >> 1)) * (1.0f / 1073741824.0f) - 1.0f;
}
#define rng_noise() PLAT_FAR(rng_noise)()   /* stays XIP (UI-context setters call it too): every call in this TU goes through a FAR pointer (ram_code_allow) */

static PLAT_RAM_CODE float saw_blep(float phase, float dt)
{
    float y = 2.0f * phase - 1.0f;
    if (phase < dt) {
        float t = phase / dt;
        y += t + t - t * t - 1.0f;
    } else if (phase > 1.0f - dt) {
        float t = (phase - 1.0f) / dt;
        y += t + t + t * t + 1.0f;
    }
    return y;
}

static PLAT_RAM_CODE float square_blep(float phase, float dt)
{
    float y = (phase < 0.5f) ? 1.0f : -1.0f;
    float t;
    if (phase < dt) { t = phase / dt; y += t + t - t * t - 1.0f; }
    else if (phase > 1.0f - dt) { t = (phase - 1.0f) / dt; y += t + t + t * t + 1.0f; }
    {
        float p2 = phase + 0.5f; if (p2 >= 1.0f) p2 -= 1.0f;
        if (p2 < dt) { t = p2 / dt; y -= t + t - t * t - 1.0f; }
        else if (p2 > 1.0f - dt) { t = (p2 - 1.0f) / dt; y -= t + t + t * t + 1.0f; }
    }
    return y;
}

static PLAT_RAM_CODE float wave_at(int code, float phase, float dt)
{
    switch (code) {
    case WV_SQUARE:
        return square_blep(phase, dt);            /* band-limited, no naive-square alias */
    case WV_TRI:
        return 1.0f - 4.0f * fm_fabsf(phase - 0.5f);
    case WV_SINE_SAW:
        return 0.65f * fm_sinf(phase * 6.2831853f) + 0.35f * saw_blep(phase, dt);
    case WV_SAW_SQUARE:
        return 0.5f * saw_blep(phase, dt) + 0.5f * square_blep(phase, dt);
    default:
        return saw_blep(phase, dt);
    }
}

static PLAT_RAM_CODE float soft_clip(float x)
{
    /* cubic core + asymptotic exponential tail: degree-3 polynomial keeps
     * intermodulation to 3rd order (no tanh alias fizz), and the tail keeps
     * rising smoothly past the knee instead of flatlining on a plateau
     * (plateau read as digital clipping/breaking-apart on FUZZ/BLACK). */
    float u = x * 0.625f;
    if (u >= 1.0f) return 1.12f - 0.12f * fm_exp2f(-3.606f * (u - 1.0f));
    if (u <= -1.0f) return -(1.12f - 0.12f * fm_exp2f(-3.606f * (-u - 1.0f)));
    return u * (1.5f - 0.5f * u * u);
}

/* generative evolution: slow random walks steps + voicing steps */
static PLAT_RAM_CODE float ou_step(float x, float theta, float sigma, float dt)
{
    float n = (rng_noise() + rng_noise() + rng_noise()) * 0.57735027f;   /* ~unit gaussian */
    x += -theta * x * dt + sigma * fm_sqrtf(dt) * n;
    return x < -1.5f ? -1.5f : x > 1.5f ? 1.5f : x;
}
static __attribute__((always_inline)) inline float rand01(void) { return PLAT_FAR(rng_noise)() * 0.5f + 0.5f; }   /* rng_noise stays XIP (called from UI-context setters too): FAR + ram_code_allow */

/* Sampled attacks: real recorded transients (tools/convert_attacks.py),
 * pitch-tracked to the target note at each retarget and layered over the
 * sustaining voice (KS plucks keep their shaped-noise excitation; the
 * sample supplies the audible pick/bow/tongue transient). Instruments
 * with no suitable CC0 recording (GROWL, ORGAN, SCREAM) use fam -1 and
 * keep their synthesized bursts. */
typedef struct { const int16_t *data; uint32_t len; float root; } atkfam_t;
static const atkfam_t ATK_FAM[ATK_NFAM] = {
    {atk_pick_data, ATK_PICK_LEN, ATK_PICK_ROOT},
    {atk_bass_data, ATK_BASS_LEN, ATK_BASS_ROOT},
    {atk_bow_data, ATK_BOW_LEN, ATK_BOW_ROOT},
    {atk_reed_mid_data, ATK_REED_MID_LEN, ATK_REED_MID_ROOT},
    {atk_reed_lo_data, ATK_REED_LO_LEN, ATK_REED_LO_ROOT},
    {atk_harp_data, ATK_HARP_LEN, ATK_HARP_ROOT},
};
static const int8_t SOLO_ATKFAM[DRONE_NSOLO_INST] = {
    ATK_FAM_HARP, ATK_FAM_BASS, -1, -1, -1, ATK_FAM_REED_LO,   /* HARP idx0; CELLO/BAR.SAX samples disabled (staccato bow/reed stretched 2-2.5x read wrong/scratchy - synth attack instead) */
    ATK_FAM_BOW, ATK_FAM_PICK, ATK_FAM_PICK, -1, ATK_FAM_HARP, -1,
    -1, -1, ATK_FAM_PICK,
};  /* E.GUITAR E.BASS CELLO BAR.SAX GROWL BASSOON / SUNN BOW TREM PICK FUZZ DOOM ORGAN SITAR SCREAM / ANGEL CHOIR ETHEREAL MDB CLEAN */
static const float SOLO_ATKGAIN[DRONE_NSOLO_INST] = {
    0.35f, 0.80f, 0.0f, 0.0f, 0.0f, 1.80f,
    0.45f, 0.30f, 0.45f, 0.0f, 0.55f, 0.0f,   /* attack-layer gains -> sustain-peak parity (host-measured) */
    0.0f, 0.0f, 0.30f,
};   /* attack-sample layer gains tamed (was up to 2.2 x2 into the amp: scratchy wrong transients, worse after per-instrument postgain) */  /* KS voices: the recording is now the excitation, this layer only adds
      click emphasis. Oscillator voices (cello/reeds/bow): sample carries
      the attack while the synth voice blooms from a low atk_start. */
static const int8_t CHORD_ATKFAM[DRONE_NCHORD_INST] = {
    ATK_FAM_PICK, ATK_FAM_BASS, -1, ATK_FAM_BOW, ATK_FAM_PICK,
    -1, -1, ATK_FAM_PICK, ATK_FAM_PICK, ATK_FAM_PICK, ATK_FAM_PICK,
};  /* E.GUITAR E.BASS PAD SUNN GTR FUZZ GTR / SHO PAD ORG PAD BLACK ONE LIFE METAL */
static const float CHORD_ATKGAIN[DRONE_NCHORD_INST] = {
    5.00f, 5.00f, 0.0f, 1.20f, 5.00f, 0.0f, 0.0f, 5.00f, 2.00f, 3.00f, 1.20f,
};
/* attack-sample routing per timbre: PRE saturates with the drone (timbre
 * character). Guitar timbres are PRE-only: ANY post-clip dry component
 * reads as an un-effected pluck floating over the driven drone, out of
 * place (user-verified). E.BASS keeps its liked linear post-clip path
 * (inline at the amp output, factor 1.2), pads have no attack sample. */
static const float CHORD_ATK_PRE[DRONE_NCHORD_INST] = {
    6.0f, 0.0f, 0.0f, 4.5f, 7.0f, 0.0f, 0.0f, 6.5f, 1.5f, 4.5f, 2.0f,
};   /* strike drives the amp into momentary breakup (the crack), drone sits below the ceiling */
/* guitar strike peak path: the transient gets its OWN saturation stage
 * through the amp, then post-LP + cabinet
 * like the drone (fuzz character, then post-LP + cabinet + reverb tap)
 * yet peaked above the drone ceiling, unlike the PRE-only path which the
 * tanh ceiling flattens to inaudibility. E.BASS uses linear POST above. */
/* per-timbre post-clip loudness compensation: normalized so every chord
 * timbre sits at the same steady RMS at default settings (measured on host;
 * hardware report: every preset at a different volume) */
static const float CHORD_POSTGAIN[DRONE_NCHORD_INST] = {
    1.51f, 3.02f, 8.16f, 8.80f, 0.65f, 5.62f, 2.10f, 3.04f, 1.52f, 0.83f, 1.28f,   /* re-normalised after asymptotic-tail clipper (host: chord = solo median +3.2 dB) */
};
/* per-timbre post-clip lowpass (Hz, 0 = bypass): pre-clip shaping is erased
 * by the tanh ceiling at default gain, so guitar timbres are differentiated
 * after the final clip. E.BASS/PAD/SHO/ORG bypass (liked as-is). */
/* post-clip presence shelf gains (high-frequency emphasis after tanh2;
 * pre-clip EQ is erased by the ceiling, so BLACK's top-end lives here) */
static const float CHORD_PRES[DRONE_NCHORD_INST] = {0.50f, 0, 0, 0, 0.80f, 0, 0, 2.20f, 0.50f, 0.40f, 0.20f};   /* BLACK shelf 3.2 -> 2.2 (was re-fizzing spikes) */
/* reference-derived per-timbre amp/space behaviour:
 * REVwet: granular reverb send multiplier (OM spacious, FUNERAL church-space, BLACK dry-tight)
 * SAG: amp sag depth (SLUDGE/FUZZ/STONER saggy valve amps; BLACK tight)
 * OCT: rectified octave-up term gain (FZ-2 differential-pair octaving; Life Pedal octave fuzz) */
static const float CHORD_REVWET[DRONE_NCHORD_INST] = {0.90f, 0.50f, 1.0f, 1.0f, 1.00f, 1.0f, 0.90f, 0.70f, 0.90f, 0.85f, 1.20f};   /* E.BASS send halved (air dominance), LIFE/FUNERAL trimmed */
static const float CHORD_SAG[DRONE_NCHORD_INST] = {1.25f, 0.90f, 0.85f, 0.85f, 1.15f, 0.85f, 0.70f, 0.50f, 1.00f, 1.20f, 0.80f};
static const float CHORD_OCT[DRONE_NCHORD_INST] = {0, 0, 0, 0, 0.34f, 0, 0, 0, 0.10f, 0, 0};   /* FUZZ octave up */   /* SLUDGE EBASS PAD SUNN FUZZ SHO ORG BLACK LIFE STONER FUNERAL */
static const float CHORD_CDRIVE[DRONE_NCHORD_INST] = {1.0f, 1.0f, 1.0f, 1.0f, 0.85f, 1.0f, 1.0f, 0.90f, 1.0f, 1.0f, 1.0f};   /* final-stage drive trim (FUZZ/BLACK plateau relief) */
/* inter-stage tone-stack peaking between clipper1 and clipper2 (reference rigs:
 * Randall bass/mid/presence stack, FZ-2 100 Hz bass gyrator, Emperor mid scoop) */
static const float CHORD_ISTG_F[DRONE_NCHORD_INST] = {250, 100, 0, 0, 100, 0, 400, 500, 900, 200, 600};
static const float CHORD_ISTG_DB[DRONE_NCHORD_INST] = {6, 4, 0, 0, 9, 0, 6, -9, 4, 8, 5};
static const float CHORD_ISTG_Q[DRONE_NCHORD_INST] = {1.0f, 0.8f, 1.0f, 1.0f, 0.8f, 1.0f, 1.0f, 1.0f, 1.0f, 0.8f, 1.0f};   /* BLACK top up, FUNERAL shimmer down (vs LIFE) */   /* BLACK shelf up (smoothed), LIFE shimmer up, FUNERAL distinct-bright */   /* Crowbar dark / Emperor brightest / SUNN shimmer */   /* EGTR EBASS PAD SUNN FUZZ SHO ORG BLACK LIFE */
/* per-structure clipper drive staging: cluster voicings (semitone/whole-tone
 * stacks at indices 23/32/33/35) intermodulate heavily in the clipper -
 * back their drive off, makeup after tanh2 holds loudness */
static const float STRUCT_GAIN[36] = {
    1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f,
    1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f,
    1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.55f, 1.0f, 1.0f, 1.0f,
    1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.55f, 0.50f, 1.0f, 0.50f,
};
static const float STRUCT_MAKE[36] = {
    1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f,
    1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f,
    1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.95f, 1.0f, 1.0f, 1.0f,
    1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.95f, 2.70f, 1.0f, 2.70f,   /* cluster makeup raised (measured RMS) */
};
static const float CHORD_POSTLP[DRONE_NCHORD_INST] = {
    4500.0f, 0.0f, 0.0f, 300.0f, 4200.0f, 0.0f, 0.0f, 9000.0f, 8000.0f, 3200.0f, 2600.0f,   /* SLUDGE open, FUZZ harmonics out, BLACK bright, LIFE open, STONER warmer-open */
};
typedef struct { float pos, rate, gain, prev, lp, age, rt_fade, delay, tb, f_tb, f_peak, f_fade; int fam; uint8_t on; } atkplay_t;
static atkplay_t atk_so, atk_ch[4];   /* solo player + one chord-strike player per chord voice */
static const float CHORD_ATKW[4] = {0.80f, 0.65f, 0.55f, 0.45f};   /* per-voice strike weights (root loudest) */
static void atkplay_block(atkplay_t *p)   /* XIP: once per render block (was RAM; FAR-called from drone_render) */
{
    if (!p->on) {
        p->f_tb = p->f_peak = p->f_fade = 1.0f;
        return;
    }
    if (p->fam == ATK_FAM_PICK || p->fam == ATK_FAM_BASS || p->fam == ATK_FAM_HARP)
        p->f_tb = 1.0f + 1.0f * p->tb * fm_exp2f(-p->pos * 0.0131f);   /* was x5 peak: scratchy/crackly attacks through saturation */
    else
        p->f_tb = 1.0f + 0.3f * fm_exp2f(-p->pos * 0.004f);
    if (p->rt_fade > 0.0f) {
        float t = p->age / p->rt_fade;
        p->f_fade = t >= 1.0f ? 0.0f : 0.5f + 0.5f * fm_cosf(t * 3.14159265f);
        p->f_peak = 1.0f + 2.5f * fm_exp2f(-p->age * 0.0005f);
    } else
        p->f_fade = p->f_peak = 1.0f;
}
static void atk_trigger(atkplay_t *p, int fam, float target_midi, float gain)
{
    float rate;
    if (fam < 0 || gain <= 0.0f) {
        p->on = 0;
        return;
    }
    rate = (ATK_SAMPLE_SR / g_sr) * fm_exp2f((target_midi - ATK_FAM[fam].root) / 12.0f);
    if ((fam == ATK_FAM_PICK || fam == ATK_FAM_BASS || fam == ATK_FAM_HARP)
        && rate < 0.0625f)
        rate = 0.0625f;   /* true-pitch stretch (round-8 balance): lower thuds, higher
                             (0.125/0.18) detaches pitch and buzzes through saturation */
    if (rate < 0.02f) rate = 0.02f;
    if (rate > 1.5f) rate = 1.5f;
    p->fam = fam;
    p->pos = 0.0f;
    p->prev = 0.0f;
    p->lp = 0.0f;
    p->age = 0.0f;
    p->delay = 0.0f;
    p->tb = 1.0f;
    p->rate = rate * (0.995f + 0.01f * rand01());   /* small round-robin humanisation */
    p->gain = gain * (0.85f + 0.3f * rand01());
    p->on = 1;
    PLAT_FAR(atkplay_block)(p);   /* XIP -> RAM: far call */
}
static PLAT_RAM_CODE float atkplay_next(atkplay_t *p)
{
    const atkfam_t *f;
    uint32_t i0;
    float frac, v, rem;
    if (!p->on)
        return 0.0f;
    if (p->age < p->delay) {   /* strum stagger: chord voices strike a few ms apart */
        p->age += 1.0f;
        return 0.0f;
    }
    f = &ATK_FAM[p->fam];
    i0 = (uint32_t)p->pos;
    if (i0 + 1u >= f->len) {
        p->on = 0;
        return 0.0f;
    }
    frac = p->pos - (float)i0;
    v = (float)f->data[i0] * (1.0f - frac) + (float)f->data[i0 + 1u] * frac;
    /* transient emphasis: slices are peak-normalised to their body, so the
     * click itself (first ~30 ms of source) gets boosted back to dominance.
     * Plucks also get edge emphasis (v - prev): the 11025 Hz boxcar decimation
     * smeared the pick snap, and the saturating amp masks plain level boosts. */
    if (p->fam == ATK_FAM_PICK || p->fam == ATK_FAM_BASS || p->fam == ATK_FAM_HARP)
        v += 0.6f * (v - p->prev);   /* edge emphasis (was x2 differentiator: HF spit/crackle at high SAT) */
    v *= p->f_tb;   /* transient emphasis factor (per block) */
    p->prev = (float)f->data[i0] * (1.0f - frac) + (float)f->data[i0 + 1u] * frac;
    p->pos += p->rate;
    rem = (float)f->len - p->pos;
    if (rem < 220.0f)   /* ~20 ms raised tail fade: no click at slice end */
        v *= rem / 220.0f;
    if (p->rt_fade > 0.0f) {   /* crossfade (chord layer): factors precomputed per block */
        if (p->age >= p->rt_fade) {
            p->on = 0;
            return 0.0f;
        }
        v *= p->f_fade * p->f_peak;
    }
    p->age += 1.0f;
    p->lp += (v - p->lp) * 0.5f;   /* ~7 kHz output smoothing: resampling images alias in tanh2 */
    return p->lp * (p->gain * (1.0f / 32768.0f));
}
static PLAT_RAM_CODE float tail_next(float lp_c, float gain_c)   /* previous solo note ringing under the new one */
{
    float out = 0.0f;
    int v;
    if (!tail_on)
        return 0.0f;
    if (!tail_held)
        tail_gain *= (1.0f - gain_c);
    if (!tail_held && tail_gain < 0.002f) {
        tail_on = 0;
        return 0.0f;
    }
    for (v = 0; v < 2; v++) {
        float s;
        if (SOLO_KS[tail_inst]) {
            float per = tail_per[v];
            float rp = tks_wr[v] - per;
            int i0;
            float fr, s0, s1;
            while (rp < 0.0f) rp += (float)SOLO_KS_N;
            while (rp >= (float)SOLO_KS_N) rp -= (float)SOLO_KS_N;
            i0 = (int)rp;
            fr = rp - (float)i0;
            s0 = (float)tks_buf[v][i0] * (1.0f / 20000.0f);
            s1 = (float)tks_buf[v][i0 + 1 >= SOLO_KS_N ? 0 : i0 + 1] * (1.0f / 20000.0f);
            s = (s0 + (s1 - s0) * fr) * 1.3f;
            tail_phase[v] += tail_dt[v];
            if (tail_phase[v] >= 1.0f) tail_phase[v] -= 1.0f;
            s += SOLO_DRONE_BLD[tail_inst] * wave_at(SOLO_PROF[tail_inst].wave, tail_phase[v], tail_dt[v]);   /* duophonic tail: drone body too (was KS-only: decayed pluck snapshot ~14 dB under) */
            tks_buf[v][(int)tks_wr[v]] = sat16ks(SOLO_KS_DAMP[tail_inst] * 0.5f * (s0 + s1));
            tks_wr[v] += 1.0f;
            if (tks_wr[v] >= (float)SOLO_KS_N) tks_wr[v] -= (float)SOLO_KS_N;
        } else {
            tail_phase[v] += tail_dt[v];
            if (tail_phase[v] >= 1.0f) tail_phase[v] -= 1.0f;
            s = wave_at(SOLO_PROF[tail_inst].wave, tail_phase[v], tail_dt[v]);
        }
        tail_lp[v] += (s - tail_lp[v]) * lp_c;
        out += 0.5f * tail_lp[v];
    }
    return out * tail_gain * 0.9f;
}
static void gen_timer_reset(void)
{
    gen_timer = (uint32_t)((10.0f + 20.0f * rand01()) * g_sr);   /* generative voicing steps more often (was 18-50 s: barely perceptible) */
}
static void gen_step(void)
{
    int v = (rand01() < 0.5f) ? 0 : 1;          /* chord voices 3 or 4 */
    float c = rand01();
    int d = (c < 0.25f) ? -2 : (c < 0.5f) ? -1 : (c < 0.75f) ? 1 : 2;
    gen_delta[v] += d;
    if (gen_delta[v] < -3) gen_delta[v] = -3;
    if (gen_delta[v] > 4) gen_delta[v] = 4;
}
static void gen_reset(void)
{
    int v;
    hold_sec = 0.0f;   /* fb_phase deliberately not reset: the room cycle is independent */
    gen_delta[0] = gen_delta[1] = 0;
    for (v = 0; v < 5; v++)
        drift_cents[v] = 0.0f;
    gen_timer_reset();
}

static biquad_t bq_peak(float hz, float db, float q)
{
    float a = fm_exp2f(db * 0.0830952f);   /* RBJ A = 10^(dB/40) (fm_exp2f is 2^x) */
    float w = 6.2831853f * hz / g_sr;
    float al = fm_sinf(w) / (2.0f * q);
    float c = fm_cosf(w);
    biquad_t b;
    float a0 = 1.0f + al / a;   /* RBJ peaking: a0 uses alpha/A (a2 likewise) - the old al/a0 form made b==a, an identity filter */
    b.b0 = (1.0f + al * a) / a0; b.b1 = (-2.0f * c) / a0; b.b2 = (1.0f - al * a) / a0;
    b.a1 = b.b1; b.a2 = (1.0f - al / a) / a0;
    return b;
}
static PLAT_RAM_CODE float form_apply(float x)
{
    float y = x;
    int s;
    for (s = 0; s < 2; s++) {
        float *st = form_st[s];
        float o = form_bq[s].b0 * y + form_bq[s].b1 * st[0] + form_bq[s].b2 * st[1]
                - form_bq[s].a1 * st[2] - form_bq[s].a2 * st[3];
        st[1] = st[0]; st[0] = y; st[3] = st[2]; st[2] = o;
        y = o;
    }
    return y;
}

static void form_set(const prof_t *p)
{
    form_active = (p->f1_db != 0.0f || p->f2_db != 0.0f);
    form_bq[0] = bq_peak(p->f1_hz, p->f1_db, p->f1_q);
    form_bq[1] = bq_peak(p->f2_hz, p->f2_db, p->f2_q);
    /* states deliberately NOT zeroed: this runs on every FX-panel apply, and zeroing a now-real filter clicks */
}

/* chord formant stage: per-timbre peaking pair on the chord sum (the prof
 * f1/f2 fields, unused until now for chords) - moves each timbre's spectral
 * centre of mass apart, which LP/drive alone cannot do to a shared source */
static biquad_t chf_bq[2];
static float chf_st[2][4];
static uint8_t chf_active;   /* both chord formant gains 0 dB -> identity, skip (CPU) */
static int chf_inst = -1;
static void chf_set(const prof_t *p)   /* XIP: timbre-change rate only (RAM text headroom) */
{
    int s;
    chf_active = (p->f1_db != 0.0f || p->f2_db != 0.0f);
    for (s = 0; s < 2; s++) {
        float hz = s ? p->f2_hz : p->f1_hz, db = s ? p->f2_db : p->f1_db, q = s ? p->f2_q : p->f1_q;
        float A = fm_exp2f(db * 0.0830952f), w = 6.2831853f * hz / g_sr;
        float al = fm_sinf(w) / (2.0f * q), c = fm_cosf(w), a0 = 1.0f + al / A;
        biquad_t b;
        b.b0 = (1.0f + al * A) / a0; b.b1 = (-2.0f * c) / a0; b.b2 = (1.0f - al * A) / a0;
        b.a1 = b.b1; b.a2 = (1.0f - al / A) / a0;
        chf_bq[s] = b;
        chf_st[s][0] = chf_st[s][1] = chf_st[s][2] = chf_st[s][3] = 0.0f;
    }
}
static float job_istg_b0, job_istg_b1, job_istg_b2, job_istg_a1, job_istg_a2;
static float job_istg_st[4];
static uint8_t job_istg_on;
static void istg_set(int inst)   /* XIP: timbre-change rate only; coeffs -> job snapshot (core 2 applies) */
{
    float db = CHORD_ISTG_DB[inst], hz = CHORD_ISTG_F[inst], q = CHORD_ISTG_Q[inst];
    float A, w, al, c, a0;
    job_istg_on = (db != 0.0f);
    if (!job_istg_on)
        return;
    A = fm_exp2f(db * 0.0830952f); w = 6.2831853f * hz / g_sr;
    al = fm_sinf(w) / (2.0f * q); c = fm_cosf(w); a0 = 1.0f + al / A;
    job_istg_b0 = (1.0f + al * A) / a0; job_istg_b1 = (-2.0f * c) / a0; job_istg_b2 = (1.0f - al * A) / a0;
    job_istg_a1 = job_istg_b1; job_istg_a2 = (1.0f - al / A) / a0;
}
static PLAT_RAM_CODE float chf_apply(float x)
{
    float y = x;
    int s;
    for (s = 0; s < 2; s++) {
        float *st = chf_st[s];
        float o = chf_bq[s].b0 * y + chf_bq[s].b1 * st[0] + chf_bq[s].b2 * st[1]
                - chf_bq[s].a1 * st[2] - chf_bq[s].a2 * st[3];
        st[1] = st[0]; st[0] = y; st[3] = st[2]; st[2] = o;
        y = o;
    }
    return y;
}

/* ------------------------------------------------------------- cabinet IR --- */
static PLAT_RAM_CODE float cab_conv(const cabst_t *s, const float *ir)
{
    /* 4 accumulators: break the serial FMA dependency chain (pi32 FPU latency
     * made the single-accumulator loop the dominant cost on hardware) */
    uint32_t t;
    float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;
    for (t = 0; t < DRONE_CAB_TAPS; t += 4u) {
        s0 += ir[t] * s->hist[(s->pos + DRONE_CAB_TAPS - t) & (DRONE_CAB_TAPS - 1u)];
        s1 += ir[t + 1u] * s->hist[(s->pos + DRONE_CAB_TAPS - t - 1u) & (DRONE_CAB_TAPS - 1u)];
        s2 += ir[t + 2u] * s->hist[(s->pos + DRONE_CAB_TAPS - t - 2u) & (DRONE_CAB_TAPS - 1u)];
        s3 += ir[t + 3u] * s->hist[(s->pos + DRONE_CAB_TAPS - t - 3u) & (DRONE_CAB_TAPS - 1u)];
    }
    return (s0 + s1) + (s2 + s3);
}
/* mono cabinet at quarter rate, lightest correct resampling (researched):
 * decimate by 2 twice with cascaded [1,2,1] halfband stages (computed at the
 * lower rates), convolve 64 taps @11025 Hz, reconstruct by zero-order hold
 * (sinc null exactly at the 11025 Hz image) + 2-pole LP. Replaces boxcar
 * decimation + Catmull-Rom cubic interpolation, whose images/aliasing read
 * as saturation fizz in headphones. Crossfades IR changes over ~512 steps. */
static PLAT_RAM_CODE float cab_process(cabst_t *s, float y)
{
    float s1 = (y + 2.0f * s->d1a + s->d1b) * 0.25f;   /* decimation stage 1: [1,2,1]/4 @44100 */
    s->d1b = s->d1a; s->d1a = y;
    if (++s->phase >= 2u) {
        float yd = (s1 + 2.0f * s->d2a + s->d2b) * 0.25f;   /* stage 2: [1,2,1]/4 @22050 -> 11025 */
        s->d2b = s->d2a; s->d2a = s1;
        s->phase = 0;
        if (++s->phase2 >= 2u) {
            s->phase2 = 0;
            s->hist[s->pos] = yd;
            if (yd != 0.0f) s->quiet = 0;
            else if (s->quiet < 1000u) s->quiet++;
            if (s->quiet >= 600u) {   /* history flushed silent: output is 0, skip the convolution */
                s->out_cur = 0.0f;
                s->up1 = s->up2 = 0.0f;
            } else if (s->fade > 0.0f) {
                float a = cab_conv(s, cab_ir[s->prev]);
                float b = cab_conv(s, cab_ir[s->idx]);
                s->out_cur = a * s->fade + b * (1.0f - s->fade);
                s->fade -= 1.0f / 512.0f;
                if (s->fade < 0.0f) s->fade = 0.0f;
            } else {
                s->out_cur = cab_conv(s, cab_ir[s->idx]);
            }
            s->pos = (s->pos + 1u) & (DRONE_CAB_TAPS - 1u);
        }
    }
    /* reconstruction: zero-order hold (sinc null at the 11025 Hz image) + 2-pole LP */
    s->up1 += (s->out_cur - s->up1) * s->up_c;
    s->up2 += (s->up1 - s->up2) * s->up_c;
    return s->up2;
}

/* ---------------------------------------------------------------- pitches --- */
#define FUND_BASE_MIDI 28.0f   /* E1: left key 0 */
static __attribute__((always_inline)) inline float root_eff(void)   /* the fundamental: left key; structure-independent */
{
    return FUND_BASE_MIDI + (float)fund_idx;
}
/* The solo instrument's fixed base (B3). It never derives from the chord,
 * so chord changes cannot retune the solo (separate instruments). */
#define SOLO_BASE_MIDI 59.0f
static __attribute__((always_inline)) inline float solo_target(void)
{
    return SOLO_BASE_MIDI + (float)SOLO_SEMI_OFF[solo_inst]
         + (float)solo_key_idx + 12.0f * (float)solo_oct;
}
static __attribute__((always_inline)) inline float chord_target_semi(int v, float det_cents)
{
    float root = root_eff();
    float semi;
    if (v == 0)
        return root - 12.0f * (float)sub_down;    /* the always-on sub-bass oscillator */
    semi = root + (float)STRUCT_OFF[struct_idx][v - 1] + (float)CHORD_INST_OFF[chord_inst];
    if (v == 1) semi -= det_cents / 100.0f;   /* cents -> semitones (was /12: ~8x too wide, beating flutter) */
    if (v == 2) semi += det_cents / 100.0f;
    if (v >= 3) semi += (float)gen_delta[v - 3];    /* generative voicing evolution */
    return semi;
}

/* ------------------------------------------------------------------- API --- */
static void chord_ks_fill(void);   /* defined below with chord_atk_trigger; called at boot */
void drone_init(void)
{
    uint32_t i;
    int v;
    fund_idx = 0; struct_idx = 0;
    chord_inst = 0; solo_inst = 0; sub_down = 1;
    solo_key_idx = 0; solo_oct = 0;
    cab_ch.idx = cab_ch.prev = 0; cab_so.idx = cab_so.prev = 0; cab_ch.fade = cab_so.fade = 0.0f; cab_ch.pos = cab_so.pos = 0;
    cab_ch.out_cur = 0.0f; cab_ch.phase = 0; cab_ch.quiet = 1000u;
    cab_so.out_cur = 0.0f; cab_so.phase = 0; cab_so.quiet = 1000u;
    cab_ch.up_c = cab_so.up_c = lp_coeff(5200.0f);   /* reconstruction LP coeff */
    for (i = 0; i < DRONE_CAB_TAPS; i++)
        cab_ch.hist[i] = cab_so.hist[i] = 0.0f;
    {
        uint32_t c, t;
        for (c = 0; c < DRONE_NCAB; c++)
            for (t = 0; t < DRONE_CAB_TAPS; t++)
                cab_ir[c][t] = (float)cab_ir_data[c][t] * (1.0f / 32768.0f);   /* 64 taps @11025 (pre-decimated by convert_ir.py, RMS-matched to the old 128-tap truncation) */
    }
    solo_live = SOLO_PROF[0];
    form_set(&solo_live);
    for (v = 0; v < 5; v++) {
        chord_v[v].phase = 0.0f; chord_v[v].lp = 0.0f; chord_v[v].spos = 0.0f;
        chord_v[v].semi = chord_target_semi(v, 0.0f);
    }
    for (v = 0; v < 3; v++) {
        solo_v[v].phase = 0.0f; solo_v[v].lp = 0.0f;
        solo_v[v].semi = solo_target() + (v == 0 ? -12.0f : 0.0f);
    }
    solo_vib_env = 0.0f;
    atk_burst = 0.0f; atk_scoop = 0.0f; atk_decay = 1.0f; symp_env = 0.0f; jit_c = jit_a = 0.0f;
    atk_so.on = 0; atk_so.fam = -1;
    { int cv; for (cv = 0; cv < 4; cv++) { atk_ch[cv].on = 0; atk_ch[cv].fam = -1; } }
    { int cv; for (cv = 0; cv < 4; cv++) {   /* boot chord gets its per-voice strike too */
        atk_trigger(&atk_ch[cv], CHORD_ATKFAM[chord_inst], chord_target_semi(cv + 1, 0.0f), CHORD_ATKGAIN[chord_inst]);
        if (atk_ch[cv].on) {
            float fl = 357.0f / atk_ch[cv].rate;   /* ~38 ms of source: the click segment only, body never plays */
            if (fl > 1764.0f && chord_inst != 1) fl = 1764.0f;   /* guitars: ~40 ms attack envelope (E.BASS keeps its longer strike) */
            atk_ch[cv].rt_fade = fl;
        }
        atk_ch[cv].delay = (float)cv * 260.0f + rand01() * 120.0f;
    } }
    chord_ks_fill();   /* boot chord KS excitation (EGTR default) */
    chord_started = 1;   /* boot strike already fired above */
    gen_ph[0] = gen_ph[1] = gen_ph[2] = 0.0f;
    gen_ph_slow[0] = gen_ph_slow[1] = gen_ph_slow[2] = 0.0f;
    for (v = 0; v < 5; v++) { bow_ph[v] = (float)v * 0.17f; drift_amp[v] = 0.0f; }
    drift_det = drift_lp = drift_drv = 0.0f;
    air_eff_cur = 0.0f;
    gen_reset();
    solo_env = SOLO_PROF[0].atk_start;
    chord_env = 1.0f;   /* drone present from t=0 with its strike, no build-up gap */
    pick_env = 0.0f;
    strike_env = 1.0f;   /* boot chord blooms like a strike */
    solo_held = 0; slot1_idx = -1; tail_held = 0;
    chord_muted = 1; solo_muted = 1;
    fade_ch = 0.0f; fade_so = 0.0f;   /* silent boot: no chord or solo sounds until the first key press unmutes (app-owned flags mirror this) */
    main_gain = 1.0f; main_gain_tgt = 1.0f;
    glide_mode = 0; duo_on = 1;
    par.gain = 0.65f; par.detune = 0.35f; par.trem_rate = 0.30f;
    par.trem_depth = 0.10f; par.sub_vol = 0.5f; par.rev_wet = 0.12f; par.solo_rev = 0.12f; par.gran_size = 1.0f; par.gran_density = 160.0f; par.gran_pitch = 1.0f; par.gran_spread = 1.0f; par.gran_damp = 0.18f; par.fb_time = 30.0f; par.solo_vol = 0.75f; par.chord_vol = 1.0f; par.fb_density = 1.0f; par.dist = 0.69f;
    par.ch_pan = 0.0f; par.so_pan = 0.0f; par.dly_time = 0.135f; par.dly_lvl = 0.0f;
    par_tgt = par;
    env_well = 1.0f; sag = 0.0f; sag_so = 0.0f;   /* amp already "in": post-clip sample and drone start together */
    trem_phase = 0.0f; air_lp_l = air_lp_r = 0.0f; air_w = 0;
    level_env = 0.0f;
    for (i = 0; i < AIR_N; i++)
        air_buf[0][i] = air_buf[1][i] = 0.0f;
    { uint32_t li, lj;
      for (li = 0; li < 4u; li++) { fdn_damp[li] = 0.0f; for (lj = 0; lj < 256u; lj++) fdn_line[li][lj] = 0.0f; }
      for (li = 0; li < 53u; li++) fdn_ap1x[li] = fdn_ap1y[li] = 0.0f;
      for (li = 0; li < 29u; li++) fdn_ap2x[li] = fdn_ap2y[li] = 0.0f; }
    fdn_wr = 0; fdn_ph = 0; fdn_acc = 0.0f; fdn_out_l = fdn_out_r = 0.0f;
    rev_up_l1 = rev_up_l2 = rev_up_r1 = rev_up_r2 = 0.0f; rev_gate = 0.0f; fdn_cleared = 1;
    for (i = 0; i < DLY_N; i++)
        dly_buf[i] = 0;
    dly_wr = 0; dly_lp = 0.0f; dly_in_acc = 0.0f; dly_phase = 0; dly_tap_cur = 0.0f;
    spk_hp_l = spk_hp_r = 0.0f;
}

void drone_params(const drone_params_t *p) { par_tgt = *p; }
static __attribute__((always_inline)) inline int chord_ks_voice(int v)   /* picked-string (KS) voices for guitar/bass timbres; pads keep the EBow loop */
{
    return (chord_inst == 0 || chord_inst == 1 || chord_inst == 4 || chord_inst == 7 || chord_inst == 8 || chord_inst == 9 || chord_inst == 10)
        && !(v == 1 && CHORD_INST_OFF[chord_inst] < 0);   /* EBASS root period > buffer: stays on the loop */
}
static const float CHORD_KS_DAMP[DRONE_NCHORD_INST] = {0.9993f, 0.9990f, 0, 0, 0.9997f, 0, 0, 0.9995f, 0.9996f, 0.9994f, 0.9996f};   /* KS supplies picked attack; sustain comes from the loop blend below */
/* sustained oscillator body under the KS chord voices (same principle as the
 * solo drone blend): pure KS decays to a sine fundamental = "long sustain, no
 * drone" (hardware verdict). Oscillator (not the loop) keeps core 2 off the
 * XIP sample data per-sample: both-sections held samples regressed with the
 * loop under KS voices. EGTR EBASS PAD SUNN FUZZ SHO ORG BLACK LIFE */
static const float CHORD_OSC_BLEND[DRONE_NCHORD_INST] = {0.22f, 0.25f, 0, 0, 0.38f, 0, 0, 0.22f, 0.50f, 0.42f, 0.38f};   /* BLACK saw body down, LIFE body up, FUNERAL body up */   /* LIFE body up (SUNN drone), FUNERAL body down (cleaner separation) */   /* per-timbre body weight (was homogenising all guitar timbres toward one saw drone) */
static float job_osc_dt[5];
static float chord_osc_phase[4];
static int16_t ks_ch_buf[4][1536];
static float ks_ch_wr[4];
static float job_ks_per[5];
static void chord_ks_fill(void)   /* excitation = pitch-matched attack recording per voice (like solo KS) */
{
    int v, i;
    int fam = CHORD_ATKFAM[chord_inst];
    const atkfam_t *f;
    if (fam < 0)
        return;
    f = &ATK_FAM[fam];
    for (v = 1; v < 5; v++) {
        float rate;
        if (!chord_ks_voice(v))
            continue;
        rate = (ATK_SAMPLE_SR / g_sr) * fm_exp2f((chord_target_semi(v, 0.0f) - f->root) / 12.0f);
        if (rate < 0.02f) rate = 0.02f;
        if (rate > 1.5f) rate = 1.5f;
        for (i = 0; i < 1536; i++) {
            float pos = (float)(i + (v - 1) * 97) * rate;
            uint32_t i0 = (uint32_t)pos;
            float fr = pos - (float)i0;
            float s0 = 0.0f, s1 = 0.0f;
            if (i0 + 1u < f->len) {
                s0 = (float)f->data[i0];
                s1 = (float)f->data[i0 + 1u];
            }
            ks_ch_buf[v - 1][i] = sat16ks((s0 * (1.0f - fr) + s1 * fr) * (1.3f * (1.0f / 32768.0f)));
        }
        ks_ch_wr[v - 1] = 0.0f;
    }
}
static void chord_atk_trigger(void)   /* chord strike: one recorded transient per chord voice, strum-staggered */
{
    chord_started = 1;
    int cv, n = (chord_inst == 1) ? 1 : 4;   /* E.BASS keeps its single-voice attack (liked as-is) */
    for (cv = 0; cv < 4; cv++) {
        if (cv < n) {
            atk_trigger(&atk_ch[cv], CHORD_ATKFAM[chord_inst], chord_target_semi(cv + 1, 0.0f), CHORD_ATKGAIN[chord_inst]);
            if (atk_ch[cv].on) {
                float fl = 357.0f / atk_ch[cv].rate;   /* click segment only (~38 ms source), crossfaded into the drone */
                if (fl > 1764.0f && chord_inst != 1) fl = 1764.0f;   /* guitars: ~40 ms attack envelope */
                atk_ch[cv].rt_fade = fl;
            }
            atk_ch[cv].delay = (float)cv * 260.0f + rand01() * 120.0f;
        } else
            atk_ch[cv].on = 0;
    }
    chord_ks_fill();
}
static int chord_is_pad(void) { return chord_inst == 2 || chord_inst == 5 || chord_inst == 6; }
static void chord_retarget(void)   /* fundamental or structure changed: fresh attack + evolution */
{
    /* Sunn O))) records strike-and-ring: the new chord is picked while the
     * old one still drones (amp/feedback sustain, voices morph by glide).
     * No envelope reset and no palm-mute duck for guitar/bass timbres -
     * both read as ducking. Pads keep their slow bloom reset. */
    if (chord_is_pad() || chord_inst == 3 || chord_inst == 8)
        chord_env = CHORD_PROF[chord_inst].atk_start;   /* bloom timbres (pads, SUNN GTR, LIFE METAL) swell per change */
    pick_env = CHORD_ATK[chord_inst].burst * (0.85f + 0.3f * rand01());
    if (!chord_is_pad() && chord_inst != 1)
        strike_env = 1.0f;   /* picked-chord bloom (guitars; E.BASS/pads unchanged) */
    chord_atk_trigger();
    gen_reset();
}
void drone_set_fundamental(int idx)   /* left keys: fundamental only, structure unchanged */
{
    int f = ((idx % DRONE_NFUND) + DRONE_NFUND) % DRONE_NFUND;
    if (f != fund_idx) {
        fund_idx = f;
        chord_retarget();
    }
}
void drone_set_structure(int idx)     /* OCT-/OCT+: voicing only, fundamental unchanged */
{
    int s = ((idx % DRONE_NSTRUCT) + DRONE_NSTRUCT) % DRONE_NSTRUCT;
    if (s != struct_idx) {
        struct_idx = s;
        chord_retarget();
    }
}
static void solo_tail_capture(void)   /* snapshot the ringing note before a retarget replaces it */
{
    int v;
    if (!solo_started) {
        tail_on = 0;
        return;
    }
    /* one press can fire several retarget calls (key + unmute): the first
     * snapshot wins, later ones within 50 ms would capture the NEW note */
    if (tail_last_valid && render_samp_total - tail_last_samp < (uint32_t)(g_sr * 0.05f))
        return;
    tail_last_valid = 1;
    tail_last_samp = render_samp_total;
    tail_inst = solo_inst;
    tail_gain = 1.0f;
    tail_on = 1;
    for (v = 0; v < 2; v++) {
        float semi = solo_v[v + 1].semi;
        float dt = 440.0f * fm_exp2f((semi - 69.0f) / 12.0f) / g_sr;
        tail_dt[v] = dt;
        tail_per[v] = dt > 0.0001f ? 1.0f / dt : 200.0f;
        tail_phase[v] = solo_v[v + 1].phase;
        tail_lp[v] = solo_v[v + 1].lp;
        if (SOLO_KS[solo_inst]) {
            int i;
            for (i = 0; i < SOLO_KS_N; i++)
                tks_buf[v][i] = ks_buf[v][i];
            tks_wr[v] = ks_wr[v];
        }
    }
}
static void solo_retarget_atk(void)   /* a new solo note/instrument re-fires its attack (round-robin humanised) */
{
    atk_burst = 1.0f;
    atk_burst2 = 0.0f;
    atk_scoop = 1.0f;
    atk_decay = 1.0f;
    symp_env = 0.0f;
    atk_hum_burst = 0.82f + 0.36f * rand01();
    atk_hum_bright = 0.85f + 0.30f * rand01();
    atk_det_jit = (rand01() * 2.0f - 1.0f) * 5.0f;
    atk_lp_jit = 0.9f + 0.2f * rand01();
    if (SOLO_KS[solo_inst]) {   /* Karplus-Strong excitation into the delay lines */
        int v, i;
        int fam = SOLO_ATKFAM[solo_inst];
        if (fam >= 0) {
            /* excitation = the recording itself, pitch-matched into the buffer:
             * the first periods the player hears are the real pick/pluck, then
             * the loop filter decays them physically. The shaped-noise burst
             * was the remaining dominant synth attack on plucked voices. */
            const atkfam_t *f = &ATK_FAM[fam];
            float rate = (ATK_SAMPLE_SR / g_sr) * fm_exp2f((solo_target() - f->root) / 12.0f);
            if (rate < 0.02f) rate = 0.02f;
            if (rate > 1.5f) rate = 1.5f;
            for (v = 0; v < 2; v++) {
                for (i = 0; i < SOLO_KS_N; i++) {
                    float pos = (float)(i + v * 97) * rate;
                    uint32_t i0 = (uint32_t)pos;
                    float fr = pos - (float)i0;
                    float s0 = 0.0f, s1 = 0.0f;
                    if (i0 + 1u < f->len) {
                        s0 = (float)f->data[i0];
                        s1 = (float)f->data[i0 + 1u];
                    }
                    ks_buf[v][i] = sat16ks((s0 * (1.0f - fr) + s1 * fr) * (1.3f * atk_hum_burst * (1.0f / 32768.0f)));
                }
                ks_wr[v] = 0.0f;
                if (solo_inst == DRONE_MDB_CLEAN_INST) {   /* fingerpicked excitation: lowpass the pick recording in the loop itself (2 passes ~900 Hz; buffer index = host sample time) */
                    int ps, i2;
                    for (ps = 0; ps < 3; ps++) {   /* 3 passes: pick recording -> finger excitation */
                        float st = (float)ks_buf[v][0] * (1.0f / 20000.0f);
                        for (i2 = 0; i2 < SOLO_KS_N; i2++) {
                            float s = (float)ks_buf[v][i2] * (1.0f / 20000.0f);
                            st += (s - st) * 0.12f;
                            ks_buf[v][i2] = sat16ks(st);
                        }
                    }
                }
            }
        }   /* all KS instruments are sampled: no noise fallback (was dead code) */
    }
    atk_trigger(&atk_so, SOLO_ATKFAM[solo_inst], solo_target(), SOLO_ATKGAIN[solo_inst]);
    solo_started = 1;
}
void drone_solo_note_on(int idx)
{
    int prev_idx = solo_key_idx;
    uint32_t bit;
    idx = idx < 0 ? 0 : idx > 28 ? 28 : idx;
    bit = 1u << idx;
    if (glide_mode && solo_started && main_gain > 0.5f && idx != prev_idx) {
        /* SLIDE: legato glide to the new pitch, no re-attack (monophonic) */
        solo_held |= bit;
        solo_key_idx = idx;
        atk_scoop = 0.0f;
        main_gain_tgt = 1.0f;
        return;
    }
    if (duo_on && solo_started && idx != prev_idx && (solo_held & ~bit)) {
        /* duophonic: previous note becomes the sustained second voice */
        solo_tail_capture();
        tail_held = 1;
        tail_gain = 0.85f;
        slot1_idx = prev_idx;
    } else if (!(solo_held & bit)) {
        solo_tail_capture();   /* old note keeps ringing under the new one */
        tail_held = 0;
        slot1_idx = -1;
    }
    solo_held |= bit;
    solo_key_idx = idx;
    solo_vib_env = 0.0f;
    solo_env = SOLO_PROF[solo_inst].atk_start;
    main_gain_tgt = 1.0f;
    solo_retarget_atk();
}
void drone_solo_note_off(int idx)
{
    uint32_t bit;
    int other = -1, j;
    if (idx < 0 || idx > 28)
        return;
    bit = 1u << idx;
    solo_held &= ~bit;
    if (idx == slot1_idx) {
        tail_held = 0;   /* second voice releases into its decay */
        slot1_idx = -1;
        return;
    }
    if (idx != solo_key_idx)
        return;
    for (j = 28; j >= 0; j--) {
        if (solo_held & (1u << j)) {
            other = j;
            break;
        }
    }
    if (other >= 0) {
        /* legato return to the still-held key (both modes; duophonic promote-back) */
        solo_key_idx = other;
        atk_scoop = 0.0f;
        if (slot1_idx == other) {
            tail_on = 0;
            tail_held = 0;
            slot1_idx = -1;
        }
        return;
    }
    /* last key released: the note DRONES ON (sustain-until-changed, the
     * instrument's core behavior); ring-under decay tails are only for
     * note CHANGES and for a released second voice */
    return;
}
void drone_solo_note_off_abs(float midi)
{
    float idx = midi - (SOLO_BASE_MIDI + (float)SOLO_SEMI_OFF[solo_inst] + 12.0f * (float)solo_oct);
    drone_solo_note_off((int)(idx + 0.5f));
}
void drone_set_solo_key(int idx) { drone_solo_note_on(idx); }
void drone_solo_restore_key(int idx)   /* panel restore: retarget only on actual change (knob turns must not re-fire attacks) */
{
    int changed;
    idx = idx < 0 ? 0 : idx > 28 ? 28 : idx;
    changed = idx != solo_key_idx;
    solo_key_idx = idx;
    main_gain_tgt = 1.0f;
    if (changed || !solo_started) {
        solo_vib_env = 0.0f;
        solo_env = SOLO_PROF[solo_inst].atk_start;
        solo_retarget_atk();
    }
}
void drone_set_glide_mode(int on) { glide_mode = on ? 1 : 0; }
void drone_set_duo(int on)
{
    duo_on = on ? 1 : 0;
    if (!duo_on) {
        tail_held = 0;
        slot1_idx = -1;
    }
}
void drone_set_chord_mute(int on)   /* same fundamental key again: fade the chord out/in */
{
    chord_muted = on ? 1 : 0;
    /* chord reverb send is gated by fade_ch at the tank input; tail decays via rev_gate when both sides are faded */
    if (!chord_muted) {
        fade_ch = 1.0f;   /* strike from silence: drone at full level with the pick, no fade-in swell after it */
        chord_retarget();
    }
}
void drone_set_solo_mute(int on)   /* same solo key again: fade the solo out/in */
{
    solo_muted = on ? 1 : 0;
    if (solo_muted) {   /* mute means mute: flush the delay loop (hardware report: locked whistle); tank gate closes when both sides faded */
        uint32_t di;
        for (di = 0; di < DLY_N; di++) dly_buf[di] = 0;
        dly_lp = 0.0f; dly_in_acc = 0.0f;
    }
    if (!solo_muted) {
        fade_so = 1.0f;   /* strike from silence like the chord side: the first key (incl. at boot) attacks at full level, no 1.5 s fade-in swell */
        solo_tail_capture();
        solo_retarget_atk();
    }
}
void drone_set_solo_oct(int oct) { solo_oct = oct < 0 ? 0 : oct > 2 ? 2 : oct; }
void drone_set_solo_abs(float midi)
{
    float idx = midi - (SOLO_BASE_MIDI + (float)SOLO_SEMI_OFF[solo_inst] + 12.0f * (float)solo_oct);
    drone_set_solo_key((int)(idx + 0.5f));
}
void drone_set_cab(int idx)   /* chord-section cabinet IR */
{
    int c = ((idx % DRONE_NCAB) + DRONE_NCAB) % DRONE_NCAB;
    if (c == cab_ch.idx)
        return;
    cab_ch.prev = cab_ch.idx;
    cab_ch.idx = c;
    cab_ch.fade = 1.0f;
}
void drone_set_cab_solo(int idx)   /* solo-section cabinet IR */
{
    int c = ((idx % DRONE_NCAB) + DRONE_NCAB) % DRONE_NCAB;
    if (c == cab_so.idx)
        return;
    cab_so.prev = cab_so.idx;
    cab_so.idx = c;
    cab_so.fade = 1.0f;
}
void drone_set_chord_inst(int idx)
{
    int ni = ((idx % DRONE_NCHORD_INST) + DRONE_NCHORD_INST) % DRONE_NCHORD_INST;
    if (ni == chord_inst && chord_started)
        return;   /* panel restore on every knob turn must not re-fire the strike */
    chord_inst = ni;
    if (chord_is_pad() || chord_inst == 3 || chord_inst == 8)
        chord_env = CHORD_PROF[chord_inst].atk_start;   /* bloom timbres (pads, SUNN GTR, LIFE METAL) swell per change */
    pick_env = CHORD_ATK[chord_inst].burst * (0.85f + 0.3f * rand01());
    if (!chord_is_pad() && chord_inst != 1)
        strike_env = 1.0f;
    chord_atk_trigger();
}
static void solo_live_rebuild(void)
{
    const prof_t *b = &SOLO_PROF[solo_inst];
    float lp_p = (float)solo_ipar[0] / 127.0f, dr_p = (float)solo_ipar[1] / 127.0f,
          de_p = (float)solo_ipar[2] / 127.0f, vi_p = (float)solo_ipar[3] / 127.0f,
          am_p = (float)solo_ipar[4] / 127.0f, no_p = (float)solo_ipar[5] / 127.0f,
          fo_p = (float)solo_ipar[6] / 127.0f;
    solo_live = *b;
    solo_live.lp_hz = 200.0f * fm_exp2f(lp_p * 4.907f);   /* panel 0..127 -> 200..~6000 Hz */
    solo_live.drive = 0.3f + 1.7f * dr_p;
    solo_live.det_scale = de_p * 2.5f;
    solo_live.vib_cents = vi_p * 40.0f;
    solo_live.am_depth = am_p * 0.6f;
    solo_live.noise = no_p * 0.3f;
    solo_live.f1_db = solo_live.f2_db = fo_p * fo_p * 14.0f;
    form_set(&solo_live);
}
void drone_set_solo_params(const uint8_t ipar[7])   /* FX-page timbre panels for the current instrument */
{
    int j;
    for (j = 0; j < 7; j++)
        solo_ipar[j] = ipar[j];
    solo_live_rebuild();
}
void drone_set_solo_inst(int idx)
{
    int old_off = SOLO_SEMI_OFF[solo_inst];
    if (((idx % DRONE_NSOLO_INST) + DRONE_NSOLO_INST) % DRONE_NSOLO_INST == solo_inst && solo_started)
        return;   /* panel restore on knob turns: no re-attack when unchanged */
    solo_tail_capture();   /* snapshot under the OLD instrument before switching */
    solo_inst = ((idx % DRONE_NSOLO_INST) + DRONE_NSOLO_INST) % DRONE_NSOLO_INST;
    /* pitch continuity: compensate key/octave for the register offset change
     * so switching instruments does not jump the sounding pitch */
    solo_key_idx += old_off - SOLO_SEMI_OFF[solo_inst];
    while (solo_key_idx > 28) { solo_key_idx -= 12; solo_oct++; }
    while (solo_key_idx < 0) { solo_key_idx += 12; solo_oct--; }
    if (solo_oct > 2) { solo_oct = 2; if (solo_key_idx > 28) solo_key_idx = 28; }
    if (solo_oct < 0) { solo_oct = 0; if (solo_key_idx < 0) solo_key_idx = 0; }
    solo_live_rebuild();
    solo_env = SOLO_PROF[solo_inst].atk_start;
    solo_vib_env = 0.0f;
    solo_retarget_atk();
}
void drone_set_sub_div(int down_oct)
{
    sub_down = (down_oct == 2) ? 2 : 1;
}
int drone_solo_oct(void) { return solo_oct; }
int drone_solo_key(void) { return solo_key_idx; }
float drone_solo_midi(void) { return solo_target(); }
float drone_chord_root(void) { return root_eff(); }
float drone_hold_sec(void) { return hold_sec; }
float drone_air_eff(void) { return air_eff_cur; }
float drone_level(void) { return level_env; }

static PLAT_RAM_CODE float fdn_ap(float x, float *xb, float *yb, int n)   /* series allpass g=0.5, shift-register form */
{
    float xd = xb[n - 1], yd = yb[n - 1];
    float y = ram_flushf(-0.5f * x + xd + 0.5f * yd);   /* Vibe port: denormal flush (tank tails decay into denormals) */
    int i;
    for (i = n - 1; i >= 1; i--) { xb[i] = xb[i - 1]; yb[i] = yb[i - 1]; }
    xb[0] = ram_flushf(x); yb[0] = y;
    return y;
}
static PLAT_RAM_CODE void fdn_step(float in, float fb, float damp_c, float diff_g)
{
    static const uint32_t FLEN[4] = {197u, 211u, 233u, 251u};
    float d0, d1, d2, d3, m0, m1, m2, m3, x;
    uint32_t wr = fdn_wr;
    { float a1 = fdn_ap(in, fdn_ap1x, fdn_ap1y, 53);
      x = in * (1.0f - diff_g) + fdn_ap(a1, fdn_ap2x, fdn_ap2y, 29) * diff_g; }
    d0 = fdn_line[0][(wr + 256u - FLEN[0]) & 255u];
    d1 = fdn_line[1][(wr + 256u - FLEN[1]) & 255u];
    d2 = fdn_line[2][(wr + 256u - FLEN[2]) & 255u];
    d3 = fdn_line[3][(wr + 256u - FLEN[3]) & 255u];
    fdn_damp[0] = ram_flushf(fdn_damp[0] + (d0 - fdn_damp[0]) * damp_c);
    fdn_damp[1] = ram_flushf(fdn_damp[1] + (d1 - fdn_damp[1]) * damp_c);
    fdn_damp[2] = ram_flushf(fdn_damp[2] + (d2 - fdn_damp[2]) * damp_c);
    fdn_damp[3] = ram_flushf(fdn_damp[3] + (d3 - fdn_damp[3]) * damp_c);
    d0 = fdn_damp[0]; d1 = fdn_damp[1]; d2 = fdn_damp[2]; d3 = fdn_damp[3];
    m0 = 0.5f * (d0 + d1 + d2 + d3);
    m1 = 0.5f * (d0 - d1 + d2 - d3);
    m2 = 0.5f * (d0 + d1 - d2 - d3);
    m3 = 0.5f * (d0 - d1 - d2 + d3);
    fdn_line[0][wr] = ram_flushf(m0 * fb + x * 0.5f);
    fdn_line[1][wr] = ram_flushf(m1 * fb + x * 0.5f);
    fdn_line[2][wr] = ram_flushf(m2 * fb + x * 0.5f);
    fdn_line[3][wr] = ram_flushf(m3 * fb + x * 0.5f);
    fdn_out_l = (d0 + d2) * 0.5f;
    fdn_out_r = (d1 + d3) * 0.5f;
    fdn_wr = (wr + 1u) & 255u;
}

/* ----------------------------------------------------------------- render --- */

/* ---- chord-section job for core 2 (full-rate voices; buffers joined on core 1) ---- */
static float job_sum[256];   /* chord amp+cabinet output per sample (core 2 -> core 1 mix) */
static float job_send[256];   /* chord reverb send per sample (core 2 -> core 1 tank) */
static float job_det_now, job_gen_det, job_gen_g34, job_gen_sub, job_c_morph, job_chord_pre, job_dt_sub;
static float job_gen_drv, job_bow_noise, job_sub_post, job_c_sag_a, job_c_sag_r, job_c_chpost, job_c_clip, job_c_pres, job_c_hp, job_c_mid, job_c_octdc;
static uint32_t rng_ch_state = 0x2545F491u ^ 0x51AB3C9Du;
static __attribute__((always_inline)) inline float rng_noise_ch(void)   /* core-2-local RNG (job amp noise terms; no shared-state race with core 1; inlined into chord_job) */
{
    uint32_t x = rng_ch_state;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    rng_ch_state = x;
    return (float)((int32_t)(x >> 1)) * (1.0f / 1073741824.0f) - 1.0f;
}
static float job_c_voice[5], job_bow_gain[5], job_bow_wobble[5], job_step[5];
static PLAT_RAM_CODE void chord_job(uint32_t n_arg)   /* RAM-resident job (dispatch from RAM render must reach it); helpers in RAM too */
{
    uint32_t i;
    int v;
    const prof_t *cp = &CHORD_PROF[chord_inst];
    ch_post_lp = ram_flushf(ch_post_lp); sag = ram_flushf(sag); clip_lp_ch = ram_flushf(clip_lp_ch); clip_lp_ch2 = ram_flushf(clip_lp_ch2); post_lp_ch = ram_flushf(post_lp_ch); post_lp_ch2 = ram_flushf(post_lp_ch2); ch_hp_lp = ram_flushf(ch_hp_lp); ch_mid_lp = ram_flushf(ch_mid_lp); oct_dc = ram_flushf(oct_dc); ch_pres_lp = ram_flushf(ch_pres_lp); ch_pres_lp2 = ram_flushf(ch_pres_lp2);
    for (v = 0; v < 5; v++) chord_v[v].lp = ram_flushf(chord_v[v].lp);   /* denormal guard (core-2 states) */
    for (i = 0; i < n_arg; i++) {
        float sum = 0.0f, sub = 0.0f, atks = 0.0f;
        for (v = 0; v < 5; v++) {
            if (fade_ch < 0.0001f) {   /* muted chord: advance playheads only */
                if (v == 0) {
                    chord_v[v].phase += job_dt_sub;
                    if (chord_v[v].phase >= 1.0f) chord_v[v].phase -= 1.0f;
                } else {
                    chord_v[v].spos += job_step[v];
                    while (chord_v[v].spos >= (float)CHORD_SAMPLE_LEN)
                        chord_v[v].spos -= (float)CHORD_SAMPLE_LEN;
                    if (chord_ks_voice(v)) {
                        ks_ch_wr[v - 1] += 1.0f;
                        if (ks_ch_wr[v - 1] >= 1536.0f) ks_ch_wr[v - 1] -= 1536.0f;
                        chord_osc_phase[v - 1] += job_osc_dt[v];
                        if (chord_osc_phase[v - 1] >= 1.0f) chord_osc_phase[v - 1] -= 1.0f;
                    }
                }
                continue;
            }
            {
                float tgt = chord_target_semi(v, job_det_now * cp->det_scale * job_gen_det)
                          + drift_cents[v] * 0.01f
                          + job_bow_wobble[v];
                float s;
                chord_v[v].semi += (tgt - chord_v[v].semi) * job_c_morph;
                if (v == 0) {
                    chord_v[v].phase += job_dt_sub;
                    if (chord_v[v].phase >= 1.0f) chord_v[v].phase -= 1.0f;
                    s = fm_sinf(chord_v[v].phase * 6.2831853f);
                } else if (chord_ks_voice(v)) {
                    float per = job_ks_per[v];
                    float rp = ks_ch_wr[v - 1] - per;
                    int32_t ki0;
                    float fr, s0, s1, ph, wv;
                    while (rp < 0.0f) rp += 1536.0f;
                    while (rp >= 1536.0f) rp -= 1536.0f;
                    ki0 = (int32_t)rp;
                    fr = rp - (float)ki0;
                    s0 = (float)ks_ch_buf[v - 1][ki0] * (1.0f / 20000.0f);
                    s1 = (float)ks_ch_buf[v - 1][ki0 + 1 >= 1536 ? 0 : ki0 + 1] * (1.0f / 20000.0f);
                    ph = chord_osc_phase[v - 1];
                    wv = wave_at(cp->wave, ph, job_osc_dt[v]);   /* band-limited (naive waves aliased into crackle through the saturating amp) */
                    chord_osc_phase[v - 1] = ph + job_osc_dt[v];
                    if (chord_osc_phase[v - 1] >= 1.0f) chord_osc_phase[v - 1] -= 1.0f;
                    s = (s0 + (s1 - s0) * fr) * 1.3f + wv * CHORD_OSC_BLEND[chord_inst];   /* sustained body drones under the picked string */
                    ks_ch_buf[v - 1][(int32_t)ks_ch_wr[v - 1]] = sat16ks(CHORD_KS_DAMP[chord_inst] * 0.5f * (s0 + s1));
                    ks_ch_wr[v - 1] += 1.0f;
                    if (ks_ch_wr[v - 1] >= 1536.0f) ks_ch_wr[v - 1] -= 1536.0f;
                } else {
                    uint32_t i0, i1;
                    float frac;
                    chord_v[v].spos += job_step[v];
                    while (chord_v[v].spos >= (float)CHORD_SAMPLE_LEN)
                        chord_v[v].spos -= (float)CHORD_SAMPLE_LEN;
                    i0 = (uint32_t)chord_v[v].spos;
                    frac = chord_v[v].spos - (float)i0;
                    i1 = (i0 + 1u >= (uint32_t)CHORD_SAMPLE_LEN) ? 0u : i0 + 1u;
                    s = ((float)chord_sample_data[i0] * (1.0f - frac)
                       + (float)chord_sample_data[i1] * frac) * (1.0f / 32768.0f);
                }
                chord_v[v].lp += (s - chord_v[v].lp) * job_c_voice[v];
                if (v == 0)
                    sub = CHORD_GAIN[v] * chord_v[v].lp * job_bow_gain[v] * cp->sub_scale * job_gen_sub;
                else
                    sum += CHORD_GAIN[v] * chord_v[v].lp * job_bow_gain[v] * ((v >= 3) ? job_gen_g34 : 1.0f);
            }
        }
        sum *= chord_env * job_chord_pre * fade_ch;
        float sum_raw = sum;
        sum *= 1.0f + 2.2f * strike_env;
        if (atk_ch[0].on && atk_ch[0].rt_fade > 0.0f) {
            float xf_t = atk_ch[0].age / atk_ch[0].rt_fade;
            if (xf_t < 1.0f)
                sum *= 1.0f - 0.50f * (0.5f + 0.5f * fm_cosf(xf_t * 3.14159265f));
        }
        sub *= chord_env * par.chord_vol * fade_ch;
        for (v = 0; v < 4; v++)
            atks += atkplay_next(&atk_ch[v]) * CHORD_ATKW[v];   /* RAM->RAM direct (was FAR-indirect per sample) */
        atks *= job_chord_pre * fade_ch;
        if (chf_active)
            sum = chf_apply(sum);   /* RAM->RAM direct */
        job_send[i] = sum + atks;   /* chord reverb send (tank input on core 1) */
        if (chord_inst == 7) {   /* BLACK ONE: pre-amp HP shelf (thin the fundamental region: Emperor buzz sits above the lows) */
            ch_hp_lp += (sum - ch_hp_lp) * job_c_hp;
            sum = sum * 0.18f + (sum - ch_hp_lp);   /* HP shelf softened (0.08 overshot pick transients) */
        }
        {   /* chord amp + cabinet on core 2 (owns sag/ch_post_lp/ch_am_phase state) */
            float pre = (0.15f + 0.9f * par.gain) * (0.35f + 2.6f * par.dist) * env_well;
            float xc = (sum * cp->drive * job_gen_drv
                      + atks * CHORD_ATK_PRE[chord_inst] * cp->drive * job_gen_drv
                      + par.chord_vol * fade_ch * cp->noise * 0.20f * pick_env * rng_noise_ch()
                      + par.chord_vol * fade_ch * job_bow_noise * chord_env * rng_noise_ch()) * pre;
            xc *= STRUCT_GAIN[struct_idx];   /* per-structure drive (clusters backed off) */
            if (chord_inst == 4) xc *= 2.4f;   /* FUZZ drive trimmed (plateau relief; octave term carries the grind) */
            clip_lp_ch += (xc - clip_lp_ch) * job_c_clip;
            clip_lp_ch2 += (clip_lp_ch - clip_lp_ch2) * job_c_clip;   /* 2-pole pre-clip darkening: tanh harmonics fold back as alias crackle at high SAT, esp. LF-heavy sums */
            float yc = soft_clip(clip_lp_ch2 * 0.50f);   /* stage A (multistage saturation: gentle first clipper) */
            float a = sum_raw * (cp->drive * job_gen_drv * pre * 0.85f);
            a = a < 0.0f ? -a : a;
            if (a > 1.2f) a = 1.2f;
            sag += (a - sag) * ((a > sag) ? job_c_sag_a : job_c_sag_r);
            yc *= 1.0f / (1.0f + CHORD_SAG[chord_inst] * sag);
            { float octg = CHORD_OCT[chord_inst];   /* FZ-2-style rectified octave grind, AC-coupled (DC removed: was bias-pumping following stages) */
              if (octg > 0.0f) { float aa = yc < 0.0f ? -yc : yc; float rect = soft_clip(aa * 2.5f); oct_dc += (rect - oct_dc) * job_c_octdc; yc += octg * (rect - oct_dc); } }
            if (job_istg_on) {   /* inter-stage tone stack (reference amp voicing between gain stages) */
                float o = job_istg_b0 * yc + job_istg_b1 * job_istg_st[0] + job_istg_b2 * job_istg_st[1]
                        - job_istg_a1 * job_istg_st[2] - job_istg_a2 * job_istg_st[3];
                job_istg_st[1] = job_istg_st[0]; job_istg_st[0] = yc;
                job_istg_st[3] = job_istg_st[2]; job_istg_st[2] = o;
                yc = o;
            }
            ch_mid_lp += (yc - ch_mid_lp) * job_c_mid;   /* inter-stage LP (stage B input) */
            yc = soft_clip(ch_mid_lp * 0.95f);   /* stage B cubic */
            yc += 0.08f * yc * (yc < 0.0f ? -yc : yc);   /* mild even-order warmth (tube-like) */
            if (chord_inst == 1)   /* E.BASS chord: asymmetric soft clip (strong even-term: tube-like grind on the bass drone) */
                yc = soft_clip(yc * 1.9f + 0.60f * yc * yc);   /* asym clip strengthened (was 1.6/+0.30) */
            else
                yc = soft_clip(yc * 1.25f * CHORD_CDRIVE[chord_inst] + 0.045f * yc * yc);   /* final stage (per-timbre drive trim) */
            yc *= STRUCT_MAKE[struct_idx];   /* cluster makeup (loudness held while clipper input backed off) */
            yc += sub * job_sub_post * 1.6f;   /* sub joins AFTER tanh2 (was through it: LF pumping the mids read as crackle at high LF); x1.6 keeps the small-signal level */
            if (chord_inst == 4)   /* FUZZ GTR: Melvins dual-amp blend - clean parallel under the fuzz wall (BEFORE postgain so loudness normalisation applies) */
                yc += sum * cp->drive * job_gen_drv * 0.12f * par.chord_vol;   /* clean parallel cut to a trace (was 0.45: read as clean, user verdict) */
            yc *= 0.92f * CHORD_POSTGAIN[chord_inst] * par.chord_vol;
            ch_pres_lp += (yc - ch_pres_lp) * job_c_pres;
            ch_pres_lp2 += (ch_pres_lp - ch_pres_lp2) * job_c_pres;
            yc += (yc - ch_pres_lp2) * CHORD_PRES[chord_inst];   /* post-clip presence shelf, 2-pole smoothed (BLACK brightest) */
            if (chord_inst == 1)
                yc += atks * cp->drive * job_gen_drv * 1.2f;   /* E.BASS: liked linear post path, untouched */
            yc += rng_noise_ch() * 0.006f * (0.25f + par.gain) * par.chord_vol * fade_ch;   /* idle hiss on the chord path */
            if (cp->am_hz > 0.0f) {   /* tremolo AM post-clip (pre-clip AM is compressed away by the tanh ceiling) */
                ch_am_phase += cp->am_hz / g_sr;
                if (ch_am_phase >= 1.0f) ch_am_phase -= 1.0f;
                yc *= 1.0f - cp->am_depth * (0.5f - 0.5f * fm_cosf(ch_am_phase * 6.2831853f));
            }
            ch_post_lp += (yc - ch_post_lp) * job_c_chpost;
            post_lp_ch += (ch_post_lp - post_lp_ch) * job_c_clip;
            post_lp_ch2 += (post_lp_ch - post_lp_ch2) * job_c_clip;   /* 2-pole anti-alias before cab boxcar decimation (saturation fizz leaking into band) */
            job_sum[i] = cab_process(&cab_ch, post_lp_ch2);   /* cabinet output -> mix on core 1 */
        }
    }
}

PLAT_RAM_CODE void drone_render(float *lr, uint32_t n)   /* RAM-resident audio path (hardware: XIP fetch stalls made blocks overrun - bursty/held samples) */
{
    uint32_t i;
    render_samp_total += n;
    int v;
    const prof_t *cp = &CHORD_PROF[chord_inst];
    const prof_t *sp = &solo_live;
    const atk_t *sa = &SOLO_ATK[solo_inst];
    float trem_hz, air_fb;
    float gen_lp_mult, gen_det_mult, gen_drv_mult, gen_sub_mult, gen_g34, air_wet;
    float c_voice_v[5], bow_gain_v[5], bow_wobble_v[5], bow_noise_gain, solo_swell, room_swell, sub_post, solo_lp_mult = 1.0f;
    float c_solo_lp, c_hp, c_sag_a, c_sag_r, c_env, c_morph, c_solo_glide, c_airlp, c_tail, c_chpost, c_clip, c_pres, c_chhp, c_mid, c_octdc;
    float chorus_blk = 0.0f;
    float c_chord_atk, c_solo_atk, c_pick, c_vib, c_atk_burst, c_atk_scoop, c_atk_decay, c_symp, c_fade, c_atk_rise, c_strike, c_mainoff;

    trem_hz = 0.02f * fm_exp2f(par_tgt.trem_rate * 5.3219f);   /* 0.02..0.8 Hz: very slow swell only */
    /* generative evolution, once per block (timescales are seconds-to-minutes):
     * long LFOs, random-walk drifts, hold-time feedback buildup, voicing steps */
    {
        static const float GEN_PERIOD[3] = {47.0f, 83.0f, 131.0f};
        float dt = (float)n / g_sr;
        float holdf, s1, s2, s3;
        int j;
        hold_sec += dt;
        for (j = 0; j < 3; j++) {
            gen_ph[j] += dt / GEN_PERIOD[j];
            if (gen_ph[j] >= 1.0f) gen_ph[j] -= 1.0f;
        }
        drift_det = ou_step(drift_det, 0.05f, 0.11f, dt);
        drift_lp = ou_step(drift_lp, 0.05f, 0.16f, dt);   /* deeper brightness wander */
        drift_drv = ou_step(drift_drv, 0.05f, 0.08f, dt);
        for (j = 0; j < 5; j++)
            drift_cents[j] = 4.0f * ou_step(drift_cents[j] / 4.0f, 0.02f, 0.22f, dt);  /* ~±5 cents */
        if (n >= gen_timer) {
            PLAT_FAR(gen_step)();
            PLAT_FAR(gen_timer_reset)();   /* rare (18-50 s): FAR to XIP, allowlisted */
        } else {
            gen_timer -= n;
        }
        fb_phase += dt / par.fb_time;                /* fade in over fb_time, out over fb_time */
        if (fb_phase >= 2.0f) fb_phase -= 2.0f;
        holdf = 0.45f + 0.55f * (fb_phase < 1.0f ? fb_phase : 2.0f - fb_phase);
        air_eff_cur = 1.00f * AIR_FIXED * par.fb_density * holdf;   /* room ring gain (trimmed with AIR_FIXED) */
        air_fb = air_eff_cur * (chord_inst == 8 ? 1.15f : (chord_inst == 10 ? 1.05f : 1.0f));   /* per-timbre feedback gain (trimmed) */
        s1 = fm_sinf(gen_ph[0] * 6.2831853f);
        s2 = fm_sinf(gen_ph[1] * 6.2831853f);
        s3 = fm_sinf(gen_ph[2] * 6.2831853f);
        gen_lp_mult = (0.62f + 0.75f * (0.5f + 0.5f * s1)) * fm_exp2f(drift_lp * 0.25f);
        gen_det_mult = 0.85f + 0.30f * (0.5f + 0.5f * s2);   /* gentle: 0.85..1.15x */
        gen_drv_mult = (0.85f + 0.35f * (0.5f + 0.5f * s3)) * fm_exp2f(drift_drv * 0.15f);
        {
            static const float BOW_PERIOD[5] = {11.0f, 17.0f, 23.0f, 29.0f, 37.0f};
            static const float SLOW_PERIOD[3] = {13.0f, 23.0f, 37.0f};
            int jj;
            for (jj = 0; jj < 3; jj++) {
                gen_ph_slow[jj] += dt / SLOW_PERIOD[jj];
                if (gen_ph_slow[jj] >= 1.0f) gen_ph_slow[jj] -= 1.0f;
            }
            for (jj = 0; jj < 5; jj++) {
                float bp;
                bow_ph[jj] += dt / BOW_PERIOD[jj];
                if (bow_ph[jj] >= 1.0f) bow_ph[jj] -= 1.0f;
                bp = 0.5f + 0.5f * fm_sinf(bow_ph[jj] * 6.2831853f + (float)jj * 1.7f);
                drift_amp[jj] = ou_step(drift_amp[jj], 0.08f, 0.18f, dt);
                bow_gain_v[jj] = (0.68f + 0.62f * bp)   /* chord AM breathing (floor raised: troughs made held chords nearly vanish, HW-verified) */ * fm_exp2f(drift_amp[jj] * 0.25f)
                               * (0.78f + 0.44f * (0.5f + 0.5f * fm_sinf(gen_ph_slow[0] * 6.2831853f)));
                c_voice_v[jj] = lp_coeff(cp->lp_hz * gen_lp_mult * (0.60f + 0.80f * bp) * (1.0f + CHORD_ATK[chord_inst].bright * pick_env));
                bow_wobble_v[jj] = 0.10f * fm_sinf(bow_ph[jj] * 6.2831853f);   /* ±10 cents wow on the sustained body */
            }
            if (chord_inst == 6) {   /* ORG PAD: Leslie fast pitch modulation (common doppler wobble ~6.2 Hz, Hammond rock) */
                int jj2;
                float ow;
                org_ph += dt * 6.2f;
                if (org_ph >= 1.0f) org_ph -= 1.0f;
                ow = 0.30f * fm_sinf(org_ph * 6.2831853f);
                for (jj2 = 0; jj2 < 5; jj2++) bow_wobble_v[jj2] += ow;
            }
            bow_noise_gain = 0.020f + 0.050f * (0.5f + 0.5f * fm_sinf(gen_ph_slow[0] * 6.2831853f + 1.57f));
            solo_swell = 0.82f + 0.34f * fm_sinf(gen_ph_slow[1] * 6.2831853f) + 0.14f * fm_sinf(gen_ph_slow[2] * 6.2831853f + 0.7f);   /* solo volume breathing (floor raised: was 0.10 min = near-silence troughs) */
            solo_lp_mult = 0.82f + 0.36f * (0.5f + 0.5f * fm_sinf(gen_ph_slow[2] * 6.2831853f + 1.3f));   /* solo brightness wander (generative element) */
            room_swell = 0.85f + 0.30f * (0.5f + 0.5f * fm_sinf(gen_ph_slow[1] * 6.2831853f));   /* floor raised */
        }
        chorus_phase += dt * 0.85f;   /* chorus rate ~0.85 Hz (90s clean-guitar chorus unit character) */
        if (chorus_phase >= 1.0f) chorus_phase -= 1.0f;
        chorus_blk = (solo_inst == DRONE_MDB_CLEAN_INST) ? fm_sinf(chorus_phase * 6.2831853f) * 3.5f * sp->det_scale : 0.0f;   /* cents swing, scales with the DETUNE panel (panel 0 = no chorus) */
        gen_sub_mult = 0.92f + 0.16f * (0.5f + 0.5f * s2);
        gen_g34 = 0.85f + 0.30f * (0.5f + 0.5f * s1);
        air_wet = 1.10f * AIR_FIXED * par.fb_density * holdf;   /* room return level (trimmed: wash reduction) */
        sub_post = ((sub_down == 2) ? 0.13f : 0.19f) * par.sub_vol * 2.0f;  /* default 0.5 = half of before */
    }
    c_solo_lp = lp_coeff(sp->lp_hz * solo_lp_mult * atk_lp_jit * (1.0f + sa->bright * atk_hum_bright * atk_burst * atk_burst2));
    c_tail = tau_coeff(SOLO_TAIL_TAU[tail_inst]);
    c_chpost = CHORD_POSTLP[chord_inst] > 0.0f ? lp_coeff(CHORD_POSTLP[chord_inst]) : 1.0f;
    c_clip = lp_coeff(4200.0f);   /* pre/post-clip 2-pole lowpass (both amps; corner down: less fizz into tanh) */
    c_pres = lp_coeff(1600.0f);   /* presence shelf corner (chord post-clip) */
    c_chhp = lp_coeff(200.0f);   /* BLACK ONE pre-amp HP shelf corner (was 120: still bass-heavy) */
    c_mid = lp_coeff(6500.0f);   /* inter-stage LP between clipper stages B (multistage saturation) */
    c_octdc = lp_coeff(8.0f);   /* octave-term DC tracker (AC coupling) */
    { int fv;   /* denormal flushes on core-1-owned LP states (block rate) */
      for (fv = 0; fv < 3; fv++) solo_v[fv].lp = ram_flushf(solo_v[fv].lp);
      air_lp_l = ram_flushf(air_lp_l); air_lp_r = ram_flushf(air_lp_r);
      clip_lp_so = ram_flushf(clip_lp_so); clip_lp_so2 = ram_flushf(clip_lp_so2); post_lp_so = ram_flushf(post_lp_so); post_lp_so2 = ram_flushf(post_lp_so2); so_mid_lp = ram_flushf(so_mid_lp); sag_so = ram_flushf(sag_so);
      rev_up_l1 = ram_flushf(rev_up_l1); rev_up_l2 = ram_flushf(rev_up_l2);
      rev_up_r1 = ram_flushf(rev_up_r1); rev_up_r2 = ram_flushf(rev_up_r2); }
    if (chf_inst != chord_inst) {
        PLAT_FAR(chf_set)(&CHORD_PROF[chord_inst]);
        PLAT_FAR(istg_set)(chord_inst);
        chf_inst = chord_inst;
    }
    PLAT_FAR(atkplay_block)(&atk_so);
    PLAT_FAR(atkplay_block)(&atk_ch[0]); PLAT_FAR(atkplay_block)(&atk_ch[1]); PLAT_FAR(atkplay_block)(&atk_ch[2]); PLAT_FAR(atkplay_block)(&atk_ch[3]);
    c_hp = lp_coeff(20.0f);
    c_sag_a = lp_coeff(0.3f);      /* very slow AGC attack (~0.3 Hz): no motorboating; deep slow breathing instead */
    c_sag_r = lp_coeff(1.2f);      /* slow sag release: the amp breathes */
    c_env = tau_coeff(0.08f);   /* fast well-in: chord changes hit the amp instantly (chug); swell = wow+AM in the bow layer */
    c_morph = lp_coeff(7.0f);   /* chord pitch settle ~70 ms (was 150 ms: transitions blurred into one note) */
    c_solo_glide = lp_coeff(SOLO_GLIDE[solo_inst]);
    c_airlp = lp_coeff(1800.0f);
    c_chord_atk = tau_coeff(cp->atk_tau);
    c_solo_atk = tau_coeff(sp->atk_tau);
    c_pick = tau_coeff(CHORD_ATK[chord_inst].burst_tau);
    c_strike = tau_coeff(0.30f);
    c_mainoff = tau_coeff(0.06f);
    c_vib = lp_coeff(0.25f);
    c_atk_burst = tau_coeff(sa->burst_tau);
    c_atk_scoop = tau_coeff(sa->scoop_tau);
    c_atk_decay = tau_coeff(sa->decay_tau);
    c_symp = tau_coeff(0.22f);
    c_fade = tau_coeff(0.45f);   /* same-key fade-out time (~1.5 s to silence) */
    c_atk_rise = tau_coeff(sa->rise_tau);

    float trem_gl, trem_gr, vib_semi_blk;
    float ch_gl, ch_gr, so_gl, so_gr;   /* per-section pan gains (max 50% travel) */
    uint32_t dly_tap_blk;
    float det_now;   /* per-block, after the env/par smoothing loop below */
    float dly_wet_blk;
    float chord_pre = 1.0f, solo_pre = 1.0f;   /* volume split: pre (0.3+0.7*vol, gain interaction) x post = vol (level) - hardware: linear/sqrt pre-only volumes railed the tanh by panel ~10 and then did nothing */
    float dt_solo[3], step_chord[5], dt_sub;
    {
        float ph_l = trem_phase + 0.25f;
        int vv;
        if (ph_l >= 1.0f) ph_l -= 1.0f;
        trem_gl = 1.0f - par.trem_depth * (0.5f - 0.5f * fm_cosf(ph_l * 6.2831853f));
        trem_gr = 1.0f - par.trem_depth * (0.5f - 0.5f * fm_cosf(trem_phase * 6.2831853f));
        ch_gl = par.ch_pan > 0.0f ? 1.0f - par.ch_pan : 1.0f;
        ch_gr = par.ch_pan < 0.0f ? 1.0f + par.ch_pan : 1.0f;
        so_gl = par.so_pan > 0.0f ? 1.0f - par.so_pan : 1.0f;
        so_gr = par.so_pan < 0.0f ? 1.0f + par.so_pan : 1.0f;
        { float dly_tsec = par.dly_time;
          if (solo_inst == DRONE_MDB_CLEAN_INST && dly_tsec < 0.400f) dly_tsec = 0.400f;   /* MDB delay floor raised (was 0.328): longer river echoes (user request) */
          dly_tap_blk = (uint32_t)(dly_tsec * g_sr * 0.25f); }
        if (dly_tap_blk < 1u) dly_tap_blk = 1u;
        if (dly_tap_blk >= DLY_N) dly_tap_blk = DLY_N - 1u;
        dly_wet_blk = par.dly_lvl * (solo_inst == DRONE_MDB_CLEAN_INST ? 3.0f : 1.0f);   /* MDB patch delay wet boost (was 2.2) */
        if (dly_wet_blk > 0.85f) dly_wet_blk = 0.85f;
        chord_pre = 0.30f + 0.70f * par.chord_vol;
        solo_pre = 0.30f + 0.70f * par.solo_vol;   /* pre/post volume split (see declaration): post halves below use par.chord_vol / par.solo_vol linearly as level */
        trem_phase += (float)n * trem_hz / g_sr;
        if (trem_phase >= 1.0f) trem_phase -= 1.0f;
        vib_phase_g += (float)n * sp->vib_hz / g_sr;
        if (vib_phase_g >= 1.0f) vib_phase_g -= 1.0f;
        vib_semi_blk = solo_vib_env * sp->vib_cents * 0.7f * fm_sinf(vib_phase_g * 6.2831853f) / 100.0f;
        if (solo_inst == DRONE_SCREAM_INST) {   /* SCREAM: false-fold irregularity */
            float bdt = (float)n / g_sr;
            jit_c = 22.0f * ou_step(jit_c / 22.0f, 0.6f, 0.35f, bdt);
            jit_a = 0.16f * ou_step(jit_a / 0.16f, 0.6f, 0.35f, bdt);
        } else {
            jit_c = 0.0f;
            jit_a = 0.0f;
        }
        for (vv = 0; vv < 3; vv++)
            dt_solo[vv] = 440.0f * fm_exp2f((solo_v[vv].semi - 69.0f) / 12.0f) / g_sr;
        dt_sub = 440.0f * fm_exp2f((chord_v[0].semi - 69.0f) / 12.0f) / g_sr;
        for (vv = 1; vv < 5; vv++) {
            float frq;
            step_chord[vv] = (CHORD_SAMPLE_SR / g_sr)
                           * fm_exp2f((chord_v[vv].semi - CHORD_SAMPLE_ROOT) / 12.0f);
            frq = 440.0f * fm_exp2f((chord_v[vv].semi - 69.0f) / 12.0f);
            job_ks_per[vv] = frq > 10.0f ? g_sr / frq : 1536.0f;
            if (job_ks_per[vv] > 1536.0f) job_ks_per[vv] = 1536.0f;
            job_osc_dt[vv] = frq / g_sr;
        }
    }
    for (v = 0; v < (int)n; v++) {
        par.gain += (par_tgt.gain - par.gain) * 0.002f;
        par.detune += (par_tgt.detune - par.detune) * 0.002f;
        par.trem_rate += (par_tgt.trem_rate - par.trem_rate) * 0.002f;
        par.trem_depth += (par_tgt.trem_depth - par.trem_depth) * 0.002f;
        par.sub_vol += (par_tgt.sub_vol - par.sub_vol) * 0.002f;
        par.rev_wet += (par_tgt.rev_wet - par.rev_wet) * 0.002f;
        par.solo_rev += (par_tgt.solo_rev - par.solo_rev) * 0.002f;
        par.gran_size += (par_tgt.gran_size - par.gran_size) * 0.002f;
        par.gran_density += (par_tgt.gran_density - par.gran_density) * 0.002f;
        par.gran_pitch += (par_tgt.gran_pitch - par.gran_pitch) * 0.002f;
        par.gran_spread += (par_tgt.gran_spread - par.gran_spread) * 0.002f;
        par.gran_damp += (par_tgt.gran_damp - par.gran_damp) * 0.002f;
        par.fb_time += (par_tgt.fb_time - par.fb_time) * 0.002f;
        par.solo_vol += (par_tgt.solo_vol - par.solo_vol) * 0.002f;
        par.chord_vol += (par_tgt.chord_vol - par.chord_vol) * 0.002f;
        par.fb_density += (par_tgt.fb_density - par.fb_density) * 0.002f;
        par.dist += (par_tgt.dist - par.dist) * 0.002f;
        par.ch_pan += (par_tgt.ch_pan - par.ch_pan) * 0.002f;
        par.so_pan += (par_tgt.so_pan - par.so_pan) * 0.002f;
        par.dly_time += (par_tgt.dly_time - par.dly_time) * 0.002f;
        par.dly_lvl += (par_tgt.dly_lvl - par.dly_lvl) * 0.002f;

        env_well += (1.0f - env_well) * c_env;
        chord_env += (1.0f - chord_env) * c_chord_atk;
        solo_env += (1.0f - solo_env) * c_solo_atk;
        if (solo_vib_env < 1.0f)
            solo_vib_env += (1.0f - solo_vib_env) * c_vib;
        pick_env += (0.0f - pick_env) * c_pick;
        strike_env += (0.0f - strike_env) * c_strike;
        main_gain += (main_gain_tgt - main_gain) * c_mainoff;
        atk_burst += (0.0f - atk_burst) * c_atk_burst;
        atk_burst2 += (1.0f - atk_burst2) * c_atk_rise;
        atk_scoop += (0.0f - atk_scoop) * c_atk_scoop;
        atk_decay += (sa->decay_to - atk_decay) * c_atk_decay;
        fade_ch += ((chord_muted ? 0.0f : 1.0f) - fade_ch) * c_fade;
        fade_so += ((solo_muted ? 0.0f : 1.0f) - fade_so) * c_fade;
        symp_env += (1.0f - symp_env) * c_symp;
    }
    det_now = 12.0f * par.detune;
    job_det_now = det_now; job_gen_det = gen_det_mult; job_gen_g34 = gen_g34; job_gen_sub = gen_sub_mult;
    job_c_morph = c_morph; job_chord_pre = chord_pre; job_dt_sub = dt_sub;
    job_gen_drv = gen_drv_mult; job_bow_noise = bow_noise_gain; job_sub_post = sub_post; job_c_sag_a = c_sag_a; job_c_sag_r = c_sag_r; job_c_chpost = c_chpost; job_c_clip = c_clip; job_c_pres = c_pres; job_c_hp = c_chhp; job_c_mid = c_mid; job_c_octdc = c_octdc;
    for (v = 0; v < 5; v++) { job_c_voice[v] = c_voice_v[v]; job_bow_gain[v] = bow_gain_v[v]; job_bow_wobble[v] = bow_wobble_v[v]; job_step[v] = step_chord[v]; }
    { int on2 = PLAT_FAR(plat_cpu2_on)() && PLAT_FAR(plat_cpu2_run)(chord_job, n);   /* chord section on core 2 (or inline fallback) */
      for (i = 0; i < n; i++) {
          float ssum = 0.0f, atk_samp_so = 0.0f;
        /* solo voice: detuned pair (no sub), vibrato bloom, AM growl, formants */
        {
            float vib_semi = vib_semi_blk, am_gain = 1.0f;
            float dec_mul = SOLO_KS[solo_inst] ? 1.0f : atk_decay;
            float base;
            if (solo_inst == 3) {   /* BAR.SAX supraglottic roar */
                float supra = dt_solo[1] * g_sr * 0.4f;   /* supraglottic oscillator: ~f0/2.5 clamped 55-95 Hz (research: ~77 Hz near-constant while perceived pitch moves 2:1-4:1 above it); sax = same roar mechanism on the reed */
                if (supra < 55.0f) supra = 55.0f;
                if (supra > 95.0f) supra = 95.0f;
                am_phase_g += supra / g_sr;
            }
            else
                am_phase_g += sp->am_hz / g_sr;
            if (am_phase_g >= 1.0f) am_phase_g -= 1.0f;
            if (sp->am_depth > 0.0f)
                am_gain = 1.0f - sp->am_depth * (0.5f - 0.5f * fm_cosf(am_phase_g * 6.2831853f));
            base = solo_target();
            for (v = 1; v < 3; v++) {
                float tgt = base
                    + (v == 1 ? -(det_now * sp->det_scale + atk_det_jit) / 100.0f - chorus_blk * 0.01f : 0.0f)
                    + (v == 2 ? (det_now * sp->det_scale + atk_det_jit) / 100.0f + chorus_blk * 0.01f : 0.0f);
                float dt = dt_solo[v], s;
                if (v > 0)
                    tgt += vib_semi + jit_c * 0.01f;
                solo_v[v].semi += (tgt - solo_v[v].semi) * c_solo_glide;
                if (v > 0 && atk_scoop > 0.001f)
                    dt *= fm_exp2f(sa->scoop_c * atk_scoop / 1200.0f);   /* pitch scoop at the source, not through the glide lag */
                solo_v[v].phase += dt;
                if (solo_v[v].phase >= 1.0f) solo_v[v].phase -= 1.0f;
                if (SOLO_KS[solo_inst]) {
                    float per = dt > 0.0001f ? 1.0f / dt : 200.0f;
                    float rp = ks_wr[v - 1] - per;
                    int i0;
                    float fr, s0, s1;
                    while (rp < 0.0f) rp += (float)SOLO_KS_N;
                    while (rp >= (float)SOLO_KS_N) rp -= (float)SOLO_KS_N;
                    i0 = (int)rp;
                    fr = rp - (float)i0;
                    s0 = (float)ks_buf[v - 1][i0] * (1.0f / 20000.0f);
                    s1 = (float)ks_buf[v - 1][i0 + 1 >= SOLO_KS_N ? 0 : i0 + 1] * (1.0f / 20000.0f);
                    s = (s0 + (s1 - s0) * fr) * 1.3f;
                    s += SOLO_DRONE_BLD[solo_inst] * wave_at(sp->wave, solo_v[v].phase, dt);   /* sustained drone body under the pluck (band-limited) */
                    ks_buf[v - 1][(int)ks_wr[v - 1]] = sat16ks(SOLO_KS_DAMP[solo_inst] * 0.5f * (s0 + s1));
                    ks_wr[v - 1] += 1.0f;
                    if (ks_wr[v - 1] >= (float)SOLO_KS_N) ks_wr[v - 1] -= (float)SOLO_KS_N;
                }
                else
                    s = wave_at(sp->wave, solo_v[v].phase, dt);
                solo_v[v].lp += (s - solo_v[v].lp) * c_solo_lp;
                ssum += 0.50f * solo_v[v].lp;
            }
            if (SOLO_SYMP[solo_inst] > 0.001f) {   /* sympathetic resonance: body/string partials build up after the attack */
                float dt1 = dt_solo[1];
                symp_ph2 += dt1 * 2.0f; if (symp_ph2 >= 1.0f) symp_ph2 -= 1.0f;
                symp_ph3 += dt1 * 3.0f; if (symp_ph3 >= 1.0f) symp_ph3 -= 1.0f;
                symp_ph4 += dt1 * 4.0f; if (symp_ph4 >= 1.0f) symp_ph4 -= 1.0f;
                ssum += SOLO_SYMP[solo_inst] * symp_env
                      * (fm_sinf(symp_ph2 * 6.2831853f) + 0.6f * fm_sinf(symp_ph3 * 6.2831853f) + 0.4f * fm_sinf(symp_ph4 * 6.2831853f)) * 0.5f;
            }
            if (solo_inst == DRONE_FUZZDOOM_INST) {   /* clean sub octave under the fuzz wall */
                fuzz_sub_phase += dt_solo[1] * 0.5f;
                if (fuzz_sub_phase >= 1.0f) fuzz_sub_phase -= 1.0f;
                ssum += fm_sinf(fuzz_sub_phase * 6.2831853f) * 0.55f;
            }
            if (SOLO_ATKFAM[solo_inst] < 0)   /* sampled instruments: no synth burst at all (and no wasted FAR rng call), the recording is the transient */
                ssum += sa->burst * atk_hum_burst * atk_burst * atk_burst2 * rng_noise();
            {   /* (GROWL instrument + vowel shaper removed) */
                if (solo_inst == 10)   /* SITAR: jawari buzz (AM at 2*f0 from the curved bridge contact) */
                    { float ph2 = solo_v[1].phase * 2.0f; float fr2 = ph2 >= 1.0f ? ph2 - 1.0f : ph2; ssum *= 1.0f + 0.15f * (1.0f - 4.0f * (fr2 > 0.5f ? fr2 - 0.5f : 0.5f - fr2)); }   /* jawari buzz AM at 2*f0 (triangle) */
                if (solo_inst == 2 || solo_inst == 6) {   /* CELLO / SUNN BOW: bow-hair friction noise */
                    uint32_t bx = bow_rng_state;
                    bx ^= bx << 13; bx ^= bx >> 17; bx ^= bx << 5;
                    bow_rng_state = bx;
                    ssum += (float)((int32_t)(bx >> 1)) * (1.0f / 1073741824.0f) * 0.035f * solo_env;
                }
                if (sp->noise > 0.0f)
                    ssum += sp->noise * 0.15f * solo_env * rng_noise();
                if (solo_inst == DRONE_SCREAM_INST) {
                    ssum = fm_tanhf(ssum * 1.8f) * 0.9f;   /* shriek grit before the formant bank */
                    { scream_ph += dt_solo[1] * 0.5f; if (scream_ph >= 1.0f) scream_ph -= 1.0f; ssum *= 1.0f + 0.35f * (1.0f - 4.0f * (scream_ph > 0.5f ? scream_ph - 0.5f : 0.5f - scream_ph)); }   /* false-cord AM at f0/2 (periodic distortion body) */
                }
                else if (solo_inst == 3) {
                    ssum = fm_tanhf(ssum * 1.6f) * 0.9f;   /* sax grit into the formant bank */
                    sax_hum_ph += dt_solo[1] * 0.5f;   /* hum-interference growl: sub-octave hum through the formants */
                    if (sax_hum_ph >= 1.0f) sax_hum_ph -= 1.0f;
                    ssum += (1.0f - 4.0f * (sax_hum_ph > 0.5f ? sax_hum_ph - 0.5f : 0.5f - sax_hum_ph)) * 0.22f;   /* triangle hum (AM shape immaterial) */
                }
                else if (solo_inst == DRONE_FUZZDOOM_INST) {
                    float a = ssum < 0.0f ? -ssum : ssum;
                    ssum = fm_tanhf(ssum * 3.5f) * 0.80f + fm_tanhf(a * 4.0f) * 0.28f;   /* fuzz stage hotter (was 2.5/0.75 + 3.0/0.20: read clean) */
                }
                if (form_active)
                    ssum = form_apply(ssum);
                ssum *= solo_env * am_gain * solo_swell * dec_mul * (1.0f + jit_a) * fade_so;
            }
            ssum *= main_gain;   /* released main voice (ring-out goes through the tail below) */
            atk_samp_so = atkplay_next(&atk_so) * solo_swell * fade_so;   /* real recorded attack transient over the sustain (already direct) */
            ssum += tail_next(c_solo_lp, c_tail) * solo_swell * fade_so;   /* previous note ringing under the new one */
        }

        /* solo reverb send computed in pass 2 from the lr temps */
          lr[2 * i] = ssum; lr[2 * i + 1] = atk_samp_so;   /* solo pass temps (joined in the amp pass) */
      }
      if (!on2 || PLAT_FAR(plat_cpu2_wait)() != 0)
          chord_job(n);   /* job not taken or dropped: do it here */
    }
    for (i = 0; i < n; i++) {
        float yc = job_sum[i];   /* chord amp+cabinet output from core 2 */
        float ssum = lr[2 * i], atk_samp_so = lr[2 * i + 1];
        float yl = 0.0f, yr = 0.0f;
        int32_t k;
        /* solo amp on core 1 (chord amp runs in the core-2 job; shared GAIN/DISTORTION recipe, own sag + clip) */
        {
            float pre = (0.15f + 0.9f * par.gain) * (0.35f + 2.6f * par.dist) * env_well;
            float xs = (solo_pre * ssum * sp->drive) * pre;   /* solo volume: pre-clip part of the split */
            clip_lp_so += (xs - clip_lp_so) * c_clip;
            clip_lp_so2 += (clip_lp_so - clip_lp_so2) * c_clip;   /* 2-pole pre-clip darkening (see chord amp) */
            float ys = soft_clip(clip_lp_so2 * 0.50f);   /* stage A (multistage saturation) */
            float a = ys < 0.0f ? -ys : ys;
            sag_so += (a - sag_so) * ((a > sag_so) ? c_sag_a : c_sag_r);
            ys *= 1.0f / (1.0f + 0.85f * sag_so);
            /* solo transient joins AFTER the first clip + sag: through the
             * saturating front end a level-matched transient is masked to
             * inaudibility (isolation-test measured) - the recording must
             * reach the cabinet with its own character intact */
            ys += atk_samp_so * solo_pre * sp->drive * 2.0f;
            so_mid_lp += (ys - so_mid_lp) * c_mid;   /* inter-stage LP */
            ys = soft_clip(so_mid_lp * 0.95f);   /* stage B cubic */
            ys += 0.08f * ys * (ys < 0.0f ? -ys : ys);   /* mild even-order warmth */
            ys = soft_clip(ys * 1.25f + 0.045f * ys * ys) * 0.92f * par.solo_vol * 4.0f * SOLO_POSTGAIN[solo_inst];   /* stage C; post-clip volume = level, x4 make-up, per-instrument loudness normalisation */
            {
                float ych = yc;   /* chord cabinet already applied in the core-2 job */
                post_lp_so += (ys - post_lp_so) * c_clip;
                post_lp_so2 += (post_lp_so - post_lp_so2) * c_clip;   /* 2-pole anti-alias (see chord amp) */
                float yso = cab_process(&cab_so, post_lp_so2);
                /* solo delay: mono half-rate ring tapped post-cabinet */
                {
                    dly_in_acc += yso;
                    if (++dly_phase >= 4u) {   /* quarter rate (11025 Hz): box-average decimation; post-cabinet signal is already ~5.5 kHz bandlimited */
                        float in2;
                        uint32_t tap;
                        float fb;
                        dly_phase = 0;
                        in2 = dly_in_acc * 0.25f;
                        dly_in_acc = 0.0f;
                        dly_tap_cur += ((float)dly_tap_blk - dly_tap_cur) * 0.05f;   /* glide tap changes: no repeat/skip clicks */
                        tap = (uint32_t)dly_tap_cur;
                        if (tap < 1u) tap = 1u;
                        if (tap >= DLY_N) tap = DLY_N - 1u;
                        uint32_t rd = dly_wr >= tap ? dly_wr - tap : dly_wr + (DLY_N - tap);
                        float rdv = dly_buf[rd];
                        float dv;
                        dly_lp += (rdv - dly_lp) * 0.45f;
                        fb = (solo_inst == DRONE_MDB_CLEAN_INST) ? 0.58f : 0.38f;   /* MDB: longer river repeats (fb raised) */
                        dv = in2 + fb * dly_lp;
                        dly_buf[dly_wr] = dv > 3.5f ? 3.5f : dv < -3.5f ? -3.5f : dv;
                        if (++dly_wr >= DLY_N) dly_wr = 0;
                    }
                    yso += dly_lp * dly_wet_blk * fade_so;   /* muted solo: no delay repeats outlive the fade */
                }
                yl = ych * ch_gl + yso * so_gl;
                yr = ych * ch_gr + yso * so_gr;
            }
        }

        spk_hp_l += (yl - spk_hp_l) * c_hp;
        spk_hp_r += (yr - spk_hp_r) * c_hp;
        yl = (yl - spk_hp_l) * room_swell;
        yr = (yr - spk_hp_r) * room_swell;   /* room feedback ebb and swell */

        float wet_l = 0.0f, wet_r = 0.0f;
        {   /* FDN tank (quarter rate): chord job send + solo temps + master mix, gated tails when both sides faded */
            float so_wet_r = par.solo_rev * (solo_inst == DRONE_MDB_CLEAN_INST ? 4.2f : 1.0f) * fade_so;
            if (so_wet_r > 0.40f) so_wet_r = 0.40f;
            fdn_acc += job_send[i] * par.rev_wet * CHORD_REVWET[chord_inst] * fade_ch
                     + (ssum + atk_samp_so) * par.solo_vol * so_wet_r
                     + (yl + yr) * 0.5f * 0.10f;   /* master send: small fixed amount */
            if (++fdn_ph >= 4u) {
                float fb = 0.55f + 0.15f * par.gran_size;
                float dg = 0.3f + 0.7f * (1.0f - (par.gran_density - 40.0f) / 560.0f);
                if (fb > 0.93f) fb = 0.93f;
                if (dg < 0.3f) dg = 0.3f; else if (dg > 1.0f) dg = 1.0f;
                fdn_step(fdn_acc * 0.25f, fb, par.gran_damp, dg);
                fdn_acc = 0.0f;
                fdn_ph = 0;
            }
            rev_gate += (((fade_ch + fade_so) > 0.02f ? 1.0f : 0.0f) - rev_gate) * 0.002f;
            if (rev_gate > 0.5f) fdn_cleared = 0;
            if (!fdn_cleared && rev_gate < 0.001f && (fade_ch + fade_so) <= 0.02f) {
                int li, lj;
                for (li = 0; li < 4; li++) for (lj = 0; lj < 256; lj++) fdn_line[li][lj] = 0.0f;
                fdn_out_l = fdn_out_r = 0.0f;
                fdn_cleared = 1;   /* clear once (was: full wipe every sample while muted) */
            }
            rev_up_l1 += (fdn_out_l - rev_up_l1) * c_clip; rev_up_l2 += (rev_up_l1 - rev_up_l2) * c_clip;
            rev_up_r1 += (fdn_out_r - rev_up_r1) * c_clip; rev_up_r2 += (rev_up_r1 - rev_up_r2) * c_clip;
            wet_l += rev_up_l2 * rev_gate;
            wet_r += rev_up_r2 * rev_gate;
        }

        /* tremolo (stereo offset) + air */
        {
            float g_l = trem_gl, g_r = trem_gr, rd_l, rd_r, idx_l, idx_r;
            uint32_t il, ir;

            idx_l = 2430.0f;   /* static delays: a fixed body resonance, no sweeping modulation */
            idx_r = 2690.0f;
            il = (uint32_t)idx_l; ir = (uint32_t)idx_r;
            rd_l = air_buf[0][(air_w + AIR_N - il) & (AIR_N - 1u)];
            rd_r = air_buf[1][(air_w + AIR_N - ir) & (AIR_N - 1u)];
            air_lp_l += (rd_l - air_lp_l) * c_airlp;
            air_lp_r += (rd_r - air_lp_r) * c_airlp;
            { float av = yl * g_l + air_fb * air_lp_l; air_buf[0][air_w] = av > 4.0f ? 4.0f : av < -4.0f ? -4.0f : av; }
            { float av = yr * g_r + air_fb * air_lp_r; air_buf[1][air_w] = av > 4.0f ? 4.0f : av < -4.0f ? -4.0f : av; }
            air_w = (air_w + 1u) & (AIR_N - 1u);
            for (k = 0; k < 2; k++) {
                float s = air_buf[k][air_w];
                if (!(s > -4.0f && s < 4.0f)) {
                    uint32_t j;
                    for (j = 0; j < AIR_N; j++) air_buf[k][j] = 0.0f;
                    air_lp_l = air_lp_r = 0.0f;
                }
            }
            { float air_gate = fade_ch + fade_so;   /* both sections muted/faded: room tails die with them */
              if (air_gate > 1.0f) air_gate = 1.0f;
              lr[2 * i] = soft_clip((yl * g_l + air_wet * air_gate * air_lp_l + wet_l) * 0.75f) * 0.75f;   /* final drive down again (fizz) */   /* final drive down (was 1.05: last-stage alias fizz) */
              lr[2 * i + 1] = soft_clip((yr * g_r + air_wet * air_gate * air_lp_r + wet_r) * 0.75f) * 0.75f; }
        }

        {
            float a = lr[2 * i] < 0.0f ? -lr[2 * i] : lr[2 * i];
            float b = lr[2 * i + 1] < 0.0f ? -lr[2 * i + 1] : lr[2 * i + 1];
            float m = a > b ? a : b;
            if (m > level_env) level_env = m;
            else level_env += (m - level_env) * 0.0004f;
            if (!(lr[2 * i] == lr[2 * i] && lr[2 * i + 1] == lr[2 * i + 1])) {
                PLAT_FAR(drone_init)();   /* NaN recovery (cold path): FAR to XIP, allowlisted */
                lr[2 * i] = lr[2 * i + 1] = 0.0f;
            }
        }
    }
}


void drone_set_sr(float sr) { g_sr = (sr > 8000.0f && sr < 400000.0f) ? sr : 44100.0f; }   /* Vibe port */
