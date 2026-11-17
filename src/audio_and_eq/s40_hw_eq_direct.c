/*
 * Haylou S40 Custom Firmware — Deblobbed 64-Section IEEE-754 Float JL_EQ Engine
 *
 * Replaces JieLi's proprietary closed-source lib_eq_design_coeff.a completely:
 *   1. Clean ISO C11 RBJ / Bilinear IEEE-754 float biquad synthesis for all 8
 *      public filter topologies plus 100% of lib_eq_design_coeff.a's C ABI
 *      symbols required by media.a on JL7083F6 (br50).
 *   2. Direct conversion into JL_EQ (0x00FE0C00) factored SOS layout:
 *        coeff[0] =  b0 / a0
 *        coeff[1] = -a2 / a0
 *        coeff[2] =  b2 / b0   (0.0f if b0 == 0.0f)
 *        coeff[3] = -a1 / a0
 *        coeff[4] =  b1 / b0   (0.0f if b0 == 0.0f)
 *   3. Automatic 0.45f * fs Nyquist stability guard (43,200 Hz @ 96 kHz LDAC,
 *      21,600 Hz @ 48 kHz LE Audio/UAC) that auto-bypasses ultrasonic bands to
 *      unity [1, 0, 0, 0, 0] in hardware slots without mutating user band specs.
 *   4. Independent Left & Right 64-section hardware slot management across
 *      Tier-1 EQ SRAM (0x002F0000, 20 slots = 640 B) + Tier-2 DMA SRAM spill
 *      (JL_EQ->FLT_ADR, 108 slots = 3,456 B -> 128 total stereo slots).
 *   5. Stage 1 (Haylou S40 v1.0.3.0 factory 12-band acoustic driver-resonance
 *      correction curve) + Stage 2 (User 64-band L/R float PEQ) with 64-frame
 *      glitch-free crossfade.
 */

#include "s40/s40_audio_eq.h"

#include <errno.h>
#include <math.h>
#include <string.h>

/* --------------------------------------------------------------------------
 * Compile-Time Hardware Layout Invariants
 * -------------------------------------------------------------------------- */

_Static_assert(sizeof(s40_hw_eq_slot_t) == S40_HW_EQ_SLOT_BYTES,
               "JL_EQ hardware biquad slot must be exactly 32 bytes");
_Static_assert(sizeof(s40_jl_eq_regs_t) == 32U,
               "JL_EQ_TypeDef register block at 0x00FE0C00 must be 32 bytes");
_Static_assert(S40_HW_EQ_TIER1_SLOTS + S40_HW_EQ_TIER2_SLOTS == S40_HW_EQ_TOTAL_SLOTS,
               "20 Tier-1 + 108 Tier-2 slots must equal 128 stereo hardware slots");

/* --------------------------------------------------------------------------
 * Constants & JL_EQ Register Bitfields (br50.h + hw_eq.h)
 * -------------------------------------------------------------------------- */

#define S40_PI_D                        3.14159265358979323846
#define S40_PI_F                        3.14159265358979323846f
#define S40_LN10_OVER_20_F              0.1151292546497022842f /* ln(10) / 20 */
#define S40_PEQ_XFADE_FRAMES            64U

/* JL_EQ->CON0 bitfields (0x00FE0C00 + 0x00) */
#define JL_EQ_CON0_EN                   (1UL << 0)
#define JL_EQ_CON0_START                (1UL << 1)
#define JL_EQ_CON0_RUN_NORMAL           (0UL << 2)
#define JL_EQ_CON0_IN_INT32_Q23         (1UL << 4)
#define JL_EQ_CON0_IN_FLOAT32           (2UL << 4)
#define JL_EQ_CON0_OUT_INT32_Q23        (1UL << 6)
#define JL_EQ_CON0_OUT_FLOAT32          (2UL << 6)
#define JL_EQ_CON0_OUT_CH_SHIFT         8U
#define JL_EQ_CON0_IE                   (1UL << 15)
#define JL_EQ_CON0_NSECTION_SHIFT       16U
#define JL_EQ_CON0_BUSY                 (1UL << 24)
#define JL_EQ_CON0_CLR_PND              (1UL << 30)
#define JL_EQ_CON0_PND                  (1UL << 31)

/* Internal factory curve filter kinds (matching stock S40 stream.bin MusicEq Mode 0) */
typedef enum {
    S40_FACTORY_IIR_HP     = 0, /* 2nd-order High-Pass (Q) */
    S40_FACTORY_IIR_PEQ    = 2, /* RBJ Peaking EQ (Q) */
    S40_FACTORY_IIR_LS_S   = 4, /* Slope-parameterized Low-Shelf (S = 2.0 in S40) */
    S40_FACTORY_IIR_BYPASS = 99 /* Bypassed HP_ADV / LP_ADV (order == 0 in S40) */
} s40_factory_iir_t;

typedef struct {
    uint8_t iir_kind;
    int32_t freq_hz;
    float   gain_db;
    float   q_or_slope;
} s40_factory_seg_t;

/*
 * Exact 12-band factory driver-resonance correction curve extracted verbatim
 * from Haylou S40 v1.0.3.0 stream.bin (MusicEq, uuid=0x737B, subid=48, cfg=0
 * 'NARMAL', global_gain = -6.00 dB).
 */
#define S40_DRIVER_COMP_GLOBAL_GAIN_DB  (-6.00f)

static const s40_factory_seg_t k_s40_factory_driver_curve[S40_DRIVER_COMP_BANDS] = {
    { S40_FACTORY_IIR_HP,     30,     0.00f, 0.70f }, /* Subsonic excursion protection */
    { S40_FACTORY_IIR_LS_S,  135,    +3.00f, 2.00f }, /* Sub-bass warmth shelf (S=2.0) */
    { S40_FACTORY_IIR_PEQ,   150,    -5.50f, 0.45f }, /* Upper-bass bloat cut */
    { S40_FACTORY_IIR_PEQ,   265,    -5.00f, 0.70f }, /* Lower-mid mud cut */
    { S40_FACTORY_IIR_PEQ,   700,    -1.50f, 1.00f }, /* Boxiness trim */
    { S40_FACTORY_IIR_PEQ,  1100,    -2.50f, 1.10f }, /* Cup resonance trim */
    { S40_FACTORY_IIR_PEQ,  2500,    -2.00f, 2.20f }, /* Pinna glare trim */
    { S40_FACTORY_IIR_PEQ,  6200,    -7.00f, 3.30f }, /* Primary 40mm driver breakup notch */
    { S40_FACTORY_IIR_PEQ,  8000,    -1.50f, 4.00f }, /* Sibilance trim */
    { S40_FACTORY_IIR_PEQ, 10100,    -1.00f, 4.00f }, /* Upper-treble peak trim */
    { S40_FACTORY_IIR_BYPASS, 40,     0.00f, 0.70f }, /* Stock band[10] HP_ADV order=0 */
    { S40_FACTORY_IIR_BYPASS, 18000,  0.00f, 0.70f }  /* Stock band[11] LP_ADV order=0 */
};

/* --------------------------------------------------------------------------
 * Hardware & Simulation Memory Backing (JL_EQ @ 0x00FE0C00, SRAM @ 0x002F0000)
 * -------------------------------------------------------------------------- */

/* Tier-2 DMA SRAM spill buffer: 108 biquad slots = 3,456 bytes, 32-byte aligned */
static s40_hw_eq_slot_t g_tier2_spill_slots[S40_HW_EQ_TIER2_SLOTS]
    __attribute__((aligned(32)));

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
static inline volatile s40_jl_eq_regs_t *s40_jl_eq_mmio(void)
{
    return (volatile s40_jl_eq_regs_t *)(uintptr_t)S40_HW_EQ_BASE_ADDR;
}

static inline s40_hw_eq_slot_t *s40_tier1_sram_mut(void)
{
    return (s40_hw_eq_slot_t *)(uintptr_t)S40_HW_EQ_SRAM_ADDR;
}

/* Override SDK media.a max section limit: 2 * (58 - 4) = 108 spill + 20 Tier-1 = 128 */
const int AUDIO_EQ_MAX_SECTION = 58;
#else
static s40_jl_eq_regs_t g_sim_jl_eq_regs;
static s40_hw_eq_slot_t g_sim_tier1_slots[S40_HW_EQ_TIER1_SLOTS]
    __attribute__((aligned(32)));

static inline volatile s40_jl_eq_regs_t *s40_jl_eq_mmio(void)
{
    return &g_sim_jl_eq_regs;
}

static inline s40_hw_eq_slot_t *s40_tier1_sram_mut(void)
{
    return &g_sim_tier1_slots[0];
}
#endif

/* --------------------------------------------------------------------------
 * Engine Runtime State (Stage 1 Driver Comp + Stage 2 User PEQ + Crossfade)
 * -------------------------------------------------------------------------- */

typedef struct {
    bool              initialized;
    bool              driver_comp_enabled;
    uint32_t          sample_rate_hz;
    float             preamp_l_db;
    float             preamp_r_db;

    /* Preserved user specifications (never overwritten by Nyquist auto-bypass) */
    s40_peq_band_t    user_bands_l[S40_PEQ_MAX_BANDS];
    s40_peq_band_t    user_bands_r[S40_PEQ_MAX_BANDS];

    /* Stage 1 (12-band factory acoustic curve) active slots */
    s40_hw_eq_slot_t  stage1_l[S40_DRIVER_COMP_BANDS];
    s40_hw_eq_slot_t  stage1_r[S40_DRIVER_COMP_BANDS];

    /* Glitch-free crossfade state when hot-swapping curves during active audio */
    bool              has_streamed_frames;
    uint32_t          xfade_pos;
    uint32_t          xfade_total;
    bool              prev_driver_comp_enabled;
    s40_hw_eq_slot_t  prev_stage1_l[S40_DRIVER_COMP_BANDS];
    s40_hw_eq_slot_t  prev_stage1_r[S40_DRIVER_COMP_BANDS];
    s40_hw_eq_slot_t  prev_stage2_l[S40_PEQ_MAX_BANDS];
    s40_hw_eq_slot_t  prev_stage2_r[S40_PEQ_MAX_BANDS];
} s40_eq_engine_state_t;

static s40_eq_engine_state_t g_eq;

/* --------------------------------------------------------------------------
 * Low-Level Slot Helpers & Subnormal Guard
 * -------------------------------------------------------------------------- */

static inline void s40_set_unity_sos(float sos[5])
{
    sos[0] = 1.0f;
    sos[1] = 0.0f;
    sos[2] = 0.0f;
    sos[3] = 0.0f;
    sos[4] = 0.0f;
}

static inline float s40_flush_subnormal_f32(float x)
{
    uint32_t bits = 0U;
    memcpy(&bits, &x, sizeof(bits));
    /* Match JL_EQ hw_eq_float_data_limiter(): flush |x| <= 2^-64 and NaN/Inf */
    uint32_t abs_bits = bits & 0x7FFFFFFFU;
    if (abs_bits <= 0x1F800000U || abs_bits >= 0x7F800000U) {
        return 0.0f;
    }
    return x;
}

/*
 * Map unified hardware slot index [0..127] to Tier-1 (0..19 @ 0x002F0000)
 * or Tier-2 spill (20..127 @ JL_EQ->FLT_ADR + (idx - 20) * 32).
 */
static inline s40_hw_eq_slot_t *s40_hw_slot_ptr(uint32_t slot_idx)
{
    if (slot_idx < S40_HW_EQ_TIER1_SLOTS) {
        return &s40_tier1_sram_mut()[slot_idx];
    }
    return &g_tier2_spill_slots[slot_idx - S40_HW_EQ_TIER1_SLOTS];
}

/* --------------------------------------------------------------------------
 * Exact JieLi Factored SOS Conversion & Stability Verification
 * -------------------------------------------------------------------------- */

int s40_biquad_raw_to_jl_sos(float b0, float b1, float b2,
                             float a0, float a1, float a2,
                             float sos_out[5])
{
    if (sos_out == NULL) {
        return -EINVAL;
    }
    if (!isfinite(a0) || !isfinite(a1) || !isfinite(a2) ||
        !isfinite(b0) || !isfinite(b1) || !isfinite(b2) ||
        fabsf(a0) < 1.0e-20f) {
        s40_set_unity_sos(sos_out);
        return -EDOM;
    }

    const double inv_a0 = 1.0 / (double)a0;
    sos_out[0] = (float)((double)b0 * inv_a0);
    sos_out[1] = (float)(-(double)a2 * inv_a0);
    if (b0 != 0.0f) {
        const double inv_b0 = 1.0 / (double)b0;
        sos_out[2] = (float)((double)b2 * inv_b0);
        sos_out[4] = (float)((double)b1 * inv_b0);
    } else {
        sos_out[2] = 0.0f;
        sos_out[4] = 0.0f;
    }
    sos_out[3] = (float)(-(double)a1 * inv_a0);

    for (size_t i = 0; i < 5U; ++i) {
        if (!isfinite(sos_out[i])) {
            s40_set_unity_sos(sos_out);
            return -ERANGE;
        }
    }
    return 0;
}

bool s40_biquad_sos_is_stable(const float sos[5])
{
    if (sos == NULL) {
        return false;
    }
    for (size_t i = 0; i < 5U; ++i) {
        if (!isfinite(sos[i])) {
            return false;
        }
    }

    /*
     * Characteristic polynomial of H(z) denominator 1 - c3*z^-1 - c1*z^-2:
     *   z^2 - c3*z - c1 = 0, discriminant delta = c3^2 + 4*c1
     */
    const float c1 = sos[1];
    const float c3 = sos[3];
    const float delta = (c3 * c3) + (4.0f * c1);

    if (delta < 0.0f) {
        /* Complex conjugate poles: |p|^2 = -c1 < 1  <=>  c1 > -1.0f */
        return (c1 > -1.0f) && (fabsf(c3) < 2.0f);
    }

    const float root = sqrtf(delta);
    const float p1 = 0.5f * (c3 + root);
    const float p2 = 0.5f * (c3 - root);
    return (fabsf(p1) < 1.0f) && (fabsf(p2) < 1.0f);
}

/* --------------------------------------------------------------------------
 * Drop-In Clean C Replacement for lib_eq_design_coeff.a Symbols (hw_eq.h ABI)
 * -------------------------------------------------------------------------- */

float eq_db2mag(float x)
{
    return expf(x * S40_LN10_OVER_20_F);
}

void eq_get_AllpassCoeff(void *Coeff)
{
    if (Coeff != NULL) {
        s40_set_unity_sos((float *)Coeff);
    }
}

void eq_cos_sin(float angle_half_turns, float *cos_out, float *sin_out)
{
    const float rad = S40_PI_F * angle_half_turns;
    if (cos_out != NULL) {
        *cos_out = cosf(rad);
    }
    if (sin_out != NULL) {
        *sin_out = sinf(rad);
    }
}

void eq_sqrt(float x, float *out)
{
    if (out != NULL) {
        *out = (x > 0.0f) ? sqrtf(x) : 0.0f;
    }
}

void eq_exp(float x, float *out)
{
    if (out != NULL) {
        *out = expf(x);
    }
}

float eq_ln(float x)
{
    return (x > 0.0f) ? logf(x) : -87.336544f;
}

/* SDK ABI: returns 0 when poles lie inside unit circle, -1 when unstable */
int eq_stable_check(float *coeff)
{
    return s40_biquad_sos_is_stable(coeff) ? 0 : -1;
}

static bool s40_sdk_freq_valid(int fc, int fs, float q_or_s)
{
    if (fc <= 0 || fs <= 0 || !isfinite(q_or_s) || q_or_s <= 0.0f) {
        return false;
    }
    const float f_limit = S40_PEQ_NYQUIST_GUARD_RATIO * (float)fs;
    return ((float)fc <= f_limit);
}

void design_lp(int fc, int fs, float quality_factor, float *coeff)
{
    if (coeff == NULL) {
        return;
    }
    if (!s40_sdk_freq_valid(fc, fs, quality_factor)) {
        s40_set_unity_sos(coeff);
        return;
    }
    const double w0 = (2.0 * S40_PI_D * (double)fc) / (double)fs;
    const double c = cos(w0);
    const double s = sin(w0);
    const double alpha = s / (2.0 * (double)quality_factor);

    const double b0 = 0.5 * (1.0 - c);
    const double b1 = 1.0 - c;
    const double b2 = 0.5 * (1.0 - c);
    const double a0 = 1.0 + alpha;
    const double a1 = -2.0 * c;
    const double a2 = 1.0 - alpha;

    (void)s40_biquad_raw_to_jl_sos((float)b0, (float)b1, (float)b2,
                                   (float)a0, (float)a1, (float)a2, coeff);
}

void design_hp(int fc, int fs, float quality_factor, float *coeff)
{
    if (coeff == NULL) {
        return;
    }
    if (!s40_sdk_freq_valid(fc, fs, quality_factor)) {
        s40_set_unity_sos(coeff);
        return;
    }
    const double w0 = (2.0 * S40_PI_D * (double)fc) / (double)fs;
    const double c = cos(w0);
    const double s = sin(w0);
    const double alpha = s / (2.0 * (double)quality_factor);

    const double b0 = 0.5 * (1.0 + c);
    const double b1 = -(1.0 + c);
    const double b2 = 0.5 * (1.0 + c);
    const double a0 = 1.0 + alpha;
    const double a1 = -2.0 * c;
    const double a2 = 1.0 - alpha;

    (void)s40_biquad_raw_to_jl_sos((float)b0, (float)b1, (float)b2,
                                   (float)a0, (float)a1, (float)a2, coeff);
}

void design_pe(int fc, int fs, float gain, float quality_factor, float *coeff)
{
    if (coeff == NULL) {
        return;
    }
    if (!s40_sdk_freq_valid(fc, fs, quality_factor) || !isfinite(gain) ||
        fabsf(gain) < 1.0e-6f) {
        s40_set_unity_sos(coeff);
        return;
    }
    const double w0 = (2.0 * S40_PI_D * (double)fc) / (double)fs;
    const double c = cos(w0);
    const double s = sin(w0);
    const double alpha = s / (2.0 * (double)quality_factor);
    const double A = pow(10.0, (double)gain / 40.0);

    const double b0 = 1.0 + (alpha * A);
    const double b1 = -2.0 * c;
    const double b2 = 1.0 - (alpha * A);
    const double a0 = 1.0 + (alpha / A);
    const double a1 = -2.0 * c;
    const double a2 = 1.0 - (alpha / A);

    (void)s40_biquad_raw_to_jl_sos((float)b0, (float)b1, (float)b2,
                                   (float)a0, (float)a1, (float)a2, coeff);
}

/* Slope-parameterized RBJ Low-Shelf (used by stock S40 MusicEq band[1], S=2.0) */
void design_ls(int fc, int fs, float gain, float slope, float *coeff)
{
    if (coeff == NULL) {
        return;
    }
    if (!s40_sdk_freq_valid(fc, fs, slope) || !isfinite(gain) ||
        fabsf(gain) < 1.0e-6f) {
        s40_set_unity_sos(coeff);
        return;
    }
    const double w0 = (2.0 * S40_PI_D * (double)fc) / (double)fs;
    const double c = cos(w0);
    const double s = sin(w0);
    const double A = pow(10.0, (double)gain / 40.0);
    double rad = ((A + (1.0 / A)) * ((1.0 / (double)slope) - 1.0)) + 2.0;
    if (rad < 0.0) {
        rad = 0.0;
    }
    const double alpha = 0.5 * s * sqrt(rad);
    const double beta = 2.0 * sqrt(A) * alpha;

    const double b0 = A * ((A + 1.0) - ((A - 1.0) * c) + beta);
    const double b1 = 2.0 * A * ((A - 1.0) - ((A + 1.0) * c));
    const double b2 = A * ((A + 1.0) - ((A - 1.0) * c) - beta);
    const double a0 = (A + 1.0) + ((A - 1.0) * c) + beta;
    const double a1 = -2.0 * ((A - 1.0) + ((A + 1.0) * c));
    const double a2 = (A + 1.0) + ((A - 1.0) * c) - beta;

    (void)s40_biquad_raw_to_jl_sos((float)b0, (float)b1, (float)b2,
                                   (float)a0, (float)a1, (float)a2, coeff);
}

/* Slope-parameterized RBJ High-Shelf */
void design_hs(int fc, int fs, float gain, float slope, float *coeff)
{
    if (coeff == NULL) {
        return;
    }
    if (!s40_sdk_freq_valid(fc, fs, slope) || !isfinite(gain) ||
        fabsf(gain) < 1.0e-6f) {
        s40_set_unity_sos(coeff);
        return;
    }
    const double w0 = (2.0 * S40_PI_D * (double)fc) / (double)fs;
    const double c = cos(w0);
    const double s = sin(w0);
    const double A = pow(10.0, (double)gain / 40.0);
    double rad = ((A + (1.0 / A)) * ((1.0 / (double)slope) - 1.0)) + 2.0;
    if (rad < 0.0) {
        rad = 0.0;
    }
    const double alpha = 0.5 * s * sqrt(rad);
    const double beta = 2.0 * sqrt(A) * alpha;

    const double b0 = A * ((A + 1.0) + ((A - 1.0) * c) + beta);
    const double b1 = -2.0 * A * ((A - 1.0) + ((A + 1.0) * c));
    const double b2 = A * ((A + 1.0) + ((A - 1.0) * c) - beta);
    const double a0 = (A + 1.0) - ((A - 1.0) * c) + beta;
    const double a1 = 2.0 * ((A - 1.0) - ((A + 1.0) * c));
    const double a2 = (A + 1.0) - ((A - 1.0) * c) - beta;

    (void)s40_biquad_raw_to_jl_sos((float)b0, (float)b1, (float)b2,
                                   (float)a0, (float)a1, (float)a2, coeff);
}

/* Q-parameterized RBJ Low-Shelf (EqualizerAPO / AutoEQ / Squiglink standard) */
void design_ls_Q(int fc, int fs, float gain, float quality_factor, float *coeff)
{
    if (coeff == NULL) {
        return;
    }
    if (!s40_sdk_freq_valid(fc, fs, quality_factor) || !isfinite(gain) ||
        fabsf(gain) < 1.0e-6f) {
        s40_set_unity_sos(coeff);
        return;
    }
    const double w0 = (2.0 * S40_PI_D * (double)fc) / (double)fs;
    const double c = cos(w0);
    const double s = sin(w0);
    const double alpha = s / (2.0 * (double)quality_factor);
    const double A = pow(10.0, (double)gain / 40.0);
    const double beta = 2.0 * sqrt(A) * alpha;

    const double b0 = A * ((A + 1.0) - ((A - 1.0) * c) + beta);
    const double b1 = 2.0 * A * ((A - 1.0) - ((A + 1.0) * c));
    const double b2 = A * ((A + 1.0) - ((A - 1.0) * c) - beta);
    const double a0 = (A + 1.0) + ((A - 1.0) * c) + beta;
    const double a1 = -2.0 * ((A - 1.0) + ((A + 1.0) * c));
    const double a2 = (A + 1.0) + ((A - 1.0) * c) - beta;

    (void)s40_biquad_raw_to_jl_sos((float)b0, (float)b1, (float)b2,
                                   (float)a0, (float)a1, (float)a2, coeff);
}

/* Q-parameterized RBJ High-Shelf (EqualizerAPO / AutoEQ / Squiglink standard) */
void design_hs_Q(int fc, int fs, float gain, float quality_factor, float *coeff)
{
    if (coeff == NULL) {
        return;
    }
    if (!s40_sdk_freq_valid(fc, fs, quality_factor) || !isfinite(gain) ||
        fabsf(gain) < 1.0e-6f) {
        s40_set_unity_sos(coeff);
        return;
    }
    const double w0 = (2.0 * S40_PI_D * (double)fc) / (double)fs;
    const double c = cos(w0);
    const double s = sin(w0);
    const double alpha = s / (2.0 * (double)quality_factor);
    const double A = pow(10.0, (double)gain / 40.0);
    const double beta = 2.0 * sqrt(A) * alpha;

    const double b0 = A * ((A + 1.0) + ((A - 1.0) * c) + beta);
    const double b1 = -2.0 * A * ((A - 1.0) + ((A + 1.0) * c));
    const double b2 = A * ((A + 1.0) + ((A - 1.0) * c) - beta);
    const double a0 = (A + 1.0) - ((A - 1.0) * c) + beta;
    const double a1 = 2.0 * ((A - 1.0) - ((A + 1.0) * c));
    const double a2 = (A + 1.0) - ((A - 1.0) * c) - beta;

    (void)s40_biquad_raw_to_jl_sos((float)b0, (float)b1, (float)b2,
                                   (float)a0, (float)a1, (float)a2, coeff);
}

/* Variable-order (1..7) Butterworth LPF -> ceil(order/2) factored SOS sections */
void butterworth_lp_design(int fc, int fs, int order, float *coeff)
{
    if (coeff == NULL || order <= 0) {
        return;
    }
    if (order > 7) {
        order = 7;
    }
    const int has_odd = order & 1;
    const int num_pairs = (order - has_odd) >> 1;
    const int total_sos = num_pairs + has_odd;

    if (!s40_sdk_freq_valid(fc, fs, 0.70710678f)) {
        for (int i = 0; i < total_sos; ++i) {
            s40_set_unity_sos(&coeff[i * 5]);
        }
        return;
    }

    for (int k = 0; k < num_pairs; ++k) {
        const double pole_angle = ((double)(2 * k + 1) * S40_PI_D) / (double)(2 * order);
        const float q_k = (float)(1.0 / (2.0 * sin(pole_angle)));
        design_lp(fc, fs, q_k, &coeff[k * 5]);
    }
    if (has_odd != 0) {
        /* 1st-order bilinear LPF: H(z) = (t + t*z^-1) / ((1+t) + (t-1)*z^-1) */
        const double t = tan((S40_PI_D * (double)fc) / (double)fs);
        (void)s40_biquad_raw_to_jl_sos((float)t, (float)t, 0.0f,
                                       (float)(1.0 + t), (float)(t - 1.0), 0.0f,
                                       &coeff[num_pairs * 5]);
    }
}

/* Variable-order (1..7) Butterworth HPF -> ceil(order/2) factored SOS sections */
void butterworth_hp_design(int fc, int fs, int order, float *coeff)
{
    if (coeff == NULL || order <= 0) {
        return;
    }
    if (order > 7) {
        order = 7;
    }
    const int has_odd = order & 1;
    const int num_pairs = (order - has_odd) >> 1;
    const int total_sos = num_pairs + has_odd;

    if (!s40_sdk_freq_valid(fc, fs, 0.70710678f)) {
        for (int i = 0; i < total_sos; ++i) {
            s40_set_unity_sos(&coeff[i * 5]);
        }
        return;
    }

    for (int k = 0; k < num_pairs; ++k) {
        const double pole_angle = ((double)(2 * k + 1) * S40_PI_D) / (double)(2 * order);
        const float q_k = (float)(1.0 / (2.0 * sin(pole_angle)));
        design_hp(fc, fs, q_k, &coeff[k * 5]);
    }
    if (has_odd != 0) {
        /* 1st-order bilinear HPF: H(z) = (1 - z^-1) / ((1+t) + (t-1)*z^-1) */
        const double t = tan((S40_PI_D * (double)fc) / (double)fs);
        (void)s40_biquad_raw_to_jl_sos(1.0f, -1.0f, 0.0f,
                                       (float)(1.0 + t), (float)(t - 1.0), 0.0f,
                                       &coeff[num_pairs * 5]);
    }
}

/* --------------------------------------------------------------------------
 * Arbitrary Float-Frequency RBJ Biquad Designer for All 8 Public Filter Types
 * -------------------------------------------------------------------------- */

int s40_biquad_design_sos(const s40_peq_band_t *band,
                          uint32_t sample_rate_hz,
                          float sos_out[5])
{
    if (band == NULL || sos_out == NULL) {
        return -EINVAL;
    }
    if (band->type > (uint8_t)S40_BIQUAD_ALLPASS) {
        s40_set_unity_sos(sos_out);
        return -EINVAL;
    }
    if (sample_rate_hz == 0U || !isfinite(band->freq_hz) ||
        !isfinite(band->q) || !isfinite(band->gain_db)) {
        s40_set_unity_sos(sos_out);
        return -EINVAL;
    }

    /* Disabled band or out-of-band Nyquist guard (> 0.45 * fs) -> safe unity bypass */
    const float nyquist_limit_hz = S40_PEQ_NYQUIST_GUARD_RATIO * (float)sample_rate_hz;
    if (band->enabled == 0U || band->freq_hz <= 0.0f || band->q <= 0.0f ||
        band->freq_hz > nyquist_limit_hz) {
        s40_set_unity_sos(sos_out);
        return 0;
    }

    const double w0 = (2.0 * S40_PI_D * (double)band->freq_hz) / (double)sample_rate_hz;
    const double c = cos(w0);
    const double s = sin(w0);
    const double alpha = s / (2.0 * (double)band->q);

    double b0 = 1.0;
    double b1 = 0.0;
    double b2 = 0.0;
    double a0 = 1.0;
    double a1 = 0.0;
    double a2 = 0.0;

    switch ((s40_biquad_type_t)band->type) {
    case S40_BIQUAD_PEAKING:
        if (fabsf(band->gain_db) < 1.0e-6f) {
            s40_set_unity_sos(sos_out);
            return 0;
        } else {
            const double A = pow(10.0, (double)band->gain_db / 40.0);
            b0 = 1.0 + (alpha * A);
            b1 = -2.0 * c;
            b2 = 1.0 - (alpha * A);
            a0 = 1.0 + (alpha / A);
            a1 = -2.0 * c;
            a2 = 1.0 - (alpha / A);
        }
        break;

    case S40_BIQUAD_LOW_SHELF:
        if (fabsf(band->gain_db) < 1.0e-6f) {
            s40_set_unity_sos(sos_out);
            return 0;
        } else {
            const double A = pow(10.0, (double)band->gain_db / 40.0);
            const double beta = 2.0 * sqrt(A) * alpha;
            b0 = A * ((A + 1.0) - ((A - 1.0) * c) + beta);
            b1 = 2.0 * A * ((A - 1.0) - ((A + 1.0) * c));
            b2 = A * ((A + 1.0) - ((A - 1.0) * c) - beta);
            a0 = (A + 1.0) + ((A - 1.0) * c) + beta;
            a1 = -2.0 * ((A - 1.0) + ((A + 1.0) * c));
            a2 = (A + 1.0) + ((A - 1.0) * c) - beta;
        }
        break;

    case S40_BIQUAD_HIGH_SHELF:
        if (fabsf(band->gain_db) < 1.0e-6f) {
            s40_set_unity_sos(sos_out);
            return 0;
        } else {
            const double A = pow(10.0, (double)band->gain_db / 40.0);
            const double beta = 2.0 * sqrt(A) * alpha;
            b0 = A * ((A + 1.0) + ((A - 1.0) * c) + beta);
            b1 = -2.0 * A * ((A - 1.0) + ((A + 1.0) * c));
            b2 = A * ((A + 1.0) + ((A - 1.0) * c) - beta);
            a0 = (A + 1.0) - ((A - 1.0) * c) + beta;
            a1 = 2.0 * ((A - 1.0) - ((A + 1.0) * c));
            a2 = (A + 1.0) - ((A - 1.0) * c) - beta;
        }
        break;

    case S40_BIQUAD_LPF:
        b0 = 0.5 * (1.0 - c);
        b1 = 1.0 - c;
        b2 = 0.5 * (1.0 - c);
        a0 = 1.0 + alpha;
        a1 = -2.0 * c;
        a2 = 1.0 - alpha;
        break;

    case S40_BIQUAD_HPF:
        b0 = 0.5 * (1.0 + c);
        b1 = -(1.0 + c);
        b2 = 0.5 * (1.0 + c);
        a0 = 1.0 + alpha;
        a1 = -2.0 * c;
        a2 = 1.0 - alpha;
        break;

    case S40_BIQUAD_NOTCH:
        b0 = 1.0;
        b1 = -2.0 * c;
        b2 = 1.0;
        a0 = 1.0 + alpha;
        a1 = -2.0 * c;
        a2 = 1.0 - alpha;
        break;

    case S40_BIQUAD_BANDPASS:
        /* Constant 0 dB peak gain RBJ Band-Pass */
        b0 = alpha;
        b1 = 0.0;
        b2 = -alpha;
        a0 = 1.0 + alpha;
        a1 = -2.0 * c;
        a2 = 1.0 - alpha;
        break;

    case S40_BIQUAD_ALLPASS:
        b0 = 1.0 - alpha;
        b1 = -2.0 * c;
        b2 = 1.0 + alpha;
        a0 = 1.0 + alpha;
        a1 = -2.0 * c;
        a2 = 1.0 - alpha;
        break;
    }

    int rc = s40_biquad_raw_to_jl_sos((float)b0, (float)b1, (float)b2,
                                      (float)a0, (float)a1, (float)a2, sos_out);
    if (rc != 0 || !s40_biquad_sos_is_stable(sos_out)) {
        s40_set_unity_sos(sos_out);
        return -EDOM;
    }
    return 0;
}

/* --------------------------------------------------------------------------
 * Stage 1 (Factory S40 Curve) & Stage 2 (64-Band User PEQ) Hardware Compiler
 * -------------------------------------------------------------------------- */

static void s40_compile_stage1_curve(uint32_t sample_rate_hz, bool clear_state)
{
    for (uint32_t i = 0U; i < S40_DRIVER_COMP_BANDS; ++i) {
        float sos[5];
        if (!g_eq.driver_comp_enabled) {
            s40_set_unity_sos(sos);
        } else {
            const s40_factory_seg_t *seg = &k_s40_factory_driver_curve[i];
            switch ((s40_factory_iir_t)seg->iir_kind) {
            case S40_FACTORY_IIR_HP:
                design_hp((int)seg->freq_hz, (int)sample_rate_hz, seg->q_or_slope, sos);
                break;
            case S40_FACTORY_IIR_LS_S:
                design_ls((int)seg->freq_hz, (int)sample_rate_hz, seg->gain_db, seg->q_or_slope, sos);
                break;
            case S40_FACTORY_IIR_PEQ:
                design_pe((int)seg->freq_hz, (int)sample_rate_hz, seg->gain_db, seg->q_or_slope, sos);
                break;
            case S40_FACTORY_IIR_BYPASS:
            default:
                s40_set_unity_sos(sos);
                break;
            }
            if (!s40_biquad_sos_is_stable(sos)) {
                s40_set_unity_sos(sos);
            }
        }

        if (i == 0U && g_eq.driver_comp_enabled) {
            sos[0] *= eq_db2mag(S40_DRIVER_COMP_GLOBAL_GAIN_DB);
        }

        memcpy(g_eq.stage1_l[i].coeff, sos, sizeof(sos));
        memcpy(g_eq.stage1_r[i].coeff, sos, sizeof(sos));
        if (clear_state) {
            memset(g_eq.stage1_l[i].state, 0, sizeof(g_eq.stage1_l[i].state));
            memset(g_eq.stage1_r[i].state, 0, sizeof(g_eq.stage1_r[i].state));
        }
    }
}

static void s40_compile_stage2_slots(uint32_t sample_rate_hz, bool clear_state)
{
    const float preamp_l_lin = eq_db2mag(g_eq.preamp_l_db);
    const float preamp_r_lin = eq_db2mag(g_eq.preamp_r_db);

    /* Left channel -> hardware slots [0 .. 63] (0..19 Tier-1, 20..63 Tier-2) */
    for (uint32_t b = 0U; b < S40_PEQ_MAX_BANDS; ++b) {
        float sos[5];
        (void)s40_biquad_design_sos(&g_eq.user_bands_l[b], sample_rate_hz, sos);
        if (b == 0U) {
            sos[0] *= preamp_l_lin;
        }
        s40_hw_eq_slot_t *slot = s40_hw_slot_ptr(b);
        memcpy(slot->coeff, sos, sizeof(sos));
        if (clear_state) {
            memset(slot->state, 0, sizeof(slot->state));
        }
    }

    /* Right channel -> hardware slots [64 .. 127] (all in Tier-2 spill [44..107]) */
    for (uint32_t b = 0U; b < S40_PEQ_MAX_BANDS; ++b) {
        float sos[5];
        (void)s40_biquad_design_sos(&g_eq.user_bands_r[b], sample_rate_hz, sos);
        if (b == 0U) {
            sos[0] *= preamp_r_lin;
        }
        s40_hw_eq_slot_t *slot = s40_hw_slot_ptr(S40_PEQ_MAX_BANDS + b);
        memcpy(slot->coeff, sos, sizeof(sos));
        if (clear_state) {
            memset(slot->state, 0, sizeof(slot->state));
        }
    }
}

static void s40_program_jl_eq_mmio_registers(void)
{
    volatile s40_jl_eq_regs_t *regs = s40_jl_eq_mmio();

    /* Point FLT_ADR (+0x1C) at our 32B-aligned 108-slot DMA SRAM spill array */
    regs->FLT_ADR = (uint32_t)(uintptr_t)&g_tier2_spill_slots[0];

    /* Interleaved 2-channel 32-bit sample strides (4B between L/R, 8B per frame) */
    regs->CON1 = (4UL) | (4UL << 16);
    regs->CON2 = (4UL) | (4UL << 16);
    regs->CON3 = (8UL) | (8UL << 16);

    /*
     * Configure CON0 (+0x00) for:
     *   - run_mode     = NORMAL (0)
     *   - in/out_mode  = 32-bit Q23 Hi-Res integer (1)
     *   - out_channels = 2  -> (2 - 1) << 8
     *   - nsection     = 64 -> (64 - 1) << 16 (6-bit field = 0x3F)
     */
    regs->CON0 = JL_EQ_CON0_EN |
                 JL_EQ_CON0_RUN_NORMAL |
                 JL_EQ_CON0_IN_INT32_Q23 |
                 JL_EQ_CON0_OUT_INT32_Q23 |
                 ((uint32_t)(S40_HW_EQ_MAX_CHANNELS - 1U) << JL_EQ_CON0_OUT_CH_SHIFT) |
                 JL_EQ_CON0_IE |
                 ((uint32_t)(S40_HW_EQ_MAX_SECTIONS - 1U) << JL_EQ_CON0_NSECTION_SHIFT);
}

static void s40_snapshot_for_xfade(void)
{
    g_eq.prev_driver_comp_enabled = g_eq.driver_comp_enabled;
    memcpy(g_eq.prev_stage1_l, g_eq.stage1_l, sizeof(g_eq.stage1_l));
    memcpy(g_eq.prev_stage1_r, g_eq.stage1_r, sizeof(g_eq.stage1_r));
    for (uint32_t b = 0U; b < S40_PEQ_MAX_BANDS; ++b) {
        g_eq.prev_stage2_l[b] = *s40_hw_slot_ptr(b);
        g_eq.prev_stage2_r[b] = *s40_hw_slot_ptr(S40_PEQ_MAX_BANDS + b);
    }
    g_eq.xfade_pos = 0U;
    g_eq.xfade_total = S40_PEQ_XFADE_FRAMES;
}

/* --------------------------------------------------------------------------
 * Internal Init & Public PEQ Control Functions
 * -------------------------------------------------------------------------- */

int s40_hw_eq_engine_init(void)
{
    memset(&g_eq, 0, sizeof(g_eq));
    memset(g_tier2_spill_slots, 0, sizeof(g_tier2_spill_slots));
#if !defined(CONFIG_CPU_BR50) || defined(S40_HOST_TEST)
    memset(&g_sim_jl_eq_regs, 0, sizeof(g_sim_jl_eq_regs));
    memset(g_sim_tier1_slots, 0, sizeof(g_sim_tier1_slots));
#endif

    g_eq.driver_comp_enabled = true;
    g_eq.sample_rate_hz = 48000U;
    g_eq.preamp_l_db = 0.0f;
    g_eq.preamp_r_db = 0.0f;

    for (uint32_t b = 0U; b < S40_PEQ_MAX_BANDS; ++b) {
        const s40_peq_band_t def = {
            .enabled = 0U,
            .type    = (uint8_t)S40_BIQUAD_PEAKING,
            .freq_hz = 1000.0f,
            .q       = 0.70710678f,
            .gain_db = 0.0f
        };
        g_eq.user_bands_l[b] = def;
        g_eq.user_bands_r[b] = def;
    }

    s40_compile_stage1_curve(g_eq.sample_rate_hz, true);
    s40_compile_stage2_slots(g_eq.sample_rate_hz, true);
    s40_program_jl_eq_mmio_registers();
    g_eq.initialized = true;
    return 0;
}

static void s40_ensure_initialized(void)
{
    if (!g_eq.initialized) {
        (void)s40_hw_eq_engine_init();
    }
}

int s40_peq_set_preamp(float preamp_l_db, float preamp_r_db)
{
    s40_ensure_initialized();
    if (!isfinite(preamp_l_db) || !isfinite(preamp_r_db) ||
        preamp_l_db < -60.0f || preamp_l_db > 24.0f ||
        preamp_r_db < -60.0f || preamp_r_db > 24.0f) {
        return -EINVAL;
    }
    g_eq.preamp_l_db = preamp_l_db;
    g_eq.preamp_r_db = preamp_r_db;
    return 0;
}

int s40_peq_get_preamp(float *out_preamp_l_db, float *out_preamp_r_db)
{
    s40_ensure_initialized();
    if (out_preamp_l_db != NULL) {
        *out_preamp_l_db = g_eq.preamp_l_db;
    }
    if (out_preamp_r_db != NULL) {
        *out_preamp_r_db = g_eq.preamp_r_db;
    }
    return 0;
}

int s40_peq_set_band(uint8_t channel_mask, uint8_t band_idx, const s40_peq_band_t *band)
{
    s40_ensure_initialized();
    if (band == NULL || band_idx >= S40_PEQ_MAX_BANDS) {
        return -EINVAL;
    }
    if ((channel_mask & S40_PEQ_CH_BOTH) == 0U ||
        (channel_mask & (uint8_t)~S40_PEQ_CH_BOTH) != 0U) {
        return -EINVAL;
    }
    if (band->type > (uint8_t)S40_BIQUAD_ALLPASS ||
        !isfinite(band->freq_hz) || !isfinite(band->q) || !isfinite(band->gain_db)) {
        return -EINVAL;
    }
    if (band->enabled != 0U && (band->freq_hz <= 0.0f || band->q <= 0.0f)) {
        return -EINVAL;
    }

    if ((channel_mask & S40_PEQ_CH_LEFT) != 0U) {
        g_eq.user_bands_l[band_idx] = *band;
    }
    if ((channel_mask & S40_PEQ_CH_RIGHT) != 0U) {
        g_eq.user_bands_r[band_idx] = *band;
    }
    return 0;
}

int s40_peq_get_band(uint8_t channel_mask, uint8_t band_idx, s40_peq_band_t *out_band)
{
    s40_ensure_initialized();
    if (out_band == NULL || band_idx >= S40_PEQ_MAX_BANDS) {
        return -EINVAL;
    }
    if (channel_mask == S40_PEQ_CH_LEFT || channel_mask == S40_PEQ_CH_BOTH) {
        *out_band = g_eq.user_bands_l[band_idx];
        return 0;
    }
    if (channel_mask == S40_PEQ_CH_RIGHT) {
        *out_band = g_eq.user_bands_r[band_idx];
        return 0;
    }
    return -EINVAL;
}

int s40_peq_commit(uint32_t sample_rate_hz)
{
    s40_ensure_initialized();
    if (sample_rate_hz < 8000U || sample_rate_hz > 192000U) {
        return -EINVAL;
    }

    const bool rate_changed = (sample_rate_hz != g_eq.sample_rate_hz);
    if (g_eq.has_streamed_frames && !rate_changed) {
        s40_snapshot_for_xfade();
    } else if (rate_changed) {
        g_eq.xfade_pos = 0U;
        g_eq.xfade_total = 0U;
    }

    g_eq.sample_rate_hz = sample_rate_hz;
    s40_compile_stage1_curve(sample_rate_hz, rate_changed);
    s40_compile_stage2_slots(sample_rate_hz, rate_changed);
    s40_program_jl_eq_mmio_registers();
    return 0;
}

int s40_peq_set_driver_comp_enabled(bool enabled)
{
    s40_ensure_initialized();
    if (g_eq.driver_comp_enabled == enabled) {
        return 0;
    }
    if (g_eq.has_streamed_frames) {
        s40_snapshot_for_xfade();
    }
    g_eq.driver_comp_enabled = enabled;
    s40_compile_stage1_curve(g_eq.sample_rate_hz, false);
    return 0;
}

bool s40_peq_get_driver_comp_enabled(void)
{
    s40_ensure_initialized();
    return g_eq.driver_comp_enabled;
}

uint32_t s40_peq_get_sample_rate(void)
{
    s40_ensure_initialized();
    return g_eq.sample_rate_hz;
}

/* --------------------------------------------------------------------------
 * Hardware Slot & Register Inspection Helpers
 * -------------------------------------------------------------------------- */

const s40_hw_eq_slot_t *s40_hw_eq_get_tier1_slots(void)
{
    s40_ensure_initialized();
    return s40_tier1_sram_mut();
}

const s40_hw_eq_slot_t *s40_hw_eq_get_tier2_slots(void)
{
    s40_ensure_initialized();
    return &g_tier2_spill_slots[0];
}

int s40_hw_eq_read_slot(uint32_t slot_idx, s40_hw_eq_slot_t *out_slot)
{
    s40_ensure_initialized();
    if (out_slot == NULL || slot_idx >= S40_HW_EQ_TOTAL_SLOTS) {
        return -EINVAL;
    }
    *out_slot = *s40_hw_slot_ptr(slot_idx);
    return 0;
}

uint32_t s40_hw_eq_get_con0(void)
{
    s40_ensure_initialized();
    return s40_jl_eq_mmio()->CON0;
}

uint32_t s40_hw_eq_get_flt_adr(void)
{
    s40_ensure_initialized();
    return s40_jl_eq_mmio()->FLT_ADR;
}

/* --------------------------------------------------------------------------
 * Bit-Exact JL_EQ Factored SOS Reference IEEE-754 Float Processor
 * -------------------------------------------------------------------------- */

static inline float s40_exec_jl_sos_section(s40_hw_eq_slot_t *slot, float x)
{
    /*
     * Exact JL_EQ hardware factored transfer function (DF2T state realization):
     *   H(z) = c0 * (1 + c4*z^-1 + c2*z^-2) / (1 - c3*z^-1 - c1*z^-2)
     * Fast path for unity bypass [1, 0, 0, 0, 0] with zero residual state:
     */
    const float c0 = slot->coeff[0];
    const float c1 = slot->coeff[1];
    const float c2 = slot->coeff[2];
    const float c3 = slot->coeff[3];
    const float c4 = slot->coeff[4];

    if (c0 == 1.0f && c1 == 0.0f && c2 == 0.0f && c3 == 0.0f && c4 == 0.0f &&
        slot->state[0] == 0.0f && slot->state[1] == 0.0f) {
        return x;
    }

    const float u = c0 * x;
    const float y = u + slot->state[0];
    slot->state[0] = (c4 * u) + (c3 * y) + slot->state[1];
    slot->state[1] = (c2 * u) + (c1 * y);
    return y;
}

static inline float s40_process_chain_one_sample(bool use_stage1,
                                                 s40_hw_eq_slot_t *stage1,
                                                 uint32_t stage2_slot_base,
                                                 s40_hw_eq_slot_t *alt_stage2,
                                                 float x)
{
    float s = s40_flush_subnormal_f32(x);
    if (use_stage1) {
        for (uint32_t i = 0U; i < S40_DRIVER_COMP_BANDS; ++i) {
            s = s40_exec_jl_sos_section(&stage1[i], s);
        }
    }
    if (alt_stage2 != NULL) {
        for (uint32_t b = 0U; b < S40_PEQ_MAX_BANDS; ++b) {
            s = s40_exec_jl_sos_section(&alt_stage2[b], s);
        }
    } else {
        for (uint32_t b = 0U; b < S40_PEQ_MAX_BANDS; ++b) {
            s = s40_exec_jl_sos_section(s40_hw_slot_ptr(stage2_slot_base + b), s);
        }
    }
    return s;
}

int s40_peq_process_reference_f32(float *pcm_l, float *pcm_r, uint32_t frames)
{
    s40_ensure_initialized();
    if (frames == 0U) {
        return 0;
    }
    if (pcm_l == NULL && pcm_r == NULL) {
        return -EINVAL;
    }

    for (uint32_t n = 0U; n < frames; ++n) {
        const bool in_xfade = (g_eq.xfade_pos < g_eq.xfade_total);
        float w_new = 1.0f;
        float w_old = 0.0f;
        if (in_xfade) {
            /* Smooth raised-cosine crossfade weight w_new in [0 .. 1] */
            const float t = (float)(g_eq.xfade_pos + 1U) / (float)g_eq.xfade_total;
            w_new = 0.5f - (0.5f * cosf(S40_PI_F * t));
            w_old = 1.0f - w_new;
        }

        if (pcm_l != NULL) {
            const float xl = pcm_l[n];
            float yl = s40_process_chain_one_sample(g_eq.driver_comp_enabled,
                                                    g_eq.stage1_l,
                                                    0U,
                                                    NULL,
                                                    xl);
            if (in_xfade) {
                const float yl_old = s40_process_chain_one_sample(
                    g_eq.prev_driver_comp_enabled,
                    g_eq.prev_stage1_l,
                    0U,
                    g_eq.prev_stage2_l,
                    xl);
                yl = (w_old * yl_old) + (w_new * yl);
            }
            pcm_l[n] = yl;
        }

        if (pcm_r != NULL) {
            const float xr = pcm_r[n];
            float yr = s40_process_chain_one_sample(g_eq.driver_comp_enabled,
                                                    g_eq.stage1_r,
                                                    S40_PEQ_MAX_BANDS,
                                                    NULL,
                                                    xr);
            if (in_xfade) {
                const float yr_old = s40_process_chain_one_sample(
                    g_eq.prev_driver_comp_enabled,
                    g_eq.prev_stage1_r,
                    S40_PEQ_MAX_BANDS,
                    g_eq.prev_stage2_r,
                    xr);
                yr = (w_old * yr_old) + (w_new * yr);
            }
            pcm_r[n] = yr;
        }

        if (in_xfade) {
            g_eq.xfade_pos++;
        }
    }

    g_eq.has_streamed_frames = true;
    return 0;
}
