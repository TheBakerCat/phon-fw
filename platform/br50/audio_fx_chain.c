/*
 * Phon S40 (br50) — Lock-Free Live Psychoacoustics (C1-C3), 48 kHz Convolver (C4)
 * & Clickless 64-Frame Dry/Wet Crossfade Engine
 *
 * Real-time & memory invariants:
 *   - ZERO os_mutex_pend() AND ZERO <stdatomic.h> / __sync_* CAS in the audio
 *     thread: naturally aligned volatile slots + csync memory barriers provide
 *     lock-free double-buffered handoff with zero cli/lockset on hot frames.
 *   - ZERO double-precision soft-float (__muldf3 / __adddf3 / __divdf3) in the
 *     audio thread: all biquad SOS and target coefficients are precomputed on
 *     the control/writer side under g_writer_mutex and copied as pure float32
 *     into audio-thread-local state without resetting active filter delays.
 *   - ZERO JL_FFT contention: Convolver uses pure-float32 hardware-FPU (+fprev1)
 *     512-pt FFT with .rodata twiddle LUTs so JL_FFT belongs 100% exclusively to
 *     lib_ldac_dec.a on Core 1.
 *   - Zero-heap static RAM0 Convolver instance + static IR scratch buffer
 *     eliminates dynamic heap fragmentation / low-heap failures under LDAC+ANC.
 *   - 100% non-blocking btstack GATT callbacks: preset/IR swaps & clears stage
 *     pending jobs in <20 us and run ramp-down + RFFT partition loading inside
 *     phon_br50_fx_poll() on app_core (never blocking the BLE ATT mutex).
 *   - 64-frame stereo float chunking (in audio-thread-only BSS) keeps every stack
 *     frame strictly < 512 B, with independent 4 ms per-module clickless slews.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "audio_fx_chain.h"
#include "a2dp_player.h"

#include "phon/dsp/convolver.h"
#include "phon/dsp/loudness.h"
#include "phon/dsp/psycho_fx.h"
#include "phon/dsp/spatial_bs2b.h"
#include "phon/proto/gatt_router.h"

#include "system/includes.h"
#include "system/malloc.h"
#include "clock_manager.h"

#include <string.h>

extern void phon_log(const char *fmt, ...);

#define PHON_FX_CHUNK_FRAMES      64u
#define PHON_FX_MOD_COUNT         4u
#define PHON_FX_MOD_SLEW_STEP     (1.0f / 192.0f) /* 4.0 ms @ 48 kHz clickless wet/dry slew */
#define PHON_FX_PCM24_INV_SCALE   (1.0f / 8388608.0f)
#define PHON_FX_PCM24_MAX_F       8388607.0f
#define PHON_FX_Q23_CLAMP_F       8.0f

enum {
    PHON_FX_MOD_LOUDNESS = 0,
    PHON_FX_MOD_SPATIAL  = 1,
    PHON_FX_MOD_TUBE     = 2,
    PHON_FX_MOD_PBASS    = 3,
};

static const uint8_t k_fx_mod_flags[PHON_FX_MOD_COUNT] = {
    PHON_PSYCHO_FLAG_LOUDNESS_EN,
    PHON_PSYCHO_FLAG_SPATIAL_MS_EN,
    PHON_PSYCHO_FLAG_TUBE_EN,
    PHON_PSYCHO_FLAG_PBASS_EN,
};

static inline void phon_fx_smp_mb(void)
{
    __asm__ volatile("csync" ::: "memory");
}

/* Precomputed float32-only psychoacoustics coefficient bundle (writer -> audio) */
typedef struct {
    uint32_t           sample_rate_hz;
    uint8_t            flags;
    phon_loudness_t     loud;
    phon_spatial_bs2b_t spatial;
    phon_tube_warmth_t  tube;
    phon_psycho_bass_t  pbass;
} phon_fx_coeff_slot_t;

/* Precomputed float32-only Convolver target bundle (writer -> audio) */
typedef struct {
    bool  enabled;
    float active_target;
    float wet_target;
    float gain_target;
} phon_fx_conv_param_slot_t;

/* Audio-thread-exclusive DSP states (never touched by control/GATT writers) */
typedef struct {
    bool               initialized;
    bool               conv_ramping_down;
    uint8_t            active_flags;
    uint32_t           sample_rate_hz;
    uint32_t           applied_coeff_gen;
    uint32_t           applied_start_gen;
    uint32_t           applied_conv_gen;
    float              mix_cur[PHON_FX_MOD_COUNT];
    phon_loudness_t     loud;
    phon_spatial_bs2b_t spatial;
    phon_tube_warmth_t  tube;
    phon_psycho_bass_t  pbass;
    float              chunk_l[PHON_FX_CHUNK_FRAMES];
    float              chunk_r[PHON_FX_CHUNK_FRAMES];
    float              wet_l[PHON_FX_CHUNK_FRAMES];
    float              wet_r[PHON_FX_CHUNK_FRAMES];
} phon_br50_fx_audio_t;

static phon_br50_fx_audio_t g_audio;

/* Control-path writer serialization (NEVER acquired by audio thread!) */
static OS_MUTEX              g_writer_mutex;
static bool                  g_fx_clk_held;
static uint32_t              g_fx_clk_hz;
static volatile bool         g_fx_streaming;
static phon_psycho_wire_cfg_t g_writer_psycho;
static uint32_t              g_writer_sr = 48000u;
static uint8_t               g_writer_a2dp_vol_pct = 100u;
static volatile uint8_t      g_writer_vol_hint = 0xFFu;

/* Lock-free double-buffered float32 psychoacoustics coefficients */
static phon_fx_coeff_slot_t   g_coeff_slots[2];
static volatile uint8_t      g_coeff_slot_idx;
static volatile uint32_t     g_coeff_gen;
static volatile uint8_t      g_psycho_active_hint;

/* Lock-free stream start notification */
static volatile uint32_t     g_stream_start_gen;

/* Zero-heap static RAM0 Convolver instance + static IR scratch + async app_core worker */
typedef enum {
    PHON_CONV_JOB_NONE = 0,
    PHON_CONV_JOB_LOAD_BUILTIN,
    PHON_CONV_JOB_LOAD_CUSTOM,
    PHON_CONV_JOB_CLEAR,
} phon_conv_job_kind_t;

typedef enum {
    PHON_CONV_W_IDLE = 0,
    PHON_CONV_W_RAMP_DOWN = 1,
} phon_conv_worker_state_t;

static phon_convolver_t           g_conv_inst __attribute__((aligned(8)));
static phon_convolver_t *volatile g_conv_ptr;
static volatile uint32_t         g_conv_in_audio;
static phon_fx_conv_param_slot_t  g_conv_param_slots[2];
static volatile uint8_t          g_conv_param_idx;
static volatile uint32_t         g_conv_param_gen;
static volatile uint8_t          g_conv_active_hint; /* Audio-thread live hint */
static volatile uint8_t          g_conv_user_en;     /* GATT status shadow */
static volatile bool             g_conv_upload_busy; /* Guards fdl[0..1] during 0x16 upload */
static uint8_t                   g_conv_wet_pct = 100u;
static int8_t                    g_conv_gain_x10 = 0;
static uint8_t                   g_conv_src_ch = 0u;
static uint16_t                  g_conv_taps = 0u;

/* Staged Convolver request (written in <20 us on btstack, executed by phon_br50_fx_poll) */
static volatile uint8_t          g_conv_job_kind;
static uint8_t                   g_conv_job_preset;
static uint16_t                  g_conv_job_taps;
static uint8_t                   g_conv_job_src_ch;
static bool                      g_conv_job_enable;
static uint8_t                   g_conv_w_state;
static uint32_t                  g_conv_w_ramp_start_ms;

static bool psycho_flags_any_enabled(uint8_t flags)
{
    return (flags & (PHON_PSYCHO_FLAG_LOUDNESS_EN | PHON_PSYCHO_FLAG_SPATIAL_MS_EN |
                     PHON_PSYCHO_FLAG_TUBE_EN | PHON_PSYCHO_FLAG_PBASS_EN)) != 0u;
}

/* --- Control-Thread Coefficient Precomputation (Double Allowed Here Only) --- */

static void writer_build_coeff_slot(phon_fx_coeff_slot_t *out,
                                    const phon_psycho_wire_cfg_t *w,
                                    uint32_t sr,
                                    uint8_t a2dp_vol_pct)
{
    out->sample_rate_hz = sr;
    out->flags          = w->flags;

    /* Always compute active coefficients (enabled=true); per-module ON/OFF and
     * 4 ms clickless wet/dry slews are gated by out->flags on the audio thread. */
    phon_loudness_cfg_t lcfg;
    phon_loudness_default_cfg(&lcfg);
    lcfg.enabled       = true;
    lcfg.auto_headroom = (w->flags & PHON_PSYCHO_FLAG_LOUD_HEADROOM) != 0u;
    lcfg.ref_spl_db    = (float)w->loud_ref_spl;
    lcfg.strength      = (float)w->loud_strength_pct * 0.01f;
    (void)phon_loudness_init(&out->loud, sr, &lcfg);
    const uint8_t vol_pct = (w->loud_vol_override_pct == PHON_PSYCHO_VOL_FOLLOW_A2DP)
                                ? a2dp_vol_pct
                                : w->loud_vol_override_pct;
    (void)phon_loudness_set_volume_step(&out->loud, vol_pct, 100u);

    phon_spatial_cfg_t scfg;
    phon_spatial_default_cfg(&scfg);
    scfg.enabled        = true;
    scfg.preset         = (phon_bs2b_preset_t)w->bs2b_preset;
    scfg.custom_fcut_hz = (float)w->crossfeed_fcut_hz;
    scfg.custom_feed_db = (float)w->crossfeed_feed_db_x10 * 0.1f;
    scfg.ms_width       = (float)w->ms_width_pct * 0.01f;
    scfg.clip_protect   = (w->flags & PHON_PSYCHO_FLAG_MS_CLIP_PROTECT) != 0u;
    (void)phon_spatial_init(&out->spatial, sr, &scfg);

    phon_tube_cfg_t tcfg;
    phon_tube_default_cfg(&tcfg);
    tcfg.enabled = true;
    tcfg.drive   = (float)w->tube_drive_pct * 0.01f;
    tcfg.warmth  = (float)w->tube_warmth_pct * 0.01f;
    tcfg.blend   = (float)w->tube_blend_pct * 0.01f;
    (void)phon_tube_init(&out->tube, sr, &tcfg);

    phon_psycho_bass_cfg_t bcfg;
    phon_psycho_bass_default_cfg(&bcfg);
    float pb_fc = (float)w->pbass_cutoff_hz;
    if (pb_fc < 45.0f) { pb_fc = 45.0f; } else if (pb_fc > 140.0f) { pb_fc = 140.0f; }
    bcfg.enabled   = true;
    bcfg.cutoff_hz = pb_fc;
    bcfg.blend     = (float)w->pbass_blend_pct * 0.01f;
    bcfg.drive     = (float)w->pbass_drive_x10 * 0.1f;
    (void)phon_psycho_bass_init(&out->pbass, sr, &bcfg);
}

static void writer_publish_psycho_locked(void)
{
    const uint8_t next = (uint8_t)((g_coeff_slot_idx ^ 1u) & 1u);
    writer_build_coeff_slot(&g_coeff_slots[next],
                            &g_writer_psycho,
                            g_writer_sr,
                            g_writer_a2dp_vol_pct);
    phon_fx_smp_mb();
    g_coeff_slot_idx     = next;
    g_psycho_active_hint = psycho_flags_any_enabled(g_writer_psycho.flags) ? 1u : 0u;
    phon_fx_smp_mb();
    g_coeff_gen          = g_coeff_gen + 1u;
    phon_fx_smp_mb();
}

static void writer_publish_conv_params_locked(bool en, bool has_ir)
{
    phon_convolver_cfg_t ccfg;
    phon_convolver_default_cfg(&ccfg);
    ccfg.enabled = en && has_ir;
    ccfg.wet_mix = (float)g_conv_wet_pct * 0.01f;
    ccfg.gain_db = (float)g_conv_gain_x10 * 0.1f;

    float act_t = 0.0f;
    float wet_t = ccfg.wet_mix;
    float gain_t = 1.0f;
    (void)phon_convolver_stage_targets(&ccfg, has_ir, &act_t, &wet_t, &gain_t);

    const uint8_t next = (uint8_t)((g_conv_param_idx ^ 1u) & 1u);
    g_conv_param_slots[next].enabled       = ccfg.enabled;
    g_conv_param_slots[next].active_target = act_t;
    g_conv_param_slots[next].wet_target    = wet_t;
    g_conv_param_slots[next].gain_target   = gain_t;
    phon_fx_smp_mb();
    g_conv_param_idx   = next;
    g_conv_active_hint = ccfg.enabled ? 1u : 0u;
    phon_fx_smp_mb();
    g_conv_param_gen   = g_conv_param_gen + 1u;
    phon_fx_smp_mb();
}

/* --- Audio-Thread Pure-Float32 Coefficient Sync (ZERO double / ZERO reset) --- */

static void audio_reset_psycho_delays(void)
{
    phon_loudness_reset(&g_audio.loud);
    g_audio.loud.gain_cur = g_audio.loud.gain_target;
    phon_spatial_reset(&g_audio.spatial);
    phon_tube_reset(&g_audio.tube);
    phon_psycho_bass_reset(&g_audio.pbass);
}

static void audio_copy_coeffs_preserve_state(const phon_fx_coeff_slot_t *s,
                                             bool reset_all)
{
    const bool sr_changed = (s->sample_rate_hz != g_audio.sample_rate_hz);
    g_audio.sample_rate_hz = s->sample_rate_hz;
    g_audio.active_flags   = s->flags;

    if (reset_all || sr_changed) {
        g_audio.loud          = s->loud;
        g_audio.loud.gain_cur = s->loud.gain_target;
        g_audio.spatial       = s->spatial;
        g_audio.tube          = s->tube;
        g_audio.pbass         = s->pbass;
        memset(g_audio.mix_cur, 0, sizeof(g_audio.mix_cur));
        return;
    }

    /* 1. Loudness: if silent & turning ON, reset clean; if live, preserve DF2T delays */
    if ((s->flags & PHON_PSYCHO_FLAG_LOUDNESS_EN) != 0u) {
        if (g_audio.mix_cur[PHON_FX_MOD_LOUDNESS] <= 0.0f) {
            g_audio.loud          = s->loud;
            g_audio.loud.gain_cur = s->loud.gain_target;
        } else {
            g_audio.loud.sample_rate_hz = s->loud.sample_rate_hz;
            g_audio.loud.cfg            = s->loud.cfg;
            g_audio.loud.volume_norm    = s->loud.volume_norm;
            g_audio.loud.current        = s->loud.current;
            memcpy(g_audio.loud.sos_bass,   s->loud.sos_bass,   sizeof(g_audio.loud.sos_bass));
            memcpy(g_audio.loud.sos_treble, s->loud.sos_treble, sizeof(g_audio.loud.sos_treble));
            g_audio.loud.gain_target    = s->loud.gain_target;
            g_audio.loud.smooth_alpha   = s->loud.smooth_alpha;
        }
    }

    /* 2. Spatial BS2B + M/S: preserve 1-pole & smooth limiter states while live */
    if ((s->flags & PHON_PSYCHO_FLAG_SPATIAL_MS_EN) != 0u) {
        if (g_audio.mix_cur[PHON_FX_MOD_SPATIAL] <= 0.0f) {
            g_audio.spatial = s->spatial;
        } else {
            g_audio.spatial.sample_rate_hz = s->spatial.sample_rate_hz;
            g_audio.spatial.cfg            = s->spatial.cfg;
            g_audio.spatial.active_fcut_hz = s->spatial.active_fcut_hz;
            g_audio.spatial.active_feed_db = s->spatial.active_feed_db;
            g_audio.spatial.bs2b_b0        = s->spatial.bs2b_b0;
            g_audio.spatial.bs2b_a1        = s->spatial.bs2b_a1;
            g_audio.spatial.bs2b_k         = s->spatial.bs2b_k;
            g_audio.spatial.lim_rel_alpha  = s->spatial.lim_rel_alpha;
        }
    }

    /* 3. Warm Tube: preserve DC & LP states while live */
    if ((s->flags & PHON_PSYCHO_FLAG_TUBE_EN) != 0u) {
        if (g_audio.mix_cur[PHON_FX_MOD_TUBE] <= 0.0f) {
            g_audio.tube = s->tube;
        } else {
            g_audio.tube.sample_rate_hz = s->tube.sample_rate_hz;
            g_audio.tube.cfg            = s->tube.cfg;
            g_audio.tube.k_drive        = s->tube.k_drive;
            g_audio.tube.c2_asym        = s->tube.c2_asym;
            g_audio.tube.inv_norm       = s->tube.inv_norm;
            g_audio.tube.dc_r           = s->tube.dc_r;
            g_audio.tube.lp_alpha       = s->tube.lp_alpha;
        }
    }

    /* 4. Psycho-Bass: preserve DF2T states while live */
    if ((s->flags & PHON_PSYCHO_FLAG_PBASS_EN) != 0u) {
        if (g_audio.mix_cur[PHON_FX_MOD_PBASS] <= 0.0f) {
            g_audio.pbass = s->pbass;
        } else {
            g_audio.pbass.sample_rate_hz = s->pbass.sample_rate_hz;
            g_audio.pbass.cfg            = s->pbass.cfg;
            g_audio.pbass.env_atk_alpha  = s->pbass.env_atk_alpha;
            g_audio.pbass.env_rel_alpha  = s->pbass.env_rel_alpha;
            memcpy(g_audio.pbass.sos_sub_hp,  s->pbass.sos_sub_hp,  sizeof(g_audio.pbass.sos_sub_hp));
            memcpy(g_audio.pbass.sos_sub_lp,  s->pbass.sos_sub_lp,  sizeof(g_audio.pbass.sos_sub_lp));
            memcpy(g_audio.pbass.sos_harm_hp, s->pbass.sos_harm_hp, sizeof(g_audio.pbass.sos_harm_hp));
            memcpy(g_audio.pbass.sos_harm_lp, s->pbass.sos_harm_lp, sizeof(g_audio.pbass.sos_harm_lp));
        }
    }
}

/* --- Control-Side Built-in Studio IR Presets & Convolver Lifecycle --- */

static float fx_inv_sqrtf_pos(float x)
{
    if (x <= 1.0e-12f) { return 1.0f; }
    union { float f; uint32_t u; } v = { .f = x };
    v.u = 0x5f3759dfu - (v.u >> 1u);
    float y = v.f;
    y = y * (1.5f - (0.5f * x * y * y));
    y = y * (1.5f - (0.5f * x * y * y));
    y = y * (1.5f - (0.5f * x * y * y));
    return y;
}

static uint32_t fx_xorshift32(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13u;
    x ^= x >> 17u;
    x ^= x << 5u;
    *state = x;
    return x;
}

/* Synthesizes stereo 48 kHz studio room IR normalized to unity L2 energy:
 *   0 = Studio Nearfield (256 taps / 5.33 ms)
 *   1 = Warm Mastering Room (384 taps / 8.00 ms)
 *   2 = Tight Monitor (256 taps / 5.33 ms) */
static void fx_synth_builtin_ir(uint8_t preset_id, float *ir_l, float *ir_r, uint16_t taps)
{
    memset(ir_l, 0, (size_t)taps * sizeof(float));
    memset(ir_r, 0, (size_t)taps * sizeof(float));

    ir_l[0] = 1.0f;
    ir_r[0] = 1.0f;

    float env_init = 0.022f;
    float decay    = 0.985f;
    float lp_alpha = 0.42f;

    if (preset_id == 1u) {
        /* Warm Mastering Room (384 taps): lush wooden early reflections + warm air */
        env_init = 0.028f;
        decay    = 0.990f;
        lp_alpha = 0.28f;
        ir_l[15] += 0.055f; ir_l[16] += 0.045f; ir_r[15] += 0.055f; ir_r[16] += 0.045f;
        ir_l[31] += 0.145f; ir_r[35] += 0.140f;
        ir_l[67] -= 0.105f; ir_r[73] -= 0.100f;
        ir_l[118] += 0.078f; ir_r[127] += 0.075f;
        ir_l[181] -= 0.052f; ir_r[193] -= 0.050f;
        ir_l[257] += 0.034f; ir_r[269] += 0.032f;
        ir_l[331] -= 0.020f; ir_r[347] -= 0.019f;
    } else if (preset_id == 2u) {
        /* Tight Monitor (256 taps): focused nearfield punch + fast controlled decay */
        env_init = 0.014f;
        decay    = 0.974f;
        lp_alpha = 0.55f;
        ir_l[13] += 0.035f; ir_l[14] += 0.025f; ir_r[13] += 0.035f; ir_r[14] += 0.025f;
        ir_l[19] += 0.095f; ir_r[22] += 0.092f;
        ir_l[41] -= 0.062f; ir_r[46] -= 0.060f;
        ir_l[79] += 0.036f; ir_r[85] += 0.034f;
    } else {
        /* Studio Nearfield (256 taps): natural out-of-head speaker crosstalk + air */
        ir_l[14] += 0.048f; ir_l[15] += 0.038f; ir_r[14] += 0.048f; ir_r[15] += 0.038f;
        ir_l[23] += 0.130f; ir_r[26] += 0.125f;
        ir_l[47] -= 0.090f; ir_r[52] -= 0.088f;
        ir_l[89] += 0.065f; ir_r[94] += 0.062f;
        ir_l[137] -= 0.044f; ir_r[143] -= 0.042f;
        ir_l[193] += 0.026f; ir_r[201] += 0.025f;
    }

    uint32_t seed_l = 0x9E3779B9u ^ ((uint32_t)preset_id * 0x45D9F3Bu);
    uint32_t seed_r = 0x85EBCA6Bu ^ ((uint32_t)preset_id * 0x27D4EB2Fu);
    float env = env_init;
    float lp_l = 0.0f;
    float lp_r = 0.0f;
    for (uint16_t k = 18u; k < taps; k++) {
        const float nl = ((float)(int32_t)(fx_xorshift32(&seed_l) & 0xFFFFu) - 32768.0f) * (1.0f / 32768.0f);
        const float nr = ((float)(int32_t)(fx_xorshift32(&seed_r) & 0xFFFFu) - 32768.0f) * (1.0f / 32768.0f);
        lp_l += lp_alpha * ((nl * env) - lp_l);
        lp_r += lp_alpha * ((nr * env) - lp_r);
        ir_l[k] += lp_l;
        ir_r[k] += lp_r;
        env *= decay;
    }

    /* Zero-mean tail (k >= 1) so DC response stays flat, then normalize L2 energy to 1.0 */
    float sum_l = 0.0f;
    float sum_r = 0.0f;
    for (uint16_t k = 1u; k < taps; k++) {
        sum_l += ir_l[k];
        sum_r += ir_r[k];
    }
    const float inv_tail = 1.0f / (float)(taps - 1u);
    const float mean_l   = sum_l * inv_tail;
    const float mean_r   = sum_r * inv_tail;

    float e2 = (ir_l[0] * ir_l[0]) + (ir_r[0] * ir_r[0]);
    for (uint16_t k = 1u; k < taps; k++) {
        ir_l[k] -= mean_l;
        ir_r[k] -= mean_r;
        e2 += (ir_l[k] * ir_l[k]) + (ir_r[k] * ir_r[k]);
    }
    const float norm = fx_inv_sqrtf_pos(0.5f * e2);
    for (uint16_t k = 0u; k < taps; k++) {
        ir_l[k] *= norm;
        ir_r[k] *= norm;
    }
}

static bool conv_wait_audio_quiescent(void)
{
    for (unsigned i = 0u; i < 25u; i++) {
        phon_fx_smp_mb();
        if (g_conv_in_audio == 0u) {
            return true;
        }
        os_time_dly(1);
    }
    phon_fx_smp_mb();
    return g_conv_in_audio == 0u;
}

static phon_convolver_t *conv_detach_ptr(void)
{
    local_irq_disable();
    phon_convolver_t *old_conv = g_conv_ptr;
    g_conv_ptr = NULL;
    g_conv_active_hint = 0u;
    phon_fx_smp_mb();
    local_irq_enable();
    return old_conv;
}

static uint32_t fx_desired_clock_hz(void)
{
    const bool conv_busy = (g_conv_job_kind != (uint8_t)PHON_CONV_JOB_NONE) ||
                           (g_conv_w_state != (uint8_t)PHON_CONV_W_IDLE);
    const bool fx_active = g_fx_streaming &&
                           ((g_psycho_active_hint != 0u) || (g_conv_active_hint != 0u));
    if (!fx_active && !conv_busy) {
        return 0u;
    }
    const uint32_t sr = (g_audio.sample_rate_hz != 0u) ? g_audio.sample_rate_hz : g_writer_sr;
    if ((g_conv_active_hint != 0u) || conv_busy || (sr > 48000u)) {
        return 192000000u;
    }
    return 128000000u;
}

static void fx_update_clock_locked(void)
{
    const uint32_t target_hz = fx_desired_clock_hz();
    if (target_hz != 0u) {
        if (!g_fx_clk_held || g_fx_clk_hz != target_hz) {
            if (g_fx_clk_held) {
                clock_free("phon_fx");
                g_fx_clk_held = false;
                g_fx_clk_hz = 0u;
            }
            if (memory_get_size(P_MEMORY_UNUSED) >= 4096u) {
                clock_alloc("phon_fx", target_hz);
                g_fx_clk_held = true;
                g_fx_clk_hz = target_hz;
            }
        }
    } else if (g_fx_clk_held) {
        clock_free("phon_fx");
        g_fx_clk_held = false;
        g_fx_clk_hz = 0u;
    }
}

static void fx_acquire_clock_locked(void)
{
    fx_update_clock_locked();
}

bool phon_br50_fx_has_pending_job(void)
{
    return g_conv_upload_busy ||
           (g_conv_job_kind != (uint8_t)PHON_CONV_JOB_NONE) ||
           (g_conv_w_state != (uint8_t)PHON_CONV_W_IDLE);
}

/* Runs every 10 ms on app_core (NEVER on btstack ATT callback!): performs non-blocking
 * 20 ms ramp-down, quiescent detach, 192 MHz IR synthesis + RFFT partition load into
 * static RAM0 g_conv_inst (aliasing fdl[0..1] as IR scratch), and lock-free attach. */
void phon_br50_fx_poll(uint32_t now_ms)
{
    if (!g_audio.initialized || g_conv_upload_busy) {
        return;
    }
    const bool job_pending = (g_conv_job_kind != (uint8_t)PHON_CONV_JOB_NONE) ||
                             (g_conv_w_state != (uint8_t)PHON_CONV_W_IDLE);
    const uint32_t want_hz = fx_desired_clock_hz();
    const bool clk_mismatch = (want_hz == 0u) ? g_fx_clk_held
                                              : (!g_fx_clk_held || g_fx_clk_hz != want_hz);
    if (!job_pending && !clk_mismatch) {
        return;
    }
    if (os_mutex_pend(&g_writer_mutex, 2) != 0) {
        return;
    }

    if (g_conv_upload_busy ||
        (g_conv_job_kind == (uint8_t)PHON_CONV_JOB_NONE &&
         g_conv_w_state == (uint8_t)PHON_CONV_W_IDLE)) {
        fx_update_clock_locked();
        os_mutex_post(&g_writer_mutex);
        return;
    }

    fx_acquire_clock_locked();

    /* Phase 1: If a live convolver is playing on A2DP, initiate 20 ms smooth ramp-down */
    if (g_conv_w_state == (uint8_t)PHON_CONV_W_IDLE) {
        if (g_conv_ptr != NULL && g_conv_inst.active_cur > 1.0e-4f && phon_br50_a2dp_is_active()) {
            phon_convolver_set_active(&g_conv_inst, false);
            writer_publish_conv_params_locked(false, true);
            g_conv_w_state         = (uint8_t)PHON_CONV_W_RAMP_DOWN;
            g_conv_w_ramp_start_ms = now_ms;
            os_mutex_post(&g_writer_mutex);
            return;
        }
    } else {
        /* Phase 2: Wait non-blockingly for 20 ms ramp-down to settle */
        if ((now_ms - g_conv_w_ramp_start_ms) < 20u &&
            phon_br50_a2dp_is_active() &&
            g_conv_ptr != NULL &&
            g_conv_inst.active_cur > 1.0e-3f) {
            os_mutex_post(&g_writer_mutex);
            return;
        }
    }

    /* Phase 3: Quiescent detach & static in-place load (zero heap, zero btstack stall) */
    if (conv_detach_ptr() != NULL && !conv_wait_audio_quiescent()) {
        os_mutex_post(&g_writer_mutex);
        return;
    }

    const uint8_t  kind   = g_conv_job_kind;
    const uint8_t  preset = g_conv_job_preset;
    uint16_t       taps   = g_conv_job_taps;
    uint8_t        src_ch = g_conv_job_src_ch;
    const bool     en     = g_conv_job_enable;
    g_conv_job_kind = (uint8_t)PHON_CONV_JOB_NONE;
    g_conv_w_state  = (uint8_t)PHON_CONV_W_IDLE;

    if (kind == (uint8_t)PHON_CONV_JOB_CLEAR || kind == (uint8_t)PHON_CONV_JOB_NONE) {
        g_conv_taps    = 0u;
        g_conv_src_ch  = 0u;
        g_conv_user_en = 0u;
        writer_publish_conv_params_locked(false, false);
        fx_update_clock_locked();
        os_mutex_post(&g_writer_mutex);
        return;
    }

    phon_convolver_cfg_t ccfg;
    phon_convolver_default_cfg(&ccfg);
    ccfg.enabled = en;
    ccfg.wet_mix = (float)g_conv_wet_pct * 0.01f;
    ccfg.gain_db = (float)g_conv_gain_x10 * 0.1f;

    float *const scratch_l = (float *)(void *)g_conv_inst.fdl[0];
    float *const scratch_r = (float *)(void *)g_conv_inst.fdl[1];

    if (kind == (uint8_t)PHON_CONV_JOB_LOAD_BUILTIN) {
        taps   = (preset == 1u) ? 384u : 256u;
        src_ch = 2u;
        (void)phon_convolver_init(&g_conv_inst, 48000u, &ccfg);
        fx_synth_builtin_ir(preset, scratch_l, scratch_r, taps);
    } else {
        /* Custom IR is already in fdl[0..1]; update cfg without zeroing fdl! */
        (void)phon_convolver_set_cfg(&g_conv_inst, &ccfg);
    }

    const float *ir_r = (src_ch >= 2u) ? scratch_r : NULL;
    const int rc = phon_convolver_load_ir_f32(&g_conv_inst, scratch_l, ir_r, taps);
    if (rc != 0) {
        g_conv_taps    = 0u;
        g_conv_src_ch  = 0u;
        g_conv_user_en = 0u;
        writer_publish_conv_params_locked(false, false);
        fx_update_clock_locked();
        os_mutex_post(&g_writer_mutex);
        return;
    }

    g_conv_src_ch  = src_ch;
    g_conv_taps    = taps;
    g_conv_user_en = en ? 1u : 0u;
    g_conv_ptr     = &g_conv_inst;
    phon_fx_smp_mb();
    writer_publish_conv_params_locked(en, true);
    fx_update_clock_locked();
    os_mutex_post(&g_writer_mutex);
}

int phon_br50_fx_convolver_load_builtin_preset(uint8_t preset_id)
{
    if (!g_audio.initialized || preset_id > 2u) { return -1; }
    if (os_mutex_pend(&g_writer_mutex, 50) != 0) { return -1; }
    const uint16_t taps = (preset_id == 1u) ? 384u : 256u;
    g_conv_upload_busy = false;
    g_conv_job_preset  = preset_id;
    g_conv_job_taps    = taps;
    g_conv_job_src_ch  = 2u;
    g_conv_job_enable  = true;
    g_conv_taps        = taps;
    g_conv_src_ch      = 2u;
    g_conv_user_en     = 1u;
    phon_fx_smp_mb();
    g_conv_job_kind    = (uint8_t)PHON_CONV_JOB_LOAD_BUILTIN;
    phon_fx_smp_mb();
    os_mutex_post(&g_writer_mutex);
    return 0;
}

static int fx_op_apply_psycho(const phon_psycho_wire_cfg_t *cfg)
{
    if (!g_audio.initialized || cfg == NULL) { return -1; }
    if (os_mutex_pend(&g_writer_mutex, 50) != 0) { return -1; }
    g_writer_psycho       = *cfg;
    g_writer_a2dp_vol_pct = phon_br50_a2dp_get_volume_pct();
    g_writer_vol_hint     = g_writer_a2dp_vol_pct;
    writer_publish_psycho_locked();
    fx_update_clock_locked();
    os_mutex_post(&g_writer_mutex);
    return 0;
}

static int fx_op_conv_set_params(bool enabled, uint8_t wet_pct, int8_t gain_db_x10)
{
    if (!g_audio.initialized) { return -1; }
    if (os_mutex_pend(&g_writer_mutex, 50) != 0) { return -1; }
    g_conv_wet_pct  = wet_pct;
    g_conv_gain_x10 = gain_db_x10;
    const bool load_pending = (g_conv_job_kind == (uint8_t)PHON_CONV_JOB_LOAD_BUILTIN) ||
                              (g_conv_job_kind == (uint8_t)PHON_CONV_JOB_LOAD_CUSTOM);
    if (enabled && g_conv_taps == 0u && !load_pending) {
        /* Auto-stage built-in Studio Nearfield (256 taps) non-blockingly */
        g_conv_upload_busy = false;
        g_conv_job_preset  = 0u;
        g_conv_job_taps    = 256u;
        g_conv_job_src_ch  = 2u;
        g_conv_job_enable  = true;
        g_conv_taps        = 256u;
        g_conv_src_ch      = 2u;
        g_conv_user_en     = 1u;
        phon_fx_smp_mb();
        g_conv_job_kind    = (uint8_t)PHON_CONV_JOB_LOAD_BUILTIN;
        phon_fx_smp_mb();
    } else if (load_pending) {
        g_conv_job_enable = enabled;
        g_conv_user_en    = enabled ? 1u : 0u;
    } else {
        const bool has_ir = (g_conv_ptr != NULL && g_conv_taps > 0u);
        g_conv_user_en    = (enabled && has_ir) ? 1u : 0u;
        writer_publish_conv_params_locked(enabled, has_ir);
        fx_update_clock_locked();
    }
    os_mutex_post(&g_writer_mutex);
    return 0;
}

static int fx_op_conv_get_upload_buf(float **out_l, float **out_r, uint16_t *out_max_taps)
{
    if (!g_audio.initialized || out_l == NULL || out_r == NULL || out_max_taps == NULL) {
        return -1;
    }
    if (os_mutex_pend(&g_writer_mutex, 50) != 0) { return -1; }
    g_conv_upload_busy = true;
    phon_fx_smp_mb();
    (void)conv_detach_ptr();
    if (!conv_wait_audio_quiescent()) {
        g_conv_upload_busy = false;
        phon_fx_smp_mb();
        os_mutex_post(&g_writer_mutex);
        return -1;
    }
    g_conv_job_kind    = (uint8_t)PHON_CONV_JOB_NONE;
    g_conv_w_state     = (uint8_t)PHON_CONV_W_IDLE;
    g_conv_src_ch      = 0u;
    g_conv_taps        = 0u;
    g_conv_user_en     = 0u;
    g_conv_job_enable  = false;
    writer_publish_conv_params_locked(false, false);
    fx_update_clock_locked();
    *out_l        = (float *)(void *)g_conv_inst.fdl[0];
    *out_r        = (float *)(void *)g_conv_inst.fdl[1];
    *out_max_taps = PHON_CONV_MAX_TAPS;
    os_mutex_post(&g_writer_mutex);
    return 0;
}

static int fx_op_conv_load_ir(const float *ir_l, const float *ir_r,
                              uint16_t taps, uint8_t src_ch, uint32_t sr_hz)
{
    if (!g_audio.initialized || ir_l == NULL || taps == 0u ||
        taps > PHON_CONV_MAX_TAPS || sr_hz != 48000u) {
        return -1;
    }
    if (os_mutex_pend(&g_writer_mutex, 50) != 0) { return -1; }
    float *const dst_l = (float *)(void *)g_conv_inst.fdl[0];
    float *const dst_r = (float *)(void *)g_conv_inst.fdl[1];
    if (ir_l != dst_l || (src_ch >= 2u && ir_r != NULL && ir_r != dst_r)) {
        if (conv_detach_ptr() != NULL && !conv_wait_audio_quiescent()) {
            os_mutex_post(&g_writer_mutex);
            return -1;
        }
        if (ir_l != dst_l) {
            memmove(dst_l, ir_l, (size_t)taps * sizeof(float));
        }
        if (src_ch >= 2u && ir_r != NULL && ir_r != dst_r) {
            memmove(dst_r, ir_r, (size_t)taps * sizeof(float));
        }
    }
    g_conv_upload_busy = false;
    g_conv_job_taps    = taps;
    g_conv_job_src_ch  = src_ch;
    g_conv_job_enable  = true;
    g_conv_taps        = taps;
    g_conv_src_ch      = src_ch;
    g_conv_user_en     = 1u;
    phon_fx_smp_mb();
    g_conv_job_kind    = (uint8_t)PHON_CONV_JOB_LOAD_CUSTOM;
    phon_fx_smp_mb();
    os_mutex_post(&g_writer_mutex);
    return 0;
}

static void fx_op_conv_clear(void)
{
    if (!g_audio.initialized) { return; }
    if (os_mutex_pend(&g_writer_mutex, 50) != 0) { return; }
    g_conv_upload_busy = false;
    g_conv_src_ch      = 0u;
    g_conv_taps        = 0u;
    g_conv_user_en     = 0u;
    g_conv_job_enable  = false;
    phon_fx_smp_mb();
    g_conv_job_kind    = (uint8_t)PHON_CONV_JOB_CLEAR;
    phon_fx_smp_mb();
    os_mutex_post(&g_writer_mutex);
}

static void fx_op_conv_get_status(phon_convolver_status_t *out)
{
    if (out == NULL) { return; }
    memset(out, 0, sizeof(*out));
    out->max_taps = PHON_CONV_MAX_TAPS;
    out->sample_rate_hz = 48000u;
    if (!g_audio.initialized) {
        out->wet_pct = 100u;
        return;
    }
    phon_fx_smp_mb();
    out->enabled     = g_conv_user_en ? 1u : 0u;
    out->channels    = g_conv_src_ch;
    out->wet_pct     = g_conv_wet_pct;
    out->gain_db_x10 = g_conv_gain_x10;
    out->loaded_taps = g_conv_taps;
}

static const phon_audio_fx_ops_t k_br50_fx_ops = {
    .apply_psycho        = fx_op_apply_psycho,
    .conv_set_params     = fx_op_conv_set_params,
    .conv_load_ir        = fx_op_conv_load_ir,
    .conv_clear          = fx_op_conv_clear,
    .conv_get_status     = fx_op_conv_get_status,
    .conv_get_upload_buf = fx_op_conv_get_upload_buf,
};

/* --- Public Lifecycle, Volume Notification & Lock-Free Hot Audio Frame --- */

void phon_br50_fx_init(void)
{
    if (g_audio.initialized) {
        return;
    }
    memset(&g_audio, 0, sizeof(g_audio));
    os_mutex_create(&g_writer_mutex);
    g_fx_clk_held          = false;
    g_fx_clk_hz            = 0u;
    g_fx_streaming         = false;
    g_audio.sample_rate_hz = 48000u;

    const phon_psycho_wire_cfg_t def = {
        .flags                 = PHON_PSYCHO_FLAG_LOUD_HEADROOM | PHON_PSYCHO_FLAG_MS_CLIP_PROTECT,
        .loud_ref_spl          = 80u,
        .loud_strength_pct     = 100u,
        .bs2b_preset           = 0u,
        .crossfeed_fcut_hz     = 700u,
        .crossfeed_feed_db_x10 = 45u,
        .ms_width_pct          = 100u,
        .tube_drive_pct        = 45u,
        .tube_warmth_pct       = 60u,
        .tube_blend_pct        = 50u,
        .pbass_cutoff_hz       = 85u,
        .pbass_blend_pct       = 35u,
        .pbass_drive_x10       = 10u,
        .loud_vol_override_pct = PHON_PSYCHO_VOL_FOLLOW_A2DP,
    };
    g_writer_psycho       = def;
    g_writer_sr           = 48000u;
    g_writer_a2dp_vol_pct = phon_br50_a2dp_get_volume_pct();
    g_writer_vol_hint     = g_writer_a2dp_vol_pct;

    writer_build_coeff_slot(&g_coeff_slots[0], &def, 48000u, g_writer_a2dp_vol_pct);
    g_coeff_slots[1]     = g_coeff_slots[0];
    g_coeff_slot_idx     = 0u;
    g_coeff_gen          = 1u;
    g_psycho_active_hint = 0u;

    phon_convolver_cfg_t cdef;
    phon_convolver_default_cfg(&cdef);
    cdef.enabled = false;
    (void)phon_convolver_init(&g_conv_inst, 48000u, &cdef);

    g_stream_start_gen   = 0u;
    g_conv_ptr           = NULL;
    g_conv_in_audio      = 0u;
    g_conv_param_idx     = 0u;
    g_conv_param_gen     = 0u;
    g_conv_active_hint   = 0u;
    g_conv_user_en       = 0u;
    g_conv_upload_busy   = false;
    g_conv_job_kind      = (uint8_t)PHON_CONV_JOB_NONE;
    g_conv_w_state       = (uint8_t)PHON_CONV_W_IDLE;
    phon_fx_smp_mb();

    audio_copy_coeffs_preserve_state(&g_coeff_slots[0], true);
    g_audio.applied_coeff_gen = 1u;
    g_audio.initialized       = true;

    phon_proto_register_audio_fx_ops(&k_br50_fx_ops);
    phon_proto_restore_saved_configs();
}

void phon_br50_fx_stream_start(uint32_t sample_rate_hz)
{
    if (!g_audio.initialized || sample_rate_hz < 8000u || sample_rate_hz > 192000u) {
        return;
    }
    g_fx_streaming = true;
    if (!cpu_in_irq() && !cpu_irq_disabled()) {
        if (os_mutex_pend(&g_writer_mutex, 5) == 0) {
            if (sample_rate_hz != g_writer_sr) {
                g_writer_sr = sample_rate_hz;
                writer_publish_psycho_locked();
            }
            fx_update_clock_locked();
            os_mutex_post(&g_writer_mutex);
        }
    }
    phon_fx_smp_mb();
    g_stream_start_gen = g_stream_start_gen + 1u;
    phon_fx_smp_mb();
}

void phon_br50_fx_stream_stop(void)
{
    if (!g_audio.initialized) {
        return;
    }
    g_fx_streaming = false;
    phon_fx_smp_mb();
    if (!cpu_in_irq() && !cpu_irq_disabled()) {
        if (os_mutex_pend(&g_writer_mutex, 5) == 0) {
            fx_update_clock_locked();
            os_mutex_post(&g_writer_mutex);
        }
    }
}

void phon_br50_fx_notify_volume_pct(uint8_t vol_pct)
{
    if (!g_audio.initialized || cpu_in_irq() || cpu_irq_disabled()) {
        return;
    }
    if (vol_pct > 100u) {
        vol_pct = 100u;
    }
    if (vol_pct == g_writer_vol_hint) {
        return;
    }
    if (os_mutex_pend(&g_writer_mutex, 2) != 0) {
        return;
    }
    g_writer_a2dp_vol_pct = vol_pct;
    g_writer_vol_hint     = vol_pct;
    if ((g_writer_psycho.flags & PHON_PSYCHO_FLAG_LOUDNESS_EN) != 0u &&
        g_writer_psycho.loud_vol_override_pct == PHON_PSYCHO_VOL_FOLLOW_A2DP) {
        writer_publish_psycho_locked();
    }
    os_mutex_post(&g_writer_mutex);
}

static void fx_run_module_chunk(unsigned mod, bool target_on,
                                float *buf_l, float *buf_r, unsigned n)
{
    float mix = g_audio.mix_cur[mod];
    if (!target_on && mix <= 0.0f) {
        return;
    }
    if (target_on && mix >= 1.0f) {
        switch (mod) {
        case PHON_FX_MOD_LOUDNESS: (void)phon_loudness_process_f32(&g_audio.loud, buf_l, buf_r, n); break;
        case PHON_FX_MOD_SPATIAL:  (void)phon_spatial_process_f32(&g_audio.spatial, buf_l, buf_r, n); break;
        case PHON_FX_MOD_TUBE:     (void)phon_tube_process_f32(&g_audio.tube, buf_l, buf_r, n); break;
        default:                  (void)phon_psycho_bass_process_f32(&g_audio.pbass, buf_l, buf_r, n); break;
        }
        return;
    }

    float *wl = g_audio.wet_l;
    float *wr = g_audio.wet_r;
    for (unsigned i = 0u; i < n; i++) {
        wl[i] = buf_l[i];
        wr[i] = buf_r[i];
    }
    switch (mod) {
    case PHON_FX_MOD_LOUDNESS: (void)phon_loudness_process_f32(&g_audio.loud, wl, wr, n); break;
    case PHON_FX_MOD_SPATIAL:  (void)phon_spatial_process_f32(&g_audio.spatial, wl, wr, n); break;
    case PHON_FX_MOD_TUBE:     (void)phon_tube_process_f32(&g_audio.tube, wl, wr, n); break;
    default:                  (void)phon_psycho_bass_process_f32(&g_audio.pbass, wl, wr, n); break;
    }
    for (unsigned i = 0u; i < n; i++) {
        if (target_on) {
            mix += PHON_FX_MOD_SLEW_STEP;
            if (mix > 1.0f) { mix = 1.0f; }
        } else {
            mix -= PHON_FX_MOD_SLEW_STEP;
            if (mix < 0.0f) { mix = 0.0f; }
        }
        buf_l[i] += mix * (wl[i] - buf_l[i]);
        buf_r[i] += mix * (wr[i] - buf_r[i]);
    }
    g_audio.mix_cur[mod] = mix;
}

static __attribute__((noinline)) void fx_process_chunk(int32_t *pcm,
                                                       unsigned n,
                                                       uint32_t sr,
                                                       uint8_t active_flags,
                                                       phon_convolver_t *conv)
{
    float *buf_l = g_audio.chunk_l;
    float *buf_r = g_audio.chunk_r;

    for (unsigned i = 0u; i < n; i++) {
        buf_l[i] = (float)pcm[i * 2u]      * PHON_FX_PCM24_INV_SCALE;
        buf_r[i] = (float)pcm[i * 2u + 1u] * PHON_FX_PCM24_INV_SCALE;
    }

    for (unsigned m = 0u; m < PHON_FX_MOD_COUNT; m++) {
        const bool target_on = (active_flags & k_fx_mod_flags[m]) != 0u;
        fx_run_module_chunk(m, target_on, buf_l, buf_r, n);
    }

    if (conv != NULL && sr == 48000u) {
        (void)phon_convolver_process_f32(conv, buf_l, buf_r, n);
    }

    /* Preserve full Q23 headroom (±8.0f = +18 dB above 0 dBFS, well inside int32_t)
     * so downstream 32-bit MusicLimiter handles peaks without hard-clipping at 1.0f. */
    for (unsigned i = 0u; i < n; i++) {
        float l = buf_l[i];
        float r = buf_r[i];
        if (l > PHON_FX_Q23_CLAMP_F) { l = PHON_FX_Q23_CLAMP_F; }
        else if (l < -PHON_FX_Q23_CLAMP_F) { l = -PHON_FX_Q23_CLAMP_F; }
        if (r > PHON_FX_Q23_CLAMP_F) { r = PHON_FX_Q23_CLAMP_F; }
        else if (r < -PHON_FX_Q23_CLAMP_F) { r = -PHON_FX_Q23_CLAMP_F; }
        pcm[i * 2u]      = (int32_t)(l * PHON_FX_PCM24_MAX_F);
        pcm[i * 2u + 1u] = (int32_t)(r * PHON_FX_PCM24_MAX_F);
    }
}

void phon_br50_fx_process_24bit(int32_t *pcm, unsigned frames, uint32_t sample_rate_hz)
{
    if (!g_audio.initialized || pcm == NULL || frames == 0u) {
        return;
    }
    if (sample_rate_hz >= 8000u && sample_rate_hz <= 192000u) {
        g_audio.sample_rate_hz = sample_rate_hz;
    }

    /* 1. Lock-free pickup of stream start (pure float state reset + 4 ms fade-in) */
    bool stream_restarted = false;
    const uint32_t start_gen = g_stream_start_gen;
    if (start_gen != g_audio.applied_start_gen) {
        phon_fx_smp_mb();
        g_audio.applied_start_gen = start_gen;
        audio_reset_psycho_delays();
        memset(g_audio.mix_cur, 0, sizeof(g_audio.mix_cur));
        stream_restarted = true;
    }

    /* 2. Lock-free pickup of precomputed float32 psychoacoustics coefficients */
    const uint32_t cgen = g_coeff_gen;
    if (cgen != g_audio.applied_coeff_gen) {
        phon_fx_smp_mb();
        const uint8_t idx = (uint8_t)(g_coeff_slot_idx & 1u);
        const phon_fx_coeff_slot_t *slot = &g_coeff_slots[idx];
        audio_copy_coeffs_preserve_state(slot, false);
        phon_fx_smp_mb();
        g_audio.applied_coeff_gen = cgen;
    }

    const bool psycho_on      = psycho_flags_any_enabled(g_audio.active_flags);
    const bool psycho_slewing = (g_audio.mix_cur[0] > 0.0f) || (g_audio.mix_cur[1] > 0.0f) ||
                                (g_audio.mix_cur[2] > 0.0f) || (g_audio.mix_cur[3] > 0.0f);
    const bool conv_on        = (g_conv_active_hint != 0u);

    /* Zero-cost fast path when all FX are off and all wet->dry slews have settled */
    if (!psycho_on && !psycho_slewing && !conv_on && !g_audio.conv_ramping_down) {
        return;
    }

    /* 3. Lock-free Convolver borrow & precomputed float32 target sync */
    phon_convolver_t *conv = NULL;
    if (conv_on || g_audio.conv_ramping_down) {
        g_conv_in_audio = 1u;
        phon_fx_smp_mb();
        conv = g_conv_ptr;
        if (conv != NULL) {
            if (stream_restarted) {
                phon_convolver_reset(conv);
                conv->active_cur     = 0.0f;
                conv->primed_samples = 0u;
            }
            const uint32_t pgen = g_conv_param_gen;
            if (pgen != g_audio.applied_conv_gen) {
                phon_fx_smp_mb();
                const uint8_t pidx = (uint8_t)(g_conv_param_idx & 1u);
                const phon_fx_conv_param_slot_t p = g_conv_param_slots[pidx];
                phon_fx_smp_mb();
                g_audio.applied_conv_gen  = pgen;
                conv->cfg.enabled         = p.enabled;
                conv->active_target       = p.active_target;
                conv->wet_target          = p.wet_target;
                conv->gain_target         = p.gain_target;
                g_audio.conv_ramping_down = (!p.enabled && conv->active_cur > 1.0e-4f);
            }
        } else {
            g_audio.conv_ramping_down = false;
            g_conv_in_audio = 0u;
            phon_fx_smp_mb();
        }
    }

    const uint8_t active_flags = g_audio.active_flags;
    unsigned at = 0u;
    while (at < frames) {
        unsigned n = frames - at;
        if (n > PHON_FX_CHUNK_FRAMES) { n = PHON_FX_CHUNK_FRAMES; }
        fx_process_chunk(&pcm[at * 2u], n, sample_rate_hz, active_flags, conv);
        at += n;
    }

    if (conv != NULL) {
        if (!conv->cfg.enabled && conv->active_cur <= 1.0e-4f) {
            conv->active_cur          = 0.0f;
            g_audio.conv_ramping_down = false;
        }
        phon_fx_smp_mb();
        g_conv_in_audio = 0u;
        phon_fx_smp_mb();
    }
}

bool phon_br50_fx_is_psycho_active(void)
{
    return g_audio.initialized && (g_psycho_active_hint != 0u);
}

bool phon_br50_fx_is_convolver_active(void)
{
    return g_audio.initialized && (g_conv_user_en != 0u || g_conv_active_hint != 0u);
}
