/*
 * 64-Band Independent L/R Float PEQ State, Nyquist Guard & Crossfade Snapshot
 */

#include "phon/dsp/peq_engine.h"
#include "dsp_math.h"

#if PHON_PEQ_ENABLE_SW_REF
#include "peq_priv.h"

phon_peq_engine_state_t g_phon_peq;

static void clear_df2t_state(void)
{
    memset(g_phon_peq.state1_l, 0, sizeof(g_phon_peq.state1_l));
    memset(g_phon_peq.state1_r, 0, sizeof(g_phon_peq.state1_r));
    memset(g_phon_peq.state2_l, 0, sizeof(g_phon_peq.state2_l));
    memset(g_phon_peq.state2_r, 0, sizeof(g_phon_peq.state2_r));
}

static void snapshot_xfade(void)
{
    g_phon_peq.prev_comp_en      = g_phon_peq.driver_comp_enabled || g_phon_peq.fit_comp_enabled;
    g_phon_peq.prev_preamp_l_lin = phon_dsp_db2mag(g_phon_peq.preamp_l_db);
    g_phon_peq.prev_preamp_r_lin = phon_dsp_db2mag(g_phon_peq.preamp_r_db);
    for (uint32_t i = 0u; i < PHON_DRIVER_COMP_BANDS; i++) {
        memcpy(g_phon_peq.prev_s1_l[i].coeff, g_phon_peq.stage1_sos_l[i], sizeof(float) * 5u);
        memcpy(g_phon_peq.prev_s1_l[i].state, g_phon_peq.state1_l[i], sizeof(float) * 2u);
        memcpy(g_phon_peq.prev_s1_r[i].coeff, g_phon_peq.stage1_sos_r[i], sizeof(float) * 5u);
        memcpy(g_phon_peq.prev_s1_r[i].state, g_phon_peq.state1_r[i], sizeof(float) * 2u);
    }
    for (uint32_t b = 0u; b < PHON_PEQ_MAX_BANDS; b++) {
        memcpy(g_phon_peq.prev_s2_l[b].coeff, g_phon_peq.slots_l[b], sizeof(float) * 5u);
        memcpy(g_phon_peq.prev_s2_l[b].state, g_phon_peq.state2_l[b], sizeof(float) * 2u);
        memcpy(g_phon_peq.prev_s2_r[b].coeff, g_phon_peq.slots_r[b], sizeof(float) * 5u);
        memcpy(g_phon_peq.prev_s2_r[b].state, g_phon_peq.state2_r[b], sizeof(float) * 2u);
    }
    g_phon_peq.xfade_pos   = 0u;
    g_phon_peq.xfade_total = PHON_PEQ_XFADE_FRAMES;
}

static bool has_streamed_ref(void) { return g_phon_peq.has_streamed && g_phon_peq.xfade_total == 0u; }
static void reset_xfade_ref(void) { g_phon_peq.xfade_pos = 0u; g_phon_peq.xfade_total = 0u; }
#else
#define PHON_PEQ_ERR_ARG (-22)

typedef struct {
    bool           initialized;
    bool           driver_comp_enabled;
    bool           fit_comp_enabled;
    uint32_t       sample_rate_hz;
    float          preamp_l_db;
    float          preamp_r_db;
    float          fit_boost_l_db;
    float          fit_boost_r_db;
    phon_peq_band_t user_l[PHON_PEQ_MAX_BANDS];
    phon_peq_band_t user_r[PHON_PEQ_MAX_BANDS];
    float          slots_l[PHON_PEQ_MAX_BANDS][5];
    float          slots_r[PHON_PEQ_MAX_BANDS][5];
    float          stage1_sos_l[PHON_DRIVER_COMP_BANDS][5];
    float          stage1_sos_r[PHON_DRIVER_COMP_BANDS][5];
} phon_peq_core_state_t;

static phon_peq_core_state_t g_phon_peq;

static void clear_df2t_state(void) {}
static void snapshot_xfade(void) {}
static bool has_streamed_ref(void) { return false; }
static void reset_xfade_ref(void) {}
#endif

static phon_peq_studio_sync_fn_t g_studio_sync_cb = NULL;
static bool                     g_studio_active  = false;

void phon_peq_set_studio_sync_cb(phon_peq_studio_sync_fn_t cb)
{
    g_studio_sync_cb = cb;
}

void phon_peq_set_studio_mode_active(bool active)
{
    g_studio_active = active;
}

bool phon_peq_is_studio_mode_active(void)
{
    return g_studio_active;
}

static void compile_stage1(uint32_t sr_hz)
{
    phon_driver_curve_compile(sr_hz, g_phon_peq.driver_comp_enabled, g_phon_peq.stage1_sos_l);
    memcpy(g_phon_peq.stage1_sos_r, g_phon_peq.stage1_sos_l, sizeof(g_phon_peq.stage1_sos_r));
    phon_driver_curve_set_fit_slots(sr_hz, g_phon_peq.fit_boost_l_db,
                                   g_phon_peq.fit_comp_enabled, g_phon_peq.stage1_sos_l);
    phon_driver_curve_set_fit_slots(sr_hz, g_phon_peq.fit_boost_r_db,
                                   g_phon_peq.fit_comp_enabled, g_phon_peq.stage1_sos_r);
}

static void compile_all_curves(uint32_t sr_hz, bool clear_state)
{
    compile_stage1(sr_hz);
    for (uint32_t b = 0u; b < PHON_PEQ_MAX_BANDS; b++) {
        (void)phon_biquad_design_sos(&g_phon_peq.user_l[b], sr_hz, g_phon_peq.slots_l[b]);
        (void)phon_biquad_design_sos(&g_phon_peq.user_r[b], sr_hz, g_phon_peq.slots_r[b]);
    }
    if (clear_state) {
        clear_df2t_state();
    }
}

void phon_peq_init(void)
{
    memset(&g_phon_peq, 0, sizeof(g_phon_peq));
    g_studio_sync_cb              = NULL;
    g_studio_active               = false;
    g_phon_peq.driver_comp_enabled = true;
    g_phon_peq.sample_rate_hz      = 48000u;
    for (uint32_t b = 0u; b < PHON_PEQ_MAX_BANDS; b++) {
        const phon_peq_band_t def = {0u, PHON_BIQUAD_PEAKING, 1000.0f, 0.70710678f, 0.0f};
        g_phon_peq.user_l[b] = def;
        g_phon_peq.user_r[b] = def;
    }
    compile_all_curves(g_phon_peq.sample_rate_hz, true);
    g_phon_peq.initialized = true;
}

void phon_peq_ensure_init(void)
{
    if (!g_phon_peq.initialized) {
        phon_peq_init();
    }
}

int phon_peq_set_preamp(float preamp_l_db, float preamp_r_db)
{
    phon_peq_ensure_init();
    if (!phon_dsp_isfinite_f32(preamp_l_db) || !phon_dsp_isfinite_f32(preamp_r_db) ||
        preamp_l_db < -60.0f || preamp_l_db > 24.0f ||
        preamp_r_db < -60.0f || preamp_r_db > 24.0f) {
        return PHON_PEQ_ERR_ARG;
    }
    g_phon_peq.preamp_l_db = preamp_l_db;
    g_phon_peq.preamp_r_db = preamp_r_db;
    g_studio_active       = false;
    return 0;
}

int phon_peq_get_preamp(float *out_preamp_l_db, float *out_preamp_r_db)
{
    phon_peq_ensure_init();
    if (out_preamp_l_db != NULL) *out_preamp_l_db = g_phon_peq.preamp_l_db;
    if (out_preamp_r_db != NULL) *out_preamp_r_db = g_phon_peq.preamp_r_db;
    return 0;
}

int phon_peq_set_band(uint8_t channel_mask, uint8_t band_idx, const phon_peq_band_t *band)
{
    phon_peq_ensure_init();
    if (band == NULL || band_idx >= PHON_PEQ_MAX_BANDS ||
        (channel_mask & PHON_PEQ_CH_BOTH) == 0u ||
        (channel_mask & (uint8_t)~PHON_PEQ_CH_BOTH) != 0u ||
        band->type > (uint8_t)PHON_BIQUAD_ALLPASS ||
        !phon_dsp_isfinite_f32(band->freq_hz) || !phon_dsp_isfinite_f32(band->q) ||
        !phon_dsp_isfinite_f32(band->gain_db) ||
        (band->enabled != 0u && (band->freq_hz <= 0.0f || band->q <= 0.0f))) {
        return PHON_PEQ_ERR_ARG;
    }
    if ((channel_mask & PHON_PEQ_CH_LEFT) != 0u)  g_phon_peq.user_l[band_idx] = *band;
    if ((channel_mask & PHON_PEQ_CH_RIGHT) != 0u) g_phon_peq.user_r[band_idx] = *band;
    g_studio_active = false;
    return 0;
}

int phon_peq_get_band(uint8_t channel_mask, uint8_t band_idx, phon_peq_band_t *out_band)
{
    phon_peq_ensure_init();
    if (out_band == NULL || band_idx >= PHON_PEQ_MAX_BANDS) return PHON_PEQ_ERR_ARG;
    if (channel_mask == PHON_PEQ_CH_LEFT || channel_mask == PHON_PEQ_CH_BOTH) {
        *out_band = g_phon_peq.user_l[band_idx];
        return 0;
    }
    if (channel_mask == PHON_PEQ_CH_RIGHT) {
        *out_band = g_phon_peq.user_r[band_idx];
        return 0;
    }
    return PHON_PEQ_ERR_ARG;
}

static bool profile_fits(bool factory)
{
    if (!factory) { return true; }
    unsigned left = (unsigned)phon_driver_curve_get_bands(NULL, PHON_DRIVER_COMP_BANDS);
    unsigned right = left;
    for (unsigned band = 0u; band < PHON_PEQ_MAX_BANDS; ++band) {
        left += g_phon_peq.user_l[band].enabled != 0u;
        right += g_phon_peq.user_r[band].enabled != 0u;
    }
    return left <= PHON_PEQ_MAX_BANDS && right <= PHON_PEQ_MAX_BANDS;
}

int phon_peq_commit(uint32_t sample_rate_hz)
{
    phon_peq_ensure_init();
    if (sample_rate_hz < 8000u || sample_rate_hz > 192000u) return PHON_PEQ_ERR_ARG;
    if (g_studio_active && g_studio_sync_cb != NULL) {
        return g_studio_sync_cb(sample_rate_hz);
    }
    if (!profile_fits(g_phon_peq.driver_comp_enabled)) { return PHON_PEQ_ERR_ARG; }
    const bool sr_changed = (sample_rate_hz != g_phon_peq.sample_rate_hz);
    if (has_streamed_ref() && !sr_changed) {
        snapshot_xfade();
    } else if (sr_changed) {
        reset_xfade_ref();
    }
    g_phon_peq.sample_rate_hz = sample_rate_hz;
    compile_all_curves(sample_rate_hz, sr_changed);
    return 0;
}

int phon_peq_apply_compiled(uint32_t sample_rate_hz,
                           bool driver_comp_enabled,
                           float preamp_l_db,
                           float preamp_r_db,
                           const float slots_l[PHON_PEQ_MAX_BANDS][5],
                           const float slots_r[PHON_PEQ_MAX_BANDS][5])
{
    phon_peq_ensure_init();
    if (sample_rate_hz < 8000u || sample_rate_hz > 192000u ||
        !phon_dsp_isfinite_f32(preamp_l_db) || !phon_dsp_isfinite_f32(preamp_r_db) ||
        preamp_l_db < -60.0f || preamp_l_db > 24.0f ||
        preamp_r_db < -60.0f || preamp_r_db > 24.0f) {
        return PHON_PEQ_ERR_ARG;
    }
    const bool sr_changed = (sample_rate_hz != g_phon_peq.sample_rate_hz);
    if (has_streamed_ref() && !sr_changed) {
        snapshot_xfade();
    } else if (sr_changed) {
        reset_xfade_ref();
    }
    g_phon_peq.sample_rate_hz      = sample_rate_hz;
    g_phon_peq.driver_comp_enabled = driver_comp_enabled;
    g_phon_peq.preamp_l_db         = preamp_l_db;
    g_phon_peq.preamp_r_db         = preamp_r_db;
    compile_stage1(sample_rate_hz);
    if (slots_l != NULL) {
        memcpy(g_phon_peq.slots_l, slots_l, sizeof(g_phon_peq.slots_l));
    } else {
        for (uint32_t b = 0u; b < PHON_PEQ_MAX_BANDS; b++) {
            phon_biquad_set_unity(g_phon_peq.slots_l[b]);
        }
    }
    if (slots_r != NULL) {
        memcpy(g_phon_peq.slots_r, slots_r, sizeof(g_phon_peq.slots_r));
    } else {
        for (uint32_t b = 0u; b < PHON_PEQ_MAX_BANDS; b++) {
            phon_biquad_set_unity(g_phon_peq.slots_r[b]);
        }
    }
    if (sr_changed) {
        clear_df2t_state();
    }
    return 0;
}

int phon_peq_set_compiled_slot(bool right_ch, uint8_t slot_idx, const float sos[5])
{
    phon_peq_ensure_init();
    if (sos == NULL || slot_idx >= PHON_PEQ_MAX_BANDS) {
        return PHON_PEQ_ERR_ARG;
    }
    float *dst = right_ch ? g_phon_peq.slots_r[slot_idx] : g_phon_peq.slots_l[slot_idx];
    if (phon_biquad_sos_is_stable(sos)) {
        memcpy(dst, sos, sizeof(float) * 5u);
    } else {
        phon_biquad_set_unity(dst);
    }
    return 0;
}

int phon_peq_set_driver_comp_enabled(bool enabled)
{
    phon_peq_ensure_init();
    if (g_phon_peq.driver_comp_enabled == enabled) return 0;
    if (has_streamed_ref()) snapshot_xfade();
    g_phon_peq.driver_comp_enabled = enabled;
    compile_stage1(g_phon_peq.sample_rate_hz);
    return 0;
}

void phon_peq_set_fit_comp(float boost_l_db, float boost_r_db, bool enabled)
{
    phon_peq_ensure_init();
    const float bl = phon_dsp_isfinite_f32(boost_l_db) ? phon_dsp_clampf(boost_l_db, 0.0f, 8.0f) : 0.0f;
    const float br = phon_dsp_isfinite_f32(boost_r_db) ? phon_dsp_clampf(boost_r_db, 0.0f, 8.0f) : 0.0f;
    if (has_streamed_ref()) snapshot_xfade();
    g_phon_peq.fit_boost_l_db   = bl;
    g_phon_peq.fit_boost_r_db   = br;
    g_phon_peq.fit_comp_enabled = enabled;
    phon_driver_curve_set_fit_slots(g_phon_peq.sample_rate_hz, bl, enabled, g_phon_peq.stage1_sos_l);
    phon_driver_curve_set_fit_slots(g_phon_peq.sample_rate_hz, br, enabled, g_phon_peq.stage1_sos_r);
}

bool phon_peq_get_driver_comp_enabled(void) { phon_peq_ensure_init(); return g_phon_peq.driver_comp_enabled; }
uint32_t phon_peq_get_sample_rate(void) { phon_peq_ensure_init(); return g_phon_peq.sample_rate_hz; }
const float (*phon_peq_get_slots_l(void))[5] { phon_peq_ensure_init(); return g_phon_peq.slots_l; }
const float (*phon_peq_get_slots_r(void))[5] { phon_peq_ensure_init(); return g_phon_peq.slots_r; }
const float (*phon_peq_get_driver_slots(void))[5] { phon_peq_ensure_init(); return g_phon_peq.stage1_sos_l; }
const float (*phon_peq_get_driver_slots_r(void))[5] { phon_peq_ensure_init(); return g_phon_peq.stage1_sos_r; }

size_t phon_peq_pack_slots(float (*out)[5], const float (*driver)[5], size_t driver_count,
                         const float (*user)[5], size_t capacity)
{
    static const float unity[5] = { 1.0f };
    size_t used = 0u;
    const size_t user_count = user != NULL ? capacity : 0u;
    for (size_t i = 0u; i < driver_count + user_count; ++i) {
        const float *sos = i < driver_count ? driver[i] : user[i - driver_count];
        if (sos[0] == 1.0f && sos[1] == 0.0f && sos[2] == 0.0f &&
            sos[3] == 0.0f && sos[4] == 0.0f) { continue; }
        if (used < capacity) {
            if (out != NULL) { memcpy(out[used], sos, sizeof(unity)); }
            ++used;
        }
    }
    if (out != NULL) {
        for (size_t i = used; i < capacity; ++i) { memcpy(out[i], unity, sizeof(unity)); }
    }
    return used;
}

int phon_peq_read_slot_sos(bool right_ch, uint8_t band_idx, float out_sos[5])
{
    phon_peq_ensure_init();
    if (out_sos == NULL || band_idx >= PHON_PEQ_MAX_BANDS) return PHON_PEQ_ERR_ARG;
    memcpy(out_sos, right_ch ? g_phon_peq.slots_r[band_idx] : g_phon_peq.slots_l[band_idx], sizeof(float) * 5u);
    return 0;
}
