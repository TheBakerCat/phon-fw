/*
 * 64-Band Independent L/R Float PEQ State, Nyquist Guard & Crossfade Snapshot
 */

#include "s40/dsp/peq_engine.h"
#include "dsp_math.h"

#if S40_PEQ_ENABLE_SW_REF
#include "peq_priv.h"

s40_peq_engine_state_t g_s40_peq;

static void clear_df2t_state(void)
{
    memset(g_s40_peq.state1_l, 0, sizeof(g_s40_peq.state1_l));
    memset(g_s40_peq.state1_r, 0, sizeof(g_s40_peq.state1_r));
    memset(g_s40_peq.state2_l, 0, sizeof(g_s40_peq.state2_l));
    memset(g_s40_peq.state2_r, 0, sizeof(g_s40_peq.state2_r));
}

static void snapshot_xfade(void)
{
    g_s40_peq.prev_comp_en      = g_s40_peq.driver_comp_enabled || g_s40_peq.fit_comp_enabled;
    g_s40_peq.prev_preamp_l_lin = s40_dsp_db2mag(g_s40_peq.preamp_l_db);
    g_s40_peq.prev_preamp_r_lin = s40_dsp_db2mag(g_s40_peq.preamp_r_db);
    for (uint32_t i = 0u; i < S40_DRIVER_COMP_BANDS; i++) {
        memcpy(g_s40_peq.prev_s1_l[i].coeff, g_s40_peq.stage1_sos_l[i], sizeof(float) * 5u);
        memcpy(g_s40_peq.prev_s1_l[i].state, g_s40_peq.state1_l[i], sizeof(float) * 2u);
        memcpy(g_s40_peq.prev_s1_r[i].coeff, g_s40_peq.stage1_sos_r[i], sizeof(float) * 5u);
        memcpy(g_s40_peq.prev_s1_r[i].state, g_s40_peq.state1_r[i], sizeof(float) * 2u);
    }
    for (uint32_t b = 0u; b < S40_PEQ_MAX_BANDS; b++) {
        memcpy(g_s40_peq.prev_s2_l[b].coeff, g_s40_peq.slots_l[b], sizeof(float) * 5u);
        memcpy(g_s40_peq.prev_s2_l[b].state, g_s40_peq.state2_l[b], sizeof(float) * 2u);
        memcpy(g_s40_peq.prev_s2_r[b].coeff, g_s40_peq.slots_r[b], sizeof(float) * 5u);
        memcpy(g_s40_peq.prev_s2_r[b].state, g_s40_peq.state2_r[b], sizeof(float) * 2u);
    }
    g_s40_peq.xfade_pos   = 0u;
    g_s40_peq.xfade_total = S40_PEQ_XFADE_FRAMES;
}

static bool has_streamed_ref(void) { return g_s40_peq.has_streamed && g_s40_peq.xfade_total == 0u; }
static void reset_xfade_ref(void) { g_s40_peq.xfade_pos = 0u; g_s40_peq.xfade_total = 0u; }
#else
#define S40_PEQ_ERR_ARG (-22)

typedef struct {
    bool           initialized;
    bool           driver_comp_enabled;
    bool           fit_comp_enabled;
    uint32_t       sample_rate_hz;
    float          preamp_l_db;
    float          preamp_r_db;
    float          fit_boost_l_db;
    float          fit_boost_r_db;
    s40_peq_band_t user_l[S40_PEQ_MAX_BANDS];
    s40_peq_band_t user_r[S40_PEQ_MAX_BANDS];
    float          slots_l[S40_PEQ_MAX_BANDS][5];
    float          slots_r[S40_PEQ_MAX_BANDS][5];
    float          stage1_sos_l[S40_DRIVER_COMP_BANDS][5];
    float          stage1_sos_r[S40_DRIVER_COMP_BANDS][5];
} s40_peq_core_state_t;

static s40_peq_core_state_t g_s40_peq;

static void clear_df2t_state(void) {}
static void snapshot_xfade(void) {}
static bool has_streamed_ref(void) { return false; }
static void reset_xfade_ref(void) {}
#endif

static s40_peq_studio_sync_fn_t g_studio_sync_cb = NULL;
static bool                     g_studio_active  = false;

void s40_peq_set_studio_sync_cb(s40_peq_studio_sync_fn_t cb)
{
    g_studio_sync_cb = cb;
}

void s40_peq_set_studio_mode_active(bool active)
{
    g_studio_active = active;
}

bool s40_peq_is_studio_mode_active(void)
{
    return g_studio_active;
}

static void compile_stage1(uint32_t sr_hz)
{
    s40_driver_curve_compile(sr_hz, g_s40_peq.driver_comp_enabled, g_s40_peq.stage1_sos_l);
    memcpy(g_s40_peq.stage1_sos_r, g_s40_peq.stage1_sos_l, sizeof(g_s40_peq.stage1_sos_r));
    s40_driver_curve_set_fit_slots(sr_hz, g_s40_peq.fit_boost_l_db,
                                   g_s40_peq.fit_comp_enabled, g_s40_peq.stage1_sos_l);
    s40_driver_curve_set_fit_slots(sr_hz, g_s40_peq.fit_boost_r_db,
                                   g_s40_peq.fit_comp_enabled, g_s40_peq.stage1_sos_r);
}

static void compile_all_curves(uint32_t sr_hz, bool clear_state)
{
    compile_stage1(sr_hz);
    for (uint32_t b = 0u; b < S40_PEQ_MAX_BANDS; b++) {
        (void)s40_biquad_design_sos(&g_s40_peq.user_l[b], sr_hz, g_s40_peq.slots_l[b]);
        (void)s40_biquad_design_sos(&g_s40_peq.user_r[b], sr_hz, g_s40_peq.slots_r[b]);
    }
    if (clear_state) {
        clear_df2t_state();
    }
}

void s40_peq_init(void)
{
    memset(&g_s40_peq, 0, sizeof(g_s40_peq));
    g_studio_sync_cb              = NULL;
    g_studio_active               = false;
    g_s40_peq.driver_comp_enabled = true;
    g_s40_peq.sample_rate_hz      = 48000u;
    for (uint32_t b = 0u; b < S40_PEQ_MAX_BANDS; b++) {
        const s40_peq_band_t def = {0u, S40_BIQUAD_PEAKING, 1000.0f, 0.70710678f, 0.0f};
        g_s40_peq.user_l[b] = def;
        g_s40_peq.user_r[b] = def;
    }
    compile_all_curves(g_s40_peq.sample_rate_hz, true);
    g_s40_peq.initialized = true;
}

void s40_peq_ensure_init(void)
{
    if (!g_s40_peq.initialized) {
        s40_peq_init();
    }
}

int s40_peq_set_preamp(float preamp_l_db, float preamp_r_db)
{
    s40_peq_ensure_init();
    if (!s40_dsp_isfinite_f32(preamp_l_db) || !s40_dsp_isfinite_f32(preamp_r_db) ||
        preamp_l_db < -60.0f || preamp_l_db > 24.0f ||
        preamp_r_db < -60.0f || preamp_r_db > 24.0f) {
        return S40_PEQ_ERR_ARG;
    }
    g_s40_peq.preamp_l_db = preamp_l_db;
    g_s40_peq.preamp_r_db = preamp_r_db;
    g_studio_active       = false;
    return 0;
}

int s40_peq_get_preamp(float *out_preamp_l_db, float *out_preamp_r_db)
{
    s40_peq_ensure_init();
    if (out_preamp_l_db != NULL) *out_preamp_l_db = g_s40_peq.preamp_l_db;
    if (out_preamp_r_db != NULL) *out_preamp_r_db = g_s40_peq.preamp_r_db;
    return 0;
}

int s40_peq_set_band(uint8_t channel_mask, uint8_t band_idx, const s40_peq_band_t *band)
{
    s40_peq_ensure_init();
    if (band == NULL || band_idx >= S40_PEQ_MAX_BANDS ||
        (channel_mask & S40_PEQ_CH_BOTH) == 0u ||
        (channel_mask & (uint8_t)~S40_PEQ_CH_BOTH) != 0u ||
        band->type > (uint8_t)S40_BIQUAD_ALLPASS ||
        !s40_dsp_isfinite_f32(band->freq_hz) || !s40_dsp_isfinite_f32(band->q) ||
        !s40_dsp_isfinite_f32(band->gain_db) ||
        (band->enabled != 0u && (band->freq_hz <= 0.0f || band->q <= 0.0f))) {
        return S40_PEQ_ERR_ARG;
    }
    if ((channel_mask & S40_PEQ_CH_LEFT) != 0u)  g_s40_peq.user_l[band_idx] = *band;
    if ((channel_mask & S40_PEQ_CH_RIGHT) != 0u) g_s40_peq.user_r[band_idx] = *band;
    g_studio_active = false;
    return 0;
}

int s40_peq_get_band(uint8_t channel_mask, uint8_t band_idx, s40_peq_band_t *out_band)
{
    s40_peq_ensure_init();
    if (out_band == NULL || band_idx >= S40_PEQ_MAX_BANDS) return S40_PEQ_ERR_ARG;
    if (channel_mask == S40_PEQ_CH_LEFT || channel_mask == S40_PEQ_CH_BOTH) {
        *out_band = g_s40_peq.user_l[band_idx];
        return 0;
    }
    if (channel_mask == S40_PEQ_CH_RIGHT) {
        *out_band = g_s40_peq.user_r[band_idx];
        return 0;
    }
    return S40_PEQ_ERR_ARG;
}

static bool profile_fits(bool factory)
{
    if (!factory) { return true; }
    unsigned left = S40_DRIVER_COMP_ACTIVE_BANDS;
    unsigned right = S40_DRIVER_COMP_ACTIVE_BANDS;
    for (unsigned band = 0u; band < S40_PEQ_MAX_BANDS; ++band) {
        left += g_s40_peq.user_l[band].enabled != 0u;
        right += g_s40_peq.user_r[band].enabled != 0u;
    }
    return left <= S40_PEQ_MAX_BANDS && right <= S40_PEQ_MAX_BANDS;
}

int s40_peq_commit(uint32_t sample_rate_hz)
{
    s40_peq_ensure_init();
    if (sample_rate_hz < 8000u || sample_rate_hz > 192000u) return S40_PEQ_ERR_ARG;
    if (g_studio_active && g_studio_sync_cb != NULL) {
        return g_studio_sync_cb(sample_rate_hz);
    }
    if (!profile_fits(g_s40_peq.driver_comp_enabled)) { return S40_PEQ_ERR_ARG; }
    const bool sr_changed = (sample_rate_hz != g_s40_peq.sample_rate_hz);
    if (has_streamed_ref() && !sr_changed) {
        snapshot_xfade();
    } else if (sr_changed) {
        reset_xfade_ref();
    }
    g_s40_peq.sample_rate_hz = sample_rate_hz;
    compile_all_curves(sample_rate_hz, sr_changed);
    return 0;
}

int s40_peq_apply_compiled(uint32_t sample_rate_hz,
                           bool driver_comp_enabled,
                           float preamp_l_db,
                           float preamp_r_db,
                           const float slots_l[S40_PEQ_MAX_BANDS][5],
                           const float slots_r[S40_PEQ_MAX_BANDS][5])
{
    s40_peq_ensure_init();
    if (sample_rate_hz < 8000u || sample_rate_hz > 192000u ||
        !s40_dsp_isfinite_f32(preamp_l_db) || !s40_dsp_isfinite_f32(preamp_r_db) ||
        preamp_l_db < -60.0f || preamp_l_db > 24.0f ||
        preamp_r_db < -60.0f || preamp_r_db > 24.0f) {
        return S40_PEQ_ERR_ARG;
    }
    const bool sr_changed = (sample_rate_hz != g_s40_peq.sample_rate_hz);
    if (has_streamed_ref() && !sr_changed) {
        snapshot_xfade();
    } else if (sr_changed) {
        reset_xfade_ref();
    }
    g_s40_peq.sample_rate_hz      = sample_rate_hz;
    g_s40_peq.driver_comp_enabled = driver_comp_enabled;
    g_s40_peq.preamp_l_db         = preamp_l_db;
    g_s40_peq.preamp_r_db         = preamp_r_db;
    compile_stage1(sample_rate_hz);
    if (slots_l != NULL) {
        memcpy(g_s40_peq.slots_l, slots_l, sizeof(g_s40_peq.slots_l));
    } else {
        for (uint32_t b = 0u; b < S40_PEQ_MAX_BANDS; b++) {
            s40_biquad_set_unity(g_s40_peq.slots_l[b]);
        }
    }
    if (slots_r != NULL) {
        memcpy(g_s40_peq.slots_r, slots_r, sizeof(g_s40_peq.slots_r));
    } else {
        for (uint32_t b = 0u; b < S40_PEQ_MAX_BANDS; b++) {
            s40_biquad_set_unity(g_s40_peq.slots_r[b]);
        }
    }
    if (sr_changed) {
        clear_df2t_state();
    }
    return 0;
}

int s40_peq_set_compiled_slot(bool right_ch, uint8_t slot_idx, const float sos[5])
{
    s40_peq_ensure_init();
    if (sos == NULL || slot_idx >= S40_PEQ_MAX_BANDS) {
        return S40_PEQ_ERR_ARG;
    }
    float *dst = right_ch ? g_s40_peq.slots_r[slot_idx] : g_s40_peq.slots_l[slot_idx];
    if (s40_biquad_sos_is_stable(sos)) {
        memcpy(dst, sos, sizeof(float) * 5u);
    } else {
        s40_biquad_set_unity(dst);
    }
    return 0;
}

int s40_peq_set_driver_comp_enabled(bool enabled)
{
    s40_peq_ensure_init();
    if (g_s40_peq.driver_comp_enabled == enabled) return 0;
    if (has_streamed_ref()) snapshot_xfade();
    g_s40_peq.driver_comp_enabled = enabled;
    compile_stage1(g_s40_peq.sample_rate_hz);
    return 0;
}

void s40_peq_set_fit_comp(float boost_l_db, float boost_r_db, bool enabled)
{
    s40_peq_ensure_init();
    const float bl = s40_dsp_isfinite_f32(boost_l_db) ? s40_dsp_clampf(boost_l_db, 0.0f, 8.0f) : 0.0f;
    const float br = s40_dsp_isfinite_f32(boost_r_db) ? s40_dsp_clampf(boost_r_db, 0.0f, 8.0f) : 0.0f;
    if (has_streamed_ref()) snapshot_xfade();
    g_s40_peq.fit_boost_l_db   = bl;
    g_s40_peq.fit_boost_r_db   = br;
    g_s40_peq.fit_comp_enabled = enabled;
    s40_driver_curve_set_fit_slots(g_s40_peq.sample_rate_hz, bl, enabled, g_s40_peq.stage1_sos_l);
    s40_driver_curve_set_fit_slots(g_s40_peq.sample_rate_hz, br, enabled, g_s40_peq.stage1_sos_r);
}

bool s40_peq_get_driver_comp_enabled(void) { s40_peq_ensure_init(); return g_s40_peq.driver_comp_enabled; }
uint32_t s40_peq_get_sample_rate(void) { s40_peq_ensure_init(); return g_s40_peq.sample_rate_hz; }
const float (*s40_peq_get_slots_l(void))[5] { s40_peq_ensure_init(); return g_s40_peq.slots_l; }
const float (*s40_peq_get_slots_r(void))[5] { s40_peq_ensure_init(); return g_s40_peq.slots_r; }
const float (*s40_peq_get_driver_slots(void))[5] { s40_peq_ensure_init(); return g_s40_peq.stage1_sos_l; }
const float (*s40_peq_get_driver_slots_r(void))[5] { s40_peq_ensure_init(); return g_s40_peq.stage1_sos_r; }

size_t s40_peq_pack_slots(float (*out)[5], const float (*driver)[5], size_t driver_count,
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

int s40_peq_read_slot_sos(bool right_ch, uint8_t band_idx, float out_sos[5])
{
    s40_peq_ensure_init();
    if (out_sos == NULL || band_idx >= S40_PEQ_MAX_BANDS) return S40_PEQ_ERR_ARG;
    memcpy(out_sos, right_ch ? g_s40_peq.slots_r[band_idx] : g_s40_peq.slots_l[band_idx], sizeof(float) * 5u);
    return 0;
}
