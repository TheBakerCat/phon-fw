/*
 * Shared 64-Band Multi-Layer PEQ Studio (Pure C11, Zero Hardware Dependencies)
 */

#include "phon/dsp/peq_studio.h"
#include "dsp_math.h"

#define PHON_STUDIO_PREAMP_MIN_DB (-60.0f)
#define PHON_STUDIO_PREAMP_MAX_DB (24.0f)
#define PHON_STUDIO_AUTO_MIN_DB   (-36.0f)
#define PHON_STUDIO_GRID_POINTS   64u
#define PHON_STUDIO_GRID_CHUNK    8u
#define PHON_STUDIO_FMIN_HZ       20.0f
#define PHON_STUDIO_FMAX_HZ       20000.0f

static bool is_valid_layer(phon_peq_layer_t layer)
{
    return (unsigned)layer < (unsigned)PHON_PEQ_LAYER_COUNT;
}

static bool is_valid_ch_mask(uint8_t ch_mask)
{
    return (ch_mask & PHON_PEQ_CH_BOTH) != 0u &&
           (ch_mask & (uint8_t)~PHON_PEQ_CH_BOTH) == 0u;
}

static bool is_valid_band(const phon_peq_band_t *band)
{
    if (band == NULL || band->type > (uint8_t)PHON_BIQUAD_ALLPASS ||
        !phon_dsp_isfinite_f32(band->freq_hz) ||
        !phon_dsp_isfinite_f32(band->q) ||
        !phon_dsp_isfinite_f32(band->gain_db)) {
        return false;
    }
    if (band->enabled != 0u && (band->freq_hz <= 0.0f || band->q <= 0.0f)) {
        return false;
    }
    return true;
}

static bool is_unity_sos(const float sos[5])
{
    return sos[0] == 1.0f && sos[1] == 0.0f && sos[2] == 0.0f &&
           sos[3] == 0.0f && sos[4] == 0.0f;
}

static void compile_node_sos(const phon_peq_studio_node_t *node,
                             bool force_enable,
                             uint32_t sample_rate_hz,
                             float out_sos[5])
{
    phon_peq_band_t b = node->band;
    if (force_enable) {
        b.enabled = 1u;
    }
    if (b.enabled == 0u || sample_rate_hz == 0u) {
        phon_biquad_set_unity(out_sos);
        return;
    }
    if ((node->flags & PHON_PEQ_NODE_FLAG_SLOPE_SHELF) != 0u &&
        b.type == (uint8_t)PHON_BIQUAD_LOW_SHELF) {
        (void)phon_biquad_design_low_shelf_slope(b.freq_hz, sample_rate_hz,
                                                b.gain_db, b.q, out_sos);
    } else {
        (void)phon_biquad_design_sos(&b, sample_rate_hz, out_sos);
    }
    if (!phon_biquad_sos_is_stable(out_sos)) {
        phon_biquad_set_unity(out_sos);
    }
}

static void compile_solo_sos(const phon_peq_studio_node_t *node,
                             phon_peq_solo_mode_t mode,
                             uint32_t sample_rate_hz,
                             float out_sos[5])
{
    if (mode == PHON_PEQ_SOLO_BANDPASS) {
        phon_peq_band_t bpf;
        bpf.enabled = 1u;
        bpf.type    = (uint8_t)PHON_BIQUAD_BANDPASS;
        bpf.freq_hz = node->band.freq_hz;
        bpf.q       = phon_dsp_clampf(node->band.q, 0.5f, 12.0f);
        bpf.gain_db = 0.0f;
        (void)phon_biquad_design_sos(&bpf, sample_rate_hz, out_sos);
        if (!phon_biquad_sos_is_stable(out_sos)) {
            phon_biquad_set_unity(out_sos);
        }
        return;
    }
    compile_node_sos(node, true, sample_rate_hz, out_sos);
}

static float sum_active_layer_gains_db(const phon_peq_studio_snapshot_t *snap)
{
    float total = 0.0f;
    for (uint32_t l = 0u; l < (uint32_t)PHON_PEQ_LAYER_COUNT; l++) {
        if (snap->layer_enabled[l] != 0u) {
            total += snap->layer_gain_db[l];
        }
    }
    return total;
}

static float sum_non_base_layer_gains_db(const phon_peq_studio_snapshot_t *snap)
{
    float total = 0.0f;
    for (uint32_t l = 0u; l < (uint32_t)PHON_PEQ_LAYER_COUNT; l++) {
        if (l != (uint32_t)PHON_PEQ_LAYER_BASE && snap->layer_enabled[l] != 0u) {
            total += snap->layer_gain_db[l];
        }
    }
    return total;
}

static bool node_is_active(const phon_peq_studio_snapshot_t *snap, uint32_t idx)
{
    const phon_peq_studio_node_t *n = &snap->nodes[idx];
    if (n->used == 0u || n->band.enabled == 0u) {
        return false;
    }
    if (n->layer >= (uint8_t)PHON_PEQ_LAYER_COUNT) {
        return false;
    }
    return snap->layer_enabled[n->layer] != 0u;
}

static float eval_raw_at_freq_db(const phon_peq_studio_t *st,
                                 uint32_t sample_rate_hz,
                                 float freq_hz,
                                 bool right_ch,
                                 bool exclude_base)
{
    if (st == NULL || sample_rate_hz < 8000u || sample_rate_hz > 192000u ||
        !phon_dsp_isfinite_f32(freq_hz) || freq_hz < 0.0f ||
        freq_hz > (0.5f * (float)sample_rate_hz)) {
        return 0.0f;
    }
    if (st->global_bypass) {
        return 0.0f;
    }

    const uint8_t ch_bit = right_ch ? PHON_PEQ_CH_RIGHT : PHON_PEQ_CH_LEFT;
    double cos_w = 1.0;
    phon_dsp_sin_cos((2.0 * PHON_DSP_PI_D * (double)freq_hz) / (double)sample_rate_hz,
                    NULL, &cos_w);
    const double cos_2w = (2.0 * cos_w * cos_w) - 1.0;

    if (st->solo_mode != (uint8_t)PHON_PEQ_SOLO_OFF &&
        st->solo_slot < PHON_PEQ_MAX_BANDS &&
        st->working.nodes[st->solo_slot].used != 0u) {
        const phon_peq_studio_node_t *sn = &st->working.nodes[st->solo_slot];
        if ((sn->channel_mask & ch_bit) == 0u) {
            return 0.0f;
        }
        float sos[5];
        compile_solo_sos(sn, (phon_peq_solo_mode_t)st->solo_mode, sample_rate_hz, sos);
        const double m2 = phon_dsp_sos_mag2_d(sos, cos_w, cos_2w);
        return (m2 <= 1.0e-30) ? -300.0f : (float)(10.0 * phon_dsp_log10(m2));
    }

    double acc_db = (double)(exclude_base ? sum_non_base_layer_gains_db(&st->working)
                                          : sum_active_layer_gains_db(&st->working));
    double prod   = 1.0;
    for (uint32_t i = 0u; i < PHON_PEQ_MAX_BANDS; i++) {
        if (!node_is_active(&st->working, i)) {
            continue;
        }
        const phon_peq_studio_node_t *n = &st->working.nodes[i];
        if (exclude_base && n->layer == (uint8_t)PHON_PEQ_LAYER_BASE) {
            continue;
        }
        if ((n->channel_mask & ch_bit) == 0u) {
            continue;
        }
        float sos[5];
        compile_node_sos(n, false, sample_rate_hz, sos);
        if (is_unity_sos(sos)) {
            continue;
        }
        const double m2 = phon_dsp_sos_mag2_d(sos, cos_w, cos_2w);
        if (m2 <= 1.0e-30) {
            return -300.0f;
        }
        prod *= m2;
        if (prod > 1.0e12 || prod < 1.0e-12) {
            acc_db += 10.0 * phon_dsp_log10(prod);
            prod = 1.0;
        }
    }
    acc_db += 10.0 * phon_dsp_log10(prod);
    return (float)acc_db;
}

static int populate_stock_base(phon_peq_studio_t *st)
{
    phon_driver_band_desc_t stock[PHON_DRIVER_COMP_BANDS];
    const size_t count = phon_driver_curve_get_bands(stock, PHON_DRIVER_COMP_BANDS);

    size_t available = 0u;
    for (uint32_t i = 0u; i < PHON_PEQ_MAX_BANDS; i++) {
        if (st->working.nodes[i].used == 0u ||
            st->working.nodes[i].layer == (uint8_t)PHON_PEQ_LAYER_BASE) {
            available++;
        }
    }
    if (available < count) {
        return PHON_PEQ_STUDIO_ERR_NOSPC;
    }

    /* Clear existing Layer 0 nodes */
    for (uint32_t i = 0u; i < PHON_PEQ_MAX_BANDS; i++) {
        if (st->working.nodes[i].used != 0u &&
            st->working.nodes[i].layer == (uint8_t)PHON_PEQ_LAYER_BASE) {
            memset(&st->working.nodes[i], 0, sizeof(st->working.nodes[i]));
            if (st->solo_mode != (uint8_t)PHON_PEQ_SOLO_OFF && st->solo_slot == i) {
                st->solo_mode = (uint8_t)PHON_PEQ_SOLO_OFF;
            }
        }
    }

    size_t placed = 0u;
    for (uint32_t i = 0u; i < PHON_PEQ_MAX_BANDS && placed < count; i++) {
        if (st->working.nodes[i].used != 0u) {
            continue;
        }
        phon_peq_studio_node_t *n = &st->working.nodes[i];
        n->used         = 1u;
        n->layer        = (uint8_t)PHON_PEQ_LAYER_BASE;
        n->channel_mask = PHON_PEQ_CH_BOTH;
        n->flags        = stock[placed].is_slope ? PHON_PEQ_NODE_FLAG_SLOPE_SHELF
                                                 : PHON_PEQ_NODE_FLAG_NONE;
        n->band.enabled = 1u;
        n->band.type    = stock[placed].type;
        n->band.freq_hz = stock[placed].freq_hz;
        n->band.q       = stock[placed].q_or_slope;
        n->band.gain_db = stock[placed].gain_db;
        placed++;
    }

    st->working.layer_enabled[PHON_PEQ_LAYER_BASE] = 1u;
    st->working.layer_gain_db[PHON_PEQ_LAYER_BASE] = phon_driver_curve_global_gain_db();
    return 0;
}

static const phon_peq_studio_t *g_active_studio_ref = NULL;

static int peq_studio_engine_sync_cb(uint32_t sample_rate_hz)
{
    if (g_active_studio_ref == NULL) {
        return 0;
    }
    return phon_peq_studio_apply_to_engine(g_active_studio_ref, sample_rate_hz);
}

void phon_peq_studio_init(phon_peq_studio_t *st)
{
    if (st == NULL) {
        return;
    }
    if (g_active_studio_ref == st) {
        g_active_studio_ref = NULL;
        phon_peq_set_studio_mode_active(false);
    }
    memset(st, 0, sizeof(*st));
    st->working.layer_enabled[PHON_PEQ_LAYER_BASE]   = 1u;
    st->working.layer_enabled[PHON_PEQ_LAYER_USER]   = 1u;
    st->working.layer_enabled[PHON_PEQ_LAYER_AUTOEQ] = 1u;
    st->working.auto_preamp_enabled                 = 1u;
    st->working.auto_preamp_headroom_db             = 0.0f;
    (void)populate_stock_base(st);
    st->saved = st->working;
    st->dirty = false;
}

int phon_peq_studio_restore_stock_base(phon_peq_studio_t *st)
{
    if (st == NULL) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }
    const int rc = populate_stock_base(st);
    if (rc == 0) {
        st->dirty = true;
    }
    return rc;
}

void phon_peq_studio_commit_save(phon_peq_studio_t *st)
{
    if (st == NULL) {
        return;
    }
    st->saved = st->working;
    st->dirty = false;
}

void phon_peq_studio_revert(phon_peq_studio_t *st)
{
    if (st == NULL) {
        return;
    }
    st->working   = st->saved;
    st->solo_mode = (uint8_t)PHON_PEQ_SOLO_OFF;
    st->solo_slot = 0u;
    st->dirty     = false;
}

bool phon_peq_studio_is_dirty(const phon_peq_studio_t *st)
{
    return (st != NULL) ? st->dirty : false;
}

int phon_peq_studio_load_saved(phon_peq_studio_t *st,
                              const phon_peq_studio_snapshot_t *snap)
{
    if (st == NULL || snap == NULL) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }
    if (!phon_dsp_isfinite_f32(snap->manual_preamp_l_db) ||
        !phon_dsp_isfinite_f32(snap->manual_preamp_r_db) ||
        !phon_dsp_isfinite_f32(snap->auto_preamp_headroom_db)) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }
    for (uint32_t l = 0u; l < (uint32_t)PHON_PEQ_LAYER_COUNT; l++) {
        if (!phon_dsp_isfinite_f32(snap->layer_gain_db[l])) {
            return PHON_PEQ_STUDIO_ERR_ARG;
        }
    }
    for (uint32_t i = 0u; i < PHON_PEQ_MAX_BANDS; i++) {
        const phon_peq_studio_node_t *n = &snap->nodes[i];
        if (n->used != 0u) {
            if (!is_valid_layer((phon_peq_layer_t)n->layer) ||
                !is_valid_ch_mask(n->channel_mask) ||
                !is_valid_band(&n->band)) {
                return PHON_PEQ_STUDIO_ERR_ARG;
            }
        }
    }
    st->saved     = *snap;
    st->working   = *snap;
    st->solo_mode = (uint8_t)PHON_PEQ_SOLO_OFF;
    st->solo_slot = 0u;
    st->dirty     = false;
    return 0;
}

int phon_peq_studio_export_saved(const phon_peq_studio_t *st,
                                phon_peq_studio_snapshot_t *out_snap)
{
    if (st == NULL || out_snap == NULL) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }
    *out_snap = st->saved;
    return 0;
}

int phon_peq_studio_set_layer_enabled(phon_peq_studio_t *st,
                                     phon_peq_layer_t layer,
                                     bool enabled)
{
    if (st == NULL || !is_valid_layer(layer)) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }
    st->working.layer_enabled[layer] = enabled ? 1u : 0u;
    st->dirty = true;
    return 0;
}

bool phon_peq_studio_get_layer_enabled(const phon_peq_studio_t *st,
                                      phon_peq_layer_t layer)
{
    if (st == NULL || !is_valid_layer(layer)) {
        return false;
    }
    return st->working.layer_enabled[layer] != 0u;
}

int phon_peq_studio_set_layer_gain(phon_peq_studio_t *st,
                                  phon_peq_layer_t layer,
                                  float gain_db)
{
    if (st == NULL || !is_valid_layer(layer) ||
        !phon_dsp_isfinite_f32(gain_db) ||
        gain_db < -36.0f || gain_db > 24.0f) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }
    st->working.layer_gain_db[layer] = gain_db;
    st->dirty = true;
    return 0;
}

float phon_peq_studio_get_layer_gain(const phon_peq_studio_t *st,
                                    phon_peq_layer_t layer)
{
    if (st == NULL || !is_valid_layer(layer)) {
        return 0.0f;
    }
    return st->working.layer_gain_db[layer];
}

int phon_peq_studio_clear_layer(phon_peq_studio_t *st, phon_peq_layer_t layer)
{
    if (st == NULL || !is_valid_layer(layer)) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }
    for (uint32_t i = 0u; i < PHON_PEQ_MAX_BANDS; i++) {
        if (st->working.nodes[i].used != 0u &&
            st->working.nodes[i].layer == (uint8_t)layer) {
            memset(&st->working.nodes[i], 0, sizeof(st->working.nodes[i]));
            if (st->solo_mode != (uint8_t)PHON_PEQ_SOLO_OFF && st->solo_slot == i) {
                st->solo_mode = (uint8_t)PHON_PEQ_SOLO_OFF;
            }
        }
    }
    st->working.layer_gain_db[layer] = 0.0f;
    st->dirty = true;
    return 0;
}

int phon_peq_studio_set_node(phon_peq_studio_t *st,
                            uint8_t slot_idx,
                            phon_peq_layer_t layer,
                            uint8_t channel_mask,
                            uint8_t flags,
                            const phon_peq_band_t *band)
{
    if (st == NULL || slot_idx >= PHON_PEQ_MAX_BANDS ||
        !is_valid_layer(layer) || !is_valid_ch_mask(channel_mask) ||
        !is_valid_band(band)) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }
    phon_peq_studio_node_t *n = &st->working.nodes[slot_idx];
    n->used         = 1u;
    n->layer        = (uint8_t)layer;
    n->channel_mask = channel_mask;
    n->flags        = (uint8_t)(flags & PHON_PEQ_NODE_FLAG_SLOPE_SHELF);
    n->band         = *band;
    st->dirty       = true;
    return 0;
}

int phon_peq_studio_add_node(phon_peq_studio_t *st,
                            phon_peq_layer_t layer,
                            uint8_t channel_mask,
                            const phon_peq_band_t *band,
                            uint8_t *out_slot_idx)
{
    if (st == NULL || !is_valid_layer(layer) ||
        !is_valid_ch_mask(channel_mask) || !is_valid_band(band)) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }
    for (uint8_t i = 0u; i < PHON_PEQ_MAX_BANDS; i++) {
        if (st->working.nodes[i].used == 0u) {
            const int rc = phon_peq_studio_set_node(st, i, layer, channel_mask,
                                                   PHON_PEQ_NODE_FLAG_NONE, band);
            if (rc == 0 && out_slot_idx != NULL) {
                *out_slot_idx = i;
            }
            return rc;
        }
    }
    return PHON_PEQ_STUDIO_ERR_NOSPC;
}

int phon_peq_studio_remove_node(phon_peq_studio_t *st, uint8_t slot_idx)
{
    if (st == NULL || slot_idx >= PHON_PEQ_MAX_BANDS) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }
    memset(&st->working.nodes[slot_idx], 0, sizeof(st->working.nodes[slot_idx]));
    if (st->solo_mode != (uint8_t)PHON_PEQ_SOLO_OFF && st->solo_slot == slot_idx) {
        st->solo_mode = (uint8_t)PHON_PEQ_SOLO_OFF;
    }
    st->dirty = true;
    return 0;
}

int phon_peq_studio_get_node(const phon_peq_studio_t *st,
                            uint8_t slot_idx,
                            phon_peq_studio_node_t *out_node)
{
    if (st == NULL || out_node == NULL || slot_idx >= PHON_PEQ_MAX_BANDS) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }
    *out_node = st->working.nodes[slot_idx];
    return 0;
}

int phon_peq_studio_import_layer(phon_peq_studio_t *st,
                                phon_peq_layer_t layer,
                                uint8_t channel_mask,
                                float layer_gain_db,
                                const phon_peq_band_t *bands,
                                size_t count)
{
    if (st == NULL || !is_valid_layer(layer) || !is_valid_ch_mask(channel_mask) ||
        !phon_dsp_isfinite_f32(layer_gain_db) ||
        layer_gain_db < -36.0f || layer_gain_db > 24.0f ||
        (count > 0u && bands == NULL)) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }
    for (size_t k = 0u; k < count; k++) {
        if (!is_valid_band(&bands[k])) {
            return PHON_PEQ_STUDIO_ERR_ARG;
        }
    }

    size_t available = 0u;
    for (uint32_t i = 0u; i < PHON_PEQ_MAX_BANDS; i++) {
        if (st->working.nodes[i].used == 0u ||
            st->working.nodes[i].layer == (uint8_t)layer) {
            available++;
        }
    }
    if (count > available) {
        return PHON_PEQ_STUDIO_ERR_NOSPC;
    }

    (void)phon_peq_studio_clear_layer(st, layer);
    size_t placed = 0u;
    for (uint8_t i = 0u; i < PHON_PEQ_MAX_BANDS && placed < count; i++) {
        if (st->working.nodes[i].used == 0u) {
            (void)phon_peq_studio_set_node(st, i, layer, channel_mask,
                                          PHON_PEQ_NODE_FLAG_NONE, &bands[placed]);
            placed++;
        }
    }
    st->working.layer_gain_db[layer] = layer_gain_db;
    st->working.layer_enabled[layer] = 1u;
    st->dirty = true;
    return 0;
}

void phon_peq_studio_count_used(const phon_peq_studio_t *st,
                               uint8_t *out_total,
                               uint8_t out_per_layer[PHON_PEQ_LAYER_COUNT])
{
    uint8_t total = 0u;
    uint8_t per[PHON_PEQ_LAYER_COUNT] = { 0u };
    if (st != NULL) {
        for (uint32_t i = 0u; i < PHON_PEQ_MAX_BANDS; i++) {
            const phon_peq_studio_node_t *n = &st->working.nodes[i];
            if (n->used != 0u) {
                total++;
                if (n->layer < (uint8_t)PHON_PEQ_LAYER_COUNT) {
                    per[n->layer]++;
                }
            }
        }
    }
    if (out_total != NULL) {
        *out_total = total;
    }
    if (out_per_layer != NULL) {
        memcpy(out_per_layer, per, sizeof(per));
    }
}

void phon_peq_studio_count_active_channels(const phon_peq_studio_t *st,
                                          uint8_t *out_left,
                                          uint8_t *out_right)
{
    uint8_t l = 0u, r = 0u;
    if (st != NULL && !st->global_bypass) {
        if (st->solo_mode != (uint8_t)PHON_PEQ_SOLO_OFF &&
            st->solo_slot < PHON_PEQ_MAX_BANDS &&
            st->working.nodes[st->solo_slot].used != 0u) {
            const uint8_t m = st->working.nodes[st->solo_slot].channel_mask;
            l = (m & PHON_PEQ_CH_LEFT) ? 1u : 0u;
            r = (m & PHON_PEQ_CH_RIGHT) ? 1u : 0u;
        } else {
            for (uint32_t i = 0u; i < PHON_PEQ_MAX_BANDS; i++) {
                if (!node_is_active(&st->working, i)) {
                    continue;
                }
                const uint8_t m = st->working.nodes[i].channel_mask;
                if ((m & PHON_PEQ_CH_LEFT) != 0u)  { l++; }
                if ((m & PHON_PEQ_CH_RIGHT) != 0u) { r++; }
            }
        }
    }
    if (out_left != NULL)  { *out_left = l; }
    if (out_right != NULL) { *out_right = r; }
}

int phon_peq_studio_set_manual_preamp(phon_peq_studio_t *st,
                                     float preamp_l_db,
                                     float preamp_r_db)
{
    if (st == NULL ||
        !phon_dsp_isfinite_f32(preamp_l_db) || !phon_dsp_isfinite_f32(preamp_r_db) ||
        preamp_l_db < PHON_STUDIO_PREAMP_MIN_DB || preamp_l_db > PHON_STUDIO_PREAMP_MAX_DB ||
        preamp_r_db < PHON_STUDIO_PREAMP_MIN_DB || preamp_r_db > PHON_STUDIO_PREAMP_MAX_DB) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }
    st->working.manual_preamp_l_db = preamp_l_db;
    st->working.manual_preamp_r_db = preamp_r_db;
    st->dirty = true;
    return 0;
}

int phon_peq_studio_set_auto_preamp(phon_peq_studio_t *st,
                                   bool enabled,
                                   float headroom_db)
{
    if (st == NULL || !phon_dsp_isfinite_f32(headroom_db) ||
        headroom_db < 0.0f || headroom_db > 12.0f) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }
    st->working.auto_preamp_enabled     = enabled ? 1u : 0u;
    st->working.auto_preamp_headroom_db = headroom_db;
    st->dirty = true;
    return 0;
}

bool phon_peq_studio_get_auto_preamp_enabled(const phon_peq_studio_t *st)
{
    return (st != NULL) ? (st->working.auto_preamp_enabled != 0u) : false;
}

#if defined(__GNUC__) || defined(__clang__)
#define PHON_STUDIO_NOINLINE __attribute__((noinline))
#else
#define PHON_STUDIO_NOINLINE
#endif

static PHON_STUDIO_NOINLINE void eval_auto_preamp_chunk(const phon_peq_studio_t *st,
                                   uint32_t sample_rate_hz,
                                   bool solo_iso,
                                   float base_gain,
                                   double log_lo,
                                   double step,
                                   uint32_t base,
                                   uint32_t chunk_len,
                                   float *peak_l,
                                   float *peak_r)
{
    float cos_chunk[PHON_STUDIO_GRID_CHUNK];
    float db_l[PHON_STUDIO_GRID_CHUNK];
    float db_r[PHON_STUDIO_GRID_CHUNK];

    for (uint32_t k = 0u; k < chunk_len; k++) {
        const double f = phon_dsp_pow10(log_lo + ((double)(base + k) * step));
        double cw = 1.0;
        phon_dsp_sin_cos((2.0 * PHON_DSP_PI_D * f) / (double)sample_rate_hz, NULL, &cw);
        cos_chunk[k] = (float)cw;
        db_l[k]      = base_gain;
        db_r[k]      = base_gain;
    }

    for (uint32_t i = 0u; i < PHON_PEQ_MAX_BANDS; i++) {
        if (solo_iso) {
            if (i != st->solo_slot) {
                continue;
            }
        } else if (!node_is_active(&st->working, i) ||
                   st->working.nodes[i].layer == (uint8_t)PHON_PEQ_LAYER_BASE) {
            continue;
        }
        const phon_peq_studio_node_t *n = &st->working.nodes[i];
        float sos[5];
        compile_node_sos(n, solo_iso, sample_rate_hz, sos);
        if (is_unity_sos(sos)) {
            continue;
        }
        const bool do_l = (n->channel_mask & PHON_PEQ_CH_LEFT) != 0u;
        const bool do_r = (n->channel_mask & PHON_PEQ_CH_RIGHT) != 0u;
        for (uint32_t k = 0u; k < chunk_len; k++) {
            const double cw  = (double)cos_chunk[k];
            const double c2w = (2.0 * cw * cw) - 1.0;
            const double m2  = phon_dsp_sos_mag2_d(sos, cw, c2w);
            const float  mdb = (m2 <= 1.0e-30) ? -300.0f : (float)(10.0 * phon_dsp_log10(m2));
            if (do_l) { db_l[k] += mdb; }
            if (do_r) { db_r[k] += mdb; }
        }
    }

    for (uint32_t k = 0u; k < chunk_len; k++) {
        if (db_l[k] > *peak_l) { *peak_l = db_l[k]; }
        if (db_r[k] > *peak_r) { *peak_r = db_r[k]; }
    }
}

float phon_peq_studio_compute_auto_preamp(const phon_peq_studio_t *st,
                                         uint32_t sample_rate_hz,
                                         float *out_peak_l_db,
                                         float *out_peak_r_db)
{
    if (st == NULL || sample_rate_hz < 8000u || sample_rate_hz > 192000u ||
        st->global_bypass || st->solo_mode == (uint8_t)PHON_PEQ_SOLO_BANDPASS) {
        if (out_peak_l_db != NULL) { *out_peak_l_db = 0.0f; }
        if (out_peak_r_db != NULL) { *out_peak_r_db = 0.0f; }
        return 0.0f;
    }

    const float f_lo = PHON_STUDIO_FMIN_HZ;
    const float f_hi = phon_dsp_fminf(PHON_STUDIO_FMAX_HZ,
                                     PHON_PEQ_NYQUIST_GUARD_RATIO * (float)sample_rate_hz);
    const double log_lo = phon_dsp_log10((double)f_lo);
    const double log_hi = phon_dsp_log10((double)f_hi);
    const double step   = (log_hi - log_lo) / (double)(PHON_STUDIO_GRID_POINTS - 1u);

    const bool solo_iso = (st->solo_mode == (uint8_t)PHON_PEQ_SOLO_ISOLATE &&
                           st->solo_slot < PHON_PEQ_MAX_BANDS &&
                           st->working.nodes[st->solo_slot].used != 0u);
    /* Evaluate Auto-Preamp strictly over Studio USER + AUTOEQ layers (excluding
     * factory BASE -6 dB + driver-comp cuts) so Studio boost compensation matches
     * the app 1:1 while compute_effective_preamp() still adds BASE -6 dB for HW. */
    const float base_gain = solo_iso ? 0.0f : sum_non_base_layer_gains_db(&st->working);

    /* Process 64-point log grid in 8-point chunks to stay well under -Wframe-larger-than=512 */
    float peak_l = -300.0f;
    float peak_r = -300.0f;

    for (uint32_t base = 0u; base < PHON_STUDIO_GRID_POINTS; base += PHON_STUDIO_GRID_CHUNK) {
        const uint32_t chunk_len = ((PHON_STUDIO_GRID_POINTS - base) < PHON_STUDIO_GRID_CHUNK)
                                   ? (PHON_STUDIO_GRID_POINTS - base)
                                   : PHON_STUDIO_GRID_CHUNK;
        eval_auto_preamp_chunk(st, sample_rate_hz, solo_iso, base_gain,
                               log_lo, step, base, chunk_len, &peak_l, &peak_r);
    }

    /* Refine peak at exact center frequencies of active bands (catches narrow high-Q peaks) */
    for (uint32_t i = 0u; i < PHON_PEQ_MAX_BANDS; i++) {
        if (solo_iso) {
            if (i != st->solo_slot) {
                continue;
            }
        } else if (!node_is_active(&st->working, i) ||
                   st->working.nodes[i].layer == (uint8_t)PHON_PEQ_LAYER_BASE) {
            continue;
        }
        const phon_peq_studio_node_t *n = &st->working.nodes[i];
        const float fc = n->band.freq_hz;
        if (fc < f_lo || fc > f_hi) {
            continue;
        }
        if ((n->channel_mask & PHON_PEQ_CH_LEFT) != 0u) {
            const float vl = eval_raw_at_freq_db(st, sample_rate_hz, fc, false, !solo_iso);
            if (vl > peak_l) { peak_l = vl; }
        }
        if ((n->channel_mask & PHON_PEQ_CH_RIGHT) != 0u) {
            const float vr = eval_raw_at_freq_db(st, sample_rate_hz, fc, true, !solo_iso);
            if (vr > peak_r) { peak_r = vr; }
        }
    }

    if (out_peak_l_db != NULL) { *out_peak_l_db = peak_l; }
    if (out_peak_r_db != NULL) { *out_peak_r_db = peak_r; }

    const float max_peak = phon_dsp_fmaxf(peak_l, peak_r);
    const float needed   = max_peak + st->working.auto_preamp_headroom_db;
    if (needed <= 0.0f) {
        return 0.0f;
    }
    return phon_dsp_clampf(-needed, PHON_STUDIO_AUTO_MIN_DB, 0.0f);
}

static void compute_effective_preamp(const phon_peq_studio_t *st,
                                     uint32_t sample_rate_hz,
                                     float *out_pre_l,
                                     float *out_pre_r)
{
    if (st->global_bypass || st->solo_mode == (uint8_t)PHON_PEQ_SOLO_BANDPASS) {
        *out_pre_l = 0.0f;
        *out_pre_r = 0.0f;
        return;
    }
    const bool solo_iso = (st->solo_mode == (uint8_t)PHON_PEQ_SOLO_ISOLATE &&
                           st->solo_slot < PHON_PEQ_MAX_BANDS &&
                           st->working.nodes[st->solo_slot].used != 0u);
    float auto_db = 0.0f;
    if (st->working.auto_preamp_enabled != 0u) {
        auto_db = phon_peq_studio_compute_auto_preamp(st, sample_rate_hz, NULL, NULL);
    }
    const float layer_db = solo_iso ? 0.0f : sum_active_layer_gains_db(&st->working);
    const float man_l    = solo_iso ? 0.0f : st->working.manual_preamp_l_db;
    const float man_r    = solo_iso ? 0.0f : st->working.manual_preamp_r_db;

    *out_pre_l = phon_dsp_clampf(layer_db + man_l + auto_db,
                                PHON_STUDIO_PREAMP_MIN_DB, PHON_STUDIO_PREAMP_MAX_DB);
    *out_pre_r = phon_dsp_clampf(layer_db + man_r + auto_db,
                                PHON_STUDIO_PREAMP_MIN_DB, PHON_STUDIO_PREAMP_MAX_DB);
}

float phon_peq_studio_eval_response_db(const phon_peq_studio_t *st,
                                      uint32_t sample_rate_hz,
                                      float freq_hz,
                                      bool right_ch,
                                      bool include_preamp)
{
    if (st == NULL) {
        return 0.0f;
    }
    const float raw_db = eval_raw_at_freq_db(st, sample_rate_hz, freq_hz, right_ch, false);
    if (!include_preamp || st->global_bypass ||
        st->solo_mode == (uint8_t)PHON_PEQ_SOLO_BANDPASS) {
        return raw_db;
    }
    float eff_l = 0.0f, eff_r = 0.0f;
    compute_effective_preamp(st, sample_rate_hz, &eff_l, &eff_r);
    /* raw_db already includes active layer gains when not in solo_isolate */
    const bool solo_iso = (st->solo_mode == (uint8_t)PHON_PEQ_SOLO_ISOLATE &&
                           st->solo_slot < PHON_PEQ_MAX_BANDS &&
                           st->working.nodes[st->solo_slot].used != 0u);
    const float layer_db = solo_iso ? 0.0f : sum_active_layer_gains_db(&st->working);
    const float extra_pre = (right_ch ? eff_r : eff_l) - layer_db;
    return raw_db + extra_pre;
}

void phon_peq_studio_set_bypass(phon_peq_studio_t *st, bool bypass)
{
    if (st != NULL) {
        st->global_bypass = bypass;
    }
}

bool phon_peq_studio_get_bypass(const phon_peq_studio_t *st)
{
    return (st != NULL) ? st->global_bypass : false;
}

int phon_peq_studio_set_solo(phon_peq_studio_t *st,
                            uint8_t slot_idx,
                            phon_peq_solo_mode_t mode)
{
    if (st == NULL || (unsigned)mode > (unsigned)PHON_PEQ_SOLO_ISOLATE) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }
    if (mode == PHON_PEQ_SOLO_OFF) {
        st->solo_mode = (uint8_t)PHON_PEQ_SOLO_OFF;
        st->solo_slot = 0u;
        return 0;
    }
    if (slot_idx >= PHON_PEQ_MAX_BANDS || st->working.nodes[slot_idx].used == 0u) {
        return PHON_PEQ_STUDIO_ERR_STATE;
    }
    st->solo_mode = (uint8_t)mode;
    st->solo_slot = slot_idx;
    return 0;
}

void phon_peq_studio_clear_solo(phon_peq_studio_t *st)
{
    if (st != NULL) {
        st->solo_mode = (uint8_t)PHON_PEQ_SOLO_OFF;
        st->solo_slot = 0u;
    }
}

void phon_peq_studio_get_solo(const phon_peq_studio_t *st,
                             uint8_t *out_slot_idx,
                             phon_peq_solo_mode_t *out_mode)
{
    if (st == NULL) {
        if (out_slot_idx != NULL) { *out_slot_idx = 0u; }
        if (out_mode != NULL)     { *out_mode = PHON_PEQ_SOLO_OFF; }
        return;
    }
    if (out_slot_idx != NULL) { *out_slot_idx = st->solo_slot; }
    if (out_mode != NULL)     { *out_mode = (phon_peq_solo_mode_t)st->solo_mode; }
}

int phon_peq_studio_compile(const phon_peq_studio_t *st,
                           uint32_t sample_rate_hz,
                           float out_sos_l[PHON_PEQ_MAX_BANDS][5],
                           float out_sos_r[PHON_PEQ_MAX_BANDS][5],
                           uint8_t *out_count_l,
                           uint8_t *out_count_r,
                           float *out_preamp_l_db,
                           float *out_preamp_r_db)
{
    if (st == NULL || sample_rate_hz < 8000u || sample_rate_hz > 192000u) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }

    float pre_l = 0.0f, pre_r = 0.0f;
    compute_effective_preamp(st, sample_rate_hz, &pre_l, &pre_r);
    if (out_preamp_l_db != NULL) { *out_preamp_l_db = pre_l; }
    if (out_preamp_r_db != NULL) { *out_preamp_r_db = pre_r; }

    uint8_t cnt_l = 0u, cnt_r = 0u;

    if (!st->global_bypass) {
        if (st->solo_mode != (uint8_t)PHON_PEQ_SOLO_OFF &&
            st->solo_slot < PHON_PEQ_MAX_BANDS &&
            st->working.nodes[st->solo_slot].used != 0u) {
            const phon_peq_studio_node_t *sn = &st->working.nodes[st->solo_slot];
            float sos[5];
            compile_solo_sos(sn, (phon_peq_solo_mode_t)st->solo_mode, sample_rate_hz, sos);
            if (!is_unity_sos(sos)) {
                if ((sn->channel_mask & PHON_PEQ_CH_LEFT) != 0u) {
                    if (out_sos_l != NULL) { memcpy(out_sos_l[cnt_l], sos, sizeof(sos)); }
                    cnt_l++;
                }
                if ((sn->channel_mask & PHON_PEQ_CH_RIGHT) != 0u) {
                    if (out_sos_r != NULL) { memcpy(out_sos_r[cnt_r], sos, sizeof(sos)); }
                    cnt_r++;
                }
            }
        } else {
            for (uint32_t i = 0u; i < PHON_PEQ_MAX_BANDS; i++) {
                if (!node_is_active(&st->working, i)) {
                    continue;
                }
                const phon_peq_studio_node_t *n = &st->working.nodes[i];
                float sos[5];
                compile_node_sos(n, false, sample_rate_hz, sos);
                if (is_unity_sos(sos)) {
                    continue;
                }
                if ((n->channel_mask & PHON_PEQ_CH_LEFT) != 0u && cnt_l < PHON_PEQ_MAX_BANDS) {
                    if (out_sos_l != NULL) { memcpy(out_sos_l[cnt_l], sos, sizeof(sos)); }
                    cnt_l++;
                }
                if ((n->channel_mask & PHON_PEQ_CH_RIGHT) != 0u && cnt_r < PHON_PEQ_MAX_BANDS) {
                    if (out_sos_r != NULL) { memcpy(out_sos_r[cnt_r], sos, sizeof(sos)); }
                    cnt_r++;
                }
            }
        }
    }

    if (out_sos_l != NULL) {
        for (uint32_t i = cnt_l; i < PHON_PEQ_MAX_BANDS; i++) {
            phon_biquad_set_unity(out_sos_l[i]);
        }
    }
    if (out_sos_r != NULL) {
        for (uint32_t i = cnt_r; i < PHON_PEQ_MAX_BANDS; i++) {
            phon_biquad_set_unity(out_sos_r[i]);
        }
    }
    if (out_count_l != NULL) { *out_count_l = cnt_l; }
    if (out_count_r != NULL) { *out_count_r = cnt_r; }
    return 0;
}

int phon_peq_studio_apply_to_engine(const phon_peq_studio_t *st,
                                   uint32_t sample_rate_hz)
{
    if (st == NULL || sample_rate_hz < 8000u || sample_rate_hz > 192000u) {
        return PHON_PEQ_STUDIO_ERR_ARG;
    }

    float pre_l = 0.0f, pre_r = 0.0f;
    compute_effective_preamp(st, sample_rate_hz, &pre_l, &pre_r);

    /* Snapshots xfade state, updates SR & preamp, clears slots to unity, disables duplicate Stage-1 */
    const int rc = phon_peq_apply_compiled(sample_rate_hz, false, pre_l, pre_r, NULL, NULL);
    if (rc != 0) {
        return rc;
    }
    g_active_studio_ref = st;
    phon_peq_set_studio_sync_cb(peq_studio_engine_sync_cb);
    phon_peq_set_studio_mode_active(true);
    if (st->global_bypass) {
        return 0;
    }

    if (st->solo_mode != (uint8_t)PHON_PEQ_SOLO_OFF &&
        st->solo_slot < PHON_PEQ_MAX_BANDS &&
        st->working.nodes[st->solo_slot].used != 0u) {
        const phon_peq_studio_node_t *sn = &st->working.nodes[st->solo_slot];
        float sos[5];
        compile_solo_sos(sn, (phon_peq_solo_mode_t)st->solo_mode, sample_rate_hz, sos);
        if (!is_unity_sos(sos)) {
            if ((sn->channel_mask & PHON_PEQ_CH_LEFT) != 0u) {
                (void)phon_peq_set_compiled_slot(false, 0u, sos);
            }
            if ((sn->channel_mask & PHON_PEQ_CH_RIGHT) != 0u) {
                (void)phon_peq_set_compiled_slot(true, 0u, sos);
            }
        }
        return 0;
    }

    uint8_t cnt_l = 0u, cnt_r = 0u;
    for (uint32_t i = 0u; i < PHON_PEQ_MAX_BANDS; i++) {
        if (!node_is_active(&st->working, i)) {
            continue;
        }
        const phon_peq_studio_node_t *n = &st->working.nodes[i];
        float sos[5];
        compile_node_sos(n, false, sample_rate_hz, sos);
        if (is_unity_sos(sos)) {
            continue;
        }
        if ((n->channel_mask & PHON_PEQ_CH_LEFT) != 0u && cnt_l < PHON_PEQ_MAX_BANDS) {
            (void)phon_peq_set_compiled_slot(false, cnt_l++, sos);
        }
        if ((n->channel_mask & PHON_PEQ_CH_RIGHT) != 0u && cnt_r < PHON_PEQ_MAX_BANDS) {
            (void)phon_peq_set_compiled_slot(true, cnt_r++, sos);
        }
    }
    return 0;
}
