/* Dynamic ANC/Transparency biquad overlay with factory ANCIF1 restoration. */
#include "anc_backend.h"

#include <string.h>

#include "system/includes.h"
#include "media/anc.h"
#include "phon/hal/audio_hw.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

#define ANC_ORDER_MAX 10u

static __attribute__((aligned(8))) double g_coeff[2][4][ANC_ORDER_MAX * 5u];
static anc_fr_t g_factory_ff0[2];
static uint8_t g_factory_order[2][4];
static uint8_t g_factory_sr[4];

static phon_anc_overlay_t g_overlay;
static bool g_overlay_set;
static bool g_ff_dirty;
static bool g_fb_dirty;
static bool g_trans_dirty;

static void write_unity_biquad(double *dst)
{
    dst[0] = 1.0;
    dst[1] = 0.0;
    dst[2] = 0.0;
    dst[3] = 0.0;
    dst[4] = 0.0;
}

static unsigned padded_order_for_path(unsigned path, unsigned factory_order)
{
    unsigned min_order = factory_order;
    if (path == 1u && min_order < 7u) { min_order = 7u; }
    else if (path == 3u && min_order < 10u) { min_order = 10u; }
    return (min_order > ANC_ORDER_MAX) ? ANC_ORDER_MAX : min_order;
}

int phon_br50_anc_overlay_load_factory(void *param_void, const uint8_t sample_rate[4],
                                      const phon_anc_coeff_layout_t *layout)
{
    audio_anc_t *param = (audio_anc_t *)param_void;
    double **coeff_addr[2][4] = {
        { &param->lff_coeff, &param->lfb_coeff, &param->lcmp_coeff, &param->ltrans_coeff },
        { &param->rff_coeff, &param->rfb_coeff, &param->rcmp_coeff, &param->rtrans_coeff }
    };
    u8 *order_addr[2][4] = {
        { &param->lff_yorder, &param->lfb_yorder, &param->lcmp_yorder, &param->ltrans_yorder },
        { &param->rff_yorder, &param->rfb_yorder, &param->rcmp_yorder, &param->rtrans_yorder }
    };
    float *gain_addr[2][4] = {
        { &param->gains.l_ffgain, &param->gains.l_fbgain,
          &param->gains.l_cmpgain, &param->gains.l_transgain },
        { &param->gains.r_ffgain, &param->gains.r_fbgain,
          &param->gains.r_cmpgain, &param->gains.r_transgain }
    };
    const u8 sign[2][4] = {
        { ANCL_FF_SIGN, ANCL_FB_SIGN, ANCL_CMP_SIGN, ANCL_TRANS_SIGN },
        { ANCR_FF_SIGN, ANCR_FB_SIGN, ANCR_CMP_SIGN, ANCR_TRANS_SIGN }
    };
    param->gains.gain_sign = 0u;
    for (unsigned ear = 0u; ear < 2u; ++ear) {
        for (unsigned path = 0u; path < 4u; ++path) {
            const u8 order = layout->sections[ear][path];
            const float gain = layout->gain[ear][path];
            if (order == 0u || order > ANC_ORDER_MAX || layout->filters[ear][path] == NULL ||
                !(gain >= -31.622f && gain <= 31.622f)) {
                return PHON_ERR_ARG;
            }
            anc_fr_t filters[ANC_ORDER_MAX];
            memcpy(filters, layout->filters[ear][path], order * sizeof(*filters));
            phon_hal_wdt_kick();
            g_factory_order[ear][path] = order;
            g_factory_sr[path] = sample_rate[path];
            if (path == 0u) { memcpy(&g_factory_ff0[ear], filters, sizeof(anc_fr_t)); }
            audio_anc_biquad2ab_double(filters, g_coeff[ear][path], order, sample_rate[path]);
            /* Pre-pad FB (to 7) and TRANS (to 10) with unity biquads so live online
             * coeff updates toggle Hum/VoiceBoost immediately without changing HW yorder. */
            const unsigned hw_order = padded_order_for_path(path, order);
            for (unsigned i = order; i < hw_order; ++i) {
                write_unity_biquad(&g_coeff[ear][path][i * 5u]);
            }
            *coeff_addr[ear][path] = g_coeff[ear][path];
            *order_addr[ear][path] = (u8)hw_order;
            *gain_addr[ear][path] = gain < 0.0f ? -gain : gain;
            if (gain < 0.0f) { param->gains.gain_sign |= sign[ear][path]; }
        }
    }
    return PHON_OK;
}

static uint8_t map_bq_type(uint8_t type)
{
    switch (type) {
    case PHON_ANC_BQ_PEAKING:    return ANC_IIR_BAND_PASS;
    case PHON_ANC_BQ_LOW_SHELF:  return ANC_IIR_LOW_SHELF;
    case PHON_ANC_BQ_HIGH_SHELF: return ANC_IIR_HIGH_SHELF;
    default:                    return 0xffu;
    }
}

static bool spec_valid(const phon_anc_biquad_spec_t *spec)
{
    return spec->enabled && spec->freq_hz > 0.0f && spec->q > 0.0f &&
           map_bq_type(spec->type) != 0xffu;
}

static void write_spec_biquad(const phon_anc_biquad_spec_t *spec, double *dst, uint8_t sr)
{
    if (!spec_valid(spec)) {
        write_unity_biquad(dst);
        return;
    }
    anc_fr_t fr;
    memset(&fr, 0, sizeof(fr));
    fr.type = map_bq_type(spec->type);
    fr.a[0] = spec->freq_hz;
    fr.a[1] = spec->gain_db;
    fr.a[2] = spec->q;
    audio_anc_biquad2ab_double(&fr, dst, 1u, sr);
}

static void apply_ff_overlay(void)
{
    for (unsigned ear = 0u; ear < 2u; ++ear) {
        if (spec_valid(&g_overlay.ff_slot0[ear])) {
            write_spec_biquad(&g_overlay.ff_slot0[ear], g_coeff[ear][0], g_factory_sr[0]);
        } else if (g_factory_order[ear][0] > 0u) {
            audio_anc_biquad2ab_double(&g_factory_ff0[ear], g_coeff[ear][0], 1u, g_factory_sr[0]);
        }
    }
}

static void apply_extra_overlay(unsigned path, unsigned start_floor,
                                const phon_anc_biquad_spec_t *specs_lr,
                                size_t stride, size_t count,
                                u8 *order_l, u8 *order_r)
{
    u8 *const orders[2] = { order_l, order_r };
    for (unsigned ear = 0u; ear < 2u; ++ear) {
        double *coeff = g_coeff[ear][path];
        const unsigned base = (unsigned)g_factory_order[ear][path];
        const unsigned hw_order = padded_order_for_path(path, base);
        unsigned start = base < start_floor ? start_floor : base;
        if (start > ANC_ORDER_MAX) { start = ANC_ORDER_MAX; }
        for (unsigned i = base; i < start; ++i) { write_unity_biquad(&coeff[i * 5u]); }
        unsigned end_written = start;
        for (unsigned k = 0u; k < count && (start + k) < ANC_ORDER_MAX; ++k) {
            const unsigned idx = start + k;
            const phon_anc_biquad_spec_t *sp = &specs_lr[ear * stride + k];
            write_spec_biquad(sp, &coeff[idx * 5u], g_factory_sr[path]);
            end_written = idx + 1u;
        }
        for (unsigned i = end_written; i < hw_order; ++i) {
            write_unity_biquad(&coeff[i * 5u]);
        }
        *orders[ear] = (uint8_t)hw_order;
    }
}

void phon_br50_anc_overlay_apply_all(void)
{
    if (!g_overlay_set || !phon_hal_anc_backend_ready()) { return; }
    audio_anc_t *param = (audio_anc_t *)phon_br50_anc_param_ptr();
    apply_ff_overlay();
    apply_extra_overlay(1u, 5u, &g_overlay.fb_extra[0][0], 2u, 2u,
                        &param->lfb_yorder, &param->rfb_yorder);
    apply_extra_overlay(3u, 7u, &g_overlay.trans_extra[0][0], 3u, 3u,
                        &param->ltrans_yorder, &param->rtrans_yorder);
    g_ff_dirty = g_fb_dirty = g_trans_dirty = false;
}

static bool validate_specs(const phon_anc_biquad_spec_t *arr, size_t n)
{
    for (size_t i = 0u; i < n; ++i) {
        if (arr[i].enabled && map_bq_type(arr[i].type) == 0xffu) { return false; }
    }
    return true;
}

int phon_hal_anc_set_overlay(const phon_anc_overlay_t *overlay)
{
    if (overlay == NULL ||
        !validate_specs(&overlay->ff_slot0[0], 2u) ||
        !validate_specs(&overlay->fb_extra[0][0], 4u) ||
        !validate_specs(&overlay->trans_extra[0][0], 6u)) {
        return PHON_ERR_ARG;
    }
    if (g_overlay_set && memcmp(&g_overlay, overlay, sizeof(g_overlay)) == 0) {
        return PHON_OK;
    }
    const bool ff_ch = !g_overlay_set ||
        memcmp(g_overlay.ff_slot0, overlay->ff_slot0, sizeof(overlay->ff_slot0)) != 0;
    const bool fb_ch = !g_overlay_set ||
        memcmp(g_overlay.fb_extra, overlay->fb_extra, sizeof(overlay->fb_extra)) != 0;
    const bool tr_ch = !g_overlay_set ||
        memcmp(g_overlay.trans_extra, overlay->trans_extra, sizeof(overlay->trans_extra)) != 0;
    g_overlay = *overlay;
    g_overlay_set = true;
    if (phon_hal_anc_backend_ready()) {
        audio_anc_t *param = (audio_anc_t *)phon_br50_anc_param_ptr();
        if (ff_ch) { apply_ff_overlay(); g_ff_dirty = true; }
        if (fb_ch) {
            apply_extra_overlay(1u, 5u, &g_overlay.fb_extra[0][0], 2u, 2u,
                                &param->lfb_yorder, &param->rfb_yorder);
            g_fb_dirty = true;
        }
        if (tr_ch) {
            apply_extra_overlay(3u, 7u, &g_overlay.trans_extra[0][0], 3u, 3u,
                                &param->ltrans_yorder, &param->rtrans_yorder);
            g_trans_dirty = true;
        }
    }
    return PHON_OK;
}

void phon_br50_anc_overlay_poll(uint8_t applied_mode)
{
    audio_anc_t *param = (audio_anc_t *)phon_br50_anc_param_ptr();
    if (applied_mode == ANC_ON) {
        if (g_ff_dirty) { anc_coeff_ff_online_update(param); g_ff_dirty = false; }
        if (g_fb_dirty) { anc_coeff_fb_online_update(param); g_fb_dirty = false; }
    } else if (applied_mode == ANC_TRANSPARENCY) {
        if (g_trans_dirty) { anc_coeff_ff_online_update(param); g_trans_dirty = false; }
    }
}
