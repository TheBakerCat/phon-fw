/* Deterministic Host Simulator: Smart ANC v2 HAL (gains, DRC, overlay, 4-ch DMA, ducking). */

#include "phon/hal/audio_hw.h"
#include "phon/hal/types.h"

#include <string.h>

#define SIM_ANC_FULL_GAIN      16384u
#define SIM_ANC_TRANS_MAX_GAIN 24576u
#define SIM_ANC_RING_FRAMES    2048u

static struct {
    uint16_t ch_q14[4];
    bool drc_enabled;
    uint16_t drc_threshold;
    uint8_t drc_ratio;
    phon_anc_overlay_t overlay;
    bool overlay_set;
    bool dma_enabled;
    int16_t ring[4][SIM_ANC_RING_FRAMES];
    size_t ring_w;
    size_t ring_r;
    size_t ring_count;
    uint8_t media_duck_pct;
} g_sim_anc = {
    .ch_q14 = { SIM_ANC_FULL_GAIN, SIM_ANC_FULL_GAIN, SIM_ANC_FULL_GAIN, SIM_ANC_FULL_GAIN },
};

void phon_sim_smart_anc_reset(void)
{
    memset(&g_sim_anc, 0, sizeof(g_sim_anc));
    for (size_t i = 0u; i < 4u; ++i) {
        g_sim_anc.ch_q14[i] = SIM_ANC_FULL_GAIN;
    }
}

int phon_hal_anc_set_channel_gains_q14(uint16_t lff_q14, uint16_t lfb_q14,
                                      uint16_t rff_q14, uint16_t rfb_q14)
{
    if (lff_q14 > SIM_ANC_TRANS_MAX_GAIN || lfb_q14 > SIM_ANC_TRANS_MAX_GAIN ||
        rff_q14 > SIM_ANC_TRANS_MAX_GAIN || rfb_q14 > SIM_ANC_TRANS_MAX_GAIN) {
        return PHON_ERR_ARG;
    }
    g_sim_anc.ch_q14[0] = lff_q14;
    g_sim_anc.ch_q14[1] = lfb_q14;
    g_sim_anc.ch_q14[2] = rff_q14;
    g_sim_anc.ch_q14[3] = rfb_q14;
    return PHON_OK;
}

int phon_hal_anc_set_anti_shock_drc(bool enabled, uint16_t threshold_10b, uint8_t ratio)
{
    if (threshold_10b > 1023u) { threshold_10b = 1023u; }
    if (ratio < 4u) { ratio = 4u; }
    g_sim_anc.drc_enabled = enabled;
    g_sim_anc.drc_threshold = threshold_10b;
    g_sim_anc.drc_ratio = ratio;
    return PHON_OK;
}

static bool sim_specs_valid(const phon_anc_biquad_spec_t *arr, size_t n)
{
    for (size_t i = 0u; i < n; ++i) {
        if (arr[i].enabled && arr[i].type > PHON_ANC_BQ_HIGH_SHELF) { return false; }
    }
    return true;
}

int phon_hal_anc_set_overlay(const phon_anc_overlay_t *overlay)
{
    if (overlay == NULL ||
        !sim_specs_valid(&overlay->ff_slot0[0], 2u) ||
        !sim_specs_valid(&overlay->fb_extra[0][0], 4u) ||
        !sim_specs_valid(&overlay->trans_extra[0][0], 6u)) {
        return PHON_ERR_ARG;
    }
    g_sim_anc.overlay = *overlay;
    g_sim_anc.overlay_set = true;
    return PHON_OK;
}

int phon_hal_anc_dma_enable(bool enabled)
{
    g_sim_anc.dma_enabled = enabled;
    if (!enabled) {
        g_sim_anc.ring_w = 0u;
        g_sim_anc.ring_r = 0u;
        g_sim_anc.ring_count = 0u;
    }
    return PHON_OK;
}

size_t phon_hal_anc_dma_read_4ch(int16_t *lff, int16_t *lfb,
                                int16_t *rff, int16_t *rfb, size_t max_frames)
{
    if (!g_sim_anc.dma_enabled || max_frames == 0u || g_sim_anc.ring_count == 0u) {
        return 0u;
    }
    const size_t take = g_sim_anc.ring_count < max_frames ? g_sim_anc.ring_count : max_frames;
    int16_t *const dst[4] = { lff, lfb, rff, rfb };
    for (size_t i = 0u; i < take; ++i) {
        const size_t slot = (g_sim_anc.ring_r + i) % SIM_ANC_RING_FRAMES;
        for (size_t ch = 0u; ch < 4u; ++ch) {
            if (dst[ch] != NULL) { dst[ch][i] = g_sim_anc.ring[ch][slot]; }
        }
    }
    g_sim_anc.ring_r = (g_sim_anc.ring_r + take) % SIM_ANC_RING_FRAMES;
    g_sim_anc.ring_count -= take;
    return take;
}

void phon_hal_audio_set_media_duck_pct(uint8_t duck_pct)
{
    if (duck_pct > 90u) { duck_pct = 90u; }
    g_sim_anc.media_duck_pct = duck_pct;
}

size_t phon_sim_smart_anc_push_dma_4ch(const int16_t *lff, const int16_t *lfb,
                                      const int16_t *rff, const int16_t *rfb, size_t frames)
{
    if (!g_sim_anc.dma_enabled || frames == 0u) { return 0u; }
    const size_t avail = SIM_ANC_RING_FRAMES - g_sim_anc.ring_count;
    const size_t put = frames < avail ? frames : avail;
    const int16_t *const src[4] = { lff, lfb, rff, rfb };
    for (size_t i = 0u; i < put; ++i) {
        const size_t slot = (g_sim_anc.ring_w + i) % SIM_ANC_RING_FRAMES;
        for (size_t ch = 0u; ch < 4u; ++ch) {
            g_sim_anc.ring[ch][slot] = (src[ch] != NULL) ? src[ch][i] : 0;
        }
    }
    g_sim_anc.ring_w = (g_sim_anc.ring_w + put) % SIM_ANC_RING_FRAMES;
    g_sim_anc.ring_count += put;
    return put;
}

void phon_sim_anc_get_channel_gains_q14(uint16_t *lff, uint16_t *lfb,
                                       uint16_t *rff, uint16_t *rfb)
{
    if (lff != NULL) { *lff = g_sim_anc.ch_q14[0]; }
    if (lfb != NULL) { *lfb = g_sim_anc.ch_q14[1]; }
    if (rff != NULL) { *rff = g_sim_anc.ch_q14[2]; }
    if (rfb != NULL) { *rfb = g_sim_anc.ch_q14[3]; }
}

bool phon_sim_anc_get_drc(uint16_t *threshold_10b, uint8_t *ratio)
{
    if (threshold_10b != NULL) { *threshold_10b = g_sim_anc.drc_threshold; }
    if (ratio != NULL) { *ratio = g_sim_anc.drc_ratio; }
    return g_sim_anc.drc_enabled;
}

bool phon_sim_anc_get_overlay(phon_anc_overlay_t *out)
{
    if (out != NULL && g_sim_anc.overlay_set) { *out = g_sim_anc.overlay; }
    return g_sim_anc.overlay_set;
}

void phon_hal_anc_set_dac_cmp_enabled(bool enabled) { (void)enabled; }
uint16_t phon_hal_audio_get_playback_level_q15(void) { return 0u; }
bool phon_sim_anc_is_dma_enabled(void) { return g_sim_anc.dma_enabled; }
uint8_t phon_sim_audio_get_media_duck_pct(void) { return g_sim_anc.media_duck_pct; }
