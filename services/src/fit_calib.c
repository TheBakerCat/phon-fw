/*
 * Phon S40 Firmware — Earcup Fit / Seal Calibration Service
 *
 * Streams a ~900 ms 4-tone LF probe via differential DAC cue channel while
 * analyzing 4-ch ANC DMA Goertzel magnitudes and applying per-ear Fit PEQ.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/services/smart_anc.h"
#include "phon/services/anc_mgr.h"
#include "phon/services/audio_router.h"
#include "phon/services/bt_audio_mgr.h"
#include "phon/hal/audio_hw.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

#include <string.h>

#define PHON_FIT_PROBE_SR_HZ     48000u
#define PHON_FIT_PROBE_FRAMES    43200u /* 900 ms @ 48 kHz */
#define PHON_FIT_CHUNK_FRAMES    64u
#define PHON_FIT_MIN_DMA_FRAMES  256u
#define PHON_FIT_PREWARM_MS      30u    /* Quiet settle after DMA/fade=0/dac_cmp=0 before cue open */
#define PHON_FIT_PREPARE_MS      130u   /* Total PREPARE window (30 ms quiet + 100 ms warm silence) */
#define PHON_FIT_PREFILL_FRAMES  1536u  /* 32.0 ms host-sim prefill */
#define PHON_FIT_QUEUE_TARGET    3360u  /* 70.0 ms cushion (< 3840 80 ms cfifo cap) */
#define PHON_FIT_WARM_QUEUE_TGT  3360u  /* Top up cfifo to ~70 ms silence before sample 0 */
#define PHON_FIT_CAPT_DELAY_MS   160u   /* Wait for cfifo latency + 25 ms raised-cosine fade-in */
#define PHON_FIT_DONE_MS         960u

typedef struct {
    bool           initialized, active, preparing, prep_started, prewarmed, capture_ref, cue_open, cmp_muted, comp_enabled;
    uint8_t        fit_state, max_boost_db_x10;
    phon_fit_dsp_t  dsp;
    phon_fit_ref_t  ref;
    phon_fit_eval_t last_eval;
    uint32_t       prep_start_ms;
    uint32_t       start_ms;
    uint32_t       sent_frames;
} phon_fit_calib_svc_t;

static phon_fit_calib_svc_t g_fit;
static int16_t s_fit_pcm_buf[PHON_FIT_CHUNK_FRAMES * 2u];

static void ensure_init(void)
{
    if (!g_fit.initialized) {
        phon_fit_calib_init();
    }
}

static void abort_probe(uint8_t next_state)
{
    if (g_fit.cue_open) {
        phon_hal_audio_end_cue();
        g_fit.cue_open = false;
    }
    if (g_fit.active) {
        if (g_fit.cmp_muted) { phon_hal_anc_set_dac_cmp_enabled(true); g_fit.cmp_muted = false; }
        phon_hal_audio_set_media_duck_pct(0u);
    }
    g_fit.preparing    = false;
    g_fit.prep_started = false;
    g_fit.prewarmed    = false;
    g_fit.active       = false;
    g_fit.fit_state    = next_state;
}

void phon_fit_calib_init(void)
{
    if (g_fit.cue_open) {
        phon_hal_audio_end_cue();
    }
    memset(&g_fit, 0, sizeof(g_fit));
    g_fit.fit_state        = PHON_FIT_IDLE;
    g_fit.comp_enabled     = true;
    g_fit.max_boost_db_x10 = 40u;
    g_fit.initialized      = true;
}

void phon_fit_calib_get_status(phon_fit_calib_status_t *out)
{
    ensure_init();
    if (out == NULL) { return; }
    out->fit_state        = g_fit.fit_state;
    out->ref_valid        = g_fit.ref.valid;
    out->comp_enabled     = g_fit.comp_enabled;
    out->max_boost_db_x10 = g_fit.max_boost_db_x10;
    out->seal_l_pct       = g_fit.last_eval.seal_score_l_pct;
    out->seal_r_pct       = g_fit.last_eval.seal_score_r_pct;
    out->leak_l_db_x10    = g_fit.last_eval.leak_l_db_x10;
    out->leak_r_db_x10    = g_fit.last_eval.leak_r_db_x10;
    out->comp_l_db_x10    = g_fit.comp_enabled ? g_fit.last_eval.comp_l_db_x10 : 0u;
    out->comp_r_db_x10    = g_fit.comp_enabled ? g_fit.last_eval.comp_r_db_x10 : 0u;
}

bool phon_fit_calib_is_running(void)
{
    return g_fit.initialized && g_fit.active;
}

void phon_fit_calib_feed_dma_4ch(const int16_t *lff, const int16_t *lfb,
                                const int16_t *rff, const int16_t *rfb, size_t frames)
{
    if (g_fit.initialized && g_fit.active && !g_fit.preparing && g_fit.cue_open &&
        (phon_hal_uptime_ms() - g_fit.start_ms) >= PHON_FIT_CAPT_DELAY_MS) {
        phon_fit_dsp_feed_4ch(&g_fit.dsp, lff, lfb, rff, rfb, frames);
    }
}

int phon_fit_calib_cmd(uint8_t action, bool comp_enabled, uint8_t max_boost_db_x10,
                      phon_fit_calib_status_t *out_status)
{
    ensure_init();
    if (action > PHON_FIT_CMD_RESET_REF) {
        return PHON_ERR_ARG;
    }

    if (action == PHON_FIT_CMD_GET_STATUS) {
        phon_fit_calib_get_status(out_status);
        return PHON_OK;
    }

    if (action == PHON_FIT_CMD_RESET_REF) {
        abort_probe(PHON_FIT_IDLE);
        memset(&g_fit.ref, 0, sizeof(g_fit.ref));
        memset(&g_fit.last_eval, 0, sizeof(g_fit.last_eval));
        (void)phon_audio_router_set_fit_comp(0.0f, 0.0f, false);
        phon_fit_calib_get_status(out_status);
        return PHON_OK;
    }

    if (action == PHON_FIT_CMD_SET_COMP_CFG) {
        if (max_boost_db_x10 > 60u) { return PHON_ERR_ARG; }
        g_fit.comp_enabled = comp_enabled;
        g_fit.max_boost_db_x10 = max_boost_db_x10;
        if (g_fit.ref.valid && g_fit.dsp.frame_count >= PHON_FIT_MIN_DMA_FRAMES) {
            (void)phon_fit_dsp_evaluate(&g_fit.dsp, &g_fit.ref,
                                       max_boost_db_x10, comp_enabled, &g_fit.last_eval);
        } else if (!comp_enabled) {
            g_fit.last_eval.comp_l_db_x10 = 0u;
            g_fit.last_eval.comp_r_db_x10 = 0u;
        }
        (void)phon_audio_router_set_fit_comp(
            (float)g_fit.last_eval.comp_l_db_x10 * 0.1f,
            (float)g_fit.last_eval.comp_r_db_x10 * 0.1f,
            g_fit.comp_enabled && !g_fit.last_eval.noisy_env);
        phon_fit_calib_get_status(out_status);
        return PHON_OK;
    }

    /* CAPTURE_REF or RUN_CHECK */
    if (action == PHON_FIT_CMD_RUN_CHECK && max_boost_db_x10 > 60u) {
        return PHON_ERR_ARG;
    }
    phon_anc_mode_t mode = phon_anc_get_mode();
    if ((mode != PHON_ANC_ON && mode != PHON_ANC_ADAPTIVE) || phon_bt_audio_is_in_call()) {
        abort_probe(PHON_FIT_ANC_REQUIRED);
        phon_fit_calib_get_status(out_status);
        return PHON_OK;
    }
    if (action == PHON_FIT_CMD_RUN_CHECK && !g_fit.ref.valid) {
        abort_probe(PHON_FIT_REF_MISSING);
        phon_fit_calib_get_status(out_status);
        return PHON_OK;
    }
    if (g_fit.active) {
        return PHON_ERR_STATE;
    }
    if (action == PHON_FIT_CMD_RUN_CHECK) {
        g_fit.comp_enabled = comp_enabled;
        g_fit.max_boost_db_x10 = max_boost_db_x10;
    }

    phon_fit_dsp_init(&g_fit.dsp);
    (void)phon_hal_anc_set_channel_gains_q14(0u, 0u, 0u, 0u);
    g_fit.cmp_muted     = false;
    phon_hal_audio_set_media_duck_pct(90u);
    g_fit.active        = true;
    g_fit.preparing     = true;
    g_fit.prep_started  = false;
    g_fit.prewarmed     = false;
    g_fit.prep_start_ms = 0u; /* Latched in first post-settle tick, after A2DP hold finishes */
    g_fit.capture_ref   = (action == PHON_FIT_CMD_CAPTURE_REF);
    g_fit.cue_open      = false;
    g_fit.sent_frames   = 0u;
    g_fit.start_ms      = 0u;
    g_fit.fit_state     = g_fit.capture_ref ? PHON_FIT_CAPTURING_REF : PHON_FIT_CHECKING;
    phon_fit_calib_get_status(out_status);
    return PHON_OK;
}

void phon_fit_calib_tick(uint32_t now_ms)
{
    if (!g_fit.initialized || !g_fit.active) { return; }

    phon_anc_mode_t mode = phon_anc_get_mode();
    if ((mode != PHON_ANC_ON && mode != PHON_ANC_ADAPTIVE) || phon_bt_audio_is_in_call()) {
        abort_probe(PHON_FIT_ANC_REQUIRED);
        return;
    }

    if (g_fit.preparing) {
        if (!g_fit.prep_started) {
            phon_anc_hw_diag_t diag;
            phon_hal_anc_hw_diag(&diag);
            if (diag.settling) { return; }
            g_fit.prep_start_ms = now_ms;
            g_fit.prep_started  = true;
            /* Arm DMA, zero ANC fade, and mute dac_cmp in total silence BEFORE opening cue DAC */
            (void)phon_hal_anc_dma_enable(true);
            (void)phon_hal_anc_set_channel_gains_q14(0u, 0u, 0u, 0u);
            phon_hal_anc_set_dac_cmp_enabled(false);
            g_fit.cmp_muted = true;
            return;
        }
        const uint32_t prep_ms = now_ms - g_fit.prep_start_ms;
        if (prep_ms < PHON_FIT_PREWARM_MS) {
            return;
        }
        if (!g_fit.prewarmed) {
            (void)phon_hal_anc_dma_enable(true);
            if (phon_hal_audio_begin_cue(false) != PHON_OK) {
                abort_probe(PHON_FIT_ERROR);
                return;
            }
            g_fit.cue_open  = true;
            g_fit.prewarmed = true;
        }
        if (prep_ms < PHON_FIT_PREPARE_MS) {
            memset(s_fit_pcm_buf, 0, sizeof(s_fit_pcm_buf));
            /* Continuously top up cfifo with silence across the 100 ms warm-up so DAC analog
             * volume ramp (50 ms) completes in total silence with ~70 ms cushion before sample 0. */
            for (unsigned iter = 0u; iter < 32u; ++iter) {
                int q = phon_hal_audio_cue_queued_frames();
                size_t n = 0u;
                if (q >= 0) {
                    if ((uint32_t)q >= PHON_FIT_WARM_QUEUE_TGT) { break; }
                    uint32_t gap = PHON_FIT_WARM_QUEUE_TGT - (uint32_t)q;
                    n = (gap > PHON_FIT_CHUNK_FRAMES) ? PHON_FIT_CHUNK_FRAMES : (size_t)gap;
                } else {
                    if (iter >= 8u) { break; }
                    n = PHON_FIT_CHUNK_FRAMES;
                }
                if (phon_hal_audio_write_cue_pcm(s_fit_pcm_buf, n, PHON_FIT_PROBE_SR_HZ, false) != PHON_OK) {
                    abort_probe(PHON_FIT_ERROR);
                    return;
                }
            }
            return;
        }
        g_fit.preparing = false;
        g_fit.start_ms  = now_ms;
    }

    if (!g_fit.cue_open) {
        (void)phon_hal_anc_dma_enable(true);
        if (phon_hal_audio_begin_cue(false) != PHON_OK) {
            abort_probe(PHON_FIT_ERROR);
            return;
        }
        g_fit.cue_open = true;
        g_fit.start_ms = now_ms;
    }

    uint32_t elapsed_ms = now_ms - g_fit.start_ms;
    int queued = phon_hal_audio_cue_queued_frames();
    uint32_t target = g_fit.sent_frames;
    if (queued >= 0) {
        if ((uint32_t)queued < PHON_FIT_QUEUE_TARGET) { target += PHON_FIT_QUEUE_TARGET - (uint32_t)queued; }
    } else {
        target = (elapsed_ms * 48u) + PHON_FIT_PREFILL_FRAMES;
    }
    if (target > PHON_FIT_PROBE_FRAMES) { target = PHON_FIT_PROBE_FRAMES; }

    while (g_fit.sent_frames < target) {
        uint32_t rem = target - g_fit.sent_frames;
        size_t n = (rem > PHON_FIT_CHUNK_FRAMES) ? PHON_FIT_CHUNK_FRAMES : (size_t)rem;
        phon_fit_dsp_synth_probe_stereo(g_fit.sent_frames, PHON_FIT_PROBE_SR_HZ, s_fit_pcm_buf, n);
        if (phon_hal_audio_write_cue_pcm(s_fit_pcm_buf, n, PHON_FIT_PROBE_SR_HZ, false) != PHON_OK) {
            abort_probe(PHON_FIT_ERROR);
            return;
        }
        g_fit.sent_frames += (uint32_t)n;
    }

    if (g_fit.sent_frames >= PHON_FIT_PROBE_FRAMES && elapsed_ms >= PHON_FIT_DONE_MS) {
        phon_hal_audio_end_cue();
        if (g_fit.cmp_muted) { phon_hal_anc_set_dac_cmp_enabled(true); g_fit.cmp_muted = false; }
        phon_hal_audio_set_media_duck_pct(0u);
        g_fit.cue_open = false;
        g_fit.active = false;

        if (g_fit.capture_ref) {
            bool noisy = false;
            int rc = phon_fit_dsp_finish_ref(&g_fit.dsp, &g_fit.ref, &noisy);
            g_fit.fit_state = (rc != 0) ? PHON_FIT_ERROR
                                        : (noisy ? PHON_FIT_NOISY_ENV : PHON_FIT_READY);
        } else {
            int rc = phon_fit_dsp_evaluate(&g_fit.dsp, &g_fit.ref,
                                          g_fit.max_boost_db_x10, g_fit.comp_enabled,
                                          &g_fit.last_eval);
            if (rc != 0) {
                g_fit.fit_state = PHON_FIT_ERROR;
            } else {
                g_fit.fit_state = g_fit.last_eval.noisy_env ? PHON_FIT_NOISY_ENV : PHON_FIT_READY;
                (void)phon_audio_router_set_fit_comp(
                    (float)g_fit.last_eval.comp_l_db_x10 * 0.1f,
                    (float)g_fit.last_eval.comp_r_db_x10 * 0.1f,
                    g_fit.comp_enabled && !g_fit.last_eval.noisy_env);
            }
        }
    }
}
