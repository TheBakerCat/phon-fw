/*
 * Smart ANC v2 Envelope Engine: Sub-band Biquads, Quiet Room, Wind, Hood,
 * and Speak-to-Chat Occlusion Detectors (46,875 Hz, Pure C11).
 */

#include "smart_anc_priv.h"
#include "dsp_math.h"
#include <string.h>

#define SUB_BLOCK_N 64u
#define SUB_DT_S    ((float)SUB_BLOCK_N / (float)PHON_SMART_ANC_FS_HZ)

static inline float run_bq(const float c[5], float st[2], float x)
{
    const float u = c[0] * x;
    const float y = u + st[0];
    st[0] = (c[4] * u) + (c[3] * y) + st[1];
    st[1] = (c[2] * u) + (c[1] * y);
    return y;
}

static void step_sub_block(phon_smart_anc_dsp_t *st, bool trans_is_on)
{
    const float inv_n        = 1.0f / (float)SUB_BLOCK_N;
    const float ff_lf        = phon_dsp_sqrtf(st->acc[0] * inv_n);
    const float fb_lf        = phon_dsp_sqrtf(st->acc[1] * inv_n);
    const float diff_lf      = phon_dsp_sqrtf(st->acc[2] * inv_n);
    const float ff_hf        = phon_dsp_sqrtf(st->acc[3] * inv_n);
    const float ff_hood      = phon_dsp_sqrtf(st->acc[4] * inv_n);
    const float fb_hood      = phon_dsp_sqrtf(st->acc[5] * inv_n);
    const float hood_diff    = phon_dsp_sqrtf(st->acc[6] * inv_n);
    const float hood_pk      = st->acc[7];
    const float ff_talk      = phon_dsp_sqrtf(st->acc[8] * inv_n);
    const float fb_talk      = phon_dsp_sqrtf(st->acc[9] * inv_n);
    const float ff_pwr       = st->acc[8] * inv_n;
    const float fb_pwr       = st->acc[9] * inv_n;
    const float fb_xcorr     = st->acc[10] * inv_n;
    const float fb_abs_xcorr = st->acc[11] * inv_n;
    const float ff_xcorr     = st->acc[12] * inv_n;
    const float ff_abs_xcorr = st->acc[13] * inv_n;
    memset(st->acc, 0, sizeof(st->acc));
    st->talk_pwr         += 0.06f * (fb_pwr       - st->talk_pwr);
    st->talk_xcorr       += 0.06f * (fb_xcorr     - st->talk_xcorr);
    st->talk_abs_xcorr   += 0.06f * (fb_abs_xcorr - st->talk_abs_xcorr);
    st->ff_talk_pwr      += 0.06f * (ff_pwr       - st->ff_talk_pwr);
    st->ff_talk_xcorr    += 0.06f * (ff_xcorr     - st->ff_talk_xcorr);
    st->ff_talk_abs_xcorr += 0.06f * (ff_abs_xcorr - st->ff_talk_abs_xcorr);

    for (uint32_t i = 0u; i < 17u; i++) {
        if (phon_dsp_fabsf(st->bq_st[i][0]) < 1.0e-18f) st->bq_st[i][0] = 0.0f;
        if (phon_dsp_fabsf(st->bq_st[i][1]) < 1.0e-18f) st->bq_st[i][1] = 0.0f;
    }

    st->lf_ff_rms += ((ff_lf > st->lf_ff_rms) ? 0.055f : 0.004f) * (ff_lf - st->lf_ff_rms);
    st->lf_fb_rms += 0.05f * (fb_lf - st->lf_fb_rms);
    st->hf_ff_rms += ((ff_hf > st->hf_ff_rms) ? 0.055f : 0.004f) * (ff_hf - st->hf_ff_rms);

    const float lf_db = 20.0f * phon_dsp_log10f(st->lf_ff_rms + 1.0e-6f);
    if (st->adaptive_mode || st->cfg.quiet_room_mode == PHON_QR_AUTO) {
        const float min_s = (float)st->cfg.quiet_min_fb_pct * 0.01f;
        const float t     = phon_dsp_clampf((lf_db + 68.0f) / 22.0f, 0.0f, 1.0f);
        const float tgt   = min_s + (t * (1.0f - min_s));
        const float alpha = (tgt > st->qr_fb_scale) ? 0.06f : 0.0025f;
        st->qr_fb_scale += alpha * (tgt - st->qr_fb_scale);
    } else {
        st->qr_fb_scale = 1.0f;
    }

    if (st->cfg.wind_mode == PHON_WIND_AUTO) {
        const float sens_w = 0.4f + (1.2f * ((float)st->cfg.wind_sens * 0.01f));
        const float ff_tot = phon_dsp_fmaxf(ff_lf, diff_lf);
        const bool  cond   = ((diff_lf * sens_w) > 0.0022f) &&
                             (diff_lf > (0.28f * ff_lf)) &&
                             (ff_tot > (1.15f * (fb_lf + 0.0005f)));
        const float raw_w  = cond ? phon_dsp_clampf(((diff_lf * sens_w) - 0.0022f) / 0.025f, 0.0f, 1.0f)
                                  : 0.0f;
        st->wind_env += ((raw_w > st->wind_env) ? 0.06f : 0.0057f) * (raw_w - st->wind_env);
        if (!st->wind_active && st->wind_env >= 0.35f) st->wind_active = true;
        if (st->wind_active  && st->wind_env <= 0.12f) st->wind_active = false;
    } else {
        st->wind_active = (st->cfg.wind_mode == PHON_WIND_MANUAL_CUT);
        st->wind_env    = st->wind_active ? 1.0f : 0.0f;
    }

    if (st->cfg.hood_mode == PHON_HOOD_AUTO) {
        const float sens_h = 0.4f + (1.2f * ((float)st->cfg.hood_sens * 0.01f));
        const float inv_ff_hood = (ff_hood > 1.0e-4f) ? (1.0f / (ff_hood + 1.0e-12f)) : 0.0f;
        const float crest       = hood_pk * inv_ff_hood;
        const float dratio      = hood_diff * inv_ff_hood;
        const bool  ff_ex  = (ff_hood > (1.25f * (fb_hood + 0.0005f)));
        const bool  cond   = ff_ex && ((ff_hood * sens_h) > 0.0025f) &&
                             (((crest >= 2.4f) && (dratio >= 0.14f)) || (dratio >= 0.26f));
        const float raw_h  = cond ? phon_dsp_clampf(((ff_hood * sens_h) - 0.0025f) / 0.030f, 0.0f, 1.0f)
                                  : 0.0f;
        st->hood_env += ((raw_h > st->hood_env) ? 0.04f : 0.0034f) * (raw_h - st->hood_env);
        if (!st->hood_active && st->hood_env >= 0.35f) st->hood_active = true;
        if (st->hood_active  && st->hood_env <= 0.12f) st->hood_active = false;
    } else {
        st->hood_active = (st->cfg.hood_mode == PHON_HOOD_ON);
        st->hood_env    = st->hood_active ? 1.0f : 0.0f;
    }

    if (st->cfg.speak_to_chat_en != 0u) {
        const float sn            = (float)st->cfg.speak_sens * 0.01f;
        const float inv_sn        = 1.0f - sn;
        const float fb_thr        = 0.00055f + (0.0095f * inv_sn * inv_sn) + (0.055f * st->media_level);
        const float ratio         = (sn <= 0.5f) ? (1.52f - (1.00f * sn)) : (1.02f - (1.48f * (sn - 0.5f)));
        const bool  ff_ok         = (st->media_level <= 0.03f) || (ff_talk > (0.003f + (0.045f * st->media_level)));
        const float inv_tpwr      = phon_dsp_rcpf_pos(st->talk_pwr + 1.0e-8f);
        const float env_bal       = st->talk_abs_xcorr * inv_tpwr;
        const float signed_coh    = st->talk_xcorr * inv_tpwr;
        const float inv_ffpwr     = phon_dsp_rcpf_pos(st->ff_talk_pwr + 1.0e-8f);
        const float ff_env_bal    = st->ff_talk_abs_xcorr * inv_ffpwr;
        const float ff_signed_coh = st->ff_talk_xcorr * inv_ffpwr;
        const bool  fb_bin_ok     = (env_bal >= 0.42f) && (signed_coh > -0.10f);
        const bool  ff_bin_ok     = (ff_env_bal >= 0.42f) && (ff_signed_coh > -0.10f);
        const bool  voice_like    = fb_bin_ok &&
                                    (fb_talk > (0.25f * fb_lf)) &&
                                    (fb_hood < (1.60f * fb_talk));
        /* Onset strictly gated by !trans_is_on so Transparency speaker->FB coupling
         * can never re-trigger or endlessly hold Speak-to-Chat open. */
        const bool  voiced = !trans_is_on && !st->wind_active && !st->hood_active &&
                             ff_ok && voice_like &&
                             (fb_talk > fb_thr) && (fb_talk > (ratio * ff_talk));
        const float ff_hold_thr   = 0.015f + (0.025f * inv_sn * inv_sn) + (0.045f * st->media_level);
        const bool  binaural_hold = fb_bin_ok && ff_bin_ok;
        /* In Transparency, speaker->FB coupling sits at ~trans_fb_ff_ratio * ff_talk plus
         * media bleed; require sustained wearer bone-conduction occlusion well above both. */
        const bool  voiced_hold   = trans_is_on && !st->wind_active && !st->hood_active &&
                                    binaural_hold && voice_like &&
                                    (ff_talk > ff_hold_thr) &&
                                    (ff_talk > ((st->ff_ambient_floor * 3.5f) + 0.012f)) &&
                                    (fb_talk > ((st->trans_fb_ff_ratio * 1.45f * ff_talk) +
                                                (0.065f * st->media_level) + 0.004f));
        /* Self-calibrating Transparency speaker->FB coupling ratio tracker (EMA toward
         * observed fb_talk/ff_talk in [1.0, 3.0] only during non-speech coupling). */
        if (trans_is_on && !voiced_hold && st->speak_hold_score < 0.50f && ff_talk > 0.003f) {
            const float obs_ratio = phon_dsp_clampf(
                fb_talk * phon_dsp_rcpf_pos(ff_talk + 1.0e-8f), 1.0f, 3.0f);
            st->trans_fb_ff_ratio += 0.015f * (obs_ratio - st->trans_fb_ff_ratio);
        }
        if (!trans_is_on) {
            st->speak_hold_score = 0.0f;
        } else {
            st->speak_hold_score = phon_dsp_clampf(
                st->speak_hold_score + (voiced_hold ? (SUB_DT_S / 0.12f) : -(SUB_DT_S / 0.18f)),
                0.0f, 1.0f);
        }
        if (!st->speak_active) {
            if (!st->ff_floor_ready) {
                st->ff_ambient_floor = ff_talk;
                st->ff_floor_ready   = true;
            } else if (ff_talk < st->ff_ambient_floor) {
                st->ff_ambient_floor += 0.08f * (ff_talk - st->ff_ambient_floor);
            } else if (!voiced) {
                st->ff_ambient_floor += 0.008f * (ff_talk - st->ff_ambient_floor);
            }
        } else if (trans_is_on && !voiced_hold && st->speak_hold_score < 0.75f) {
            const float a = (ff_talk < st->ff_ambient_floor) ? 0.015f : 0.004f;
            st->ff_ambient_floor += a * (ff_talk - st->ff_ambient_floor);
        }
        st->speak_voiced_score = phon_dsp_clampf(
            st->speak_voiced_score + (voiced ? (SUB_DT_S / 0.065f) : -(SUB_DT_S / 0.45f)),
            0.0f, 1.0f);
        if (st->speak_voiced_score >= 0.78f && voiced) {
            st->speak_active     = true;
            st->speak_hold_score = 0.0f;
            st->speak_hold_rem_s = (float)st->cfg.speak_hold_s;
        } else if (st->speak_active) {
            if (voiced || (voiced_hold && st->speak_hold_score >= 0.75f)) {
                st->speak_hold_rem_s = (float)st->cfg.speak_hold_s;
            } else {
                st->speak_hold_rem_s -= SUB_DT_S;
                if (st->speak_hold_rem_s <= 0.0f) {
                    st->speak_hold_rem_s = 0.0f;
                    st->speak_active     = false;
                    st->speak_hold_score = 0.0f;
                }
            }
        }
    } else {
        st->speak_active       = false;
        st->speak_voiced_score = 0.0f;
        st->speak_hold_score   = 0.0f;
        st->speak_hold_rem_s   = 0.0f;
    }
}

void phon_smart_anc_dsp_advance_idle(phon_smart_anc_dsp_t *st, float dt_s,
                                    bool trans_is_on, phon_smart_anc_out_t *out)
{
    if (st == NULL) {
        return;
    }
    if (st->speak_active && dt_s > 0.0f) {
        st->speak_voiced_score = phon_dsp_clampf(
            st->speak_voiced_score - (dt_s / 0.45f), 0.0f, 1.0f);
        st->speak_hold_score = phon_dsp_clampf(
            st->speak_hold_score - (dt_s / 0.18f), 0.0f, 1.0f);
        st->speak_hold_rem_s -= dt_s;
        if (st->speak_hold_rem_s <= 0.0f) {
            st->speak_hold_rem_s = 0.0f;
            st->speak_active     = false;
            st->speak_hold_score = 0.0f;
        }
    }
    phon_smart_anc_compute_out(st, !trans_is_on, trans_is_on, &st->last_out);
    if (out != NULL) {
        *out = st->last_out;
    }
}

void phon_smart_anc_dsp_process_4ch(phon_smart_anc_dsp_t *st,
                                   const int16_t *lff, const int16_t *lfb,
                                   const int16_t *rff, const int16_t *rfb,
                                   size_t frames, bool anc_is_on, bool trans_is_on,
                                   phon_smart_anc_out_t *out)
{
    if (st == NULL) {
        return;
    }
    const float inv_s16 = 1.0f / 32768.0f;
    for (size_t n = 0u; n < frames; n++) {
        const float lf = (lff != NULL) ? ((float)lff[n] * inv_s16) : 0.0f;
        const float rf = (rff != NULL) ? ((float)rff[n] * inv_s16) : 0.0f;
        const float lb = (lfb != NULL) ? ((float)lfb[n] * inv_s16) : 0.0f;
        const float rb = (rfb != NULL) ? ((float)rfb[n] * inv_s16) : 0.0f;
        const float ff_mid  = 0.5f * (lf + rf);
        const float fb_mid  = 0.5f * (lb + rb);
        const float ff_diff = 0.5f * (lf - rf);

        const float y_ff_lf   = run_bq(st->sos[0], st->bq_st[0], ff_mid);
        const float y_fb_lf   = run_bq(st->sos[0], st->bq_st[1], fb_mid);
        const float y_diff_lf = run_bq(st->sos[1], st->bq_st[2], ff_diff);
        const float y_ff_hf   = run_bq(st->sos[3], st->bq_st[4], run_bq(st->sos[2], st->bq_st[3], ff_mid));
        const float y_ff_hood = run_bq(st->sos[5], st->bq_st[7], run_bq(st->sos[4], st->bq_st[5], ff_mid));
        const float y_fb_hood = run_bq(st->sos[5], st->bq_st[8], run_bq(st->sos[4], st->bq_st[6], fb_mid));
        const float d_hood    = y_ff_hood - st->prev_ff_hood_lp;
        st->prev_ff_hood_lp   = y_ff_hood;
        const float y_lff_tk  = run_bq(st->sos[7], st->bq_st[10], run_bq(st->sos[6], st->bq_st[9],  lf));
        const float y_rff_tk  = run_bq(st->sos[7], st->bq_st[12], run_bq(st->sos[6], st->bq_st[11], rf));
        const float y_lfb_tk  = run_bq(st->sos[7], st->bq_st[14], run_bq(st->sos[6], st->bq_st[13], lb));
        const float y_rfb_tk  = run_bq(st->sos[7], st->bq_st[16], run_bq(st->sos[6], st->bq_st[15], rb));

        st->acc[0] += y_ff_lf * y_ff_lf;
        st->acc[1] += y_fb_lf * y_fb_lf;
        st->acc[2] += y_diff_lf * y_diff_lf;
        st->acc[3] += y_ff_hf * y_ff_hf;
        st->acc[4] += y_ff_hood * y_ff_hood;
        st->acc[5] += y_fb_hood * y_fb_hood;
        st->acc[6] += d_hood * d_hood;
        st->acc[7]  = phon_dsp_fmaxf(st->acc[7], phon_dsp_fabsf(y_ff_hood));
        st->acc[8] += 0.5f * ((y_lff_tk * y_lff_tk) + (y_rff_tk * y_rff_tk));
        st->acc[9] += 0.5f * ((y_lfb_tk * y_lfb_tk) + (y_rfb_tk * y_rfb_tk));
        st->acc[10] += y_lfb_tk * y_rfb_tk;
        st->acc[11] += phon_dsp_fabsf(y_lfb_tk * y_rfb_tk);
        st->acc[12] += y_lff_tk * y_rff_tk;
        st->acc[13] += phon_dsp_fabsf(y_lff_tk * y_rff_tk);

        st->sub_cnt++;
        if (st->sub_cnt >= SUB_BLOCK_N) {
            st->sub_cnt = 0u;
            step_sub_block(st, trans_is_on);
        }
        phon_smart_anc_hum_push(&st->hum, ff_mid, &st->cfg, &st->last_out);
    }

    phon_smart_anc_compute_out(st, anc_is_on, trans_is_on, &st->last_out);
    if (out != NULL) {
        *out = st->last_out;
    }
}
