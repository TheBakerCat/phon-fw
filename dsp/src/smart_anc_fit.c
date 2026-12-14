/*
 * Fit / Seal Calibration DSP: 4-Tone LF Probe Synthesizer (55, 95, 155, 245 Hz)
 * & Coherent 4-Tone Goertzel Earcup Seal / Bass Leak Analyzer (46,875 Hz).
 */

#include "phon/dsp/smart_anc_dsp.h"
#include "dsp_math.h"
#include <string.h>

#define PHON_FIT_DECIM 16u

static const double k_fit_freqs_hz[PHON_FIT_NUM_TONES] = { 55.0, 95.0, 155.0, 245.0 };
static const float  k_fit_weights[PHON_FIT_NUM_TONES]  = { 0.50f, 0.35f, 0.12f, 0.03f };

void phon_fit_dsp_init(phon_fit_dsp_t *st)
{
    if (st == NULL) {
        return;
    }
    memset(st, 0, sizeof(*st));
    const double fs_dec = (double)PHON_SMART_ANC_FS_HZ / (double)PHON_FIT_DECIM;
    for (uint32_t k = 0u; k < PHON_FIT_NUM_TONES; k++) {
        double c = 1.0;
        const double w = (2.0 * PHON_DSP_PI_D * k_fit_freqs_hz[k]) / fs_dec;
        phon_dsp_sin_cos(w, NULL, &c);
        st->coeff[k] = (float)(2.0 * c);
    }
    const float w_win = (2.0f * PHON_DSP_PI_F) / (float)PHON_FIT_BLK_DEC_FRAMES;
    st->win_c = 1.0f;
    st->win_s = 0.0f;
    phon_dsp_sin_cosf(w_win, &st->win_ds, &st->win_dc);
    st->win_sum = 0.0f;
}

void phon_fit_dsp_synth_probe_stereo(uint32_t sample_index_start, uint32_t sr_hz,
                                    int16_t *out_stereo_lr, size_t frames)
{
    if (out_stereo_lr == NULL || sr_hz == 0u || frames == 0u) {
        return;
    }
    const uint32_t total_n   = (sr_hz * 9u) / 10u;
    const uint32_t fade_in_n = sr_hz / 40u;          /* 25 ms raised-cosine fade-in */
    const uint32_t fade_out  = (sr_hz * 3u) / 100u;  /* 30 ms raised-cosine fade-out */
    const float    pi_fin    = (fade_in_n > 0u) ? (PHON_DSP_PI_F / (float)fade_in_n) : 0.0f;
    const float    pi_fout   = (fade_out > 0u)  ? (PHON_DSP_PI_F / (float)fade_out)  : 0.0f;
    const float    tone_amp  = 0.0498f * 32767.0f; /* 4 tones sum peak ~ -14 dBFS */
    const float    two_pi_fs = (2.0f * PHON_DSP_PI_F) / (float)sr_hz;
    static const uint32_t k_f[PHON_FIT_NUM_TONES] = { 55u, 95u, 155u, 245u };

    float sk[PHON_FIT_NUM_TONES], ck[PHON_FIT_NUM_TONES], dsk[PHON_FIT_NUM_TONES], dck[PHON_FIT_NUM_TONES];
    for (uint32_t k = 0u; k < PHON_FIT_NUM_TONES; k++) {
        const uint32_t mod = (uint32_t)(((uint64_t)sample_index_start * k_f[k]) % (uint64_t)sr_hz);
        phon_dsp_sin_cosf((float)mod * two_pi_fs, &sk[k], &ck[k]);
        phon_dsp_sin_cosf((float)k_f[k] * two_pi_fs, &dsk[k], &dck[k]);
    }

    for (size_t i = 0u; i < frames; i++) {
        const uint32_t idx = sample_index_start + (uint32_t)i;
        float env = 1.0f;
        if (idx >= total_n) {
            env = 0.0f;
        } else if (fade_in_n > 0u && idx < fade_in_n) {
            float ce = 1.0f;
            phon_dsp_sin_cosf((float)idx * pi_fin, NULL, &ce);
            env = 0.5f * (1.0f - ce);
        } else if (fade_out > 0u && idx > (total_n - fade_out)) {
            float ce = 1.0f;
            phon_dsp_sin_cosf((float)(total_n - idx) * pi_fout, NULL, &ce);
            env = 0.5f * (1.0f - ce);
        }

        float sum = 0.0f;
        for (uint32_t k = 0u; k < PHON_FIT_NUM_TONES; k++) {
            sum += sk[k];
            const float ns = (sk[k] * dck[k]) + (ck[k] * dsk[k]);
            ck[k] = (ck[k] * dck[k]) - (sk[k] * dsk[k]);
            sk[k] = ns;
        }
        const float   val = (env > 0.0f) ? (sum * tone_amp * env) : 0.0f;
        const int32_t iv  = (int32_t)(val + ((val >= 0.0f) ? 0.5f : -0.5f));
        const int16_t s16 = (int16_t)((iv < -32767) ? -32767 : ((iv > 32767) ? 32767 : iv));
        out_stereo_lr[2u * i]        = s16;
        out_stereo_lr[(2u * i) + 1u] = s16;
    }
}

static void block_mags(const phon_fit_dsp_t *st, float out_l[4], float out_r[4])
{
    if (st->win_sum <= 1.0e-3f) {
        memset(out_l, 0, sizeof(float) * 4u);
        memset(out_r, 0, sizeof(float) * 4u);
        return;
    }
    const float scale = 2.0f / st->win_sum;
    for (uint32_t k = 0u; k < PHON_FIT_NUM_TONES; k++) {
        const float c   = st->coeff[k];
        const float ml2 = (st->s1_l[k] * st->s1_l[k]) + (st->s2_l[k] * st->s2_l[k]) -
                          (c * st->s1_l[k] * st->s2_l[k]);
        const float mr2 = (st->s1_r[k] * st->s1_r[k]) + (st->s2_r[k] * st->s2_r[k]) -
                          (c * st->s1_r[k] * st->s2_r[k]);
        out_l[k] = scale * phon_dsp_sqrtf((ml2 > 0.0f) ? ml2 : 0.0f);
        out_r[k] = scale * phon_dsp_sqrtf((mr2 > 0.0f) ? mr2 : 0.0f);
    }
}

void phon_fit_dsp_feed_4ch(phon_fit_dsp_t *st,
                          const int16_t *lff, const int16_t *lfb,
                          const int16_t *rff, const int16_t *rfb,
                          size_t frames)
{
    if (st == NULL || frames == 0u) {
        return;
    }
    const float dec_scale = 1.0f / ((float)PHON_FIT_DECIM * 32768.0f);
    for (size_t n = 0u; n < frames; n++) {
        const int32_t lf = (lff != NULL) ? (int32_t)lff[n] : 0;
        const int32_t rf = (rff != NULL) ? (int32_t)rff[n] : 0;
        st->ff_sq_raw += (uint64_t)(((int64_t)lf * lf) + ((int64_t)rf * rf));

        st->dec_lfb_acc += (lfb != NULL) ? (int32_t)lfb[n] : 0;
        st->dec_rfb_acc += (rfb != NULL) ? (int32_t)rfb[n] : 0;
        st->dec_cnt++;
        if (st->dec_cnt >= PHON_FIT_DECIM) {
            const float lb = (float)st->dec_lfb_acc * dec_scale;
            const float rb = (float)st->dec_rfb_acc * dec_scale;
            st->dec_lfb_acc = 0;
            st->dec_rfb_acc = 0;
            st->dec_cnt     = 0u;
            if (st->blk_done < PHON_FIT_MAX_BLOCKS) {
                const float w  = 0.5f * (1.0f - st->win_c);
                const float nc = (st->win_c * st->win_dc) - (st->win_s * st->win_ds);
                st->win_s = (st->win_s * st->win_dc) + (st->win_c * st->win_ds);
                st->win_c = nc;
                st->win_sum += w;
                st->blk_pos++;
                st->dec_frames++;

                const float lbw = lb * w;
                const float rbw = rb * w;
                for (uint32_t k = 0u; k < PHON_FIT_NUM_TONES; k++) {
                    const float c   = st->coeff[k];
                    const float sl0 = lbw + (c * st->s1_l[k]) - st->s2_l[k];
                    st->s2_l[k]     = st->s1_l[k];
                    st->s1_l[k]     = sl0;

                    const float sr0 = rbw + (c * st->s1_r[k]) - st->s2_r[k];
                    st->s2_r[k]     = st->s1_r[k];
                    st->s1_r[k]     = sr0;
                }
                if (st->blk_pos >= PHON_FIT_BLK_DEC_FRAMES) {
                    float bl[4], br[4];
                    block_mags(st, bl, br);
                    for (uint32_t k = 0u; k < PHON_FIT_NUM_TONES; k++) {
                        st->mag_acc_l[k] += bl[k]; st->mag_acc_r[k] += br[k];
                        if (st->blk_done == 0u || bl[k] < st->blk_min_l[k]) { st->blk_min_l[k] = bl[k]; }
                        if (st->blk_done == 0u || bl[k] > st->blk_max_l[k]) { st->blk_max_l[k] = bl[k]; }
                        if (st->blk_done == 0u || br[k] < st->blk_min_r[k]) { st->blk_min_r[k] = br[k]; }
                        if (st->blk_done == 0u || br[k] > st->blk_max_r[k]) { st->blk_max_r[k] = br[k]; }
                        st->s1_l[k] = st->s2_l[k] = st->s1_r[k] = st->s2_r[k] = 0.0f;
                    }
                    st->win_c = 1.0f; st->win_s = 0.0f; st->win_sum = 0.0f;
                    st->blk_pos = 0u; st->blk_done++;
                }
            }
        }
    }
    st->frame_count += (uint32_t)frames;
}

static void extract_mags(const phon_fit_dsp_t *st, float out_l[4], float out_r[4])
{
    if (st->blk_done >= 4u) {
        const float inv = 1.0f / (float)(st->blk_done - 2u);
        for (uint32_t k = 0u; k < PHON_FIT_NUM_TONES; k++) {
            out_l[k] = (st->mag_acc_l[k] - st->blk_min_l[k] - st->blk_max_l[k]) * inv;
            out_r[k] = (st->mag_acc_r[k] - st->blk_min_r[k] - st->blk_max_r[k]) * inv;
        }
        return;
    }
    if (st->blk_done > 0u) {
        const float inv = 1.0f / (float)st->blk_done;
        for (uint32_t k = 0u; k < PHON_FIT_NUM_TONES; k++) {
            out_l[k] = st->mag_acc_l[k] * inv;
            out_r[k] = st->mag_acc_r[k] * inv;
        }
        return;
    }
    block_mags(st, out_l, out_r);
}

static bool env_is_noisy(const phon_fit_dsp_t *st)
{
    const float rms2 = (float)st->ff_sq_raw /
                       (2.0f * (float)st->frame_count * 32768.0f * 32768.0f);
    const float db   = 10.0f * phon_dsp_log10f(rms2 + 1.0e-12f);
    return db > -32.0f;
}

int phon_fit_dsp_finish_ref(const phon_fit_dsp_t *st, phon_fit_ref_t *out_ref, bool *out_noisy)
{
    if (st == NULL || out_ref == NULL || st->frame_count < 256u) {
        return -22;
    }
    const bool noisy = env_is_noisy(st);
    if (out_noisy != NULL) {
        *out_noisy = noisy;
    }
    extract_mags(st, out_ref->ref_l_mag, out_ref->ref_r_mag);
    out_ref->valid = !noisy;
    return 0;
}

static void eval_ear(const float cur[4], const float ref[4], uint8_t cap_x10,
                     bool comp_en, bool noisy,
                     uint8_t *out_score, int16_t *out_leak_x10, uint8_t *out_comp_x10)
{
    float delta_db = 0.0f;
    for (uint32_t k = 0u; k < PHON_FIT_NUM_TONES; k++) {
        const float ratio = (cur[k] + 1.0e-6f) / (ref[k] + 1.0e-6f);
        float t_db = 20.0f * phon_dsp_log10f(ratio);
        if (t_db > 0.3f) { t_db = 0.3f; }
        delta_db += k_fit_weights[k] * t_db;
    }
    if (delta_db < -24.0f) delta_db = -24.0f;
    if (delta_db >  12.0f) delta_db =  12.0f;
    *out_leak_x10 = (int16_t)(delta_db * 10.0f + ((delta_db >= 0.0f) ? 0.5f : -0.5f));

    const float sc = ((delta_db + 11.5f) / 11.0f) * 100.0f;
    *out_score = (uint8_t)((sc <= 0.0f) ? 0 : ((sc >= 100.0f) ? 100 : (int)(sc + 0.5f)));

    uint8_t comp = 0u;
    if (comp_en && !noisy && delta_db < -0.6f) {
        const float boost_x10 = (-delta_db) * 7.5f;
        const int   bi        = (int)(boost_x10 + 0.5f);
        comp = (uint8_t)((bi <= 0) ? 0 : ((bi >= (int)cap_x10) ? cap_x10 : (uint8_t)bi));
    }
    *out_comp_x10 = comp;
}

int phon_fit_dsp_evaluate(const phon_fit_dsp_t *st, const phon_fit_ref_t *ref,
                         uint8_t max_boost_db_x10, bool comp_enabled,
                         phon_fit_eval_t *out_eval)
{
    if (st == NULL || ref == NULL || !ref->valid || out_eval == NULL || st->frame_count < 256u) {
        return -22;
    }
    float cur_l[PHON_FIT_NUM_TONES], cur_r[PHON_FIT_NUM_TONES];
    extract_mags(st, cur_l, cur_r);
    const bool noisy = env_is_noisy(st);
    const uint8_t cap_x10 = (max_boost_db_x10 > 80u) ? 80u : max_boost_db_x10;

    memset(out_eval, 0, sizeof(*out_eval));
    out_eval->noisy_env = noisy;
    eval_ear(cur_l, ref->ref_l_mag, cap_x10, comp_enabled, noisy,
             &out_eval->seal_score_l_pct, &out_eval->leak_l_db_x10, &out_eval->comp_l_db_x10);
    eval_ear(cur_r, ref->ref_r_mag, cap_x10, comp_enabled, noisy,
             &out_eval->seal_score_r_pct, &out_eval->leak_r_db_x10, &out_eval->comp_r_db_x10);
    return 0;
}
