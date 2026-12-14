/*
 * Dynamic Hum Eliminator: Decimate-by-8 -> 5859.375 Hz, 256-pt Hann Radix-2 FFT,
 * Parabolic Bin Interpolation (40..600 Hz), Prominence & Slew-Limited Tracker.
 */

#include "smart_anc_priv.h"
#include "dsp_math.h"
#include <string.h>

#define HUM_FFT_N     256u
#define HUM_DECIM     8u
#define HUM_FS_DEC_F  ((float)PHON_SMART_ANC_FS_HZ / (float)HUM_DECIM)
#define HUM_DF_HZ_F   (HUM_FS_DEC_F / (float)HUM_FFT_N)

static void fft_radix2_256(float *re, float *im)
{
    uint32_t j = 0u;
    for (uint32_t i = 0u; i < HUM_FFT_N; i++) {
        if (i < j) {
            float tr = re[i], ti = im[i];
            re[i] = re[j]; im[i] = im[j];
            re[j] = tr;    im[j] = ti;
        }
        uint32_t bit = HUM_FFT_N >> 1;
        while (bit != 0u && (j & bit) != 0u) {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
    }

    for (uint32_t len = 2u; len <= HUM_FFT_N; len <<= 1) {
        const uint32_t half = len >> 1;
        float w_step_r = 1.0f, w_step_i = 0.0f;
        phon_dsp_sin_cosf((-2.0f * PHON_DSP_PI_F) / (float)len, &w_step_i, &w_step_r);
        for (uint32_t start = 0u; start < HUM_FFT_N; start += len) {
            float wr = 1.0f, wi = 0.0f;
            for (uint32_t k = 0u; k < half; k++) {
                const uint32_t i0 = start + k;
                const uint32_t i1 = i0 + half;
                const float tr = (wr * re[i1]) - (wi * im[i1]);
                const float ti = (wr * im[i1]) + (wi * re[i1]);
                re[i1] = re[i0] - tr;
                im[i1] = im[i0] - ti;
                re[i0] += tr;
                im[i0] += ti;
                const float nwr = (wr * w_step_r) - (wi * w_step_i);
                wi = (wr * w_step_i) + (wi * w_step_r);
                wr = nwr;
            }
        }
    }
}

static float local_median_mag(const float *mag, uint32_t peak_k)
{
    float vals[12];
    uint32_t n = 0u;
    const uint32_t lo = (peak_k > 6u) ? (peak_k - 6u) : 1u;
    const uint32_t hi = ((peak_k + 6u) < 32u) ? (peak_k + 6u) : 32u;
    for (uint32_t k = lo; k <= hi; k++) {
        if (k + 1u >= peak_k && k <= peak_k + 1u) {
            continue;
        }
        vals[n++] = mag[k];
    }
    if (n == 0u) {
        return 0.0f;
    }
    for (uint32_t i = 1u; i < n; i++) {
        const float v = vals[i];
        uint32_t p = i;
        while (p > 0u && vals[p - 1u] > v) {
            vals[p] = vals[p - 1u];
            p--;
        }
        vals[p] = v;
    }
    return vals[n / 2u];
}

static void run_hum_analysis(phon_smart_anc_hum_t *hum, const phon_smart_anc_cfg_t *cfg)
{
    float re[HUM_FFT_N];
    float im[HUM_FFT_N];
    float mean = 0.0f;
    for (uint32_t i = 0u; i < HUM_FFT_N; i++) {
        const float s = hum->ring[(hum->ring_pos + i) & (HUM_FFT_N - 1u)];
        re[i] = s;
        im[i] = 0.0f;
        mean += s;
    }
    mean /= (float)HUM_FFT_N;

    float w_c = 1.0f, w_s = 0.0f, d_c = 1.0f, d_s = 0.0f;
    phon_dsp_sin_cosf((2.0f * PHON_DSP_PI_F) / (float)HUM_FFT_N, &d_s, &d_c);
    for (uint32_t i = 0u; i < HUM_FFT_N; i++) {
        const float hann = 0.5f * (1.0f - w_c);
        re[i] = (re[i] - mean) * hann;
        const float nc = (w_c * d_c) - (w_s * d_s);
        w_s = (w_c * d_s) + (w_s * d_c);
        w_c = nc;
    }

    fft_radix2_256(re, im);

    float mag[34];
    for (uint32_t k = 0u; k < 34u; k++) {
        mag[k] = phon_dsp_sqrtf((re[k] * re[k]) + (im[k] * im[k]));
    }

    uint32_t peak_k = 2u;
    for (uint32_t k = 3u; k <= 26u; k++) {
        if (mag[k] > mag[peak_k]) {
            peak_k = k;
        }
    }

    const float l_m1 = phon_dsp_log10f(mag[peak_k - 1u] + 1.0e-12f);
    const float l_0  = phon_dsp_log10f(mag[peak_k]      + 1.0e-12f);
    const float l_p1 = phon_dsp_log10f(mag[peak_k + 1u] + 1.0e-12f);
    const float den      = l_m1 - (2.0f * l_0) + l_p1;
    float delta = (den < -1.0e-6f)
                ? ((0.5f * (l_p1 - l_m1)) / (phon_dsp_fabsf(den) + 1.0e-12f))
                : 0.0f;
    if (delta < -0.5f) delta = -0.5f;
    if (delta >  0.5f) delta =  0.5f;

    const float freq_hz = ((float)peak_k + delta) * HUM_DF_HZ_F;
    const float med_mag = local_median_mag(mag, peak_k);
    const float prom_db = 20.0f * phon_dsp_log10f((mag[peak_k] + 1.0e-12f) /
                                                 (med_mag + 1.0e-12f));
    const bool valid_peak = (mag[peak_k] > 0.02f) && (prom_db >= 10.0f) &&
                            (freq_hz >= 40.0f) && (freq_hz <= 600.0f);

    if (valid_peak) {
        if (!hum->active) {
            if (hum->lock_streak == 0u || phon_dsp_fabsf(freq_hz - hum->cand_freq_hz) <= 25.0f) {
                hum->cand_freq_hz = freq_hz;
                hum->lock_streak++;
            } else {
                hum->cand_freq_hz = freq_hz;
                hum->lock_streak  = 1u;
            }
            if (hum->lock_streak >= 3u) {
                hum->active       = true;
                hum->lock_freq_hz = freq_hz;
                hum->miss_streak  = 0u;
            }
        } else {
            const float diff = freq_hz - hum->lock_freq_hz;
            if (phon_dsp_fabsf(diff) > 50.0f) {
                hum->miss_streak++;
                if (hum->miss_streak >= 3u) {
                    hum->active      = false;
                    hum->lock_streak = 0u;
                    hum->boost_db    = 0.0f;
                    hum->prom_db_x10 = 0u;
                }
                return;
            }
            hum->miss_streak = 0u;
            const float step = phon_dsp_clampf(diff, -8.0f, 8.0f);
            hum->lock_freq_hz = phon_dsp_clampf(hum->lock_freq_hz + step, 40.0f, 600.0f);
        }
        if (hum->active) {
            const float max_b = phon_dsp_clampf((float)cfg->hum_max_boost_db_x10 * 0.1f, 1.0f, 6.0f);
            const float target_b = phon_dsp_clampf((prom_db - 8.0f) * 0.30f, 1.0f, max_b);
            hum->boost_db = (hum->boost_db <= 0.1f) ? target_b
                                                    : ((0.6f * hum->boost_db) + (0.4f * target_b));
            hum->prom_db_x10 = (uint8_t)phon_dsp_clampf(prom_db * 10.0f, 0.0f, 255.0f);
        }
    } else {
        hum->lock_streak = 0u;
        if (hum->active) {
            hum->miss_streak++;
            if (hum->miss_streak >= 3u) {
                hum->active       = false;
                hum->lock_freq_hz = 0.0f;
                hum->boost_db     = 0.0f;
                hum->prom_db_x10  = 0u;
            }
        }
    }
}

void phon_smart_anc_hum_reset(phon_smart_anc_hum_t *hum)
{
    if (hum != NULL) {
        memset(hum, 0, sizeof(*hum));
    }
}

void phon_smart_anc_hum_push(phon_smart_anc_hum_t *hum, float ff_mid,
                            const phon_smart_anc_cfg_t *cfg, phon_smart_anc_out_t *out)
{
    if (cfg->hum_en == 0u) {
        if (hum->active || hum->lock_streak != 0u) {
            phon_smart_anc_hum_reset(hum);
        }
        out->hum_active            = false;
        out->hum_freq_hz           = 0u;
        out->hum_prominence_db_x10 = 0u;
        out->hum_boost_db          = 0.0f;
        out->hum_q                 = phon_dsp_clampf((float)cfg->hum_q_x10 * 0.1f, 2.0f, 10.0f);
        return;
    }

    hum->dec_acc += ff_mid;
    hum->dec_cnt++;
    if (hum->dec_cnt >= HUM_DECIM) {
        hum->ring[hum->ring_pos] = hum->dec_acc * (1.0f / (float)HUM_DECIM);
        hum->ring_pos = (uint16_t)((hum->ring_pos + 1u) & (HUM_FFT_N - 1u));
        hum->dec_acc  = 0.0f;
        hum->dec_cnt  = 0u;
        hum->dec_total++;
        hum->dec_since_fft++;

        const uint16_t iv_ms = (cfg->hum_interval_ms < 40u) ? 40u
                             : ((cfg->hum_interval_ms > 2000u) ? 2000u : cfg->hum_interval_ms);
        uint32_t iv_dec = ((uint32_t)iv_ms * 5859u) / 1000u;
        if (iv_dec < 64u) {
            iv_dec = 64u;
        }
        if (hum->dec_total >= HUM_FFT_N && hum->dec_since_fft >= iv_dec) {
            hum->dec_since_fft = 0u;
            run_hum_analysis(hum, cfg);
        }
    }

    out->hum_active            = hum->active;
    out->hum_freq_hz           = hum->active ? (uint16_t)(hum->lock_freq_hz + 0.5f) : 0u;
    out->hum_prominence_db_x10 = hum->active ? hum->prom_db_x10 : 0u;
    out->hum_boost_db          = hum->active ? hum->boost_db : 0.0f;
    out->hum_q                 = phon_dsp_clampf((float)cfg->hum_q_x10 * 0.1f, 2.0f, 10.0f);
}
