/*
 * Bit-Accurate JL_EQ Factored SOS Reference DF2T Processor & 64-Frame Crossfade
 */

#include "peq_priv.h"
#include "dsp_math.h"

static inline float flush_subnormal_f32(float x)
{
    uint32_t bits = 0u;
    memcpy(&bits, &x, sizeof(bits));
    const uint32_t abs_b = bits & 0x7FFFFFFFu;
    return (abs_b <= 0x1F800000u || abs_b >= 0x7F800000u) ? 0.0f : x;
}

static inline float exec_sos_df2t(const float c[5], float st[2], float x)
{
    if (c[0] == 1.0f && c[1] == 0.0f && c[2] == 0.0f && c[3] == 0.0f && c[4] == 0.0f &&
        st[0] == 0.0f && st[1] == 0.0f) {
        return x;
    }
    const float u = c[0] * x;
    const float y = u + st[0];
    st[0] = (c[4] * u) + (c[3] * y) + st[1];
    st[1] = (c[2] * u) + (c[1] * y);
    return y;
}

static float run_old_chain(bool comp_en, float preamp_lin,
                           phon_df2t_sec_t *s1, phon_df2t_sec_t *s2, float x)
{
    float s = flush_subnormal_f32(x) * preamp_lin;
    if (comp_en) {
        for (uint32_t i = 0u; i < PHON_DRIVER_COMP_BANDS; i++) {
            s = exec_sos_df2t(s1[i].coeff, s1[i].state, s);
        }
    }
    for (uint32_t b = 0u; b < PHON_PEQ_MAX_BANDS; b++) {
        s = exec_sos_df2t(s2[b].coeff, s2[b].state, s);
    }
    return s;
}

static float run_active_chain(float preamp_lin,
                              const float s1_sos[PHON_DRIVER_COMP_BANDS][5],
                              float s1_st[PHON_DRIVER_COMP_BANDS][2],
                              const float s2_sos[PHON_PEQ_MAX_BANDS][5],
                              float s2_st[PHON_PEQ_MAX_BANDS][2],
                              float x)
{
    float s = flush_subnormal_f32(x) * preamp_lin;
    if (g_phon_peq.driver_comp_enabled || g_phon_peq.fit_comp_enabled) {
        for (uint32_t i = 0u; i < PHON_DRIVER_COMP_BANDS; i++) {
            s = exec_sos_df2t(s1_sos[i], s1_st[i], s);
        }
    }
    for (uint32_t b = 0u; b < PHON_PEQ_MAX_BANDS; b++) {
        s = exec_sos_df2t(s2_sos[b], s2_st[b], s);
    }
    return s;
}

int phon_peq_process_reference_f32(float *pcm_l, float *pcm_r, uint32_t frames)
{
    phon_peq_ensure_init();
    if (frames == 0u) return 0;
    if (pcm_l == NULL && pcm_r == NULL) return PHON_PEQ_ERR_ARG;

    const float pre_l = phon_dsp_db2mag(g_phon_peq.preamp_l_db);
    const float pre_r = phon_dsp_db2mag(g_phon_peq.preamp_r_db);

    for (uint32_t n = 0u; n < frames; n++) {
        const bool xfade = (g_phon_peq.xfade_pos < g_phon_peq.xfade_total);
        float w_new = 1.0f;
        if (xfade) {
            float c = 1.0f;
            phon_dsp_sin_cosf(PHON_DSP_PI_F * ((float)(g_phon_peq.xfade_pos + 1u) /
                             (float)g_phon_peq.xfade_total), NULL, &c);
            w_new = 0.5f - (0.5f * c);
        }

        if (pcm_l != NULL) {
            const float xl = pcm_l[n];
            float yl = run_active_chain(pre_l, g_phon_peq.stage1_sos_l, g_phon_peq.state1_l,
                                        g_phon_peq.slots_l, g_phon_peq.state2_l, xl);
            if (xfade) {
                const float old_l = run_old_chain(g_phon_peq.prev_comp_en,
                                                  g_phon_peq.prev_preamp_l_lin,
                                                  g_phon_peq.prev_s1_l,
                                                  g_phon_peq.prev_s2_l, xl);
                yl = ((1.0f - w_new) * old_l) + (w_new * yl);
            }
            pcm_l[n] = yl;
        }

        if (pcm_r != NULL) {
            const float xr = pcm_r[n];
            float yr = run_active_chain(pre_r, g_phon_peq.stage1_sos_r, g_phon_peq.state1_r,
                                        g_phon_peq.slots_r, g_phon_peq.state2_r, xr);
            if (xfade) {
                const float old_r = run_old_chain(g_phon_peq.prev_comp_en,
                                                  g_phon_peq.prev_preamp_r_lin,
                                                  g_phon_peq.prev_s1_r,
                                                  g_phon_peq.prev_s2_r, xr);
                yr = ((1.0f - w_new) * old_r) + (w_new * yr);
            }
            pcm_r[n] = yr;
        }

        if (xfade) g_phon_peq.xfade_pos++;
    }

    g_phon_peq.has_streamed = true;
    return 0;
}
