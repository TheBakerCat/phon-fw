#ifndef PHON_DSP_PEQ_PRIV_H
#define PHON_DSP_PEQ_PRIV_H

#include "phon/dsp/peq_engine.h"

#define PHON_PEQ_ERR_ARG (-22)

typedef struct {
    float coeff[5];
    float state[2];
} phon_df2t_sec_t;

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
    float          state2_l[PHON_PEQ_MAX_BANDS][2];
    float          state2_r[PHON_PEQ_MAX_BANDS][2];

    float          stage1_sos_l[PHON_DRIVER_COMP_BANDS][5];
    float          stage1_sos_r[PHON_DRIVER_COMP_BANDS][5];
    float          state1_l[PHON_DRIVER_COMP_BANDS][2];
    float          state1_r[PHON_DRIVER_COMP_BANDS][2];

    bool           has_streamed;
    uint32_t       xfade_pos;
    uint32_t       xfade_total;
    bool           prev_comp_en;
    float          prev_preamp_l_lin;
    float          prev_preamp_r_lin;
    phon_df2t_sec_t prev_s1_l[PHON_DRIVER_COMP_BANDS];
    phon_df2t_sec_t prev_s1_r[PHON_DRIVER_COMP_BANDS];
    phon_df2t_sec_t prev_s2_l[PHON_PEQ_MAX_BANDS];
    phon_df2t_sec_t prev_s2_r[PHON_PEQ_MAX_BANDS];
} phon_peq_engine_state_t;

extern phon_peq_engine_state_t g_phon_peq;

void phon_peq_ensure_init(void);

#endif /* PHON_DSP_PEQ_PRIV_H */
