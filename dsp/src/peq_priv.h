#ifndef S40_DSP_PEQ_PRIV_H
#define S40_DSP_PEQ_PRIV_H

#include "s40/dsp/peq_engine.h"

#define S40_PEQ_ERR_ARG (-22)

typedef struct {
    float coeff[5];
    float state[2];
} s40_df2t_sec_t;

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
    float          state2_l[S40_PEQ_MAX_BANDS][2];
    float          state2_r[S40_PEQ_MAX_BANDS][2];

    float          stage1_sos_l[S40_DRIVER_COMP_BANDS][5];
    float          stage1_sos_r[S40_DRIVER_COMP_BANDS][5];
    float          state1_l[S40_DRIVER_COMP_BANDS][2];
    float          state1_r[S40_DRIVER_COMP_BANDS][2];

    bool           has_streamed;
    uint32_t       xfade_pos;
    uint32_t       xfade_total;
    bool           prev_comp_en;
    float          prev_preamp_l_lin;
    float          prev_preamp_r_lin;
    s40_df2t_sec_t prev_s1_l[S40_DRIVER_COMP_BANDS];
    s40_df2t_sec_t prev_s1_r[S40_DRIVER_COMP_BANDS];
    s40_df2t_sec_t prev_s2_l[S40_PEQ_MAX_BANDS];
    s40_df2t_sec_t prev_s2_r[S40_PEQ_MAX_BANDS];
} s40_peq_engine_state_t;

extern s40_peq_engine_state_t g_s40_peq;

void s40_peq_ensure_init(void);

#endif /* S40_DSP_PEQ_PRIV_H */
