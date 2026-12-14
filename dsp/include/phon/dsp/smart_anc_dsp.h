#ifndef PHON_DSP_SMART_ANC_DSP_H
#define PHON_DSP_SMART_ANC_DSP_H

/*
 * Smart ANC v2 & Earcup Fit/Seal Calibration Pure-C11 DSP Engine
 *
 * Fixed sample rate: 46,875 Hz (BR50 4-ch ANC CIC8 DMA output).
 * Compact POD state (<= 3 KB) with zero hardware or <math.h> dependencies.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_SMART_ANC_FS_HZ    46875u
#define PHON_FIT_NUM_TONES      4u
#define PHON_FIT_BLK_DEC_FRAMES 256u
#define PHON_FIT_MAX_BLOCKS     7u
#define PHON_FIT_WIN_DEC_FRAMES (PHON_FIT_BLK_DEC_FRAMES * PHON_FIT_MAX_BLOCKS)

enum {
    PHON_QR_MANUAL_GEEK = 0,
    PHON_QR_DEEP        = 1,
    PHON_QR_BALANCED    = 2,
    PHON_QR_QUIET_ROOM  = 3,
    PHON_QR_AUTO        = 4
};

enum {
    PHON_WIND_OFF        = 0,
    PHON_WIND_AUTO       = 1,
    PHON_WIND_MANUAL_CUT = 2
};

enum {
    PHON_HOOD_OFF  = 0,
    PHON_HOOD_AUTO = 1,
    PHON_HOOD_ON   = 2
};

enum {
    PHON_TRANS_NATURAL     = 0,
    PHON_TRANS_VOICE_BOOST = 1,
    PHON_TRANS_CUSTOM_GAIN = 2
};

typedef struct {
    uint8_t  quiet_room_mode;      /* 0=MANUAL_GEEK..4=AUTO */
    uint16_t manual_ff_q14;        /* 0..16384 */
    uint16_t manual_fb_q14;        /* 0..16384 */
    uint8_t  quiet_min_fb_pct;     /* 10..100 */
    uint8_t  wind_mode;            /* 0=OFF, 1=AUTO, 2=MANUAL_CUT */
    uint8_t  wind_sens;            /* 0..100 */
    uint8_t  hood_mode;            /* 0=OFF, 1=AUTO, 2=ON */
    uint8_t  hood_sens;            /* 0..100 */
    uint8_t  anti_shock_en;        /* 0..1 */
    uint8_t  anti_shock_sens;      /* 0..100 */
    uint8_t  hum_en;               /* 0..1 */
    uint16_t hum_interval_ms;      /* 40..2000 */
    uint8_t  hum_max_boost_db_x10; /* 10..60 */
    uint8_t  hum_q_x10;            /* 20..100 */
    uint8_t  trans_profile;        /* 0=NATURAL, 1=VOICE_BOOST, 2=CUSTOM_GAIN */
    uint16_t trans_gain_q14;       /* 0..24576 */
    uint8_t  speak_to_chat_en;     /* 0..1 */
    uint8_t  speak_sens;           /* 0..100 */
    uint8_t  speak_hold_s;         /* 2..20 */
    uint8_t  speak_duck_pct;       /* 0..90 */
} phon_smart_anc_cfg_t;

typedef struct {
    uint16_t eff_lff_q14;
    uint16_t eff_rff_q14;
    uint16_t eff_lfb_q14;
    uint16_t eff_rfb_q14;
    int8_t   ambient_lf_db;        /* -90..0 */
    int8_t   ambient_hf_db;        /* -90..0 */
    uint8_t  wind_level_pct;       /* 0..100 */
    uint8_t  hood_level_pct;       /* 0..100 */
    uint16_t hum_freq_hz;          /* 0 or 40..600 */
    uint8_t  hum_prominence_db_x10;
    bool     hum_active;
    bool     quiet_room_active;
    bool     wind_mitigating;
    bool     hood_mitigating;
    bool     speak_active;
    float    hum_boost_db;         /* Overlay gain for FB[5] */
    float    hum_q;                /* Overlay Q for FB[5] */
    float    hood_cut_db;          /* Overlay HF cut (<= 0 dB) for FF[0] */
} phon_smart_anc_out_t;

typedef struct {
    float    ring[256];
    float    dec_acc;
    float    lock_freq_hz;
    float    cand_freq_hz;
    float    boost_db;
    uint32_t dec_total;
    uint16_t ring_pos;
    uint16_t dec_since_fft;
    uint8_t  dec_cnt;
    uint8_t  lock_streak;
    uint8_t  miss_streak;
    uint8_t  prom_db_x10;
    bool     active;
} phon_smart_anc_hum_t;

typedef struct {
    phon_smart_anc_cfg_t cfg;
    float               sos[8][5];
    float               bq_st[17][2];
    float               lf_ff_rms;
    float               lf_fb_rms;
    float               hf_ff_rms;
    float               qr_fb_scale;
    float               wind_env;
    float               hood_env;
    float               speak_voiced_score;
    float               speak_hold_score;
    float               speak_hold_rem_s;
    float               trans_fb_ff_ratio;
    float               media_level;
    float               talk_xcorr;
    float               talk_abs_xcorr;
    float               talk_pwr;
    float               ff_talk_xcorr;
    float               ff_talk_abs_xcorr;
    float               ff_talk_pwr;
    float               ff_ambient_floor;
    float               prev_ff_hood_lp;
    float               acc[14];
    uint32_t            sub_cnt;
    bool                ff_floor_ready;
    bool                adaptive_mode;
    bool                wind_active;
    bool                hood_active;
    bool                speak_active;
    phon_smart_anc_out_t last_out;
    phon_smart_anc_hum_t hum;
} phon_smart_anc_dsp_t;

typedef struct {
    float    s1_l[PHON_FIT_NUM_TONES];
    float    s2_l[PHON_FIT_NUM_TONES];
    float    s1_r[PHON_FIT_NUM_TONES];
    float    s2_r[PHON_FIT_NUM_TONES];
    float    coeff[PHON_FIT_NUM_TONES];
    float    mag_acc_l[PHON_FIT_NUM_TONES];
    float    mag_acc_r[PHON_FIT_NUM_TONES];
    float    blk_min_l[PHON_FIT_NUM_TONES];
    float    blk_max_l[PHON_FIT_NUM_TONES];
    float    blk_min_r[PHON_FIT_NUM_TONES];
    float    blk_max_r[PHON_FIT_NUM_TONES];
    float    win_c;
    float    win_s;
    float    win_dc;
    float    win_ds;
    float    win_sum;
    uint64_t ff_sq_raw;
    int32_t  dec_lfb_acc;
    int32_t  dec_rfb_acc;
    uint16_t blk_pos;
    uint8_t  blk_done;
    uint8_t  dec_cnt;
    uint32_t dec_frames;
    uint32_t frame_count;
} phon_fit_dsp_t;

typedef struct {
    bool  valid;
    float ref_l_mag[PHON_FIT_NUM_TONES];
    float ref_r_mag[PHON_FIT_NUM_TONES];
} phon_fit_ref_t;

typedef struct {
    uint8_t seal_score_l_pct;
    uint8_t seal_score_r_pct;
    int16_t leak_l_db_x10;
    int16_t leak_r_db_x10;
    bool    noisy_env;
    uint8_t comp_l_db_x10;
    uint8_t comp_r_db_x10;
} phon_fit_eval_t;

void phon_smart_anc_dsp_cfg_defaults(phon_smart_anc_cfg_t *cfg);
void phon_smart_anc_dsp_init(phon_smart_anc_dsp_t *st, const phon_smart_anc_cfg_t *cfg);
void phon_smart_anc_dsp_set_cfg(phon_smart_anc_dsp_t *st, const phon_smart_anc_cfg_t *cfg);
void phon_smart_anc_dsp_set_adaptive_mode(phon_smart_anc_dsp_t *st, bool adaptive_mode);
void phon_smart_anc_dsp_set_media_level(phon_smart_anc_dsp_t *st, uint16_t level_q15);
void phon_smart_anc_dsp_process_4ch(phon_smart_anc_dsp_t *st,
                                   const int16_t *lff, const int16_t *lfb,
                                   const int16_t *rff, const int16_t *rfb,
                                   size_t frames, bool anc_is_on, bool trans_is_on,
                                   phon_smart_anc_out_t *out);
void phon_smart_anc_dsp_advance_idle(phon_smart_anc_dsp_t *st, float dt_s,
                                    bool trans_is_on, phon_smart_anc_out_t *out);

void phon_fit_dsp_init(phon_fit_dsp_t *st);
void phon_fit_dsp_synth_probe_stereo(uint32_t sample_index_start, uint32_t sr_hz,
                                    int16_t *out_stereo_lr, size_t frames);
void phon_fit_dsp_feed_4ch(phon_fit_dsp_t *st,
                          const int16_t *lff, const int16_t *lfb,
                          const int16_t *rff, const int16_t *rfb,
                          size_t frames);
int phon_fit_dsp_finish_ref(const phon_fit_dsp_t *st, phon_fit_ref_t *out_ref, bool *out_noisy);
int phon_fit_dsp_evaluate(const phon_fit_dsp_t *st, const phon_fit_ref_t *ref,
                         uint8_t max_boost_db_x10, bool comp_enabled,
                         phon_fit_eval_t *out_eval);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_SMART_ANC_DSP_H */
