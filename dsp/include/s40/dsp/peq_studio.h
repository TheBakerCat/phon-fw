#ifndef S40_DSP_PEQ_STUDIO_H
#define S40_DSP_PEQ_STUDIO_H

/*
 * Shared 64-Band Multi-Layer PEQ Studio (Pure C11, Zero Hardware Dependencies)
 *
 * Features:
 *   - Unified 64-biquad pool shared across 3 layers:
 *       Layer 0 (BASE)   : Stock 10-band S40 driver curve (disableable / replaceable)
 *       Layer 1 (USER)   : User parametric EQ points
 *       Layer 2 (AUTOEQ) : AutoEQ / headphone target FR emulation overlay
 *   - All 8 RBJ filter types (PEAKING .. ALLPASS) + stock slope-shelf support
 *   - Fast Auto-Preamp over a logarithmic frequency grid + band center frequencies
 *   - Non-destructive Global Bypass and Solo Band audition (Bandpass / Isolate)
 *   - RAM-first working/saved snapshot model for instant live edit & Cancel/Revert
 */

#include "s40/dsp/peq_engine.h"

#ifdef __cplusplus
extern "C" {
#endif

#define S40_PEQ_STUDIO_ERR_ARG    (-22)
#define S40_PEQ_STUDIO_ERR_NOSPC  (-28)
#define S40_PEQ_STUDIO_ERR_STATE  (-2)

#define S40_PEQ_NODE_FLAG_NONE        0x00u
#define S40_PEQ_NODE_FLAG_SLOPE_SHELF 0x01u /* Low-shelf q field stores RBJ slope S */
#define S40_PEQ_NODE_FLAG_EMULATION   0x02u /* AutoEQ slot tagged as Headphone Emulation */

typedef enum {
    S40_PEQ_LAYER_BASE   = 0,
    S40_PEQ_LAYER_USER   = 1,
    S40_PEQ_LAYER_AUTOEQ = 2,
    S40_PEQ_LAYER_COUNT  = 3
} s40_peq_layer_t;

typedef enum {
    S40_PEQ_SOLO_OFF      = 0,
    S40_PEQ_SOLO_BANDPASS = 1, /* Pro-Q style bandpass listen at band f0 / Q */
    S40_PEQ_SOLO_ISOLATE  = 2  /* Run only the selected band filter in isolation */
} s40_peq_solo_mode_t;

typedef struct {
    uint8_t        used;
    uint8_t        layer;        /* s40_peq_layer_t */
    uint8_t        channel_mask; /* S40_PEQ_CH_LEFT | RIGHT | BOTH */
    uint8_t        flags;        /* S40_PEQ_NODE_FLAG_* */
    s40_peq_band_t band;
} s40_peq_studio_node_t;

typedef struct {
    s40_peq_studio_node_t nodes[S40_PEQ_MAX_BANDS];
    uint8_t               layer_enabled[S40_PEQ_LAYER_COUNT];
    uint8_t               auto_preamp_enabled;
    float                 layer_gain_db[S40_PEQ_LAYER_COUNT];
    float                 manual_preamp_l_db;
    float                 manual_preamp_r_db;
    float                 auto_preamp_headroom_db;
} s40_peq_studio_snapshot_t;

typedef struct {
    s40_peq_studio_snapshot_t working;
    s40_peq_studio_snapshot_t saved;
    bool                      global_bypass;
    uint8_t                   solo_mode; /* s40_peq_solo_mode_t */
    uint8_t                   solo_slot;
    bool                      dirty;
} s40_peq_studio_t;

/* Lifecycle & RAM-first working/saved management */
void s40_peq_studio_init(s40_peq_studio_t *st);
int  s40_peq_studio_restore_stock_base(s40_peq_studio_t *st);
void s40_peq_studio_commit_save(s40_peq_studio_t *st);
void s40_peq_studio_revert(s40_peq_studio_t *st);
bool s40_peq_studio_is_dirty(const s40_peq_studio_t *st);
int  s40_peq_studio_load_saved(s40_peq_studio_t *st,
                               const s40_peq_studio_snapshot_t *snap);
int  s40_peq_studio_export_saved(const s40_peq_studio_t *st,
                                 s40_peq_studio_snapshot_t *out_snap);

/* Layer & node pool editing (mutates RAM working state only) */
int  s40_peq_studio_set_layer_enabled(s40_peq_studio_t *st,
                                      s40_peq_layer_t layer,
                                      bool enabled);
bool s40_peq_studio_get_layer_enabled(const s40_peq_studio_t *st,
                                      s40_peq_layer_t layer);
int  s40_peq_studio_set_layer_gain(s40_peq_studio_t *st,
                                   s40_peq_layer_t layer,
                                   float gain_db);
float s40_peq_studio_get_layer_gain(const s40_peq_studio_t *st,
                                    s40_peq_layer_t layer);
int  s40_peq_studio_clear_layer(s40_peq_studio_t *st, s40_peq_layer_t layer);

int  s40_peq_studio_set_node(s40_peq_studio_t *st,
                             uint8_t slot_idx,
                             s40_peq_layer_t layer,
                             uint8_t channel_mask,
                             uint8_t flags,
                             const s40_peq_band_t *band);
int  s40_peq_studio_add_node(s40_peq_studio_t *st,
                             s40_peq_layer_t layer,
                             uint8_t channel_mask,
                             const s40_peq_band_t *band,
                             uint8_t *out_slot_idx);
int  s40_peq_studio_remove_node(s40_peq_studio_t *st, uint8_t slot_idx);
int  s40_peq_studio_get_node(const s40_peq_studio_t *st,
                             uint8_t slot_idx,
                             s40_peq_studio_node_t *out_node);

/* Atomic layer replacement (e.g. AutoEQ / headphone FR emulation import) */
int  s40_peq_studio_import_layer(s40_peq_studio_t *st,
                                 s40_peq_layer_t layer,
                                 uint8_t channel_mask,
                                 float layer_gain_db,
                                 const s40_peq_band_t *bands,
                                 size_t count);

/* Pool utilization introspection */
void s40_peq_studio_count_used(const s40_peq_studio_t *st,
                               uint8_t *out_total,
                               uint8_t out_per_layer[S40_PEQ_LAYER_COUNT]);
void s40_peq_studio_count_active_channels(const s40_peq_studio_t *st,
                                          uint8_t *out_left,
                                          uint8_t *out_right);

/* Preamp, Smart Auto-Preamp, Global Bypass & Solo Band */
int  s40_peq_studio_set_manual_preamp(s40_peq_studio_t *st,
                                      float preamp_l_db,
                                      float preamp_r_db);
int  s40_peq_studio_set_auto_preamp(s40_peq_studio_t *st,
                                    bool enabled,
                                    float headroom_db);
bool s40_peq_studio_get_auto_preamp_enabled(const s40_peq_studio_t *st);

float s40_peq_studio_compute_auto_preamp(const s40_peq_studio_t *st,
                                         uint32_t sample_rate_hz,
                                         float *out_peak_l_db,
                                         float *out_peak_r_db);

float s40_peq_studio_eval_response_db(const s40_peq_studio_t *st,
                                      uint32_t sample_rate_hz,
                                      float freq_hz,
                                      bool right_ch,
                                      bool include_preamp);

void s40_peq_studio_set_bypass(s40_peq_studio_t *st, bool bypass);
bool s40_peq_studio_get_bypass(const s40_peq_studio_t *st);

int  s40_peq_studio_set_solo(s40_peq_studio_t *st,
                             uint8_t slot_idx,
                             s40_peq_solo_mode_t mode);
void s40_peq_studio_clear_solo(s40_peq_studio_t *st);
void s40_peq_studio_get_solo(const s40_peq_studio_t *st,
                             uint8_t *out_slot_idx,
                             s40_peq_solo_mode_t *out_mode);

/* Compile active working state into packed 64-slot L/R SOS + effective preamp */
int  s40_peq_studio_compile(const s40_peq_studio_t *st,
                            uint32_t sample_rate_hz,
                            float out_sos_l[S40_PEQ_MAX_BANDS][5],
                            float out_sos_r[S40_PEQ_MAX_BANDS][5],
                            uint8_t *out_count_l,
                            uint8_t *out_count_r,
                            float *out_preamp_l_db,
                            float *out_preamp_r_db);

/* Compile & push directly into s40_peq_engine (with glitch-free xfade) */
int  s40_peq_studio_apply_to_engine(const s40_peq_studio_t *st,
                                    uint32_t sample_rate_hz);

#ifdef __cplusplus
}
#endif

#endif /* S40_DSP_PEQ_STUDIO_H */
