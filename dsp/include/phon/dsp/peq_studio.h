#ifndef PHON_DSP_PEQ_STUDIO_H
#define PHON_DSP_PEQ_STUDIO_H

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

#include "phon/dsp/peq_engine.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_PEQ_STUDIO_ERR_ARG    (-22)
#define PHON_PEQ_STUDIO_ERR_NOSPC  (-28)
#define PHON_PEQ_STUDIO_ERR_STATE  (-2)

#define PHON_PEQ_NODE_FLAG_NONE        0x00u
#define PHON_PEQ_NODE_FLAG_SLOPE_SHELF 0x01u /* Low-shelf q field stores RBJ slope S */
#define PHON_PEQ_NODE_FLAG_EMULATION   0x02u /* AutoEQ slot tagged as Headphone Emulation */

typedef enum {
    PHON_PEQ_LAYER_BASE   = 0,
    PHON_PEQ_LAYER_USER   = 1,
    PHON_PEQ_LAYER_AUTOEQ = 2,
    PHON_PEQ_LAYER_COUNT  = 3
} phon_peq_layer_t;

typedef struct {
    uint8_t        used;
    uint8_t        layer;        /* phon_peq_layer_t */
    uint8_t        channel_mask; /* PHON_PEQ_CH_LEFT | RIGHT | BOTH */
    uint8_t        flags;        /* PHON_PEQ_NODE_FLAG_* */
    phon_peq_band_t band;
} phon_peq_studio_node_t;

typedef struct {
    phon_peq_studio_node_t nodes[PHON_PEQ_MAX_BANDS];
    uint8_t               layer_enabled[PHON_PEQ_LAYER_COUNT];
    uint8_t               auto_preamp_enabled;
    float                 layer_gain_db[PHON_PEQ_LAYER_COUNT];
    float                 manual_preamp_l_db;
    float                 manual_preamp_r_db;
    float                 auto_preamp_headroom_db;
} phon_peq_studio_snapshot_t;

typedef struct {
    phon_peq_studio_snapshot_t working;
    phon_peq_studio_snapshot_t saved;
    bool                      global_bypass;
    uint8_t                   solo_mode; /* phon_peq_solo_mode_t */
    uint8_t                   solo_slot;
    bool                      dirty;
} phon_peq_studio_t;

/* Lifecycle & RAM-first working/saved management */
void phon_peq_studio_init(phon_peq_studio_t *st);
int  phon_peq_studio_restore_stock_base(phon_peq_studio_t *st);
void phon_peq_studio_commit_save(phon_peq_studio_t *st);
void phon_peq_studio_revert(phon_peq_studio_t *st);
bool phon_peq_studio_is_dirty(const phon_peq_studio_t *st);
int  phon_peq_studio_load_saved(phon_peq_studio_t *st,
                               const phon_peq_studio_snapshot_t *snap);
int  phon_peq_studio_export_saved(const phon_peq_studio_t *st,
                                 phon_peq_studio_snapshot_t *out_snap);

/* Layer & node pool editing (mutates RAM working state only) */
int  phon_peq_studio_set_layer_enabled(phon_peq_studio_t *st,
                                      phon_peq_layer_t layer,
                                      bool enabled);
bool phon_peq_studio_get_layer_enabled(const phon_peq_studio_t *st,
                                      phon_peq_layer_t layer);
int  phon_peq_studio_set_layer_gain(phon_peq_studio_t *st,
                                   phon_peq_layer_t layer,
                                   float gain_db);
float phon_peq_studio_get_layer_gain(const phon_peq_studio_t *st,
                                    phon_peq_layer_t layer);
int  phon_peq_studio_clear_layer(phon_peq_studio_t *st, phon_peq_layer_t layer);

int  phon_peq_studio_set_node(phon_peq_studio_t *st,
                             uint8_t slot_idx,
                             phon_peq_layer_t layer,
                             uint8_t channel_mask,
                             uint8_t flags,
                             const phon_peq_band_t *band);
int  phon_peq_studio_add_node(phon_peq_studio_t *st,
                             phon_peq_layer_t layer,
                             uint8_t channel_mask,
                             const phon_peq_band_t *band,
                             uint8_t *out_slot_idx);
int  phon_peq_studio_remove_node(phon_peq_studio_t *st, uint8_t slot_idx);
int  phon_peq_studio_get_node(const phon_peq_studio_t *st,
                             uint8_t slot_idx,
                             phon_peq_studio_node_t *out_node);

/* Atomic layer replacement (e.g. AutoEQ / headphone FR emulation import) */
int  phon_peq_studio_import_layer(phon_peq_studio_t *st,
                                 phon_peq_layer_t layer,
                                 uint8_t channel_mask,
                                 float layer_gain_db,
                                 const phon_peq_band_t *bands,
                                 size_t count);

/* Pool utilization introspection */
void phon_peq_studio_count_used(const phon_peq_studio_t *st,
                               uint8_t *out_total,
                               uint8_t out_per_layer[PHON_PEQ_LAYER_COUNT]);
void phon_peq_studio_count_active_channels(const phon_peq_studio_t *st,
                                          uint8_t *out_left,
                                          uint8_t *out_right);

/* Preamp, Smart Auto-Preamp, Global Bypass & Solo Band */
int  phon_peq_studio_set_manual_preamp(phon_peq_studio_t *st,
                                      float preamp_l_db,
                                      float preamp_r_db);
int  phon_peq_studio_set_auto_preamp(phon_peq_studio_t *st,
                                    bool enabled,
                                    float headroom_db);
bool phon_peq_studio_get_auto_preamp_enabled(const phon_peq_studio_t *st);

float phon_peq_studio_compute_auto_preamp(const phon_peq_studio_t *st,
                                         uint32_t sample_rate_hz,
                                         float *out_peak_l_db,
                                         float *out_peak_r_db);

float phon_peq_studio_eval_response_db(const phon_peq_studio_t *st,
                                      uint32_t sample_rate_hz,
                                      float freq_hz,
                                      bool right_ch,
                                      bool include_preamp);

void phon_peq_studio_set_bypass(phon_peq_studio_t *st, bool bypass);
bool phon_peq_studio_get_bypass(const phon_peq_studio_t *st);

int  phon_peq_studio_set_solo(phon_peq_studio_t *st,
                             uint8_t slot_idx,
                             phon_peq_solo_mode_t mode);
void phon_peq_studio_clear_solo(phon_peq_studio_t *st);
void phon_peq_studio_get_solo(const phon_peq_studio_t *st,
                             uint8_t *out_slot_idx,
                             phon_peq_solo_mode_t *out_mode);

/* Compile active working state into packed 64-slot L/R SOS + effective preamp */
int  phon_peq_studio_compile(const phon_peq_studio_t *st,
                            uint32_t sample_rate_hz,
                            float out_sos_l[PHON_PEQ_MAX_BANDS][5],
                            float out_sos_r[PHON_PEQ_MAX_BANDS][5],
                            uint8_t *out_count_l,
                            uint8_t *out_count_r,
                            float *out_preamp_l_db,
                            float *out_preamp_r_db);

/* Compile & push directly into phon_peq_engine (with glitch-free xfade) */
int  phon_peq_studio_apply_to_engine(const phon_peq_studio_t *st,
                                    uint32_t sample_rate_hz);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_PEQ_STUDIO_H */
