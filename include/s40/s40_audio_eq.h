/*
 * Haylou S40 Custom Firmware — Hardware Float EQ, DSP Pipeline & Hybrid ANC API
 * Target SoC: JieLi JL7083F6 (JL708N / br50, pi32v2 r3 + single-precision FPU)
 *
 * Deblobbed replacement for lib_eq_design_coeff.a driving JL_EQ (0x00FE0C00)
 * across 64 cascaded IEEE-754 float biquads per channel (20 Tier-1 EQ SRAM slots
 * at 0x002F0000 + 108 Tier-2 DMA SRAM spill slots via JL_EQ->FLT_ADR), paired
 * with a 24-bit (Q23) zero-Spatial audio pipeline and verbatim factory ANC.
 */

#ifndef S40_AUDIO_EQ_H
#define S40_AUDIO_EQ_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* --------------------------------------------------------------------------
 * Silicon & Memory-Map Constants (JL7083F6 / br50)
 * -------------------------------------------------------------------------- */

#define S40_PEQ_MAX_BANDS               64U
#define S40_DRIVER_COMP_BANDS           12U

#define S40_HW_EQ_BASE_ADDR             0x00FE0C00UL
#define S40_HW_EQ_SRAM_ADDR             0x002F0000UL
#define S40_HW_EQ_SRAM_BYTES            640U

#define S40_HW_EQ_MAX_SECTIONS          64U
#define S40_HW_EQ_MAX_CHANNELS          2U
#define S40_HW_EQ_TOTAL_SLOTS           128U /* 64 Left + 64 Right */
#define S40_HW_EQ_TIER1_SLOTS           20U  /* 0x002F0000: 20 * 32B = 640B */
#define S40_HW_EQ_TIER2_SLOTS           108U /* JL_EQ->FLT_ADR: 108 * 32B = 3456B */

#define S40_HW_EQ_SOS_FLOATS            5U
#define S40_HW_EQ_STATE_FLOATS          3U
#define S40_HW_EQ_SLOT_BYTES            32U

#define S40_PEQ_NYQUIST_GUARD_RATIO     0.45f

/* Channel bitmask values for s40_peq_set_band() */
#define S40_PEQ_CH_LEFT                 0x01U
#define S40_PEQ_CH_RIGHT                0x02U
#define S40_PEQ_CH_BOTH                 0x03U

/* JL_ANC silicon & NOR flash factory calibration partitions */
#define S40_HW_ANC_BASE_ADDR            0x00F10500UL
#define S40_ANCIF_FLASH_ADDR            0x001FE000UL
#define S40_ANCIF_FLASH_BYTES           256U
#define S40_ANCIF1_FLASH_ADDR           0x001FE100UL
#define S40_ANCIF1_FLASH_MAX_BYTES      3840U

/* Safety invariant: never read VM ID 8 as 20-byte mic_cmp struct on S40 */
#ifndef ANC_DUT_MIC_CMP_GAIN_ENABLE
#define ANC_DUT_MIC_CMP_GAIN_ENABLE     0
#endif

/* Q14 hardware ANC fade gains (16384 = unity 0.0 dB) */
#define S40_ANC_GAIN_Q14_OFF            0x0000U
#define S40_ANC_GAIN_Q14_MILD           0x1000U /*  4096: -12.04 dB */
#define S40_ANC_GAIN_Q14_MODERATE       0x2000U /*  8192:  -6.02 dB */
#define S40_ANC_GAIN_Q14_DEEP           0x4000U /* 16384:   0.00 dB */

/* --------------------------------------------------------------------------
 * Public Enumerations & Data Structures
 * -------------------------------------------------------------------------- */

typedef enum {
    S40_ANC_OFF          = 0,
    S40_ANC_ON           = 1,
    S40_ANC_TRANSPARENCY = 2,
    S40_ANC_ADAPTIVE     = 3
} s40_anc_mode_t;

typedef enum {
    S40_ANC_DEPTH_MILD     = 1,
    S40_ANC_DEPTH_MODERATE = 2,
    S40_ANC_DEPTH_DEEP     = 3
} s40_anc_depth_t;

typedef enum {
    S40_BIQUAD_PEAKING    = 0,
    S40_BIQUAD_LOW_SHELF  = 1,
    S40_BIQUAD_HIGH_SHELF = 2,
    S40_BIQUAD_LPF        = 3,
    S40_BIQUAD_HPF        = 4,
    S40_BIQUAD_NOTCH      = 5,
    S40_BIQUAD_BANDPASS   = 6,
    S40_BIQUAD_ALLPASS    = 7
} s40_biquad_type_t;

typedef struct {
    uint8_t enabled;
    uint8_t type;
    float   freq_hz;
    float   q;
    float   gain_db;
} s40_peq_band_t;

/*
 * Exact 32-byte JL_EQ hardware biquad slot layout:
 *   coeff[0] =  b0 / a0          (section forward gain; slot 0 includes preamp)
 *   coeff[1] = -a2 / a0          (negated z^-2 feedback pole)
 *   coeff[2] =  b2 / b0          (factored z^-2 zero; 0.0f when b0 == 0.0f)
 *   coeff[3] = -a1 / a0          (negated z^-1 feedback pole)
 *   coeff[4] =  b1 / b0          (factored z^-1 zero; 0.0f when b0 == 0.0f)
 *   state[3] =  eq_LRmem[0..2]   (hardware IIR delay line state)
 */
typedef struct {
    float coeff[S40_HW_EQ_SOS_FLOATS];
    float state[S40_HW_EQ_STATE_FLOATS];
} s40_hw_eq_slot_t;

/* Exact JL_EQ (0x00FE0C00) memory-mapped register block */
typedef struct {
    volatile uint32_t CON0;
    volatile uint32_t CON1;
    volatile uint32_t CON2;
    volatile uint32_t CON3;
    volatile uint32_t DATAI_ADR;
    volatile uint32_t DATAO_ADR;
    volatile uint32_t DATA_LEN;
    volatile uint32_t FLT_ADR;
} s40_jl_eq_regs_t;

/* Active audio pipeline stream identifier */
typedef enum {
    S40_STREAM_IDLE         = 0,
    S40_STREAM_A2DP         = 1, /* SBC / AAC / LDAC up to 96 kHz 24-bit */
    S40_STREAM_LE_CIS       = 2, /* LE Audio Unicast 2-CIS LC3 */
    S40_STREAM_AURACAST_BIS = 3, /* Auracast Broadcast 2-BIS LC3 */
    S40_STREAM_HFP_CALL     = 4, /* HFP / CCP Dual-Mic AI DNS Voice Call */
    S40_STREAM_USB_UAC      = 5, /* USB-C UAC 48/96 kHz 24-bit */
    S40_STREAM_TONE         = 6  /* System Tone / KeyTone / Ring Mixer */
} s40_audio_stream_t;

/* --------------------------------------------------------------------------
 * Core Audio, ANC, and 64-Band Float PEQ Public API
 * -------------------------------------------------------------------------- */

int s40_audio_init(void);

int s40_anc_set_mode(s40_anc_mode_t mode, s40_anc_depth_t depth, bool wind_noise_cancel);
s40_anc_mode_t s40_anc_get_mode(void);

int s40_peq_set_preamp(float preamp_l_db, float preamp_r_db);
int s40_peq_set_band(uint8_t channel_mask, uint8_t band_idx, const s40_peq_band_t *band);
int s40_peq_commit(uint32_t sample_rate_hz);
int s40_peq_set_driver_comp_enabled(bool enabled);
int s40_peq_process_reference_f32(float *pcm_l, float *pcm_r, uint32_t frames);

/* --------------------------------------------------------------------------
 * Extended Direct SOS Math, Hardware Slot Inspection, Pipeline & ANC Helpers
 * -------------------------------------------------------------------------- */

int s40_biquad_raw_to_jl_sos(float b0, float b1, float b2,
                             float a0, float a1, float a2,
                             float sos_out[5]);
int s40_biquad_design_sos(const s40_peq_band_t *band,
                          uint32_t sample_rate_hz,
                          float sos_out[5]);
bool s40_biquad_sos_is_stable(const float sos[5]);

int s40_peq_get_band(uint8_t channel_mask, uint8_t band_idx, s40_peq_band_t *out_band);
int s40_peq_get_preamp(float *out_preamp_l_db, float *out_preamp_r_db);
bool s40_peq_get_driver_comp_enabled(void);
uint32_t s40_peq_get_sample_rate(void);

const s40_hw_eq_slot_t *s40_hw_eq_get_tier1_slots(void);
const s40_hw_eq_slot_t *s40_hw_eq_get_tier2_slots(void);
int s40_hw_eq_read_slot(uint32_t slot_idx, s40_hw_eq_slot_t *out_slot);
uint32_t s40_hw_eq_get_con0(void);
uint32_t s40_hw_eq_get_flt_adr(void);

int s40_audio_pipeline_open(s40_audio_stream_t stream, uint32_t sample_rate_hz, uint8_t bit_depth);
int s40_audio_pipeline_close(s40_audio_stream_t stream);
s40_audio_stream_t s40_audio_pipeline_get_active(void);
uint8_t s40_audio_pipeline_get_bit_depth(void);

s40_anc_depth_t s40_anc_get_depth(void);
bool s40_anc_get_wind_noise_cancel(void);
uint16_t s40_anc_get_fade_gain_q14(void);
int s40_anc_verify_and_migrate_gains(uint8_t *ancif_256b);
int s40_anc_verify_coeff_partition(const uint8_t *ancif1_buf, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* S40_AUDIO_EQ_H */
