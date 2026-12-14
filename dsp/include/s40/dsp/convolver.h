#ifndef S40_DSP_CONVOLVER_H
#define S40_DSP_CONVOLVER_H

/*
 * Short Partitioned Stereo UPOLS Convolver (512..1024 taps @ 48 kHz, C4)
 *
 * Pure freestanding C11 (zero <math.h>, zero HAL macros, zero heap, zero static .bss):
 *   - Block size B = 256, FFT size N = 512, 1..4 uniform partitions (up to 1024 taps/ch)
 *   - Block-floating-point Q15 spectra (1,028 B/partition) -> sizeof(s40_convolver_t) <= 24 KiB
 *   - Pluggable hardware FFT callback (e.g. JL_FFT FFT_EXT with trylock mutex) with
 *     automatic zero-dropout fallback to built-in pure-C11 radix-2 512-pt real FFT
 *   - Phase-aligned wet/dry mix, gain compensation, soft ceiling, and click-free bypass
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S40_CONV_ERR_ARG        (-22)
#define S40_CONV_BLOCK_SIZE     256u
#define S40_CONV_FFT_SIZE       512u
#define S40_CONV_FFT_BUF_LEN    514u /* (N/2 + 1) * 2 canonical interleaved complex bins */
#define S40_CONV_MAX_PARTITIONS 4u
#define S40_CONV_MAX_TAPS       (S40_CONV_BLOCK_SIZE * S40_CONV_MAX_PARTITIONS) /* 1024 */

/*
 * Optional hardware FFT backend (e.g. JL_FFT FFT_EXT via trylock AAC mutex).
 *
 * Layout of buf[514]:
 *   - rfft512:  in  buf[0..511] = 512 real samples
 *               out buf[0..513] = 257 interleaved complex bins (Re[k], Im[k]), k=0..256
 *   - irfft512: in  buf[0..513] = 257 interleaved complex bins
 *               out buf[0..511] = 512 real samples scaled by 1/512
 *
 * Return 0 on success; any non-zero return triggers instant C11 radix-2 fallback.
 */
typedef struct {
    int (*rfft512)(void *user_ctx, float buf[S40_CONV_FFT_BUF_LEN]);
    int (*irfft512)(void *user_ctx, float buf[S40_CONV_FFT_BUF_LEN]);
    void *user_ctx;
} s40_conv_fft_ops_t;

typedef struct {
    bool  enabled; /* Master enable (click-free ramp to/from zero-CPU bypass) */
    float wet_mix; /* 0.0 (dry) .. 1.0 (full wet), phase-aligned */
    float gain_db; /* -24.0 .. +12.0 dB wet makeup/compensation gain */
} s40_convolver_cfg_t;

/* Block-floating-point Q15 packed 512-pt real spectrum (1,028 B) */
typedef struct {
    float   scale;
    int16_t data[S40_CONV_FFT_SIZE]; /* [0]=Re(DC), [1]=Re(Nyq), [2k..2k+1]=bin k (1..255) */
} s40_conv_spec_t;

/* Caller-owned convolver state (~22.2 KiB <= 24 KiB; 0 B static .bss when unused) */
typedef struct {
    uint32_t            sample_rate_hz;
    s40_convolver_cfg_t cfg;
    s40_conv_fft_ops_t  fft_ops;
    uint16_t            ir_taps;
    uint16_t            block_pos;
    uint16_t            primed_samples;
    uint8_t             num_partitions;
    uint8_t             fdl_head;
    uint8_t             ir_channels;
    uint8_t             ir_loaded;
    float               active_cur;
    float               active_target;
    float               wet_cur;
    float               wet_target;
    float               gain_cur;
    float               gain_target;
    float               smooth_alpha;
    s40_conv_spec_t     ir_spec[2][S40_CONV_MAX_PARTITIONS];
    s40_conv_spec_t     fdl[2][S40_CONV_MAX_PARTITIONS];
    float               prev_in[2][S40_CONV_BLOCK_SIZE];
    float               io_buf[2][S40_CONV_BLOCK_SIZE];
    float               fft_work[S40_CONV_FFT_BUF_LEN];
} s40_convolver_t;

void s40_convolver_default_cfg(s40_convolver_cfg_t *cfg);
int  s40_convolver_init(s40_convolver_t *st,
                        uint32_t sample_rate_hz,
                        const s40_convolver_cfg_t *cfg);
int  s40_convolver_set_fft_ops(s40_convolver_t *st,
                               const s40_conv_fft_ops_t *ops);
int  s40_convolver_set_cfg(s40_convolver_t *st,
                           const s40_convolver_cfg_t *cfg);
void s40_convolver_set_active(s40_convolver_t *st, bool active);
int  s40_convolver_stage_targets(const s40_convolver_cfg_t *cfg,
                                 bool ir_loaded,
                                 float *out_active,
                                 float *out_wet,
                                 float *out_gain);

/* Load 1..1024 taps/channel (if ir_r == NULL, mono ir_l is promoted to stereo) */
int  s40_convolver_load_ir_f32(s40_convolver_t *st,
                               const float *ir_l,
                               const float *ir_r,
                               uint16_t num_taps);
void s40_convolver_clear_ir(s40_convolver_t *st);
void s40_convolver_reset(s40_convolver_t *st);

bool     s40_convolver_is_loaded(const s40_convolver_t *st);
uint16_t s40_convolver_get_ir_taps(const s40_convolver_t *st);
uint8_t  s40_convolver_get_ir_channels(const s40_convolver_t *st);

/* In-place stereo float32 processing (zero-CPU bypass when disabled & ramp complete) */
int  s40_convolver_process_f32(s40_convolver_t *st,
                               float *pcm_l,
                               float *pcm_r,
                               uint32_t frames);

/* Built-in pure-C11 512-pt real FFT/IFFT (also usable directly for tests/diagnostics) */
void s40_conv_rfft512_c11(float buf[S40_CONV_FFT_BUF_LEN]);
void s40_conv_irfft512_c11(float buf[S40_CONV_FFT_BUF_LEN]);

#ifdef __cplusplus
}
#endif

#endif /* S40_DSP_CONVOLVER_H */
