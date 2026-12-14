#ifndef S40_DSP_LDAC_DEC_H
#define S40_DSP_LDAC_DEC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S40_LDAC_SYNCWORD       0xAAu
#define S40_LDAC_MAX_BANDS      16u
#define S40_LDAC_MAX_QUS        34u
#define S40_LDAC_MAX_SAMPLES    256u
#define S40_LDAC_MAX_OVERLAP    128u

typedef enum {
    S40_LDAC_CH_MONO   = 0,
    S40_LDAC_CH_DUAL   = 1,
    S40_LDAC_CH_STEREO = 2
} s40_ldac_ch_mode_t;

typedef struct {
    uint32_t sample_rate_hz;
    s40_ldac_ch_mode_t ch_mode;
    uint16_t payload_bytes;
    uint16_t samples_per_channel;
    uint8_t status;
} s40_ldac_header_t;

/*
 * Self-contained LDAC decoder state (zero heap, zero static .bss, all function
 * stack frames < 256 B on pi32v2). Scratch buffers for spectral unpacking and
 * IMDCT/FFT are aliased in a union; twiddle/window tables are precomputed once
 * per frame length (128 for 44.1/48 kHz, 256 for 88.2/96 kHz).
 */
typedef struct {
    float   overlap[2][S40_LDAC_MAX_OVERLAP];
    float   spec[2][S40_LDAC_MAX_SAMPLES];
    union {
        struct {
            int16_t qspec[S40_LDAC_MAX_SAMPLES];
            int16_t rspec[S40_LDAC_MAX_SAMPLES];
        } unpack;
        struct {
            float   re[S40_LDAC_MAX_OVERLAP];
            float   im[S40_LDAC_MAX_OVERLAP];
            float   c[S40_LDAC_MAX_SAMPLES];
        } imdct;
    } sc;
    float   cos_t[S40_LDAC_MAX_OVERLAP];
    float   sin_t[S40_LDAC_MAX_OVERLAP];
    float   win[S40_LDAC_MAX_SAMPLES];
    float   fft_wr[S40_LDAC_MAX_OVERLAP / 2u];
    float   fft_wi[S40_LDAC_MAX_OVERLAP / 2u];
    uint8_t bitrev[S40_LDAC_MAX_OVERLAP];
    uint32_t last_sample_rate_hz;
    s40_ldac_ch_mode_t last_ch_mode;
    uint16_t cached_n;
    uint8_t initialized;
} s40_ldac_dec_t;

size_t s40_ldac_dec_state_size(void);
void s40_ldac_dec_init(s40_ldac_dec_t *dec);
void s40_ldac_dec_reset(s40_ldac_dec_t *dec);
int s40_ldac_parse_header(const uint8_t *frame, size_t len, s40_ldac_header_t *out);
int s40_ldac_dec_frame(s40_ldac_dec_t *dec, const uint8_t *frame, size_t frame_bytes,
                       int32_t *out_pcm_q23, size_t max_frames, s40_ldac_header_t *out_hdr);

#ifdef __cplusplus
}
#endif

#endif
