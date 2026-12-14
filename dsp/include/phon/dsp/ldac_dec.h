#ifndef PHON_DSP_LDAC_DEC_H
#define PHON_DSP_LDAC_DEC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_LDAC_SYNCWORD       0xAAu
#define PHON_LDAC_MAX_BANDS      16u
#define PHON_LDAC_MAX_QUS        34u
#define PHON_LDAC_MAX_SAMPLES    256u
#define PHON_LDAC_MAX_OVERLAP    128u

typedef enum {
    PHON_LDAC_CH_MONO   = 0,
    PHON_LDAC_CH_DUAL   = 1,
    PHON_LDAC_CH_STEREO = 2
} phon_ldac_ch_mode_t;

typedef struct {
    uint32_t sample_rate_hz;
    phon_ldac_ch_mode_t ch_mode;
    uint16_t payload_bytes;
    uint16_t samples_per_channel;
    uint8_t status;
} phon_ldac_header_t;

/*
 * Self-contained LDAC decoder state (zero heap, zero static .bss, all function
 * stack frames < 256 B on pi32v2). Scratch buffers for spectral unpacking and
 * IMDCT/FFT are aliased in a union; twiddle/window tables are precomputed once
 * per frame length (128 for 44.1/48 kHz, 256 for 88.2/96 kHz).
 */
typedef struct {
    float   overlap[2][PHON_LDAC_MAX_OVERLAP];
    float   spec[2][PHON_LDAC_MAX_SAMPLES];
    union {
        struct {
            int16_t qspec[PHON_LDAC_MAX_SAMPLES];
            int16_t rspec[PHON_LDAC_MAX_SAMPLES];
        } unpack;
        struct {
            float   re[PHON_LDAC_MAX_OVERLAP];
            float   im[PHON_LDAC_MAX_OVERLAP];
            float   c[PHON_LDAC_MAX_SAMPLES];
        } imdct;
    } sc;
    float   cos_t[PHON_LDAC_MAX_OVERLAP];
    float   sin_t[PHON_LDAC_MAX_OVERLAP];
    float   win[PHON_LDAC_MAX_SAMPLES];
    float   fft_wr[PHON_LDAC_MAX_OVERLAP / 2u];
    float   fft_wi[PHON_LDAC_MAX_OVERLAP / 2u];
    uint8_t bitrev[PHON_LDAC_MAX_OVERLAP];
    uint32_t last_sample_rate_hz;
    phon_ldac_ch_mode_t last_ch_mode;
    uint16_t cached_n;
    uint8_t initialized;
} phon_ldac_dec_t;

size_t phon_ldac_dec_state_size(void);
void phon_ldac_dec_init(phon_ldac_dec_t *dec);
void phon_ldac_dec_reset(phon_ldac_dec_t *dec);
int phon_ldac_parse_header(const uint8_t *frame, size_t len, phon_ldac_header_t *out);
int phon_ldac_dec_frame(phon_ldac_dec_t *dec, const uint8_t *frame, size_t frame_bytes,
                       int32_t *out_pcm_q23, size_t max_frames, phon_ldac_header_t *out_hdr);

#ifdef __cplusplus
}
#endif

#endif
