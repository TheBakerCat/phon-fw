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

typedef struct {
    int32_t overlap[2][S40_LDAC_MAX_OVERLAP];
    uint32_t last_sample_rate_hz;
    s40_ldac_ch_mode_t last_ch_mode;
    uint8_t initialized;
} s40_ldac_dec_t;

void s40_ldac_dec_init(s40_ldac_dec_t *dec);
int s40_ldac_parse_header(const uint8_t *frame, size_t len, s40_ldac_header_t *out);
int s40_ldac_dec_frame(s40_ldac_dec_t *dec, const uint8_t *frame, size_t frame_bytes,
                       int32_t *out_pcm_q23, size_t max_frames, s40_ldac_header_t *out_hdr);

#ifdef __cplusplus
}
#endif

#endif
