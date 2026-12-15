/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef PHON_DSP_SBC_CODEC_H
#define PHON_DSP_SBC_CODEC_H

/*
 * Freestanding Pure C11 Bluetooth SIG A2DP SBC v1.3 Decoder &
 * HFP 1.7 mSBC Decoder / Encoder.
 *
 * - Zero heap allocation
 * - Zero soft-double (int32_t fixed-point filterbanks)
 * - Stack frames <= 512 B
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_SBC_SYNCWORD              0x9Cu
#define PHON_MSBC_SYNCWORD             0xADu

#define PHON_SBC_MAX_CHANNELS          2u
#define PHON_SBC_MAX_SUBBANDS          8u
#define PHON_SBC_MAX_BLOCKS            16u
#define PHON_SBC_MAX_SAMPLES           (PHON_SBC_MAX_BLOCKS * PHON_SBC_MAX_SUBBANDS)

#define PHON_MSBC_SAMPLE_RATE_HZ       16000u
#define PHON_MSBC_BLOCKS               15u
#define PHON_MSBC_SUBBANDS             8u
#define PHON_MSBC_SAMPLES_PER_FRAME    (PHON_MSBC_BLOCKS * PHON_MSBC_SUBBANDS)
#define PHON_MSBC_DEFAULT_BITPOOL      26u
#define PHON_MSBC_MIN_BITPOOL          8u
#define PHON_MSBC_MAX_BITPOOL          96u
#define PHON_MSBC_FRAME_BYTES_BP26     58u
#define PHON_MSBC_MAX_FRAME_BYTES      188u

typedef enum {
    PHON_SBC_OK            = 0,
    PHON_SBC_ERR_ARG       = -1,
    PHON_SBC_ERR_SYNC      = -2,
    PHON_SBC_ERR_CRC       = -3,
    PHON_SBC_ERR_FORMAT    = -4,
    PHON_SBC_ERR_TRUNCATED = -5
} phon_sbc_status_t;

typedef enum {
    PHON_SBC_MODE_MONO         = 0,
    PHON_SBC_MODE_DUAL_CHANNEL = 1,
    PHON_SBC_MODE_STEREO       = 2,
    PHON_SBC_MODE_JOINT_STEREO = 3
} phon_sbc_mode_t;

typedef enum {
    PHON_SBC_ALLOC_LOUDNESS = 0,
    PHON_SBC_ALLOC_SNR      = 1
} phon_sbc_alloc_t;

typedef struct {
    uint32_t sample_rate_hz;
    uint16_t frame_bytes;
    uint16_t payload_bytes;
    uint16_t samples_per_channel;
    uint8_t  is_msbc;
    uint8_t  sr_idx;
    uint8_t  blocks;
    uint8_t  subbands;
    uint8_t  channels;
    uint8_t  mode;
    uint8_t  allocation;
    uint8_t  bitpool;
} phon_sbc_frame_info_t;

typedef struct {
    int32_t v_fifo[PHON_SBC_MAX_CHANNELS][160];
    int32_t sb_sample[PHON_SBC_MAX_BLOCKS][PHON_SBC_MAX_CHANNELS][PHON_SBC_MAX_SUBBANDS];
    uint8_t v_slot[PHON_SBC_MAX_CHANNELS];
    uint8_t msbc_bitpool;
    uint8_t last_subbands;
    uint8_t initialized;
    phon_sbc_frame_info_t last_info;
} phon_sbc_dec_t;

typedef struct {
    int16_t x_fifo[80];
    int32_t sb_sample[PHON_MSBC_BLOCKS][PHON_MSBC_SUBBANDS];
    uint8_t x_slot;
    uint8_t bitpool;
    uint8_t initialized;
} phon_msbc_enc_t;

uint8_t phon_sbc_crc8(const uint8_t *hdr_b1_b2,
                      const uint8_t *payload,
                      size_t join_and_sf_bits);

int phon_sbc_parse_header(const uint8_t *frame,
                          size_t len,
                          uint8_t msbc_bitpool,
                          phon_sbc_frame_info_t *out_info);

/*
 * Count complete A2DP SBC (0x9C) frames in a contiguous payload buffer.
 * Returns 0 on NULL, truncated, non-0x9C, or invalid/0-bitpool headers.
 */
int phon_sbc_count_frames(const uint8_t *data, size_t len);

void phon_sbc_dec_init(phon_sbc_dec_t *dec);
void phon_sbc_dec_reset(phon_sbc_dec_t *dec);
int phon_sbc_dec_set_msbc_bitpool(phon_sbc_dec_t *dec, uint8_t bitpool);

/*
 * Decode one SBC (0x9C) or mSBC (0xAD) frame to interleaved 16-bit PCM.
 * max_frames_per_ch is the capacity of out_pcm in samples per channel.
 */
int phon_sbc_dec_frame(phon_sbc_dec_t *dec,
                       const uint8_t *frame,
                       size_t len,
                       int16_t *out_pcm,
                       size_t max_frames_per_ch,
                       phon_sbc_frame_info_t *out_info,
                       size_t *out_consumed);

size_t phon_msbc_enc_frame_len(uint8_t bitpool);
void phon_msbc_enc_init(phon_msbc_enc_t *enc);
void phon_msbc_enc_reset(phon_msbc_enc_t *enc);
int phon_msbc_enc_set_bitpool(phon_msbc_enc_t *enc, uint8_t bitpool);

/*
 * Encode 120 mono 16 kHz PCM samples into an H2-free raw 0xAD mSBC frame
 * (58 B for bitpool 26; ((bitpool * 15 + 7) >> 3) + 8 otherwise).
 */
int phon_msbc_enc_encode(phon_msbc_enc_t *enc,
                         const int16_t *pcm_120,
                         uint8_t *out_frame,
                         size_t out_cap,
                         size_t *out_len);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_SBC_CODEC_H */
