/*
 * Streaming Chunked .WAV / .IRS & Raw PCM Impulse Response Loader (C4)
 */

#include "phon/dsp/ir_loader.h"
#include "phon/dsp/biquad_sos.h"
#include "dsp_math.h"

#define PHON_IR_MAX_L1_GAIN 4.0f /* +12 dB worst-case DAC overload guard */

typedef enum {
    IR_ST_RIFF_HDR  = 0,
    IR_ST_CHUNK_HDR = 1,
    IR_ST_FMT_BODY  = 2,
    IR_ST_SKIP      = 3,
    IR_ST_DATA      = 4,
    IR_ST_DONE      = 5
} ir_parse_state_t;

static inline uint16_t rd_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8u));
}

static inline uint32_t rd_le32(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8u) |
           ((uint32_t)p[2] << 16u) |
           ((uint32_t)p[3] << 24u);
}

static inline bool tag_eq(const uint8_t *p, char a, char b, char c, char d)
{
    return p[0] == (uint8_t)a && p[1] == (uint8_t)b &&
           p[2] == (uint8_t)c && p[3] == (uint8_t)d;
}

static float decode_one_sample(const uint8_t *p, phon_ir_sample_fmt_t fmt)
{
    if (fmt == PHON_IR_SAMPLE_PCM16) {
        const int16_t v = (int16_t)rd_le16(p);
        return (float)v * (1.0f / 32768.0f);
    }
    if (fmt == PHON_IR_SAMPLE_PCM24) {
        uint32_t raw = (uint32_t)p[0] |
                       ((uint32_t)p[1] << 8u) |
                       ((uint32_t)p[2] << 16u);
        if ((raw & 0x00800000u) != 0u) {
            raw |= 0xFF000000u;
        }
        const int32_t v = (int32_t)raw;
        return (float)v * (1.0f / 8388608.0f);
    }
    const uint32_t bits = rd_le32(p);
    float f = 0.0f;
    memcpy(&f, &bits, sizeof(f));
    return phon_dsp_isfinite_f32(f) ? f : 0.0f;
}

static void emit_frame(phon_ir_loader_t *ld, const uint8_t *frame)
{
    if (ld->loaded_taps >= ld->max_taps) {
        return;
    }
    const phon_ir_sample_fmt_t fmt = (phon_ir_sample_fmt_t)ld->sample_fmt;
    const float l = decode_one_sample(frame, fmt);
    const float r = (ld->source_channels == 2u)
                    ? decode_one_sample(frame + ld->bytes_per_sample, fmt)
                    : l;
    ld->out_l[ld->loaded_taps] = l;
    if (ld->out_r != NULL) {
        ld->out_r[ld->loaded_taps] = r;
    }
    ld->loaded_taps++;
}

static int parse_fmt_body(phon_ir_loader_t *ld, uint32_t captured_len)
{
    if (captured_len < 16u) {
        return PHON_IR_ERR_FORMAT;
    }
    uint16_t audio_fmt = rd_le16(&ld->hdr_buf[0]);
    const uint16_t ch  = rd_le16(&ld->hdr_buf[2]);
    const uint32_t sr  = rd_le32(&ld->hdr_buf[4]);
    const uint16_t bps = rd_le16(&ld->hdr_buf[14]);

    if (audio_fmt == 0xFFFEu) {
        /* WAVE_FORMAT_EXTENSIBLE: SubFormat GUID starts at offset 24 */
        if (captured_len < 26u) {
            return PHON_IR_ERR_UNSUPPORTED;
        }
        audio_fmt = rd_le16(&ld->hdr_buf[24]);
    }
    if (ch < 1u || ch > 2u || sr < 8000u || sr > 192000u) {
        return PHON_IR_ERR_UNSUPPORTED;
    }

    if (audio_fmt == 1u && bps == 16u) {
        ld->sample_fmt       = (uint8_t)PHON_IR_SAMPLE_PCM16;
        ld->bytes_per_sample = 2u;
    } else if (audio_fmt == 1u && bps == 24u) {
        ld->sample_fmt       = (uint8_t)PHON_IR_SAMPLE_PCM24;
        ld->bytes_per_sample = 3u;
    } else if (audio_fmt == 3u && bps == 32u) {
        ld->sample_fmt       = (uint8_t)PHON_IR_SAMPLE_F32;
        ld->bytes_per_sample = 4u;
    } else {
        return PHON_IR_ERR_UNSUPPORTED;
    }

    ld->source_channels = (uint8_t)ch;
    ld->sample_rate_hz  = sr;
    ld->frame_bytes     = (uint8_t)(ld->bytes_per_sample * ld->source_channels);
    ld->fmt_seen        = 1u;
    return 0;
}

int phon_ir_loader_init_wav(phon_ir_loader_t *ld,
                           float *out_l,
                           float *out_r,
                           uint16_t max_taps)
{
    if (ld == NULL || out_l == NULL || max_taps == 0u || max_taps > PHON_IR_MAX_TAPS) {
        return PHON_IR_ERR_ARG;
    }
    memset(ld, 0, sizeof(*ld));
    ld->out_l    = out_l;
    ld->out_r    = out_r;
    ld->max_taps = max_taps;
    ld->state    = (uint8_t)IR_ST_RIFF_HDR;
    return 0;
}

int phon_ir_loader_init_pcm(phon_ir_loader_t *ld,
                           phon_ir_sample_fmt_t fmt,
                           uint8_t channels,
                           uint32_t sample_rate_hz,
                           float *out_l,
                           float *out_r,
                           uint16_t max_taps)
{
    if (ld == NULL || out_l == NULL || max_taps == 0u || max_taps > PHON_IR_MAX_TAPS ||
        channels < 1u || channels > 2u ||
        sample_rate_hz < 8000u || sample_rate_hz > 192000u ||
        (unsigned)fmt > (unsigned)PHON_IR_SAMPLE_F32) {
        return PHON_IR_ERR_ARG;
    }
    memset(ld, 0, sizeof(*ld));
    ld->out_l            = out_l;
    ld->out_r            = out_r;
    ld->max_taps         = max_taps;
    ld->source_channels  = channels;
    ld->sample_fmt       = (uint8_t)fmt;
    ld->bytes_per_sample = (fmt == PHON_IR_SAMPLE_PCM16) ? 2u :
                           ((fmt == PHON_IR_SAMPLE_PCM24) ? 3u : 4u);
    ld->frame_bytes      = (uint8_t)(ld->bytes_per_sample * channels);
    ld->sample_rate_hz   = sample_rate_hz;
    ld->fmt_seen         = 1u;
    ld->data_seen        = 1u;
    ld->chunk_rem        = UINT32_MAX; /* Unbounded raw PCM stream until finish() */
    ld->state            = (uint8_t)IR_ST_DATA;
    return 0;
}

int phon_ir_loader_feed(phon_ir_loader_t *ld, const uint8_t *data, size_t len)
{
    if (ld == NULL || ld->out_l == NULL || (len > 0u && data == NULL)) {
        return PHON_IR_ERR_ARG;
    }

    size_t pos = 0u;
    while (pos < len) {
        switch ((ir_parse_state_t)ld->state) {
        case IR_ST_RIFF_HDR: {
            const size_t need = 12u - (size_t)ld->hdr_pos;
            const size_t take = ((len - pos) < need) ? (len - pos) : need;
            memcpy(&ld->hdr_buf[ld->hdr_pos], &data[pos], take);
            ld->hdr_pos = (uint8_t)(ld->hdr_pos + take);
            pos += take;
            if (ld->hdr_pos == 12u) {
                if (!tag_eq(&ld->hdr_buf[0], 'R', 'I', 'F', 'F') ||
                    !tag_eq(&ld->hdr_buf[8], 'W', 'A', 'V', 'E')) {
                    return PHON_IR_ERR_FORMAT;
                }
                ld->hdr_pos = 0u;
                ld->state   = (uint8_t)IR_ST_CHUNK_HDR;
            }
            break;
        }
        case IR_ST_CHUNK_HDR: {
            const size_t need = 8u - (size_t)ld->hdr_pos;
            const size_t take = ((len - pos) < need) ? (len - pos) : need;
            memcpy(&ld->hdr_buf[ld->hdr_pos], &data[pos], take);
            ld->hdr_pos = (uint8_t)(ld->hdr_pos + take);
            pos += take;
            if (ld->hdr_pos == 8u) {
                const uint32_t csize = rd_le32(&ld->hdr_buf[4]);
                ld->pad_byte  = (uint8_t)(csize & 1u);
                ld->chunk_rem = csize;
                ld->hdr_pos   = 0u;
                if (tag_eq(&ld->hdr_buf[0], 'f', 'm', 't', ' ')) {
                    if (csize < 16u) {
                        return PHON_IR_ERR_FORMAT;
                    }
                    ld->state = (uint8_t)IR_ST_FMT_BODY;
                } else if (tag_eq(&ld->hdr_buf[0], 'd', 'a', 't', 'a')) {
                    if (ld->fmt_seen == 0u) {
                        return PHON_IR_ERR_FORMAT;
                    }
                    ld->data_seen = 1u;
                    ld->state     = (csize == 0u) ? (uint8_t)IR_ST_DONE : (uint8_t)IR_ST_DATA;
                } else {
                    if (ld->chunk_rem > UINT32_MAX - ld->pad_byte) {
                        return PHON_IR_ERR_FORMAT;
                    }
                    ld->chunk_rem += ld->pad_byte;
                    ld->pad_byte   = 0u;
                    ld->state      = (ld->chunk_rem == 0u) ? (uint8_t)IR_ST_CHUNK_HDR
                                                           : (uint8_t)IR_ST_SKIP;
                }
            }
            break;
        }
        case IR_ST_FMT_BODY: {
            const uint32_t take_u32 = ((uint32_t)(len - pos) < ld->chunk_rem)
                                      ? (uint32_t)(len - pos)
                                      : ld->chunk_rem;
            for (uint32_t i = 0u; i < take_u32; i++) {
                if (ld->hdr_pos < sizeof(ld->hdr_buf)) {
                    ld->hdr_buf[ld->hdr_pos++] = data[pos + i];
                }
            }
            pos += take_u32;
            ld->chunk_rem -= take_u32;
            if (ld->chunk_rem == 0u) {
                const int rc = parse_fmt_body(ld, ld->hdr_pos);
                if (rc != 0) {
                    return rc;
                }
                ld->hdr_pos = 0u;
                if (ld->pad_byte != 0u) {
                    ld->chunk_rem = 1u;
                    ld->pad_byte  = 0u;
                    ld->state     = (uint8_t)IR_ST_SKIP;
                } else {
                    ld->state = (uint8_t)IR_ST_CHUNK_HDR;
                }
            }
            break;
        }
        case IR_ST_SKIP: {
            const size_t skip = ((len - pos) < (size_t)ld->chunk_rem)
                                ? (len - pos)
                                : (size_t)ld->chunk_rem;
            pos += skip;
            ld->chunk_rem -= (uint32_t)skip;
            if (ld->chunk_rem == 0u) {
                ld->state = (uint8_t)IR_ST_CHUNK_HDR;
            }
            break;
        }
        case IR_ST_DATA: {
            if (ld->chunk_rem == 0u) {
                ld->state = (uint8_t)IR_ST_DONE;
                break;
            }
            const size_t avail = ((len - pos) < (size_t)ld->chunk_rem)
                                 ? (len - pos)
                                 : (size_t)ld->chunk_rem;
            if (ld->loaded_taps >= ld->max_taps) {
                /* Already captured max_taps: cleanly discard remainder */
                pos += avail;
                if (ld->chunk_rem != UINT32_MAX) {
                    ld->chunk_rem -= (uint32_t)avail;
                    if (ld->chunk_rem == 0u) {
                        ld->state = (uint8_t)IR_ST_DONE;
                    }
                }
                break;
            }
            const uint8_t fb = ld->frame_bytes;
            size_t consumed  = 0u;
            while (consumed < avail && ld->loaded_taps < ld->max_taps) {
                if (ld->hdr_pos == 0u && (avail - consumed) >= fb) {
                    emit_frame(ld, &data[pos + consumed]);
                    consumed += fb;
                } else {
                    const size_t need = (size_t)fb - (size_t)ld->hdr_pos;
                    const size_t take = ((avail - consumed) < need) ? (avail - consumed) : need;
                    memcpy(&ld->hdr_buf[ld->hdr_pos], &data[pos + consumed], take);
                    ld->hdr_pos = (uint8_t)(ld->hdr_pos + take);
                    consumed += take;
                    if (ld->hdr_pos == fb) {
                        emit_frame(ld, ld->hdr_buf);
                        ld->hdr_pos = 0u;
                    }
                }
            }
            pos += consumed;
            if (ld->chunk_rem != UINT32_MAX) {
                ld->chunk_rem -= (uint32_t)consumed;
                if (ld->chunk_rem == 0u) {
                    ld->state = (uint8_t)IR_ST_DONE;
                }
            }
            break;
        }
        case IR_ST_DONE:
        default:
            /* Trailing metadata chunks after data are ignored */
            return 0;
        }
    }
    return 0;
}

float phon_ir_normalize_stereo(float *ir_l,
                              float *ir_r,
                              uint16_t num_taps,
                              float target_db,
                              float *out_l2_before)
{
    if (ir_l == NULL || num_taps == 0u || !phon_dsp_isfinite_f32(target_db)) {
        if (out_l2_before != NULL) { *out_l2_before = 0.0f; }
        return 1.0f;
    }

    double e_l = 0.0, e_r = 0.0;
    double l1_l = 0.0, l1_r = 0.0;
    for (uint16_t i = 0u; i < num_taps; i++) {
        const double vl = (double)ir_l[i];
        e_l  += vl * vl;
        l1_l += (vl < 0.0) ? -vl : vl;
        if (ir_r != NULL) {
            const double vr = (double)ir_r[i];
            e_r  += vr * vr;
            l1_r += (vr < 0.0) ? -vr : vr;
        }
    }

    const double max_e  = (e_r > e_l) ? e_r : e_l;
    const double max_l1 = (l1_r > l1_l) ? l1_r : l1_l;
    const float  l2     = (float)phon_dsp_sqrt(max_e);
    if (out_l2_before != NULL) {
        *out_l2_before = l2;
    }
    if (l2 < 1.0e-9f) {
        return 1.0f;
    }

    const float tgt_clamped = phon_dsp_clampf(target_db, -24.0f, 6.0f);
    const float target_lin  = phon_dsp_db2mag(tgt_clamped);
    float scale = target_lin / l2;

    /* L1 DAC-overload guard: cap worst-case tonal sum gain */
    if (max_l1 > 1.0e-9 && ((double)scale * max_l1) > (double)PHON_IR_MAX_L1_GAIN) {
        scale = (float)((double)PHON_IR_MAX_L1_GAIN / max_l1);
    }

    for (uint16_t i = 0u; i < num_taps; i++) {
        ir_l[i] *= scale;
        if (ir_r != NULL) {
            ir_r[i] *= scale;
        }
    }
    return scale;
}

int phon_ir_loader_finish(phon_ir_loader_t *ld,
                         bool normalize,
                         float target_db,
                         phon_ir_info_t *out_info)
{
    if (ld == NULL || ld->out_l == NULL) {
        return PHON_IR_ERR_ARG;
    }
    if (ld->data_seen == 0u || ld->loaded_taps == 0u) {
        return PHON_IR_ERR_EMPTY;
    }

    float l2_before = 0.0f;
    float scale     = 1.0f;
    if (normalize) {
        scale = phon_ir_normalize_stereo(ld->out_l, ld->out_r, ld->loaded_taps,
                                        target_db, &l2_before);
    } else {
        double e_l = 0.0, e_r = 0.0;
        for (uint16_t i = 0u; i < ld->loaded_taps; i++) {
            e_l += (double)ld->out_l[i] * (double)ld->out_l[i];
            if (ld->out_r != NULL) {
                e_r += (double)ld->out_r[i] * (double)ld->out_r[i];
            }
        }
        l2_before = (float)phon_dsp_sqrt((e_r > e_l) ? e_r : e_l);
    }

    if (out_info != NULL) {
        out_info->sample_rate_hz  = ld->sample_rate_hz;
        out_info->loaded_taps     = ld->loaded_taps;
        out_info->source_channels = ld->source_channels;
        out_info->sample_fmt      = ld->sample_fmt;
        out_info->rms_before      = l2_before;
        out_info->applied_scale   = scale;
    }
    return 0;
}

int phon_ir_load_wav_buffer(const uint8_t *wav_data,
                           size_t wav_len,
                           float *out_l,
                           float *out_r,
                           uint16_t max_taps,
                           bool normalize,
                           float target_db,
                           phon_ir_info_t *out_info)
{
    phon_ir_loader_t ld;
    int rc = phon_ir_loader_init_wav(&ld, out_l, out_r, max_taps);
    if (rc != 0) {
        return rc;
    }
    rc = phon_ir_loader_feed(&ld, wav_data, wav_len);
    if (rc != 0) {
        return rc;
    }
    return phon_ir_loader_finish(&ld, normalize, target_db, out_info);
}
