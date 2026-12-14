/* Validate the packed factory hybrid ANC scene before using SDK coefficient readers. */
#include "phon/services/anc_mgr.h"
#include "phon/hal/types.h"

#include <string.h>

#define ANC_SCENE_VERSION 0x00a4u
#define ANC_NORMAL_SCENE 1u
#define ANC_SEGMENTS 16u
#define ANC_HEADER_BYTES 8u
#define ANC_ENTRY_BYTES 6u
#define ANC_FILTER_BYTES 13u
#define ANC_MAX_ORDER 10u

static uint16_t read_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[1] << 8u | p[0]);
}

static bool read_float(const uint8_t *p, float *value)
{
    _Static_assert(sizeof(float) == sizeof(uint32_t), "ANC scene needs a 32-bit float");
    const uint32_t bits = (uint32_t)p[3] << 24u | (uint32_t)p[2] << 16u |
                          (uint32_t)p[1] << 8u | p[0];
    if ((bits & 0x7f800000u) == 0x7f800000u) { return false; }
    memcpy(value, &bits, sizeof(*value));
    return true;
}

static bool valid_filter(const uint8_t *p)
{
    float frequency, gain, q;
    return p[0] <= 4u && read_float(p + 1u, &frequency) &&
           read_float(p + 5u, &gain) && read_float(p + 9u, &q) &&
           frequency > 0.0f && frequency < 187500.0f && q > 0.0f;
}

int phon_anc_check_coeff_layout(const uint8_t *payload, size_t len, phon_anc_coeff_layout_t *layout)
{
    const size_t data_start = ANC_HEADER_BYTES + ANC_SEGMENTS * ANC_ENTRY_BYTES;
    if (layout == NULL) { return PHON_ERR_ARG; }
    *layout = (phon_anc_coeff_layout_t){ .scene = 0u };
    if (payload == NULL || len < data_start) { return PHON_ERR_ARG; }
    const uint16_t scene = read_u16(payload + 4u);
    if (read_u16(payload) != ANC_SCENE_VERSION || read_u16(payload + 2u) != 1u ||
        scene != ANC_NORMAL_SCENE || read_u16(payload + 6u) != ANC_SEGMENTS) {
        return PHON_ERR_NOSUP;
    }

    phon_anc_coeff_layout_t validated = { .scene = scene, .sections = {{0}} };
    const uint8_t *data = payload + data_start;
    const size_t data_size = len - data_start;
    size_t used = 0u;
    uint16_t seen = 0u;
    for (size_t i = 0u; i < ANC_SEGMENTS; ++i) {
        const uint8_t *entry = payload + ANC_HEADER_BYTES + i * ANC_ENTRY_BYTES;
        const unsigned id = read_u16(entry);
        const unsigned ear = id >= 0x16u ? 1u : 0u;
        const unsigned slot = id - (ear == 0u ? 0x06u : 0x16u);
        const size_t offset = read_u16(entry + 2u);
        const size_t size = read_u16(entry + 4u);
        if (slot >= 8u || offset != used || size > data_size - used) { return PHON_ERR_ARG; }
        const uint16_t bit = (uint16_t)(1u << (ear * 8u + slot));
        if ((seen & bit) != 0u) { return PHON_ERR_ARG; }
        seen |= bit;
        if (slot < 4u) {
            if (size == 0u || size % ANC_FILTER_BYTES != 0u ||
                size / ANC_FILTER_BYTES > ANC_MAX_ORDER) { return PHON_ERR_ARG; }
            for (size_t off = 0u; off < size; off += ANC_FILTER_BYTES) {
                if (!valid_filter(data + offset + off)) { return PHON_ERR_ARG; }
            }
            validated.sections[ear][slot] = (uint8_t)(size / ANC_FILTER_BYTES);
            validated.filters[ear][slot] = data + offset;
        } else {
            if (size != sizeof(float) || !read_float(data + offset, &validated.gain[ear][slot - 4u])) {
                return PHON_ERR_ARG;
            }
        }
        used += size;
    }
    if (used != data_size) { return PHON_ERR_ARG; }
    *layout = validated;
    return PHON_OK;
}
