#include "phon/services/anc_mgr.h"
#include "phon/services/ota_dualbank.h"
#include "phon/hal/types.h"

#include <assert.h>
#include <string.h>

#define DIRECTORY_END 104u
#define FIXTURE_BYTES 968u

static void write_u16(uint8_t *out, unsigned value)
{
    out[0] = (uint8_t)value;
    out[1] = (uint8_t)(value >> 8u);
}

static void write_f32(uint8_t *out, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    for (unsigned i = 0u; i < 4u; ++i) { out[i] = (uint8_t)(bits >> (i * 8u)); }
}

static void make_scene(uint8_t fixture[FIXTURE_BYTES])
{
    const unsigned order[] = {10u, 5u, 10u, 7u};
    memset(fixture, 0, FIXTURE_BYTES);
    write_u16(fixture, 0x00a4u);
    write_u16(fixture + 2u, 1u);
    write_u16(fixture + 4u, 1u);
    write_u16(fixture + 6u, 16u);
    unsigned offset = 0u;
    for (unsigned i = 0u; i < 16u; ++i) {
        const unsigned path = i % 4u;
        const bool is_filter = i % 8u < 4u;
        const unsigned size = is_filter ? order[path] * 13u : 4u;
        uint8_t *entry = fixture + 8u + i * 6u;
        uint8_t *data = fixture + DIRECTORY_END + offset;
        write_u16(entry, 0x06u + (i / 8u) * 16u + i % 8u);
        write_u16(entry + 2u, offset);
        write_u16(entry + 4u, size);
        if (is_filter) {
            for (unsigned section = 0u; section < order[path]; ++section) {
                data[0] = 2u;
                write_f32(data + 1u, 1000.0f);
                write_f32(data + 5u, -1.0f);
                write_f32(data + 9u, 0.707f);
                data += 13u;
            }
        } else {
            write_f32(data, 1.0f);
        }
        offset += size;
    }
    assert(DIRECTORY_END + offset == FIXTURE_BYTES);
}

static void check_gain_migration(void)
{
    uint8_t record[PHON_ANCIF_FLASH_BYTES] = {0};
    write_u16(record, sizeof(record) - 4u);
    write_u16(record + 6u, 0x9881u);
    write_u16(record + 8u, sizeof(record) - 10u);
    memcpy(record + 10u, "ANCGAIN01", 10u);
    write_u16(record + 20u, 0x7081u);
    record[23] = 3u;
    record[24] = 1u;
    record[25] = 3u;
    record[26] = 1u;
    record[154] = 0xffu;
    record[166] = 1u;
    write_u16(record + 4u, phon_crc16_xmodem(record + 6u, sizeof(record) - 6u));
    assert(phon_anc_verify_and_migrate_gains(record) == PHON_OK);
    assert(record[20] == 0x82u && record[21] == 0x70u);
    assert(record[23] == 5u && record[24] == 3u && record[25] == 5u && record[26] == 3u);
    assert(record[154] == 0xffu && record[166] == 0u);
}

int main(void)
{
    check_gain_migration();
    uint8_t scene[FIXTURE_BYTES];
    phon_anc_coeff_layout_t layout;
    make_scene(scene);
    assert(phon_anc_check_coeff_layout(scene, sizeof(scene), &layout) == PHON_OK);
    assert(layout.scene == 1u && layout.sections[0][0] == 10u &&
           layout.sections[1][1] == 5u && layout.sections[1][3] == 7u);
    assert(layout.filters[0][0] == scene + DIRECTORY_END && layout.gain[0][0] == 1.0f);
    for (size_t len = 0u; len < sizeof(scene); ++len) {
        assert(phon_anc_check_coeff_layout(scene, len, &layout) == PHON_ERR_ARG);
    }
    assert(layout.scene == 0u);

    write_u16(scene + 6u, 0xffffu);
    assert(phon_anc_check_coeff_layout(scene, sizeof(scene), &layout) == PHON_ERR_NOSUP);
    make_scene(scene);
    write_u16(scene + 8u + 6u, 0x06u);
    assert(phon_anc_check_coeff_layout(scene, sizeof(scene), &layout) == PHON_ERR_ARG);
    make_scene(scene);
    write_u16(scene + 8u + 2u, 0xffffu);
    assert(phon_anc_check_coeff_layout(scene, sizeof(scene), &layout) == PHON_ERR_ARG);
    make_scene(scene);
    write_u16(scene + 8u + 4u, 11u * 13u);
    assert(phon_anc_check_coeff_layout(scene, sizeof(scene), &layout) == PHON_ERR_ARG);
    make_scene(scene);
    write_f32(scene + DIRECTORY_END + 9u, 0.0f);
    assert(phon_anc_check_coeff_layout(scene, sizeof(scene), &layout) == PHON_ERR_ARG);
    make_scene(scene);
    const uint8_t infinity[] = {0u, 0u, 0x80u, 0x7fu};
    memcpy(scene + DIRECTORY_END + 1u, infinity, sizeof(infinity));
    assert(phon_anc_check_coeff_layout(scene, sizeof(scene), &layout) == PHON_ERR_ARG);
    return 0;
}
