/*
 * Read-only comparison of factory ANC records through the SDK resource path.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "app_config.h"
#include "system/includes.h"
#include "boot.h"
#include "fs/resfile.h"
#include "media/anc.h"

#include "s40/hal/audio_hw.h"
#include "s40/hal/flash.h"
#include "s40/hal/flash_layout.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

#define S40_XIP_START 0x04000000u
#define S40_XIP_END   0x04200000u
#define S40_ANC_GAIN_LIMIT  256u
#define S40_ANC_COEFF_LIMIT 3840u
#define S40_ANC_DB_HEADER   20u

static bool g_anc_db_initialized;

void s40_hal_anc_vfs_probe(bool coefficients, s40_anc_vfs_record_t *record)
{
    if (record == NULL) { return; }
    memset(record, 0, sizeof(*record));
    record->result = S40_ERR_IO;

    const uint32_t flash_address = coefficients ? S40_FLASH_ANCIF1_ADDR : S40_FLASH_ANCIF_ADDR;
    const uint32_t flash_limit = coefficients ? S40_ANC_COEFF_LIMIT : S40_ANC_GAIN_LIMIT;
    const char *path = coefficients ? "flash/app/ANCIF1" : "flash/app/ANCIF";
    uint8_t raw[128];
    uint8_t resource[128];
    if (s40_hal_flash_read(flash_address, raw, 4u) != S40_OK) { return; }

    const uint32_t total_len = (uint32_t)raw[0] | ((uint32_t)raw[1] << 8u) |
                               ((uint32_t)raw[2] << 16u) | ((uint32_t)raw[3] << 24u);
    if (total_len < 20u || total_len > flash_limit - 4u) {
        record->result = S40_ERR_ARG;
        return;
    }
    const uint32_t length = total_len + 4u;
    const BOOT_INFO *boot = get_boot_info();
    if (boot == NULL || boot->sfc.sfc_base_addr > flash_address) {
        record->result = S40_ERR_STATE;
        return;
    }
    const uint64_t mapped = (uint64_t)boot->sfc.app_addr +
                            flash_address - boot->sfc.sfc_base_addr;
    if (mapped < S40_XIP_START || mapped + length > S40_XIP_END) {
        record->result = S40_ERR_STATE;
        return;
    }
    record->expected_address = (uint32_t)mapped;

    RESFILE *file = resfile_open(path);
    if (file == NULL) {
        record->result = S40_ERR_NOSUP;
        return;
    }
    struct resfile_attrs attrs = { .attr = 0, .fsize = 0, .sclust = 0 };
    /* The linked SDK fills attrs, but its return value contains sclust. */
    (void)resfile_get_attrs(file, &attrs);
    record->file_size = attrs.fsize;
    record->mapped_address = attrs.sclust;
    if (attrs.sclust != record->expected_address ||
        attrs.fsize < length || attrs.fsize > flash_limit) {
        record->result = S40_ERR_STATE;
        (void)resfile_close(file);
        return;
    }

    while (record->bytes_compared < length) {
        const uint32_t remaining = length - record->bytes_compared;
        const uint32_t take = remaining < sizeof(raw) ? remaining : sizeof(raw);
        s40_hal_wdt_kick();
        if (s40_hal_flash_read(flash_address + record->bytes_compared, raw, take) != S40_OK ||
            resfile_read(file, resource, take) != (int)take) {
            break;
        }
        if (memcmp(raw, resource, take) != 0) {
            record->result = S40_ERR_CRC;
            break;
        }
        record->bytes_compared += take;
        if (record->bytes_compared < length) {
            s40_hal_delay_ms(10u);
        }
    }
    if (record->bytes_compared == length) {
        record->result = S40_OK;
    }
    (void)resfile_close(file);
}

const uint8_t *s40_hal_anc_db_probe(bool coefficients, const s40_anc_vfs_record_t *vfs,
                                    s40_anc_db_record_t *record)
{
    if (record == NULL) { return NULL; }
    *record = (s40_anc_db_record_t){ .result = S40_ERR_ARG };
    if (vfs == NULL) { return NULL; }
    if (vfs->result != S40_OK) {
        record->result = vfs->result;
        return NULL;
    }

    const uint32_t limit = coefficients ? S40_ANC_COEFF_LIMIT : S40_ANC_GAIN_LIMIT;
    if (vfs->mapped_address != vfs->expected_address ||
        vfs->mapped_address < S40_XIP_START ||
        vfs->mapped_address > S40_XIP_END - limit ||
        vfs->bytes_compared < S40_ANC_DB_HEADER ||
        vfs->bytes_compared > limit || vfs->file_size < vfs->bytes_compared ||
        vfs->file_size > limit) {
        record->result = S40_ERR_STATE;
        return NULL;
    }
    if (!g_anc_db_initialized) {
        if (anc_db_init() != 0) {
            record->result = S40_ERR_IO;
            return NULL;
        }
        g_anc_db_initialized = true;
    }

    u32 size = 0u;
    const int *payload = anc_db_get(coefficients ? ANC_DB_COEFF : ANC_DB_GAIN, &size);
    record->payload_address = (uint32_t)(uintptr_t)payload;
    record->payload_size = size;
    if (payload == NULL) {
        record->result = S40_ERR_IO;
        return NULL;
    }
    if (record->payload_address != vfs->expected_address + S40_ANC_DB_HEADER ||
        size != vfs->bytes_compared - S40_ANC_DB_HEADER) {
        record->result = S40_ERR_STATE;
        return NULL;
    }
    record->result = S40_OK;
    return (const uint8_t *)payload;
}
