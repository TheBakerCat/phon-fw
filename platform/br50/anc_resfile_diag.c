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

#include "phon/hal/audio_hw.h"
#include "phon/hal/flash.h"
#include "phon/hal/flash_layout.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

#define PHON_XIP_START 0x04000000u
#define PHON_XIP_END   0x04200000u
#define PHON_ANC_GAIN_LIMIT  256u
#define PHON_ANC_COEFF_LIMIT 3840u
#define PHON_ANC_DB_HEADER   20u

static bool g_anc_db_initialized;

void phon_hal_anc_vfs_probe(bool coefficients, phon_anc_vfs_record_t *record)
{
    if (record == NULL) { return; }
    memset(record, 0, sizeof(*record));
    record->result = PHON_ERR_IO;

    const uint32_t flash_address = coefficients ? PHON_FLASH_ANCIF1_ADDR : PHON_FLASH_ANCIF_ADDR;
    const uint32_t flash_limit = coefficients ? PHON_ANC_COEFF_LIMIT : PHON_ANC_GAIN_LIMIT;
    const char *path = coefficients ? "flash/app/ANCIF1" : "flash/app/ANCIF";
    uint8_t raw[128];
    uint8_t resource[128];
    if (phon_hal_flash_read(flash_address, raw, 4u) != PHON_OK) { return; }

    const uint32_t total_len = (uint32_t)raw[0] | ((uint32_t)raw[1] << 8u) |
                               ((uint32_t)raw[2] << 16u) | ((uint32_t)raw[3] << 24u);
    if (total_len < 20u || total_len > flash_limit - 4u) {
        record->result = PHON_ERR_ARG;
        return;
    }
    const uint32_t length = total_len + 4u;
    const BOOT_INFO *boot = get_boot_info();
    if (boot == NULL || boot->sfc.sfc_base_addr > flash_address) {
        record->result = PHON_ERR_STATE;
        return;
    }
    const uint64_t mapped = (uint64_t)boot->sfc.app_addr +
                            flash_address - boot->sfc.sfc_base_addr;
    if (mapped < PHON_XIP_START || mapped + length > PHON_XIP_END) {
        record->result = PHON_ERR_STATE;
        return;
    }
    record->expected_address = (uint32_t)mapped;

    RESFILE *file = resfile_open(path);
    if (file == NULL) {
        record->result = PHON_ERR_NOSUP;
        return;
    }
    struct resfile_attrs attrs = { .attr = 0, .fsize = 0, .sclust = 0 };
    /* The linked SDK fills attrs, but its return value contains sclust. */
    (void)resfile_get_attrs(file, &attrs);
    record->file_size = attrs.fsize;
    record->mapped_address = attrs.sclust;
    if (attrs.sclust != record->expected_address ||
        attrs.fsize < length || attrs.fsize > flash_limit) {
        record->result = PHON_ERR_STATE;
        (void)resfile_close(file);
        return;
    }

    while (record->bytes_compared < length) {
        const uint32_t remaining = length - record->bytes_compared;
        const uint32_t take = remaining < sizeof(raw) ? remaining : sizeof(raw);
        phon_hal_wdt_kick();
        if (phon_hal_flash_read(flash_address + record->bytes_compared, raw, take) != PHON_OK ||
            resfile_read(file, resource, take) != (int)take) {
            break;
        }
        if (memcmp(raw, resource, take) != 0) {
            record->result = PHON_ERR_CRC;
            break;
        }
        record->bytes_compared += take;
        if (record->bytes_compared < length) {
            phon_hal_delay_ms(10u);
        }
    }
    if (record->bytes_compared == length) {
        record->result = PHON_OK;
    }
    (void)resfile_close(file);
}

const uint8_t *phon_hal_anc_db_probe(bool coefficients, const phon_anc_vfs_record_t *vfs,
                                    phon_anc_db_record_t *record)
{
    if (record == NULL) { return NULL; }
    *record = (phon_anc_db_record_t){ .result = PHON_ERR_ARG };
    if (vfs == NULL) { return NULL; }
    if (vfs->result != PHON_OK) {
        record->result = vfs->result;
        return NULL;
    }

    const uint32_t limit = coefficients ? PHON_ANC_COEFF_LIMIT : PHON_ANC_GAIN_LIMIT;
    if (vfs->mapped_address != vfs->expected_address ||
        vfs->mapped_address < PHON_XIP_START ||
        vfs->mapped_address > PHON_XIP_END - limit ||
        vfs->bytes_compared < PHON_ANC_DB_HEADER ||
        vfs->bytes_compared > limit || vfs->file_size < vfs->bytes_compared ||
        vfs->file_size > limit) {
        record->result = PHON_ERR_STATE;
        return NULL;
    }
    if (!g_anc_db_initialized) {
        if (anc_db_init() != 0) {
            record->result = PHON_ERR_IO;
            return NULL;
        }
        g_anc_db_initialized = true;
    }

    u32 size = 0u;
    const int *payload = anc_db_get(coefficients ? ANC_DB_COEFF : ANC_DB_GAIN, &size);
    record->payload_address = (uint32_t)(uintptr_t)payload;
    record->payload_size = size;
    if (payload == NULL) {
        record->result = PHON_ERR_IO;
        return NULL;
    }
    if (record->payload_address != vfs->expected_address + PHON_ANC_DB_HEADER ||
        size != vfs->bytes_compared - PHON_ANC_DB_HEADER) {
        record->result = PHON_ERR_STATE;
        return NULL;
    }
    record->result = PHON_OK;
    return (const uint8_t *)payload;
}
