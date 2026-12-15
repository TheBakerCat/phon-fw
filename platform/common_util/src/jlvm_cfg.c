/*
 * platform/common_util/src/jlvm_cfg.c
 *
 * Pure C11, zero-heap, host-testable JieLi Ping-Pong VM & SysCfg/BTIF/VOTP
 * binary format engine (100% on-flash compatible with JieLi BR50/BR28 VM,
 * BTIF fixed-slot storage, cfg_tool.bin TLVs, and VOTP XIP TLVs).
 *
 * Stack discipline: every function keeps local stack frames <= 256 B.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/util/jlvm_cfg.h"

#include <string.h>

#define PHON_JLVM_CHUNK_BYTES 64u

uint16_t phon_jlcfg_crc16(const uint8_t *data, size_t len, uint16_t init)
{
    uint16_t crc = init;
    if (data == NULL) {
        return crc;
    }
    for (size_t i = 0u; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8u);
        for (uint8_t b = 0u; b < 8u; ++b) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1u) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1u);
            }
        }
    }
    return crc;
}

void phon_jlcfg_pack_hdr(uint8_t hdr[4], uint16_t id, uint16_t len, uint8_t crc8)
{
    hdr[0] = crc8;
    hdr[1] = (uint8_t)(id & 0xFFu);
    hdr[2] = (uint8_t)(((len & 0x0Fu) << 4u) | ((id >> 8u) & 0x0Fu));
    hdr[3] = (uint8_t)((len >> 4u) & 0xFFu);
}

void phon_jlcfg_unpack_hdr(const uint8_t hdr[4], uint16_t *out_id, uint16_t *out_len, uint8_t *out_crc8)
{
    const uint8_t  crc8 = hdr[0];
    const uint16_t id   = (uint16_t)((uint16_t)hdr[1] | (((uint16_t)(hdr[2] & 0x0Fu)) << 8u));
    const uint16_t len  = (uint16_t)(((uint16_t)(hdr[2] >> 4u)) | (((uint16_t)hdr[3]) << 4u));
    if (out_id != NULL)   { *out_id = id; }
    if (out_len != NULL)  { *out_len = len; }
    if (out_crc8 != NULL) { *out_crc8 = crc8; }
}

static uint32_t jlvm_read_u32_le(const uint8_t b[4])
{
    return (uint32_t)b[0] |
           ((uint32_t)b[1] << 8u) |
           ((uint32_t)b[2] << 16u) |
           ((uint32_t)b[3] << 24u);
}

static uint32_t jlvm_area_addr(const phon_jlvm_t *vm, uint8_t area)
{
    return vm->base_addr + ((area != 0u) ? vm->area_size : 0u);
}

static int jlvm_read_magic(const phon_jlvm_t *vm, uint8_t area, uint32_t *out_magic)
{
    uint8_t buf[4];
    if (vm->ops.read(vm->ops.ctx, jlvm_area_addr(vm, area), buf, 4u) != 0) {
        return PHON_JLVM_ERR_READ_DATA;
    }
    *out_magic = jlvm_read_u32_le(buf);
    return PHON_JLVM_OK;
}

/* Write ONLY the newly transitioning 0xFF -> 0x5A bytes so NOR never flips 0 -> 1. */
static int jlvm_write_magic(const phon_jlvm_t *vm, uint8_t area, uint32_t target_magic)
{
    uint8_t cur[4];
    const uint32_t addr = jlvm_area_addr(vm, area);
    if (vm->ops.read(vm->ops.ctx, addr, cur, 4u) != 0) {
        return PHON_JLVM_ERR_READ_DATA;
    }
    uint8_t dst[4];
    dst[0] = (uint8_t)(target_magic & 0xFFu);
    dst[1] = (uint8_t)((target_magic >> 8u) & 0xFFu);
    dst[2] = (uint8_t)((target_magic >> 16u) & 0xFFu);
    dst[3] = (uint8_t)((target_magic >> 24u) & 0xFFu);

    for (uint32_t i = 0u; i < 4u; ++i) {
        if (cur[i] != dst[i]) {
            if ((cur[i] & dst[i]) != dst[i]) {
                return PHON_JLVM_ERR_DEFRAG;
            }
            if (vm->ops.write(vm->ops.ctx, addr + i, &dst[i], 1u) != 0) {
                return PHON_JLVM_ERR_DEFRAG;
            }
        }
    }
    return PHON_JLVM_OK;
}

static int jlvm_erase_area(const phon_jlvm_t *vm, uint8_t area)
{
    const uint32_t base = jlvm_area_addr(vm, area);
    const uint32_t unit = vm->erase_unit_size;
    for (uint32_t off = 0u; off < vm->area_size; off += unit) {
        if (vm->ops.erase_unit(vm->ops.ctx, base + off, unit) != 0) {
            return PHON_JLVM_ERR_DEFRAG;
        }
    }
    return PHON_JLVM_OK;
}

static int jlvm_crc_flash_payload(const phon_jlvm_t *vm, uint32_t addr, uint16_t len, uint8_t *out_crc8)
{
    uint8_t chunk[PHON_JLVM_CHUNK_BYTES];
    uint16_t crc = 0u;
    uint32_t rem = len;
    uint32_t pos = addr;
    while (rem > 0u) {
        const uint32_t take = (rem > PHON_JLVM_CHUNK_BYTES) ? PHON_JLVM_CHUNK_BYTES : rem;
        if (vm->ops.read(vm->ops.ctx, pos, chunk, take) != 0) {
            return PHON_JLVM_ERR_READ_DATA;
        }
        crc = phon_jlcfg_crc16(chunk, take, crc);
        pos += take;
        rem -= take;
    }
    *out_crc8 = (uint8_t)(crc & 0xFFu);
    return PHON_JLVM_OK;
}

static bool jlvm_area_is_erased(const phon_jlvm_t *vm, uint8_t area)
{
    uint8_t chunk[PHON_JLVM_CHUNK_BYTES];
    const uint32_t base = jlvm_area_addr(vm, area);
    /* Sample header + first 64B and tail 64B (fast boot check matching stock). */
    for (uint32_t off = 0u; off < vm->area_size; off += vm->erase_unit_size) {
        const uint32_t take = (vm->erase_unit_size < PHON_JLVM_CHUNK_BYTES)
                                  ? vm->erase_unit_size : PHON_JLVM_CHUNK_BYTES;
        if (vm->ops.read(vm->ops.ctx, base + off, chunk, take) != 0) {
            return false;
        }
        for (uint32_t i = 0u; i < take; ++i) {
            if (chunk[i] != 0xFFu) {
                return false;
            }
        }
    }
    return true;
}

static void jlvm_scan_active_area(phon_jlvm_t *vm)
{
    memset(vm->offsets, 0, sizeof(vm->offsets));
    vm->write_pos = PHON_JLVM_HDR_SIZE;

    const uint32_t base = jlvm_area_addr(vm, vm->active_area);
    uint32_t off = PHON_JLVM_HDR_SIZE;
    while (off + PHON_JLVM_HDR_SIZE <= vm->area_size) {
        uint8_t hdr[4];
        if (vm->ops.read(vm->ops.ctx, base + off, hdr, 4u) != 0) {
            break;
        }
        if (hdr[0] == 0xFFu && hdr[1] == 0xFFu && hdr[2] == 0xFFu && hdr[3] == 0xFFu) {
            break;
        }
        uint16_t id = 0u, len = 0u;
        uint8_t expect_crc8 = 0u;
        phon_jlcfg_unpack_hdr(hdr, &id, &len, &expect_crc8);
        if (id < PHON_JLVM_ID_MIN || id > PHON_JLVM_ID_MAX ||
            len == 0u || len > PHON_JLVM_MAX_RECORD_LEN ||
            off + PHON_JLVM_HDR_SIZE + (uint32_t)len > vm->area_size) {
            break;
        }
        uint8_t calc_crc8 = 0u;
        if (jlvm_crc_flash_payload(vm, base + off + PHON_JLVM_HDR_SIZE, len, &calc_crc8) != PHON_JLVM_OK) {
            break;
        }
        if (calc_crc8 != expect_crc8) {
            break;
        }
        vm->offsets[id] = (uint16_t)off;
        off += PHON_JLVM_HDR_SIZE + (uint32_t)len;
    }
    vm->write_pos = off;
}

bool phon_jlvm_needs_defrag(const phon_jlvm_t *vm)
{
    if (vm == NULL || !vm->initialized || vm->area_size == 0u) {
        return false;
    }
    return (vm->write_pos * 100u) >= (vm->area_size * PHON_JLVM_WARN_PCT);
}

int phon_jlvm_defrag(phon_jlvm_t *vm)
{
    if (vm == NULL || !vm->initialized) {
        return PHON_JLVM_ERR_NOT_INIT;
    }

    const uint8_t src_area = vm->active_area;
    const uint8_t dst_area = (uint8_t)(src_area ^ 1u);
    const uint32_t src_base = jlvm_area_addr(vm, src_area);
    const uint32_t dst_base = jlvm_area_addr(vm, dst_area);

    if (jlvm_erase_area(vm, dst_area) != PHON_JLVM_OK) {
        return PHON_JLVM_ERR_DEFRAG;
    }
    if (jlvm_write_magic(vm, dst_area, PHON_JLVM_MAGIC_COPY_START) != PHON_JLVM_OK) {
        return PHON_JLVM_ERR_DEFRAG;
    }

    uint32_t dst_off = PHON_JLVM_HDR_SIZE;
    uint8_t chunk[PHON_JLVM_CHUNK_BYTES];

    for (uint16_t id = PHON_JLVM_ID_MIN; id <= PHON_JLVM_ID_MAX; ++id) {
        const uint16_t src_off = vm->offsets[id];
        if (src_off < PHON_JLVM_HDR_SIZE || (uint32_t)src_off + PHON_JLVM_HDR_SIZE > vm->area_size) {
            continue;
        }
        uint8_t hdr[4];
        if (vm->ops.read(vm->ops.ctx, src_base + src_off, hdr, 4u) != 0) {
            continue;
        }
        uint16_t rec_id = 0u, rec_len = 0u;
        uint8_t rec_crc8 = 0u;
        phon_jlcfg_unpack_hdr(hdr, &rec_id, &rec_len, &rec_crc8);
        if (rec_id != id || rec_len == 0u ||
            (uint32_t)src_off + PHON_JLVM_HDR_SIZE + rec_len > vm->area_size) {
            continue;
        }
        uint8_t calc_crc8 = 0u;
        if (jlvm_crc_flash_payload(vm, src_base + src_off + PHON_JLVM_HDR_SIZE, rec_len, &calc_crc8) != PHON_JLVM_OK ||
            calc_crc8 != rec_crc8) {
            continue;
        }
        if (dst_off + PHON_JLVM_HDR_SIZE + rec_len > vm->area_size) {
            return PHON_JLVM_ERR_OVERFLOW;
        }

        if (vm->ops.write(vm->ops.ctx, dst_base + dst_off, hdr, 4u) != 0) {
            return PHON_JLVM_ERR_DEFRAG;
        }
        uint32_t copied = 0u;
        while (copied < rec_len) {
            const uint32_t take = ((rec_len - copied) > PHON_JLVM_CHUNK_BYTES)
                                      ? PHON_JLVM_CHUNK_BYTES : (rec_len - copied);
            if (vm->ops.read(vm->ops.ctx, src_base + src_off + PHON_JLVM_HDR_SIZE + copied, chunk, take) != 0 ||
                vm->ops.write(vm->ops.ctx, dst_base + dst_off + PHON_JLVM_HDR_SIZE + copied, chunk, take) != 0) {
                return PHON_JLVM_ERR_DEFRAG;
            }
            copied += take;
        }
        dst_off += PHON_JLVM_HDR_SIZE + rec_len;
    }

    if (jlvm_write_magic(vm, dst_area, PHON_JLVM_MAGIC_COPY_DONE) != PHON_JLVM_OK) {
        return PHON_JLVM_ERR_DEFRAG;
    }
    if (jlvm_write_magic(vm, dst_area, PHON_JLVM_MAGIC_ACTIVE) != PHON_JLVM_OK) {
        return PHON_JLVM_ERR_DEFRAG;
    }
    (void)jlvm_write_magic(vm, src_area, PHON_JLVM_MAGIC_DIRTY);
    (void)jlvm_erase_area(vm, src_area);

    vm->active_area = dst_area;
    jlvm_scan_active_area(vm);
    return PHON_JLVM_OK;
}

int phon_jlvm_erase_all(phon_jlvm_t *vm)
{
    if (vm == NULL || vm->ops.read == NULL || vm->ops.write == NULL || vm->ops.erase_unit == NULL) {
        return PHON_JLVM_ERR_INIT;
    }
    if (jlvm_erase_area(vm, 0u) != PHON_JLVM_OK ||
        jlvm_erase_area(vm, 1u) != PHON_JLVM_OK) {
        return PHON_JLVM_ERR_INIT;
    }
    if (jlvm_write_magic(vm, 0u, PHON_JLVM_MAGIC_ACTIVE) != PHON_JLVM_OK) {
        return PHON_JLVM_ERR_INIT;
    }
    vm->active_area = 0u;
    vm->write_pos   = PHON_JLVM_HDR_SIZE;
    memset(vm->offsets, 0, sizeof(vm->offsets));
    vm->initialized = true;
    return PHON_JLVM_OK;
}

int phon_jlvm_init(phon_jlvm_t *vm, const phon_jlvm_flash_ops_t *ops,
                   uint32_t base_addr, uint32_t total_size, bool page_mode)
{
    if (vm == NULL || ops == NULL ||
        ops->read == NULL || ops->write == NULL || ops->erase_unit == NULL ||
        total_size < 512u || (total_size & 1u) != 0u) {
        return PHON_JLVM_ERR_INIT;
    }

    memset(vm, 0, sizeof(*vm));
    vm->ops        = *ops;
    vm->base_addr  = base_addr;
    vm->total_size = total_size;
    vm->area_size  = total_size / 2u;

    /* Match stock vm.c.o: page mode (256 B) only when total_size <= 16383; else 4 KiB sector mode. */
    if (page_mode && total_size <= 16383u && (vm->area_size % 256u) == 0u) {
        vm->erase_unit_size = 256u;
    } else if ((vm->area_size % 4096u) == 0u) {
        vm->erase_unit_size = 4096u;
    } else if ((vm->area_size % 256u) == 0u) {
        vm->erase_unit_size = 256u;
    } else {
        return PHON_JLVM_ERR_INIT;
    }

    if (vm->area_size > 65535u) {
        return PHON_JLVM_ERR_INIT;
    }

    uint32_t m0 = 0u, m1 = 0u;
    if (jlvm_read_magic(vm, 0u, &m0) != PHON_JLVM_OK ||
        jlvm_read_magic(vm, 1u, &m1) != PHON_JLVM_OK) {
        return PHON_JLVM_ERR_INIT;
    }

    if (m0 == PHON_JLVM_MAGIC_ACTIVE && m1 == PHON_JLVM_MAGIC_ERASED) {
        vm->active_area = 0u;
    } else if (m1 == PHON_JLVM_MAGIC_ACTIVE && m0 == PHON_JLVM_MAGIC_ERASED) {
        vm->active_area = 1u;
    } else if (m0 == PHON_JLVM_MAGIC_ACTIVE && m1 == PHON_JLVM_MAGIC_COPY_DONE) {
        /* Crash after defrag copy finished into area 1 -> cleanly promote area 1 (fixes stock bug!). */
        if (jlvm_write_magic(vm, 1u, PHON_JLVM_MAGIC_ACTIVE) != PHON_JLVM_OK) {
            return PHON_JLVM_ERR_INIT;
        }
        (void)jlvm_write_magic(vm, 0u, PHON_JLVM_MAGIC_DIRTY);
        (void)jlvm_erase_area(vm, 0u);
        vm->active_area = 1u;
    } else if (m1 == PHON_JLVM_MAGIC_ACTIVE && m0 == PHON_JLVM_MAGIC_COPY_DONE) {
        if (jlvm_write_magic(vm, 0u, PHON_JLVM_MAGIC_ACTIVE) != PHON_JLVM_OK) {
            return PHON_JLVM_ERR_INIT;
        }
        (void)jlvm_write_magic(vm, 1u, PHON_JLVM_MAGIC_DIRTY);
        (void)jlvm_erase_area(vm, 1u);
        vm->active_area = 0u;
    } else if (m0 == PHON_JLVM_MAGIC_COPY_DONE && m1 == PHON_JLVM_MAGIC_DIRTY) {
        if (jlvm_write_magic(vm, 0u, PHON_JLVM_MAGIC_ACTIVE) != PHON_JLVM_OK) {
            return PHON_JLVM_ERR_INIT;
        }
        (void)jlvm_erase_area(vm, 1u);
        vm->active_area = 0u;
    } else if (m1 == PHON_JLVM_MAGIC_COPY_DONE && m0 == PHON_JLVM_MAGIC_DIRTY) {
        if (jlvm_write_magic(vm, 1u, PHON_JLVM_MAGIC_ACTIVE) != PHON_JLVM_OK) {
            return PHON_JLVM_ERR_INIT;
        }
        (void)jlvm_erase_area(vm, 0u);
        vm->active_area = 1u;
    } else if (m0 == PHON_JLVM_MAGIC_ACTIVE) {
        /* Area 1 is DIRTY / COPY_START / stray -> keep area 0, clean area 1 */
        (void)jlvm_erase_area(vm, 1u);
        vm->active_area = 0u;
    } else if (m1 == PHON_JLVM_MAGIC_ACTIVE) {
        (void)jlvm_erase_area(vm, 0u);
        vm->active_area = 1u;
    } else if (m0 == PHON_JLVM_MAGIC_COPY_DONE) {
        if (jlvm_write_magic(vm, 0u, PHON_JLVM_MAGIC_ACTIVE) != PHON_JLVM_OK) {
            return PHON_JLVM_ERR_INIT;
        }
        (void)jlvm_erase_area(vm, 1u);
        vm->active_area = 0u;
    } else if (m1 == PHON_JLVM_MAGIC_COPY_DONE) {
        if (jlvm_write_magic(vm, 1u, PHON_JLVM_MAGIC_ACTIVE) != PHON_JLVM_OK) {
            return PHON_JLVM_ERR_INIT;
        }
        (void)jlvm_erase_area(vm, 0u);
        vm->active_area = 1u;
    } else {
        return phon_jlvm_erase_all(vm);
    }

    vm->initialized = true;
    jlvm_scan_active_area(vm);

    const uint8_t inactive = (uint8_t)(vm->active_area ^ 1u);
    if (!jlvm_area_is_erased(vm, inactive)) {
        (void)jlvm_erase_area(vm, inactive);
    }
    if (phon_jlvm_needs_defrag(vm)) {
        (void)phon_jlvm_defrag(vm);
    }
    return PHON_JLVM_OK;
}

int phon_jlvm_read(const phon_jlvm_t *vm, uint16_t id, uint8_t *out_buf, uint16_t max_len)
{
    if (vm == NULL || !vm->initialized) {
        return PHON_JLVM_ERR_NOT_INIT;
    }
    if (id < PHON_JLVM_ID_MIN || id > PHON_JLVM_ID_MAX) {
        return PHON_JLVM_ERR_INDEX;
    }
    if (out_buf == NULL || max_len == 0u) {
        return PHON_JLVM_ERR_DATA_LEN;
    }

    const uint16_t off = vm->offsets[id];
    if (off < PHON_JLVM_HDR_SIZE || (uint32_t)off + PHON_JLVM_HDR_SIZE > vm->area_size) {
        return PHON_JLVM_ERR_NO_INDEX;
    }

    const uint32_t base = jlvm_area_addr(vm, vm->active_area);
    uint8_t hdr[4];
    if (vm->ops.read(vm->ops.ctx, base + off, hdr, 4u) != 0) {
        return PHON_JLVM_ERR_READ_DATA;
    }

    uint16_t rec_id = 0u, rec_len = 0u;
    uint8_t expect_crc8 = 0u;
    phon_jlcfg_unpack_hdr(hdr, &rec_id, &rec_len, &expect_crc8);
    if (rec_id != id || rec_len == 0u ||
        (uint32_t)off + PHON_JLVM_HDR_SIZE + rec_len > vm->area_size) {
        return PHON_JLVM_ERR_READ_DATA;
    }
    /* Match stock vm.c.o vm_read_flash(): validate CRC16 over the full stored record,
     * then copy min(rec_len, max_len) bytes into out_buf (used by btstack Classic DB reads). */
    const uint32_t data_addr = base + off + PHON_JLVM_HDR_SIZE;
    if (rec_len <= max_len) {
        if (vm->ops.read(vm->ops.ctx, data_addr, out_buf, rec_len) != 0) {
            return PHON_JLVM_ERR_READ_DATA;
        }
        const uint8_t calc_crc8 = (uint8_t)(phon_jlcfg_crc16(out_buf, rec_len, 0u) & 0xFFu);
        if (calc_crc8 != expect_crc8) {
            return PHON_JLVM_ERR_READ_DATA;
        }
        return (int)rec_len;
    }

    uint8_t calc_crc8 = 0u;
    if (jlvm_crc_flash_payload(vm, data_addr, rec_len, &calc_crc8) != PHON_JLVM_OK ||
        calc_crc8 != expect_crc8) {
        return PHON_JLVM_ERR_READ_DATA;
    }
    if (vm->ops.read(vm->ops.ctx, data_addr, out_buf, max_len) != 0) {
        return PHON_JLVM_ERR_READ_DATA;
    }
    return (int)max_len;
}

static bool jlvm_record_matches_data(const phon_jlvm_t *vm, uint16_t id,
                                     const uint8_t *data, uint16_t len, uint8_t crc8)
{
    const uint16_t off = vm->offsets[id];
    if (off < PHON_JLVM_HDR_SIZE || (uint32_t)off + PHON_JLVM_HDR_SIZE + len > vm->area_size) {
        return false;
    }
    const uint32_t base = jlvm_area_addr(vm, vm->active_area);
    uint8_t hdr[4];
    if (vm->ops.read(vm->ops.ctx, base + off, hdr, 4u) != 0) {
        return false;
    }
    uint16_t rec_id = 0u, rec_len = 0u;
    uint8_t rec_crc8 = 0u;
    phon_jlcfg_unpack_hdr(hdr, &rec_id, &rec_len, &rec_crc8);
    if (rec_id != id || rec_len != len || rec_crc8 != crc8) {
        return false;
    }
    uint8_t chunk[PHON_JLVM_CHUNK_BYTES];
    uint32_t checked = 0u;
    while (checked < len) {
        const uint32_t take = ((len - checked) > PHON_JLVM_CHUNK_BYTES)
                                  ? PHON_JLVM_CHUNK_BYTES : (len - checked);
        if (vm->ops.read(vm->ops.ctx, base + off + PHON_JLVM_HDR_SIZE + checked, chunk, take) != 0) {
            return false;
        }
        if (memcmp(chunk, data + checked, take) != 0) {
            return false;
        }
        checked += take;
    }
    return true;
}

int phon_jlvm_write(phon_jlvm_t *vm, uint16_t id, const uint8_t *data, uint16_t len)
{
    if (vm == NULL || !vm->initialized) {
        return PHON_JLVM_ERR_NOT_INIT;
    }
    if (id < PHON_JLVM_ID_MIN || id > PHON_JLVM_ID_MAX) {
        return PHON_JLVM_ERR_INDEX;
    }
    if (data == NULL || len == 0u || len > PHON_JLVM_MAX_RECORD_LEN) {
        return PHON_JLVM_ERR_DATA_LEN;
    }

    const uint8_t crc8 = (uint8_t)(phon_jlcfg_crc16(data, len, 0u) & 0xFFu);
    if (jlvm_record_matches_data(vm, id, data, len, crc8)) {
        return (int)len;
    }

    const uint32_t need = PHON_JLVM_HDR_SIZE + (uint32_t)len;
    if (vm->write_pos + need > vm->area_size) {
        const int drc = phon_jlvm_defrag(vm);
        if (drc != PHON_JLVM_OK) {
            return drc;
        }
        if (vm->write_pos + need > vm->area_size) {
            return PHON_JLVM_ERR_OVERFLOW;
        }
    }

    const uint32_t base = jlvm_area_addr(vm, vm->active_area);
    const uint32_t rec_off = vm->write_pos;
    uint8_t hdr[4];
    phon_jlcfg_pack_hdr(hdr, id, len, crc8);

    /* Write payload first, then header last so a power cut leaves header as 0xFFFFFFFF (cleanly skipped). */
    if (vm->ops.write(vm->ops.ctx, base + rec_off + PHON_JLVM_HDR_SIZE, data, len) != 0 ||
        vm->ops.write(vm->ops.ctx, base + rec_off, hdr, PHON_JLVM_HDR_SIZE) != 0) {
        return PHON_JLVM_ERR_OVERFLOW;
    }

    vm->offsets[id] = (uint16_t)rec_off;
    vm->write_pos   = rec_off + need;

    if (phon_jlvm_needs_defrag(vm)) {
        (void)phon_jlvm_defrag(vm);
    }
    return (int)len;
}

/* ---------------- TLV Scanner (cfg_tool.bin, btif+512 patch, VOTP XIP) ---------------- */

bool phon_jlcfg_tlv_find_mem(const uint8_t *region, size_t region_len, uint16_t target_id,
                             const uint8_t **out_payload, uint16_t *out_len)
{
    if (region == NULL || region_len < 4u) {
        return false;
    }
    size_t pos = 0u;
    const uint8_t *found_ptr = NULL;
    uint16_t found_len = 0u;

    while (pos + 4u <= region_len) {
        uint16_t id = 0u, len = 0u;
        uint8_t expect_crc8 = 0u;
        phon_jlcfg_unpack_hdr(region + pos, &id, &len, &expect_crc8);
        if (len == 0u || len == 0x0FFFu || pos + 4u + (size_t)len > region_len) {
            break;
        }
        const uint8_t *payload = region + pos + 4u;
        const uint8_t calc_crc8 = (uint8_t)(phon_jlcfg_crc16(payload, len, 0u) & 0xFFu);
        if (calc_crc8 != expect_crc8) {
            break;
        }
        if (id == target_id) {
            found_ptr = payload;
            found_len = len;
        }
        pos += 4u + (size_t)len;
    }
    if (found_ptr == NULL) {
        return false;
    }
    if (out_payload != NULL) { *out_payload = found_ptr; }
    if (out_len != NULL)     { *out_len = found_len; }
    return true;
}

int phon_jlcfg_tlv_read_mem(const uint8_t *region, size_t region_len, uint16_t target_id,
                            uint8_t *out_buf, uint16_t max_len)
{
    if (out_buf == NULL || max_len == 0u) {
        return PHON_JLVM_ERR_DATA_LEN;
    }
    const uint8_t *payload = NULL;
    uint16_t len = 0u;
    if (!phon_jlcfg_tlv_find_mem(region, region_len, target_id, &payload, &len)) {
        return PHON_JLVM_ERR_NO_INDEX;
    }
    if (len > max_len) {
        return PHON_JLVM_ERR_DATA_LEN;
    }
    memcpy(out_buf, payload, len);
    return (int)len;
}

int phon_jlcfg_group_read_mem(const uint8_t *region, size_t region_len, uint16_t target_id,
                              uint16_t entry_data_len, uint8_t ver,
                              uint8_t *out_buf, uint16_t max_len)
{
    if (out_buf == NULL || max_len == 0u || entry_data_len == 0u) {
        return PHON_JLVM_ERR_DATA_LEN;
    }
    const uint8_t *payload = NULL;
    uint16_t total_len = 0u;
    if (!phon_jlcfg_tlv_find_mem(region, region_len, target_id, &payload, &total_len)) {
        return PHON_JLVM_ERR_NO_INDEX;
    }
    /* Stock group_item_table layout: repeated [u8 valid_flag, u8 data[entry_data_len]]. */
    const uint32_t stride = 1u + (uint32_t)entry_data_len;
    const uint32_t off = (uint32_t)ver * stride;
    if (off + stride > total_len) {
        /* Fallback: single raw item without valid_flag prefix when ver == 0 */
        if (ver == 0u && total_len <= max_len) {
            memcpy(out_buf, payload, total_len);
            return (int)total_len;
        }
        return PHON_JLVM_ERR_NO_INDEX;
    }
    if (payload[off] == 0u) {
        return PHON_JLVM_ERR_NO_INDEX;
    }
    if (entry_data_len > max_len) {
        return PHON_JLVM_ERR_DATA_LEN;
    }
    memcpy(out_buf, payload + off + 1u, entry_data_len);
    return (int)entry_data_len;
}

/* ---------------- BTIF Fixed-Slot Table Engine ---------------- */

bool phon_jlcfg_btif_find_slot(const phon_jlcfg_btif_item_t *table, uint16_t id,
                               uint32_t *out_offset, uint16_t *out_data_len)
{
    if (table == NULL || id == 0u) {
        return false;
    }
    uint32_t off = 0u;
    for (unsigned i = 0u; i < 64u; ++i) {
        if (table[i].id == 0u && table[i].data_len == 0u) {
            break;
        }
        if (table[i].id == id) {
            if (out_offset != NULL)   { *out_offset = off; }
            if (out_data_len != NULL) { *out_data_len = table[i].data_len; }
            return true;
        }
        off += 4u + (uint32_t)table[i].data_len;
    }
    return false;
}

int phon_jlcfg_btif_read(const phon_jlvm_flash_ops_t *ops, uint32_t btif_base,
                         const phon_jlcfg_btif_item_t *table, uint16_t id,
                         uint8_t *out_buf, uint16_t max_len)
{
    if (ops == NULL || ops->read == NULL || out_buf == NULL || max_len == 0u) {
        return PHON_JLVM_ERR_DATA_LEN;
    }
    uint32_t slot_off = 0u;
    uint16_t slot_len = 0u;
    if (!phon_jlcfg_btif_find_slot(table, id, &slot_off, &slot_len)) {
        return PHON_JLVM_ERR_NO_INDEX;
    }
    if (slot_len == 0u || slot_len > max_len) {
        return PHON_JLVM_ERR_DATA_LEN;
    }

    uint8_t hdr[4];
    if (ops->read(ops->ctx, btif_base + slot_off, hdr, 4u) != 0) {
        return PHON_JLVM_ERR_READ_DATA;
    }
    if (hdr[0] == 0xFFu && hdr[1] == 0xFFu && hdr[2] == 0xFFu && hdr[3] == 0xFFu) {
        return PHON_JLVM_ERR_NO_INDEX;
    }

    uint16_t rec_id = 0u, rec_len = 0u;
    uint8_t expect_crc8 = 0u;
    phon_jlcfg_unpack_hdr(hdr, &rec_id, &rec_len, &expect_crc8);
    if (rec_id != id || rec_len == 0u || rec_len > slot_len || rec_len > max_len) {
        return PHON_JLVM_ERR_READ_DATA;
    }
    if (ops->read(ops->ctx, btif_base + slot_off + 4u, out_buf, rec_len) != 0) {
        return PHON_JLVM_ERR_READ_DATA;
    }
    const uint8_t calc_crc8 = (uint8_t)(phon_jlcfg_crc16(out_buf, rec_len, 0u) & 0xFFu);
    if (calc_crc8 != expect_crc8) {
        return PHON_JLVM_ERR_READ_DATA;
    }
    return (int)rec_len;
}

int phon_jlcfg_btif_write_once(const phon_jlvm_flash_ops_t *ops, uint32_t btif_base,
                               const phon_jlcfg_btif_item_t *table, uint16_t id,
                               const uint8_t *data, uint16_t len)
{
    if (ops == NULL || ops->read == NULL || ops->write == NULL || data == NULL || len == 0u) {
        return PHON_JLVM_ERR_DATA_LEN;
    }
    uint32_t slot_off = 0u;
    uint16_t slot_len = 0u;
    if (!phon_jlcfg_btif_find_slot(table, id, &slot_off, &slot_len)) {
        return PHON_JLVM_ERR_NO_INDEX;
    }
    if (len > slot_len) {
        return PHON_JLVM_ERR_DATA_LEN;
    }

    /* Check slot is blank (0xFF); stock btif_area_write returns -247 if already written. */
    uint8_t hdr[4];
    if (ops->read(ops->ctx, btif_base + slot_off, hdr, 4u) != 0) {
        return PHON_JLVM_ERR_READ_DATA;
    }
    if (hdr[0] != 0xFFu || hdr[1] != 0xFFu || hdr[2] != 0xFFu || hdr[3] != 0xFFu) {
        return PHON_JLVM_ERR_BTIF_EXIST;
    }

    const uint8_t crc8 = (uint8_t)(phon_jlcfg_crc16(data, len, 0u) & 0xFFu);
    phon_jlcfg_pack_hdr(hdr, id, len, crc8);
    if (ops->write(ops->ctx, btif_base + slot_off + 4u, data, len) != 0 ||
        ops->write(ops->ctx, btif_base + slot_off, hdr, 4u) != 0) {
        return PHON_JLVM_ERR_OVERFLOW;
    }
    return (int)len;
}

bool phon_jlcfg_btif_validate_all(const phon_jlvm_flash_ops_t *ops, uint32_t btif_base,
                                  const phon_jlcfg_btif_item_t *table)
{
    if (ops == NULL || ops->read == NULL || table == NULL) {
        return false;
    }
    uint32_t off = 0u;
    uint8_t buf[PHON_JLVM_CHUNK_BYTES];
    for (unsigned i = 0u; i < 64u; ++i) {
        if (table[i].id == 0u && table[i].data_len == 0u) {
            break;
        }
        uint8_t hdr[4];
        if (ops->read(ops->ctx, btif_base + off, hdr, 4u) != 0) {
            return false;
        }
        if (hdr[0] != 0xFFu || hdr[1] != 0xFFu || hdr[2] != 0xFFu || hdr[3] != 0xFFu) {
            uint16_t rec_id = 0u, rec_len = 0u;
            uint8_t expect_crc8 = 0u;
            phon_jlcfg_unpack_hdr(hdr, &rec_id, &rec_len, &expect_crc8);
            if (rec_id != table[i].id || rec_len == 0u || rec_len > table[i].data_len) {
                return false;
            }
            uint16_t crc = 0u;
            uint32_t rem = rec_len;
            uint32_t pos = btif_base + off + 4u;
            while (rem > 0u) {
                const uint32_t take = (rem > PHON_JLVM_CHUNK_BYTES) ? PHON_JLVM_CHUNK_BYTES : rem;
                if (ops->read(ops->ctx, pos, buf, take) != 0) {
                    return false;
                }
                crc = phon_jlcfg_crc16(buf, take, crc);
                pos += take;
                rem -= take;
            }
            if ((uint8_t)(crc & 0xFFu) != expect_crc8) {
                return false;
            }
        }
        off += 4u + (uint32_t)table[i].data_len;
    }
    return true;
}
