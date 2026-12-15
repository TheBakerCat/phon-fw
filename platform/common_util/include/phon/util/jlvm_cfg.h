#ifndef PHON_UTIL_JLVM_CFG_H
#define PHON_UTIL_JLVM_CFG_H

/*
 * platform/common_util/include/phon/util/jlvm_cfg.h
 *
 * Pure C11, zero-heap, host-testable JieLi Ping-Pong VM & SysCfg/BTIF/VOTP
 * binary format engine (100% on-flash compatible with JieLi BR50/BR28 VM,
 * BTIF fixed-slot storage, cfg_tool.bin TLVs, and VOTP XIP TLVs).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* On-flash Ping-Pong Area Magic states (LE u32, monotonic 1->0 bit clearing) */
#define PHON_JLVM_MAGIC_ERASED      0xFFFFFFFFu
#define PHON_JLVM_MAGIC_COPY_START  0xFFFFFF5Au
#define PHON_JLVM_MAGIC_COPY_DONE   0xFFFF5A5Au
#define PHON_JLVM_MAGIC_ACTIVE      0xFF5A5A5Au
#define PHON_JLVM_MAGIC_DIRTY       0x5A5A5A5Au

#define PHON_JLVM_ID_MIN            1u
#define PHON_JLVM_ID_MAX            255u
#define PHON_JLVM_MAX_RECORD_LEN    4095u
#define PHON_JLVM_HDR_SIZE          4u
#define PHON_JLVM_WARN_PCT          80u

/* Error codes matching JieLi SDK VM_ERR / syscfg conventions */
#define PHON_JLVM_OK                0
#define PHON_JLVM_ERR_INDEX        (-256)
#define PHON_JLVM_ERR_DATA_LEN     (-254)
#define PHON_JLVM_ERR_NO_INDEX     (-253)
#define PHON_JLVM_ERR_READ_DATA    (-252)
#define PHON_JLVM_ERR_OVERFLOW     (-251)
#define PHON_JLVM_ERR_NOT_INIT     (-250)
#define PHON_JLVM_ERR_DEFRAG       (-248)
#define PHON_JLVM_ERR_INIT         (-247)
#define PHON_JLVM_ERR_BTIF_EXIST   (-247)

/* Abstract flash backend callbacks for host simulation and BR50 SFC NOR */
typedef struct {
    void *ctx;
    int (*read)(void *ctx, uint32_t addr, uint8_t *buf, uint32_t len);
    int (*write)(void *ctx, uint32_t addr, const uint8_t *buf, uint32_t len);
    int (*erase_unit)(void *ctx, uint32_t addr, uint32_t unit_size);
} phon_jlvm_flash_ops_t;

typedef struct {
    phon_jlvm_flash_ops_t ops;
    uint32_t base_addr;
    uint32_t total_size;
    uint32_t area_size;
    uint32_t erase_unit_size; /* 4096 (sector mode) or 256 (page mode) */
    uint8_t  active_area;     /* 0 or 1 */
    uint32_t write_pos;       /* byte offset within active area [4..area_size] */
    uint16_t offsets[256];    /* offset within active area per ID [1..255], 0 = absent */
    bool     initialized;
} phon_jlvm_t;

typedef struct {
    uint16_t id;
    uint16_t data_len;
} phon_jlcfg_btif_item_t;

typedef struct {
    uint32_t offset;
    uint16_t id;
    uint16_t len;
    uint8_t  crc8;
} phon_jlcfg_tlv_t;

/* JieLi hardware-compatible CRC16-XMODEM (poly 0x1021, init 0x0000) */
uint16_t phon_jlcfg_crc16(const uint8_t *data, size_t len, uint16_t init);

/* Shared 4-byte TLV header pack/unpack:
 * hdr[0] = crc8, hdr[1] = id[7:0], hdr[2] = (len[3:0] << 4) | id[11:8], hdr[3] = len[11:4] */
void phon_jlcfg_pack_hdr(uint8_t hdr[4], uint16_t id, uint16_t len, uint8_t crc8);
void phon_jlcfg_unpack_hdr(const uint8_t hdr[4], uint16_t *out_id, uint16_t *out_len, uint8_t *out_crc8);

/* Ping-Pong VM lifecycle and CRUD (100% on-flash compatible with JieLi vm.c.o) */
int  phon_jlvm_init(phon_jlvm_t *vm, const phon_jlvm_flash_ops_t *ops,
                    uint32_t base_addr, uint32_t total_size, bool page_mode);
int  phon_jlvm_read(const phon_jlvm_t *vm, uint16_t id, uint8_t *out_buf, uint16_t max_len);
int  phon_jlvm_write(phon_jlvm_t *vm, uint16_t id, const uint8_t *data, uint16_t len);
int  phon_jlvm_defrag(phon_jlvm_t *vm);
int  phon_jlvm_erase_all(phon_jlvm_t *vm);
bool phon_jlvm_needs_defrag(const phon_jlvm_t *vm);

/* TLV buffer scanner for XIP VOTP, cfg_tool.bin, and btif+512 patch regions */
bool phon_jlcfg_tlv_find_mem(const uint8_t *region, size_t region_len, uint16_t target_id,
                             const uint8_t **out_payload, uint16_t *out_len);
int  phon_jlcfg_tlv_read_mem(const uint8_t *region, size_t region_len, uint16_t target_id,
                             uint8_t *out_buf, uint16_t max_len);
int  phon_jlcfg_group_read_mem(const uint8_t *region, size_t region_len, uint16_t target_id,
                               uint16_t entry_data_len, uint8_t ver,
                               uint8_t *out_buf, uint16_t max_len);

/* BTIF fixed-slot table helpers (factory MAC / XO frequency offset slots) */
bool phon_jlcfg_btif_find_slot(const phon_jlcfg_btif_item_t *table, uint16_t id,
                               uint32_t *out_offset, uint16_t *out_data_len);
int  phon_jlcfg_btif_read(const phon_jlvm_flash_ops_t *ops, uint32_t btif_base,
                          const phon_jlcfg_btif_item_t *table, uint16_t id,
                          uint8_t *out_buf, uint16_t max_len);
int  phon_jlcfg_btif_write_once(const phon_jlvm_flash_ops_t *ops, uint32_t btif_base,
                                const phon_jlcfg_btif_item_t *table, uint16_t id,
                                const uint8_t *data, uint16_t len);
bool phon_jlcfg_btif_validate_all(const phon_jlvm_flash_ops_t *ops, uint32_t btif_base,
                                  const phon_jlcfg_btif_item_t *table);

#ifdef __cplusplus
}
#endif

#endif /* PHON_UTIL_JLVM_CFG_H */
