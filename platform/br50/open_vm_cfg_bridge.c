/*
 * platform/br50/open_vm_cfg_bridge.c
 *
 * Wave 6 (R1b): Open C11 BR50 VM + SysCfg / BTIF / CfgBin / VOTP bridge
 * replacing closed vm.a (vm.c.o) and closed cfg_tool.a (cfg_btif.c.o,
 * syscfg_api.c.o, cfg_otp.c.o, cfg_bin.c.o), built atop pure-C11
 * platform/common_util/src/jlvm_cfg.c.
 *
 * Preserves 100% on-flash binary compatibility with existing JieLi VM
 * partitions (BT pairings, XO frequency trims, DAC trims), BTIF fixed slots,
 * cfg_tool.bin + btif+512 overrides, and XIP VOTP records.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/util/jlvm_cfg.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "app_config.h"
#include "system/includes.h"
#include "boot.h"
#include "fs/resfile.h"
#include "fs/sdfile.h"
#include "utils/syscfg_id.h"
#include "utils/device/vm.h"
#include "utils/device/ioctl_cmds.h"
#include "asm/sfc_norflash_api.h"

extern int norflash_origin_read(u8 *buf, u32 offset, u32 len);
extern void sdfile_get_votp_cfg_addr_len(u32 *addr, u32 *len);
extern u32 sdfile_flash_addr2cpu_addr(u32 offset);
extern u32 sdfile_cpu_addr2flash_addr(u32 cpu_addr);

extern const struct btif_item btif_table[];
extern const int vm_max_page_align_size_config;
extern const int vm_max_sector_align_size_config;

/* ABI layout invariants verified against SDK headers & disassembly */
_Static_assert(sizeof(struct syscfg_operataions) == 28u,
               "syscfg_operataions must be 28 bytes");
_Static_assert(sizeof(struct btif_item) == 4u,
               "btif_item must be 4 bytes");
_Static_assert(sizeof(struct btif_item) == sizeof(phon_jlcfg_btif_item_t),
               "phon_jlcfg_btif_item_t must match SDK struct btif_item");

struct phon_bt_vm_file_abi {
    int (*open)(int id, int fsize);
    int (*read)(void *buf, int len);
    int (*write)(void *buf, int len);
    int (*seek)(int from, int pos);
    int (*close)(void);
};
_Static_assert(sizeof(struct phon_bt_vm_file_abi) == 20u,
               "bt_vm_interface syscfg_file must be 20 bytes");

/* ---------------- Thread-Safe Lock (Safe Pre-OS, Post-OS, Never in IRQ) ---------------- */

static OS_MUTEX g_syscfg_mutex;
static bool     g_syscfg_mutex_ready;

static int open_vm_cfg_mutex_init(void)
{
    if (!g_syscfg_mutex_ready && os_mutex_create(&g_syscfg_mutex) == 0) {
        g_syscfg_mutex_ready = true;
    }
    return 0;
}
early_initcall(open_vm_cfg_mutex_init);

static bool syscfg_lock(void)
{
    if (!g_syscfg_mutex_ready || cpu_in_irq() || cpu_irq_disabled()) {
        return false;
    }
    return os_mutex_pend(&g_syscfg_mutex, 0) == 0;
}

static void syscfg_unlock(bool locked)
{
    if (locked && g_syscfg_mutex_ready) {
        (void)os_mutex_post(&g_syscfg_mutex);
    }
}

/* ---------------- Low-Level BR50 SFC Flash Callbacks ---------------- */

static int br50_flash_read(void *ctx, uint32_t addr, uint8_t *buf, uint32_t len)
{
    (void)ctx;
    if (buf == NULL || len == 0u) {
        return -1;
    }
    const int rc = norflash_read(NULL, buf, len, addr);
    return (rc == (int)len) ? 0 : -1;
}

static int br50_flash_write(void *ctx, uint32_t addr, const uint8_t *buf, uint32_t len)
{
    (void)ctx;
    if (buf == NULL || len == 0u) {
        return -1;
    }
    const int rc = norflash_write(NULL, (void *)(uintptr_t)buf, len, addr);
    return (rc == (int)len) ? 0 : -1;
}

static int br50_flash_erase_unit(void *ctx, uint32_t addr, uint32_t unit_size)
{
    (void)ctx;
    const u32 cmd = (unit_size <= 256u) ? IOCTL_ERASE_PAGE : IOCTL_ERASE_SECTOR;
    return (norflash_ioctl(NULL, cmd, addr) == 0) ? 0 : -1;
}

static const phon_jlvm_flash_ops_t k_br50_flash_ops = {
    .ctx        = NULL,
    .read       = br50_flash_read,
    .write      = br50_flash_write,
    .erase_unit = br50_flash_erase_unit,
};

/* ---------------- Backend 1: Ping-Pong VM (`vm.c.o` Replacement) ---------------- */

static phon_jlvm_t g_vm;

static int open_vm_init_internal(void)
{
    if (g_vm.initialized) {
        return 0;
    }
    struct vm_info vm_info;
    memset(&vm_info, 0, sizeof(vm_info));
    if (norflash_ioctl(NULL, IOCTL_GET_VM_INFO, (u32)(uintptr_t)&vm_info) != 0 ||
        vm_info.vm_saddr == 0u || vm_info.vm_size < 512u) {
        return VM_ERR_INIT;
    }

    const bool page_mode = (vm_info.align == 1u);
    const u32 cfg_kb = (u32)(page_mode ? vm_max_page_align_size_config : vm_max_sector_align_size_config);
    u32 max_bytes = (cfg_kb > 0u) ? (cfg_kb << 10u) : vm_info.vm_size;
    u32 vm_len = (vm_info.vm_size < max_bytes) ? vm_info.vm_size : max_bytes;
    if (vm_len < 512u) {
        vm_len = vm_info.vm_size;
    }
    return phon_jlvm_init(&g_vm, &k_br50_flash_ops, vm_info.vm_saddr, vm_len, page_mode);
}

static int open_vm_check_id(u16 item_id)
{
    return (item_id >= PHON_JLVM_ID_MIN && item_id <= PHON_JLVM_ID_MAX) ? 1 : 0;
}

s32 vm_open(u16 index)
{
    if (index < PHON_JLVM_ID_MIN || index > PHON_JLVM_ID_MAX) {
        return 0;
    }
    return (s32)index;
}

VM_ERR vm_close(vm_hdl hdl)
{
    (void)hdl;
    return VM_ERR_NONE;
}

s32 vm_read(vm_hdl hdl, void *data_buf, u16 len)
{
    const bool locked = syscfg_lock();
    const s32 rc = (s32)phon_jlvm_read(&g_vm, hdl, (uint8_t *)data_buf, len);
    syscfg_unlock(locked);
    return rc;
}

s32 vm_write(vm_hdl hdl, const void *data_buf, u16 len)
{
    const bool locked = syscfg_lock();
    const s32 rc = (s32)phon_jlvm_write(&g_vm, hdl, (const uint8_t *)data_buf, len);
    syscfg_unlock(locked);
    return rc;
}

VM_ERR vm_eraser(void)
{
    const bool locked = syscfg_lock();
    const int rc = phon_jlvm_erase_all(&g_vm);
    syscfg_unlock(locked);
    return (rc == PHON_JLVM_OK) ? VM_ERR_NONE : VM_ERR_INIT;
}

void vm_check_all(u8 level)
{
    const bool locked = syscfg_lock();
    if (g_vm.initialized && level != 0u && phon_jlvm_needs_defrag(&g_vm)) {
        (void)phon_jlvm_defrag(&g_vm);
    }
    syscfg_unlock(locked);
}

VM_ERR vm_flush2flash(u8 off)
{
    (void)off;
    return VM_ERR_NONE;
}

bool sfc_erase_zone(u32 addr, u32 len)
{
    const u32 unit = (g_vm.initialized && g_vm.erase_unit_size != 0u)
                         ? g_vm.erase_unit_size : 4096u;
    const u32 cmd = (unit <= 256u) ? IOCTL_ERASE_PAGE : IOCTL_ERASE_SECTOR;
    const bool locked = syscfg_lock();
    bool ok = true;
    for (u32 off = 0u; off < len; off += unit) {
        if (norflash_ioctl(NULL, cmd, addr + off) != 0) {
            ok = false;
            break;
        }
    }
    syscfg_unlock(locked);
    return ok;
}

static int open_vm_ops_read(u16 item_id, void *buf, u16 len)
{
    return vm_read(item_id, buf, len);
}

static int open_vm_ops_write(u16 item_id, const void *buf, u16 len)
{
    return vm_write(item_id, buf, len);
}

REGISTER_SYSCFG_OPS(cfg_vm, 1) = {
    .init        = open_vm_init_internal,
    .check_id    = open_vm_check_id,
    .read        = open_vm_ops_read,
    .write       = open_vm_ops_write,
    .dma_write   = NULL,
    .read_string = NULL,
    .ptr_read    = NULL,
};

const struct syscfg_operataions *get_syscfg_vm_ops(void)
{
    return &cfg_vm;
}

void syscfg_vm_enable(void) {}

/* ---------------- BTStack `bt_vm_interface()` Singleton File Adapter ---------------- */

static struct {
    int id;
    int fptr;
    int fsize;
} g_rwfile;

static int rw_cfg_file_open(int id, int fsize)
{
    if (id <= 0 || fsize <= 0 || fsize > 64) {
        g_rwfile.id = 0;
        g_rwfile.fptr = 0;
        g_rwfile.fsize = 0;
        return 0;
    }
    const s32 hdl = vm_open((u16)id);
    if (hdl <= 0) {
        return 0;
    }
    g_rwfile.id    = (int)hdl;
    g_rwfile.fptr  = 0;
    g_rwfile.fsize = fsize;
    return 1;
}

static int rw_cfg_file_read(void *buf, int len)
{
    if (g_rwfile.id <= 0 || buf == NULL || len <= 0) {
        return 0;
    }
    if (g_rwfile.fptr < 0 || g_rwfile.fptr + len > g_rwfile.fsize || g_rwfile.fsize > 64) {
        return 0;
    }
    /* Match stock vm.c.o rw_cfg_file_read(): prefill 0xFF (empty btstack remote_db sentinel),
     * ignore VM_READ_NO_INDEX so database_file.c advances dbf_fptr across empty slots,
     * and always return len. */
    uint8_t tmp[64];
    memset(tmp, 0xFF, sizeof(tmp));
    (void)syscfg_read((u16)g_rwfile.id, tmp, (u16)g_rwfile.fsize);
    memcpy(buf, tmp + g_rwfile.fptr, (size_t)len);
    g_rwfile.fptr += len;
    return len;
}

static int rw_cfg_file_write(void *buf, int len)
{
    if (g_rwfile.id <= 0 || buf == NULL || len <= 0) {
        return 0;
    }
    if (g_rwfile.fptr < 0 || g_rwfile.fptr + len > g_rwfile.fsize || g_rwfile.fsize > 64) {
        return 0;
    }
    if (len == g_rwfile.fsize && g_rwfile.fptr == 0) {
        (void)syscfg_write((u16)g_rwfile.id, buf, (u16)len);
    } else {
        uint8_t tmp[64];
        memset(tmp, 0xFF, sizeof(tmp));
        const int cur = syscfg_read((u16)g_rwfile.id, tmp, (u16)g_rwfile.fsize);
        memcpy(tmp + g_rwfile.fptr, buf, (size_t)len);
        u16 wlen = (u16)(g_rwfile.fptr + len);
        if (cur > (int)wlen && cur <= g_rwfile.fsize) {
            wlen = (u16)cur;
        }
        (void)syscfg_write((u16)g_rwfile.id, tmp, wlen);
    }
    g_rwfile.fptr += len;
    return len;
}

static int rw_cfg_file_seek(int from, int pos)
{
    int next = g_rwfile.fptr;
    if (from == 0) {
        next = pos;
    } else if (from == 1) {
        next += pos;
    } else if (from == 2) {
        next = g_rwfile.fsize + pos;
    }
    if (next < 0) {
        next = 0;
    }
    if (next > g_rwfile.fsize) {
        next = g_rwfile.fsize;
    }
    g_rwfile.fptr = next;
    return 0;
}

static int rw_cfg_file_close(void)
{
    g_rwfile.id    = 0;
    g_rwfile.fptr  = 0;
    g_rwfile.fsize = 0;
    return 0;
}

static const struct phon_bt_vm_file_abi g_bt_rw_file = {
    .open  = rw_cfg_file_open,
    .read  = rw_cfg_file_read,
    .write = rw_cfg_file_write,
    .seek  = rw_cfg_file_seek,
    .close = rw_cfg_file_close,
};

void *bt_vm_interface(void)
{
    memset(&g_rwfile, 0, sizeof(g_rwfile));
    return (void *)(uintptr_t)&g_bt_rw_file;
}

/* ---------------- Backend 2: BTIF Fixed-Slot Area (`cfg_btif.c.o` Replacement) ---------------- */

static u32  g_btif_addr;
static u32  g_btif_len;
static bool g_btif_ready;

static const phon_jlcfg_btif_item_t *open_btif_table(void)
{
    return (const phon_jlcfg_btif_item_t *)(const void *)btif_table;
}

static int open_btif_init(void)
{
    if (g_btif_ready) {
        return 0;
    }
    RESFILE *fp = resfile_open("flash/app/btif");
    if (fp == NULL) {
        return -1;
    }
    struct resfile_attrs attrs;
    memset(&attrs, 0, sizeof(attrs));
    const int rc = resfile_get_attrs(fp, &attrs);
    (void)resfile_close(fp);
    if (rc != RESFILE_ERR_NONE || attrs.sclust == 0u || attrs.fsize == 0u) {
        return -1;
    }
    /* resfile_get_attrs() returns XIP CPU address in attrs.sclust; convert to physical NOR offset. */
    g_btif_addr  = sdfile_cpu_addr2flash_addr(attrs.sclust);
    g_btif_len   = attrs.fsize;
    g_btif_ready = true;

    /* Match stock btif_area_check(): wipe btif sector only if a non-erased slot has corrupt CRC/len. */
    if (!phon_jlcfg_btif_validate_all(&k_br50_flash_ops, g_btif_addr, open_btif_table())) {
        (void)sfc_erase_zone(g_btif_addr, g_btif_len);
    }
    return 0;
}

static int open_btif_check_id(u16 item_id)
{
    return phon_jlcfg_btif_find_slot(open_btif_table(), item_id, NULL, NULL) ? 1 : 0;
}

static int open_btif_read(u16 item_id, void *buf, u16 len)
{
    if (!g_btif_ready) {
        return PHON_JLVM_ERR_NOT_INIT;
    }
    const bool locked = syscfg_lock();
    const int rc = phon_jlcfg_btif_read(&k_br50_flash_ops, g_btif_addr,
                                        open_btif_table(), item_id, (uint8_t *)buf, len);
    syscfg_unlock(locked);
    return rc;
}

static int open_btif_write(u16 item_id, const void *buf, u16 len)
{
    if (!g_btif_ready) {
        return PHON_JLVM_ERR_NOT_INIT;
    }
    const bool locked = syscfg_lock();
    const int rc = phon_jlcfg_btif_write_once(&k_br50_flash_ops, g_btif_addr,
                                              open_btif_table(), item_id, (const uint8_t *)buf, len);
    syscfg_unlock(locked);
    return rc;
}

REGISTER_SYSCFG_OPS(cfg_btif, 2) = {
    .init        = open_btif_init,
    .check_id    = open_btif_check_id,
    .read        = open_btif_read,
    .write       = open_btif_write,
    .dma_write   = NULL,
    .read_string = NULL,
    .ptr_read    = NULL,
};

const struct syscfg_operataions *get_syscfg_btif_ops(void)
{
    return &cfg_btif;
}

void syscfg_btif_enable(void) {}

/* ---------------- Backend 3: VOTP XIP Config (`cfg_otp.c.o` Replacement) ---------------- */

static const uint8_t *g_votp_xip;
static u32            g_votp_len;
static bool           g_votp_ready;

static int open_otp_init(void)
{
    if (g_votp_ready) {
        return 0;
    }
    u32 votp_addr = 0u, votp_len = 0u;
    sdfile_get_votp_cfg_addr_len(&votp_addr, &votp_len);
    if (votp_len == 0u) {
        g_votp_xip   = NULL;
        g_votp_len   = 0u;
        g_votp_ready = true;
        return 0;
    }
    u32 flash_size = 0u;
    if (norflash_ioctl(NULL, IOCTL_GET_CAPACITY, (u32)(uintptr_t)&flash_size) != 0 || flash_size == 0u) {
        g_votp_xip   = NULL;
        g_votp_len   = 0u;
        g_votp_ready = true;
        return 0;
    }
    const u32 phys_off = flash_size + votp_addr;
    const u32 cpu_addr = sdfile_flash_addr2cpu_addr(phys_off);
    g_votp_xip   = (cpu_addr != 0u) ? (const uint8_t *)(uintptr_t)cpu_addr : NULL;
    g_votp_len   = (g_votp_xip != NULL) ? votp_len : 0u;
    g_votp_ready = true;
    return 0;
}

int votp_get_ptr(int id, void **p, int len)
{
    if (p == NULL || id < 0 || id > 0x0FFF) {
        return PHON_JLVM_ERR_INDEX;
    }
    if (!g_votp_ready) {
        (void)open_otp_init();
    }
    if (g_votp_xip == NULL || g_votp_len == 0u) {
        *p = NULL;
        return PHON_JLVM_ERR_NOT_INIT; /* -250: matches stock inside_flash.c.o expectation */
    }
    const uint8_t *payload = NULL;
    uint16_t item_len = 0u;
    if (!phon_jlcfg_tlv_find_mem(g_votp_xip, g_votp_len, (uint16_t)id, &payload, &item_len)) {
        *p = NULL;
        return PHON_JLVM_ERR_NO_INDEX;
    }
    if (len > 0 && (int)item_len != len) {
        *p = (void *)(uintptr_t)payload;
        return (int)item_len;
    }
    *p = (void *)(uintptr_t)payload;
    return (int)item_len;
}

static int open_otp_check_id(u16 item_id)
{
    return (item_id >= 0x0D00u && item_id <= 0x0FFFu) ? 1 : 0;
}

static int open_otp_read(u16 item_id, void *buf, u16 len)
{
    if (!g_votp_ready) {
        (void)open_otp_init();
    }
    if (g_votp_xip == NULL || g_votp_len == 0u) {
        return PHON_JLVM_ERR_NO_INDEX;
    }
    return phon_jlcfg_tlv_read_mem(g_votp_xip, g_votp_len, item_id, (uint8_t *)buf, len);
}

static u8 *open_otp_ptr_read(u16 item_id, u16 *len)
{
    if (!g_votp_ready) {
        (void)open_otp_init();
    }
    if (g_votp_xip == NULL || g_votp_len == 0u) {
        if (len != NULL) { *len = 0u; }
        return NULL;
    }
    const uint8_t *payload = NULL;
    uint16_t item_len = 0u;
    if (!phon_jlcfg_tlv_find_mem(g_votp_xip, g_votp_len, item_id, &payload, &item_len)) {
        if (len != NULL) { *len = 0u; }
        return NULL;
    }
    if (len != NULL) { *len = item_len; }
    return (u8 *)(uintptr_t)payload;
}

REGISTER_SYSCFG_OPS(cfg_otp, 2) = {
    .init        = open_otp_init,
    .check_id    = open_otp_check_id,
    .read        = open_otp_read,
    .write       = NULL,
    .dma_write   = NULL,
    .read_string = NULL,
    .ptr_read    = open_otp_ptr_read,
};

void syscfg_otp_enable(void) {}

/* ---------------- Backend 4: `cfg_tool.bin` + `btif+512` Patch (`cfg_bin.c.o` Replacement) ---------------- */

static const uint8_t *g_cfg_bin_xip;
static u32            g_cfg_bin_len;
static const uint8_t *g_cfg_patch_xip;
static u32            g_cfg_patch_len;
static bool           g_cfg_bin_ready;

void *syscfg_file_open(const char *path)
{
    return (void *)resfile_open(path);
}

void syscfg_file_close(void *fp)
{
    if (fp != NULL) {
        (void)resfile_close((RESFILE *)fp);
    }
}

static int open_bin_init(void)
{
    if (g_cfg_bin_ready) {
        return 0;
    }
    g_cfg_bin_xip   = NULL;
    g_cfg_bin_len   = 0u;
    g_cfg_patch_xip = NULL;
    g_cfg_patch_len = 0u;

    RESFILE *fp = resfile_open("flash/res/cfg_tool.bin");
    if (fp != NULL) {
        struct resfile_attrs attrs;
        memset(&attrs, 0, sizeof(attrs));
        if (resfile_get_attrs(fp, &attrs) == RESFILE_ERR_NONE && attrs.fsize > 4u &&
            attrs.sclust != 0u) {
            /* attrs.sclust is already an XIP CPU address; skip 4-byte cfg_tool.bin header. */
            g_cfg_bin_xip = (const uint8_t *)(uintptr_t)(attrs.sclust + 4u);
            g_cfg_bin_len = attrs.fsize - 4u;
        }
        (void)resfile_close(fp);
    }

    /* Optional btif+512 dynamic override patch: u32 patch_len (1..2048) followed by TLVs at +516. */
    if (g_btif_ready && g_btif_len >= 520u) {
        uint8_t lbuf[4];
        if (br50_flash_read(NULL, g_btif_addr + 512u, lbuf, 4u) == 0) {
            const u32 plen = (u32)lbuf[0] | ((u32)lbuf[1] << 8u) |
                             ((u32)lbuf[2] << 16u) | ((u32)lbuf[3] << 24u);
            if (plen >= 4u && plen <= 2048u && (516u + plen) <= g_btif_len) {
                const u32 paddr = sdfile_flash_addr2cpu_addr(g_btif_addr + 516u);
                if (paddr != 0u) {
                    const uint8_t *p = (const uint8_t *)(uintptr_t)paddr;
                    uint16_t fid = 0u, flen = 0u;
                    uint8_t fcrc = 0u;
                    phon_jlcfg_unpack_hdr(p, &fid, &flen, &fcrc);
                    if (flen > 0u && (u32)flen + 4u <= plen &&
                        (uint8_t)(phon_jlcfg_crc16(p + 4u, flen, 0u) & 0xFFu) == fcrc) {
                        g_cfg_patch_xip = p;
                        g_cfg_patch_len = plen;
                    }
                }
            }
        }
    }

    g_cfg_bin_ready = true;
    return 0;
}

static int open_bin_check_id(u16 item_id)
{
    (void)item_id;
    return 1;
}

static int open_bin_read(u16 item_id, void *buf, u16 len)
{
    if (!g_cfg_bin_ready) {
        return PHON_JLVM_ERR_NOT_INIT;
    }
    if (g_cfg_patch_xip != NULL) {
        const int prc = phon_jlcfg_tlv_read_mem(g_cfg_patch_xip, g_cfg_patch_len,
                                                item_id, (uint8_t *)buf, len);
        if (prc > 0) {
            return prc;
        }
    }
    if (g_cfg_bin_xip != NULL) {
        return phon_jlcfg_tlv_read_mem(g_cfg_bin_xip, g_cfg_bin_len,
                                       item_id, (uint8_t *)buf, len);
    }
    return PHON_JLVM_ERR_NO_INDEX;
}

static int open_bin_group_read(u16 item_id, u8 *buf, u16 len, u8 ver)
{
    if (!g_cfg_bin_ready) {
        return PHON_JLVM_ERR_NOT_INIT;
    }
    /* Stock group_item_table: CFG_BT_NAME (101) has entry_data_len = 32 */
    const uint16_t entry_len = (item_id == CFG_BT_NAME) ? 32u : len;
    if (g_cfg_patch_xip != NULL) {
        const int prc = phon_jlcfg_group_read_mem(g_cfg_patch_xip, g_cfg_patch_len,
                                                  item_id, entry_len, ver, buf, len);
        if (prc > 0) {
            return prc;
        }
    }
    if (g_cfg_bin_xip != NULL) {
        return phon_jlcfg_group_read_mem(g_cfg_bin_xip, g_cfg_bin_len,
                                         item_id, entry_len, ver, buf, len);
    }
    return PHON_JLVM_ERR_NO_INDEX;
}

static u8 *open_bin_ptr_read(u16 item_id, u16 *len)
{
    if (!g_cfg_bin_ready) {
        if (len != NULL) { *len = 0u; }
        return NULL;
    }
    const uint8_t *payload = NULL;
    uint16_t item_len = 0u;
    if (g_cfg_patch_xip != NULL &&
        phon_jlcfg_tlv_find_mem(g_cfg_patch_xip, g_cfg_patch_len, item_id, &payload, &item_len)) {
        if (len != NULL) { *len = item_len; }
        return (u8 *)(uintptr_t)payload;
    }
    if (g_cfg_bin_xip != NULL &&
        phon_jlcfg_tlv_find_mem(g_cfg_bin_xip, g_cfg_bin_len, item_id, &payload, &item_len)) {
        if (len != NULL) { *len = item_len; }
        return (u8 *)(uintptr_t)payload;
    }
    if (len != NULL) { *len = 0u; }
    return NULL;
}

REGISTER_SYSCFG_OPS(cfg_bin, 0) = {
    .init        = open_bin_init,
    .check_id    = open_bin_check_id,
    .read        = open_bin_read,
    .write       = NULL,
    .dma_write   = NULL,
    .read_string = open_bin_group_read,
    .ptr_read    = open_bin_ptr_read,
};

const struct syscfg_operataions *get_syscfg_bin_ops(void)
{
    return &cfg_bin;
}

void syscfg_bin_enable(void) {}

/* ---------------- Top-Level SysCfg Router (`syscfg_api.c.o` Replacement) ---------------- */

__attribute__((weak)) int syscfg_write_update_check(void)
{
    return 1;
}

static const struct syscfg_operataions *const k_syscfg_backends[] = {
    &cfg_btif,
    &cfg_otp,
    &cfg_vm,
    &cfg_bin,
};

int syscfg_tools_init(void)
{
    syscfg_btif_enable();
    syscfg_otp_enable();
    syscfg_vm_enable();
    syscfg_bin_enable();

    for (unsigned i = 0u; i < (sizeof(k_syscfg_backends) / sizeof(k_syscfg_backends[0])); ++i) {
        if (k_syscfg_backends[i]->init != NULL) {
            (void)k_syscfg_backends[i]->init();
        }
    }
    return 0;
}

static int syscfg_try_read_tail_bt_mac(void *buf, u16 len)
{
    if (buf == NULL || len < 6u) {
        return 0;
    }
    u32 flash_size = 0u;
    if (norflash_ioctl(NULL, IOCTL_GET_CAPACITY, (u32)(uintptr_t)&flash_size) != 0 ||
        flash_size < 192u) {
        return 0;
    }
    uint8_t raw[8];
    if (norflash_origin_read(raw, flash_size - 192u, 8u) != 8) {
        return 0;
    }
    bool all_zero = true;
    bool all_ff   = true;
    for (unsigned i = 0u; i < 6u; ++i) {
        if (raw[i] != 0x00u) { all_zero = false; }
        if (raw[i] != 0xFFu) { all_ff   = false; }
    }
    if (all_zero || all_ff) {
        return 0;
    }
    const uint16_t calc = phon_jlcfg_crc16(raw, 6u, 0u);
    const uint16_t expect_be = (uint16_t)(((uint16_t)raw[6] << 8u) | (uint16_t)raw[7]);
    if (calc != expect_be) {
        return 0;
    }
    memcpy(buf, raw, 6u);
    return 6;
}

int syscfg_read(u16 item_id, void *buf, u16 len)
{
    if (buf == NULL || len == 0u) {
        return PHON_JLVM_ERR_DATA_LEN;
    }

    /* Special stock rule: CFG_BT_MAC_ADDR (102) checks factory tail (flash_size - 192) first. */
    if (item_id == CFG_BT_MAC_ADDR && len >= 6u) {
        const int tail_rc = syscfg_try_read_tail_bt_mac(buf, len);
        if (tail_rc == 6) {
            return 6;
        }
    }

    if (item_id >= 1u && item_id <= 99u) {
        return cfg_vm.read(item_id, buf, len);
    }
    if (item_id >= 512u && item_id <= 700u) {
        return cfg_bin.read(item_id, buf, len);
    }

    for (unsigned i = 0u; i < (sizeof(k_syscfg_backends) / sizeof(k_syscfg_backends[0])); ++i) {
        const struct syscfg_operataions *ops = k_syscfg_backends[i];
        if (ops->check_id != NULL && ops->check_id(item_id) == 1) {
            int rc = (ops->read != NULL) ? ops->read(item_id, buf, len) : PHON_JLVM_ERR_NO_INDEX;
            if (rc > 0) {
                return rc;
            }
            if (ops != &cfg_bin) {
                return cfg_bin.read(item_id, buf, len);
            }
            return rc;
        }
    }
    return PHON_JLVM_ERR_NO_INDEX;
}

int syscfg_write(u16 item_id, const void *buf, u16 len)
{
    if (buf == NULL || len == 0u) {
        return PHON_JLVM_ERR_DATA_LEN;
    }
    if (item_id >= 1u && item_id <= 99u) {
        return cfg_vm.write(item_id, buf, len);
    }
    if (item_id >= 512u && item_id <= 700u) {
        return 0;
    }
    if (syscfg_write_update_check() == 0) {
        return 0;
    }

    for (unsigned i = 0u; i < (sizeof(k_syscfg_backends) / sizeof(k_syscfg_backends[0])); ++i) {
        const struct syscfg_operataions *ops = k_syscfg_backends[i];
        if (ops->check_id != NULL && ops->check_id(item_id) == 1) {
            return (ops->write != NULL) ? ops->write(item_id, buf, len) : 0;
        }
    }
    return 0;
}

int syscfg_dma_write(u16 item_id, const void *buf, u16 len)
{
    return syscfg_write(item_id, buf, len);
}

int syscfg_read_string(u16 item_id, void *buf, u16 len, u8 ver)
{
    if (buf == NULL || len == 0u) {
        return PHON_JLVM_ERR_DATA_LEN;
    }
    return open_bin_group_read(item_id, (u8 *)buf, len, ver);
}

u8 *syscfg_ptr_read(u16 item_id, u16 *len)
{
    for (unsigned i = 0u; i < (sizeof(k_syscfg_backends) / sizeof(k_syscfg_backends[0])); ++i) {
        const struct syscfg_operataions *ops = k_syscfg_backends[i];
        if (ops->check_id != NULL && ops->check_id(item_id) == 1 && ops->ptr_read != NULL) {
            u8 *p = ops->ptr_read(item_id, len);
            if (p != NULL) {
                return p;
            }
        }
    }
    return open_bin_ptr_read(item_id, len);
}
