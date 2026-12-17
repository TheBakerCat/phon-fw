/*
 * platform/br50/open_fs_bridge.c
 *
 * Wave 4B (R1): Open C11 BR50 JLFS / Resfile bridge replacing closed fs.a
 * (sdfile.c.o, sdfile_compact.c.o, sdfile_resfile_compact.c.o) and dropping
 * cfg_tool.a(protected_flash.c.o), built atop platform/common_util/src/jlfs_ro.c.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/util/jlfs_ro.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "app_config.h"
#include "system/generic/typedef.h"
#include "system/malloc.h"
#include "boot.h"
#include "fs/sdfile.h"
#include "fs/resfile.h"
#include "fs/fs.h"
#include "utils/device/ioctl_cmds.h"
#include "utils/device/vm.h"
#include "asm/sfc_norflash_api.h"
#include "device/inside_flash.h"

extern int norflash_origin_read(u8 *buf, u32 offset, u32 len);

/* ABI layout invariants verified against SDK headers and disassembly */
_Static_assert(sizeof(SDFILE_FILE_HEAD) == PHON_JLFS_HEAD_SIZE,
               "SDFILE_FILE_HEAD size must be 32 bytes");
_Static_assert(sizeof(SDFILE) == 0x24u,
               "SDFILE size must be 0x24 (36 bytes)");
_Static_assert(__builtin_offsetof(SDFILE, fptr) == 0u,
               "SDFILE.fptr offset must be 0");
_Static_assert(__builtin_offsetof(SDFILE, head) == 4u,
               "SDFILE.head offset must be 4");
_Static_assert(__builtin_offsetof(struct resfile_attrs, attr) == 0x00u,
               "resfile_attrs.attr offset must be 0x00");
_Static_assert(__builtin_offsetof(struct resfile_attrs, fsize) == 0x04u,
               "resfile_attrs.fsize offset must be 0x04");
_Static_assert(__builtin_offsetof(struct resfile_attrs, sclust) == 0x08u,
               "resfile_attrs.sclust offset must be 0x08");
_Static_assert(__builtin_offsetof(struct vfs_attr, attr) == 0x00u,
               "vfs_attr.attr offset must be 0x00");
_Static_assert(__builtin_offsetof(struct vfs_attr, fsize) == 0x04u,
               "vfs_attr.fsize offset must be 0x04");
_Static_assert(__builtin_offsetof(struct vfs_attr, sclust) == 0x08u,
               "vfs_attr.sclust offset must be 0x08");

#define SDFILE_MAX_DIR_SCAN   32u
#define SDFILE_MAX_RES_SCAN   64u
#define SDFILE_MAX_BOOT_SCAN  128u

struct sdfile_handle {
    u32 sfc_base_addr;
    u32 app_addr;
    u32 app_part_addr;
    u32 ext_res_part_addr;
    u32 res_part_addr;
    u32 dir_addr;
    u32 vm_end_addr;
    u32 votp_cfg_addr;
    u32 votp_cfg_len;
    u32 align_size;
};

static struct sdfile_handle g_sdfile;

static u32 sdfile_align_up(u32 val, u32 align)
{
    if (align <= 1u) {
        return val;
    }
    return (val + (align - 1u)) & ~(align - 1u);
}

static void sdfile_entry_to_head(const phon_jlfs_entry_t *entry, SDFILE_FILE_HEAD *head)
{
    head->head_crc = entry->head_crc;
    head->data_crc = entry->data_crc;
    head->addr     = entry->addr;
    head->len      = entry->len;
    head->attr     = entry->attr;
    head->res      = entry->res;
    head->index    = entry->index;
    memset(head->name, 0, sizeof(head->name));
    size_t n = strlen(entry->name);
    if (n > SDFILE_NAME_LEN) {
        n = SDFILE_NAME_LEN;
    }
    memcpy(head->name, entry->name, n);
}

/*
 * Reads a 32-byte SDFILE_FILE_HEAD from SFC XIP memory (`0x04xxxxxx`).
 * Hardware SFC XIP transparently decrypts `chip_key`-encrypted sectors, so XIP
 * headers are plaintext and MUST NOT pass through `phon_jlfs_crypt_16(0xFFFF)`.
 */
static bool sdfile_read_xip_head(u32 xip_addr, SDFILE_FILE_HEAD *out_head)
{
    if (xip_addr == 0u || out_head == NULL) {
        return false;
    }
    u8 buf[PHON_JLFS_HEAD_SIZE];
    memcpy(buf, (const void *)(uintptr_t)xip_addr, sizeof(buf));
    phon_jlfs_entry_t entry;
    if (!phon_jlfs_decode_plain_head(buf, &entry)) {
        return false;
    }
    sdfile_entry_to_head(&entry, out_head);
    return true;
}

/* --- String & Path Helpers --- */

void sdfile_str_to_upper(char *str, u32 len)
{
    phon_jlfs_str_to_upper(str, (size_t)len);
}

int sdfile_strcase_cmp(const char *str1, const char *str2)
{
    return phon_jlfs_strcase_cmp(str1, str2);
}

const char *__sdfile_path_get_name(const char *path, char *out_upper16)
{
    return phon_jlfs_path_next_segment(path, out_upper16, SDFILE_NAME_LEN);
}

/* --- Address Translation & Capacity --- */

u32 sdfile_flash_addr2cpu_addr(u32 flash_addr)
{
    return phon_jlfs_flash_to_xip(flash_addr, g_sdfile.sfc_base_addr, g_sdfile.app_addr);
}

u32 sdfile_cpu_addr2flash_addr(u32 cpu_addr)
{
    return phon_jlfs_xip_to_flash(cpu_addr, g_sdfile.sfc_base_addr, g_sdfile.app_addr);
}

u32 sdfile_get_disk_capacity(void)
{
    u32 cap = 0u;
    (void)norflash_ioctl(NULL, IOCTL_GET_CAPACITY, (u32)(uintptr_t)&cap);
    return cap;
}

/* --- Boot & Partition Discovery --- */

static u32 sdfile_get_part_addr(const char *part_name)
{
    u32 cur = g_sdfile.app_addr;
    SDFILE_FILE_HEAD head;

    for (u32 i = 0u; i < SDFILE_MAX_RES_SCAN; ++i) {
        if (!sdfile_read_xip_head(cur, &head)) {
            return 0u;
        }
        const bool is_app_or_ext =
            (sdfile_strcase_cmp(head.name, "app_area_head") == 0) ||
            (sdfile_strcase_cmp(head.name, "EXT_RESERVED") == 0);
        if (!is_app_or_ext) {
            return cur;
        }
        if (sdfile_strcase_cmp(head.name, part_name) == 0) {
            return cur;
        }
        if (head.index != 0u) {
            break;
        }
        const u32 step = sdfile_align_up(head.len, g_sdfile.align_size);
        if (step == 0u) {
            break;
        }
        cur += step;
    }
    return 0u;
}

static void sdfile_probe_boot_otp_cfg(void)
{
    static const u32 nor_flash_boot_table[5] = {
        0u, 4096u, 65536u, 524288u, 1048576u
    };
    u8 buf[PHON_JLFS_HEAD_SIZE];
    phon_jlfs_entry_t entry;

    g_sdfile.votp_cfg_addr = 0u;
    g_sdfile.votp_cfg_len  = 0u;

    for (size_t t = 0u; t < ARRAY_SIZE(nor_flash_boot_table); ++t) {
        const u32 base = nor_flash_boot_table[t];
        if (norflash_read(NULL, buf, sizeof(buf), base) != (int)sizeof(buf)) {
            continue;
        }
        if (!phon_jlfs_decode_plain_head(buf, &entry) || entry.head_crc == 0u) {
            continue;
        }
        for (u32 i = 0u; i < SDFILE_MAX_BOOT_SCAN; ++i) {
            const u32 off = base + PHON_JLFS_HEAD_SIZE + (i * PHON_JLFS_HEAD_SIZE);
            if (norflash_read(NULL, buf, sizeof(buf), off) != (int)sizeof(buf)) {
                break;
            }
            if (!phon_jlfs_decode_plain_head(buf, &entry) || entry.head_crc == 0u) {
                break;
            }
            if (sdfile_strcase_cmp(entry.name, "otp_cfg") == 0) {
                g_sdfile.votp_cfg_addr = entry.addr;
                g_sdfile.votp_cfg_len  = entry.len;
                return;
            }
            if (entry.index != 0u) {
                break;
            }
        }
    }
}

void sdfile_get_votp_cfg_addr_len(u32 *addr, u32 *len)
{
    if (addr != NULL) {
        *addr = g_sdfile.votp_cfg_addr;
    }
    if (len != NULL) {
        *len = g_sdfile.votp_cfg_len;
    }
}

int sdfile_init(void)
{
    BOOT_INFO *bi = get_boot_info();
    ASSERT(bi != NULL);

    memset(&g_sdfile, 0, sizeof(g_sdfile));
    g_sdfile.sfc_base_addr = bi->sfc.sfc_base_addr;
    g_sdfile.app_addr      = bi->sfc.app_addr;

    /* Scan raw root flash starting at 0x20 (`jl_crypt(0xFFFF)`) for app_dir_head. */
    u8 raw[PHON_JLFS_HEAD_SIZE];
    phon_jlfs_entry_t raw_entry;
    for (u32 i = 0u; i < SDFILE_MAX_DIR_SCAN; ++i) {
        const u32 off = PHON_JLFS_HEAD_SIZE + (i * PHON_JLFS_HEAD_SIZE);
        if (norflash_origin_read(raw, off, sizeof(raw)) != (int)sizeof(raw)) {
            break;
        }
        if (!phon_jlfs_decode_head(raw, &raw_entry)) {
            break;
        }
        if (sdfile_strcase_cmp(raw_entry.name, "app_dir_head") == 0) {
            g_sdfile.align_size = (raw_entry.res == 0xFFu) ? 0u : (1u << raw_entry.res);
            break;
        }
        if (raw_entry.index != 0u) {
            break;
        }
    }

    /* Walk XIP partition headers starting at active bank `app_addr`. */
    g_sdfile.app_part_addr     = sdfile_get_part_addr("app_area_head");
    g_sdfile.ext_res_part_addr = sdfile_get_part_addr("EXT_RESERVED");
    g_sdfile.res_part_addr     = sdfile_get_part_addr("res");

    /* Locate `"vm"` inside `app_part_addr + 0x20` to populate boot_info.vm. */
    bool vm_found = false;
    SDFILE_FILE_HEAD vm_head;
    if (g_sdfile.app_part_addr != 0u) {
        for (u32 i = 0u; i < SDFILE_MAX_DIR_SCAN; ++i) {
            const u32 cur = g_sdfile.app_part_addr + PHON_JLFS_HEAD_SIZE + (i * PHON_JLFS_HEAD_SIZE);
            if (!sdfile_read_xip_head(cur, &vm_head)) {
                break;
            }
            if (sdfile_strcase_cmp(vm_head.name, "vm") == 0) {
                bi->vm.vm_saddr = vm_head.addr;
                bi->vm.vm_size  = vm_head.len;
                vm_found = true;
                break;
            }
            if (vm_head.index != 0u) {
                break;
            }
        }
    }
    ASSERT(vm_found);

    (void)norflash_open(NULL, NULL, NULL);
    (void)norflash_ioctl(NULL, IOCTL_SET_VM_INFO, (u32)(uintptr_t)bi);
    (void)sdfile_get_disk_capacity();

    sdfile_probe_boot_otp_cfg();

    /* Matches stock fs.a(sdfile.c.o) sdfile_init: enable WP up to vm_saddr. */
    (void)norflash_set_write_protect(1u, bi->vm.vm_saddr);

    return 0;
}

/* --- File Open / Directory Walk --- */

static int sdfile_scan_dir_table(u32 table_xip_addr, u32 rel_base_xip_addr,
                                 const char *name, SDFILE_FILE_HEAD *out_head)
{
    SDFILE_FILE_HEAD entry;
    for (u32 i = 0u; i < SDFILE_MAX_DIR_SCAN; ++i) {
        const u32 cur = table_xip_addr + (i * PHON_JLFS_HEAD_SIZE);
        if (!sdfile_read_xip_head(cur, &entry)) {
            break;
        }
        if (sdfile_strcase_cmp(entry.name, name) == 0) {
            *out_head = entry;
            if ((entry.attr & SDFILE_FILE_ATTR_RESERVED) != 0u) {
                out_head->addr = sdfile_flash_addr2cpu_addr(entry.addr);
            } else {
                out_head->addr = rel_base_xip_addr + entry.addr;
            }
            return SDFILE_SUSS;
        }
        if (entry.index != 0u) {
            break;
        }
    }
    return SDFILE_FILE_NOT_EXIST;
}

static int sdfile_walk_subdir(SDFILE *fp, const char *rest)
{
    char seg[PHON_JLFS_NAME_MAX + 1u];
    while (*rest != '\0') {
        if ((fp->head.attr & SDFILE_FILE_ATTR_TYPE_MASK) != SDFILE_FILE_ATTR_DIR) {
            return SDFILE_DIR_NOT_EXIST;
        }
        rest = phon_jlfs_path_next_segment(rest, seg, sizeof(seg));
        if (seg[0] == '\0') {
            return SDFILE_FILE_NOT_EXIST;
        }
        SDFILE_FILE_HEAD sub;
        const u32 base = fp->head.addr;
        const int rc = sdfile_scan_dir_table(base, base, seg, &sub);
        if (rc != SDFILE_SUSS) {
            return rc;
        }
        fp->head = sub;
    }
    return SDFILE_SUSS;
}

static int sdfile_open_in_partition(SDFILE *fp, u32 part_xip_addr,
                                    u32 rel_base_xip_addr, const char *rel)
{
    if (part_xip_addr == 0u || rel == NULL || *rel == '\0') {
        return SDFILE_DIR_NOT_EXIST;
    }
    char seg[PHON_JLFS_NAME_MAX + 1u];
    const char *rest = phon_jlfs_path_next_segment(rel, seg, sizeof(seg));
    if (seg[0] == '\0') {
        return SDFILE_FILE_NOT_EXIST;
    }
    const int rc = sdfile_scan_dir_table(part_xip_addr + PHON_JLFS_HEAD_SIZE,
                                         rel_base_xip_addr, seg, &fp->head);
    if (rc != SDFILE_SUSS) {
        return rc;
    }
    if (*rest != '\0') {
        return sdfile_walk_subdir(fp, rest);
    }
    return SDFILE_SUSS;
}

static int sdfile_open_app_file(SDFILE *fp, const char *rel)
{
    return sdfile_open_in_partition(fp, g_sdfile.app_part_addr,
                                    g_sdfile.app_addr, rel);
}

static int sdfile_open_ext_res_file(SDFILE *fp, const char *rel)
{
    if (g_sdfile.ext_res_part_addr == 0u) {
        return SDFILE_DIR_NOT_EXIST;
    }
    /* Guard against __sdfile_get_part_addr fallback returning res_part_addr. */
    SDFILE_FILE_HEAD part_head;
    if (!sdfile_read_xip_head(g_sdfile.ext_res_part_addr, &part_head) ||
        sdfile_strcase_cmp(part_head.name, "EXT_RESERVED") != 0) {
        return SDFILE_DIR_NOT_EXIST;
    }
    return sdfile_open_in_partition(fp, g_sdfile.ext_res_part_addr,
                                    g_sdfile.ext_res_part_addr, rel);
}

static int sdfile_open_res_file(SDFILE *fp, const char *rel)
{
    if (g_sdfile.res_part_addr == 0u || rel == NULL || *rel == '\0') {
        return SDFILE_DIR_NOT_EXIST;
    }
    char seg[PHON_JLFS_NAME_MAX + 1u];
    const char *rest = phon_jlfs_path_next_segment(rel, seg, sizeof(seg));
    if (seg[0] == '\0') {
        return SDFILE_FILE_NOT_EXIST;
    }

    u32 cur = g_sdfile.res_part_addr;
    SDFILE_FILE_HEAD entry;
    bool found = false;
    for (u32 i = 0u; i < SDFILE_MAX_RES_SCAN; ++i) {
        if (!sdfile_read_xip_head(cur, &entry)) {
            break;
        }
        if (sdfile_strcase_cmp(entry.name, seg) == 0) {
            fp->head      = entry;
            fp->head.addr = cur + PHON_JLFS_HEAD_SIZE;
            fp->head.len  = (entry.len >= PHON_JLFS_HEAD_SIZE)
                            ? (entry.len - PHON_JLFS_HEAD_SIZE) : 0u;
            found = true;
            break;
        }
        if (entry.index != 0u) {
            break;
        }
        const u32 step = sdfile_align_up(entry.len, g_sdfile.align_size);
        if (step == 0u) {
            break;
        }
        cur += step;
    }
    if (!found) {
        return SDFILE_FILE_NOT_EXIST;
    }
    if (*rest != '\0') {
        return sdfile_walk_subdir(fp, rest);
    }
    return SDFILE_SUSS;
}

RESFILE *resfile_open(const char *path)
{
    if (path == NULL) {
        return NULL;
    }
    const char *p = (*path == '/') ? (path + 1) : path;
    const char *slash = strchr(p, '/');
    if (slash == NULL) {
        return NULL;
    }
    const size_t first_len = (size_t)(slash - p);
    if (first_len == 0u || first_len >= SDFILE_NAME_LEN) {
        return NULL;
    }

    char seg[PHON_JLFS_NAME_MAX + 1u];
    const char *rest = phon_jlfs_path_next_segment(p, seg, sizeof(seg));
    if (sdfile_strcase_cmp(seg, "MNT") == 0) {
        if (strchr(rest, '/') == NULL) {
            return NULL;
        }
        rest = phon_jlfs_path_next_segment(rest, seg, sizeof(seg));
        if (sdfile_strcase_cmp(seg, "SDFILE") != 0) {
            return NULL;
        }
    } else if (sdfile_strcase_cmp(seg, "FLASH") != 0) {
        return NULL;
    }

    if (*rest == '\0') {
        return NULL;
    }
    rest = phon_jlfs_path_next_segment(rest, seg, sizeof(seg));
    if (seg[0] == '\0' || *rest == '\0') {
        return NULL;
    }

    SDFILE *fp = (SDFILE *)zalloc(sizeof(SDFILE));
    if (fp == NULL) {
        return NULL;
    }

    int err = SDFILE_DIR_NOT_EXIST;
    if (sdfile_strcase_cmp(seg, "APP") == 0) {
        err = sdfile_open_app_file(fp, rest);
    } else if (sdfile_strcase_cmp(seg, "RES") == 0) {
        err = sdfile_open_res_file(fp, rest);
    } else if (sdfile_strcase_cmp(seg, "EXT_RESERVED") == 0) {
        err = sdfile_open_ext_res_file(fp, rest);
    }

    if (err != SDFILE_SUSS) {
        free(fp);
        return NULL;
    }
    fp->fptr = 0u;
    return (RESFILE *)fp;
}

/* --- File I/O & Attribute APIs --- */

int sdfile_read(SDFILE *fp, void *buf, u32 len)
{
    if (fp == NULL || buf == NULL || len == 0u) {
        return 0;
    }
    if (fp->fptr >= fp->head.len) {
        return 0;
    }
    const u32 remain = fp->head.len - fp->fptr;
    const u32 take = (len < remain) ? len : remain;
    memcpy(buf, (const void *)(uintptr_t)(fp->head.addr + fp->fptr), take);
    fp->fptr += take;
    return (int)take;
}

int resfile_read(RESFILE *fp, void *buf, u32 len)
{
    return sdfile_read((SDFILE *)fp, buf, len);
}

int sdfile_write(SDFILE *fp, void *buf, u32 len)
{
    if (fp == NULL || buf == NULL || len == 0u) {
        return 0;
    }
    if (fp->fptr >= fp->head.len) {
        return 0;
    }
    const u32 remain = fp->head.len - fp->fptr;
    const u32 wlen = (len < remain) ? len : remain;
    const u32 wflash = sdfile_cpu_addr2flash_addr(fp->head.addr + fp->fptr);
    const u8 *cur = (const u8 *)(uintptr_t)sdfile_flash_addr2cpu_addr(wflash);
    const u8 *src = (const u8 *)buf;

    /* NOR flash writes can only clear bits (1 -> 0); refuse if erase is needed. */
    for (u32 i = 0u; i < wlen; ++i) {
        if ((cur[i] & src[i]) != src[i]) {
            return SDFILE_WRITE_AREA_NEED_ERASE_ERR;
        }
    }

    const int ret = norflash_write(NULL, buf, wlen, wflash);
    if (ret == (int)wlen) {
        fp->fptr += wlen;
    }
    return ret;
}

int resfile_write(RESFILE *fp, void *buf, u32 len)
{
    return sdfile_write((SDFILE *)fp, buf, len);
}

int resfile_seek(RESFILE *fp, u32 offset, u32 fromwhere)
{
    if (fp == NULL) {
        return RESFILE_ERR_HANDLE;
    }
    SDFILE *sf = (SDFILE *)fp;
    switch (fromwhere) {
    case RESFILE_SEEK_SET:
        sf->fptr = offset;
        break;
    case RESFILE_SEEK_CUR:
        sf->fptr += offset;
        break;
    case RESFILE_SEEK_END:
        sf->fptr = (offset >= sf->head.len) ? 0u : (sf->head.len - offset);
        break;
    default:
        return RESFILE_ERR_OPS_NO_SUPPORT;
    }
    return (int)sf->fptr;
}

int sdfile_seek(SDFILE *fp, u32 offset, int fromwhere)
{
    return resfile_seek((RESFILE *)fp, offset, (u32)fromwhere);
}

int sdfile_get_attrs(SDFILE *fp, struct vfs_attr *attrs)
{
    if (fp == NULL || attrs == NULL) {
        return SDFILE_FILE_NOT_EXIST;
    }
    attrs->attr = ((fp->head.attr & SDFILE_FILE_ATTR_TYPE_MASK) == SDFILE_FILE_ATTR_DIR)
                  ? F_ATTR_DIR : 0u;
    attrs->fsize  = fp->head.len;
    attrs->sclust = fp->head.addr;
    return SDFILE_SUSS;
}

int resfile_get_attrs(RESFILE *fp, struct resfile_attrs *attrs)
{
    if (fp == NULL || attrs == NULL) {
        return RESFILE_ERR_HANDLE;
    }
    const SDFILE *sf = (const SDFILE *)fp;
    attrs->attr = ((sf->head.attr & SDFILE_FILE_ATTR_TYPE_MASK) == SDFILE_FILE_ATTR_DIR)
                  ? F_ATTR_DIR : 0u;
    attrs->fsize  = sf->head.len;
    attrs->sclust = sf->head.addr;
    return RESFILE_ERR_NONE;
}

void sdfile_close(SDFILE *fp)
{
    if (fp != NULL) {
        free(fp);
    }
}

int resfile_close(RESFILE *fp)
{
    if (fp == NULL) {
        return RESFILE_ERR_HANDLE;
    }
    free(fp);
    return RESFILE_ERR_NONE;
}

int resfile_get_len(RESFILE *fp)
{
    if (fp == NULL) {
        return RESFILE_ERR_HANDLE;
    }
    return (int)((const SDFILE *)fp)->head.len;
}

int resfile_get_pos(RESFILE *fp)
{
    if (fp == NULL) {
        return RESFILE_ERR_HANDLE;
    }
    return (int)((const SDFILE *)fp)->fptr;
}

int resfile_get_name(RESFILE *fp, void *name, u32 len)
{
    if (fp == NULL || name == NULL || len == 0u) {
        return RESFILE_ERR_HANDLE;
    }
    const SDFILE *sf = (const SDFILE *)fp;
    char *out = (char *)name;
    u32 n = 0u;
    while (n + 1u < len && n < SDFILE_NAME_LEN && sf->head.name[n] != '\0') {
        out[n] = sf->head.name[n];
        ++n;
    }
    out[n] = '\0';
    return RESFILE_ERR_NONE;
}

u32 sdfile_len(SDFILE *fp)
{
    return (fp != NULL) ? fp->head.len : 0u;
}

u32 sdfile_pos(SDFILE *fp)
{
    return (fp != NULL) ? fp->fptr : 0u;
}

int sdfile_get_name(SDFILE *fp, u8 *name, int len)
{
    if (fp == NULL || name == NULL || len <= 0) {
        return 0;
    }
    u32 n = 0u;
    const u32 max_copy = (u32)len - 1u;
    while (n < max_copy && n < SDFILE_NAME_LEN && fp->head.name[n] != '\0') {
        name[n] = (u8)fp->head.name[n];
        ++n;
    }
    name[n] = '\0';
    return (int)n;
}

u32 sdfile_version(void)
{
    return SDFILE_VERSION;
}

/* Kept so phon_used_list.c:89 (`sdfile_vfs_ops`) links cleanly if retained. */
REGISTER_VFS_OPERATIONS(sdfile_vfs_ops) = {
    .fs_type = "sdfile",
};
