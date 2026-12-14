/*
 * R1 Open Power-Loss-Safe 2-Sector Ping-Pong KV Store
 *
 * Sector header (16 B at sector offset 0):
 *   [0..3]   magic      = 0x53344B56 ("S4KV")
 *   [4..7]   generation = monotonic counter >= 1
 *   [8..11]  hdr_crc32  = CRC-32 of bytes [0..7]
 *   [12..15] state      = 0xFFFFFFFF (PREPARING) -> 0x5555AAAA (ACTIVE) -> 0x00000000 (RETIRED)
 *
 * Record layout (4-byte aligned, starting at offset 16):
 *   [0..3]   magic      = 0x52454331 ("REC1")
 *   [4..5]   key        = non-zero uint16_t
 *   [6..7]   len        = payload bytes (0..2048)
 *   [8..9]   flags      = bit 0: deleted tombstone
 *   [10..11] reserved   = 0xFFFF
 *   [12..15] crc32      = CRC-32 over header [4..11] + payload [0..len-1]
 *   [16..]   payload    + 0xFF pad to 4-byte alignment
 *   [end-4]  commit     = 0xC0117001 (written LAST after payload)
 */

#include "phon/util/kv_store.h"
#include "phon/util/bits.h"
#include "phon/util/crc32.h"

#include <string.h>

#define KV_SEC_MAGIC        0x53344B56u
#define KV_SEC_HDR_SIZE     16u
#define KV_SEC_STATE_OFF    12u
#define KV_SEC_PREPARING    0xFFFFFFFFu
#define KV_SEC_ACTIVE       0x5555AAAAu
#define KV_SEC_RETIRED      0x00000000u

#define KV_REC_MAGIC        0x52454331u
#define KV_REC_COMMIT_MAGIC 0xC0117001u
#define KV_REC_HDR_SIZE     16u
#define KV_REC_TRL_SIZE     4u
#define KV_REC_OVERHEAD     (KV_REC_HDR_SIZE + KV_REC_TRL_SIZE)
#define KV_FLAG_DELETED     0x0001u

#define KV_CHUNK_BYTES      64u

typedef struct {
    uint16_t key;
    uint16_t len;
    uint16_t flags;
    uint16_t rec_off;
    uint32_t crc32;
} kv_rec_info_t;

static inline uint16_t kv_align4(uint16_t n)
{
    return (uint16_t)((n + 3u) & ~3u);
}

static inline uint16_t kv_rec_total_size(uint16_t payload_len)
{
    return (uint16_t)(KV_REC_OVERHEAD + kv_align4(payload_len));
}

static bool kv_buf_is_erased(const uint8_t *buf, size_t len)
{
    for (size_t i = 0u; i < len; ++i) {
        if (buf[i] != 0xFFu) {
            return false;
        }
    }
    return true;
}

static int kv_flash_read(const phon_kv_t *kv, uint32_t addr, uint8_t *out, size_t len)
{
    return (kv->ops.read(kv->ops.ctx, addr, out, len) == 0) ? PHON_KV_OK : PHON_KV_ERR_IO;
}

static int kv_flash_write(const phon_kv_t *kv, uint32_t addr, const uint8_t *data, size_t len)
{
    return (kv->ops.write(kv->ops.ctx, addr, data, len) == 0) ? PHON_KV_OK : PHON_KV_ERR_IO;
}

static int kv_flash_erase(const phon_kv_t *kv, uint32_t sector_addr)
{
    return (kv->ops.erase_4k(kv->ops.ctx, sector_addr) == 0) ? PHON_KV_OK : PHON_KV_ERR_IO;
}

static bool kv_read_sector_header(const phon_kv_t *kv, uint32_t sec_addr,
                                  uint32_t *out_gen, uint32_t *out_state)
{
    uint8_t hdr[KV_SEC_HDR_SIZE];
    if (kv_flash_read(kv, sec_addr, hdr, sizeof(hdr)) != PHON_KV_OK) {
        return false;
    }
    const uint32_t magic = phon_le32_read(&hdr[0]);
    const uint32_t gen   = phon_le32_read(&hdr[4]);
    const uint32_t crc   = phon_le32_read(&hdr[8]);
    const uint32_t state = phon_le32_read(&hdr[12]);

    if (magic != KV_SEC_MAGIC || gen == 0u) {
        return false;
    }
    if (phon_crc32(hdr, 8u) != crc) {
        return false;
    }
    *out_gen   = gen;
    *out_state = state;
    return true;
}

static int kv_write_sector_state(const phon_kv_t *kv, uint32_t sec_addr, uint32_t state)
{
    uint8_t raw[4];
    phon_le32_write(raw, state);
    return kv_flash_write(kv, sec_addr + KV_SEC_STATE_OFF, raw, sizeof(raw));
}

static int kv_format_sector_preparing(const phon_kv_t *kv, uint32_t sec_addr, uint32_t gen)
{
    int rc = kv_flash_erase(kv, sec_addr);
    if (rc != PHON_KV_OK) {
        return rc;
    }
    uint8_t hdr[12];
    phon_le32_write(&hdr[0], KV_SEC_MAGIC);
    phon_le32_write(&hdr[4], gen);
    phon_le32_write(&hdr[8], phon_crc32(hdr, 8u));
    /* Leave bytes [12..15] erased (0xFFFFFFFF = PREPARING) for NOR 1->0 promotion. */
    return kv_flash_write(kv, sec_addr, hdr, sizeof(hdr));
}

/* Validates one record at sec_addr + off; returns 1=valid, 0=erased tail, -1=torn/corrupt. */
static int kv_probe_record(const phon_kv_t *kv, uint32_t sec_addr, uint16_t off,
                           kv_rec_info_t *out_info)
{
    if ((uint32_t)off + KV_REC_OVERHEAD > PHON_KV_SECTOR_SIZE) {
        return 0;
    }
    uint8_t hdr[KV_REC_HDR_SIZE];
    if (kv_flash_read(kv, sec_addr + off, hdr, sizeof(hdr)) != PHON_KV_OK) {
        return -1;
    }
    if (kv_buf_is_erased(hdr, sizeof(hdr))) {
        return 0;
    }

    const uint32_t magic    = phon_le32_read(&hdr[0]);
    const uint16_t key      = phon_le16_read(&hdr[4]);
    const uint16_t len      = phon_le16_read(&hdr[6]);
    const uint16_t flags    = phon_le16_read(&hdr[8]);
    const uint16_t reserved = phon_le16_read(&hdr[10]);
    const uint32_t want_crc = phon_le32_read(&hdr[12]);

    if (magic != KV_REC_MAGIC || key == 0u || len > PHON_KV_MAX_VALUE_BYTES ||
        reserved != 0xFFFFu) {
        return -1;
    }
    const uint16_t aligned = kv_align4(len);
    const uint32_t end_off = (uint32_t)off + KV_REC_OVERHEAD + aligned;
    if (end_off > PHON_KV_SECTOR_SIZE) {
        return -1;
    }

    uint8_t trl[KV_REC_TRL_SIZE];
    if (kv_flash_read(kv, sec_addr + off + KV_REC_HDR_SIZE + aligned, trl, sizeof(trl)) != PHON_KV_OK) {
        return -1;
    }
    if (phon_le32_read(trl) != KV_REC_COMMIT_MAGIC) {
        return -1;
    }

    /* Stream CRC-32 over header [4..11] + payload in small stack chunks. */
    uint32_t crc = phon_crc32_update(0u, &hdr[4], 8u);
    uint8_t chunk[KV_CHUNK_BYTES];
    uint16_t rem = len;
    uint32_t paddr = sec_addr + off + KV_REC_HDR_SIZE;
    while (rem > 0u) {
        const size_t take = (rem > sizeof(chunk)) ? sizeof(chunk) : (size_t)rem;
        if (kv_flash_read(kv, paddr, chunk, take) != PHON_KV_OK) {
            return -1;
        }
        crc = phon_crc32_update(crc, chunk, take);
        paddr += (uint32_t)take;
        rem = (uint16_t)(rem - take);
    }
    if (crc != want_crc) {
        return -1;
    }

    if (out_info != NULL) {
        out_info->key     = key;
        out_info->len     = len;
        out_info->flags   = flags;
        out_info->rec_off = off;
        out_info->crc32   = want_crc;
    }
    return 1;
}

static void kv_scan_active_tail(phon_kv_t *kv)
{
    const uint32_t sec = kv->sector_addr[kv->active_idx];
    uint16_t off = KV_SEC_HDR_SIZE;
    kv->has_torn_tail = false;

    while ((uint32_t)off + KV_REC_OVERHEAD <= PHON_KV_SECTOR_SIZE) {
        kv_rec_info_t rec;
        const int st = kv_probe_record(kv, sec, off, &rec);
        if (st == 1) {
            off = (uint16_t)(off + kv_rec_total_size(rec.len));
        } else if (st == 0) {
            break;
        } else {
            kv->has_torn_tail = true;
            break;
        }
    }
    kv->write_off = off;
}

static bool kv_find_latest(const phon_kv_t *kv, uint16_t key, kv_rec_info_t *out_rec)
{
    const uint32_t sec = kv->sector_addr[kv->active_idx];
    uint16_t off = KV_SEC_HDR_SIZE;
    bool found = false;
    kv_rec_info_t best;
    memset(&best, 0, sizeof(best));

    while (off < kv->write_off && (uint32_t)off + KV_REC_OVERHEAD <= PHON_KV_SECTOR_SIZE) {
        kv_rec_info_t rec;
        const int st = kv_probe_record(kv, sec, off, &rec);
        if (st != 1) {
            break;
        }
        if (rec.key == key) {
            best  = rec;
            found = true;
        }
        off = (uint16_t)(off + kv_rec_total_size(rec.len));
    }

    if (found && (best.flags & KV_FLAG_DELETED) == 0u) {
        if (out_rec != NULL) {
            *out_rec = best;
        }
        return true;
    }
    return false;
}

static int kv_write_record_from_mem(const phon_kv_t *kv, uint32_t dst_sec, uint16_t dst_off,
                                    uint16_t key, uint16_t flags,
                                    const uint8_t *data, uint16_t len)
{
    const uint16_t aligned = kv_align4(len);
    uint8_t hdr[KV_REC_HDR_SIZE];
    phon_le32_write(&hdr[0], KV_REC_MAGIC);
    phon_le16_write(&hdr[4], key);
    phon_le16_write(&hdr[6], len);
    phon_le16_write(&hdr[8], flags);
    phon_le16_write(&hdr[10], 0xFFFFu);

    uint32_t crc = phon_crc32_update(0u, &hdr[4], 8u);
    if (len > 0u && data != NULL) {
        crc = phon_crc32_update(crc, data, len);
    }
    phon_le32_write(&hdr[12], crc);

    /* 1. Write record header. */
    int rc = kv_flash_write(kv, dst_sec + dst_off, hdr, sizeof(hdr));
    if (rc != PHON_KV_OK) {
        return rc;
    }

    /* 2. Write payload (and 0xFF alignment padding if needed). */
    if (len > 0u && data != NULL) {
        rc = kv_flash_write(kv, dst_sec + dst_off + KV_REC_HDR_SIZE, data, len);
        if (rc != PHON_KV_OK) {
            return rc;
        }
    }
    if (aligned > len) {
        static const uint8_t k_pad[4] = { 0xFFu, 0xFFu, 0xFFu, 0xFFu };
        rc = kv_flash_write(kv, dst_sec + dst_off + KV_REC_HDR_SIZE + len,
                            k_pad, (size_t)(aligned - len));
        if (rc != PHON_KV_OK) {
            return rc;
        }
    }

    /* 3. Write commit trailer LAST to atomically finalize the record. */
    uint8_t trl[KV_REC_TRL_SIZE];
    phon_le32_write(trl, KV_REC_COMMIT_MAGIC);
    return kv_flash_write(kv, dst_sec + dst_off + KV_REC_HDR_SIZE + aligned,
                          trl, sizeof(trl));
}

static int kv_copy_record_between_sectors(const phon_kv_t *kv,
                                          uint32_t src_sec, uint16_t src_off,
                                          uint32_t dst_sec, uint16_t dst_off,
                                          uint16_t payload_len)
{
    const uint16_t aligned = kv_align4(payload_len);
    const uint16_t body_sz = (uint16_t)(KV_REC_HDR_SIZE + aligned);
    uint8_t chunk[KV_CHUNK_BYTES];

    /* Copy header + aligned payload first, leaving commit trailer for last. */
    uint16_t copied = 0u;
    while (copied < body_sz) {
        const uint16_t rem = (uint16_t)(body_sz - copied);
        const size_t take = (rem > sizeof(chunk)) ? sizeof(chunk) : (size_t)rem;
        int rc = kv_flash_read(kv, src_sec + src_off + copied, chunk, take);
        if (rc != PHON_KV_OK) {
            return rc;
        }
        rc = kv_flash_write(kv, dst_sec + dst_off + copied, chunk, take);
        if (rc != PHON_KV_OK) {
            return rc;
        }
        copied = (uint16_t)(copied + take);
    }

    uint8_t trl[KV_REC_TRL_SIZE];
    phon_le32_write(trl, KV_REC_COMMIT_MAGIC);
    return kv_flash_write(kv, dst_sec + dst_off + body_sz, trl, sizeof(trl));
}

/*
 * Atomic ping-pong compaction into the standby sector, optionally replacing or
 * inserting `upd_key` (when upd_key != 0; skipped if upd_flags & DELETED).
 */
static int kv_compact_internal(phon_kv_t *kv, uint16_t upd_key, uint16_t upd_flags,
                               const uint8_t *upd_data, uint16_t upd_len)
{
    const uint8_t  src_idx = kv->active_idx;
    const uint8_t  dst_idx = (uint8_t)(src_idx ^ 1u);
    const uint32_t src_sec = kv->sector_addr[src_idx];
    const uint32_t dst_sec = kv->sector_addr[dst_idx];

    /* Collect latest record offset per unique key in active sector (bounded stack). */
    uint16_t live_keys[PHON_KV_MAX_KEYS];
    uint16_t live_offs[PHON_KV_MAX_KEYS];
    uint16_t live_lens[PHON_KV_MAX_KEYS];
    uint8_t  live_del[PHON_KV_MAX_KEYS];
    size_t   live_cnt = 0u;

    uint16_t scan_off = KV_SEC_HDR_SIZE;
    while (scan_off < kv->write_off && (uint32_t)scan_off + KV_REC_OVERHEAD <= PHON_KV_SECTOR_SIZE) {
        kv_rec_info_t rec;
        if (kv_probe_record(kv, src_sec, scan_off, &rec) != 1) {
            break;
        }
        size_t idx = live_cnt;
        for (size_t i = 0u; i < live_cnt; ++i) {
            if (live_keys[i] == rec.key) {
                idx = i;
                break;
            }
        }
        if (idx == live_cnt) {
            if (live_cnt >= PHON_KV_MAX_KEYS) {
                return PHON_KV_ERR_NO_SPACE;
            }
            live_cnt++;
        }
        live_keys[idx] = rec.key;
        live_offs[idx] = rec.rec_off;
        live_lens[idx] = rec.len;
        live_del[idx]  = (uint8_t)((rec.flags & KV_FLAG_DELETED) != 0u ? 1u : 0u);
        scan_off = (uint16_t)(scan_off + kv_rec_total_size(rec.len));
    }

    /* Check space budget BEFORE touching the standby sector. */
    uint32_t needed = KV_SEC_HDR_SIZE;
    for (size_t i = 0u; i < live_cnt; ++i) {
        if (live_del[i] != 0u || (upd_key != 0u && live_keys[i] == upd_key)) {
            continue;
        }
        needed += kv_rec_total_size(live_lens[i]);
    }
    if (upd_key != 0u && (upd_flags & KV_FLAG_DELETED) == 0u) {
        needed += kv_rec_total_size(upd_len);
    }
    if (needed > PHON_KV_SECTOR_SIZE) {
        return PHON_KV_ERR_NO_SPACE;
    }

    /* 1. Format standby sector in PREPARING state with generation + 1. */
    const uint32_t next_gen = kv->generation + 1u;
    int rc = kv_format_sector_preparing(kv, dst_sec, next_gen);
    if (rc != PHON_KV_OK) {
        return rc;
    }

    /* 2. Copy all surviving live records from active -> standby. */
    uint16_t dst_off = KV_SEC_HDR_SIZE;
    for (size_t i = 0u; i < live_cnt; ++i) {
        if (live_del[i] != 0u || (upd_key != 0u && live_keys[i] == upd_key)) {
            continue;
        }
        rc = kv_copy_record_between_sectors(kv, src_sec, live_offs[i],
                                            dst_sec, dst_off, live_lens[i]);
        if (rc != PHON_KV_OK) {
            return rc;
        }
        dst_off = (uint16_t)(dst_off + kv_rec_total_size(live_lens[i]));
    }

    /* 3. Append the updated/new key if not a deletion. */
    if (upd_key != 0u && (upd_flags & KV_FLAG_DELETED) == 0u) {
        rc = kv_write_record_from_mem(kv, dst_sec, dst_off, upd_key, 0u, upd_data, upd_len);
        if (rc != PHON_KV_OK) {
            return rc;
        }
        dst_off = (uint16_t)(dst_off + kv_rec_total_size(upd_len));
    }

    /* 4. Atomic commit point: promote standby -> ACTIVE (0xFFFFFFFF -> 0x5555AAAA). */
    rc = kv_write_sector_state(kv, dst_sec, KV_SEC_ACTIVE);
    if (rc != PHON_KV_OK) {
        return rc;
    }

    /* 5. Best-effort retire old active sector (0x5555AAAA -> 0x00000000). */
    (void)kv_write_sector_state(kv, src_sec, KV_SEC_RETIRED);

    kv->active_idx    = dst_idx;
    kv->generation    = next_gen;
    kv->write_off     = dst_off;
    kv->has_torn_tail = false;
    return PHON_KV_OK;
}

static bool kv_value_equals_flash(const phon_kv_t *kv, uint16_t rec_off,
                                  const uint8_t *data, uint16_t len)
{
    const uint32_t base = kv->sector_addr[kv->active_idx] + rec_off + KV_REC_HDR_SIZE;
    uint8_t chunk[KV_CHUNK_BYTES];
    uint16_t done = 0u;
    while (done < len) {
        const uint16_t rem = (uint16_t)(len - done);
        const size_t take = (rem > sizeof(chunk)) ? sizeof(chunk) : (size_t)rem;
        if (kv_flash_read(kv, base + done, chunk, take) != PHON_KV_OK) {
            return false;
        }
        if (memcmp(chunk, data + done, take) != 0) {
            return false;
        }
        done = (uint16_t)(done + take);
    }
    return true;
}

int phon_kv_mount(phon_kv_t *kv, const phon_kv_flash_ops_t *ops,
                 uint32_t sector_a_addr, uint32_t sector_b_addr)
{
    if (kv == NULL || ops == NULL ||
        ops->read == NULL || ops->erase_4k == NULL || ops->write == NULL ||
        sector_a_addr == sector_b_addr ||
        (sector_a_addr & (PHON_KV_SECTOR_SIZE - 1u)) != 0u ||
        (sector_b_addr & (PHON_KV_SECTOR_SIZE - 1u)) != 0u) {
        return PHON_KV_ERR_ARG;
    }

    memset(kv, 0, sizeof(*kv));
    kv->ops            = *ops;
    kv->sector_addr[0] = sector_a_addr;
    kv->sector_addr[1] = sector_b_addr;

    uint32_t gen[2]   = { 0u, 0u };
    uint32_t state[2] = { 0u, 0u };
    bool active[2]    = { false, false };

    for (uint8_t i = 0u; i < 2u; ++i) {
        if (kv_read_sector_header(kv, kv->sector_addr[i], &gen[i], &state[i]) &&
            state[i] == KV_SEC_ACTIVE) {
            active[i] = true;
        }
    }

    if (active[0] && active[1]) {
        /* Interrupted right between promoting new ACTIVE and retiring old ACTIVE. */
        const uint8_t winner = (gen[1] > gen[0]) ? 1u : 0u;
        const uint8_t loser  = (uint8_t)(winner ^ 1u);
        (void)kv_write_sector_state(kv, kv->sector_addr[loser], KV_SEC_RETIRED);
        kv->active_idx = winner;
        kv->generation = gen[winner];
    } else if (active[0]) {
        kv->active_idx = 0u;
        kv->generation = gen[0];
    } else if (active[1]) {
        kv->active_idx = 1u;
        kv->generation = gen[1];
    } else {
        /* Fresh/unformatted storage: initialize sector A as generation 1. */
        int rc = kv_format_sector_preparing(kv, kv->sector_addr[0], 1u);
        if (rc != PHON_KV_OK) {
            return rc;
        }
        rc = kv_write_sector_state(kv, kv->sector_addr[0], KV_SEC_ACTIVE);
        if (rc != PHON_KV_OK) {
            return rc;
        }
        kv->active_idx = 0u;
        kv->generation = 1u;
    }

    kv_scan_active_tail(kv);
    kv->mounted = true;
    return PHON_KV_OK;
}

int phon_kv_get(const phon_kv_t *kv, uint16_t key,
               void *out_buf, size_t out_cap, size_t *out_len)
{
    if (kv == NULL || !kv->mounted || key == 0u) {
        return PHON_KV_ERR_ARG;
    }
    kv_rec_info_t rec;
    if (!kv_find_latest(kv, key, &rec)) {
        return PHON_KV_ERR_NOT_FOUND;
    }
    if (out_len != NULL) {
        *out_len = rec.len;
    }
    if (rec.len == 0u) {
        return PHON_KV_OK;
    }
    if (out_buf == NULL || out_cap < rec.len) {
        return PHON_KV_ERR_BUF_SMALL;
    }
    const uint32_t addr = kv->sector_addr[kv->active_idx] + rec.rec_off + KV_REC_HDR_SIZE;
    return kv_flash_read(kv, addr, (uint8_t *)out_buf, rec.len);
}

int phon_kv_put(phon_kv_t *kv, uint16_t key, const void *data, size_t len)
{
    if (kv == NULL || !kv->mounted || key == 0u ||
        len > PHON_KV_MAX_VALUE_BYTES || (len > 0u && data == NULL)) {
        return PHON_KV_ERR_ARG;
    }

    /* Deduplicate identical value writes to preserve flash endurance. */
    kv_rec_info_t existing;
    if (kv_find_latest(kv, key, &existing) && existing.len == len &&
        (len == 0u || kv_value_equals_flash(kv, existing.rec_off, (const uint8_t *)data, (uint16_t)len))) {
        return PHON_KV_OK;
    }

    const uint16_t rec_sz = kv_rec_total_size((uint16_t)len);
    if (kv->has_torn_tail || (uint32_t)kv->write_off + rec_sz > PHON_KV_SECTOR_SIZE) {
        return kv_compact_internal(kv, key, 0u, (const uint8_t *)data, (uint16_t)len);
    }

    const uint32_t sec = kv->sector_addr[kv->active_idx];
    const int rc = kv_write_record_from_mem(kv, sec, kv->write_off, key, 0u,
                                            (const uint8_t *)data, (uint16_t)len);
    if (rc != PHON_KV_OK) {
        /* A failed append may leave torn bytes at write_off; force compaction next time. */
        kv->has_torn_tail = true;
        return rc;
    }
    kv->write_off = (uint16_t)(kv->write_off + rec_sz);
    return PHON_KV_OK;
}

int phon_kv_del(phon_kv_t *kv, uint16_t key)
{
    if (kv == NULL || !kv->mounted || key == 0u) {
        return PHON_KV_ERR_ARG;
    }
    if (!kv_find_latest(kv, key, NULL)) {
        return PHON_KV_OK;
    }
    const uint16_t rec_sz = kv_rec_total_size(0u);
    if (kv->has_torn_tail || (uint32_t)kv->write_off + rec_sz > PHON_KV_SECTOR_SIZE) {
        return kv_compact_internal(kv, key, KV_FLAG_DELETED, NULL, 0u);
    }
    const uint32_t sec = kv->sector_addr[kv->active_idx];
    const int rc = kv_write_record_from_mem(kv, sec, kv->write_off, key, KV_FLAG_DELETED, NULL, 0u);
    if (rc != PHON_KV_OK) {
        kv->has_torn_tail = true;
        return rc;
    }
    kv->write_off = (uint16_t)(kv->write_off + rec_sz);
    return PHON_KV_OK;
}

int phon_kv_compact(phon_kv_t *kv)
{
    if (kv == NULL || !kv->mounted) {
        return PHON_KV_ERR_ARG;
    }
    return kv_compact_internal(kv, 0u, 0u, NULL, 0u);
}

uint32_t phon_kv_free_bytes(const phon_kv_t *kv)
{
    if (kv == NULL || !kv->mounted || kv->has_torn_tail || kv->write_off >= PHON_KV_SECTOR_SIZE) {
        return 0u;
    }
    return (uint32_t)(PHON_KV_SECTOR_SIZE - kv->write_off);
}

uint32_t phon_kv_generation(const phon_kv_t *kv)
{
    return (kv != NULL && kv->mounted) ? kv->generation : 0u;
}
