/*
 * Deterministic Host Simulator: 2 MB SPI NOR Flash (1->0 bit physics, 4 KB erase,
 * Dual-Bank h1000 UBoot selector, factory ANCIF/ANCIF1 seed) & C11 P-256 ECDSA.
 */

#include "phon/sim/sim_harness.h"

#include <string.h>

#define SIM_FLASH_BYTES        0x00200000u
#define SIM_SECTOR_BYTES       0x00001000u
#define SIM_BANK1_BASE         0x00001000u
#define SIM_BANK2_BASE         0x000FB000u
#define SIM_BANK_HDR_BYTES     0x00000020u
#define SIM_BANK_MAX_PAYLOAD   0x000F7000u
#define SIM_PROTECTED_ADDR     0x001F5000u /* Protects 0x1F5000..0x1FFFFF VM + BTIF + ANCIF + key_mac */

static uint8_t  g_nor[SIM_FLASH_BYTES];
static uint32_t g_erase_cnt[SIM_FLASH_BYTES / SIM_SECTOR_BYTES];
static uint32_t g_active_bank = SIM_BANK1_BASE;
static bool     g_flash_ready = false;
static bool     g_ignore_write_armed = false;
static uint32_t g_ignore_write_addr;
static uint8_t  g_maskrom[65536];

static uint16_t sim_crc16_xmodem(const uint8_t *d, size_t n)
{
    uint16_t crc = 0u;
    for (size_t i = 0u; i < n; i++) {
        crc ^= (uint16_t)((uint16_t)d[i] << 8);
        for (unsigned b = 0u; b < 8u; b++) {
            crc = (uint16_t)((crc & 0x8000u) ? ((crc << 1) ^ 0x1021u) : (crc << 1));
        }
    }
    return crc;
}

static void sim_jl_crypt(uint8_t *out, const uint8_t *in, size_t n, uint16_t key)
{
    for (size_t i = 0u; i < n; i++) {
        out[i] = (uint8_t)(in[i] ^ (uint8_t)(key & 0xFFu));
        key = (uint16_t)(((uint32_t)key << 1) ^ (((key & 0x8000u) != 0u) ? 0x1021u : 0u));
    }
}

static void sim_seed_factory_ancif(void)
{
    uint8_t *a0 = &g_nor[0x001FE000u];
    memset(a0, 0, 256u);
    a0[0] = 252u;
    a0[6] = 0x81u; a0[7] = 0x98u;
    a0[8] = 246u;  a0[9] = 0x00u;
    memcpy(&a0[10], "ANCGAIN01\0", 10u);
    a0[20] = 0x81u; a0[21] = 0x70u;
    a0[22] = 8u; a0[23] = 3u; a0[24] = 1u; a0[25] = 3u; a0[26] = 1u;
    uint16_t c0 = sim_crc16_xmodem(&a0[6], 250u);
    a0[4] = (uint8_t)(c0 & 0xFFu);
    a0[5] = (uint8_t)(c0 >> 8);

    uint8_t *a1 = &g_nor[0x001FE100u];
    memset(a1, 0, 64u);
    a1[0] = 60u;
    a1[6] = 0xC1u; a1[7] = 0x98u;
    a1[8] = 54u;   a1[9] = 0x00u;
    memcpy(&a1[10], "ANCCOEF01\0", 10u);
    a1[20] = 0xA4u; a1[21] = 0x00u;
    a1[22] = 0x01u; a1[23] = 0x00u;
    uint16_t c1 = sim_crc16_xmodem(&a1[6], 58u);
    a1[4] = (uint8_t)(c1 & 0xFFu);
    a1[5] = (uint8_t)(c1 >> 8);
}

void phon_sim_flash_reset_with_bank1(uint16_t initial_seq)
{
    g_flash_ready = true;
    memset(g_nor, 0xFF, sizeof(g_nor));
    memset(g_erase_cnt, 0, sizeof(g_erase_cnt));
    g_ignore_write_armed = false;
    memset(g_maskrom, 0x5Au, sizeof(g_maskrom));
    g_active_bank = SIM_BANK1_BASE;

    uint8_t payload[256];
    for (size_t i = 0u; i < sizeof(payload); i++) {
        payload[i] = (uint8_t)(0xA5u ^ (uint8_t)i);
    }
    memcpy(&g_nor[SIM_BANK1_BASE + SIM_BANK_HDR_BYTES], payload, sizeof(payload));

    uint8_t hdr[32];
    memset(hdr, 0xFF, sizeof(hdr));
    uint16_t ecrc = sim_crc16_xmodem(payload, sizeof(payload));
    hdr[4] = (uint8_t)ecrc;        hdr[5] = (uint8_t)(ecrc >> 8);
    hdr[6] = (uint8_t)initial_seq; hdr[7] = (uint8_t)(initial_seq >> 8);
    hdr[8] = 0x00u; hdr[9] = 0x01u; hdr[10] = 0u; hdr[11] = 0u;
    uint16_t ed = sim_crc16_xmodem(&hdr[4], 28u);
    hdr[2] = (uint8_t)ed; hdr[3] = (uint8_t)(ed >> 8);
    uint16_t eh = sim_crc16_xmodem(&hdr[2], 30u);
    hdr[0] = (uint8_t)eh; hdr[1] = (uint8_t)(eh >> 8);
    sim_jl_crypt(&g_nor[SIM_BANK1_BASE], hdr, 32u, 0xFFFFu);
    sim_seed_factory_ancif();
}

static void sim_ensure_flash(void)
{
    if (!g_flash_ready) {
        phon_sim_flash_reset_with_bank1(1u);
    }
}

static bool sim_bank_valid(uint32_t base, uint16_t *out_seq)
{
    uint8_t dec[32];
    sim_jl_crypt(dec, &g_nor[base], 32u, 0xFFFFu);
    uint16_t eh = (uint16_t)((uint16_t)dec[0] | ((uint16_t)dec[1] << 8));
    if (eh != sim_crc16_xmodem(&dec[2], 30u)) {
        return false;
    }
    uint32_t el = (uint32_t)dec[8] | ((uint32_t)dec[9] << 8) |
                  ((uint32_t)dec[10] << 16) | ((uint32_t)dec[11] << 24);
    if (el == 0u || el > SIM_BANK_MAX_PAYLOAD) {
        return false;
    }
    uint16_t ecrc = (uint16_t)((uint16_t)dec[4] | ((uint16_t)dec[5] << 8));
    if (sim_crc16_xmodem(&g_nor[base + SIM_BANK_HDR_BYTES], el) != ecrc) {
        return false;
    }
    *out_seq = (uint16_t)((uint16_t)dec[6] | ((uint16_t)dec[7] << 8));
    return true;
}

void phon_sim_flash_select_bank_like_uboot(void)
{
    sim_ensure_flash();
    uint16_t s1 = 0u, s2 = 0u;
    bool v1 = sim_bank_valid(SIM_BANK1_BASE, &s1);
    bool v2 = sim_bank_valid(SIM_BANK2_BASE, &s2);
    if (v1 && v2) {
        g_active_bank = ((int16_t)(s2 - s1) > 0) ? SIM_BANK2_BASE : SIM_BANK1_BASE;
    } else {
        g_active_bank = v2 ? SIM_BANK2_BASE : SIM_BANK1_BASE;
    }
}

uint8_t *phon_sim_flash_raw_ptr(void) { sim_ensure_flash(); return g_nor; }
void phon_sim_flash_ignore_next_write(uint32_t addr)
{
    sim_ensure_flash();
    g_ignore_write_addr = addr;
    g_ignore_write_armed = true;
}
void phon_sim_flash_set_active_bank(uint32_t b)
{
    sim_ensure_flash();
    g_active_bank = (b >= SIM_BANK2_BASE) ? SIM_BANK2_BASE : SIM_BANK1_BASE;
}
uint32_t phon_sim_flash_get_erase_count(uint32_t addr)
{
    sim_ensure_flash();
    return (addr < SIM_FLASH_BYTES) ? g_erase_cnt[addr / SIM_SECTOR_BYTES] : 0u;
}

uint32_t phon_hal_flash_active_bank_base(void) { sim_ensure_flash(); return g_active_bank; }

/* The simulator runs command dispatch and the app tick on one thread. */
void phon_hal_ota_job_init(void) {}
bool phon_hal_ota_job_lock(void) { return true; }
void phon_hal_ota_job_unlock(void) {}
void phon_hal_proto_lock(void) {}
void phon_hal_proto_unlock(void) {}

int phon_hal_flash_read(uint32_t addr, uint8_t *out, size_t len)
{
    sim_ensure_flash();
    if (out == NULL || addr > SIM_FLASH_BYTES || len > (SIM_FLASH_BYTES - addr)) {
        return PHON_ERR_IO;
    }
    memcpy(out, &g_nor[addr], len);
    return PHON_OK;
}

int phon_hal_flash_erase_4k(uint32_t sector_addr)
{
    sim_ensure_flash();
    if ((sector_addr & (SIM_SECTOR_BYTES - 1u)) != 0u || sector_addr >= SIM_PROTECTED_ADDR) {
        return PHON_ERR_IO;
    }
    if (sector_addr >= g_active_bank &&
        sector_addr < (g_active_bank + SIM_BANK_HDR_BYTES + SIM_BANK_MAX_PAYLOAD)) {
        return PHON_ERR_IO;
    }
    memset(&g_nor[sector_addr], 0xFF, SIM_SECTOR_BYTES);
    g_erase_cnt[sector_addr / SIM_SECTOR_BYTES]++;
    return PHON_OK;
}

int phon_hal_flash_write(uint32_t addr, const uint8_t *data, size_t len)
{
    sim_ensure_flash();
    if (data == NULL || addr >= SIM_PROTECTED_ADDR || len > (SIM_PROTECTED_ADDR - addr)) {
        return PHON_ERR_IO;
    }
    if (g_ignore_write_armed && addr == g_ignore_write_addr) {
        g_ignore_write_armed = false;
        return PHON_OK;
    }
    for (size_t i = 0u; i < len; i++) {
        g_nor[addr + i] &= data[i];
    }
    return PHON_OK;
}

int phon_hal_flash_zero_xip_safe_32b(uint32_t addr)
{
    uint8_t zeros[32] = {0};
    return phon_hal_flash_write(addr, zeros, sizeof(zeros));
}

const uint8_t *phon_hal_maskrom_ptr(size_t *out_size)
{
    sim_ensure_flash();
    if (out_size != NULL) {
        *out_size = sizeof(g_maskrom);
    }
    return g_maskrom;
}

/* Pure C11 NIST P-256 (secp256r1) ECDSA Verifier */
typedef struct { uint32_t w[8]; } u256_t;
typedef struct { u256_t X, Y, Z; } jac_t;

static const u256_t k_p  = {{0xFFFFFFFFu,0xFFFFFFFFu,0xFFFFFFFFu,0u,0u,0u,1u,0xFFFFFFFFu}};
static const u256_t k_n  = {{0xFC632551u,0xF3B9CAC2u,0xA7179E84u,0xBCE6FAADu,0xFFFFFFFFu,0xFFFFFFFFu,0u,0xFFFFFFFFu}};
static const u256_t k_b  = {{0x27D2604Bu,0x3BCE3C3Eu,0xCC53B0F6u,0x651D06B0u,0x769886BCu,0xB3EBBD55u,0xAA3A93E7u,0x5AC635D8u}};
static const u256_t k_gx = {{0xD898C296u,0xF4A13945u,0x2DEB33A0u,0x77037D81u,0x63A440F2u,0xF8BCE6E5u,0xE12C4247u,0x6B17D1F2u}};
static const u256_t k_gy = {{0x37BF51F5u,0xCBB64068u,0x6B315ECEu,0x2BCE3357u,0x7C0F9E16u,0x8EE7EB4Au,0xFE1A7F9Bu,0x4FE342E2u}};

static void u256_be(u256_t *o, const uint8_t be[32])
{
    for (unsigned i = 0u; i < 8u; i++) {
        unsigned k = (7u - i) * 4u;
        o->w[i] = ((uint32_t)be[k] << 24) | ((uint32_t)be[k + 1u] << 16) |
                  ((uint32_t)be[k + 2u] << 8) | (uint32_t)be[k + 3u];
    }
}

static bool u256_z(const u256_t *a)
{
    uint32_t v = 0u;
    for (unsigned i = 0u; i < 8u; i++) { v |= a->w[i]; }
    return v == 0u;
}

static int u256_cmp(const u256_t *a, const u256_t *b)
{
    for (int i = 7; i >= 0; i--) {
        if (a->w[i] != b->w[i]) { return (a->w[i] > b->w[i]) ? 1 : -1; }
    }
    return 0;
}

static uint32_t u256_sub(u256_t *o, const u256_t *a, const u256_t *b)
{
    uint64_t brw = 0u;
    for (unsigned i = 0u; i < 8u; i++) {
        uint64_t av = a->w[i], bv = (uint64_t)b->w[i] + brw;
        o->w[i] = (uint32_t)((av >= bv) ? (av - bv) : ((1ULL << 32) + av - bv));
        brw = (av < bv) ? 1u : 0u;
    }
    return (uint32_t)brw;
}

static void m_add(u256_t *o, const u256_t *a, const u256_t *b, const u256_t *m)
{
    uint64_t c = 0u;
    u256_t s;
    for (unsigned i = 0u; i < 8u; i++) {
        uint64_t t = (uint64_t)a->w[i] + b->w[i] + c;
        s.w[i] = (uint32_t)t; c = t >> 32;
    }
    if (c != 0u || u256_cmp(&s, m) >= 0) { (void)u256_sub(o, &s, m); } else { *o = s; }
}

static void m_sub(u256_t *o, const u256_t *a, const u256_t *b, const u256_t *m)
{
    u256_t d;
    if (u256_sub(&d, a, b) != 0u) {
        uint64_t c = 0u;
        for (unsigned i = 0u; i < 8u; i++) {
            uint64_t t = (uint64_t)d.w[i] + m->w[i] + c;
            o->w[i] = (uint32_t)t; c = t >> 32;
        }
    } else { *o = d; }
}

static void m_mul(u256_t *o, const u256_t *a, const u256_t *b, const u256_t *m)
{
    uint32_t pr[16] = {0}, rm[9] = {0};
    for (unsigned i = 0u; i < 8u; i++) {
        uint64_t c = 0u;
        for (unsigned j = 0u; j < 8u; j++) {
            uint64_t t = (uint64_t)pr[i + j] + (uint64_t)a->w[i] * b->w[j] + c;
            pr[i + j] = (uint32_t)t; c = t >> 32;
        }
        pr[i + 8u] = (uint32_t)c;
    }
    for (int bit = 511; bit >= 0; bit--) {
        uint32_t in_b = (pr[(unsigned)bit >> 5] >> ((unsigned)bit & 31u)) & 1u;
        for (int w = 8; w > 0; w--) { rm[w] = (rm[w] << 1) | (rm[w - 1] >> 31); }
        rm[0] = (rm[0] << 1) | in_b;
        bool ge = (rm[8] > 0u);
        for (int w = 7; !ge && w >= 0; w--) {
            if (rm[w] != m->w[w]) { ge = (rm[w] > m->w[w]); break; }
            if (w == 0) { ge = true; }
        }
        if (ge) {
            uint64_t brw = 0u;
            for (unsigned w = 0u; w < 8u; w++) {
                uint64_t rv = rm[w], mv = (uint64_t)m->w[w] + brw;
                rm[w] = (uint32_t)((rv >= mv) ? (rv - mv) : ((1ULL << 32) + rv - mv));
                brw = (rv < mv) ? 1u : 0u;
            }
            rm[8] = (uint32_t)(rm[8] - brw);
        }
    }
    for (unsigned i = 0u; i < 8u; i++) { o->w[i] = rm[i]; }
}

static void m_inv(u256_t *o, const u256_t *a, const u256_t *m)
{
    u256_t e = *m, two = {{2u,0,0,0,0,0,0,0}}, r = {{1u,0,0,0,0,0,0,0}}, bs = *a;
    (void)u256_sub(&e, &e, &two);
    for (unsigned b = 0u; b < 256u; b++) {
        if (((e.w[b >> 5] >> (b & 31u)) & 1u) != 0u) { m_mul(&r, &r, &bs, m); }
        m_mul(&bs, &bs, &bs, m);
    }
    *o = r;
}

static void jac_dbl(jac_t *o, const jac_t *p)
{
    if (u256_z(&p->Z) || u256_z(&p->Y)) { memset(o, 0, sizeof(*o)); return; }
    u256_t dl, gm, bt, t1, t2, al, b4, b8, x3, y3, z3, g2;
    m_mul(&dl, &p->Z, &p->Z, &k_p); m_mul(&gm, &p->Y, &p->Y, &k_p); m_mul(&bt, &p->X, &gm, &k_p);
    m_sub(&t1, &p->X, &dl, &k_p); m_add(&t2, &p->X, &dl, &k_p); m_mul(&t1, &t1, &t2, &k_p);
    m_add(&al, &t1, &t1, &k_p); m_add(&al, &al, &t1, &k_p);
    m_add(&b4, &bt, &bt, &k_p); m_add(&b4, &b4, &b4, &k_p); m_add(&b8, &b4, &b4, &k_p);
    m_mul(&x3, &al, &al, &k_p); m_sub(&x3, &x3, &b8, &k_p);
    m_add(&z3, &p->Y, &p->Z, &k_p); m_mul(&z3, &z3, &z3, &k_p); m_sub(&z3, &z3, &gm, &k_p); m_sub(&z3, &z3, &dl, &k_p);
    m_sub(&t1, &b4, &x3, &k_p); m_mul(&y3, &al, &t1, &k_p);
    m_mul(&g2, &gm, &gm, &k_p); m_add(&g2, &g2, &g2, &k_p); m_add(&g2, &g2, &g2, &k_p); m_add(&g2, &g2, &g2, &k_p);
    m_sub(&y3, &y3, &g2, &k_p);
    o->X = x3; o->Y = y3; o->Z = z3;
}

static void jac_add(jac_t *o, const jac_t *p, const jac_t *q)
{
    if (u256_z(&p->Z)) { *o = *q; return; }
    if (u256_z(&q->Z)) { *o = *p; return; }
    u256_t z1, z2, u1, u2, s1, s2, h, ii, j, r, v, x3, y3, z3, t1, t2;
    m_mul(&z1, &p->Z, &p->Z, &k_p); m_mul(&z2, &q->Z, &q->Z, &k_p);
    m_mul(&u1, &p->X, &z2, &k_p); m_mul(&u2, &q->X, &z1, &k_p);
    m_mul(&t1, &q->Z, &z2, &k_p); m_mul(&s1, &p->Y, &t1, &k_p);
    m_mul(&t2, &p->Z, &z1, &k_p); m_mul(&s2, &q->Y, &t2, &k_p);
    if (u256_cmp(&u1, &u2) == 0) {
        if (u256_cmp(&s1, &s2) == 0) { jac_dbl(o, p); } else { memset(o, 0, sizeof(*o)); }
        return;
    }
    m_sub(&h, &u2, &u1, &k_p); m_add(&ii, &h, &h, &k_p); m_mul(&ii, &ii, &ii, &k_p); m_mul(&j, &h, &ii, &k_p);
    m_sub(&r, &s2, &s1, &k_p); m_add(&r, &r, &r, &k_p); m_mul(&v, &u1, &ii, &k_p);
    m_mul(&x3, &r, &r, &k_p); m_sub(&x3, &x3, &j, &k_p); m_sub(&x3, &x3, &v, &k_p); m_sub(&x3, &x3, &v, &k_p);
    m_sub(&t1, &v, &x3, &k_p); m_mul(&y3, &r, &t1, &k_p); m_mul(&t2, &s1, &j, &k_p); m_add(&t2, &t2, &t2, &k_p); m_sub(&y3, &y3, &t2, &k_p);
    m_add(&z3, &p->Z, &q->Z, &k_p); m_mul(&z3, &z3, &z3, &k_p); m_sub(&z3, &z3, &z1, &k_p); m_sub(&z3, &z3, &z2, &k_p); m_mul(&z3, &z3, &h, &k_p);
    o->X = x3; o->Y = y3; o->Z = z3;
}

static void jac_mul(jac_t *o, const u256_t *k, const u256_t *bx, const u256_t *by)
{
    jac_t acc = {{{0}}, {{0}}, {{0}}}, add = {*bx, *by, {{1u,0,0,0,0,0,0,0}}};
    for (unsigned b = 0u; b < 256u; b++) {
        if (((k->w[b >> 5] >> (b & 31u)) & 1u) != 0u) { jac_add(&acc, &acc, &add); }
        jac_dbl(&add, &add);
    }
    *o = acc;
}

int phon_hal_ecdsa_p256_verify(const uint8_t pubkey64[64], const uint8_t hash32[32], const uint8_t sig64[64])
{
    if (pubkey64 == NULL || hash32 == NULL || sig64 == NULL) { return PHON_ERR_ARG; }
    u256_t r, s, e, qx, qy, lhs, rhs, t1, three = {{3u,0,0,0,0,0,0,0}}, w, u1, u2, z2, zi, v;
    u256_be(&r, &sig64[0]); u256_be(&s, &sig64[32]); u256_be(&e, hash32);
    u256_be(&qx, &pubkey64[0]); u256_be(&qy, &pubkey64[32]);
    if (u256_z(&r) || u256_cmp(&r, &k_n) >= 0 || u256_z(&s) || u256_cmp(&s, &k_n) >= 0 ||
        u256_cmp(&qx, &k_p) >= 0 || u256_cmp(&qy, &k_p) >= 0) { return PHON_ERR_SIG; }
    m_mul(&lhs, &qy, &qy, &k_p); m_mul(&t1, &qx, &qx, &k_p); m_mul(&rhs, &t1, &qx, &k_p);
    m_mul(&t1, &qx, &three, &k_p); m_sub(&rhs, &rhs, &t1, &k_p); m_add(&rhs, &rhs, &k_b, &k_p);
    if (u256_cmp(&lhs, &rhs) != 0) { return PHON_ERR_SIG; }
    if (u256_cmp(&e, &k_n) >= 0) { (void)u256_sub(&e, &e, &k_n); }
    m_inv(&w, &s, &k_n); m_mul(&u1, &e, &w, &k_n); m_mul(&u2, &r, &w, &k_n);
    jac_t p1, p2, pt;
    jac_mul(&p1, &u1, &k_gx, &k_gy); jac_mul(&p2, &u2, &qx, &qy); jac_add(&pt, &p1, &p2);
    if (u256_z(&pt.Z)) { return PHON_ERR_SIG; }
    m_mul(&z2, &pt.Z, &pt.Z, &k_p); m_inv(&zi, &z2, &k_p); m_mul(&v, &pt.X, &zi, &k_p);
    if (u256_cmp(&v, &k_n) >= 0) { (void)u256_sub(&v, &v, &k_n); }
    return (u256_cmp(&v, &r) == 0) ? PHON_OK : PHON_ERR_SIG;
}
