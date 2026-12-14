/*
 * JL7083F6 (br50) 2 MB SFC NOR Flash, XIP-Safe 32B Rollback Zeroing, MaskROM & uECC P-256 HAL
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "s40/hal/types.h"
#include "s40/hal/flash.h"
#include "s40/hal/flash_layout.h"

#include "app_config.h"
#include "flash_trace.h"
#include "asm/cpu.h"
#include "system/includes.h"
#include "boot.h"

#define S40_MASKROM_BASE_ADDR      0x000F0000u
#define S40_MASKROM_SIZE_BYTES     65536u
#define S40_FLASH_PAGE_SIZE        256u

/* Private SFC entry points. Call only for a checked range from task context. */
extern int s40_sdk_flash_read_raw(uint8_t *buf, uint32_t offset, uint32_t len);
extern int s40_sdk_flash_erase_4k(uint32_t addr);
extern int s40_sdk_flash_write(const uint8_t *buf, uint32_t len, uint32_t addr);

/* Open C11 NIST P-256 ECDSA verification lives in s40/util/crypto.h */

static OS_MUTEX g_ota_job_mutex;
static bool g_ota_job_mutex_ready;
static OS_MUTEX g_sfc_io_mutex;
static bool g_sfc_io_mutex_ready;
static OS_MUTEX g_proto_kv_mutex;
static bool g_proto_kv_mutex_ready;
/* Physical RAM0 bounce buffer so VMEM (0x0040xxxx) stack/heap never hits SFC DMA. */
static _Alignas(4) uint8_t g_sfc_bounce[S40_FLASH_PAGE_SIZE];
volatile s40_flash_trace_t g_s40_flash_trace[2] = {
    {.owner_core = 0xFFu},
    {.owner_core = 0xFFu},
};

__attribute__((section(".volatile_ram_code")))
void s40_flash_trace_milestone(uint8_t milestone)
{
    const uint8_t core = (uint8_t)(core_num() & 1);
    volatile s40_flash_trace_t *trace = &g_s40_flash_trace[core];
    trace->milestone = milestone;
    trace->seq++;
    if (milestone == S40_FLASH_MS_SUSPEND_REQ) {
        trace->suspend_seq++;
        trace->owner_core = core;
    } else if (milestone == S40_FLASH_MS_RESUME_DONE) {
        trace->owner_core = 0xFFu;
    }
}

static volatile s40_flash_trace_t *s40_flash_trace_start(uint8_t operation,
                                                        uint32_t address, uint32_t length)
{
    const uint8_t core = (uint8_t)(core_num() & 1);
    volatile s40_flash_trace_t *trace = &g_s40_flash_trace[core];
    trace->address = address;
    trace->length = length;
    trace->operation = operation;
    trace->milestone = (uint8_t)S40_FLASH_MS_ENTER;
    trace->owner_core = core;
    trace->seq++;
    return trace;
}

void s40_hal_ota_job_init(void)
{
    g_ota_job_mutex_ready = os_mutex_create(&g_ota_job_mutex) == 0;
    if (!g_sfc_io_mutex_ready) {
        g_sfc_io_mutex_ready = os_mutex_create(&g_sfc_io_mutex) == 0;
    }
    if (!g_proto_kv_mutex_ready) {
        g_proto_kv_mutex_ready = os_mutex_create(&g_proto_kv_mutex) == 0;
    }
}

static bool sfc_io_lock(void)
{
    return !g_sfc_io_mutex_ready || os_mutex_pend(&g_sfc_io_mutex, 0) == 0;
}

static void sfc_io_unlock(void)
{
    if (g_sfc_io_mutex_ready) {
        (void)os_mutex_post(&g_sfc_io_mutex);
    }
}

bool s40_hal_ota_job_lock(void)
{
    return g_ota_job_mutex_ready && os_mutex_pend(&g_ota_job_mutex, 0) == 0;
}

void s40_hal_ota_job_unlock(void)
{
    (void)os_mutex_post(&g_ota_job_mutex);
}

void s40_hal_proto_lock(void)
{
    if (g_proto_kv_mutex_ready) {
        (void)os_mutex_pend(&g_proto_kv_mutex, 0);
    }
}

void s40_hal_proto_unlock(void)
{
    if (g_proto_kv_mutex_ready) {
        (void)os_mutex_post(&g_proto_kv_mutex);
    }
}

uint32_t s40_hal_flash_active_bank_base(void)
{
    const BOOT_INFO *bi = get_boot_info();
    if (bi != NULL && bi->sfc.sfc_base_addr >= S40_FLASH_BANK2_BASE) {
        return S40_FLASH_BANK2_BASE;
    }
    return S40_FLASH_BANK1_BASE;
}

int s40_hal_flash_read(uint32_t addr, uint8_t *out, size_t len)
{
    if (out == NULL && len > 0u) {
        return S40_ERR_ARG;
    }
    if (len == 0u) {
        return S40_OK;
    }
    if (addr >= S40_FLASH_SIZE_BYTES || len > S40_FLASH_SIZE_BYTES - addr) {
        return S40_ERR_ARG;
    }
    if (cpu_in_irq() || cpu_irq_disabled()) {
        return S40_ERR_STATE;
    }
    if (!sfc_io_lock()) {
        return S40_ERR_BUSY;
    }
    int status = S40_OK;
    while (len > 0u) {
        /* Bounce every read through physical RAM0 g_sfc_bounce (<= 256 B). */
        const uint32_t take = len > S40_FLASH_PAGE_SIZE ? S40_FLASH_PAGE_SIZE : (uint32_t)len;
        volatile s40_flash_trace_t *trace = s40_flash_trace_start(1u, addr, take);
        const int rc = s40_sdk_flash_read_raw(g_sfc_bounce, addr, take);
        trace->operation = 0x81u;
        trace->owner_core = 0xFFu;
        if (rc != (int)take) {
            status = S40_ERR_IO;
            break;
        }
        memcpy(out, g_sfc_bounce, take);
        addr += take;
        out += take;
        len -= take;
    }
    sfc_io_unlock();
    return status;
}

static bool flash_span_fits(uint32_t addr, size_t len, uint32_t start, uint32_t end)
{
    return addr >= start && addr < end && len <= end - addr;
}

static bool flash_mutation_allowed(uint32_t addr, size_t len, bool erase)
{
    const uint32_t active = s40_hal_flash_active_bank_base();
    const uint32_t passive = active == S40_FLASH_BANK1_BASE ? S40_FLASH_BANK2_BASE : S40_FLASH_BANK1_BASE;
    uint32_t end = passive + S40_FLASH_BANK_HDR_SIZE + S40_FLASH_BANK_MAX_PAYLOAD;
    if (erase) {
        end = (end + S40_FLASH_SECTOR_SIZE - 1u) & ~(S40_FLASH_SECTOR_SIZE - 1u);
    }
    return flash_span_fits(addr, len, passive, end) ||
           flash_span_fits(addr, len, S40_FLASH_KV_SECTOR_A_ADDR, S40_FLASH_BANK2_BASE) ||
           flash_span_fits(addr, len, S40_FLASH_TENTATIVE_META_ADDR, S40_FLASH_CRASH_SECTOR_ADDR) ||
           flash_span_fits(addr, len, S40_FLASH_CRASH_SECTOR_ADDR, S40_FLASH_VM_ADDR);
}

int s40_hal_flash_erase_4k(uint32_t sector_addr)
{
    if ((sector_addr & (S40_FLASH_SECTOR_SIZE - 1u)) != 0u) {
        return S40_ERR_ARG;
    }
    if (cpu_in_irq() || cpu_irq_disabled() ||
        !flash_mutation_allowed(sector_addr, S40_FLASH_SECTOR_SIZE, true)) {
        return S40_ERR_STATE;
    }
    if (!sfc_io_lock()) {
        return S40_ERR_BUSY;
    }
    volatile s40_flash_trace_t *trace = s40_flash_trace_start(2u, sector_addr, S40_FLASH_SECTOR_SIZE);
    wdt_clear();
    const int rc = s40_sdk_flash_erase_4k(sector_addr);
    wdt_clear();
    trace->operation = 0x82u;
    trace->owner_core = 0xFFu;
    sfc_io_unlock();
    return rc == 0 ? S40_OK : S40_ERR_IO;
}

int s40_hal_flash_write(uint32_t addr, const uint8_t *data, size_t len)
{
    if (data == NULL && len > 0u) {
        return S40_ERR_ARG;
    }
    if (len == 0u) {
        return S40_OK;
    }
    if (cpu_in_irq() || cpu_irq_disabled() || !flash_mutation_allowed(addr, len, false)) {
        return S40_ERR_STATE;
    }
    if (!sfc_io_lock()) {
        return S40_ERR_BUSY;
    }
    int status = S40_OK;
    while (len > 0u) {
        const size_t page_rem = S40_FLASH_PAGE_SIZE - (addr & (S40_FLASH_PAGE_SIZE - 1u));
        const size_t take = len < page_rem ? len : page_rem;
        memcpy(g_sfc_bounce, data, take);
        volatile s40_flash_trace_t *trace = s40_flash_trace_start(3u, addr, (uint32_t)take);
        wdt_clear();
        const int rc = s40_sdk_flash_write(g_sfc_bounce, (uint32_t)take, addr);
        wdt_clear();
        trace->operation = 0x83u;
        trace->owner_core = 0xFFu;
        if (rc != (int)take) {
            status = S40_ERR_IO;
            break;
        }
        addr += (uint32_t)take;
        data += take;
        len -= take;
    }
    sfc_io_unlock();
    return status;
}

__attribute__((section(".volatile_ram_code"), noinline))
int s40_hal_flash_zero_xip_safe_32b(uint32_t addr)
{
    if (cpu_in_irq() || cpu_irq_disabled() || addr != s40_hal_flash_active_bank_base()) {
        return S40_ERR_STATE;
    }
    if (!sfc_io_lock()) {
        return S40_ERR_IO;
    }
    for (size_t i = 0u; i < 32u; i++) {
        g_sfc_bounce[i] = 0x00u;
    }
    const int rc = s40_sdk_flash_write(g_sfc_bounce, 32u, addr);
    sfc_io_unlock();
    return rc == 32 ? S40_OK : S40_ERR_IO;
}

const uint8_t *s40_hal_maskrom_ptr(size_t *out_size)
{
    if (out_size != NULL) {
        *out_size = S40_MASKROM_SIZE_BYTES;
    }
    return (const uint8_t *)(uintptr_t)S40_MASKROM_BASE_ADDR;
}

#include "s40/util/crypto.h"

int s40_hal_ecdsa_p256_verify(const uint8_t pubkey64[64], const uint8_t hash32[32],
                              const uint8_t sig64[64])
{
    if (pubkey64 == NULL || hash32 == NULL || sig64 == NULL) {
        return S40_ERR_ARG;
    }
    return s40_p256_ecdsa_verify(pubkey64, hash32, sig64) ? S40_OK : S40_ERR_SIG;
}
