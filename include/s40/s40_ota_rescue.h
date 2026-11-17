#ifndef S40_OTA_RESCUE_H
#define S40_OTA_RESCUE_H

/*
 * Haylou S40 Anti-Brick Boot Rescue, Crash Persistence, USB-C Console, and
 * 100% Deblobbed Dual-Bank NOR Flash OTA Engine (Replaces closed update.a)
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "s40/s40_board.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 1. Error & Status Codes
 * ========================================================================== */
typedef enum {
    S40_OK                      =  0,
    S40_ERR_INVALID_ARG         = -1,
    S40_ERR_IMAGE_TOO_LARGE     = -2,
    S40_ERR_NOT_INITIALIZED     = -3,
    S40_ERR_OFFSET_MISMATCH     = -4,
    S40_ERR_FLASH_IO            = -5,
    S40_ERR_CRC_MISMATCH        = -6,
    S40_ERR_SHA256_MISMATCH     = -7,
    S40_ERR_SIGNATURE_INVALID   = -8,
    S40_ERR_INCOMPLETE_IMAGE    = -9,
    S40_ERR_NO_FALLBACK_BANK    = -10
} s40_status_t;

/* ==========================================================================
 * 2. Dual-Bank h1000 Descriptor, Tentative Boot & Crash Record Formats
 * ========================================================================== */

/*
 * 32-byte Bank Image Descriptor (stBOOT_INFO_HEAD / h1000) stored encrypted
 * with jl_crypt(0xFFFF) at 0x001000 (Bank 1) and 0x0fb000 (Bank 2).
 *
 * XIP-Safe Rollback Proof:
 * Overwriting an active bank's 32-byte h1000 with 0x00 * 32 via NOR 1->0 bit
 * programming (NO 4 KB sector erase!) decrypts under jl_crypt(0xFFFF) to:
 *   eh = 0xDFFF, whereas crc16_xmodem(dec[2..31]) = 0xAC87 (0xDFFF != 0xAC87),
 * causing uboot.boot to reject the bank and boot the opposite working bank.
 */
#define S40_H1000_JL_CRYPT_KEY          0xFFFFu
#define S40_H1000_ZEROED_DEC_EH         0xDFFFu
#define S40_H1000_ZEROED_EXPECTED_CRC   0xAC87u

typedef struct __attribute__((packed)) {
    uint16_t eh;        /* +0x00: crc16_xmodem(bytes[0x02..0x1F]) */
    uint16_t ed;        /* +0x02: crc16_xmodem(bytes[0x04..0x1F]) */
    uint16_t ecrc;      /* +0x04: crc16_xmodem of bank payload [bank+0x20..+el] */
    uint16_t seq;       /* +0x06: monotonic bank sequence (active_seq + 1) */
    uint32_t el;        /* +0x08: payload byte length (<= 0x0F9000) */
    uint8_t  pad[20];   /* +0x0C..0x1F: 0xFF padding */
} s40_h1000_hdr_t;

_Static_assert(sizeof(s40_h1000_hdr_t) == 32u,
               "s40_h1000_hdr_t must be exactly 32 bytes");

/*
 * Dedicated 4 KB Tentative Boot Metadata Sector at 0x1F5000.
 * state_bits transitions strictly 1 -> 0 in NOR flash without sector erase:
 *   0xFF = Armed post-OTA (awaiting first boot into target_bank_base)
 *   0xFE = First tentative boot active (15 s confirmation timer running)
 *   0x00 = Confirmed healthy running bank
 *   0xF0 = Invalidated / rolled back
 */
#define S40_TENTATIVE_MAGIC             0x53345442u /* "S4TB" */
#define S40_TENTATIVE_STATE_ARMED       0xFFu
#define S40_TENTATIVE_STATE_BOOTING     0xFEu
#define S40_TENTATIVE_STATE_CONFIRMED   0x00u
#define S40_TENTATIVE_STATE_ROLLED_BACK 0xF0u

typedef struct __attribute__((packed)) {
    uint32_t magic;             /* +0x00: S40_TENTATIVE_MAGIC ("S4TB") */
    uint32_t target_bank_base;  /* +0x04: 0x00001000 or 0x000FB000 */
    uint16_t target_seq;        /* +0x08: expected h1000 sequence number */
    uint16_t header_crc16;      /* +0x0A: crc16_xmodem of [0x00..0x09] */
    uint32_t timeout_ms;        /* +0x0C: 15000 ms confirmation window */
    uint8_t  state_bits;        /* +0x10: 1->0 monotonic NOR state byte */
    uint8_t  reserved[15];      /* +0x11..0x1F: 0xFF */
} s40_tentative_meta_t;

_Static_assert(sizeof(s40_tentative_meta_t) == 32u,
               "s40_tentative_meta_t must be 32 bytes");

/*
 * Persistent 128-byte Exception / Crash Record in 4 KB Sector 0x1F4000
 * (32 append-only records per 4 KB sector).
 */
#define S40_CRASH_MAGIC                 0x53343021u /* "S40!" */
#define S40_CRASH_RECORD_VERSION        1u
#define S40_CRASH_SLOTS_PER_SECTOR      (S40_FLASH_SECTOR_SIZE / 128u)

typedef struct __attribute__((packed)) {
    uint32_t magic;             /* +0x00: S40_CRASH_MAGIC ("S40!") */
    uint16_t version;           /* +0x04: S40_CRASH_RECORD_VERSION (1) */
    uint16_t crc16;             /* +0x06: crc16_xmodem over bytes [0x08..0x7F] */
    uint32_t active_bank_base;  /* +0x08: 0x00001000 or 0x000FB000 */
    uint32_t uptime_ms;         /* +0x0C: milliseconds since boot */
    uint32_t regs[16];          /* +0x10..0x4F: R0..R15 */
    uint32_t reti;              /* +0x50: faulting PC (RETI) */
    uint32_t rets;              /* +0x54: leaf return address (RETS) */
    uint32_t psr;               /* +0x58: processor status / ICFG */
    char     last_log[36];      /* +0x5C..0x7F: recent log tail NUL-terminated */
} s40_crash_record_t;

_Static_assert(sizeof(s40_crash_record_t) == 128u,
               "s40_crash_record_t must be 128 bytes");

/* Custom USB Vendor HID 4-byte Escape Magic -> MaskROM USB DFU */
#define S40_USB_HID_DFU_ESCAPE_B0       0x53u /* 'S' */
#define S40_USB_HID_DFU_ESCAPE_B1       0x34u /* '4' */
#define S40_USB_HID_DFU_ESCAPE_B2       0x30u /* '0' */
#define S40_USB_HID_DFU_ESCAPE_B3       0xDFu

/* ==========================================================================
 * 3. Required Public Boot, BSP, Logging, Crash & Dual-Bank OTA Prototypes
 * ========================================================================== */
void s40_early_boot_check(void);
int s40_bsp_init(void);
void s40_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

int s40_crash_record_save(const uint32_t regs[16], uint32_t reti, uint32_t rets, uint32_t psr);
int s40_crash_read_last(uint8_t *out_buf, uint32_t max_len);
void s40_crash_clear(void);

int s40_ota_begin(uint32_t image_size,
                  uint32_t expected_crc16,
                  const uint8_t sha256[32],
                  const uint8_t ecdsa_sig[64]);
int s40_ota_write_chunk(uint32_t offset, const uint8_t *data, uint32_t len);
int s40_ota_finalize_and_arm_tentative(void);
int s40_ota_confirm_running_bank(void);
int s40_ota_force_rollback(void);
void s40_reboot_to_maskrom_dfu(void);

/* ==========================================================================
 * 4. Cipher, Checksum, Bank Introspection & USB Console Helpers
 * ========================================================================== */
uint16_t s40_crc16_xmodem(const uint8_t *data, size_t len);
uint16_t s40_crc16_xmodem_update(uint16_t crc, const uint8_t *data, size_t len);
void s40_jl_crypt(uint8_t *out, const uint8_t *in, size_t len, uint16_t key);
void s40_sha256_compute(const uint8_t *data, size_t len, uint8_t out_digest[32]);

uint32_t s40_ota_get_active_bank_base(void);
uint32_t s40_ota_get_passive_bank_base(void);
bool s40_ota_read_and_validate_h1000(uint32_t bank_base, s40_h1000_hdr_t *out_dec_hdr);
bool s40_ota_is_tentative_pending(void);
int s40_ota_early_boot_guard(void);
int s40_ota_check_tentative_timeout(uint32_t elapsed_boot_ms);
void s40_ota_set_public_key(const uint8_t pubkey_xy[64]);
void s40_ota_set_require_signature(bool require_sig);

/* USB-C Background CDC ACM Console & Custom HID Escape Handlers */
void s40_usb_console_init(void);
size_t s40_usb_console_read_log_ring(char *out_buf, size_t max_len);
size_t s40_log_peek_tail(char *out_buf, size_t max_len);
int s40_usb_console_handle_command(const char *cmd_line, char *resp_buf, size_t resp_max);
void s40_usb_console_rx_bytes(const uint8_t *data, size_t len);
int s40_usb_custom_hid_rx(const uint8_t *report, size_t len, uint8_t *tx_resp, size_t tx_max);
void s40_usb_console_poll(void);

/* Deterministic Main Loop Step (used by app_main and host tests) */
void s40_app_step_once(uint32_t now_ms);

/* ==========================================================================
 * 5. Host Simulation Hooks (S40_HOST_TEST 2 MB Simulated SPI NOR Flash)
 * ========================================================================== */
#ifdef S40_HOST_TEST
void s40_host_flash_reset(uint16_t initial_bank1_seq);
uint8_t *s40_host_flash_ptr(void);
int s40_host_flash_read(uint32_t addr, void *buf, uint32_t len);
int s40_host_flash_write_nor(uint32_t addr, const void *buf, uint32_t len);
int s40_host_flash_erase_4k(uint32_t addr);
void s40_host_simulate_uboot_reset_and_select_bank(void);
void s40_host_set_active_bank_base(uint32_t bank_base);
uint32_t s40_host_get_erase_count(uint32_t sector_addr);
uint32_t s40_host_get_boot_state_handover(void);
uint32_t s40_host_get_reset_count(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* S40_OTA_RESCUE_H */
