/*
 * Haylou S40 Background USB-C Composite Developer Console (CDC ACM EP1)
 * and Custom Vendor HID (EP4, 0xFF02) MaskROM DFU Escape Hatch.
 *
 * Commands supported over CDC ACM:
 *   help, status, dfu, rollback, crash, crash clear, dump_maskrom
 *
 * Vendor HID Escape Magic:
 *   0x53 0x34 0x30 0xDF ("S40\xDF") -> immediate MaskROM USB DFU handover
 */

#include "s40/s40_ota_rescue.h"
#include "s40/s40_config.h"

#include <ctype.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
extern uint32_t cdc_read_data(uint32_t usb_id, uint8_t *buf, uint32_t len, uint32_t num)
    __attribute__((weak));
extern uint32_t cdc_write_data(uint32_t usb_id, uint8_t *buf, uint32_t len, uint32_t num)
    __attribute__((weak));
extern void custom_hid_set_rx_hook(void *priv, void (*rx_hook)(void *priv, uint8_t *buf, uint32_t len))
    __attribute__((weak));
extern uint32_t custom_hid_tx_data(uint32_t usb_id, const uint8_t *buffer, uint32_t len)
    __attribute__((weak));
#endif

#define S40_LOG_RING_CAPACITY   2048u
#define S40_CMD_LINE_MAX        128u

static char     g_log_ring[S40_LOG_RING_CAPACITY];
static uint32_t g_log_write_pos = 0u;
static uint32_t g_log_read_pos  = 0u;
static uint32_t g_log_total_written = 0u;

static char     g_rx_line[S40_CMD_LINE_MAX];
static size_t   g_rx_line_len = 0u;

/* ==========================================================================
 * 1. Lockless / Non-Blocking Log Ring Buffer & s40_log()
 * ========================================================================== */

static void s40_log_ring_push_bytes(const char *src, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        g_log_ring[g_log_write_pos] = src[i];
        g_log_write_pos = (g_log_write_pos + 1u) % S40_LOG_RING_CAPACITY;
        if (g_log_write_pos == g_log_read_pos) {
            g_log_read_pos = (g_log_read_pos + 1u) % S40_LOG_RING_CAPACITY;
        }
        g_log_total_written++;
    }
}

void s40_log(const char *fmt, ...)
{
    if (fmt == NULL) {
        return;
    }
    char line[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);

    if (n <= 0) {
        return;
    }
    size_t len = ((size_t)n >= sizeof(line)) ? (sizeof(line) - 1u) : (size_t)n;
    s40_log_ring_push_bytes(line, len);

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    if (cdc_write_data != NULL) {
        (void)cdc_write_data(0u, (uint8_t *)line, (uint32_t)len, 0u);
    }
#endif
}

size_t s40_usb_console_read_log_ring(char *out_buf, size_t max_len)
{
    if (out_buf == NULL || max_len == 0u) {
        return 0u;
    }
    size_t count = 0u;
    while (count + 1u < max_len && g_log_read_pos != g_log_write_pos) {
        out_buf[count++] = g_log_ring[g_log_read_pos];
        g_log_read_pos = (g_log_read_pos + 1u) % S40_LOG_RING_CAPACITY;
    }
    out_buf[count] = '\0';
    return count;
}

size_t s40_log_peek_tail(char *out_buf, size_t max_len)
{
    if (out_buf == NULL || max_len == 0u) {
        return 0u;
    }
    if (max_len == 1u) {
        out_buf[0] = '\0';
        return 0u;
    }

    size_t avail = (g_log_total_written < (S40_LOG_RING_CAPACITY - 1u))
                       ? (size_t)g_log_total_written
                       : (size_t)(S40_LOG_RING_CAPACITY - 1u);
    size_t take = (avail < (max_len - 1u)) ? avail : (max_len - 1u);
    uint32_t start = (g_log_write_pos + S40_LOG_RING_CAPACITY - (uint32_t)take) %
                     S40_LOG_RING_CAPACITY;
    for (size_t i = 0; i < take; i++) {
        out_buf[i] = g_log_ring[(start + (uint32_t)i) % S40_LOG_RING_CAPACITY];
    }
    out_buf[take] = '\0';
    return take;
}

/* ==========================================================================
 * 2. CDC ACM Command Parser (help, status, dfu, rollback, crash, dump_maskrom)
 * ========================================================================== */

static const char *s40_trim_ws(const char *s, size_t *out_len)
{
    while (*s != '\0' && isspace((unsigned char)*s)) {
        s++;
    }
    size_t len = strlen(s);
    while (len > 0u && isspace((unsigned char)s[len - 1u])) {
        len--;
    }
    *out_len = len;
    return s;
}

static bool s40_cmd_eq(const char *cmd, size_t cmd_len, const char *lit)
{
    size_t lit_len = strlen(lit);
    return (cmd_len == lit_len) && (strncmp(cmd, lit, lit_len) == 0);
}

int s40_usb_console_handle_command(const char *cmd_line, char *resp_buf, size_t resp_max)
{
    if (cmd_line == NULL || resp_buf == NULL || resp_max == 0u) {
        return S40_ERR_INVALID_ARG;
    }
    resp_buf[0] = '\0';

    size_t len = 0u;
    const char *cmd = s40_trim_ws(cmd_line, &len);
    if (len == 0u) {
        return S40_OK;
    }

    if (s40_cmd_eq(cmd, len, "help")) {
        (void)snprintf(resp_buf, resp_max,
                       "S40 USB-C Console Commands:\n"
                       "  help         - Show this command list\n"
                       "  status       - Show active bank, seq, tentative state & uptime\n"
                       "  dfu          - Reboot into MaskROM USB ISP DFU (0x000fff78=2)\n"
                       "  rollback     - XIP-safe 0x00*32 rollback to previous bank\n"
                       "  crash        - Read last persistent crash dump (@0x1f4000)\n"
                       "  crash clear  - Erase crash diagnostics sector (@0x1f4000)\n"
                       "  dump_maskrom - Dump MaskROM stub table summary (@0x000f0000)\n");
        return S40_OK;
    }

    if (s40_cmd_eq(cmd, len, "status")) {
        uint32_t active_base = s40_ota_get_active_bank_base();
        unsigned bank_num = (active_base == S40_FLASH_BANK2_BASE) ? 2u : 1u;
        s40_h1000_hdr_t hdr;
        memset(&hdr, 0, sizeof(hdr));
        bool valid = s40_ota_read_and_validate_h1000(active_base, &hdr);
        bool tentative = s40_ota_is_tentative_pending();

        (void)snprintf(resp_buf, resp_max,
                       "SOC=%s (%s) FW=%u.%u.%u BANK=%u (0x%06x) VALID=%u SEQ=%u "
                       "TENTATIVE=%u UPTIME_MS=%u\n",
                       S40_SOC_PART_NUMBER,
                       S40_CPU_CODENAME,
                       (unsigned)S40_FW_VERSION_MAJOR,
                       (unsigned)S40_FW_VERSION_MINOR,
                       (unsigned)S40_FW_VERSION_PATCH,
                       bank_num,
                       (unsigned)active_base,
                       (unsigned)valid,
                       (unsigned)hdr.seq,
                       (unsigned)tentative,
                       (unsigned)s40_board_uptime_ms());
        return S40_OK;
    }

    if (s40_cmd_eq(cmd, len, "dfu")) {
        (void)snprintf(resp_buf, resp_max, "Entering MaskROM USB DFU...\n");
        s40_log("%s", resp_buf);
        s40_reboot_to_maskrom_dfu();
        return S40_OK;
    }

    if (s40_cmd_eq(cmd, len, "rollback")) {
        int rc = s40_ota_force_rollback();
        (void)snprintf(resp_buf, resp_max, "Rollback result=%d\n", rc);
        return rc;
    }

    if (s40_cmd_eq(cmd, len, "crash clear")) {
        s40_crash_clear();
        (void)snprintf(resp_buf, resp_max, "Crash sector 0x1f4000 cleared.\n");
        return S40_OK;
    }

    if (s40_cmd_eq(cmd, len, "crash")) {
        s40_crash_record_t rec;
        int got = s40_crash_read_last((uint8_t *)&rec, (uint32_t)sizeof(rec));
        if (got <= 0) {
            (void)snprintf(resp_buf, resp_max, "CRASH: none recorded in 0x1f4000\n");
            return S40_OK;
        }
        (void)snprintf(resp_buf, resp_max,
                       "CRASH @0x1f4000: bank=0x%06x up=%ums RETI=0x%08x RETS=0x%08x "
                       "PSR=0x%08x R0=0x%08x R1=0x%08x SP=0x%08x LOG=\"%s\"\n",
                       (unsigned)rec.active_bank_base,
                       (unsigned)rec.uptime_ms,
                       (unsigned)rec.reti,
                       (unsigned)rec.rets,
                       (unsigned)rec.psr,
                       (unsigned)rec.regs[0],
                       (unsigned)rec.regs[1],
                       (unsigned)rec.regs[15],
                       rec.last_log);
        return S40_OK;
    }

    if (s40_cmd_eq(cmd, len, "dump_maskrom")) {
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
        const uint8_t *rom = (const uint8_t *)(uintptr_t)S40_MASKROM_BASE;
        uint16_t rom_crc = s40_crc16_xmodem(rom, S40_MASKROM_SIZE);
        const uint8_t *stubs = (const uint8_t *)(uintptr_t)0x000FFF68u;
        (void)snprintf(resp_buf, resp_max,
                       "MASKROM 0x%08x..0x%08x (%u B) CRC16=0x%04x "
                       "stubs[fff68..fff7b]=%02x%02x%02x%02x_%02x%02x%02x%02x_"
                       "dfu@0x%08x\n",
                       (unsigned)S40_MASKROM_BASE,
                       (unsigned)(S40_MASKROM_BASE + S40_MASKROM_SIZE - 1u),
                       (unsigned)S40_MASKROM_SIZE,
                       (unsigned)rom_crc,
                       stubs[0], stubs[1], stubs[2], stubs[3],
                       stubs[4], stubs[5], stubs[6], stubs[7],
                       (unsigned)S40_MASKROM_SET_BOOT_STATE_ADDR);
#else
        (void)snprintf(resp_buf, resp_max,
                       "MASKROM 0x%08x..0x%08x (%u B) host-sim "
                       "crc16_fn=0x%08x crypt_fn=0x%08x boot_state_fn=0x%08x\n",
                       (unsigned)S40_MASKROM_BASE,
                       (unsigned)(S40_MASKROM_BASE + S40_MASKROM_SIZE - 1u),
                       (unsigned)S40_MASKROM_SIZE,
                       (unsigned)S40_MASKROM_CHIP_CRC16_ADDR,
                       (unsigned)S40_MASKROM_CRC_DECODE_ADDR,
                       (unsigned)S40_MASKROM_SET_BOOT_STATE_ADDR);
#endif
        return S40_OK;
    }

    (void)snprintf(resp_buf, resp_max, "ERR: unknown command '%.*s' (try 'help')\n",
                   (int)len, cmd);
    return S40_ERR_INVALID_ARG;
}

void s40_usb_console_rx_bytes(const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0u) {
        return;
    }
    for (size_t i = 0; i < len; i++) {
        char ch = (char)data[i];
        if (ch == '\r' || ch == '\n') {
            if (g_rx_line_len > 0u) {
                g_rx_line[g_rx_line_len] = '\0';
                char resp[384];
                (void)s40_usb_console_handle_command(g_rx_line, resp, sizeof(resp));
                if (resp[0] != '\0') {
                    s40_log("%s", resp);
                }
                g_rx_line_len = 0u;
            }
        } else if (g_rx_line_len + 1u < sizeof(g_rx_line)) {
            g_rx_line[g_rx_line_len++] = ch;
        }
    }
}

/* ==========================================================================
 * 3. Custom Vendor HID Escape Handler (0x53 0x34 0x30 0xDF -> MaskROM DFU)
 * ========================================================================== */

int s40_usb_custom_hid_rx(const uint8_t *report, size_t len, uint8_t *tx_resp, size_t tx_max)
{
    if (tx_resp != NULL && tx_max > 0u) {
        memset(tx_resp, 0, tx_max);
    }
    if (report == NULL || len < 4u) {
        return S40_ERR_INVALID_ARG;
    }

    /* Support both unnumbered (offset 0) and Report-ID-prefixed (offset 1) frames */
    size_t base = 0u;
    if (report[0] != S40_USB_HID_DFU_ESCAPE_B0 && len >= 5u &&
        report[1] == S40_USB_HID_DFU_ESCAPE_B0) {
        base = 1u;
    }

    /* Check "S40" vendor prefix (0x53 0x34 0x30) */
    if (report[base + 0u] != S40_USB_HID_DFU_ESCAPE_B0 ||
        report[base + 1u] != S40_USB_HID_DFU_ESCAPE_B1 ||
        report[base + 2u] != S40_USB_HID_DFU_ESCAPE_B2) {
        return S40_ERR_INVALID_ARG;
    }

    uint8_t subcmd = report[base + 3u];
    if (subcmd == S40_USB_HID_DFU_ESCAPE_B3) {
        /* 0x53 0x34 0x30 0xDF -> Jump immediately to MaskROM USB DFU! */
        s40_log("[USB-HID] Vendor DFU escape 53 34 30 DF received\n");
        s40_reboot_to_maskrom_dfu();
        return S40_OK;
    }

    if (subcmd == 0xC0u && tx_resp != NULL && tx_max >= 64u) {
        /* Read 64-byte half (offset_idx = report[base+4] & 1) of last crash record */
        uint8_t slice_idx = (len >= (base + 5u)) ? (report[base + 4u] & 1u) : 0u;
        s40_crash_record_t rec;
        int got = s40_crash_read_last((uint8_t *)&rec, (uint32_t)sizeof(rec));
        tx_resp[0] = 'S';
        tx_resp[1] = '4';
        tx_resp[2] = (got > 0) ? 1u : 0u;
        tx_resp[3] = slice_idx;
        if (got > 0 && tx_max >= 64u) {
            const uint8_t *raw = (const uint8_t *)&rec;
            size_t copy_n = ((tx_max - 4u) < 60u) ? (tx_max - 4u) : 60u;
            size_t off = (size_t)slice_idx * 60u;
            if (off + copy_n > sizeof(rec)) {
                copy_n = sizeof(rec) - off;
            }
            memcpy(&tx_resp[4], &raw[off], copy_n);
        }
        return S40_OK;
    }

    if (subcmd == 0xC1u) {
        s40_crash_clear();
        return S40_OK;
    }

    return S40_ERR_INVALID_ARG;
}

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
static void s40_br50_custom_hid_hook(void *priv, uint8_t *buf, uint32_t len)
{
    (void)priv;
    uint8_t resp[64];
    if (s40_usb_custom_hid_rx(buf, len, resp, sizeof(resp)) == S40_OK) {
        if (resp[0] != 0u && custom_hid_tx_data != NULL) {
            (void)custom_hid_tx_data(0u, resp, sizeof(resp));
        }
    }
}
#endif

void s40_usb_console_init(void)
{
    g_log_write_pos = 0u;
    g_log_read_pos  = 0u;
    g_log_total_written = 0u;
    g_rx_line_len   = 0u;

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    if (custom_hid_set_rx_hook != NULL) {
        custom_hid_set_rx_hook(NULL, s40_br50_custom_hid_hook);
    }
#endif
}

void s40_usb_console_poll(void)
{
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    if (cdc_read_data != NULL) {
        uint8_t rx_buf[64];
        uint32_t got = cdc_read_data(0u, rx_buf, sizeof(rx_buf), 0u);
        if (got > 0u) {
            s40_usb_console_rx_bytes(rx_buf, got);
        }
    }
#endif
}
