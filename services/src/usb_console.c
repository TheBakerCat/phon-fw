/*
 * Phon S40 Firmware — USB-C Ring Logger & Custom HID Rescue
 *
 * Implements 4 KB ring logger (phon_log), Custom HID 0x53 0x34 0x30 0xDF
 * MaskROM DFU escape + 0xC0/0xC1 crash dump readout, and non-blocking CDC RX poll.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/services/usb_console.h"
#include "phon/services/audio_router.h"
#include "phon/services/crash_store.h"
#include "phon/bsp/led_probe.h"
#include "phon/hal/flash.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"
#include "phon/hal/usb.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define PHON_LOG_RING_CAPACITY   4096u
#define PHON_CMD_LINE_MAX        128u
#define PHON_LOG_LINE_MAX        256u

static const char k_prompt[] = "phon> ";

static char     g_log_ring[PHON_LOG_RING_CAPACITY];
static uint32_t g_log_write_pos     = 0u;
static uint32_t g_log_read_pos      = 0u;
static uint32_t g_log_total_written = 0u;
static bool     g_log_at_sol        = true;
static char     g_rx_line[PHON_CMD_LINE_MAX];
static size_t   g_rx_line_len       = 0u;
static bool     g_usb_inited        = false;
static bool     g_console_open      = false;
static bool     g_prompt_visible    = false;
static bool     g_skip_lf           = false;

static size_t console_write(const char *data, size_t len)
{
    return phon_hal_usb_cdc_write((const uint8_t *)data, len);
}

static void console_prompt(void)
{
    if (!g_console_open) { return; }
    g_prompt_visible = console_write(k_prompt, sizeof(k_prompt) - 1u) == sizeof(k_prompt) - 1u;
    if (g_prompt_visible) { (void)console_write(g_rx_line, g_rx_line_len); }
}

static void log_ring_push_bytes(const char *data, size_t len)
{
    for (size_t i = 0u; i < len; i++) {
        g_log_ring[g_log_write_pos] = data[i];
        g_log_write_pos = (g_log_write_pos + 1u) % PHON_LOG_RING_CAPACITY;
        if (g_log_write_pos == g_log_read_pos) {
            g_log_read_pos = (g_log_read_pos + 1u) % PHON_LOG_RING_CAPACITY;
        }
        g_log_total_written++;
    }
}

void phon_log(const char *fmt, ...)
{
    static char s_fmt_line[PHON_LOG_LINE_MAX];
    if (fmt == NULL) { return; }
    phon_hal_proto_lock();
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(s_fmt_line, sizeof(s_fmt_line), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        phon_hal_proto_unlock();
        return;
    }

    size_t len = ((size_t)n >= sizeof(s_fmt_line)) ? (sizeof(s_fmt_line) - 1u) : (size_t)n;
    if (g_log_at_sol && s_fmt_line[0] != '\n' && s_fmt_line[0] != '\r') {
        const bool has_ts = (len >= 2u && s_fmt_line[0] == '[' &&
                             (s_fmt_line[1] == '+' || s_fmt_line[1] == '0'));
        if (!has_ts) {
            const uint32_t ms = phon_hal_uptime_ms();
            char ts_buf[16];
            const int ts_n = snprintf(ts_buf, sizeof(ts_buf), "[%05lu.%03lu] ",
                                      (unsigned long)(ms / 1000u), (unsigned long)(ms % 1000u));
            if (ts_n > 0 && (size_t)ts_n < sizeof(ts_buf)) {
                log_ring_push_bytes(ts_buf, (size_t)ts_n);
            }
        }
    }
    log_ring_push_bytes(s_fmt_line, len);
    g_log_at_sol = (s_fmt_line[len - 1u] == '\n');
    if (g_usb_inited) {
        static char s_terminal_line[PHON_LOG_LINE_MAX * 2u];
        size_t count = 0u;
        for (size_t i = 0u; i < len; i++) {
            if (s_fmt_line[i] == '\n' && (i == 0u || s_fmt_line[i - 1u] != '\r')) {
                s_terminal_line[count++] = '\r';
            }
            s_terminal_line[count++] = s_fmt_line[i];
        }
        if (g_prompt_visible) { console_write("\r\x1b[2K", 5u); }
        console_write(s_terminal_line, count);
        if (g_prompt_visible) {
            if (s_fmt_line[len - 1u] != '\n') { console_write("\r\n", 2u); }
            console_prompt();
        }
    }
    phon_hal_proto_unlock();
}

size_t phon_usb_console_read_log_ring(char *out_buf, size_t max_len)
{
    if (out_buf == NULL || max_len == 0u) { return 0u; }
    size_t count = 0u;
    phon_hal_proto_lock();
    while (count + 1u < max_len && g_log_read_pos != g_log_write_pos) {
        out_buf[count++] = g_log_ring[g_log_read_pos];
        g_log_read_pos = (g_log_read_pos + 1u) % PHON_LOG_RING_CAPACITY;
    }
    phon_hal_proto_unlock();
    out_buf[count] = '\0';
    return count;
}

uint32_t phon_log_read_snapshot(uint32_t offset, char *out_buf, uint32_t max_len, uint32_t *out_total_bytes)
{
    phon_hal_proto_lock();
    const uint32_t avail = (g_log_total_written < (PHON_LOG_RING_CAPACITY - 1u))
                               ? g_log_total_written
                               : (uint32_t)(PHON_LOG_RING_CAPACITY - 1u);
    if (out_total_bytes != NULL) {
        *out_total_bytes = avail;
    }
    if (out_buf == NULL || max_len == 0u || offset >= avail) {
        phon_hal_proto_unlock();
        return 0u;
    }
    const uint32_t remain = avail - offset;
    const uint32_t take = (remain < max_len) ? remain : max_len;
    const uint32_t start = (g_log_write_pos + PHON_LOG_RING_CAPACITY - avail + offset) %
                           PHON_LOG_RING_CAPACITY;
    for (uint32_t i = 0u; i < take; i++) {
        out_buf[i] = g_log_ring[(start + i) % PHON_LOG_RING_CAPACITY];
    }
    phon_hal_proto_unlock();
    return take;
}

size_t phon_log_peek_tail(char *out_buf, size_t max_len)
{
    if (out_buf == NULL || max_len == 0u) { return 0u; }
    if (max_len == 1u) { out_buf[0] = '\0'; return 0u; }
    size_t avail = (g_log_total_written < (PHON_LOG_RING_CAPACITY - 1u))
                       ? (size_t)g_log_total_written
                       : (size_t)(PHON_LOG_RING_CAPACITY - 1u);
    size_t take = (avail < (max_len - 1u)) ? avail : (max_len - 1u);
    uint32_t start = (g_log_write_pos + PHON_LOG_RING_CAPACITY - (uint32_t)take) %
                     PHON_LOG_RING_CAPACITY;
    for (size_t i = 0u; i < take; i++) {
        out_buf[i] = g_log_ring[(start + (uint32_t)i) % PHON_LOG_RING_CAPACITY];
    }
    out_buf[take] = '\0';
    return take;
}

void phon_usb_console_rx_bytes(const uint8_t *data, size_t len)
{
    static char s_cli_resp[768];
    for (size_t i = 0u; data != NULL && i < len; i++) {
        char ch = (char)data[i];
        if (ch == '\n' && g_skip_lf) { g_skip_lf = false; continue; }
        g_skip_lf = ch == '\r';
        if (ch == '\r' || ch == '\n') {
            if (g_console_open) { console_write("\r\n", 2u); }
            g_prompt_visible = false;
            if (g_rx_line_len > 0u) {
                g_rx_line[g_rx_line_len] = '\0';
                g_rx_line_len = 0u;
                (void)phon_usb_console_handle_command(g_rx_line, s_cli_resp, sizeof(s_cli_resp));
                for (char *line = s_cli_resp; *line != '\0'; ) {
                    char *end = strchr(line, '\n');
                    if (end == NULL) {
                        phon_log("%s", line);
                        break;
                    }
                    /* Pass a terminated string to the target formatter. */
                    ++end;
                    const char saved = *end;
                    *end = '\0';
                    phon_log("%s", line);
                    *end = saved;
                    line = end;
                }
            }
            console_prompt();
        } else if (ch == '\b' || ch == '\x7f') {
            if (g_rx_line_len > 0u) {
                g_rx_line_len--;
                if (g_console_open) { console_write("\b \b", 3u); }
            }
        } else if (ch >= ' ' && ch <= '~' && g_rx_line_len + 1u < sizeof(g_rx_line)) {
            g_rx_line[g_rx_line_len++] = ch;
            if (g_console_open) { console_write(&ch, 1u); }
        }
    }
}

int phon_usb_custom_hid_rx(const uint8_t *report, size_t len, uint8_t *tx_resp, size_t tx_max)
{
    static phon_crash_record_t s_hid_rec;
    if (tx_resp != NULL && tx_max > 0u) { memset(tx_resp, 0, tx_max); }
    if (report == NULL || len < 4u) { return PHON_ERR_ARG; }

    size_t base = (report[0] != PHON_USB_HID_DFU_ESCAPE_B0 && len >= 5u &&
                   report[1] == PHON_USB_HID_DFU_ESCAPE_B0) ? 1u : 0u;
    if (report[base] != PHON_USB_HID_DFU_ESCAPE_B0 ||
        report[base + 1u] != PHON_USB_HID_DFU_ESCAPE_B1 ||
        report[base + 2u] != PHON_USB_HID_DFU_ESCAPE_B2) {
        return PHON_ERR_ARG;
    }

    uint8_t sub = report[base + 3u];
    if (sub == PHON_USB_HID_DFU_ESCAPE_B3) {
        phon_log("[USB-HID] DFU escape 53 34 30 DF\n");
        (void)phon_cues_play(PHON_CUE_DFU_OR_OTA, true);
        phon_hal_pm_reboot_maskrom_dfu();
        return PHON_OK;
    }
    if (sub == 0xC0u && tx_resp != NULL && tx_max >= 64u) {
        uint8_t slice = (len >= base + 5u) ? (report[base + 4u] & 1u) : 0u;
        int got = phon_crash_read_last((uint8_t *)&s_hid_rec, (uint32_t)sizeof(s_hid_rec));
        tx_resp[0] = 'S'; tx_resp[1] = '4'; tx_resp[2] = (got > 0) ? 1u : 0u; tx_resp[3] = slice;
        if (got > 0) {
            size_t off = (size_t)slice * 60u;
            size_t n = (off + 60u <= sizeof(s_hid_rec)) ? 60u : (sizeof(s_hid_rec) - off);
            memcpy(&tx_resp[4], ((const uint8_t *)&s_hid_rec) + off, n);
        }
        return PHON_OK;
    }
    if (sub == 0xC1u) { phon_crash_clear(); return PHON_OK; }
    return PHON_ERR_ARG;
}

static void on_hal_hid_rx(const uint8_t *data, size_t len)
{
    uint8_t resp[64];
    if (phon_usb_custom_hid_rx(data, len, resp, sizeof(resp)) == PHON_OK && resp[0] != 0u) {
        (void)phon_hal_usb_hid_send(resp, sizeof(resp));
    }
}

int phon_usb_console_init(void)
{
    g_log_write_pos = 0u; g_log_read_pos = 0u; g_log_total_written = 0u; g_log_at_sol = true; g_rx_line_len = 0u;
    g_console_open = false; g_prompt_visible = false; g_skip_lf = false;
    phon_usb_console_status_cancel();
    phon_led_probe_reset();
    int rc = phon_hal_usb_init(on_hal_hid_rx);
    g_usb_inited = (rc == 0);
    return rc;
}

void phon_usb_console_poll(bool vbus_present)
{
    phon_hal_usb_poll_vbus(vbus_present);
    const bool open = g_usb_inited && phon_hal_usb_cdc_is_open();
    if (open != g_console_open) {
        g_console_open = open;
        g_prompt_visible = false;
        g_rx_line_len = 0u;
        g_skip_lf = false;
        if (!open) { phon_usb_console_status_cancel(); }
    }
    if (open && !g_prompt_visible) { console_prompt(); }
    uint8_t rx[64];
    size_t got = phon_hal_usb_cdc_read(rx, sizeof(rx));
    if (got > 0u) { phon_usb_console_rx_bytes(rx, got); }
    if (open) { phon_usb_console_status_poll(); }
}
