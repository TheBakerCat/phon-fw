/*
 * Haylou S40 Clean-Slate Open Firmware — Interactive USB-C CDC CLI Commands
 *
 * Implements CDC CLI parser supporting:
 *   help, status, dfu, rollback, crash, crash clear, dump_maskrom,
 *   led_probe [pin], and tone <1..16|all>.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/services/usb_console.h"
#include "s40/services/audio_router.h"
#include "s40/services/crash_store.h"
#include "s40/services/ota_dualbank.h"
#include "s40/bsp/board_pins.h"
#include "s40/bsp/led_probe.h"
#include "s40/hal/flash.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool cmd_eq(const char *cmd, size_t len, const char *lit)
{
    size_t n = strlen(lit);
    return (len == n) && (strncmp(cmd, lit, n) == 0);
}

int s40_usb_console_handle_command(const char *cmd_line, char *resp_buf, size_t resp_max)
{
    static s40_crash_record_t s_cli_crash;
    if (cmd_line == NULL || resp_buf == NULL || resp_max == 0u) {
        return S40_ERR_ARG;
    }
    resp_buf[0] = '\0';

    while (*cmd_line != '\0' && isspace((unsigned char)*cmd_line)) { cmd_line++; }
    size_t len = strlen(cmd_line);
    while (len > 0u && isspace((unsigned char)cmd_line[len - 1u])) { len--; }
    if (len == 0u) { return S40_OK; }

    char buf[128];
    size_t clen = (len < sizeof(buf) - 1u) ? len : (sizeof(buf) - 1u);
    memcpy(buf, cmd_line, clen);
    buf[clen] = '\0';

    if (cmd_eq(buf, clen, "help")) {
        (void)snprintf(resp_buf, resp_max,
            "S40 USB-C CLI: help | status | dfu | rollback | crash | crash clear | "
            "dump_maskrom | led_probe [pin] | tone <1..16|all>\n");
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "status")) {
        uint32_t base = s40_ota_get_active_bank_base();
        s40_h1000_hdr_t hdr;
        memset(&hdr, 0, sizeof(hdr));
        bool valid = s40_ota_read_and_validate_h1000(base, &hdr);
        (void)snprintf(resp_buf, resp_max,
            "SOC=%s BANK=%u (0x%06x) VALID=%u SEQ=%u TENTATIVE=%u UPTIME_MS=%u\n",
            S40_SOC_PART_NUMBER, (base == S40_FLASH_BANK2_BASE) ? 2u : 1u,
            (unsigned)base, (unsigned)valid, (unsigned)hdr.seq,
            (unsigned)s40_tentative_is_pending(), (unsigned)s40_hal_uptime_ms());
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "dfu")) {
        (void)snprintf(resp_buf, resp_max, "Entering MaskROM USB DFU...\n");
        s40_log("%s", resp_buf);
        (void)s40_cues_play(S40_CUE_DFU_OR_OTA, true);
        s40_hal_pm_reboot_maskrom_dfu();
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "rollback")) {
        int rc = s40_ota_force_rollback();
        (void)snprintf(resp_buf, resp_max, "Rollback result=%d\n", rc);
        return rc;
    }
    if (cmd_eq(buf, clen, "crash clear")) {
        s40_crash_clear();
        (void)snprintf(resp_buf, resp_max, "Crash sector 0x1f4000 cleared.\n");
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "crash")) {
        if (s40_crash_read_last((uint8_t *)&s_cli_crash, (uint32_t)sizeof(s_cli_crash)) <= 0) {
            (void)snprintf(resp_buf, resp_max, "CRASH: none recorded in 0x1f4000\n");
        } else {
            (void)snprintf(resp_buf, resp_max,
                "CRASH @0x1f4000: bank=0x%06x up=%ums RETI=0x%08x RETS=0x%08x PSR=0x%08x LOG=\"%s\"\n",
                (unsigned)s_cli_crash.active_bank_base, (unsigned)s_cli_crash.uptime_ms,
                (unsigned)s_cli_crash.reti, (unsigned)s_cli_crash.rets,
                (unsigned)s_cli_crash.psr, s_cli_crash.last_log);
        }
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "dump_maskrom")) {
        size_t rom_sz = 0u;
        const uint8_t *rom = s40_hal_maskrom_ptr(&rom_sz);
        uint16_t crc = (rom != NULL && rom_sz > 0u) ? s40_crc16_xmodem(rom, rom_sz) : 0u;
        (void)snprintf(resp_buf, resp_max, "MASKROM size=%u CRC16=0x%04x\n",
                       (unsigned)rom_sz, (unsigned)crc);
        return S40_OK;
    }
    if (strncmp(buf, "led_probe", 9u) == 0 && (buf[9] == '\0' || isspace((unsigned char)buf[9]))) {
        const char *arg = &buf[9];
        while (*arg != '\0' && isspace((unsigned char)*arg)) { arg++; }
        int pin_req = -1;
        if (*arg != '\0') {
            char *endp = NULL;
            long val = strtol(arg, &endp, 0);
            if (endp == arg || *endp != '\0' || val < 0 || val > 255) {
                (void)snprintf(resp_buf, resp_max, "ERR: invalid led_probe pin\n");
                return S40_ERR_ARG;
            }
            pin_req = (int)val;
        }
        int prc = s40_led_probe_step(pin_req, resp_buf, resp_max);
        return (prc >= 0) ? S40_OK : prc;
    }
    if (strncmp(buf, "tone", 4u) == 0 && isspace((unsigned char)buf[4])) {
        const char *arg = &buf[4];
        while (*arg != '\0' && isspace((unsigned char)*arg)) { arg++; }
        if (strcmp(arg, "all") == 0) {
            for (unsigned id = 1u; id <= S40_CUE_COUNT; id++) {
                (void)s40_cues_play((s40_cue_id_t)id, true);
            }
            (void)snprintf(resp_buf, resp_max, "TONE: played all %u cues\n", (unsigned)S40_CUE_COUNT);
            return S40_OK;
        }
        char *endp = NULL;
        long id = strtol(arg, &endp, 10);
        if (endp == arg || *endp != '\0' || id < 1 || id > (long)S40_CUE_COUNT) {
            (void)snprintf(resp_buf, resp_max, "ERR: usage tone <1..16|all>\n");
            return S40_ERR_ARG;
        }
        int trc = s40_cues_play((s40_cue_id_t)id, true);
        (void)snprintf(resp_buf, resp_max, "TONE %ld (%s, %u ms) rc=%d\n",
                       id, s40_cue_synth_name((s40_cue_id_t)id),
                       (unsigned)s40_cue_synth_duration_ms((s40_cue_id_t)id), trc);
        return trc;
    }

    (void)snprintf(resp_buf, resp_max, "ERR: unknown command '%s' (try 'help')\n", buf);
    return S40_ERR_ARG;
}
