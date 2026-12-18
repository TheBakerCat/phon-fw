/*
 * Phon S40 Modular DOOM Application Orchestrator
 *
 * Proves Phon OS modularity by running authentic id Tech 1 DOOM purely on top
 * of phon_hal + phon_bsp + phon_drivers with Bluetooth, codecs, jlstream, and
 * ANC cleanly disabled at CMake link time.
 *
 * Dual-Core 192 MHz Split on JL7083F6 (BR50):
 *   - Core 0 (doom_main) : id Tech 1 engine, BSP renderer, physics, IMU/buttons
 *   - Core 1 (doom_audio): 22050 Hz stereo OPL2/FM MUS + 8-ch ADPCM SFX -> DAC
 *   - Core 1 (doom_av)   : TrueColor ANSI / PHDV USB CDC serial video streamer
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "phon/board/descriptor.h"
#include "phon/bsp/adkey.h"
#include "phon/bsp/board.h"
#include "phon/drivers/icm42607p.h"
#include "phon/hal/audio_hw.h"
#include "phon/hal/flash.h"
#include "phon/hal/flash_layout.h"
#include "phon/hal/led.h"
#include "phon/hal/os.h"
#include "phon/hal/pm.h"
#include "phon/hal/usb.h"
#include "phon/services/ota_dualbank.h"
#include "phon_doom_platform.h"

static bool g_imu_ready = false;
static bool g_dac_ready = false;
static bool g_bank_confirmed = false;

static void doom_core0_engine_task(void *priv)
{
    (void)priv;
    phon_doom_engine_run();
}

static void doom_core1_video_task(void *priv)
{
    (void)priv;
    for (;;) {
        phon_doom_video_core1_step();
    }
}

static void doom_core1_audio_task(void *priv)
{
    (void)priv;
    for (;;) {
        phon_doom_audio_core1_step();
    }
}

void phon_log(const char *fmt, ...)
{
    (void)fmt;
}

size_t phon_log_peek_tail(char *dst, size_t max_len)
{
    if (dst != NULL && max_len > 0u) {
        dst[0] = '\0';
    }
    return 0u;
}

uint32_t phon_ota_get_active_bank_base(void)
{
    const uint32_t base = phon_hal_flash_active_bank_base();
    return (base >= PHON_FLASH_BANK2_BASE) ? PHON_FLASH_BANK2_BASE : PHON_FLASH_BANK1_BASE;
}

uint8_t phon_doom_get_active_bank_num(void)
{
    return (phon_ota_get_active_bank_base() >= PHON_FLASH_BANK2_BASE) ? 2u : 1u;
}

uint32_t phon_ota_get_passive_bank_base(void)
{
    return (phon_ota_get_active_bank_base() == PHON_FLASH_BANK1_BASE)
               ? PHON_FLASH_BANK2_BASE
               : PHON_FLASH_BANK1_BASE;
}

bool phon_ota_validate_rollback_bank(uint32_t bank_base)
{
    (void)bank_base;
    return true;
}

int phon_ota_reserve_rollback(void)
{
    return 0;
}

void phon_ota_release_bank(void)
{
}

static bool bank_header_looks_present(const uint8_t hdr[32])
{
    bool all_zero = true;
    bool all_ff = true;
    for (size_t i = 0u; i < 32u; ++i) {
        if (hdr[i] != 0x00u) { all_zero = false; }
        if (hdr[i] != 0xFFu) { all_ff = false; }
    }
    return !all_zero && !all_ff;
}

static void doom_cdc_status_line(const char *msg)
{
    if (msg != NULL && phon_hal_usb_cdc_is_open()) {
        (void)phon_hal_usb_cdc_write((const uint8_t *)msg, strlen(msg));
    }
}

static void phon_doom_rollback_to_bt_bank(void)
{
    const uint32_t active_base  = phon_ota_get_active_bank_base();
    const uint32_t passive_base = phon_ota_get_passive_bank_base();
    const unsigned active_num   = (active_base >= PHON_FLASH_BANK2_BASE) ? 2u : 1u;
    const unsigned passive_num  = (active_num == 1u) ? 2u : 1u;

    uint8_t passive_hdr[32];
    if (phon_hal_flash_read(passive_base, passive_hdr, sizeof(passive_hdr)) != 0 ||
        !bank_header_looks_present(passive_hdr)) {
        char msg[112];
        (void)snprintf(msg, sizeof(msg),
            "\r\n[DOOM] Rollback refused: Bank %u (0x%06x) is empty! Press Shift+U for USB DFU.\r\n",
            passive_num, (unsigned)passive_base);
        doom_cdc_status_line(msg);
        phon_doom_input_clear_rollback();
        return;
    }

    phon_hal_led_all_off();
    phon_hal_audio_set_volume_pct(0u);

    /* Invalidate this DOOM bank's 32-byte h1000 header and verify NOR readback is all 0x00 */
    const uint8_t zeros[32] = { 0u };
    uint8_t verify_hdr[32];
    int zero_rc = -1;
    bool verified = false;
    for (unsigned attempt = 0u; attempt < 5u; ++attempt) {
        zero_rc = phon_hal_flash_zero_xip_safe_32b(active_base);
        if (zero_rc == 0 &&
            phon_hal_flash_read(active_base, verify_hdr, sizeof(verify_hdr)) == 0 &&
            memcmp(verify_hdr, zeros, sizeof(zeros)) == 0) {
            verified = true;
            break;
        }
        phon_hal_os_sleep_ms(20u);
    }

    char msg[128];
    (void)snprintf(msg, sizeof(msg),
        "\r\n[DOOM] Rollback B%u (0x%06x) rc=%d verified=%u -> rebooting to B%u (hdr=%02x%02x%02x%02x)\r\n",
        active_num, (unsigned)active_base, zero_rc, verified ? 1u : 0u, passive_num,
        (unsigned)passive_hdr[0], (unsigned)passive_hdr[1],
        (unsigned)passive_hdr[2], (unsigned)passive_hdr[3]);
    doom_cdc_status_line(msg);
    phon_hal_os_sleep_ms(50u);
    phon_hal_pm_reboot_system();
}

void phon_early_boot(void)
{
    phon_hal_ota_job_init();
    const uint32_t keys = phon_bsp_early_rescue_check();
    if (keys == PHON_CHORD_ANC_PLUS_VOLDOWN) {
        (void)phon_ota_force_rollback();
    }
    (void)phon_tentative_early_boot_guard();
}

int phon_app_init(void)
{
    const int bsp_rc = phon_bsp_init();
    if (bsp_rc != 0) {
        return bsp_rc;
    }
    g_bank_confirmed = false;

    /* Immediately pulse bright white LED so boot progress is visually unmistakable */
    phon_hal_led_set_raw(false, true);
    (void)phon_hal_pm_set_sys_clk_mhz(192u);
    phon_adkey_reset();

    /* Bring up USB-C CDC before heavy audio/engine init so host serial stays alive */
    (void)phon_hal_usb_init(NULL);
    phon_hal_usb_poll_vbus(phon_hal_pm_is_vbus_present());

    g_dac_ready = (phon_hal_audio_init_diff_dac() == 0);
    g_imu_ready = (phon_icm_init() == 0);
    if (g_imu_ready) {
        (void)phon_icm_set_fifo_rate(false); /* 100 Hz 6-axis FIFO */
    }

    phon_doom_video_init();
    phon_doom_audio_init();
    phon_doom_input_init(g_imu_ready);

    phon_hal_led_set_pwm(0u, 5000u);

    /* Launch Core 1 audio & video workers, then lower-priority Core 0 DOOM engine.
     * Task stack/priority/core hints are carried in phon_hal_task_cfg_t so no
     * platform needs static DOOM entries in its vendor task table. */
    static const phon_hal_task_cfg_t k_audio_cfg = {
        .stack_words = 768u,  .queue_depth = 64u, .priority = PHON_TASK_PRIO_NORMAL, .core_hint = 1,
    };
    static const phon_hal_task_cfg_t k_video_cfg = {
        .stack_words = 1024u, .queue_depth = 64u, .priority = PHON_TASK_PRIO_LOW,    .core_hint = 1,
    };
    static const phon_hal_task_cfg_t k_engine_cfg = {
        .stack_words = 1536u, .queue_depth = 64u, .priority = PHON_TASK_PRIO_LOW,    .core_hint = 0,
    };
    if (g_dac_ready) {
        (void)phon_hal_os_spawn_task("doom_audio", doom_core1_audio_task, NULL, &k_audio_cfg);
    }
    (void)phon_hal_os_spawn_task("doom_av", doom_core1_video_task, NULL, &k_video_cfg);
    (void)phon_hal_os_spawn_task("doom_main", doom_core0_engine_task, NULL, &k_engine_cfg);
    return 0;
}

void phon_app_tick(void)
{
    phon_hal_wdt_kick();
    phon_hal_usb_poll_vbus(phon_hal_pm_is_vbus_present());

    /* Confirm tentative OTA bank only after DOOM engine genuinely boots & renders */
    if (!g_bank_confirmed && phon_doom_video_get_frames_rendered() >= 5u &&
        phon_hal_uptime_ms() >= 1500u) {
        if (phon_tentative_confirm_running_bank() == 0) {
            g_bank_confirmed = true;
        }
    }

    if (phon_doom_input_dfu_requested()) {
        phon_hal_led_all_off();
        phon_hal_pm_reboot_maskrom_dfu();
    }
    if (phon_doom_input_rollback_requested()) {
        phon_doom_rollback_to_bt_bank();
    }
}
