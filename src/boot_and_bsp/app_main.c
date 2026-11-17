/*
 * Haylou S40 Clean-Slate Firmware Entry Point & Headset Event Loop
 * Overrides weak app_main() in SDK/cpu/br50/setup.c:216.
 *
 * Boot orchestration order:
 *   1. s40_early_boot_check()  - Arm P11_WDT HW reset, rescue chords, boot guard
 *   2. s40_bsp_init()          - Safe PMU/DCDC/charger/GPIO/DAC/ADC + USB console
 *   3. s40_audio_init()        - 64-band float JL_EQ + 24-bit pipeline + ANC
 *   4. s40_imu_p11_init()      - ICM-42607-P probe + 3D gestures + P11 WOM sleep
 *   5. s40_bt_gatt_init()      - Zero-RCSP BT 5.4 + LDAC/CIS/Auracast + GATT v1
 *   6. Main headset event loop - PB01 ADKEY, 15s tentative WDT, 20ms IMU tick
 */

#include "s40/s40_board.h"
#include "s40/s40_config.h"
#include "s40/s40_ota_rescue.h"
#include "s40/s40_audio_eq.h"
#include "s40/s40_imu_p11.h"
#include "s40/s40_gatt_proto.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
/* Exact ABI matching SDK/interface/system/task.h */
struct task_info {
    const char *name;
    uint8_t     prio;
    uint8_t     core;
    uint16_t    stack_size;
    uint16_t    qsize;
};

#define S40_AD_CH_PMU_VBAT  0x12u
#define S40_AD_CH_PMU_VBG   0x10u

extern void wdt_clear(void);
extern int task_create(void (*task)(void *p), void *p, const char *name);
extern void os_start(void);
extern int os_time_dly(int time_tick);
extern void power_set_soft_poweroff(void) __attribute__((weak));
extern uint32_t adc_get_value(uint32_t ch) __attribute__((weak));
extern void cfg_file_parse(uint8_t idx) __attribute__((weak));
extern void do_early_initcall(void) __attribute__((weak));
extern void do_platform_initcall(void) __attribute__((weak));
extern void do_initcall(void) __attribute__((weak));
extern void do_module_initcall(void) __attribute__((weak));
extern void do_late_initcall(void) __attribute__((weak));

/* Pruned RTOS task table: zero RCSP, zero TWS, zero closed OTA/spatial tasks */
const struct task_info task_info_table[] = {
    {"app_core",    1, 0, 1024, 512},
    {"btctrler",    4, 0,  512, 512},
    {"btencry",     1, 0,  512, 128},
    {"btstack",     3, 0, 1024, 512},
    {"jlstream",    3, 0,  768, 128},
    {"jlstream_0",  5, 0,  768,   0},
    {"jlstream_1",  5, 0,  768,   0},
    {"a2dp_dec",    4, 1,  512,   0},
    {"aec",         2, 1,  768, 128},
    {"dac",         2, 0,  256, 128},
    {"anc",         3, 0,  512, 128},
    {"usb_stack",   1, 0,  512, 128},
    {"pmu_task",    6, 0,  256, 128},
    {NULL,          0, 0,    0,   0}
};
#endif

#ifdef S40_HOST_TEST
/*
 * Weak host-test stubs so boot_and_bsp unit tests compile standalone while
 * yielding cleanly to strong definitions in audio_and_eq, p11_and_imu, and
 * bt_and_gatt during full multi-module CMake integration builds.
 */
__attribute__((weak)) int s40_audio_init(void) { return 0; }
__attribute__((weak)) int s40_anc_set_mode(s40_anc_mode_t mode, s40_anc_depth_t depth, bool wind)
{
    (void)mode;
    (void)depth;
    (void)wind;
    return 0;
}
__attribute__((weak)) s40_anc_mode_t s40_anc_get_mode(void) { return S40_ANC_OFF; }
__attribute__((weak)) s40_anc_depth_t s40_anc_get_depth(void) { return S40_ANC_DEPTH_DEEP; }
__attribute__((weak)) bool s40_anc_get_wind_noise_cancel(void) { return false; }

__attribute__((weak)) int s40_imu_p11_init(s40_gesture_cb_t cb)
{
    (void)cb;
    return 0;
}
__attribute__((weak)) void s40_imu_poll_fifo_tick(uint32_t now_ms) { (void)now_ms; }
__attribute__((weak)) void s40_sleep_notify_audio_or_bt_activity(uint32_t now_ms, bool s, bool c)
{
    (void)now_ms;
    (void)s;
    (void)c;
}
__attribute__((weak)) int s40_imu_enter_hard_poweroff(void) { return 0; }

__attribute__((weak)) int s40_bt_gatt_init(void) { return 0; }
__attribute__((weak)) s40_active_codec_t s40_bt_get_active_codec(void) { return S40_CODEC_IDLE; }
__attribute__((weak)) void s40_battery_feed_adc_sample(uint16_t vb, uint16_t vg, bool vbus, bool act)
{
    (void)vb;
    (void)vg;
    (void)vbus;
    (void)act;
}
__attribute__((weak)) void s40_gatt_notify_gesture_or_state(uint8_t id, const uint8_t *p, uint16_t l)
{
    (void)id;
    (void)p;
    (void)l;
}
#endif /* S40_HOST_TEST */

/* ==========================================================================
 * 1. Runtime Headset State & Gesture / Button Dispatch
 * ========================================================================== */

static uint32_t g_boot_origin_ms     = 0u;
static uint32_t g_last_imu_tick_ms   = 0u;
static uint32_t g_last_bat_tick_ms   = 0u;
static uint32_t g_prev_keys_mask     = 0u;
static uint32_t g_pwr_key_down_ms    = 0u;
static bool     g_pwr_long_handled   = false;

static void s40_on_head_gesture(s40_gesture_t gesture)
{
    if (gesture == S40_GESTURE_NONE) {
        return;
    }
    uint8_t payload[1] = {(uint8_t)gesture};
    s40_gatt_notify_gesture_or_state((uint8_t)S40_EVT_GESTURE_DETECTED, payload, 1u);
    s40_log("[APP] Head gesture detected: %u\n", (unsigned)gesture);
}

static void s40_cycle_anc_button(void)
{
    s40_anc_mode_t cur = s40_anc_get_mode();
    s40_anc_mode_t next = S40_ANC_ON;
    if (cur == S40_ANC_OFF) {
        next = S40_ANC_ON;
    } else if (cur == S40_ANC_ON) {
        next = S40_ANC_TRANSPARENCY;
    } else if (cur == S40_ANC_TRANSPARENCY) {
        next = S40_ANC_ADAPTIVE;
    } else {
        next = S40_ANC_OFF;
    }

    s40_anc_depth_t depth = s40_anc_get_depth();
    bool wind = s40_anc_get_wind_noise_cancel();
    if (s40_anc_set_mode(next, depth, wind) == 0) {
        uint8_t evt[3] = {(uint8_t)next, (uint8_t)depth, wind ? 1u : 0u};
        s40_gatt_notify_gesture_or_state((uint8_t)S40_EVT_ANC_MODE_CHANGED, evt, sizeof(evt));
        s40_log("[APP] PB01 ANC button -> mode=%u\n", (unsigned)next);
    }
}

static void s40_handle_buttons(uint32_t now_ms)
{
    uint32_t keys = s40_board_read_keys_mask();
    uint32_t just_pressed = keys & (~g_prev_keys_mask);

    if ((just_pressed & S40_KEY_POWER_PLAY) != 0u) {
        g_pwr_key_down_ms  = now_ms;
        g_pwr_long_handled = false;
    }

    if ((keys & S40_KEY_POWER_PLAY) != 0u && !g_pwr_long_handled) {
        if ((now_ms - g_pwr_key_down_ms) >= 3000u) {
            g_pwr_long_handled = true;
            s40_log("[APP] Power key 3s hold -> entering hard power-off\n");
            (void)s40_imu_enter_hard_poweroff();
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
            volatile uint32_t *portc_out = (volatile uint32_t *)(uintptr_t)0x00FD3204u;
            *portc_out &= ~(1u << 3); /* Release PC03 hold rail */
            if (power_set_soft_poweroff != NULL) {
                power_set_soft_poweroff();
            }
#endif
        }
    }

    if ((just_pressed & S40_KEY_ANC) != 0u &&
        (keys & S40_KEY_VOL_DOWN) == 0u) {
        s40_cycle_anc_button();
    }

    g_prev_keys_mask = keys;
}

void s40_app_step_once(uint32_t now_ms)
{
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    wdt_clear();
#endif

    /* 1. Tentative boot 15-second confirmation watchdog */
    uint32_t elapsed_ms = now_ms - g_boot_origin_ms;
    (void)s40_ota_check_tentative_timeout(elapsed_ms);

    /* 2. PB01 4-key resistor ladder handling */
    s40_handle_buttons(now_ms);

    /* 3. 20 ms (50 Hz) 6-axis IMU FIFO & gesture classifier tick */
    if ((now_ms - g_last_imu_tick_ms) >= S40_IMU_POLL_INTERVAL_MS) {
        g_last_imu_tick_ms = now_ms;
        s40_imu_poll_fifo_tick(now_ms);
    }

    /* 4. 1000 ms battery ADC feed & smart-sleep activity heartbeat */
    if ((now_ms - g_last_bat_tick_ms) >= S40_BATTERY_POLL_INTERVAL_MS) {
        g_last_bat_tick_ms = now_ms;
        s40_active_codec_t codec = s40_bt_get_active_codec();
        bool streaming = (codec != S40_CODEC_IDLE);
        bool in_call   = (codec == S40_CODEC_HFP_MSBC);
        bool vbus      = s40_board_is_vbus_present();

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
        uint16_t vbat_raw = (adc_get_value != NULL) ? (uint16_t)adc_get_value(S40_AD_CH_PMU_VBAT) : 760u;
        uint16_t vbg_raw  = (adc_get_value != NULL) ? (uint16_t)adc_get_value(S40_AD_CH_PMU_VBG)  : 200u;
#else
        uint16_t vbat_raw = 760u;
        uint16_t vbg_raw  = 200u;
#endif
        s40_battery_feed_adc_sample(vbat_raw, vbg_raw, vbus, streaming);
        s40_sleep_notify_audio_or_bt_activity(now_ms, streaming, in_call);
    }

    /* 5. Background USB-C CDC ACM RX poll */
    s40_usb_console_poll();
}

static int s40_system_bringup(void)
{
    int rc = s40_bsp_init();
    if (rc != 0) {
        return rc;
    }

    rc = s40_audio_init();
    if (rc != 0) {
        s40_log("[APP] s40_audio_init failed: %d\n", rc);
        return rc;
    }

    rc = s40_imu_p11_init(s40_on_head_gesture);
    if (rc != 0) {
        s40_log("[APP] s40_imu_p11_init warn: %d\n", rc);
    }

    rc = s40_bt_gatt_init();
    if (rc != 0) {
        s40_log("[APP] s40_bt_gatt_init failed: %d\n", rc);
        return rc;
    }

    uint32_t now = s40_board_uptime_ms();
    g_boot_origin_ms   = now;
    g_last_imu_tick_ms = now;
    g_last_bat_tick_ms = now;
    g_prev_keys_mask   = 0u;
    g_pwr_long_handled = false;

    s40_log("[APP] S40 custom firmware bring-up complete\n");
    return S40_OK;
}

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
static void s40_app_core_task(void *priv)
{
    (void)priv;
    if (cfg_file_parse != NULL) {
        cfg_file_parse(0u);
    }
    if (do_early_initcall != NULL) {
        do_early_initcall();
    }
    if (do_platform_initcall != NULL) {
        do_platform_initcall();
    }
    if (do_initcall != NULL) {
        do_initcall();
    }
    if (do_module_initcall != NULL) {
        do_module_initcall();
    }
    if (do_late_initcall != NULL) {
        do_late_initcall();
    }

    (void)s40_system_bringup();

    while (1) {
        s40_app_step_once(s40_board_uptime_ms());
        (void)os_time_dly(1); /* 10 ms RTOS tick */
    }
}
#endif

/* Overrides weak app_main() in SDK/cpu/br50/setup.c:216 */
void app_main(void)
{
    s40_early_boot_check();

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    (void)task_create(s40_app_core_task, NULL, "app_core");
    os_start();
    while (1) {
        __asm__ volatile("idle");
    }
#else
    /* Host integration/unit test mode: bring up all subsystems + 1 tick */
    (void)s40_system_bringup();
    s40_app_step_once(s40_board_uptime_ms());
#endif
}
