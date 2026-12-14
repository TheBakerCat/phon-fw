/*
 * JL7083F6 (br50) System Configuration, RTOS Task Table & app_main() Trampoline
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_config.h"
#include "a2dp_player.h"
#include "anc_backend.h"
#include "audio_fx_chain.h"
#include "hfp_audio.h"
#include "lea_audio.h"
#include "uac_player.h"
#include "system/includes.h"
#include "asm/power_interface.h"
#include "power/power_manage.h"
#include "clock.h"
#include "clock_manager.h"
#include "gpadc.h"
#include "s40/bsp/led_probe.h"
#include "s40/hal/audio_hw.h"
#include "s40/hal/gpio.h"
#include "s40/hal/pm.h"
#include "s40/hal/sram.h"
#include "s40/hal/usb.h"
#include "s40/proto/gatt_router.h"
#include "phon/proto/gatt_wire.h"
#include "s40/hal/types.h"
#include "s40/services/audio_router.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/services/ecosystem.h"
#include "s40/services/smart_sleep.h"

#ifdef S40_OTA_HAS_TRUSTED_KEY
#include "s40_ota_trusted_key.h"
extern void s40_ota_set_public_key(const uint8_t pubkey_xy[64]);
#endif

#define S40_BR50_PIN_LED_RED_PC03    35u /* Confirmed stock led0 = PC03 */
#define S40_BR50_PIN_LED_WHITE_PB04  20u /* Confirmed stock led1 = PB04 */
#define S40_BR50_PIN_IMU_VDD_PC01    33u /* PC01: active-HIGH IMU rail */

/* Forward declarations into Layer 6 (s40_app) / BSP without upward board-header coupling */
extern void s40_early_boot(void);
extern int  s40_app_init(void);
extern void s40_app_tick(void);
extern bool s40_fit_calib_is_running(void);
extern uint32_t s40_adkey_read_mask(void);

extern void board_power_init(void);
extern struct _power_param power_param;
static bool g_s40_pdown_suppressed;
extern void s40_br50_usb_early_attach(void);
extern bool s40_br50_bt_is_reconnecting(void);
extern bool s40_br50_usb_is_active(void);
extern void s40_br50_bt_poll_hci_status(void (*log_line)(const char *, ...));
extern void s40_br50_bt_poll_sniff(uint32_t now_ms, bool busy);
extern void s40_br50_ble_poll(uint32_t now_ms);
extern void s40_br50_audio_poll_diag(void (*log_line)(const char *, ...));
extern void s40_br50_audio_set_boot_cue_muted(bool muted);
extern bool s40_br50_cue_is_active(void);
extern void s40_br50_hw1_register_ops(void);
extern bool s40_boot_diag_commit_pending_crash(void);
extern void s40_boot_diag_clear_crash_streak(void);
extern uint32_t s40_br50_peq_take_pending_resync_rate(void);
extern void s40_br50_peq_rearm_resync_rate(uint32_t rate);
extern void s40_log(const char *fmt, ...);
extern void s40_boot_diag_stage(uint8_t stage, const char *label);
extern void s40_boot_diag_usb_handover(void);
extern void s40_boot_diag_led_blink(uint8_t count);
extern void cfg_file_parse(u8 idx) __attribute__((weak));
extern bool s40_br50_anc_is_transitioning(void);
extern bool s40_br50_fx_has_pending_job(void);
extern bool s40_br50_lea_is_enabled(void);
extern bool s40_br50_lea_is_connected(void);
extern void s40_br50_lea_poll(void);
extern bool s40_led_mgr_is_animating(void);
extern bool s40_proto_kv_has_urgent(void) __attribute__((weak));
extern u8   bt_get_total_connect_dev(void) __attribute__((weak));

/* Core system.a / cpu.a / vm.a / OTA-deblobbed runtime flags */
const int config_asser                                = 1; /* Route SDK ASSERTs into cpu_assert() broadcaster */
const int config_printf_time                          = 0;
const int config_exception_reset_enable               = 1;
const int CONFIG_LOG_OUTPUT_ENABLE                    = 0;
const int config_ulog_enable                          = 0;
const int config_dlog_enable                          = 0;
const int config_dlog_flash_enable                    = 0;
const int config_dlog_print_enable                    = 0;
const int config_dlog_cache_buf_num                   = 0;
const int config_debug_exception_record               = 0;
const int config_debug_exception_record_dump_info     = 0;
const int config_debug_exception_record_p11           = 0;
const int config_debug_exception_record_stack         = 0;
const int config_debug_exception_record_ret_instrcion = 0;
const int config_irq_time_debug_enable                = 0;
const int config_irq_time_debug_time                  = 0;
const int config_os_core_affinity_en                  = 1;
const int CONFIG_CPU_UNMASK_IRQ_ENABLE                = 1;
const u32 CONFIG_HEAP_MEMORY_TRACE                    = 0u;
const u32 CONFIG_HEAP_MEMORY_MINIMAL_VALUE            = 256u;
const int DMA_MALLOC_USED_VMEM_ENABLE                 = 1;
const int IDLE_RAM_ENTER_SD_MODE_ENABLE               = 0;
const int PHYSIC_MALLOC_DEFRAG_ENABLE                 = 1;
const int clock_tree_auto_disable_all_pll             = 0;
const int SDFILE_VFS_REDUCE_ENABLE                    = 1;
const int device_bulk_read_async_enable               = 0;
const int config_VFS_ENABLE                           = 1;
const int config_vm_Saved_in_ram                      = 0;
const int vm_max_page_align_size_config               = TCFG_VM_SIZE;
const int vm_max_sector_align_size_config             = TCFG_VM_SIZE;
const int config_tws_auto_role_switch_by_rssi         = 0;

/* Deblobbed update.a replacement flags (0 = use s40_services Dual-Bank OTA) */
const int CONFIG_UPDATE_ENABLE                        = 0;
const int CONFIG_UPDATE_BT_LMP_EN                     = 0;

/* Pruned RTOS task table: zero RCSP, zero TWS, full jlstream worker pool + usb_stack */
const struct task_info task_info_table[] = {
    {"app_core",    1, 0, 1536, 512},
    {"btctrler",    4, 0,  768, 512},
    {"btencry",     1, 0,  512, 128},
    {"btstack",     3, 0, 1024, 512},
    {"jlstream",    3, 0,  768, 128},
    {"jlstream_0",  5, 0,  768,   0},
    {"s40_peq",     3, 0, 1024,   0},
    {"s40_cue",     4, 0, 1024,   0},
    {"s40_mic",     4, 0,  768,   0},
    {"jlstream_1",  5, 0,  768,   0},
    {"jlstream_2",  5, 0,  768,   0},
    {"jlstream_3",  5, 0,  768,   0},
    {"jlstream_4",  5, 0,  768,   0},
    {"jlstream_5",  5, 0,  768,   0},
    {"jlstream_6",  5, 0,  768,   0},
    {"jlstream_7",  5, 0,  768,   0},
    {"a2dp_dec",    4, 1,  768,   0},
    {"file_dec",    4, 0,  640,   0},
    {"aec",         2, 1,  768, 128},
    {"CVP_RefTask", 4, 0,  256, 128},
    {"dac",         2, 0,  256, 128},
    {"anc",         3, 0,  512, 128},
    {"afq_common",  2, 1,  512, 128},
    {"usb_stack",   1, 0,  512, 128},
    {"pmu_task",    6, 0,  256, 128},
    {NULL,          0, 0,    0,   0}
};

extern void s40_br50_log_tags_anchor(void);

void s40_br50_sys_cfg_anchor(void)
{
    s40_br50_log_tags_anchor();
}

/* Idle-only HSB clock governor (replaces SDK clock_refurbish which locks idle
 * at 192 MHz due to CPU1 idle==0). NEVER clamps or lowers sys clock while A2DP,
 * HFP, Fit, or ANC DMA are active so adaptive LDAC 990 kbps keeps full 192 MHz! */
static void s40_br50_clock_governor_poll(uint32_t now_ms)
{
    static uint32_t s_applied_hz = 0u;
    static uint32_t s_idle_since_ms = 0u;
    static uint32_t s_last_clamp_ms = 0u;

    const bool audio_busy = s40_br50_a2dp_is_active() ||
                            s40_br50_hfp_is_active() ||
                            s40_br50_uac_is_active() ||
                            s40_br50_lea_is_cis_streaming() ||
                            s40_br50_lea_is_bis_streaming() ||
                            s40_br50_lea_mic_is_active() ||
                            s40_fit_calib_is_running() ||
                            s40_br50_anc_dma_is_active() ||
                            s40_br50_cue_is_active() ||
                            s40_br50_bt_is_reconnecting() ||
                            (s40_br50_lea_is_enabled() && !s40_br50_lea_is_connected());
    if (audio_busy) {
        /* Restore full HSB clock immediately whenever leaving an idle 24/48 MHz clamp
         * so non-app_core tasks (s40_cue, s40_mic, btstack) never starve at 24 MHz. */
        if (s_applied_hz != 0u || clk_get("sys") < 96000000u) {
            (void)clk_set_api("sys", 120000000u);
        }
        s_applied_hz = 0u;
        s_idle_since_ms = 0u;
        return;
    }

    const uint32_t target_hz =
        (s40_hw1_probe_is_running() || s40_br50_usb_is_active()) ? 48000000u : 24000000u;

    if (s_applied_hz != 0u && target_hz > s_applied_hz) {
        s_idle_since_ms = 0u;
        s_applied_hz = target_hz;
        s_last_clamp_ms = now_ms;
        (void)clk_set_api("sys", target_hz);
        return;
    }
    if (s_applied_hz == 0u || target_hz < s_applied_hz) {
        if (s_idle_since_ms == 0u) {
            s_idle_since_ms = now_ms;
            return;
        }
        if ((now_ms - s_idle_since_ms) >= 500u) {
            s_idle_since_ms = 0u;
            s_applied_hz = target_hz;
            s_last_clamp_ms = now_ms;
            (void)clk_set_api("sys", target_hz);
        }
        return;
    }
    s_idle_since_ms = 0u;
    if ((now_ms - s_last_clamp_ms) >= 500u) {
        s_last_clamp_ms = now_ms;
        if (clk_get("sys") > target_hz) {
            (void)clk_set_api("sys", target_hz);
        }
    }
}

/* Defer non-urgent NOR KV flushes while real-time audio is active so SFC XIP suspend
 * never stalls A2DP/LDAC/HFP/Fit/Cue. Note: config_os_core_affinity_en = 0 schedules
 * app_core on either core; hal_flash_sfc.c serializes via g_sfc_io_mutex + RAM0 bounce. */
static void s40_br50_kv_flush_poll(uint32_t now_ms)
{
    static uint32_t s_audio_idle_since_ms = 0u;
    static uint32_t s_urgent_since_ms = 0u;

    if (s40_gatt_ota_is_busy() || s40_fit_calib_is_running() || s40_br50_cue_is_active() ||
        s40_br50_lea_is_cis_streaming()) {
        s_audio_idle_since_ms = 0u;
        s_urgent_since_ms = 0u;
        return;
    }

    const bool urgent = (s40_proto_kv_has_urgent != NULL) && s40_proto_kv_has_urgent();
    if (urgent) {
        if (s_urgent_since_ms == 0u) {
            s_urgent_since_ms = now_ms;
        } else if ((now_ms - s_urgent_since_ms) >= 500u) {
            s_urgent_since_ms = now_ms;
            for (unsigned k = 0u; k < 4u && s40_proto_kv_flush_poll(now_ms); ++k) {
            }
            return;
        }
    } else {
        s_urgent_since_ms = 0u;
    }

    const bool rt_audio = s40_br50_a2dp_is_active() ||
                          s40_br50_hfp_is_active() ||
                          s40_br50_uac_is_active() ||
                          s40_br50_lea_is_cis_streaming() ||
                          s40_br50_lea_is_bis_streaming();
    if (rt_audio) {
        s_audio_idle_since_ms = 0u;
        return;
    }
    if (s_audio_idle_since_ms == 0u) {
        s_audio_idle_since_ms = now_ms;
        return;
    }
    if ((now_ms - s_audio_idle_since_ms) >= 1500u) {
        for (unsigned k = 0u; k < 4u && s40_proto_kv_flush_poll(now_ms); ++k) {
        }
    }
}

static void s40_app_core_task(void *priv)
{
    (void)priv;
    s40_boot_diag_stage(4u, "app_core");
    if (cfg_file_parse != NULL) {
        cfg_file_parse(0u);
    }
    s40_boot_diag_stage(5u, "early_initcall");
    do_early_initcall();

    /* Boot P11 (3.5.2), DCDC dual-buck mode 6, and GPADC BEFORE platform_initcall.
     * Extend pdown wakeup lead time t4 (4150 -> 8000 us) so LRC/BT_OSC exit never
     * misses the P11_LPTMR0->PRD deadline (pdown.c:354 LP_TMR0_MSYS_TO). */
    power_param.lptmr_flow = 1u;
    power_param.t1         = 2000u;
    power_param.t2         = 1000u;
    power_param.t3         = 0u;
    power_param.t4         = 8000u;
    s40_boot_diag_stage(6u, "board_power_init");
    board_power_init();
    s40_boot_diag_stage(7u, "gpadc_charge_init");
    gpadc_init();

    do_platform_initcall();
    s40_boot_diag_stage(8u, "late_initcall");
    do_initcall();
    do_module_initcall();
    do_late_initcall();

    /* Keep USB D+ on 115200 UART0 across early_boot + app_init so stages 9..14 print live */
    s40_boot_diag_stage(9u, "s40_early_boot");
    s40_early_boot();
    s40_br50_hw1_register_ops();
    const bool silent_crash_boot = s40_boot_diag_commit_pending_crash();
    if (silent_crash_boot) {
        /* Anti-boot-loop safety: stay on Stage-1 clock/radio/DMA savings after a crash boot. */
        g_s40_pdown_suppressed = true;
    }
    s40_br50_a2dp_init();
    (void)s40_hal_eq_worker_set(true);
#ifdef S40_OTA_HAS_TRUSTED_KEY
    s40_ota_set_public_key(s40_ota_trusted_key);
#endif
    if (silent_crash_boot) {
        s40_br50_audio_set_boot_cue_muted(true);
    }
    (void)s40_app_init();
    s40_br50_fx_init();
    if (silent_crash_boot) {
        s40_br50_audio_set_boot_cue_muted(false);
    }

    /* Cleanly hand USB D+/D- from 115200 UART0 over to Full-Speed USB SIE (CDC + Custom HID) */
    s40_boot_diag_usb_handover();
    s40_br50_usb_early_attach();
    /* E1: start deterministic dynamic HSB clock governor (24/48/64/128 MHz, never 192 MHz) */
    s40_br50_clock_governor_poll(s40_hal_uptime_ms());

    uint32_t last_sram_ms = s40_hal_uptime_ms() - 100u;
    bool streak_cleared = false;
    bool findmy_soff_aborted = false;
    while (1) {
        int message[12];
        const uint32_t now_ms = s40_hal_uptime_ms();
        if (!streak_cleared && now_ms >= 30000u) {
            streak_cleared = true;
            s40_boot_diag_clear_crash_streak();
        }
        const bool fit_running = s40_fit_calib_is_running();
        s40_br50_a2dp_hold_for_fit(fit_running);
        s40_br50_uac_hold(fit_running || s40_br50_hfp_is_active());
        if (!fit_running) {
            for (unsigned i = 0; i < 8u &&
                 os_taskq_accept(ARRAY_SIZE(message), message) == OS_TASKQ; ++i) {
                s40_br50_a2dp_handle_message(message);
            }
            s40_br50_a2dp_poll(now_ms);
        }
        s40_br50_uac_poll(now_ms);
        s40_br50_hfp_poll(now_ms);
        s40_br50_anc_poll(now_ms);
        s40_br50_fx_poll(now_ms);
        s40_br50_ble_poll(now_ms);
        if (s40_hw1_probe_poll_async()) {
            s40_log("[HW1] Async probe finished\n");
        }
        s40_br50_bt_poll_sniff(now_ms,
                               s40_br50_a2dp_is_active() ||
                               s40_br50_hfp_is_active() ||
                               s40_fit_calib_is_running() ||
                               s40_hw1_probe_is_running());
        if (now_ms - last_sram_ms >= 100u) {
            last_sram_ms = now_ms;
            s40_hal_sram_poll();
        }
        const uint32_t peq_resync_sr = s40_br50_peq_take_pending_resync_rate();
        if (peq_resync_sr != 0u) {
            if (s40_audio_router_sync_peq(peq_resync_sr) == S40_ERR_BUSY) {
                s40_br50_peq_rearm_resync_rate(peq_resync_sr);
            }
        }
        s40_app_tick();
        s40_ecosystem_tick(now_ms);
        if (!findmy_soff_aborted &&
            (s40_ecosystem_findmy_is_burst_active() ||
             s40_ecosystem_findmy_should_reenter_soff())) {
            s40_ble_diag_t bdiag;
            const bool ble_conn = s40_hal_ble_diag(&bdiag) && bdiag.connected;
            const bool classic_conn = (bt_get_total_connect_dev != NULL) &&
                                      (bt_get_total_connect_dev() > 0u);
            const bool user_active = (s40_adkey_read_mask() != 0u) ||
                                     classic_conn ||
                                     ble_conn ||
                                     s40_hal_pm_is_vbus_present();
            if (user_active) {
                findmy_soff_aborted = true;
                s40_log("[S40:FINDMY] User/host active -> staying awake\n");
            } else if (s40_ecosystem_findmy_should_reenter_soff()) {
                s40_log("[S40:FINDMY] Burst complete -> re-entering soft_poweroff\n");
                s40_proto_kv_flush_now();
                s40_hal_pm_enter_hard_poweroff(S40_BR50_PIN_LED_RED_PC03,
                                               S40_BR50_PIN_IMU_VDD_PC01);
            }
        }
        s40_br50_kv_flush_poll(now_ms);
        s40_br50_clock_governor_poll(now_ms);
        s40_br50_bt_poll_hci_status(s40_log);
        s40_br50_audio_poll_diag(s40_log);
        s40_br50_lea_poll();

        const bool ota_active = s40_gatt_ota_is_busy();
        const bool kv_urgent = (s40_proto_kv_has_urgent != NULL) && s40_proto_kv_has_urgent();
        const bool fast_mode = fit_running ||
                               s40_br50_a2dp_is_active() ||
                               s40_br50_hfp_is_active() ||
                               s40_br50_uac_is_active() ||
                               s40_br50_lea_is_enabled() ||
                               s40_br50_lea_is_cis_streaming() ||
                               s40_br50_lea_is_bis_streaming() ||
                               s40_br50_lea_mic_is_active() ||
                               s40_br50_bt_is_reconnecting() ||
                               s40_br50_cue_is_active() ||
                               s40_led_mgr_is_animating() ||
                               s40_br50_anc_dma_is_active() ||
                               s40_br50_anc_is_transitioning() ||
                               s40_br50_fx_has_pending_job() ||
                               ota_active ||
                               s40_br50_usb_is_active() ||
                               s40_hw1_probe_is_running() ||
                               (s40_adkey_read_mask() != 0u) ||
                               kv_urgent ||
                               s40_ecosystem_findmy_is_burst_active() ||
                               (now_ms < 5000u);
        if (fast_mode) {
            (void)os_time_dly(1);  /* 10 ms active RTOS tick */
        } else if (s40_smart_sleep_get_tier() >= S40_PWR_LIGHT_IDLE) {
            (void)os_time_dly(15); /* 150 ms light-idle/standby tick */
        } else {
            (void)os_time_dly(5);  /* 50 ms active-idle tick */
        }
    }
}

static u8 s40_app_lp_idle_query(void)
{
    /* Permanently suppress BR50 dual-core hardware pdown (low_power_system_down):
     * idle_hook() on CPU0 acquires lockset (local_irq_disable) and then enters
     * low_power_system_down() spinning at 0x1085c0 waiting for JL_PMU->PMU_STA & 0x20
     * (which requires CPU1 in WFI idle). If CPU1 wakes and enters idle_hook() ->
     * local_irq_disable() -> lockset (0x10666a), both cores AB-BA deadlock until the
     * 8 s HEMU watchdog fires (hemu0=0x10). Stage-1 power savings (24 MHz HSB clock
     * governor, dual-core WFI idle, BT Sniff, IMU standby, and deep soft_poweroff)
     * remain fully active and crash-free. */
    (void)g_s40_pdown_suppressed;
    return 0u;
}

REGISTER_LP_TARGET(s40_app_lp_target) = {
    .name    = "s40_app",
    .is_idle = s40_app_lp_idle_query,
};

/* Strong override of SDK/cpu/br50/setup.c weak app_main() */
void app_main(void)
{
    /* Keep confirmed Red (PC03) & White (PB04) LEDs strictly OFF (High-Z) at boot */
    s40_hal_gpio_configure(S40_BR50_PIN_LED_RED_PC03, S40_GPIO_HIGHZ);
    s40_hal_gpio_configure(S40_BR50_PIN_LED_WHITE_PB04, S40_GPIO_HIGHZ);
    s40_boot_diag_stage(3u, "app_main");
    s40_br50_sys_cfg_anchor();
    (void)task_create(s40_app_core_task, NULL, "app_core");
    os_start();
    while (1) {
        __asm__ volatile("idle");
    }
}
