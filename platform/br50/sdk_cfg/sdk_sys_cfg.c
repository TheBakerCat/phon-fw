/*
 * JL7083F6 (br50) System Configuration, RTOS Task Table & app_main() Trampoline
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_config.h"
#if PHON_ENABLE_BT
#include "a2dp_player.h"
#include "hfp_audio.h"
#include "lea_audio.h"
#include "phon/services/bt_audio_mgr.h"
#include "phon/services/ecosystem.h"
#include "phon/proto/gatt_router.h"
#include "phon/proto/gatt_wire.h"
#endif
#if PHON_ENABLE_ANC
#include "anc_backend.h"
#endif
#if PHON_ENABLE_AUDIO_CODECS
#include "audio_fx_chain.h"
#include "uac_player.h"
#include "phon/services/audio_router.h"
#endif
#if !PHON_APP_DOOM
#include "phon/services/led_mgr.h"
#include "phon/services/smart_sleep.h"
#endif
#include "system/includes.h"
#include "asm/power_interface.h"
#include "power/power_manage.h"
#include "clock.h"
#include "clock_manager.h"
#include "gpadc.h"
#include "phon/board/descriptor.h"
#include "phon/bsp/led_probe.h"
#include "phon/hal/audio_hw.h"
#include "phon/hal/gpio.h"
#include "phon/hal/pm.h"
#include "phon/hal/sram.h"
#include "phon/hal/usb.h"
#include "phon/hal/types.h"

#ifdef PHON_OTA_HAS_TRUSTED_KEY
#include "phon_ota_trusted_key.h"
extern void phon_ota_set_public_key(const uint8_t pubkey_xy[64]);
#endif

/* Forward declarations into Layer 6 (phon_app) / BSP without upward board-header coupling */
extern void phon_early_boot(void);
extern int  phon_app_init(void);
extern void phon_app_tick(void);
extern bool phon_fit_calib_is_running(void);
extern uint32_t phon_adkey_read_mask(void);

extern void board_power_init(void);
extern struct _power_param power_param;
static bool g_phon_pdown_suppressed;
extern void phon_br50_usb_early_attach(void);
extern bool phon_br50_bt_is_reconnecting(void);
extern bool phon_br50_usb_is_active(void);
extern void phon_br50_bt_poll_hci_status(void (*log_line)(const char *, ...));
extern void phon_br50_bt_poll_sniff(uint32_t now_ms, bool busy);
extern void phon_br50_ble_poll(uint32_t now_ms);
extern bool phon_br50_ble_has_pending_notify(void);
extern bool phon_br50_ble_is_hydration_window(uint32_t now_ms);
extern void phon_br50_audio_poll_diag(void (*log_line)(const char *, ...));
extern void phon_br50_audio_set_boot_cue_muted(bool muted);
extern bool phon_br50_cue_is_active(void);
extern void phon_br50_hw1_register_ops(void);
extern bool phon_boot_diag_commit_pending_crash(void);
extern void phon_boot_diag_clear_crash_streak(void);
extern uint32_t phon_br50_peq_take_pending_resync_rate(void);
extern void phon_br50_peq_rearm_resync_rate(uint32_t rate);
extern void phon_log(const char *fmt, ...);
extern void phon_boot_diag_stage(uint8_t stage, const char *label);
extern void phon_boot_diag_usb_handover(void);
extern void phon_boot_diag_led_blink(uint8_t count);
extern void cfg_file_parse(u8 idx) __attribute__((weak));
extern bool phon_br50_anc_is_transitioning(void);
extern bool phon_br50_fx_has_pending_job(void);
extern bool phon_br50_lea_is_enabled(void);
extern bool phon_br50_lea_is_connected(void);
extern void phon_br50_lea_poll(void);
extern bool phon_led_mgr_is_animating(void);
extern bool phon_proto_kv_has_urgent(void) __attribute__((weak));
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

/* Deblobbed update.a replacement flags (0 = use phon_services Dual-Bank OTA) */
const int CONFIG_UPDATE_ENABLE                        = 0;
const int CONFIG_UPDATE_BT_LMP_EN                     = 0;

/* Pruned RTOS task table: zero RCSP, zero TWS.
 * With config_os_core_affinity_en = 1:
 *   - Core 0 owns Radio / Protocol / Control / Flash / WDT (btctrler, btstack, app_core, usb_stack)
 *   - Core 1 owns Real-Time Audio DSP (jlstream_0..7, phon_mic, phon_peq, phon_cue, a2dp_dec, aec)
 * This isolates LC3/LDAC/PEQ compute from btctrler and app_core so WDT and CIS radio never starve. */
const struct task_info task_info_table[] = {
#if PHON_APP_DOOM
    /* Keep core system services higher priority than dynamic app tasks (prio 1..2)
     * so USB CDC enumeration, WDT, DAC, and rescue rollback never starve.
     * App worker tasks (e.g. doom_main/doom_audio/doom_av) are spawned dynamically
     * via phon_hal_os_spawn_task() without requiring static entries here. */
    {"app_core",    3, 0, 1536, 512},
    {"usb_stack",   3, 0,  512, 128},
    {"dac",         4, 0,  256, 128},
    {"jlstream",    1, 0,  256,  32},
    {"pmu_task",    6, 0,  256, 128},
#else
    {"app_core",    1, 0, 1536, 512},
    {"btctrler",    4, 0,  768, 512},
    {"btencry",     1, 0,  512, 128},
    {"btstack",     3, 0, 1024, 512},
    {"jlstream",    3, 0,  768, 128},
    {"jlstream_0",  5, 1,  768,   0},
    {"phon_peq",     3, 1, 1024,   0},
    {"phon_cue",     4, 1,  768,   0},
    {"phon_mic",     4, 1,  768,   0},
    {"jlstream_1",  5, 1,  768,   0},
    {"jlstream_2",  5, 1,  768,   0},
    {"jlstream_3",  5, 1,  768,   0},
    {"jlstream_4",  5, 1,  768,   0},
    {"jlstream_5",  5, 1,  768,   0},
    {"jlstream_6",  5, 1,  768,   0},
    {"jlstream_7",  5, 1,  768,   0},
    {"a2dp_dec",    4, 1,  768,   0},
    {"file_dec",    4, 0,  640,   0},
    {"aec",         2, 1,  768, 128},
    {"CVP_RefTask", 4, 0,  256, 128},
    {"dac",         2, 0,  256, 128},
    {"anc",         3, 0,  512, 128},
    {"afq_common",  2, 1,  512, 128},
    {"usb_stack",   1, 0,  512, 128},
    {"pmu_task",    6, 0,  256, 128},
#endif
    {NULL,          0, 0,    0,   0}
};

extern void phon_br50_log_tags_anchor(void);

void phon_br50_sys_cfg_anchor(void)
{
    phon_br50_log_tags_anchor();
}

#if !PHON_APP_DOOM
/* Idle-only HSB clock governor (replaces SDK clock_refurbish which locks idle
 * at 192 MHz due to CPU1 idle==0). NEVER clamps or lowers sys clock while A2DP,
 * HFP, Fit, or ANC DMA are active so adaptive LDAC 990 kbps keeps full 192 MHz! */
static void phon_br50_clock_governor_poll(uint32_t now_ms)
{
    static uint32_t s_applied_hz = 0u;
    static uint32_t s_idle_since_ms = 0u;
    static uint32_t s_last_clamp_ms = 0u;

    const bool audio_busy = phon_br50_a2dp_is_active() ||
                            phon_br50_hfp_is_active() ||
                            phon_br50_uac_is_active() ||
                            phon_br50_lea_is_cis_streaming() ||
                            phon_br50_lea_is_bis_streaming() ||
                            phon_br50_lea_mic_is_active() ||
                            phon_fit_calib_is_running() ||
                            phon_br50_anc_dma_is_active() ||
                            phon_br50_cue_is_active() ||
                            phon_br50_bt_is_reconnecting() ||
                            (phon_br50_lea_is_enabled() && !phon_br50_lea_is_connected());
    if (audio_busy) {
        /* Restore HSB clock when leaving an idle clamp, but NEVER lower sys below an
         * active 192 MHz LE Audio / LDAC hold! */
        if (clk_get("sys") < 120000000u) {
            (void)clk_set_api("sys", 120000000u);
        }
        s_applied_hz = 0u;
        s_idle_since_ms = 0u;
        return;
    }

    const uint32_t target_hz =
        (phon_hw1_probe_is_running() || phon_br50_usb_is_active() ||
         phon_br50_lea_is_connected()) ? 48000000u : 24000000u;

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
static void phon_br50_kv_flush_poll(uint32_t now_ms)
{
    static uint32_t s_audio_idle_since_ms = 0u;
    static uint32_t s_urgent_since_ms = 0u;

    if (phon_gatt_ota_is_busy() || phon_fit_calib_is_running() || phon_br50_cue_is_active() ||
        phon_br50_lea_is_cis_streaming()) {
        s_audio_idle_since_ms = 0u;
        s_urgent_since_ms = 0u;
        return;
    }

    const bool urgent = (phon_proto_kv_has_urgent != NULL) && phon_proto_kv_has_urgent();
    if (urgent) {
        if (s_urgent_since_ms == 0u) {
            s_urgent_since_ms = now_ms;
        } else if ((now_ms - s_urgent_since_ms) >= 500u) {
            s_urgent_since_ms = now_ms;
            for (unsigned k = 0u; k < 4u && phon_proto_kv_flush_poll(now_ms); ++k) {
            }
            return;
        }
    } else {
        s_urgent_since_ms = 0u;
    }

    const bool rt_audio = phon_br50_a2dp_is_active() ||
                          phon_br50_hfp_is_active() ||
                          phon_br50_uac_is_active() ||
                          phon_br50_lea_is_cis_streaming() ||
                          phon_br50_lea_is_bis_streaming();
    if (rt_audio) {
        s_audio_idle_since_ms = 0u;
        return;
    }
    if (s_audio_idle_since_ms == 0u) {
        s_audio_idle_since_ms = now_ms;
        return;
    }
    if ((now_ms - s_audio_idle_since_ms) >= 1500u) {
        for (unsigned k = 0u; k < 4u && phon_proto_kv_flush_poll(now_ms); ++k) {
        }
    }
}
#endif /* !PHON_APP_DOOM */

#if !PHON_ENABLE_BT
/* Minimal platform stubs when Bluetooth radio/controller is disabled at link time. */
struct phon_btif_item_stub { u16 id; u16 data_len; };
const struct phon_btif_item_stub btif_table[] = { {0u, 0u} };
void mvbg_current_trim(void) {}
void audio_vbg_current_trim(void) {}
u32  bt_audio_reference_clock_time(u8 network) { (void)network; return 0u; }
#endif

#if PHON_APP_DOOM
static void phon_app_core_task(void *priv)
{
    (void)priv;
    phon_boot_diag_stage(4u, "app_core");
    if (cfg_file_parse != NULL) {
        cfg_file_parse(0u);
    }
    phon_boot_diag_stage(5u, "early_initcall");
    do_early_initcall();

    power_param.lptmr_flow = 1u;
    power_param.t1         = 2000u;
    power_param.t2         = 1000u;
    power_param.t3         = 0u;
    power_param.t4         = 8000u;
    phon_boot_diag_stage(6u, "board_power_init");
    board_power_init();
    phon_boot_diag_stage(7u, "gpadc_charge_init");
    gpadc_init();

    do_platform_initcall();
    phon_boot_diag_stage(8u, "late_initcall");
    do_initcall();
    do_module_initcall();
    do_late_initcall();

    phon_boot_diag_stage(9u, "phon_early_boot");
    phon_early_boot();
    phon_br50_hw1_register_ops();
    const bool silent_crash_boot = phon_boot_diag_commit_pending_crash();
    if (silent_crash_boot) {
        g_phon_pdown_suppressed = true;
    }
    phon_boot_diag_usb_handover();
    (void)phon_app_init();
    phon_br50_usb_early_attach();

    bool streak_cleared = false;
    while (1) {
        const uint32_t now_ms = phon_hal_uptime_ms();
        if (!streak_cleared && now_ms >= 30000u) {
            streak_cleared = true;
            phon_boot_diag_clear_crash_streak();
        }
        phon_app_tick();
        (void)os_time_dly(1);
    }
}
#else
static void phon_app_core_task(void *priv)
{
    (void)priv;
    phon_boot_diag_stage(4u, "app_core");
    if (cfg_file_parse != NULL) {
        cfg_file_parse(0u);
    }
    phon_boot_diag_stage(5u, "early_initcall");
    do_early_initcall();

    /* Boot P11 (3.5.2), DCDC dual-buck mode 6, and GPADC BEFORE platform_initcall.
     * Extend pdown wakeup lead time t4 (4150 -> 8000 us) so LRC/BT_OSC exit never
     * misses the P11_LPTMR0->PRD deadline (pdown.c:354 LP_TMR0_MSYS_TO). */
    power_param.lptmr_flow = 1u;
    power_param.t1         = 2000u;
    power_param.t2         = 1000u;
    power_param.t3         = 0u;
    power_param.t4         = 8000u;
    phon_boot_diag_stage(6u, "board_power_init");
    board_power_init();
    phon_boot_diag_stage(7u, "gpadc_charge_init");
    gpadc_init();

    do_platform_initcall();
    phon_boot_diag_stage(8u, "late_initcall");
    do_initcall();
    do_module_initcall();
    do_late_initcall();

    /* Keep USB D+ on 115200 UART0 across early_boot + app_init so stages 9..14 print live */
    phon_boot_diag_stage(9u, "phon_early_boot");
    phon_early_boot();
    phon_br50_hw1_register_ops();
    const bool silent_crash_boot = phon_boot_diag_commit_pending_crash();
    if (silent_crash_boot) {
        /* Anti-boot-loop safety: stay on Stage-1 clock/radio/DMA savings after a crash boot. */
        g_phon_pdown_suppressed = true;
    }
    phon_br50_a2dp_init();
    (void)phon_hal_eq_worker_set(true);
#ifdef PHON_OTA_HAS_TRUSTED_KEY
    phon_ota_set_public_key(phon_ota_trusted_key);
#endif
    if (silent_crash_boot) {
        phon_br50_audio_set_boot_cue_muted(true);
    }
    (void)phon_app_init();
    phon_br50_fx_init();
    {
        phon_led_cfg_t lcfg;
        phon_led_mgr_get_cfg(&lcfg);
        phon_log("[LED] cfg mode=%u bri=%u mask=0x%x\n",
                 (unsigned)lcfg.mode, (unsigned)lcfg.brightness_pct, (unsigned)lcfg.color_mask);
    }
    if (silent_crash_boot) {
        phon_br50_audio_set_boot_cue_muted(false);
    }

    /* Cleanly hand USB D+/D- from 115200 UART0 over to Full-Speed USB SIE (CDC + Custom HID) */
    phon_boot_diag_usb_handover();
    phon_br50_usb_early_attach();
    /* E1: start deterministic dynamic HSB clock governor (24/48/64/128 MHz, never 192 MHz) */
    phon_br50_clock_governor_poll(phon_hal_uptime_ms());

    uint32_t last_sram_ms = phon_hal_uptime_ms() - 100u;
    bool streak_cleared = false;
    bool findmy_soff_aborted = false;
    while (1) {
        int message[12];
        const uint32_t now_ms = phon_hal_uptime_ms();
        if (!streak_cleared && now_ms >= 30000u) {
            streak_cleared = true;
            phon_boot_diag_clear_crash_streak();
        }
        const bool fit_running = phon_fit_calib_is_running();
        phon_br50_a2dp_hold_for_fit(fit_running);
        phon_br50_uac_hold(fit_running || phon_br50_hfp_is_active());
        if (!fit_running) {
            for (unsigned i = 0; i < 8u &&
                 os_taskq_accept(ARRAY_SIZE(message), message) == OS_TASKQ; ++i) {
                phon_br50_a2dp_handle_message(message);
            }
            phon_br50_a2dp_poll(now_ms);
        }
        phon_br50_uac_poll(now_ms);
        phon_br50_hfp_poll(now_ms);
        phon_br50_anc_poll(now_ms);
        phon_br50_fx_poll(now_ms);
        phon_br50_ble_poll(now_ms);
        if (phon_hw1_probe_poll_async()) {
            phon_log("[HW1] Async probe finished\n");
        }
        phon_br50_bt_poll_sniff(now_ms,
                               phon_br50_a2dp_is_active() ||
                               phon_br50_hfp_is_active() ||
                               phon_fit_calib_is_running() ||
                               phon_hw1_probe_is_running());
        if (now_ms - last_sram_ms >= 100u) {
            last_sram_ms = now_ms;
            phon_hal_sram_poll();
        }
        const uint32_t peq_resync_sr = phon_br50_peq_take_pending_resync_rate();
        if (peq_resync_sr != 0u) {
            if (phon_audio_router_sync_peq(peq_resync_sr) == PHON_ERR_BUSY) {
                phon_br50_peq_rearm_resync_rate(peq_resync_sr);
            }
        }
        phon_app_tick();
        phon_ecosystem_tick(now_ms);
        if (!findmy_soff_aborted &&
            (phon_ecosystem_findmy_is_burst_active() ||
             phon_ecosystem_findmy_should_reenter_soff())) {
            phon_ble_diag_t bdiag;
            const bool ble_conn = phon_hal_ble_diag(&bdiag) && bdiag.connected;
            const bool classic_conn = (bt_get_total_connect_dev != NULL) &&
                                      (bt_get_total_connect_dev() > 0u);
            const bool user_active = (phon_adkey_read_mask() != 0u) ||
                                     classic_conn ||
                                     ble_conn ||
                                     phon_hal_pm_is_vbus_present();
            if (user_active) {
                findmy_soff_aborted = true;
                phon_log("[PHON:FINDMY] User/host active -> staying awake\n");
            } else if (phon_ecosystem_findmy_should_reenter_soff()) {
                const phon_board_descriptor_t *bd = phon_board_descriptor();
                phon_log("[PHON:FINDMY] Burst complete -> re-entering soft_poweroff\n");
                phon_proto_kv_flush_now();
                phon_hal_pm_enter_hard_poweroff(bd->pin_power_hold,
                                               bd->pin_imu_vdd_en);
            }
        }
        phon_br50_kv_flush_poll(now_ms);
        phon_br50_clock_governor_poll(now_ms);
        phon_br50_bt_poll_hci_status(phon_log);
        phon_br50_audio_poll_diag(phon_log);
        phon_br50_lea_poll();

        const bool ota_active = phon_gatt_ota_is_busy();
        const bool kv_urgent = (phon_proto_kv_has_urgent != NULL) && phon_proto_kv_has_urgent();
        const bool fast_mode = fit_running ||
                               phon_br50_a2dp_is_active() ||
                               phon_br50_hfp_is_active() ||
                               phon_br50_uac_is_active() ||
                               (phon_br50_lea_is_enabled() && !phon_br50_lea_is_connected()) ||
                               phon_br50_lea_is_cis_streaming() ||
                               phon_br50_lea_is_bis_streaming() ||
                               phon_br50_lea_mic_is_active() ||
                               phon_br50_bt_is_reconnecting() ||
                               phon_br50_cue_is_active() ||
                               phon_led_mgr_is_animating() ||
                               phon_br50_anc_dma_is_active() ||
                               phon_br50_anc_is_transitioning() ||
                               phon_br50_fx_has_pending_job() ||
                               ota_active ||
                               phon_br50_ble_has_pending_notify() ||
                               phon_br50_ble_is_hydration_window(now_ms) ||
                               phon_br50_usb_is_active() ||
                               phon_hw1_probe_is_running() ||
                               (phon_adkey_read_mask() != 0u) ||
                               kv_urgent ||
                               phon_ecosystem_findmy_is_burst_active() ||
                               (now_ms < 5000u);
        if (fast_mode) {
            (void)os_time_dly(1);  /* 10 ms active RTOS tick */
        } else if (phon_smart_sleep_get_tier() >= PHON_PWR_LIGHT_IDLE) {
            (void)os_time_dly(15); /* 150 ms light-idle/standby tick */
        } else {
            (void)os_time_dly(5);  /* 50 ms active-idle tick */
        }
    }
}
#endif /* PHON_APP_DOOM */

static u8 phon_app_lp_idle_query(void)
{
    /* Permanently suppress BR50 dual-core hardware pdown (low_power_system_down):
     * idle_hook() on CPU0 acquires lockset (local_irq_disable) and then enters
     * low_power_system_down() spinning at 0x1085c0 waiting for JL_PMU->PMU_STA & 0x20
     * (which requires CPU1 in WFI idle). If CPU1 wakes and enters idle_hook() ->
     * local_irq_disable() -> lockset (0x10666a), both cores AB-BA deadlock until the
     * 8 s HEMU watchdog fires (hemu0=0x10). Stage-1 power savings (24 MHz HSB clock
     * governor, dual-core WFI idle, BT Sniff, IMU standby, and deep soft_poweroff)
     * remain fully active and crash-free. */
    (void)g_phon_pdown_suppressed;
    return 0u;
}

REGISTER_LP_TARGET(phon_app_lp_target) = {
    .name    = "phon_app",
    .is_idle = phon_app_lp_idle_query,
};

/* Strong override of SDK/cpu/br50/setup.c weak app_main() */
void app_main(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    /* Keep Red & White LEDs strictly OFF (High-Z) at boot */
    phon_hal_gpio_configure(bd->pin_led_red, PHON_GPIO_HIGHZ);
    phon_hal_gpio_configure(bd->pin_led_white, PHON_GPIO_HIGHZ);
    phon_boot_diag_stage(3u, "app_main");
    phon_br50_sys_cfg_anchor();
    (void)task_create(phon_app_core_task, NULL, "app_core");
    os_start();
    while (1) {
        __asm__ volatile("idle");
    }
}
