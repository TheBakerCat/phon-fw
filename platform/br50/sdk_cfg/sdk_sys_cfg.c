/*
 * JL7083F6 (br50) System Configuration, RTOS Task Table & app_main() Trampoline
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_config.h"
#include "a2dp_player.h"
#include "anc_backend.h"
#include "hfp_audio.h"
#include "system/includes.h"
#include "asm/power_interface.h"
#include "clock.h"
#include "gpadc.h"
#include "s40/hal/gpio.h"
#include "s40/hal/pm.h"
#include "s40/hal/sram.h"
#include "s40/hal/usb.h"

#ifdef S40_OTA_HAS_TRUSTED_KEY
#include "s40_ota_trusted_key.h"
extern void s40_ota_set_public_key(const uint8_t pubkey_xy[64]);
#endif

#define S40_BR50_PIN_POWER_HOLD_PC03 35u

/* Forward declarations into Layer 6 (s40_app) without upward header coupling */
extern void s40_early_boot(void);
extern int  s40_app_init(void);
extern void s40_app_tick(void);
extern bool s40_fit_calib_is_running(void);

extern void board_power_init(void);
extern void s40_br50_usb_early_attach(void);
extern void s40_br50_bt_poll_hci_status(void (*log_line)(const char *, ...));
extern void s40_br50_ble_poll(uint32_t now_ms);
extern void s40_br50_audio_poll_diag(void (*log_line)(const char *, ...));
extern void s40_log(const char *fmt, ...);
extern void s40_boot_diag_stage(uint8_t stage, const char *label);
extern void s40_boot_diag_usb_handover(void);
extern void s40_boot_diag_led_blink(uint8_t count);
extern void cfg_file_parse(u8 idx) __attribute__((weak));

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
const int config_os_core_affinity_en                  = 0;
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
    {"s40_peq",     5, 0,  512,   0},
    {"jlstream_1",  5, 0,  768,   0},
    {"jlstream_2",  5, 0,  768,   0},
    {"jlstream_3",  5, 0,  768,   0},
    {"jlstream_4",  5, 0,  768,   0},
    {"jlstream_5",  5, 0,  768,   0},
    {"jlstream_6",  5, 0,  768,   0},
    {"jlstream_7",  5, 0,  768,   0},
    {"a2dp_dec",    4, 1,  512,   0},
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

static void s40_app_core_task(void *priv)
{
    (void)priv;
    s40_boot_diag_stage(4u, "app_core");
    if (cfg_file_parse != NULL) {
        cfg_file_parse(0u);
    }
    s40_boot_diag_stage(5u, "early_initcall");
    do_early_initcall();

    /* Boot P11 (3.5.2), DCDC dual-buck mode 6, and GPADC BEFORE platform_initcall */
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
    s40_br50_a2dp_init();
#ifdef S40_OTA_HAS_TRUSTED_KEY
    s40_ota_set_public_key(s40_ota_trusted_key);
#endif
    (void)s40_app_init();
    s40_boot_diag_led_blink(2u);

    /* Cleanly hand USB D+/D- from 115200 UART0 over to Full-Speed USB SIE (CDC + Custom HID) */
    s40_boot_diag_usb_handover();
    s40_br50_usb_early_attach();

    uint32_t last_sram_ms = s40_hal_uptime_ms() - 100u;
    while (1) {
        int message[12];
        const uint32_t now_ms = s40_hal_uptime_ms();
        if (!s40_fit_calib_is_running()) {
            for (unsigned i = 0; i < 8u &&
                 os_taskq_accept(ARRAY_SIZE(message), message) == OS_TASKQ; ++i) {
                s40_br50_a2dp_handle_message(message);
            }
            s40_br50_a2dp_poll(now_ms);
        }
        s40_br50_hfp_poll(now_ms);
        s40_br50_anc_poll(now_ms);
        s40_br50_ble_poll(now_ms);
        if (now_ms - last_sram_ms >= 100u) {
            last_sram_ms = now_ms;
            s40_hal_sram_poll();
        }
        s40_app_tick();
        s40_br50_bt_poll_hci_status(s40_log);
        s40_br50_audio_poll_diag(s40_log);
        (void)os_time_dly(1); /* 10 ms RTOS tick */
    }
}

/* Strong override of SDK/cpu/br50/setup.c weak app_main() */
void app_main(void)
{
    /* Immediately latch PC03 HIGH after power_early_flowing() (WDT_16S already set in setup_arch) */
    s40_hal_gpio_configure(S40_BR50_PIN_POWER_HOLD_PC03, S40_GPIO_OUT_HIGH);
    s40_boot_diag_stage(3u, "app_main");
    s40_br50_sys_cfg_anchor();
    (void)task_create(s40_app_core_task, NULL, "app_core");
    os_start();
    while (1) {
        __asm__ volatile("idle");
    }
}
