/*
 * Minimal Clean-Slate SDK Link Glue for JL7083F6 (br50 / pi32v2) Mode B Build
 *
 * Supplies core configuration constants, LTO dead-log-stripping tags, BTIF map,
 * and weak hardware/OS hooks expected by JieLi's `cpu.a`, `system.a`, `vm.a`,
 * `btctrler.a`, `btstack.a`, and `s40-firmware/src/` without linking
 * `SDK/apps/earphone/`, `update.a`, `rcsp_stack.a`, or `SpatialAudio.a`.
 */

#include "app_config.h"
#include "system/includes.h"
#include "syscfg_id.h"
#include "btstack/le/ble_api.h"

/* --------------------------------------------------------------------------
 * 1. Core system.a / cpu.a / vm.a / dlog / OTA-deblobbed Configuration Flags
 * -------------------------------------------------------------------------- */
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
const int DMA_MALLOC_USED_VMEM_ENABLE                 = 0;
const int IDLE_RAM_ENTER_SD_MODE_ENABLE               = 0;
const int PHYSIC_MALLOC_DEFRAG_ENABLE                 = 1;
const int clock_tree_auto_disable_all_pll             = 0;
const int SDFILE_VFS_REDUCE_ENABLE                    = 1;
const int device_bulk_read_async_enable               = 0;
const int config_VFS_ENABLE                           = 1;
const int config_vm_Saved_in_ram                      = 0;
const int vm_max_page_align_size_config               = 8192;
const int vm_max_sector_align_size_config             = 256;
const int config_tws_auto_role_switch_by_rssi         = 0;

/* Deblobbed update.a replacement flags (0 = use s40_dualbank_ota.c instead) */
const int CONFIG_UPDATE_ENABLE                        = 0;
const int CONFIG_UPDATE_BT_LMP_EN                     = 0;

/* --------------------------------------------------------------------------
 * 2. Factory BTIF Sector Mapping (0x1FD000: MAC & XOSC Trim Preservation)
 * -------------------------------------------------------------------------- */
struct s40_btif_item_abi {
    u16 id;
    u16 data_len;
};

const struct s40_btif_item_abi btif_table[] = {
    {CFG_BT_MAC_ADDR,    6},
    {CFG_BT_FRE_OFFSET,  6},
    {CFG_BT_FRE_OFFSET1, 6},
    {CFG_BT_FRE_OFFSET2, 6},
    {CFG_BT_FRE_OFFSET3, 6},
    {CFG_BT_FRE_OFFSET4, 6},
    {0,                  0}
};

/* --------------------------------------------------------------------------
 * 3. LTO Dead-Log-Elimination Tag Constants (0 = strip internal blob printf)
 * -------------------------------------------------------------------------- */
#define S40_DEF_LOG_TAG_0(sym) \
    const char sym __attribute__((section(".LOG_TAG_CONST"))) = 0

S40_DEF_LOG_TAG_0(log_tag_const_c_CHARGE);
S40_DEF_LOG_TAG_0(log_tag_const_d_AVCTP);
S40_DEF_LOG_TAG_0(log_tag_const_d_BDMGR);
S40_DEF_LOG_TAG_0(log_tag_const_d_CHARGE);
S40_DEF_LOG_TAG_0(log_tag_const_d_CLOCK);
S40_DEF_LOG_TAG_0(log_tag_const_d_HCI_STD);
S40_DEF_LOG_TAG_0(log_tag_const_d_LE_BB);
S40_DEF_LOG_TAG_0(log_tag_const_d_LINK);
S40_DEF_LOG_TAG_0(log_tag_const_d_LL);
S40_DEF_LOG_TAG_0(log_tag_const_d_LL_E);
S40_DEF_LOG_TAG_0(log_tag_const_d_LL_EXT_ADV);
S40_DEF_LOG_TAG_0(log_tag_const_d_LL_ISO);
S40_DEF_LOG_TAG_0(log_tag_const_d_LL_PHY);
S40_DEF_LOG_TAG_0(log_tag_const_d_LMP);
S40_DEF_LOG_TAG_0(log_tag_const_d_LP_TIMER);
S40_DEF_LOG_TAG_0(log_tag_const_d_PMU);
S40_DEF_LOG_TAG_0(log_tag_const_d_P_MEM_C);
S40_DEF_LOG_TAG_0(log_tag_const_d_SYS_TMR);
S40_DEF_LOG_TAG_0(log_tag_const_d_VM);
S40_DEF_LOG_TAG_0(log_tag_const_d_WKUP);
S40_DEF_LOG_TAG_0(log_tag_const_e_APP_BLE);
S40_DEF_LOG_TAG_0(log_tag_const_e_Analog);
S40_DEF_LOG_TAG_0(log_tag_const_e_DLOG);
S40_DEF_LOG_TAG_0(log_tag_const_e_GPADC);
S40_DEF_LOG_TAG_0(log_tag_const_e_GPIO);
S40_DEF_LOG_TAG_0(log_tag_const_e_HCI_LL);
S40_DEF_LOG_TAG_0(log_tag_const_e_HCI_STD);
S40_DEF_LOG_TAG_0(log_tag_const_e_HEAP_MEM);
S40_DEF_LOG_TAG_0(log_tag_const_e_LE5_BB);
S40_DEF_LOG_TAG_0(log_tag_const_e_LE_BB);
S40_DEF_LOG_TAG_0(log_tag_const_e_LL);
S40_DEF_LOG_TAG_0(log_tag_const_e_LL_ADV);
S40_DEF_LOG_TAG_0(log_tag_const_e_LL_BIS);
S40_DEF_LOG_TAG_0(log_tag_const_e_LL_CIS);
S40_DEF_LOG_TAG_0(log_tag_const_e_LL_EXT_ADV);
S40_DEF_LOG_TAG_0(log_tag_const_e_LL_EXT_INIT);
S40_DEF_LOG_TAG_0(log_tag_const_e_LL_EXT_SCAN);
S40_DEF_LOG_TAG_0(log_tag_const_e_LL_INIT);
S40_DEF_LOG_TAG_0(log_tag_const_e_LL_ISO);
S40_DEF_LOG_TAG_0(log_tag_const_e_LL_PADV);
S40_DEF_LOG_TAG_0(log_tag_const_e_LL_PHY);
S40_DEF_LOG_TAG_0(log_tag_const_e_LL_RL);
S40_DEF_LOG_TAG_0(log_tag_const_e_LL_SCAN);
S40_DEF_LOG_TAG_0(log_tag_const_e_LMP);
S40_DEF_LOG_TAG_0(log_tag_const_e_LP_TIMER);
S40_DEF_LOG_TAG_0(log_tag_const_e_PMU);
S40_DEF_LOG_TAG_0(log_tag_const_e_P_MEM);
S40_DEF_LOG_TAG_0(log_tag_const_e_P_MEM_C);
S40_DEF_LOG_TAG_0(log_tag_const_e_TWS);
S40_DEF_LOG_TAG_0(log_tag_const_i_AES);
S40_DEF_LOG_TAG_0(log_tag_const_i_APP_BLE);
S40_DEF_LOG_TAG_0(log_tag_const_i_AVCTP);
S40_DEF_LOG_TAG_0(log_tag_const_i_Analog);
S40_DEF_LOG_TAG_0(log_tag_const_i_CHARGE);
S40_DEF_LOG_TAG_0(log_tag_const_i_DEBUG);
S40_DEF_LOG_TAG_0(log_tag_const_i_DLOG);
S40_DEF_LOG_TAG_0(log_tag_const_i_GPADC);
S40_DEF_LOG_TAG_0(log_tag_const_i_HCI_LL);
S40_DEF_LOG_TAG_0(log_tag_const_i_HCI_LMP);
S40_DEF_LOG_TAG_0(log_tag_const_i_HCI_STD);
S40_DEF_LOG_TAG_0(log_tag_const_i_HEAP_MEM);
S40_DEF_LOG_TAG_0(log_tag_const_i_LE5_BB);
S40_DEF_LOG_TAG_0(log_tag_const_i_LE_BB);
S40_DEF_LOG_TAG_0(log_tag_const_i_LINK);
S40_DEF_LOG_TAG_0(log_tag_const_i_LL);
S40_DEF_LOG_TAG_0(log_tag_const_i_LL_ADV);
S40_DEF_LOG_TAG_0(log_tag_const_i_LL_BIS);
S40_DEF_LOG_TAG_0(log_tag_const_i_LL_CIS);
S40_DEF_LOG_TAG_0(log_tag_const_i_LL_E);
S40_DEF_LOG_TAG_0(log_tag_const_i_LL_EXT_ADV);
S40_DEF_LOG_TAG_0(log_tag_const_i_LL_EXT_INIT);
S40_DEF_LOG_TAG_0(log_tag_const_i_LL_EXT_SCAN);
S40_DEF_LOG_TAG_0(log_tag_const_i_LL_ISO);
S40_DEF_LOG_TAG_0(log_tag_const_i_LL_M);
S40_DEF_LOG_TAG_0(log_tag_const_i_LL_PADV);
S40_DEF_LOG_TAG_0(log_tag_const_i_LL_PHY);
S40_DEF_LOG_TAG_0(log_tag_const_i_LL_RL);
S40_DEF_LOG_TAG_0(log_tag_const_i_LL_S);
S40_DEF_LOG_TAG_0(log_tag_const_i_LL_SCAN);
S40_DEF_LOG_TAG_0(log_tag_const_i_LMP);
S40_DEF_LOG_TAG_0(log_tag_const_i_LP_TIMER);
S40_DEF_LOG_TAG_0(log_tag_const_i_PMU);
S40_DEF_LOG_TAG_0(log_tag_const_i_P_MEM);
S40_DEF_LOG_TAG_0(log_tag_const_i_P_MEM_C);
S40_DEF_LOG_TAG_0(log_tag_const_i_RF);
S40_DEF_LOG_TAG_0(log_tag_const_i_SYS_TMR);
S40_DEF_LOG_TAG_0(log_tag_const_i_TMR);
S40_DEF_LOG_TAG_0(log_tag_const_i_Thread);
S40_DEF_LOG_TAG_0(log_tag_const_i_VM);
S40_DEF_LOG_TAG_0(log_tag_const_i_V_MEM);
S40_DEF_LOG_TAG_0(log_tag_const_i_WKUP);
S40_DEF_LOG_TAG_0(log_tag_const_v_AVCTP);
S40_DEF_LOG_TAG_0(log_tag_const_v_BDMGR);
S40_DEF_LOG_TAG_0(log_tag_const_v_LINK);
S40_DEF_LOG_TAG_0(log_tag_const_v_LMP);
S40_DEF_LOG_TAG_0(log_tag_const_v_TWS_DATA_TRANS);
S40_DEF_LOG_TAG_0(log_tag_const_w_SYS_TMR);

/* --------------------------------------------------------------------------
 * 4. Deblobbed Boot, BLE Macro Trampoline & Platform Glue Callbacks
 * -------------------------------------------------------------------------- */

/* Expand ble_api.h macro for C callers declaring ble_op_multi_att_send_init() */
#undef ble_op_multi_att_send_init
void ble_op_multi_att_send_init(u8 *att_ram_addr, u32 att_ram_size, u16 att_payload_size)
{
    (void)ble_user_cmd_prepare(BLE_CMD_MULTI_ATT_SEND_INIT, 3,
                               att_ram_addr, (int)att_ram_size, (int)att_payload_size);
}

/* Replaces update.a boot-status check called by cpu.a(startup.S.o) */
__attribute__((weak)) u32 update_result_get(void)
{
    return 0u;
}

__attribute__((weak)) void lmp_ch_update_resume_hdl(void *priv)
{
    (void)priv;
}

__attribute__((weak)) u8 get_adkey_io(void)
{
    return 17u; /* IO_PORTB_01 = PB01 4-key resistor ladder */
}

__attribute__((weak)) void gpio_config_init(void) {}
__attribute__((weak)) void gpio_config_uninit(void) {}
__attribute__((weak)) void debug_uart_init(void) {}
__attribute__((weak)) void mem_unfree_dump(void) {}
__attribute__((weak)) int syscfg_tools_init(void) { return 0; }
__attribute__((weak)) int eSystemConfirmStopStatus(void) { return 1; }

__attribute__((weak)) void putbyte(char c)
{
    extern void s40_log(const char *fmt, ...);
    char buf[2] = {c, '\0'};
    s40_log("%s", buf);
}

__attribute__((weak)) void charge_event_to_user(u8 event)
{
    (void)event;
}

__attribute__((weak)) void bt_event_update_to_user(u8 *addr, u32 type, u8 event, u32 value)
{
    (void)addr;
    (void)type;
    (void)event;
    (void)value;
}

__attribute__((weak)) int a2dp_player_get_btaddr(u8 *btaddr)
{
    (void)btaddr;
    return 0;
}

/* USB CDC / Custom HID weak link hooks */
__attribute__((weak)) u32 cdc_read_data(u32 usb_id, u8 *buf, u32 len)
{
    (void)usb_id;
    (void)buf;
    (void)len;
    return 0u;
}

__attribute__((weak)) int cdc_write_data(u32 usb_id, u8 *buf, u32 len)
{
    (void)usb_id;
    (void)buf;
    return (int)len;
}

__attribute__((weak)) int custom_hid_tx_data(const u8 usb_id, const u8 *buffer, u32 len)
{
    (void)usb_id;
    (void)buffer;
    return (int)len;
}
