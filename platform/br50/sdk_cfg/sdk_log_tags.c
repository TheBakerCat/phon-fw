/*
 * LTO Dead-Log-Elimination Tag Constants & Minimal Platform Link Glue
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_config.h"
#include "system/includes.h"
#include "s40/hal/usb.h"

#define S40_DEF_LOG_TAG_0(sym) \
    const char sym __attribute__((section(".LOG_TAG_CONST"))) = 0

S40_DEF_LOG_TAG_0(log_tag_const_c_CHARGE);
S40_DEF_LOG_TAG_0(log_tag_const_c_USB);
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
S40_DEF_LOG_TAG_0(log_tag_const_d_USB);
S40_DEF_LOG_TAG_0(log_tag_const_d_VM);
S40_DEF_LOG_TAG_0(log_tag_const_d_WKUP);
S40_DEF_LOG_TAG_0(log_tag_const_e_APP_BLE);
S40_DEF_LOG_TAG_0(log_tag_const_e_Analog);
S40_DEF_LOG_TAG_0(log_tag_const_e_ANC_DB);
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
S40_DEF_LOG_TAG_0(log_tag_const_e_USB);
S40_DEF_LOG_TAG_0(log_tag_const_i_AES);
S40_DEF_LOG_TAG_0(log_tag_const_i_APP_BLE);
S40_DEF_LOG_TAG_0(log_tag_const_i_AVCTP);
S40_DEF_LOG_TAG_0(log_tag_const_i_Analog);
S40_DEF_LOG_TAG_0(log_tag_const_i_ANC_DB);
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
S40_DEF_LOG_TAG_0(log_tag_const_i_USB);
S40_DEF_LOG_TAG_0(log_tag_const_i_VM);
S40_DEF_LOG_TAG_0(log_tag_const_i_V_MEM);
S40_DEF_LOG_TAG_0(log_tag_const_i_WKUP);
S40_DEF_LOG_TAG_0(log_tag_const_v_AVCTP);
S40_DEF_LOG_TAG_0(log_tag_const_v_BDMGR);
S40_DEF_LOG_TAG_0(log_tag_const_v_LINK);
S40_DEF_LOG_TAG_0(log_tag_const_v_LMP);
S40_DEF_LOG_TAG_0(log_tag_const_v_TWS_DATA_TRANS);
S40_DEF_LOG_TAG_0(log_tag_const_v_USB);
S40_DEF_LOG_TAG_0(log_tag_const_w_SYS_TMR);
S40_DEF_LOG_TAG_0(log_tag_const_w_USB);

void s40_br50_log_tags_anchor(void) {}

__attribute__((weak)) u32 update_result_get(void) { return 0u; }
__attribute__((weak)) void lmp_ch_update_resume_hdl(void *priv) { (void)priv; }
__attribute__((weak)) u8 get_adkey_io(void) { return 17u; /* IO_PORTB_01 */ }
__attribute__((weak)) void gpio_config_init(void) {}
__attribute__((weak)) void gpio_config_uninit(void) {}
__attribute__((weak)) void debug_uart_init(void) {}
__attribute__((weak)) void mem_unfree_dump(void) {}
__attribute__((weak)) int syscfg_tools_init(void) { return 0; }
__attribute__((weak)) int eSystemConfirmStopStatus(void) { return 1; }
__attribute__((weak)) void charge_event_to_user(u8 event) { (void)event; }
__attribute__((weak)) void uartSendData(void *buf, u16 len) { (void)buf; (void)len; }

__attribute__((weak)) void putbyte(char c)
{
    (void)c;
}
