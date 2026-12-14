/*
 * LTO Dead-Log-Elimination Tag Constants & Minimal Platform Link Glue
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_config.h"
#include "system/includes.h"
#include "phon/hal/usb.h"

#define PHON_DEF_LOG_TAG_0(sym) \
    const char sym __attribute__((section(".LOG_TAG_CONST"))) = 0

PHON_DEF_LOG_TAG_0(log_tag_const_c_CHARGE);
PHON_DEF_LOG_TAG_0(log_tag_const_c_USB);
PHON_DEF_LOG_TAG_0(log_tag_const_d_AVCTP);
PHON_DEF_LOG_TAG_0(log_tag_const_d_BDMGR);
PHON_DEF_LOG_TAG_0(log_tag_const_d_CHARGE);
PHON_DEF_LOG_TAG_0(log_tag_const_d_CLOCK);
PHON_DEF_LOG_TAG_0(log_tag_const_d_HCI_STD);
PHON_DEF_LOG_TAG_0(log_tag_const_d_LE_BB);
PHON_DEF_LOG_TAG_0(log_tag_const_d_LINK);
PHON_DEF_LOG_TAG_0(log_tag_const_d_LL);
PHON_DEF_LOG_TAG_0(log_tag_const_d_LL_E);
PHON_DEF_LOG_TAG_0(log_tag_const_d_LL_EXT_ADV);
PHON_DEF_LOG_TAG_0(log_tag_const_d_LL_ISO);
PHON_DEF_LOG_TAG_0(log_tag_const_d_LL_PHY);
PHON_DEF_LOG_TAG_0(log_tag_const_d_LMP);
PHON_DEF_LOG_TAG_0(log_tag_const_d_LP_TIMER);
PHON_DEF_LOG_TAG_0(log_tag_const_d_PMU);
PHON_DEF_LOG_TAG_0(log_tag_const_d_P_MEM_C);
PHON_DEF_LOG_TAG_0(log_tag_const_d_SYS_TMR);
PHON_DEF_LOG_TAG_0(log_tag_const_d_USB);
PHON_DEF_LOG_TAG_0(log_tag_const_d_VM);
PHON_DEF_LOG_TAG_0(log_tag_const_d_WKUP);
PHON_DEF_LOG_TAG_0(log_tag_const_e_APP_BLE);
PHON_DEF_LOG_TAG_0(log_tag_const_e_Analog);
PHON_DEF_LOG_TAG_0(log_tag_const_e_ANC_DB);
PHON_DEF_LOG_TAG_0(log_tag_const_e_DLOG);
PHON_DEF_LOG_TAG_0(log_tag_const_e_GPADC);
PHON_DEF_LOG_TAG_0(log_tag_const_e_GPIO);
PHON_DEF_LOG_TAG_0(log_tag_const_e_HCI_LL);
PHON_DEF_LOG_TAG_0(log_tag_const_e_HCI_STD);
PHON_DEF_LOG_TAG_0(log_tag_const_e_HEAP_MEM);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LE5_BB);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LE_BB);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LL);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LL_ADV);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LL_BIS);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LL_CIS);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LL_EXT_ADV);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LL_EXT_INIT);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LL_EXT_SCAN);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LL_INIT);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LL_ISO);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LL_PADV);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LL_PHY);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LL_RL);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LL_SCAN);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LMP);
PHON_DEF_LOG_TAG_0(log_tag_const_e_LP_TIMER);
PHON_DEF_LOG_TAG_0(log_tag_const_e_PMU);
PHON_DEF_LOG_TAG_0(log_tag_const_e_P_MEM);
PHON_DEF_LOG_TAG_0(log_tag_const_e_P_MEM_C);
PHON_DEF_LOG_TAG_0(log_tag_const_e_TWS);
PHON_DEF_LOG_TAG_0(log_tag_const_e_USB);
PHON_DEF_LOG_TAG_0(log_tag_const_i_AES);
PHON_DEF_LOG_TAG_0(log_tag_const_i_APP_BLE);
PHON_DEF_LOG_TAG_0(log_tag_const_i_AVCTP);
PHON_DEF_LOG_TAG_0(log_tag_const_i_Analog);
PHON_DEF_LOG_TAG_0(log_tag_const_i_ANC_DB);
PHON_DEF_LOG_TAG_0(log_tag_const_i_CHARGE);
PHON_DEF_LOG_TAG_0(log_tag_const_i_DEBUG);
PHON_DEF_LOG_TAG_0(log_tag_const_i_DLOG);
PHON_DEF_LOG_TAG_0(log_tag_const_i_GPADC);
PHON_DEF_LOG_TAG_0(log_tag_const_i_HCI_LL);
PHON_DEF_LOG_TAG_0(log_tag_const_i_HCI_LMP);
PHON_DEF_LOG_TAG_0(log_tag_const_i_HCI_STD);
PHON_DEF_LOG_TAG_0(log_tag_const_i_HEAP_MEM);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LE5_BB);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LE_BB);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LINK);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LL);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LL_ADV);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LL_BIS);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LL_CIS);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LL_E);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LL_EXT_ADV);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LL_EXT_INIT);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LL_EXT_SCAN);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LL_ISO);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LL_M);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LL_PADV);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LL_PHY);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LL_RL);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LL_S);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LL_SCAN);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LMP);
PHON_DEF_LOG_TAG_0(log_tag_const_i_LP_TIMER);
PHON_DEF_LOG_TAG_0(log_tag_const_i_PMU);
PHON_DEF_LOG_TAG_0(log_tag_const_i_P_MEM);
PHON_DEF_LOG_TAG_0(log_tag_const_i_P_MEM_C);
PHON_DEF_LOG_TAG_0(log_tag_const_i_RF);
PHON_DEF_LOG_TAG_0(log_tag_const_i_SYS_TMR);
PHON_DEF_LOG_TAG_0(log_tag_const_i_TMR);
PHON_DEF_LOG_TAG_0(log_tag_const_i_Thread);
PHON_DEF_LOG_TAG_0(log_tag_const_i_USB);
PHON_DEF_LOG_TAG_0(log_tag_const_i_VM);
PHON_DEF_LOG_TAG_0(log_tag_const_i_V_MEM);
PHON_DEF_LOG_TAG_0(log_tag_const_i_WKUP);
PHON_DEF_LOG_TAG_0(log_tag_const_v_AVCTP);
PHON_DEF_LOG_TAG_0(log_tag_const_v_BDMGR);
PHON_DEF_LOG_TAG_0(log_tag_const_v_LINK);
PHON_DEF_LOG_TAG_0(log_tag_const_v_LMP);
PHON_DEF_LOG_TAG_0(log_tag_const_v_TWS_DATA_TRANS);
PHON_DEF_LOG_TAG_0(log_tag_const_v_USB);
PHON_DEF_LOG_TAG_0(log_tag_const_w_SYS_TMR);
PHON_DEF_LOG_TAG_0(log_tag_const_w_USB);

void phon_br50_log_tags_anchor(void) {}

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
