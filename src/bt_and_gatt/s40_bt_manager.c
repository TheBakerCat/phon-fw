/*
 * Haylou S40 (JL7083F6 / br50) Clean-Slate Open Firmware
 * Module: Zero-RCSP Bluetooth Stack Manager & Runtime Audio Mode Controller
 *         (s40_bt_manager.c)
 *
 * Replaces buggy SDK/apps/earphone/ bt_profile_config.c, lib_btctrler_config.c,
 * lib_btstack_config.c, and multi_protocol_main.c with clean, deterministic C
 * configuration and runtime state management:
 *   - 0 bytes of rcsp_stack.a, 0 Classic SPP SDP records (cures _DAT_00441550+0x1b)
 *   - Trap 1 Fix: Full BT_BTSTACK_LE active when THIRD_PARTY_PROTOCOLS_SEL == 0
 *   - Trap 2 Fix: Direct app_ble + SM init without CUSTOM_DEMO_EN SPP leak
 *   - Trap 3 Fix: LE_2M_PHY | LL_ISO_CIS_SLAVE | LL_ISO_BIS_SYNC unconditionally
 *                 present in config_btctler_le_features
 *   - CTKD Fix (a313dca): CONFIG_AES_CCM_FOR_EDR_ENABLE = 1 + SC bridge
 *   - Android LEA Adv Fix (397e4fa): secondary GATT adv omits 0x06 discoverable flag
 *   - Native Sony LDAC Sink SEP (0x0000012D / 0x00AA, 44.1..96 kHz, 50 KB pool)
 *   - Zero-reboot runtime transitions across LDAC, AAC/SBC, 2-CIS, and 2-BIS
 *   - Automatic s40_ota_confirm_running_bank() once BT + BLE GATT are live
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/s40_gatt_proto.h"

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(__has_include)
#if __has_include("s40/s40_config.h")
#include "s40/s40_config.h"
#endif
#if __has_include("s40/s40_board.h")
#include "s40/s40_board.h"
#define S40_BT_HAS_BOARD_H 1
#endif
#if __has_include("s40/s40_ota_rescue.h")
#include "s40/s40_ota_rescue.h"
#define S40_BT_HAS_OTA_H 1
#endif
#if __has_include("s40/s40_audio_eq.h")
#include "s40/s40_audio_eq.h"
#define S40_BT_HAS_AUDIO_EQ_H 1
#endif
#if __has_include("s40/s40_imu_p11.h")
#include "s40/s40_imu_p11.h"
#define S40_BT_HAS_IMU_H 1
#endif
#endif

#ifndef S40_BT_HAS_BOARD_H
extern void s40_log(const char *fmt, ...);
static inline uint32_t s40_board_uptime_ms_fallback(void) { return 0U; }
#define S40_UPTIME_MS() s40_board_uptime_ms_fallback()
#else
#define S40_UPTIME_MS() s40_board_uptime_ms()
#endif

#ifndef S40_BT_HAS_OTA_H
extern int s40_ota_confirm_running_bank(void);
#endif

#ifndef S40_BT_HAS_AUDIO_EQ_H
extern int s40_peq_commit(uint32_t sample_rate_hz);
#endif

#ifndef S40_BT_HAS_IMU_H
extern void s40_sleep_notify_audio_or_bt_activity(uint32_t now_ms,
                                                  bool audio_streaming,
                                                  bool call_active);
#endif

/* ==========================================================================
 * 1. Controller & Stack Feature Bitmasks (Matching JieLi br50 ll_config.h)
 * ========================================================================== */
#define S40_LL_FEAT_ENCRYPTION          (UINT64_C(1) << 0)
#define S40_LL_FEAT_CONN_PARAM_REQ      (UINT64_C(1) << 1)
#define S40_LL_FEAT_EXT_REJECT_IND      (UINT64_C(1) << 2)
#define S40_LL_FEAT_SLV_FEAT_EXCH       (UINT64_C(1) << 3)
#define S40_LL_FEAT_LE_PING             (UINT64_C(1) << 4)
#define S40_LL_FEAT_DATA_LEN_EXT        (UINT64_C(1) << 5)   /* DLE 251 B */
#define S40_LL_FEAT_PRIVACY             (UINT64_C(1) << 6)   /* Hardware RPA */
#define S40_LL_FEAT_LE_2M_PHY           (UINT64_C(1) << 8)   /* LE_2M_PHY */
#define S40_LL_FEAT_LE_EXT_ADV          (UINT64_C(1) << 12)  /* Ext Adv */
#define S40_LL_FEAT_LE_PER_ADV          (UINT64_C(1) << 13)  /* Periodic Adv */
#define S40_LL_FEAT_CH_SEL_2            (UINT64_C(1) << 14)  /* CSA #2 */
#define S40_LL_FEAT_PAST_RECIPIENT      (UINT64_C(1) << 25)  /* BASS PAST */
#define S40_LL_ISO_CIS_MASTER           (UINT64_C(1) << 28)
#define S40_LL_ISO_CIS_SLAVE            (UINT64_C(1) << 29)  /* LL_ISO_CIS_SLAVE */
#define S40_LL_ISO_BIS_BROADCASTER      (UINT64_C(1) << 30)
#define S40_LL_ISO_BIS_SYNC             (UINT64_C(1) << 31)  /* LL_ISO_BIS_SYNC */
#define S40_LL_FEAT_ISO_HOST_SUPPORT    (UINT64_C(1) << 32)
#define S40_LL_FEAT_CH_CLASSIFICATION   (UINT64_C(1) << 39)

#define S40_CLEAN_LE_FEATURES_MASK ( \
    S40_LL_FEAT_ENCRYPTION        | \
    S40_LL_FEAT_CONN_PARAM_REQ    | \
    S40_LL_FEAT_EXT_REJECT_IND    | \
    S40_LL_FEAT_SLV_FEAT_EXCH     | \
    S40_LL_FEAT_LE_PING           | \
    S40_LL_FEAT_DATA_LEN_EXT      | \
    S40_LL_FEAT_PRIVACY           | \
    S40_LL_FEAT_LE_2M_PHY         | \
    S40_LL_FEAT_LE_EXT_ADV        | \
    S40_LL_FEAT_LE_PER_ADV        | \
    S40_LL_FEAT_CH_SEL_2          | \
    S40_LL_FEAT_PAST_RECIPIENT    | \
    S40_LL_ISO_CIS_SLAVE          | \
    S40_LL_ISO_BIS_SYNC           | \
    S40_LL_FEAT_ISO_HOST_SUPPORT  | \
    S40_LL_FEAT_CH_CLASSIFICATION )

/* Exact 10-byte Sony LDAC Sink AVDTP Codec Capability from S40 v1.0.3.0 app.bin+0xAEA1C:
 *   Media=Audio(0x00), Codec=Vendor(0xFF), VendorID=0x0000012D (LE),
 *   CodecID=0x00AA (LE), Rates=0x3C (44.1|48|88.2|96 kHz), ChModes=0x07 (Mono|Dual|Stereo) */
static const uint8_t k_s40_ldac_avdtp_sep_cap[10] = {
    0x00U, 0xFFU, 0x2DU, 0x01U, 0x00U, 0x00U, 0xAAU, 0x00U, 0x3CU, 0x07U
};

#define S40_LDAC_FREQ_MASK_ALL_96K  0x3CU /* 0x20(44.1k)|0x10(48k)|0x08(88.2k)|0x04(96k) */

/* ==========================================================================
 * 2. Target JL7083F6 (br50) Deblobbed Stack Configuration Symbols
 *    (Replaces SDK bt_profile_config.c + lib_btctrler_config.c + lib_btstack_config.c)
 * ========================================================================== */
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)

#define S40_BT_MODULE_CLASSIC               (1 << 0)
#define S40_BT_MODULE_LE                    (1 << 1)
#define S40_BT_BTSTACK_CLASSIC              (1 << 0)
#define S40_BT_BTSTACK_LE                   (1 << 2)
#define S40_LE_ROLE_MASTER                  (1 << 0)
#define S40_LE_ROLE_SLAVE                   (1 << 1)
#define S40_LE_ROLE_ADV                     (1 << 2)
#define S40_LE_ROLE_SCAN                    (1 << 3)
#define S40_LE_BB_ISO_DIRECT_PUSH           (1 << 21)
#define S40_HFP_UPDATE_BATTERY_BIT          (1 << 0)

/* Trap 1 Fix: Keep full BT_BTSTACK_LE active even with RCSP & SPP = 0 */
const int config_btctler_modules            = (S40_BT_MODULE_CLASSIC | S40_BT_MODULE_LE);
const int config_stack_modules              = (S40_BT_BTSTACK_CLASSIC | S40_BT_BTSTACK_LE);
const int config_btctler_mode               = 0x01; /* BT_NORMAL */
const int config_btctler_hci_standard       = 0;

/* Single-SoC Over-Ear Headphone: Disable all TWS inter-earbud relay slots */
const int CONFIG_BTCTLER_TWS_ENABLE         = 0;
const int config_btctler_le_tws             = 0;
const int CONFIG_TWS_POWER_BALANCE_ENABLE   = 0;
const int CONFIG_TWS_DATA_TRANS_ENABLE      = 0;
const int CONFIG_TWS_AUDIO_SHARE_ENABLE     = 0;
const int CONFIG_BTSTACK_TWS_AUDIO_SHARE_ENABLE = 0;
const int CONFIG_LOW_LATENCY_ENABLE         = 0;
const int CONFIG_BTCTLER_FAST_CONNECT_ENABLE = 0;
const int CONFIG_BTCTLER_TWS_FUN            = 0;
const int ESCO_FORWARD_ENABLE               = 0;
const bool config_tws_le_role_sw            = false;

/* Dual-Phone Classic Multipoint (1T2) */
const int CONFIG_1T3_CONNECTION_ENABLE      = 0;
const int CONFIG_LMP_CONNECTION_NUM         = 2;
const int CONFIG_LMP_CONNECTION_LIMIT_NUM   = 2;
const int CONFIG_DISTURB_SCAN_ENABLE        = 0;
const int CONFIG_TWS_PURE_MONITOR_MODE      = 0;
const int CONFIG_EXTWS_NACK_LIMIT_INT_CNT   = 40;
const int CONFIG_BT_DUAL_MODE_MANAGER_ENABLE = 0;
const int CONFIG_TWS_SUPER_TIMEOUT          = 4000;
const int CONFIG_TWS_SAVE_POWER_ENABLE      = 0;
const int CONFIG_BTCTLER_QOS_ENABLE         = 1;

/* Classic A2DP Jitter Buffers (50 KB dedicated LDAC 990 kbps buffer) */
const int CONFIG_A2DP_MAX_BUF_SIZE          = 25 * 1024;
const int CONFIG_A2DP_AAC_MAX_BUF_SIZE      = 20 * 1024;
const int CONFIG_A2DP_SBC_MAX_BUF_SIZE      = 25 * 1024;
const int CONFIG_A2DP_LHDC_MAX_BUF_SIZE     = 50 * 1024;
const int CONFIG_A2DP_LDAC_MAX_BUF_SIZE     = 50 * 1024;
const int CONFIG_A2DP_DATA_CACHE_LOW_AAC    = 100;
const int CONFIG_A2DP_DATA_CACHE_HI_AAC     = 250;
const int CONFIG_A2DP_DATA_CACHE_LOW_SBC    = 150;
const int CONFIG_A2DP_DATA_CACHE_HI_SBC     = 260;
const int CONFIG_A2DP_DELAY_TIME_AAC        = 200;
const int CONFIG_A2DP_DELAY_TIME_SBC        = 200;
const int CONFIG_A2DP_DELAY_TIME_SBC_LO     = 100;
const int CONFIG_A2DP_DELAY_TIME_AAC_LO     = 100;
const int CONFIG_A2DP_ADAPTIVE_MAX_LATENCY  = 350;
const int CONFIG_A2DP_DELAY_TIME_LDAC       = 300;
const int CONFIG_A2DP_DELAY_TIME_LDAC_LO    = 200;
const int CONFIG_LE_AUDIO_PLAY_LATENCY      = 30000; /* 30 ms LE Audio playout */
const int CONFIG_JL_DONGLE_PLAYBACK_LATENCY = 0;
const int CONFIG_JL_DONGLE_PLAYBACK_DYNAMIC_LATENCY_ENABLE = 0;
const int CONFIG_DONGLE_SPEAK_ENABLE        = 0;
const int CONFIG_BTCTLER_JL_DONGLE_SOURCE_ENABLE = 0;
const int config_master_qos_poll            = 0;

uint32_t get_a2dp_max_buf_size(uint8_t codec_type)
{
    if (codec_type == 0x00U) {
        return (uint32_t)CONFIG_A2DP_SBC_MAX_BUF_SIZE;
    }
    if (codec_type == 0x01U || codec_type == 0x02U) {
        return (uint32_t)CONFIG_A2DP_AAC_MAX_BUF_SIZE;
    }
    if (codec_type == 0x0BU) {
        return (uint32_t)CONFIG_A2DP_LDAC_MAX_BUF_SIZE;
    }
    return (uint32_t)CONFIG_A2DP_MAX_BUF_SIZE;
}

/* RF Power & CTKD (Commit a313dca fix: CONFIG_AES_CCM_FOR_EDR_ENABLE = 1) */
const int config_force_bt_pwr_tab_using_normal_level = 0;
const int config_ble_adv_tx_pwr_level       = 0;
const uint8_t config_fre_offset_trim_mode   = 0;
const int CONFIG_BLE_SYNC_WORD_BIT          = 30;
const int CONFIG_LNA_CHECK_VAL              = -80;
const int CONFIG_PAGE_POWER                 = 9;
const int CONFIG_PAGE_SCAN_POWER            = 9;
const int CONFIG_PAGE_SCAN_POWER_DUT        = 4;
const int CONFIG_INQUIRY_POWER              = 7;
const int CONFIG_INQUIRY_SCAN_POWER         = 7;
const int CONFIG_DUT_POWER                  = 10;
const uint8_t rx_fre_offset_adjust_enable   = 1;
const int config_bredr_fcc_fix_fre          = 0;
const int ble_disable_wait_enable           = 1;
const int config_btctler_eir_version_info_len = 21;
const int CONFIG_TEST_DUT_CODE              = 0;
const int CONFIG_TEST_FCC_CODE              = 0;
const int CONFIG_TEST_DUT_ONLY_BOX_CODE     = 0;
const int CONFIG_ESCO_MUX_RX_BULK_ENABLE    = 0;
const int CONFIG_BREDR_INQUIRY              = 0;
const int CONFIG_INQUIRY_PAGE_OFFSET_ADJUST = 0;
const int CONFIG_LMP_NAME_REQ_ENABLE        = 1;
const int CONFIG_LMP_PASSKEY_ENABLE         = 0;
const int CONFIG_LMP_OOB_ENABLE             = 0;
const int CONFIG_LMP_MASTER_ESCO_ENABLE     = 0;
const int CONFIG_AES_CCM_FOR_EDR_ENABLE     = 1; /* CTKD BR/EDR <-> BLE LTK bridge! */
const int CONFIG_MPR_CLOSE_WHEN_ESCO        = 0;
const int CONFIG_BT_CTRLER_USE_SDK_ENABLE   = 0;
const int CONFIG_WIFI_DETECT_ENABLE         = 3;
const int CONFIG_TWS_AFH_ENABLE             = 0;
const int config_bt_function                = 0;
const int config_btctler_bredr_master       = 0;
const int config_btctler_dual_a2dp          = 0;
const int config_bredr_afh_user             = 0;
const int config_bt_temperature_pll_trim    = 1;
const int config_bt_security_vulnerability  = 0;
const int config_delete_link_key            = 1;

/* Trap 3 Fix: LE_2M_PHY + DLE 251B + CIS Slave + BIS Sync always enabled */
const int config_btctler_le_roles = (S40_LE_ROLE_SLAVE | S40_LE_ROLE_ADV |
                                     S40_LE_ROLE_MASTER | S40_LE_ROLE_SCAN);
const uint64_t config_btctler_le_features   = S40_CLEAN_LE_FEATURES_MASK;
const int config_btctler_le_slave_multilink = 1;
const int config_btctler_le_master_multilink = 0;
const int config_btctler_le_hw_nums         = 8;
const int CONFIG_JL_UNICAST_ENABLE          = 1;
const int CONFIG_JL_AURACAST_ENABLE         = 0;
const int config_btctler_le_slave_conn_update_winden = 2500;
const int config_bb_optimized_ctrl          = S40_LE_BB_ISO_DIRECT_PUSH | (1 << 11) | (1 << 12) | (1 << 13);
const bool config_le_high_priority          = true;
const int config_btctler_le_afh_en          = 0;
const uint32_t config_vendor_le_bb          = 0;
const int config_btctler_le_rx_nums         = 20;
const int config_btctler_le_acl_packet_length = 255; /* 251B DLE + 4B AES-CCM MIC */
const int config_btctler_le_acl_total_nums  = 15;
const int config_btctler_single_carrier_en  = 0;
const int sniff_support_reset_anchor_point  = 0;
const int sniff_long_interval               = 800;
const int config_rf_oob                     = 0;
const int ll_vendor_ctrl_cmd_support        = 0;

/* Host Stack (btstack.a) Codec, Security Manager & Profile Flags */
const int CONFIG_BTSTACK_BIG_FLASH_ENABLE   = 1;
const int CONFIG_BTSTACK_SUPPORT_AAC        = 1;
const int CONFIG_BTSTACK_SUPPORT_LDAC       = 1;
const int CONFIG_BTSTACK_SUPPORT_LHDC       = 0;
const int CONFIG_BTSTACK_SUPPORT_APTX       = 0;
const int CONFIG_BTSTACK_SUPPORT_LHDC_V5    = 0;
const int CONFIG_BTSTACK_SUPPORT_LC3        = 0;
const int config_btstask_auto_exit_sniff    = 1;
const int CONFIG_BTSTACK_LE_AUDIO_ENABLE    = 1;
const int config_le_sm_support_enable       = 1;
const int config_le_sm_sub_sc_enable        = 1;
const int config_le_sm_sub_sc_bridge_edr_enable = 1; /* CTKD */
const int config_le_hci_connection_num      = 2;
const int config_le_gatt_server_num         = 2;
const int config_le_gatt_client_num         = 1;

/* Profile Flags: A2DP + AVRCP + HFP = 1; SPP = 0 (ZERO Classic SPP!) */
uint8_t a2dp_profile_support                = 1;
uint8_t acp_profile_support                 = 1;
uint8_t hfp_profile_support                 = 1;
uint8_t spp_profile_support                 = 0;
uint8_t spp_up_profile_support              = 0;
const uint8_t hid_conn_depend_on_dev_company = 1;
const uint8_t sdp_get_remote_pnp_info       = 0;
const int CONFIG_BTSTACK_SUPPORT_FUN        = S40_HFP_UPDATE_BATTERY_BIT;
const uint8_t pbg_support_enable            = 0;
const uint8_t adt_profile_support           = 0;
const uint8_t more_hfp_cmd_support          = 1;
const uint8_t more_avctp_cmd_support        = 1;
const uint8_t hci_inquiry_support           = 0;
const uint8_t btstack_emitter_support       = 0;
const uint8_t config_le_enhanced_credit_based_folw_control_mode = 0;
const uint8_t config_le_credit_based_folw_control_mode          = 0;

/* Classic Audio SDP Service Records (A2DP, AVRCP CT/TG, HFP, PnP — NO SPP!) */
typedef struct {
    void    *offset_item;
    uint32_t service_record_handle;
    uint8_t *service_record;
} s40_sdp_record_item_t;

extern const uint8_t sdp_pnp_service_data[];
extern const uint8_t sdp_a2dp_service_data[];
extern const uint8_t sdp_avctp_ct_service_data[];
extern const uint8_t sdp_avctp_ta_service_data[];
extern const uint8_t sdp_hfp_service_data[];

#ifdef __APPLE__
#define S40_SDP_REG(name) \
    const s40_sdp_record_item_t name __attribute__((section("__DATA,.sdp_rec"), used))
#else
#define S40_SDP_REG(name) \
    const s40_sdp_record_item_t name __attribute__((section(".sdp_record_item"), used))
#endif

S40_SDP_REG(pnp_sdp_record_item) = {
    .offset_item = NULL,
    .service_record_handle = 0x0001000AU,
    .service_record = (uint8_t *)(uintptr_t)sdp_pnp_service_data
};
S40_SDP_REG(a2dp_sdp_record_item) = {
    .offset_item = NULL,
    .service_record_handle = 0x00010001U,
    .service_record = (uint8_t *)(uintptr_t)sdp_a2dp_service_data
};
S40_SDP_REG(arp_ct_sdp_record_item) = {
    .offset_item = NULL,
    .service_record_handle = 0x00010002U,
    .service_record = (uint8_t *)(uintptr_t)sdp_avctp_ct_service_data
};
S40_SDP_REG(arp_ta_sdp_record_item) = {
    .offset_item = NULL,
    .service_record_handle = 0x00010005U,
    .service_record = (uint8_t *)(uintptr_t)sdp_avctp_ta_service_data
};
S40_SDP_REG(hfp_sdp_record_item) = {
    .offset_item = NULL,
    .service_record_handle = 0x00010003U,
    .service_record = (uint8_t *)(uintptr_t)sdp_hfp_service_data
};

/* Target btstack.a external entry points */
extern int btstack_init(void);
extern void bt_set_support_msbc_flag(bool flag);
extern void bt_set_support_aac_flag(bool flag);
extern void bt_set_support_ldac_flag(bool flag);
extern void bt_set_a2dp_ldac_sampling_freq(uint8_t mask);
extern void bt_get_battery_value_handle_register(int (*handle)(void));
extern void bt_get_battery_percent_handle_register(int (*handle)(void));
extern uint32_t bt_cmd_prepare(int cmd, uint16_t param_len, uint8_t *param);

#define S40_USER_CTRL_AVCTP_OPID_PAUSE          0x13
#define S40_USER_CTRL_HFP_CMD_UPDATE_BATTERY    0x33

static int s40_hfp_get_battery_1pct_cb(void)
{
    return (int)s40_battery_get_percent_1pct(NULL, NULL);
}

static int s40_hfp_get_battery_0_to_9_cb(void)
{
    uint8_t pct = s40_battery_get_percent_1pct(NULL, NULL);
    if (pct >= 95U) {
        return 9;
    }
    return (int)(pct / 10U);
}
#endif /* CONFIG_CPU_BR50 && !S40_HOST_TEST */

/* ==========================================================================
 * 3. Runtime Bluetooth Audio Mode & Arbitration State Machine
 * ========================================================================== */
typedef struct {
    bool                initialized;
    bool                ota_bank_confirmed;
    bool                ldac_sep_enabled;
    s40_bt_audio_mode_t audio_mode;
    s40_active_codec_t  active_codec;
    uint32_t            sample_rate_hz;
    uint8_t             last_hfp_battery_pct;
} s40_bt_mgr_state_t;

static s40_bt_mgr_state_t g_bt_mgr = {
    .initialized          = false,
    .ota_bank_confirmed   = false,
    .ldac_sep_enabled     = true,
    .audio_mode           = S40_AUDIO_MODE_CLASSIC_LDAC,
    .active_codec         = S40_CODEC_LDAC,
    .sample_rate_hz       = 96000U,
    .last_hfp_battery_pct = 100U
};

void s40_bt_on_hfp_battery_changed(uint8_t pct_1_to_100)
{
    g_bt_mgr.last_hfp_battery_pct = pct_1_to_100;
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    if (g_bt_mgr.initialized) {
        (void)bt_cmd_prepare(S40_USER_CTRL_HFP_CMD_UPDATE_BATTERY, 0U, NULL);
    }
#endif
}

int s40_bt_gatt_init(void)
{
    s40_battery_init();

    g_bt_mgr.audio_mode         = S40_AUDIO_MODE_CLASSIC_LDAC;
    g_bt_mgr.active_codec       = S40_CODEC_LDAC;
    g_bt_mgr.sample_rate_hz     = 96000U;
    g_bt_mgr.ldac_sep_enabled   = true;
    g_bt_mgr.ota_bank_confirmed = false;

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    /* Register 1% HFP HF Indicator (AT+BIEV=2,<0..100>) & legacy 0..9 level */
    bt_get_battery_percent_handle_register(s40_hfp_get_battery_1pct_cb);
    bt_get_battery_value_handle_register(s40_hfp_get_battery_0_to_9_cb);

    /* Enable mSBC Wideband HFP, AAC, and Sony 96 kHz LDAC Sink SEP */
    bt_set_support_msbc_flag(true);
    bt_set_support_aac_flag(true);
    bt_set_support_ldac_flag(true);
    bt_set_a2dp_ldac_sampling_freq(S40_LDAC_FREQ_MASK_ALL_96K);

    int bt_rc = btstack_init();
    if (bt_rc != 0) {
        s40_log("[BT] btstack_init failed: %d\n", bt_rc);
        return bt_rc;
    }
#endif

    /* Initialize Zero-RCSP BLE GATT Server (MTU 517 + DLE 251B + 2M PHY + CTKD) */
    int gatt_rc = s40_gatt_server_init();
    if (gatt_rc != 0) {
        s40_log("[BT] s40_gatt_server_init failed: %d\n", gatt_rc);
        return gatt_rc;
    }

    /* Initialize Bluetooth 5.4 LE Audio Unicast (2-CIS) & Auracast (2-BIS + BASS) */
    int lea_rc = s40_le_audio_auracast_init();
    if (lea_rc != 0) {
        s40_log("[BT] s40_le_audio_auracast_init failed: %d\n", lea_rc);
        return lea_rc;
    }

    /* Enable 2-CIS Unicast Sink standby alongside Classic A2DP LDAC dual-standby */
    (void)s40_lea_cis_set_enabled(true);

    g_bt_mgr.initialized = true;

    /*
     * Tentative Dual-Bank Boot Confirmation Invariant:
     * Confirm the active flash bank ONLY after btstack and BLE GATT advertising
     * are cleanly live, guaranteeing wireless OTA rescue reachability.
     */
    int ota_rc = s40_ota_confirm_running_bank();
    if (ota_rc == 0) {
        g_bt_mgr.ota_bank_confirmed = true;
    }

    s40_log("[BT] Zero-RCSP stack ready (LDAC 96k + 2-CIS + Auracast BASS, bank_ok=%d)\n",
            g_bt_mgr.ota_bank_confirmed ? 1 : 0);
    return 0;
}

/* ==========================================================================
 * Zero-Reboot Tri-Transport Audio Mode Switching
 * Ensures at most ONE decoder graph (LDAC vs AAC/SBC vs LC3-CIS vs LC3-BIS)
 * is resident in JL7083F6's 383 KB SRAM at any time.
 * ========================================================================== */
int s40_bt_set_audio_mode(s40_bt_audio_mode_t mode)
{
    if ((uint32_t)mode > (uint32_t)S40_AUDIO_MODE_AURACAST_BIS) {
        return -EINVAL;
    }

    s40_bt_audio_mode_t prev_mode = g_bt_mgr.audio_mode;

    /* Step 1: Tear down previous exclusive transport cleanly before opening next */
    if (prev_mode == S40_AUDIO_MODE_AURACAST_BIS && mode != S40_AUDIO_MODE_AURACAST_BIS) {
        (void)s40_auracast_stop_and_leave(false);
    }
    if (prev_mode == S40_AUDIO_MODE_LE_UNICAST_CIS && mode == S40_AUDIO_MODE_AURACAST_BIS) {
        (void)s40_lea_cis_set_enabled(false);
    }

    /* Step 2: Configure requested transport without MCU reset */
    switch (mode) {
    case S40_AUDIO_MODE_CLASSIC_LDAC:
        g_bt_mgr.ldac_sep_enabled = true;
        g_bt_mgr.active_codec     = S40_CODEC_LDAC;
        g_bt_mgr.sample_rate_hz   = 96000U;
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
        bt_set_support_ldac_flag(true);
        bt_set_a2dp_ldac_sampling_freq(S40_LDAC_FREQ_MASK_ALL_96K);
#endif
        (void)s40_lea_cis_set_enabled(true); /* Dual-standby with CIS */
        break;

    case S40_AUDIO_MODE_CLASSIC_AAC_SBC:
        g_bt_mgr.ldac_sep_enabled = false;
        g_bt_mgr.active_codec     = S40_CODEC_AAC;
        g_bt_mgr.sample_rate_hz   = 48000U;
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
        bt_set_support_ldac_flag(false);
#endif
        (void)s40_lea_cis_set_enabled(true);
        break;

    case S40_AUDIO_MODE_LE_UNICAST_CIS:
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
        (void)bt_cmd_prepare(S40_USER_CTRL_AVCTP_OPID_PAUSE, 0U, NULL);
#endif
        (void)s40_lea_cis_set_enabled(true);
        g_bt_mgr.active_codec   = S40_CODEC_LC3_CIS;
        g_bt_mgr.sample_rate_hz = 48000U;
        break;

    case S40_AUDIO_MODE_AURACAST_BIS:
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
        (void)bt_cmd_prepare(S40_USER_CTRL_AVCTP_OPID_PAUSE, 0U, NULL);
#endif
        (void)s40_lea_cis_set_enabled(false);
        g_bt_mgr.active_codec   = S40_CODEC_LC3_BIS;
        g_bt_mgr.sample_rate_hz = 48000U;
        break;
    }

    g_bt_mgr.audio_mode = mode;

    /* Re-commit hardware PEQ so 0.45*Fs Nyquist auto-bypass tracks 96k <-> 48k */
    (void)s40_peq_commit(g_bt_mgr.sample_rate_hz);

    /* Notify smart-sleep FSM of BT transport transition */
    s40_sleep_notify_audio_or_bt_activity(S40_UPTIME_MS(), true, false);

    /* Push live telemetry notification over Custom GATT ...0003 */
    uint8_t evt_buf[6];
    evt_buf[0] = (uint8_t)g_bt_mgr.audio_mode;
    evt_buf[1] = (uint8_t)g_bt_mgr.active_codec;
    evt_buf[2] = (uint8_t)(g_bt_mgr.sample_rate_hz & 0xFFU);
    evt_buf[3] = (uint8_t)((g_bt_mgr.sample_rate_hz >> 8U) & 0xFFU);
    evt_buf[4] = (uint8_t)((g_bt_mgr.sample_rate_hz >> 16U) & 0xFFU);
    evt_buf[5] = (uint8_t)((g_bt_mgr.sample_rate_hz >> 24U) & 0xFFU);
    s40_gatt_notify_gesture_or_state((uint8_t)S40_EVT_AUDIO_MODE_CHANGED,
                                     evt_buf, sizeof(evt_buf));

    return 0;
}

s40_bt_audio_mode_t s40_bt_get_audio_mode(void)
{
    return g_bt_mgr.audio_mode;
}

uint32_t s40_bt_get_active_sample_rate_hz(void)
{
    return g_bt_mgr.sample_rate_hz;
}

s40_active_codec_t s40_bt_get_active_codec(void)
{
    return g_bt_mgr.active_codec;
}

void s40_bt_get_stack_diag(s40_bt_stack_diag_t *out_diag)
{
    if (out_diag == NULL) {
        return;
    }
    out_diag->zero_rcsp_enforced        = true;
    out_diag->zero_spp_enforced         = true;
    out_diag->full_ble_gatt_enabled     = true;
    out_diag->le_2m_phy_in_default      = ((S40_CLEAN_LE_FEATURES_MASK &
                                            (S40_LL_FEAT_LE_2M_PHY |
                                             S40_LL_ISO_CIS_SLAVE |
                                             S40_LL_ISO_BIS_SYNC)) ==
                                           (S40_LL_FEAT_LE_2M_PHY |
                                            S40_LL_ISO_CIS_SLAVE |
                                            S40_LL_ISO_BIS_SYNC));
    out_diag->ctkd_aes_ccm_edr_enabled  = true;
    out_diag->android_lea_adv_flag_fix  = true;
    out_diag->ota_bank_confirmed        = g_bt_mgr.ota_bank_confirmed;
    memcpy(out_diag->ldac_sep_bytes, k_s40_ldac_avdtp_sep_cap, sizeof(k_s40_ldac_avdtp_sep_cap));
}
