/*
 * JL7083F6 (br50) Zero-RCSP, Zero-SPP Bluetooth 5.4 Controller & Stack Config
 *
 * Configures Classic Dual-Conn + LDAC 96k (50 KB buffer), LE 2M PHY + DLE 251B,
 * Stereo 2-CIS Unicast + 2-BIS Auracast Sync, CTKD, Classic SDP, and BTIF @ 0x1FD000.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_config.h"
#include "system/includes.h"
#include "syscfg_id.h"
#include "btstack/le/ble_api.h"

/* BLE 5.4 GATT + LE Audio CIS/BIS features; omit bit 1 (LL_FEAT_CONN_PARAM_REQ_PROC)
 * since btstack does not reply to LL_CONNECTION_PARAM_REQ. */
#define PHON_CLEAN_LE_FEATURES_MASK ( \
    (UINT64_C(1) << 0)  | (UINT64_C(1) << 5)  | (UINT64_C(1) << 8)  | \
    (UINT64_C(1) << 12) | (UINT64_C(1) << 14) | (UINT64_C(1) << 25) | \
    (UINT64_C(1) << 29) | (UINT64_C(1) << 31) | (UINT64_C(1) << 32) | \
    (UINT64_C(1) << 36) | (UINT64_C(1) << 39) )

/* 1. Controller & Stack Modules: Full Classic + LE active with ZERO RCSP/SPP */
const int config_btctler_modules                        = 0x03; /* CLASSIC | LE */
const int config_stack_modules                          = 0x05; /* BTSTACK_CLASSIC | BTSTACK_LE */
const int config_btctler_mode                           = 0x01; /* BT_NORMAL */
const int config_btctler_hci_standard                   = 0;

/* 2. Single-SoC Over-Ear Headphone: Disable all TWS inter-earbud relay slots */
const int CONFIG_BTCTLER_TWS_ENABLE                     = 0;
const int config_btctler_le_tws                         = 0;
const int CONFIG_TWS_POWER_BALANCE_ENABLE               = 0;
const int CONFIG_TWS_DATA_TRANS_ENABLE                  = 0;
const int CONFIG_TWS_AUDIO_SHARE_ENABLE                 = 0;
const int CONFIG_BTSTACK_TWS_AUDIO_SHARE_ENABLE         = 0;
const int CONFIG_LOW_LATENCY_ENABLE                     = 0;
const int CONFIG_BTCTLER_FAST_CONNECT_ENABLE            = 0;
const int CONFIG_BTCTLER_TWS_FUN                        = 0;
const int ESCO_FORWARD_ENABLE                           = 0;
const bool config_tws_le_role_sw                        = false;

/* 3. Dual-Phone Classic Multipoint (1T2) & 50 KB LDAC Jitter Buffer */
const int CONFIG_1T3_CONNECTION_ENABLE                  = 0;
const int CONFIG_LMP_CONNECTION_NUM                     = 2;
const int CONFIG_LMP_CONNECTION_LIMIT_NUM               = 2;
const int CONFIG_DISTURB_SCAN_ENABLE                    = 0;
const int CONFIG_TWS_PURE_MONITOR_MODE                  = 0;
const int CONFIG_EXTWS_NACK_LIMIT_INT_CNT               = 40;
const int CONFIG_BT_DUAL_MODE_MANAGER_ENABLE            = 0;
const int CONFIG_TWS_SUPER_TIMEOUT                      = 4000;
const int CONFIG_TWS_SAVE_POWER_ENABLE                  = 0;
const int CONFIG_BTCTLER_QOS_ENABLE                     = 1;

const int CONFIG_A2DP_MAX_BUF_SIZE                      = 14 * 1024;
const int CONFIG_A2DP_AAC_MAX_BUF_SIZE                  = 12 * 1024;
const int CONFIG_A2DP_SBC_MAX_BUF_SIZE                  = 14 * 1024;
const int CONFIG_A2DP_LHDC_MAX_BUF_SIZE                 = 28 * 1024;
const int CONFIG_A2DP_LDAC_MAX_BUF_SIZE                 = 28 * 1024;
const int CONFIG_A2DP_DATA_CACHE_LOW_AAC                = 100;
const int CONFIG_A2DP_DATA_CACHE_HI_AAC                 = 250;
const int CONFIG_A2DP_DATA_CACHE_LOW_SBC                = 150;
const int CONFIG_A2DP_DATA_CACHE_HI_SBC                 = 260;
const int CONFIG_A2DP_DELAY_TIME_AAC                    = 160;
const int CONFIG_A2DP_DELAY_TIME_SBC                    = 180;
const int CONFIG_A2DP_DELAY_TIME_SBC_LO                 = 100;
const int CONFIG_A2DP_DELAY_TIME_AAC_LO                 = 100;
const int CONFIG_A2DP_ADAPTIVE_MAX_LATENCY              = 300;
const int CONFIG_A2DP_DELAY_TIME_LDAC                   = 200;
const int CONFIG_A2DP_DELAY_TIME_LDAC_LO                = 140;
const int CONFIG_LE_AUDIO_PLAY_LATENCY                  = 30000;
const int CONFIG_JL_DONGLE_PLAYBACK_LATENCY             = 0;
const int CONFIG_JL_DONGLE_PLAYBACK_DYNAMIC_LATENCY_ENABLE = 0;
const int CONFIG_DONGLE_SPEAK_ENABLE                    = 0;
const int CONFIG_BTCTLER_JL_DONGLE_SOURCE_ENABLE        = 0;
const int config_master_qos_poll                        = 0;

uint32_t get_a2dp_max_buf_size(uint8_t codec_type)
{
    if (codec_type == 0x00u) { return (uint32_t)CONFIG_A2DP_SBC_MAX_BUF_SIZE; }
    if (codec_type == 0x01u || codec_type == 0x02u) { return (uint32_t)CONFIG_A2DP_AAC_MAX_BUF_SIZE; }
    if (codec_type == 0x0Bu) { return (uint32_t)CONFIG_A2DP_LDAC_MAX_BUF_SIZE; }
    return (uint32_t)CONFIG_A2DP_MAX_BUF_SIZE;
}

/* 4. RF power, LE 2M PHY, CIS slave and BIS sync */
const int config_force_bt_pwr_tab_using_normal_level    = 0;
const int config_ble_adv_tx_pwr_level                   = 0;
const uint8_t config_fre_offset_trim_mode               = 0;
const int CONFIG_BLE_SYNC_WORD_BIT                      = 30;
const int CONFIG_LNA_CHECK_VAL                          = -80;
const int CONFIG_PAGE_POWER                             = 9;
const int CONFIG_PAGE_SCAN_POWER                        = 9;
const int CONFIG_PAGE_SCAN_POWER_DUT                    = 4;
const int CONFIG_INQUIRY_POWER                          = 7;
const int CONFIG_INQUIRY_SCAN_POWER                     = 7;
const int CONFIG_DUT_POWER                              = 10;
const uint8_t rx_fre_offset_adjust_enable               = 1;
const int config_bredr_fcc_fix_fre                      = 0;
const int ble_disable_wait_enable                       = 1;
const int config_btctler_eir_version_info_len           = 21;
const int CONFIG_TEST_DUT_CODE                          = 0;
const int CONFIG_TEST_FCC_CODE                          = 0;
const int CONFIG_TEST_DUT_ONLY_BOX_CODE                 = 0;
const int CONFIG_ESCO_MUX_RX_BULK_ENABLE                = 0;
const int CONFIG_BREDR_INQUIRY                          = 0;
const int CONFIG_INQUIRY_PAGE_OFFSET_ADJUST             = 0;
const int CONFIG_LMP_NAME_REQ_ENABLE                    = 1;
const int CONFIG_LMP_PASSKEY_ENABLE                     = 0;
const int CONFIG_LMP_OOB_ENABLE                         = 0;
const int CONFIG_LMP_MASTER_ESCO_ENABLE                 = 0;
const int CONFIG_AES_CCM_FOR_EDR_ENABLE                 = 0; /* JL708N SDK controller default */
const int CONFIG_MPR_CLOSE_WHEN_ESCO                    = 0;
const int CONFIG_BT_CTRLER_USE_SDK_ENABLE               = 0;
const int CONFIG_WIFI_DETECT_ENABLE                     = 3;
const int CONFIG_TWS_AFH_ENABLE                         = 0;
const int config_bt_function                            = 0;
const int config_btctler_bredr_master                   = 0;
const int config_btctler_dual_a2dp                      = 0;
const int config_bredr_afh_user                         = 0;
const int config_bt_temperature_pll_trim                = 0;
const int config_bt_security_vulnerability              = 0;
const int config_delete_link_key                        = 1;

const int config_btctler_le_roles                       = 0x0F; /* SLAVE|ADV|MASTER|SCAN */
const uint64_t config_btctler_le_features               = PHON_CLEAN_LE_FEATURES_MASK;
const int config_btctler_le_slave_multilink             = 1;
const int config_btctler_le_master_multilink            = 0;
const int config_btctler_le_hw_nums                     = 8;
/* Standard Android/BAP LE Audio Unicast requires CONFIG_JL_UNICAST_ENABLE = 0
 * (1 is JieLi proprietary dongle mode only). */
const int CONFIG_JL_UNICAST_ENABLE                      = 0;
const int CONFIG_JL_AURACAST_ENABLE                     = 1;
const u8  lea_auracast_sink_en                          = 1;
/* Strong override for weak=0 in le_audio_profile.a(hci_iso.c.o) so HCI_LE_Setup_ISO_Data_Path
 * (0x206e) and Auracast BIG sync HCI commands execute in controller. */
u8        lea_cfg_support_ll_hci_cmd_in_lea_lib         = 1;
/* Server-only LE Audio profiles: BAS_S | DIS_S | PACS_S | ASCS_S | VCS_S | CSIS_S |
 * BASS_S | TMAP_S | MICS_S | UNICAST | AURACAST (CSIS_S + TMAP_S required by Android). */
u32 lea_cfg_support_profile                             = 0x0002u | 0x0008u | 0x0020u | 0x0080u | 0x2000u | 0x8000u | 0x20000u | 0x200000u | 0x800000u | 0x4000000u | 0x8000000u;
const int config_btctler_le_slave_conn_update_winden    = 2500;
const int config_bb_optimized_ctrl                      = (1 << 21) | (1 << 11) | (1 << 12) | (1 << 13);
const bool config_le_high_priority                      = false;
const int config_btctler_le_afh_en                      = 0;
const uint32_t config_vendor_le_bb                      = 0;
const int config_btctler_le_rx_nums                     = 20;
const int config_btctler_le_acl_packet_length           = 255;
const int config_btctler_le_acl_total_nums              = 15;
const int config_btctler_single_carrier_en              = 0;
const int sniff_support_reset_anchor_point              = 0;
const int sniff_long_interval                           = 800;
const int config_rf_oob                                 = 0;
const int ll_vendor_ctrl_cmd_support                    = 0;

/* 5. Host Stack (btstack.a) Profile & Security Manager Flags (SPP = 0!) */
const int CONFIG_BTSTACK_BIG_FLASH_ENABLE               = 1;
const int CONFIG_BTSTACK_SUPPORT_AAC                    = 1;
const int CONFIG_BTSTACK_SUPPORT_LDAC                   = 1;
const int CONFIG_BTSTACK_SUPPORT_LHDC                   = 0;
const int CONFIG_BTSTACK_SUPPORT_APTX                   = 0;
const int CONFIG_BTSTACK_SUPPORT_LHDC_V5                = 0;
const int CONFIG_BTSTACK_SUPPORT_LC3                    = 0; /* Classic A2DP a2dp_5lc3_sink_codec only; BLE LE Audio uses CONFIG_BTSTACK_LE_AUDIO_ENABLE=1 + media.a(lc3_dec) preserving _MALLOC_SIZE >= 220 KB */
const int config_btstask_auto_exit_sniff                = 1;
const int CONFIG_BTSTACK_LE_AUDIO_ENABLE                = 1;
const int config_le_sm_support_enable                   = 1;
const int config_le_sm_sub_sc_enable                    = 1;
const int config_le_sm_sub_sc_bridge_edr_enable         = 0; /* Disable CTKD so Classic A2DP stays isolated from BLE GATT */
const int config_le_hci_connection_num                  = 3;
const int config_le_gatt_server_num                     = 6; /* Primary GATT + Swift Pair + Fast Pair + Find My Apple/Google + spare */
const int config_le_gatt_client_num                     = 1;

uint8_t a2dp_profile_support                            = 1;
uint8_t acp_profile_support                             = 1;
uint8_t hfp_profile_support                             = 1;
uint8_t spp_profile_support                             = 0;
uint8_t spp_up_profile_support                          = 0;
const uint8_t hid_conn_depend_on_dev_company            = 1;
const uint8_t sdp_get_remote_pnp_info                   = 0;
const int CONFIG_BTSTACK_SUPPORT_FUN                    = 1;
const uint8_t pbg_support_enable                        = 0;
const uint8_t adt_profile_support                       = 0;
const uint8_t more_hfp_cmd_support                      = 1;
const uint8_t more_avctp_cmd_support                    = 1;
const uint8_t hci_inquiry_support                       = 0;
const uint8_t btstack_emitter_support                   = 0;
const uint8_t config_le_enhanced_credit_based_folw_control_mode = 0;
const uint8_t config_le_credit_based_folw_control_mode  = 0;

/* 6. Factory BTIF Sector Mapping (0x1FD000) & Classic Audio SDP Records */
struct phon_btif_item_abi { u16 id; u16 data_len; };
const struct phon_btif_item_abi btif_table[] = {
    {CFG_BT_MAC_ADDR,    6},
    {CFG_BT_FRE_OFFSET,  6},
    {CFG_BT_FRE_OFFSET1, 6},
    {CFG_BT_FRE_OFFSET2, 6},
    {CFG_BT_FRE_OFFSET3, 6},
    {CFG_BT_FRE_OFFSET4, 6},
    {0,                  0}
};

typedef struct { void *offset_item; uint32_t service_record_handle; uint8_t *service_record; } phon_sdp_item_t;
/* Mutable 57-byte Classic SDP PnP (Device ID 0x1200) record in RAM so optional
 * VID/PID spoofing (e.g., macOS CoreAudio AAC 48 kHz whitelist) can update
 * VendorIDSource/VID/PID/Version before btstack_init() and across reconnects. */
uint8_t g_phon_sdp_pnp_record[57] = {
    0x36u, 0x00u, 0x34u,                                                 /* DE seq, len 52 */
    0x09u, 0x00u, 0x00u, 0x0Au, 0x00u, 0x01u, 0x00u, 0x0Au,             /* RecordHandle 0x0001000A */
    0x09u, 0x00u, 0x01u, 0x36u, 0x00u, 0x03u, 0x19u, 0x12u, 0x00u,      /* ServiceClassID PnP 0x1200 */
    0x09u, 0x02u, 0x00u, 0x09u, 0x01u, 0x03u,                            /* SpecID 0x0103 (v1.3) */
    0x09u, 0x02u, 0x01u, 0x09u, 0x05u, 0xD6u,                            /* VendorID [30..31] BE */
    0x09u, 0x02u, 0x02u, 0x09u, 0x00u, 0x0Au,                            /* ProductID [36..37] BE */
    0x09u, 0x02u, 0x03u, 0x09u, 0x02u, 0x40u,                            /* Version [42..43] BE */
    0x09u, 0x02u, 0x04u, 0x28u, 0x01u,                                   /* PrimaryRecord = true */
    0x09u, 0x02u, 0x05u, 0x09u, 0x00u, 0x01u,                            /* VendorIDSource [53..54] BE */
    0x00u, 0x00u                                                         /* Trailer */
};
extern const uint8_t sdp_a2dp_service_data[];
extern const uint8_t sdp_avctp_ct_service_data[];
extern const uint8_t sdp_avctp_ta_service_data[];
extern const uint8_t sdp_hfp_service_data[];

#define PHON_SDP_REG(nm, hdl, sym) \
    const phon_sdp_item_t nm __attribute__((section(".sdp_record_item"), used)) = { NULL, (hdl), (uint8_t *)(uintptr_t)(sym) }

PHON_SDP_REG(pnp_sdp_record_item,    0x0001000AU, g_phon_sdp_pnp_record);
PHON_SDP_REG(a2dp_sdp_record_item,   0x00010001U, sdp_a2dp_service_data);
PHON_SDP_REG(arp_ct_sdp_record_item, 0x00010002U, sdp_avctp_ct_service_data);
PHON_SDP_REG(arp_ta_sdp_record_item, 0x00010005U, sdp_avctp_ta_service_data);
PHON_SDP_REG(hfp_sdp_record_item,    0x00010003U, sdp_hfp_service_data);

#undef ble_op_multi_att_send_init
void ble_op_multi_att_send_init(u8 *att_ram_addr, u32 att_ram_size, u16 att_payload_size)
{
    (void)ble_user_cmd_prepare(BLE_CMD_MULTI_ATT_SEND_INIT, 3,
                               att_ram_addr, (int)att_ram_size, (int)att_payload_size);
}

__attribute__((weak)) int a2dp_player_get_btaddr(u8 *btaddr) { (void)btaddr; return 0; }

void phon_br50_bt_cfg_anchor(void) {}
