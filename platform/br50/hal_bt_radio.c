/*
 * JL7083F6 (br50) Real On-Air Bluetooth 5.4 Radio HAL
 *
 * Brings up btctrler + btstack (Classic Dual-Conn A2DP LDAC/AAC/SBC + HFP +
 * Inquiry/Page Scan + SSP auto-confirm) and LE Audio 2-CIS / 2-BIS Auracast + BASS.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "s40/hal/types.h"
#include "s40/hal/bt_radio.h"

#include "app_config.h"
#include "system/includes.h"
#include "syscfg_id.h"
#include "btctrler/btctrler_task.h"
#include "btctrler/classic/hci_lmp.h"
#include "btstack/avctp_user.h"
#include "btstack/btstack_task.h"
#include "btstack/le/ble_api.h"
#include "btstack/le/auracast_sink_api.h"

#define S40_SYS_BT_EVT_CON_STATUS (('C' << 24) | ('O' << 16) | ('N' << 8) | 0)
#define S40_SYS_BT_EVT_HCI_STATUS (('H' << 24) | ('C' << 16) | ('I' << 8) | 0)
#define S40_HCI_USER_CONFIRM_REQ  0x33u

extern void s40_br50_bt_cfg_anchor(void);
extern void s40_br50_ble_bind_callbacks(s40_hal_gatt_cmd_cb_t cmd_cb,
                                        s40_hal_gatt_ota_cb_t ota_cb,
                                        s40_hal_bat_pct_cb_t bat_cb);
extern void s40_br50_ble_start_stack(void);

extern void bt_pll_para(u32 osc, u32 sys, u8 low_power, u8 xosc);
extern int bt_fre_offset_storage_init(void) __attribute__((weak));
extern void bt_set_support_msbc_flag(bool en) __attribute__((weak));
extern void bt_set_support_aac_flag(bool en) __attribute__((weak));
extern void bt_set_aac_bitrate(u32 bitrate) __attribute__((weak));
extern void bt_set_support_ldac_flag(bool en) __attribute__((weak));
extern void bt_set_a2dp_ldac_sampling_freq(u8 mask) __attribute__((weak));
extern void bt_set_user_ctrl_conn_num(u8 num) __attribute__((weak));
extern void set_lmp_support_dual_con(u8 en) __attribute__((weak));
extern void bt_set_auto_conn_device_num(u8 num) __attribute__((weak));
extern void bt_set_simple_pair_param(u8 io_cap, u8 oob_data, u8 mitm) __attribute__((weak));
extern void bt_set_sbc_cap_bitpool(u8 pool) __attribute__((weak));
extern void set_bt_enhanced_power_control(u8 en) __attribute__((weak));
extern void get_random_number(u8 *ptr, u8 len);

extern void le_audio_bass_event_callback_register(int (*cb)(u8 event, u8 *packet, u16 size)) __attribute__((weak));
extern void app_le_audio_bass_notify_pa_sync_state(u8 src_id, u8 pa_sync_state, u32 big_encrypt) __attribute__((weak));

static u8 g_s40_edr_mac[6] = {0x02u, 'S', '4', '0', 0x00u, 0x01u};
static const struct lp_ws_t k_s40_lp_winsize = {400u, 400u, 400u, 400u, 1u};

const u8 *bt_get_mac_addr(void)            { return g_s40_edr_mac; }
void bt_update_mac_addr(u8 *addr)          { if (addr != NULL) { memcpy(g_s40_edr_mac, addr, 6u); } }
const char *bt_get_local_name(void)        { return "S40-OpenFW"; }
const char *bt_get_pin_code(void)          { return "0000"; }

static s40_hal_bt_event_cb_t g_bt_evt_cb      = NULL;
static s40_hal_bat_pct_cb_t  g_bt_bat_cb      = NULL;
static bool                  g_lea_cis_en     = true;
static uint32_t              g_target_bcast   = 0u;
static uint8_t               g_bcast_code[16] = {0};
static bool                  g_bcast_enc      = false;

static int s40_hfp_get_battery_val(void)
{
    const uint8_t pct = (g_bt_bat_cb != NULL) ? g_bt_bat_cb() : 100u;
    return (int)((pct > 99u) ? 9u : (pct / 11u)); /* HFP AT+IPHONEACCEV 0..9 */
}

static int s40_hfp_get_battery_pct(void)
{
    const uint8_t pct = (g_bt_bat_cb != NULL) ? g_bt_bat_cb() : 100u;
    return (int)((pct > 100u) ? 100u : pct);
}

static void s40_auracast_sink_evt_cb(uint16_t event, uint8_t *packet, uint16_t length)
{
    if (event == AURACAST_SINK_SOURCE_INFO_REPORT_EVENT &&
        packet != NULL && length >= sizeof(auracast_sink_source_info_t)) {
        auracast_sink_source_info_t *src = (auracast_sink_source_info_t *)(uintptr_t)packet;
        if (g_target_bcast == 0u || src->broadcast_id == g_target_bcast) {
            if (g_bcast_enc) {
                auracast_sink_set_broadcast_code(g_bcast_code);
            }
            (void)auracast_sink_scan_stop();
            (void)auracast_sink_big_sync_create(src);
        }
    } else if (event == AURACAST_SINK_BIG_SYNC_CREATE_EVENT) {
        if (app_le_audio_bass_notify_pa_sync_state != NULL) {
            app_le_audio_bass_notify_pa_sync_state(0u, 2u /* SYNCHRONIZED */, g_bcast_enc ? 2u : 0u);
        }
    }
}

static int s40_bass_server_evt_cb(u8 event, u8 *packet, u16 size)
{
    (void)packet;
    (void)size;
    if (event == 1u /* BASS_SERVER_EVENT_SCAN_STARTED */) {
        (void)auracast_sink_scan_start();
    } else if (event == 0u /* BASS_SERVER_EVENT_SCAN_STOPPED */) {
        (void)auracast_sink_scan_stop();
    }
    return 0;
}

static void s40_enable_classic_discoverable(void)
{
    (void)bt_cmd_prepare(USER_CTRL_WRITE_SCAN_ENABLE, 0, NULL);
    (void)bt_cmd_prepare(USER_CTRL_WRITE_CONN_ENABLE, 0, NULL);
}

/* Direct event entrypoint invoked by btstack.a for Classic + HCI link transitions */
void bt_event_update_to_user(u8 *addr, u32 type, u8 event, u32 value)
{
    (void)addr;
    if (type == S40_SYS_BT_EVT_CON_STATUS) {
        switch (event) {
        case BT_STATUS_INIT_OK:
            lmp_hci_write_local_name("S40-OpenFW");
            s40_br50_ble_start_stack();
            (void)auracast_sink_init(AURACAST_SINK_API_VERSION);
            auracast_sink_event_callback_register(s40_auracast_sink_evt_cb);
            if (le_audio_bass_event_callback_register != NULL) {
                le_audio_bass_event_callback_register(s40_bass_server_evt_cb);
            }
            s40_enable_classic_discoverable();
            if (g_bt_evt_cb != NULL) {
                g_bt_evt_cb(S40_BT_EVT_PAIRING_STARTED, 0u);
            }
            break;
        case BT_STATUS_FIRST_CONNECTED:
        case BT_STATUS_SECOND_CONNECTED:
            if (g_bt_evt_cb != NULL) {
                g_bt_evt_cb(S40_BT_EVT_CONNECTED, value);
            }
            break;
        case BT_STATUS_FIRST_DISCONNECT:
        case BT_STATUS_SECOND_DISCONNECT:
            s40_enable_classic_discoverable();
            if (g_bt_evt_cb != NULL) {
                g_bt_evt_cb(S40_BT_EVT_DISCONNECTED, value);
            }
            break;
        default:
            break;
        }
    } else if (type == S40_SYS_BT_EVT_HCI_STATUS) {
        if (event == S40_HCI_USER_CONFIRM_REQ) {
            u8 pair_en = 1u;
            (void)bt_cmd_prepare(USER_CTRL_PAIR, 1, &pair_en); /* SSP Just-Works auto-confirm */
        }
    }
}

static void s40_load_factory_mac_readonly(void)
{
    u8 tmp[6] = {0};
    const u8 ff6[6] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu};
    const u8 zz6[6] = {0u, 0u, 0u, 0u, 0u, 0u};
    if (syscfg_read(CFG_BT_MAC_ADDR, tmp, 6) == 6 &&
        memcmp(tmp, ff6, 6u) != 0 && memcmp(tmp, zz6, 6u) != 0) {
        memcpy(g_s40_edr_mac, tmp, 6u);
    } else {
        get_random_number(g_s40_edr_mac, 6u);
        g_s40_edr_mac[0] = (u8)((g_s40_edr_mac[0] & 0xFEu) | 0x02u);
    }
}

extern void s40_boot_diag_stage(uint8_t stage, const char *label);

int s40_hal_bt_init(s40_hal_bt_event_cb_t evt_cb, s40_hal_gatt_cmd_cb_t cmd_cb,
                    s40_hal_gatt_ota_cb_t ota_cb, s40_hal_bat_pct_cb_t bat_cb)
{
    s40_boot_diag_stage(12u, "bt_init_enter");
    s40_br50_bt_cfg_anchor();
    g_bt_evt_cb = evt_cb;
    g_bt_bat_cb = bat_cb;
    s40_br50_ble_bind_callbacks(cmd_cb, ota_cb, bat_cb);

    s40_load_factory_mac_readonly();
    if (bt_fre_offset_storage_init != NULL) { (void)bt_fre_offset_storage_init(); }
    lp_winsize_init(&k_s40_lp_winsize);
    bt_max_pwr_set(10u, 0u, 0u, 9u);
    bt_pll_para(24000000u, (u32)clk_get("sys"), 0u, 0u);
    /* CRITICAL: No external discrete PA/LNA on S40; NEVER pass PC07 (39) to bt_set_rxtx_status_io! */
    bt_set_rxtx_status_io(0xFFFFu, 0xFFFFu);
    if (bt_set_user_ctrl_conn_num != NULL)      { bt_set_user_ctrl_conn_num(2u); }
    if (set_lmp_support_dual_con != NULL)       { set_lmp_support_dual_con(2u); }
    if (bt_set_auto_conn_device_num != NULL)    { bt_set_auto_conn_device_num(2u); }
    if (bt_set_support_msbc_flag != NULL)       { bt_set_support_msbc_flag(true); }
    if (bt_set_support_aac_flag != NULL)        { bt_set_support_aac_flag(true); }
    if (bt_set_aac_bitrate != NULL)             { bt_set_aac_bitrate(0x20000u); }
    if (bt_set_support_ldac_flag != NULL)       { bt_set_support_ldac_flag(true); }
    if (bt_set_a2dp_ldac_sampling_freq != NULL) { bt_set_a2dp_ldac_sampling_freq(0x3Cu); }
    if (bt_set_simple_pair_param != NULL)       { bt_set_simple_pair_param(3u, 0u, 2u); }
    if (bt_set_sbc_cap_bitpool != NULL)         { bt_set_sbc_cap_bitpool(53u); }
    if (set_bt_enhanced_power_control != NULL)  { set_bt_enhanced_power_control(1u); }

    bt_set_update_battery_time(60u);
    bt_get_battery_value_handle_register(s40_hfp_get_battery_val);
    bt_get_battery_percent_handle_register(s40_hfp_get_battery_pct);

    u8 ble_mac[6];
    memcpy(ble_mac, g_s40_edr_mac, 6u);
    ble_mac[0] ^= 0x55u;
    (void)le_controller_set_mac(ble_mac);

    (void)btstack_init();
    s40_boot_diag_stage(13u, "bt_init_ok");
    return S40_OK;
}

int s40_hal_bt_set_ldac_enabled(bool en)
{
    if (bt_set_support_ldac_flag != NULL) { bt_set_support_ldac_flag(en); }
    return S40_OK;
}

void s40_hal_bt_pause_a2dp(void) { (void)bt_cmd_prepare(USER_CTRL_AVCTP_OPID_PAUSE, 0, NULL); }

int s40_hal_bt_set_lea_cis_enabled(bool en) { g_lea_cis_en = en; return S40_OK; }

int s40_hal_bt_auracast_scan(bool en)
{
    return ((en ? auracast_sink_scan_start() : auracast_sink_scan_stop()) == 0) ? S40_OK : S40_ERR_IO;
}

int s40_hal_bt_auracast_join(uint32_t broadcast_id, const uint8_t code16[16], bool encrypted)
{
    if (encrypted && code16 == NULL) {
        return S40_ERR_ARG;
    }
    g_target_bcast = broadcast_id;
    g_bcast_enc    = encrypted;
    if (encrypted) {
        memcpy(g_bcast_code, code16, 16u);
        auracast_sink_set_broadcast_code(g_bcast_code);
    } else {
        memset(g_bcast_code, 0, 16u);
    }
    if (g_lea_cis_en) {
        (void)bt_cmd_prepare(USER_CTRL_AVCTP_OPID_PAUSE, 0, NULL);
    }
    return (auracast_sink_scan_start() == 0) ? S40_OK : S40_ERR_IO;
}

int s40_hal_bt_auracast_leave(void)
{
    g_target_bcast = 0u;
    (void)auracast_sink_scan_stop();
    const int rc = auracast_sink_big_sync_terminate();
    return (rc == 0) ? S40_OK : S40_ERR_IO;
}
