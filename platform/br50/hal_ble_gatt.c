/*
 * JL7083F6 (br50) Real BLE 5.4 ATT/GATT Server ("S40-OpenFW", UUID 4855594C-...)
 *
 * Hosts GAP (0x1800), DIS (0x180A), 1% BAS (0x180F), and the Open-Source S40
 * Control/Telemetry/OTA GATT service (4855594C-4F53-3430-0001..0004-000000000000)
 * over app_ble with MTU 517, DLE 251B, LE 2M PHY, and CTKD (zero 0x06 flag).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "s40/hal/types.h"
#include "s40/hal/bt_radio.h"

#include "app_config.h"
#include "system/includes.h"
#include "btstack/le/att.h"
#include "btstack/le/ble_api.h"
#include "app_ble_spp_api.h"

#define S40_ATT_HDL_DEV_NAME  0x0003u
#define S40_ATT_HDL_FW_REV    0x0007u
#define S40_ATT_HDL_BAS_LVL   0x000Au
#define S40_ATT_HDL_BAS_CCC   0x000Bu
#define S40_ATT_HDL_CMD_VAL   0x000Eu
#define S40_ATT_HDL_CMD_CCC   0x000Fu
#define S40_ATT_HDL_EVT_VAL   0x0011u
#define S40_ATT_HDL_EVT_CCC   0x0012u
#define S40_ATT_HDL_OTA_VAL   0x0014u

#define S40_HCI_LE_META_EVENT 0x3Eu
#define S40_HCI_DISCONN_EVENT 0x05u
#define S40_LE_SUB_CONN_CMPL  0x01u
#define S40_LE_SUB_ENH_CONN   0x0Au

extern void le_device_db_init(void);
extern void le_audio_sm_setup_init(io_capability_t io_type, u8 auth_req,
                                   uint8_t min_key_size, u8 security_en) __attribute__((weak));

static void                 *g_ble_hdl    = NULL;
static uint16_t              g_con_hdl    = 0u;
static uint8_t               g_bat_pct    = 100u;
static uint16_t              g_ccc_bas    = 0u;
static uint16_t              g_ccc_cmd    = 0u;
static uint16_t              g_ccc_evt    = 0u;
static s40_hal_gatt_cmd_cb_t g_cmd_cb     = NULL;
static s40_hal_gatt_ota_cb_t g_ota_cb     = NULL;
static s40_hal_bat_pct_cb_t  g_bat_cb     = NULL;
static uint8_t               g_evt_seq    = 0u;
static uint8_t               g_last_rsp[512];
static uint16_t              g_last_rsp_n = 0u;
static uint8_t               g_last_evt[256];
static uint16_t              g_last_evt_n = 0u;
static uint8_t               g_att_ram_buf[2048] __attribute__((aligned(4)));

/* Compact BTstack binary ATT DB: GAP + DIS + BAS + 4855594C-4F53-3430-0001..0004 */
static const uint8_t k_s40_att_profile_db[] = {
    /* 0x0001..0x0003 GAP (0x1800) Device Name "S40-OpenFW" */
    0x0A,0x00, 0x02,0x00, 0x01,0x00, 0x00,0x28, 0x00,0x18,
    0x0D,0x00, 0x02,0x00, 0x02,0x00, 0x03,0x28, 0x02, 0x03,0x00, 0x00,0x2A,
    0x12,0x00, 0x02,0x01, 0x03,0x00, 0x00,0x2A, 'S','4','0','-','O','p','e','n','F','W',
    /* 0x0005..0x0007 DIS (0x180A) Firmware Revision "2.0.0" */
    0x0A,0x00, 0x02,0x00, 0x05,0x00, 0x00,0x28, 0x0A,0x18,
    0x0D,0x00, 0x02,0x00, 0x06,0x00, 0x03,0x28, 0x02, 0x07,0x00, 0x26,0x2A,
    0x0D,0x00, 0x02,0x01, 0x07,0x00, 0x26,0x2A, '2','.','0','.','0',
    /* 0x0009..0x000B BAS (0x180F) 1% Battery Level (0x2A19) + CCCD */
    0x0A,0x00, 0x02,0x00, 0x09,0x00, 0x00,0x28, 0x0F,0x18,
    0x0D,0x00, 0x02,0x00, 0x0A,0x00, 0x03,0x28, 0x12, 0x0A,0x00, 0x19,0x2A,
    0x09,0x00, 0x12,0x01, 0x0A,0x00, 0x19,0x2A, 0x64,
    0x0A,0x00, 0x0A,0x01, 0x0B,0x00, 0x02,0x29, 0x00,0x00,
    /* 0x000C..0x0014 Open S40 Service 4855594C-4F53-3430-0001-000000000000 (LE bytes) */
    0x18,0x00, 0x02,0x00, 0x0C,0x00, 0x00,0x28,
    0x00,0x00,0x00,0x00,0x00,0x00, 0x01,0x00, 0x30,0x34, 0x53,0x4F, 0x4C,0x59,0x55,0x48,
    /* 0x000D..0x000F CMD/RSP (...-0002-...) Read | Write | Notify */
    0x1B,0x00, 0x02,0x00, 0x0D,0x00, 0x03,0x28, 0x1A, 0x0E,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00, 0x02,0x00, 0x30,0x34, 0x53,0x4F, 0x4C,0x59,0x55,0x48,
    0x16,0x00, 0x1A,0x03, 0x0E,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00, 0x02,0x00, 0x30,0x34, 0x53,0x4F, 0x4C,0x59,0x55,0x48,
    0x0A,0x00, 0x0A,0x01, 0x0F,0x00, 0x02,0x29, 0x00,0x00,
    /* 0x0010..0x0012 EVT Telemetry (...-0003-...) Read | Notify */
    0x1B,0x00, 0x02,0x00, 0x10,0x00, 0x03,0x28, 0x12, 0x11,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00, 0x03,0x00, 0x30,0x34, 0x53,0x4F, 0x4C,0x59,0x55,0x48,
    0x16,0x00, 0x12,0x03, 0x11,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00, 0x03,0x00, 0x30,0x34, 0x53,0x4F, 0x4C,0x59,0x55,0x48,
    0x0A,0x00, 0x0A,0x01, 0x12,0x00, 0x02,0x29, 0x00,0x00,
    /* 0x0013..0x0014 OTA Bulk Data (...-0004-...) Write Without Response | Write */
    0x1B,0x00, 0x02,0x00, 0x13,0x00, 0x03,0x28, 0x0C, 0x14,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00, 0x04,0x00, 0x30,0x34, 0x53,0x4F, 0x4C,0x59,0x55,0x48,
    0x16,0x00, 0x0C,0x03, 0x14,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00, 0x04,0x00, 0x30,0x34, 0x53,0x4F, 0x4C,0x59,0x55,0x48,
    0x00,0x00
};

/* Dual-Mode CTKD Adv (Flags = 0x02 General Discoverable, NOT 0x06 BR/EDR Not Supported!) */
static const uint8_t k_s40_adv_data[] = {
    0x02, 0x01, 0x02,
    0x05, 0x03, 0x0F, 0x18, 0x4F, 0x18, /* BAS 0x180F + BASS 0x184F */
    0x11, 0x07,
    0x00,0x00,0x00,0x00,0x00,0x00, 0x01,0x00, 0x30,0x34, 0x53,0x4F, 0x4C,0x59,0x55,0x48
};

static const uint8_t k_s40_scan_rsp[] = {
    11, 0x09, 'S','4','0','-','O','p','e','n','F','W'
};

static uint16_t s40_att_read_cb(void *hdl, uint16_t con_handle, uint16_t att_handle,
                                uint16_t offset, uint8_t *buffer, uint16_t buffer_size)
{
    (void)hdl;
    (void)con_handle;
    if (att_handle == S40_ATT_HDL_BAS_LVL) {
        if (g_bat_cb != NULL) { g_bat_pct = g_bat_cb(); }
        if (buffer != NULL && buffer_size >= 1u && offset == 0u) { buffer[0] = g_bat_pct; }
        return (offset == 0u) ? 1u : 0u;
    }
    if (att_handle == S40_ATT_HDL_CMD_VAL || att_handle == S40_ATT_HDL_EVT_VAL) {
        const uint8_t *src = (att_handle == S40_ATT_HDL_CMD_VAL) ? g_last_rsp : g_last_evt;
        const uint16_t tot = (att_handle == S40_ATT_HDL_CMD_VAL) ? g_last_rsp_n : g_last_evt_n;
        if (offset >= tot) { return 0u; }
        uint16_t rem = (uint16_t)(tot - offset);
        if (buffer != NULL) {
            if (rem > buffer_size) { rem = buffer_size; }
            memcpy(buffer, &src[offset], rem);
        }
        return rem;
    }
    return 0u;
}

static int s40_att_write_cb(void *hdl, uint16_t con_handle, uint16_t att_handle,
                            uint16_t tx_mode, uint16_t offset, uint8_t *buf, uint16_t len)
{
    (void)con_handle;
    (void)tx_mode;
    (void)offset;
    if (buf == NULL || len == 0u) {
        return 0;
    }
    if (att_handle == S40_ATT_HDL_BAS_CCC && len >= 2u) {
        g_ccc_bas = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8u));
    } else if (att_handle == S40_ATT_HDL_CMD_CCC && len >= 2u) {
        g_ccc_cmd = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8u));
    } else if (att_handle == S40_ATT_HDL_EVT_CCC && len >= 2u) {
        g_ccc_evt = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8u));
    } else if (att_handle == S40_ATT_HDL_CMD_VAL && g_cmd_cb != NULL) {
        uint16_t tx_len = (uint16_t)sizeof(g_last_rsp);
        if (g_cmd_cb(buf, len, g_last_rsp, &tx_len) == 0 && tx_len > 0u) {
            g_last_rsp_n = tx_len;
            if (hdl != NULL && (g_ccc_cmd & 0x0001u) != 0u) {
                (void)app_ble_att_send_data(hdl, S40_ATT_HDL_CMD_VAL, g_last_rsp, tx_len, ATT_OP_NOTIFY);
            }
        }
    } else if (att_handle == S40_ATT_HDL_OTA_VAL && g_ota_cb != NULL) {
        (void)g_ota_cb(buf, len);
    }
    return 0;
}

static void s40_ble_hci_cb(void *hdl, uint8_t pkt_type, uint16_t ch, uint8_t *pkt, uint16_t size)
{
    (void)pkt_type;
    (void)ch;
    if (pkt == NULL || size < 3u) {
        return;
    }
    if (pkt[0] == S40_HCI_LE_META_EVENT &&
        (pkt[2] == S40_LE_SUB_CONN_CMPL || pkt[2] == S40_LE_SUB_ENH_CONN) && size >= 6u) {
        g_con_hdl = (uint16_t)(pkt[4] | ((uint16_t)pkt[5] << 8u));
        (void)ble_user_cmd_prepare(BLE_CMD_SET_DATA_LENGTH, 3, (int)g_con_hdl, 251, 2120);
        (void)ble_user_cmd_prepare(BLE_CMD_SET_PHY, 4, (int)g_con_hdl, 0, 2 /* 2M */, 2 /* 2M */);
        att_server_set_exchange_mtu(g_con_hdl);
    } else if (pkt[0] == S40_HCI_DISCONN_EVENT) {
        g_con_hdl = 0u;
        if (hdl != NULL) {
            (void)app_ble_adv_enable(hdl, 1u);
        }
    }
}

void s40_br50_ble_bind_callbacks(s40_hal_gatt_cmd_cb_t cmd_cb,
                                 s40_hal_gatt_ota_cb_t ota_cb,
                                 s40_hal_bat_pct_cb_t bat_cb)
{
    g_cmd_cb = cmd_cb;
    g_ota_cb = ota_cb;
    g_bat_cb = bat_cb;
}

void s40_br50_ble_start_stack(void)
{
    if (g_ble_hdl != NULL) { return; }
    le_device_db_init();
    (void)app_ble_sm_init(IO_CAPABILITY_NO_INPUT_NO_OUTPUT, 0x0Du /* SC|BOND|CTKD */, 7u, 1u);
    if (le_audio_sm_setup_init != NULL) {
        le_audio_sm_setup_init(IO_CAPABILITY_NO_INPUT_NO_OUTPUT, 0x0Du, 7u, 1u);
    }
    (void)app_ble_init();
    ble_op_multi_att_send_init(g_att_ram_buf, sizeof(g_att_ram_buf), 517u);
    (void)ble_vendor_set_default_att_mtu(517u);

    g_ble_hdl = app_ble_hdl_alloc();
    if (g_ble_hdl == NULL) { return; }
    (void)app_ble_profile_set(g_ble_hdl, k_s40_att_profile_db);
    (void)app_ble_att_read_callback_register(g_ble_hdl, s40_att_read_cb);
    (void)app_ble_att_write_callback_register(g_ble_hdl, s40_att_write_cb);
    (void)app_ble_hci_event_callback_register(g_ble_hdl, s40_ble_hci_cb);
    (void)app_ble_set_adv_param(g_ble_hdl, 160u /* 100 ms */, APP_ADV_IND, APP_ADV_CHANNEL_ALL);
    (void)app_ble_adv_data_set(g_ble_hdl, (u8 *)(uintptr_t)k_s40_adv_data, (u8)sizeof(k_s40_adv_data));
    (void)app_ble_rsp_data_set(g_ble_hdl, (u8 *)(uintptr_t)k_s40_scan_rsp, (u8)sizeof(k_s40_scan_rsp));
    (void)app_ble_adv_enable(g_ble_hdl, 1u);
}

void s40_hal_bt_notify_battery_1pct(uint8_t pct)
{
    g_bat_pct = (pct > 100u) ? 100u : pct;
    if (g_ble_hdl != NULL && g_con_hdl != 0u && (g_ccc_bas & 0x0001u) != 0u) {
        (void)app_ble_att_send_data(g_ble_hdl, S40_ATT_HDL_BAS_LVL, &g_bat_pct, 1u, ATT_OP_NOTIFY);
    }
}

static uint16_t s40_ble_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0u; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8u);
        for (uint8_t b = 0u; b < 8u; b++) {
            crc = ((crc & 0x8000u) != 0u) ? (uint16_t)((crc << 1u) ^ 0x1021u) : (uint16_t)(crc << 1u);
        }
    }
    return crc;
}

int s40_hal_gatt_notify_telemetry(uint8_t evt_id, const uint8_t *payload, uint16_t len)
{
    if ((len > 0u && payload == NULL) || len > 240u) { return S40_ERR_ARG; }
    const uint16_t plen = (uint16_t)(1u + len);
    g_last_evt[0] = 0x53u; /* 'S' */
    g_last_evt[1] = 0x34u; /* '4' */
    g_last_evt[2] = 0x01u; /* Proto v1 */
    g_last_evt[3] = ++g_evt_seq;
    g_last_evt[4] = 0x7Fu; /* S40_GATT_OP_EVT_NOTIFY */
    g_last_evt[5] = (uint8_t)(plen & 0xFFu);
    g_last_evt[6] = (uint8_t)((plen >> 8u) & 0xFFu);
    g_last_evt[7] = evt_id;
    if (len > 0u) { memcpy(&g_last_evt[8], payload, len); }
    const uint16_t crc = s40_ble_crc16_ccitt(g_last_evt, (size_t)(7u + plen));
    g_last_evt[7u + plen] = (uint8_t)(crc & 0xFFu);
    g_last_evt[8u + plen] = (uint8_t)((crc >> 8u) & 0xFFu);
    g_last_evt_n = (uint16_t)(9u + plen);

    if (g_ble_hdl == NULL || g_con_hdl == 0u || (g_ccc_evt & 0x0001u) == 0u) { return S40_ERR_STATE; }
    const ble_cmd_ret_e rc = app_ble_att_send_data(g_ble_hdl, S40_ATT_HDL_EVT_VAL,
                                                   g_last_evt, g_last_evt_n, ATT_OP_NOTIFY);
    return (rc == BLE_CMD_RET_SUCESS) ? S40_OK : S40_ERR_IO;
}
