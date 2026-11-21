/*
 * JL7083F6 (br50) Real BLE 5.4 ATT/GATT Server ("S40-OpenFW", UUID 4855594C-...)
 *
 * Hosts GAP (0x1800), DIS (0x180A), 1% BAS (0x180F), and the Open-Source S40
 * Control/Telemetry/OTA GATT service (4855594C-4F53-3430-0001..0004-000000000000)
 * over app_ble with a local ATT MTU limit of 517.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "s40/hal/types.h"
#include "s40/hal/bt_radio.h"

#include "app_config.h"
#include "ble_advertising.h"
#include "system/includes.h"
#include "btstack/bluetooth.h"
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

#define S40_ADV_RETRY_MS 100u

extern void le_device_db_init(void);
extern void le_audio_sm_setup_init(io_capability_t io_type, u8 auth_req,
                                   uint8_t min_key_size, u8 security_en) __attribute__((weak));

static bool g_ble_state_ready;
static void *g_ble_hdl;
static const char *g_ble_stage = "pending";
static uint32_t g_restart_requests;
static uint32_t g_completed_restart;
static uint32_t g_restart_attempts;
static uint32_t g_last_restart_ms;
static int g_restart_rc;
static uint32_t g_command_count;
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
    0x12,0x00, 0x02,0x00, 0x03,0x00, 0x00,0x2A, 'S','4','0','-','O','p','e','n','F','W',
    /* 0x0005..0x0007 DIS (0x180A) Firmware Revision "2.0.0" */
    0x0A,0x00, 0x02,0x00, 0x05,0x00, 0x00,0x28, 0x0A,0x18,
    0x0D,0x00, 0x02,0x00, 0x06,0x00, 0x03,0x28, 0x02, 0x07,0x00, 0x26,0x2A,
    0x0D,0x00, 0x02,0x00, 0x07,0x00, 0x26,0x2A, '2','.','0','.','0',
    /* 0x0008..0x000B BAS (0x180F) 1% Battery Level (0x2A19) + CCCD */
    0x0A,0x00, 0x02,0x00, 0x08,0x00, 0x00,0x28, 0x0F,0x18,
    0x0D,0x00, 0x02,0x00, 0x09,0x00, 0x03,0x28, 0x12, 0x0A,0x00, 0x19,0x2A,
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
    uint16_t ccc;
    switch (att_handle) {
    case S40_ATT_HDL_BAS_CCC: ccc = g_ccc_bas; break;
    case S40_ATT_HDL_CMD_CCC: ccc = g_ccc_cmd; break;
    case S40_ATT_HDL_EVT_CCC: ccc = g_ccc_evt; break;
    default: return 0u;
    }
    if (offset >= 2u) { return 0u; }
    uint16_t count = (uint16_t)(2u - offset);
    if (buffer != NULL) {
        if (count > buffer_size) { count = buffer_size; }
        const uint8_t bytes[2] = {(uint8_t)ccc, (uint8_t)(ccc >> 8u)};
        memcpy(buffer, bytes + offset, count);
    }
    return count;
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
        s40_br50_ble_state_lock();
        g_ccc_bas = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8u));
        s40_br50_ble_state_unlock();
    } else if (att_handle == S40_ATT_HDL_CMD_CCC && len >= 2u) {
        g_ccc_cmd = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8u));
    } else if (att_handle == S40_ATT_HDL_EVT_CCC && len >= 2u) {
        s40_br50_ble_state_lock();
        g_ccc_evt = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8u));
        s40_br50_ble_state_unlock();
    } else if (att_handle == S40_ATT_HDL_CMD_VAL && g_cmd_cb != NULL) {
        s40_br50_ble_state_lock();
        ++g_command_count;
        s40_br50_ble_state_unlock();
        uint16_t tx_len = (uint16_t)sizeof(g_last_rsp);
        /* The dispatcher returns an error for a valid error response too. */
        g_last_rsp[0] = 0u;
        (void)g_cmd_cb(buf, len, g_last_rsp, &tx_len);
        if (tx_len >= 10u && tx_len <= sizeof(g_last_rsp) &&
            g_last_rsp[0] == 0x53u && g_last_rsp[1] == 0x34u) {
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

static void s40_ble_set_stage(const char *stage)
{
    s40_br50_ble_state_lock();
    g_ble_stage = stage;
    s40_br50_ble_state_unlock();
}

static int s40_ble_start_advertising(void *hdl)
{
    s40_ble_set_stage("adv_config");
    if (s40_br50_ble_configure_advertising(hdl) != 0) { return S40_ERR_IO; }
    s40_ble_set_stage("adv_enable");
    if (s40_br50_ble_enable_advertising(hdl) != 0) { return S40_ERR_IO; }
    s40_ble_set_stage("ready");
    return S40_OK;
}

static void s40_ble_hci_cb(void *hdl, uint8_t pkt_type, uint16_t ch, uint8_t *pkt, uint16_t size)
{
    (void)ch;
    /* The SDK matched the virtual handle and reports parameter length + 1. */
    if (hdl == NULL || pkt_type != HCI_EVENT_PACKET ||
        pkt == NULL || size < 5u || pkt[0] != HCI_EVENT_DISCONNECTION_COMPLETE ||
        pkt[1] < 4u || pkt[2] != 0u) {
        return;
    }
    s40_br50_ble_state_lock();
    if (hdl == g_ble_hdl) {
        g_ccc_bas = 0u;
        g_ccc_cmd = 0u;
        g_ccc_evt = 0u;
        g_last_rsp_n = 0u;
        ++g_restart_requests;
    }
    s40_br50_ble_state_unlock();
}

void s40_br50_ble_poll(uint32_t now_ms)
{
    if (!g_ble_state_ready) { return; }
    s40_br50_ble_state_lock();
    const uint32_t request = g_restart_requests;
    void *hdl = g_ble_hdl;
    s40_br50_ble_state_unlock();
    if (hdl == NULL || request == g_completed_restart ||
        now_ms - g_last_restart_ms < S40_ADV_RETRY_MS ||
        app_ble_get_hdl_con_handle(hdl) != 0u) {
        return;
    }

    /* The SDK clears its connection handle after returning from the HCI callback. */
    g_last_restart_ms = now_ms;
    const int rc = s40_ble_start_advertising(hdl);
    s40_br50_ble_state_lock();
    ++g_restart_attempts;
    g_restart_rc = rc;
    s40_br50_ble_state_unlock();
    if (rc == S40_OK) {
        g_completed_restart = request;
    }
}

void s40_br50_ble_bind_callbacks(s40_hal_gatt_cmd_cb_t cmd_cb,
                                 s40_hal_gatt_ota_cb_t ota_cb,
                                 s40_hal_bat_pct_cb_t bat_cb)
{
    if (!g_ble_state_ready) {
        g_ble_state_ready = s40_br50_ble_state_init() == 0;
    }
    g_cmd_cb = cmd_cb;
    g_ota_cb = ota_cb;
    g_bat_cb = bat_cb;
}

int s40_br50_ble_start_stack(uint8_t address[6])
{
    if (!g_ble_state_ready) { return S40_ERR_IO; }
    if (g_ble_hdl != NULL) { return S40_OK; }
    s40_ble_set_stage("callbacks");
    if (g_cmd_cb == NULL || g_ota_cb == NULL || g_bat_cb == NULL) { return S40_ERR_STATE; }
    le_device_db_init();
    s40_ble_set_stage("sm");
    const u8 auth_req = SM_AUTHREQ_SECURE_CONNECTION | SM_AUTHREQ_BONDING;
    /* Allow central-initiated Just Works on a headless peripheral. */
    if (app_ble_sm_init(IO_CAPABILITY_NO_INPUT_NO_OUTPUT, auth_req, 7u, 0u) != 0) {
        return S40_ERR_IO;
    }
    if (le_audio_sm_setup_init != NULL) {
        le_audio_sm_setup_init(IO_CAPABILITY_NO_INPUT_NO_OUTPUT, auth_req, 7u, 0u);
    }
    s40_ble_set_stage("stack");
    if (app_ble_init() != 0) { return S40_ERR_IO; }
    ble_op_multi_att_send_init(g_att_ram_buf, sizeof(g_att_ram_buf), 517u);
    (void)ble_vendor_set_default_att_mtu(517u);

    s40_ble_set_stage("handle");
    void *hdl = app_ble_hdl_alloc();
    if (hdl == NULL) { (void)app_ble_exit(); return S40_ERR_IO; }
    s40_ble_set_stage("profile");
    /* The SDK loads the controller address from this handle on adv enable. */
    if (app_ble_set_mac_addr(hdl, address) != 0 ||
        app_ble_profile_set(hdl, k_s40_att_profile_db) != 0 ||
        app_ble_att_read_callback_register(hdl, s40_att_read_cb) != 0 ||
        app_ble_att_write_callback_register(hdl, s40_att_write_cb) != 0 ||
        app_ble_hci_event_callback_register(hdl, s40_ble_hci_cb) != 0) {
        goto fail;
    }
    if (s40_ble_start_advertising(hdl) != S40_OK) { goto fail; }
    s40_br50_ble_state_lock();
    g_ble_hdl = hdl;
    s40_br50_ble_state_unlock();
    return S40_OK;

fail:
    (void)app_ble_hdl_free(hdl);
    (void)app_ble_exit();
    return S40_ERR_IO;
}

bool s40_hal_ble_diag(s40_ble_diag_t *out)
{
    if (!g_ble_state_ready) { return false; }
    s40_br50_ble_state_lock();
    void *hdl = g_ble_hdl;
    *out = (s40_ble_diag_t){
        .stage = g_ble_stage,
        .restart_requests = g_restart_requests,
        .restart_attempts = g_restart_attempts,
        .restart_rc = g_restart_rc,
        .commands = g_command_count,
    };
    s40_br50_ble_controller_diag(out);
    s40_br50_ble_state_unlock();
    out->adv_requested = hdl != NULL && app_ble_adv_state_get(hdl) == 1;
    out->connected = hdl != NULL && app_ble_get_hdl_con_handle(hdl) != 0u;
    return true;
}

static void *s40_ble_notify_handle(const uint16_t *ccc)
{
    if (!g_ble_state_ready) { return NULL; }
    s40_br50_ble_state_lock();
    void *hdl = (*ccc & 0x0001u) != 0u ? g_ble_hdl : NULL;
    s40_br50_ble_state_unlock();
    return hdl;
}

void s40_hal_bt_notify_battery_1pct(uint8_t pct)
{
    g_bat_pct = (pct > 100u) ? 100u : pct;
    void *hdl = s40_ble_notify_handle(&g_ccc_bas);
    if (hdl != NULL) {
        (void)app_ble_att_send_data(hdl, S40_ATT_HDL_BAS_LVL, &g_bat_pct, 1u, ATT_OP_NOTIFY);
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

    void *hdl = s40_ble_notify_handle(&g_ccc_evt);
    if (hdl == NULL) { return S40_ERR_STATE; }
    const ble_cmd_ret_e rc = app_ble_att_send_data(hdl, S40_ATT_HDL_EVT_VAL,
                                                   g_last_evt, g_last_evt_n, ATT_OP_NOTIFY);
    return (rc == BLE_CMD_RET_SUCESS) ? S40_OK : S40_ERR_IO;
}
