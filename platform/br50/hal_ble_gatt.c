/*
 * JL7083F6 (br50) Real BLE 5.4 ATT/GATT Server ("Phon-S40", UUID 50484F4E-...)
 *
 * Hosts GAP (0x1800), DIS (0x180A), 1% BAS (0x180F), Phon S40 Control/Telemetry/
 * OTA (50484F4E-...), and registers PACS (0x1850), ASCS (0x184E), BASS (0x184F)
 * in the ATT database via s40_br50_lea_gatt_register().
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "phon/proto/gatt_wire.h"
#include "s40/hal/types.h"
#include "s40/hal/bt_radio.h"
#include "app_config.h"
#include "ble_advertising.h"
#include "gfps_gatt.h"
#include "system/includes.h"
#include "btstack/bluetooth.h"
#include "btstack/le/att.h"
#include "btstack/le/ble_api.h"
#include "app_ble_spp_api.h"

#define S40_ATT_HDL_GAP_NAME 0x0003u
#define S40_ATT_HDL_FW_REV   0x0007u
#define S40_ATT_HDL_BAS_LVL 0x000Au
#define S40_ATT_HDL_BAS_CCC 0x000Bu
#define S40_ATT_HDL_CMD_VAL 0x000Eu
#define S40_ATT_HDL_CMD_CCC 0x000Fu
#define S40_ATT_HDL_EVT_VAL 0x0011u
#define S40_ATT_HDL_EVT_CCC 0x0012u
#define S40_ATT_HDL_OTA_VAL 0x0014u
#define S40_ATT_LEA_BASE    0x1000u
#define S40_ADV_RETRY_MS    100u

extern void le_device_db_init(void);
extern void le_audio_sm_setup_init(io_capability_t io_type, u8 auth_req,
                                   uint8_t min_key_size, u8 security_en) __attribute__((weak));
extern void s40_br50_lea_notify_battery_1pct(uint8_t pct);
extern void s40_br50_bt_notify_hfp_battery(void);

static bool g_ble_state_ready;
static bool g_prev_primary_conn;
static void *g_ble_hdl;
static void *g_fp_gatt_hdl;
static const char *g_ble_stage = "pending";
static uint32_t g_restart_requests, g_completed_restart, g_restart_attempts, g_last_restart_ms, g_command_count;
static int g_restart_rc;
static uint8_t  g_bat_pct = 100u, g_bat_notified_pct = 0xFFu, g_bat_hfp_pct = 0xFFu;
static uint8_t  g_beacon_flags = PHON_BEACON_FLAG_CONNECTABLE, g_evt_seq;
static uint16_t g_ccc_bas, g_ccc_cmd, g_ccc_evt, g_last_rsp_n, g_last_evt_n;
static s40_hal_gatt_cmd_cb_t g_cmd_cb;
static s40_hal_gatt_ota_cb_t g_ota_cb;
static s40_hal_bat_pct_cb_t  g_bat_cb;
static uint8_t  g_last_rsp[512], g_last_evt[256];
static uint8_t  g_cmd_rsp_staging[512];
static uint8_t  g_poll_rsp_copy[512], g_poll_evt_copy[256];
static void    *g_pending_rsp_hdl;
static bool     g_pending_rsp_notify;
static bool     g_pending_evt_notify;
static bool     g_conn_param_req_sent;
static uint32_t g_conn_established_ms;
static struct conn_update_param_t g_s40_ble_conn_param = {
    .interval_min = 12u,  /* 15.0 ms */
    .interval_max = 24u,  /* 30.0 ms */
    .latency      = 0u,
    .timeout      = 500u, /* 5000 ms supervision timeout */
};
static uint8_t  g_att_ram_buf[2048] __attribute__((aligned(4)));

/* BTstack ATT DB: GAP (0x1800) + DIS (0x180A) + BAS (0x180F) + Phon S40 (50484F4E-...) + GFPS v2 (0xFE2C) */
static const uint8_t k_s40_att_profile_db[] = {
    0x0A,0x00,0x02,0x00,0x01,0x00,0x00,0x28,0x00,0x18,
    0x0D,0x00,0x02,0x00,0x02,0x00,0x03,0x28,0x02,0x03,0x00,0x00,0x2A,
    0x08,0x00,0x02,0x01,0x03,0x00,0x00,0x2A,
    0x0A,0x00,0x02,0x00,0x05,0x00,0x00,0x28,0x0A,0x18,
    0x0D,0x00,0x02,0x00,0x06,0x00,0x03,0x28,0x02,0x07,0x00,0x26,0x2A,
    0x08,0x00,0x02,0x01,0x07,0x00,0x26,0x2A,
    0x0A,0x00,0x02,0x00,0x08,0x00,0x00,0x28,0xF0,0xFF,
    0x0D,0x00,0x02,0x00,0x09,0x00,0x03,0x28,0x12,0x0A,0x00,0xF1,0xFF,
    0x09,0x00,0x12,0x01,0x0A,0x00,0xF1,0xFF,0x64,
    0x0A,0x00,0x0A,0x01,0x0B,0x00,0x02,0x29,0x00,0x00,
    0x18,0x00,0x02,0x00,0x0C,0x00,0x00,0x28,PHON_UUID128_LE(PHON_GATT_SVC_SHORT_ID),
    0x1B,0x00,0x02,0x00,0x0D,0x00,0x03,0x28,0x1E,0x0E,0x00,PHON_UUID128_LE(PHON_GATT_CMD_SHORT_ID),
    0x16,0x00,0x1E,0x03,0x0E,0x00,PHON_UUID128_LE(PHON_GATT_CMD_SHORT_ID),
    0x0A,0x00,0x0A,0x01,0x0F,0x00,0x02,0x29,0x00,0x00,
    0x1B,0x00,0x02,0x00,0x10,0x00,0x03,0x28,0x12,0x11,0x00,PHON_UUID128_LE(PHON_GATT_TELEM_SHORT_ID),
    0x16,0x00,0x12,0x03,0x11,0x00,PHON_UUID128_LE(PHON_GATT_TELEM_SHORT_ID),
    0x0A,0x00,0x0A,0x01,0x12,0x00,0x02,0x29,0x00,0x00,
    0x1B,0x00,0x02,0x00,0x13,0x00,0x03,0x28,0x0C,0x14,0x00,PHON_UUID128_LE(PHON_GATT_OTA_SHORT_ID),
    0x16,0x00,0x0C,0x03,0x14,0x00,PHON_UUID128_LE(PHON_GATT_OTA_SHORT_ID),
    /* Google Fast Pair Service v2 (0xFE2C): Model ID, Key-Based Pairing, Passkey, Account Key */
    0x0A,0x00,0x02,0x00,0x20,0x00,0x00,0x28,0x2C,0xFE,
    0x1B,0x00,0x02,0x00,0x21,0x00,0x03,0x28,0x02,0x22,0x00,0xEA,0x0B,0x10,0x32,0xDE,0x01,0xB0,0x8E,0x14,0x48,0x66,0x83,0x33,0x12,0x2C,0xFE,
    0x16,0x00,0x02,0x03,0x22,0x00,0xEA,0x0B,0x10,0x32,0xDE,0x01,0xB0,0x8E,0x14,0x48,0x66,0x83,0x33,0x12,0x2C,0xFE,
    0x1B,0x00,0x02,0x00,0x23,0x00,0x03,0x28,0x18,0x24,0x00,0xEA,0x0B,0x10,0x32,0xDE,0x01,0xB0,0x8E,0x14,0x48,0x66,0x83,0x34,0x12,0x2C,0xFE,
    0x16,0x00,0x18,0x03,0x24,0x00,0xEA,0x0B,0x10,0x32,0xDE,0x01,0xB0,0x8E,0x14,0x48,0x66,0x83,0x34,0x12,0x2C,0xFE,
    0x0A,0x00,0x0A,0x01,0x25,0x00,0x02,0x29,0x00,0x00,
    0x1B,0x00,0x02,0x00,0x26,0x00,0x03,0x28,0x18,0x27,0x00,0xEA,0x0B,0x10,0x32,0xDE,0x01,0xB0,0x8E,0x14,0x48,0x66,0x83,0x35,0x12,0x2C,0xFE,
    0x16,0x00,0x18,0x03,0x27,0x00,0xEA,0x0B,0x10,0x32,0xDE,0x01,0xB0,0x8E,0x14,0x48,0x66,0x83,0x35,0x12,0x2C,0xFE,
    0x0A,0x00,0x0A,0x01,0x28,0x00,0x02,0x29,0x00,0x00,
    0x1B,0x00,0x02,0x00,0x29,0x00,0x03,0x28,0x08,0x2A,0x00,0xEA,0x0B,0x10,0x32,0xDE,0x01,0xB0,0x8E,0x14,0x48,0x66,0x83,0x36,0x12,0x2C,0xFE,
    0x16,0x00,0x08,0x03,0x2A,0x00,0xEA,0x0B,0x10,0x32,0xDE,0x01,0xB0,0x8E,0x14,0x48,0x66,0x83,0x36,0x12,0x2C,0xFE,
    0x0D,0x00,0x02,0x00,0x2B,0x00,0x03,0x28,0x02,0x2C,0x00,0x26,0x2A,
    0x0D,0x00,0x02,0x00,0x2C,0x00,0x26,0x2A,'1','.','0','.','0',
    0x00,0x00
};

#ifndef S40_FW_BUILD_STR
#define S40_FW_BUILD_STR "dev"
#endif

static uint16_t s40_att_read_cb(void *hdl, uint16_t con_handle, uint16_t att_handle,
                                uint16_t offset, uint8_t *buffer, uint16_t buffer_size)
{
    (void)con_handle;
    if (s40_br50_gfps_handles_att(att_handle)) {
        return s40_br50_gfps_att_read(hdl, att_handle, offset, buffer, buffer_size);
    }
    if (att_handle == S40_ATT_HDL_FW_REV) {
        const char *rev = S40_FW_BUILD_STR;
        const uint16_t tot = (rev != NULL) ? (uint16_t)strlen(rev) : 0u;
        if (offset >= tot) { return 0u; }
        uint16_t rem = (uint16_t)(tot - offset);
        if (buffer != NULL) {
            if (rem > buffer_size) { rem = buffer_size; }
            memcpy(buffer, rev + offset, rem);
        }
        return rem;
    }
    if (att_handle == S40_ATT_HDL_GAP_NAME) {
        const char *name = s40_hal_bt_get_device_name();
        const uint16_t tot = (name != NULL) ? (uint16_t)strlen(name) : 0u;
        if (offset >= tot) { return 0u; }
        uint16_t rem = (uint16_t)(tot - offset);
        if (buffer != NULL) {
            if (rem > buffer_size) { rem = buffer_size; }
            memcpy(buffer, name + offset, rem);
        }
        return rem;
    }
    if (att_handle == S40_ATT_HDL_BAS_LVL) {
        uint8_t bat_val;
        if (g_bat_cb != NULL) {
            bat_val = g_bat_cb();
            if (bat_val > 100u) { bat_val = 100u; }
            s40_br50_ble_state_lock();
            g_bat_pct = bat_val;
            s40_br50_ble_state_unlock();
        } else {
            s40_br50_ble_state_lock();
            bat_val = g_bat_pct;
            s40_br50_ble_state_unlock();
        }
        if (buffer != NULL && buffer_size >= 1u && offset == 0u) { buffer[0] = bat_val; }
        return (offset == 0u) ? 1u : 0u;
    }
    if (att_handle == S40_ATT_HDL_CMD_VAL || att_handle == S40_ATT_HDL_EVT_VAL) {
        const bool is_cmd = (att_handle == S40_ATT_HDL_CMD_VAL);
        const uint16_t cap = is_cmd ? (uint16_t)sizeof(g_last_rsp) : (uint16_t)sizeof(g_last_evt);
        uint16_t rem = 0u;
        s40_br50_ble_state_lock();
        uint16_t tot = is_cmd ? g_last_rsp_n : g_last_evt_n;
        if (tot > cap) { tot = cap; }
        if (offset < tot) {
            rem = (uint16_t)(tot - offset);
            if (buffer != NULL) {
                if (rem > buffer_size) { rem = buffer_size; }
                memcpy(buffer, &(is_cmd ? g_last_rsp : g_last_evt)[offset], rem);
            }
        }
        s40_br50_ble_state_unlock();
        return rem;
    }
    s40_br50_ble_state_lock();
    uint16_t ccc = (att_handle == S40_ATT_HDL_BAS_CCC) ? g_ccc_bas
                 : (att_handle == S40_ATT_HDL_CMD_CCC) ? g_ccc_cmd
                 : (att_handle == S40_ATT_HDL_EVT_CCC) ? g_ccc_evt : 0xFFFFu;
    s40_br50_ble_state_unlock();
    if (ccc == 0xFFFFu || offset >= 2u) { return 0u; }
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
    (void)con_handle; (void)tx_mode; (void)offset;
    if (buf == NULL || len == 0u) { return 0; }
    if (s40_br50_gfps_handles_att(att_handle)) {
        return s40_br50_gfps_att_write(hdl, att_handle, buf, len);
    }
    if (att_handle == S40_ATT_HDL_BAS_CCC && len >= 2u) {
        const uint16_t new_ccc = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8u));
        uint8_t push_pct = 0u;
        void *push_hdl = NULL;
        s40_br50_ble_state_lock();
        g_ccc_bas = new_ccc;
        if ((new_ccc & 0x0001u) != 0u) {
            push_pct = (g_bat_cb != NULL) ? g_bat_cb() : g_bat_pct;
            if (push_pct > 100u) { push_pct = 100u; }
            g_bat_pct = push_pct;
            g_bat_notified_pct = push_pct;
            push_hdl = g_ble_hdl;
        }
        s40_br50_ble_state_unlock();
        if (push_hdl != NULL) {
            (void)app_ble_att_send_data(push_hdl, S40_ATT_HDL_BAS_LVL, &push_pct, 1u, ATT_OP_NOTIFY);
        }
    } else if (att_handle == S40_ATT_HDL_CMD_CCC && len >= 2u) {
        s40_br50_ble_state_lock(); g_ccc_cmd = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8u)); s40_br50_ble_state_unlock();
    } else if (att_handle == S40_ATT_HDL_EVT_CCC && len >= 2u) {
        s40_br50_ble_state_lock(); g_ccc_evt = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8u)); s40_br50_ble_state_unlock();
    } else if (att_handle == S40_ATT_HDL_CMD_VAL && g_cmd_cb != NULL) {
        s40_br50_ble_state_lock();
        ++g_command_count;
        s40_br50_ble_state_unlock();
        uint16_t tx_len = (uint16_t)sizeof(g_cmd_rsp_staging);
        g_cmd_rsp_staging[0] = 0u;
        (void)g_cmd_cb(buf, len, g_cmd_rsp_staging, &tx_len);
        if (tx_len >= 10u && tx_len <= sizeof(g_last_rsp) &&
            g_cmd_rsp_staging[0] == PHON_FRAME_MAGIC_0 &&
            g_cmd_rsp_staging[1] == PHON_FRAME_MAGIC_1) {
            s40_br50_ble_state_lock();
            memcpy(g_last_rsp, g_cmd_rsp_staging, tx_len);
            g_last_rsp_n = tx_len;
            g_pending_rsp_hdl = hdl;
            g_pending_rsp_notify = false;
            const bool send_notify = (hdl != NULL && (g_ccc_cmd & 0x0001u) != 0u);
            s40_br50_ble_state_unlock();
            if (send_notify) {
                const int nrc = app_ble_att_send_data(hdl, S40_ATT_HDL_CMD_VAL, g_cmd_rsp_staging, tx_len, ATT_OP_NOTIFY);
                if (nrc != BLE_CMD_RET_SUCESS) {
                    s40_br50_ble_state_lock();
                    if (g_last_rsp_n == tx_len) {
                        g_pending_rsp_hdl = hdl;
                        g_pending_rsp_notify = true;
                    }
                    s40_br50_ble_state_unlock();
                }
            }
        }
    } else if (att_handle == S40_ATT_HDL_OTA_VAL && g_ota_cb != NULL) { (void)g_ota_cb(buf, len); }
    return 0;
}

static void s40_ble_set_stage(const char *stage)
{ s40_br50_ble_state_lock(); g_ble_stage = stage; s40_br50_ble_state_unlock(); }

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
    if (hdl == NULL || pkt_type != HCI_EVENT_PACKET || pkt == NULL || size < 5u ||
        pkt[0] != HCI_EVENT_DISCONNECTION_COMPLETE || pkt[1] < 4u || pkt[2] != 0u) { return; }
    s40_br50_gfps_on_disconnect(hdl);
    s40_br50_ble_state_lock();
    if (hdl == g_ble_hdl) {
        g_ccc_bas = 0u; g_ccc_cmd = 0u; g_ccc_evt = 0u; g_last_rsp_n = 0u;
        g_bat_notified_pct = 0xFFu;
        g_pending_rsp_notify = false; g_pending_evt_notify = false; g_pending_rsp_hdl = NULL;
        ++g_restart_requests;
    } else if (hdl == g_pending_rsp_hdl) {
        g_pending_rsp_notify = false; g_pending_rsp_hdl = NULL;
    }
    s40_br50_ble_state_unlock();
    s40_br50_ble_mark_adv_dirty();
}

void *s40_br50_ble_peek_fp_gatt_hdl(void)
{
    return g_fp_gatt_hdl;
}

bool s40_br50_ble_is_control_con_handle(uint16_t con_handle)
{
    if (con_handle == 0u || !g_ble_state_ready) { return false; }
    s40_br50_ble_state_lock();
    void *primary = g_ble_hdl;
    void *fp      = g_fp_gatt_hdl;
    s40_br50_ble_state_unlock();
    if (primary != NULL && app_ble_get_hdl_con_handle(primary) == con_handle) { return true; }
    if (fp != NULL && app_ble_get_hdl_con_handle(fp) == con_handle) { return true; }
    return false;
}

void *s40_br50_ble_get_or_alloc_fp_gatt_hdl(const uint8_t mac_le[6])
{
    if (mac_le == NULL || !g_ble_state_ready || g_ble_hdl == NULL) {
        return NULL;
    }
    if (g_fp_gatt_hdl == NULL) {
        void *fp = app_ble_hdl_alloc();
        if (fp == NULL) {
            return NULL;
        }
        uint8_t addr_copy[6];
        memcpy(addr_copy, mac_le, 6u);
        (void)app_ble_no_profile_flag_set(fp, 0u);
        if (app_ble_set_mac_addr(fp, addr_copy) != 0 ||
            app_ble_profile_set(fp, k_s40_att_profile_db) != 0 ||
            app_ble_att_read_callback_register(fp, s40_att_read_cb) != 0 ||
            app_ble_att_write_callback_register(fp, s40_att_write_cb) != 0 ||
            app_ble_hci_event_callback_register(fp, s40_ble_hci_cb) != 0) {
            (void)app_ble_hdl_free(fp);
            return NULL;
        }
        (void)app_ble_adv_address_type_set(fp, 1u);
        g_fp_gatt_hdl = fp;
    } else if (app_ble_get_hdl_con_handle(g_fp_gatt_hdl) == 0u) {
        uint8_t addr_copy[6];
        memcpy(addr_copy, mac_le, 6u);
        (void)app_ble_set_mac_addr(g_fp_gatt_hdl, addr_copy);
        (void)app_ble_adv_address_type_set(g_fp_gatt_hdl, 1u);
    }
    return g_fp_gatt_hdl;
}

void s40_br50_ble_poll(uint32_t now_ms)
{
    if (!g_ble_state_ready) { return; }
    s40_br50_ble_state_lock();
    const uint32_t request = g_restart_requests;
    void *hdl = g_ble_hdl;
    s40_br50_ble_state_unlock();
    if (hdl == NULL) { return; }

    const uint16_t con_handle = app_ble_get_hdl_con_handle(hdl);
    const bool primary_conn = (con_handle != 0u);
    if (primary_conn != g_prev_primary_conn) {
        g_prev_primary_conn = primary_conn;
        g_conn_param_req_sent = false;
        g_conn_established_ms = now_ms;
        s40_br50_ble_mark_adv_dirty();
    }
    if (primary_conn && !g_conn_param_req_sent && (uint32_t)(now_ms - g_conn_established_ms) >= 1500u) {
        g_conn_param_req_sent = true;
        (void)ble_op_conn_param_request(con_handle, &g_s40_ble_conn_param);
    }

    /* Flush any command/telemetry notifications deferred by BLE TX buffer contention under A2DP/CIS. */
    {
        void *rsp_hdl = NULL;
        uint16_t rsp_len = 0u;
        void *evt_hdl = NULL;
        uint16_t evt_len = 0u;

        s40_br50_ble_state_lock();
        if (g_pending_rsp_notify && g_pending_rsp_hdl != NULL &&
            g_last_rsp_n >= 10u && g_last_rsp_n <= sizeof(g_last_rsp) &&
            (g_ccc_cmd & 0x0001u) != 0u) {
            rsp_hdl = g_pending_rsp_hdl;
            rsp_len = g_last_rsp_n;
            memcpy(g_poll_rsp_copy, g_last_rsp, rsp_len);
        } else {
            g_pending_rsp_notify = false;
        }
        if (g_pending_evt_notify && primary_conn &&
            g_last_evt_n >= 10u && g_last_evt_n <= sizeof(g_last_evt) &&
            (g_ccc_evt & 0x0001u) != 0u) {
            evt_hdl = hdl;
            evt_len = g_last_evt_n;
            memcpy(g_poll_evt_copy, g_last_evt, evt_len);
        } else if (!primary_conn) {
            g_pending_evt_notify = false;
        }
        s40_br50_ble_state_unlock();

        if (rsp_hdl != NULL) {
            if (app_ble_get_hdl_con_handle(rsp_hdl) == 0u ||
                app_ble_att_send_data(rsp_hdl, S40_ATT_HDL_CMD_VAL, g_poll_rsp_copy, rsp_len, ATT_OP_NOTIFY) == BLE_CMD_RET_SUCESS) {
                s40_br50_ble_state_lock();
                g_pending_rsp_notify = false;
                s40_br50_ble_state_unlock();
            }
        }
        if (evt_hdl != NULL) {
            if (app_ble_att_send_data(evt_hdl, S40_ATT_HDL_EVT_VAL, g_poll_evt_copy, evt_len, ATT_OP_NOTIFY) == BLE_CMD_RET_SUCESS) {
                s40_br50_ble_state_lock();
                g_pending_evt_notify = false;
                s40_br50_ble_state_unlock();
            }
        }
    }

    if (!primary_conn && request != g_completed_restart &&
        now_ms - g_last_restart_ms >= S40_ADV_RETRY_MS) {
        g_last_restart_ms = now_ms;
        s40_br50_ble_stop_fp_legacy_adv();
        const int rc = s40_ble_start_advertising(hdl);
        s40_br50_ble_state_lock(); ++g_restart_attempts; g_restart_rc = rc; s40_br50_ble_state_unlock();
        if (rc == S40_OK) { g_completed_restart = request; }
    }

    s40_br50_ble_reconcile_adv_poll(hdl, primary_conn, now_ms);
}

const uint8_t *s40_br50_ble_get_att_db(void)
{
    return k_s40_att_profile_db;
}

void s40_br50_ble_bind_callbacks(s40_hal_gatt_cmd_cb_t cmd_cb,
                                 s40_hal_gatt_ota_cb_t ota_cb, s40_hal_bat_pct_cb_t bat_cb)
{
    if (!g_ble_state_ready) { g_ble_state_ready = s40_br50_ble_state_init() == 0; }
    g_cmd_cb = cmd_cb; g_ota_cb = ota_cb; g_bat_cb = bat_cb;
}

int s40_br50_ble_start_stack(uint8_t address[6])
{
    if (!g_ble_state_ready) { return S40_ERR_IO; }
    if (g_ble_hdl != NULL) { return S40_OK; }
    s40_br50_ble_set_base_mac(address);
    s40_ble_set_stage("callbacks");
    if (g_cmd_cb == NULL || g_ota_cb == NULL || g_bat_cb == NULL) { return S40_ERR_STATE; }
    le_device_db_init();
    s40_ble_set_stage("sm");
    const u8 auth_req = SM_AUTHREQ_SECURE_CONNECTION | SM_AUTHREQ_BONDING;
    const u8 lea_auth_req = SM_AUTHREQ_SECURE_CONNECTION | SM_AUTHREQ_BONDING | SM_AUTHREQ_MITM_PROTECTION;
    if (app_ble_sm_init(IO_CAPABILITY_NO_INPUT_NO_OUTPUT, auth_req, 7u, 0u) != 0) { return S40_ERR_IO; }
    if (le_audio_sm_setup_init != NULL) { le_audio_sm_setup_init(IO_CAPABILITY_NO_INPUT_NO_OUTPUT, lea_auth_req, 7u, 0u); }
    s40_ble_set_stage("stack");
    if (app_ble_init() != 0) { return S40_ERR_IO; }
    ble_op_multi_att_send_init(g_att_ram_buf, sizeof(g_att_ram_buf), 517u);
    (void)ble_vendor_set_default_att_mtu(517u);
    s40_ble_set_stage("handle");
    void *hdl = app_ble_hdl_alloc();
    if (hdl == NULL) { (void)app_ble_exit(); return S40_ERR_IO; }
    s40_ble_set_stage("profile");
    if (app_ble_set_mac_addr(hdl, address) != 0 || app_ble_profile_set(hdl, k_s40_att_profile_db) != 0 ||
        app_ble_att_read_callback_register(hdl, s40_att_read_cb) != 0 ||
        app_ble_att_write_callback_register(hdl, s40_att_write_cb) != 0 ||
        app_ble_hci_event_callback_register(hdl, s40_ble_hci_cb) != 0 ||
        s40_ble_start_advertising(hdl) != S40_OK) {
        (void)app_ble_hdl_free(hdl); (void)app_ble_exit(); return S40_ERR_IO;
    }
    s40_br50_ble_state_lock(); g_ble_hdl = hdl; s40_br50_ble_state_unlock();
    return S40_OK;
}

bool s40_hal_ble_diag(s40_ble_diag_t *out)
{
    if (out == NULL || !g_ble_state_ready) { return false; }
    s40_br50_ble_state_lock();
    void *hdl = g_ble_hdl;
    *out = (s40_ble_diag_t){
        .stage = g_ble_stage, .restart_requests = g_restart_requests,
        .restart_attempts = g_restart_attempts, .restart_rc = g_restart_rc, .commands = g_command_count,
    };
    s40_br50_ble_controller_diag(out);
    s40_br50_ble_state_unlock();
    out->adv_requested = hdl != NULL && app_ble_adv_state_get(hdl) == 1;
    out->connected = hdl != NULL && app_ble_get_hdl_con_handle(hdl) != 0u;
    return true;
}

void s40_hal_bt_notify_battery_1pct(uint8_t pct)
{
    uint8_t clamped = (pct > 100u) ? 100u : pct;
    s40_br50_ble_state_lock();
    bool beacon_chg = (clamped != g_bat_pct);
    bool bas_chg    = (clamped != g_bat_notified_pct);
    bool hfp_chg    = (clamped != g_bat_hfp_pct);
    g_bat_pct = clamped;
    uint8_t flags = g_beacon_flags;
    void *hdl = (bas_chg && g_ble_state_ready && (g_ccc_bas & 0x0001u) != 0u) ? g_ble_hdl : NULL;
    if (hdl != NULL) { g_bat_notified_pct = clamped; }
    if (hfp_chg) { g_bat_hfp_pct = clamped; }
    s40_br50_ble_state_unlock();
    if (hdl != NULL) { (void)app_ble_att_send_data(hdl, S40_ATT_HDL_BAS_LVL, &clamped, 1u, ATT_OP_NOTIFY); }
    s40_br50_lea_notify_battery_1pct(clamped);
    if (hfp_chg) { s40_br50_bt_notify_hfp_battery(); }
    if (beacon_chg) { (void)s40_br50_ble_update_beacon(clamped, flags); }
}

void s40_hal_bt_update_beacon_status(uint8_t pct, uint8_t beacon_flags)
{
    uint8_t clamped = (pct > 100u) ? 100u : pct;
    uint8_t norm_flags = (uint8_t)(beacon_flags | PHON_BEACON_FLAG_CONNECTABLE);
    s40_br50_ble_state_lock();
    bool pct_chg = (clamped != g_bat_pct);
    bool flg_chg = (norm_flags != g_beacon_flags);
    bool bas_chg = (clamped != g_bat_notified_pct);
    bool hfp_chg = (clamped != g_bat_hfp_pct);
    g_bat_pct = clamped;
    g_beacon_flags = norm_flags;
    void *hdl = (bas_chg && g_ble_state_ready && (g_ccc_bas & 0x0001u) != 0u) ? g_ble_hdl : NULL;
    if (hdl != NULL) { g_bat_notified_pct = clamped; }
    if (hfp_chg) { g_bat_hfp_pct = clamped; }
    s40_br50_ble_state_unlock();
    if (hdl != NULL) { (void)app_ble_att_send_data(hdl, S40_ATT_HDL_BAS_LVL, &clamped, 1u, ATT_OP_NOTIFY); }
    if (pct_chg || bas_chg || hfp_chg) { s40_br50_lea_notify_battery_1pct(clamped); }
    if (hfp_chg) { s40_br50_bt_notify_hfp_battery(); }
    if (pct_chg || flg_chg) { (void)s40_br50_ble_update_beacon(clamped, norm_flags); }
}

int s40_hal_gatt_notify_telemetry(uint8_t evt_id, const uint8_t *payload, uint16_t len)
{
    if ((len > 0u && payload == NULL) || len > 240u) { return S40_ERR_ARG; }
    uint8_t pkt[256];
    const uint16_t plen = (uint16_t)(1u + len), pkt_n = (uint16_t)(9u + plen);
    pkt[0] = PHON_FRAME_MAGIC_0; pkt[1] = PHON_FRAME_MAGIC_1;
    pkt[2] = PHON_PROTO_VER; pkt[4] = PHON_EVT_NOTIFY;
    pkt[5] = (uint8_t)(plen & 0xFFu); pkt[6] = (uint8_t)((plen >> 8u) & 0xFFu); pkt[7] = evt_id;
    if (len > 0u) { memcpy(&pkt[8], payload, len); }
    s40_br50_ble_state_lock();
    pkt[3] = ++g_evt_seq;
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0u; i < (size_t)(7u + plen); ++i) {
        crc ^= (uint16_t)((uint16_t)pkt[i] << 8u);
        for (uint8_t b = 0u; b < 8u; ++b) { crc = ((crc & 0x8000u) != 0u) ? (uint16_t)((crc << 1u) ^ 0x1021u) : (uint16_t)(crc << 1u); }
    }
    pkt[7u + plen] = (uint8_t)(crc & 0xFFu); pkt[8u + plen] = (uint8_t)((crc >> 8u) & 0xFFu);
    memcpy(g_last_evt, pkt, pkt_n); g_last_evt_n = pkt_n;
    g_pending_evt_notify = false;
    void *hdl = (g_ble_state_ready && (g_ccc_evt & 0x0001u) != 0u) ? g_ble_hdl : NULL;
    s40_br50_ble_state_unlock();
    if (hdl == NULL) { return S40_ERR_STATE; }
    if (app_ble_att_send_data(hdl, S40_ATT_HDL_EVT_VAL, pkt, pkt_n, ATT_OP_NOTIFY) == BLE_CMD_RET_SUCESS) {
        return S40_OK;
    }
    s40_br50_ble_state_lock();
    g_pending_evt_notify = true;
    s40_br50_ble_state_unlock();
    return S40_ERR_IO;
}
