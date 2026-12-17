/*
 * JL7083F6 (br50) Real BLE 5.4 ATT/GATT Server ("Phon-S40", UUID 50484F4E-...)
 *
 * Hosts GAP (0x1800), DIS (0x180A), 1% BAS (0x180F), Phon S40 Control/Telemetry/
 * OTA (50484F4E-...), and registers PACS (0x1850), ASCS (0x184E), BASS (0x184F)
 * in the ATT database via phon_br50_lea_gatt_register().
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "phon/proto/gatt_wire.h"
#include "phon/hal/types.h"
#include "phon/hal/bt_radio.h"
#include "phon/hal/pm.h"
#include "app_config.h"
#include "ble_advertising.h"
#include "gfps_gatt.h"
#include "system/includes.h"
#include "btstack/bluetooth.h"
#include "btstack/le/att.h"
#include "btstack/le/ble_api.h"
#include "app_ble_spp_api.h"

#define PHON_ATT_HDL_GAP_NAME 0x0003u
#define PHON_ATT_HDL_FW_REV   0x0007u
#define PHON_ATT_HDL_BAS_LVL 0x000Au
#define PHON_ATT_HDL_BAS_CCC 0x000Bu
#define PHON_ATT_HDL_CMD_VAL 0x000Eu
#define PHON_ATT_HDL_CMD_CCC 0x000Fu
#define PHON_ATT_HDL_EVT_VAL 0x0011u
#define PHON_ATT_HDL_EVT_CCC 0x0012u
#define PHON_ATT_HDL_OTA_VAL 0x0014u
#define PHON_ATT_LEA_BASE       0x1000u
#define PHON_ADV_RETRY_MS       100u
#define PHON_BLE_TX_QUEUE_CAP   8u
#define PHON_BLE_TX_DRAIN_BURST 4u
#define PHON_BLE_HYDRATION_MS   5000u
#define PHON_BLE_CMD_ACTIVE_MS  1500u
#define PHON_BLE_CONN_PARAM_MS  3500u

typedef struct {
    void    *hdl;
    uint16_t att_handle;
    uint16_t len;
    uint32_t seq;
    uint8_t  data[512];
} phon_ble_tx_slot_t;

extern void le_device_db_init(void);
extern void le_audio_sm_setup_init(io_capability_t io_type, u8 auth_req,
                                   uint8_t min_key_size, u8 security_en) __attribute__((weak));
extern void phon_br50_lea_notify_battery_1pct(uint8_t pct);
extern void phon_br50_bt_notify_hfp_battery(void);

static bool g_ble_state_ready;
static bool g_gatt_locks_ready;
static bool g_prev_primary_conn;
static bool g_primary_conn_active;
static bool g_has_cmd_activity;
static OS_MUTEX g_cmd_staging_lock;
static OS_MUTEX g_ble_tx_send_lock;
static void *g_ble_hdl;
static void *g_fp_gatt_hdl;
static const char *g_ble_stage = "pending";
static uint32_t g_restart_requests, g_completed_restart, g_restart_attempts, g_last_restart_ms, g_command_count;
static int g_restart_rc;
static uint8_t  g_bat_pct = 100u, g_bat_notified_pct = 0xFFu, g_bat_hfp_pct = 0xFFu;
static uint8_t  g_beacon_flags = PHON_BEACON_FLAG_CONNECTABLE, g_evt_seq;
static uint16_t g_ccc_bas, g_ccc_cmd, g_ccc_evt, g_last_rsp_n, g_last_evt_n;
static phon_hal_gatt_cmd_cb_t g_cmd_cb;
static phon_hal_gatt_ota_cb_t g_ota_cb;
static phon_hal_bat_pct_cb_t  g_bat_cb;
static uint8_t  g_last_rsp[512], g_last_evt[256];
static uint8_t  g_cmd_rsp_staging[512];
static uint8_t  g_poll_tx_copy[512];
static phon_ble_tx_slot_t g_tx_queue[PHON_BLE_TX_QUEUE_CAP];
static uint8_t  g_tx_head, g_tx_count;
static uint32_t g_tx_seq_gen;
static bool     g_conn_param_req_sent;
static uint32_t g_conn_established_ms;
static uint32_t g_conn_window_start_ms;
static uint32_t g_last_cmd_ms;
static struct conn_update_param_t g_phon_ble_conn_param = {
    .interval_min = 12u,  /* 15.0 ms */
    .interval_max = 24u,  /* 30.0 ms */
    .latency      = 0u,
    .timeout      = 500u, /* 5000 ms supervision timeout */
};
static uint8_t  g_att_ram_buf[2048] __attribute__((aligned(4)));

/* BTstack ATT DB: GAP (0x1800) + DIS (0x180A) + BAS (0x180F) + Phon S40 (50484F4E-...) + GFPS v2 (0xFE2C) */
static const uint8_t k_phon_att_profile_db[] = {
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

static void phon_ble_tx_copy_slot(phon_ble_tx_slot_t *dst, const phon_ble_tx_slot_t *src)
{
    dst->hdl        = src->hdl;
    dst->att_handle = src->att_handle;
    dst->len        = src->len;
    dst->seq        = src->seq;
    memcpy(dst->data, src->data, src->len);
}

/* Caller holds phon_br50_ble_state_lock(). */
static bool phon_ble_tx_enqueue_locked(void *hdl, uint16_t att_handle,
                                       const uint8_t *data, uint16_t len)
{
    if (hdl == NULL || data == NULL || len == 0u || len > sizeof(g_tx_queue[0].data)) {
        return false;
    }
    if (g_tx_count >= PHON_BLE_TX_QUEUE_CAP) {
        /* Prefer evicting oldest telemetry so command responses are preserved. */
        uint8_t evict_pos = PHON_BLE_TX_QUEUE_CAP;
        for (uint8_t i = 0u; i < g_tx_count; ++i) {
            const uint8_t idx = (uint8_t)((g_tx_head + i) % PHON_BLE_TX_QUEUE_CAP);
            if (g_tx_queue[idx].att_handle == PHON_ATT_HDL_EVT_VAL) {
                evict_pos = i;
                break;
            }
        }
        if (evict_pos == PHON_BLE_TX_QUEUE_CAP) {
            if (att_handle == PHON_ATT_HDL_EVT_VAL) {
                return false;
            }
            evict_pos = 0u;
        }
        for (uint8_t i = evict_pos; (uint8_t)(i + 1u) < g_tx_count; ++i) {
            const uint8_t dst = (uint8_t)((g_tx_head + i) % PHON_BLE_TX_QUEUE_CAP);
            const uint8_t src = (uint8_t)((g_tx_head + i + 1u) % PHON_BLE_TX_QUEUE_CAP);
            phon_ble_tx_copy_slot(&g_tx_queue[dst], &g_tx_queue[src]);
        }
        --g_tx_count;
    }
    const uint8_t tail = (uint8_t)((g_tx_head + g_tx_count) % PHON_BLE_TX_QUEUE_CAP);
    phon_ble_tx_slot_t *slot = &g_tx_queue[tail];
    slot->hdl        = hdl;
    slot->att_handle = att_handle;
    slot->len        = len;
    slot->seq        = ++g_tx_seq_gen;
    memcpy(slot->data, data, len);
    ++g_tx_count;
    return true;
}

/* Caller holds phon_br50_ble_state_lock(). */
static void phon_ble_tx_pop_head_locked(void)
{
    if (g_tx_count == 0u) {
        return;
    }
    g_tx_head = (uint8_t)((g_tx_head + 1u) % PHON_BLE_TX_QUEUE_CAP);
    --g_tx_count;
    if (g_tx_count == 0u) {
        g_tx_head = 0u;
    }
}

/* Caller holds phon_br50_ble_state_lock(). */
static void phon_ble_tx_drop_hdl_locked(void *hdl)
{
    if (hdl == NULL || g_tx_count == 0u) {
        return;
    }
    uint8_t w = 0u;
    for (uint8_t i = 0u; i < g_tx_count; ++i) {
        const uint8_t src = (uint8_t)((g_tx_head + i) % PHON_BLE_TX_QUEUE_CAP);
        if (g_tx_queue[src].hdl != hdl) {
            const uint8_t dst = (uint8_t)((g_tx_head + w) % PHON_BLE_TX_QUEUE_CAP);
            if (dst != src) {
                phon_ble_tx_copy_slot(&g_tx_queue[dst], &g_tx_queue[src]);
            }
            ++w;
        }
    }
    g_tx_count = w;
    if (g_tx_count == 0u) {
        g_tx_head = 0u;
    }
}

static int phon_ble_send_or_enqueue(void *hdl, uint16_t att_handle,
                                    uint8_t *data, uint16_t len)
{
    if (hdl == NULL || data == NULL || len == 0u || len > sizeof(g_tx_queue[0].data)) {
        return PHON_ERR_ARG;
    }
    (void)os_mutex_pend(&g_ble_tx_send_lock, 0);
    phon_br50_ble_state_lock();
    if (app_ble_get_hdl_con_handle(hdl) == 0u) {
        phon_br50_ble_state_unlock();
        (void)os_mutex_post(&g_ble_tx_send_lock);
        return PHON_ERR_STATE;
    }
    if (g_tx_count > 0u) {
        const bool queued = phon_ble_tx_enqueue_locked(hdl, att_handle, data, len);
        phon_br50_ble_state_unlock();
        (void)os_mutex_post(&g_ble_tx_send_lock);
        return queued ? PHON_ERR_IO : PHON_ERR_BUSY;
    }
    phon_br50_ble_state_unlock();

    const int nrc = app_ble_att_send_data(hdl, att_handle, data, len, ATT_OP_NOTIFY);
    if (nrc == BLE_CMD_RET_SUCESS) {
        (void)os_mutex_post(&g_ble_tx_send_lock);
        return PHON_OK;
    }

    phon_br50_ble_state_lock();
    if (app_ble_get_hdl_con_handle(hdl) != 0u) {
        (void)phon_ble_tx_enqueue_locked(hdl, att_handle, data, len);
    }
    phon_br50_ble_state_unlock();
    (void)os_mutex_post(&g_ble_tx_send_lock);
    return PHON_ERR_IO;
}

static void phon_ble_drain_tx_fifo(void)
{
    (void)os_mutex_pend(&g_ble_tx_send_lock, 0);
    unsigned attempts = 0u;
    for (unsigned iter = 0u; iter < PHON_BLE_TX_QUEUE_CAP && attempts < PHON_BLE_TX_DRAIN_BURST; ++iter) {
        void *tx_hdl = NULL;
        uint16_t tx_att = 0u;
        uint16_t tx_len = 0u;
        uint32_t tx_seq = 0u;
        bool drop_stale = false;

        phon_br50_ble_state_lock();
        if (g_tx_count == 0u) {
            phon_br50_ble_state_unlock();
            break;
        }
        const phon_ble_tx_slot_t *head = &g_tx_queue[g_tx_head];
        const bool hdl_conn = (head->hdl != NULL && app_ble_get_hdl_con_handle(head->hdl) != 0u);
        const bool ccc_ok = (head->att_handle == PHON_ATT_HDL_CMD_VAL)
                                ? ((g_ccc_cmd & 0x0001u) != 0u)
                                : ((head->att_handle == PHON_ATT_HDL_EVT_VAL)
                                       ? ((g_ccc_evt & 0x0001u) != 0u)
                                       : true);
        if (!hdl_conn || !ccc_ok) {
            phon_ble_tx_pop_head_locked();
            drop_stale = true;
        } else {
            tx_hdl = head->hdl;
            tx_att = head->att_handle;
            tx_len = head->len;
            tx_seq = head->seq;
            memcpy(g_poll_tx_copy, head->data, tx_len);
        }
        phon_br50_ble_state_unlock();

        if (drop_stale) {
            continue;
        }
        ++attempts;
        if (app_ble_att_send_data(tx_hdl, tx_att, g_poll_tx_copy, tx_len, ATT_OP_NOTIFY) != BLE_CMD_RET_SUCESS) {
            break; /* Keep unsent head in FIFO order until next poll. */
        }
        phon_br50_ble_state_lock();
        if (g_tx_count > 0u && g_tx_queue[g_tx_head].seq == tx_seq) {
            phon_ble_tx_pop_head_locked();
        }
        phon_br50_ble_state_unlock();
    }
    (void)os_mutex_post(&g_ble_tx_send_lock);
}

#ifndef PHON_BUILD_STR
#define PHON_BUILD_STR "dev"
#endif

static uint16_t phon_att_read_cb(void *hdl, uint16_t con_handle, uint16_t att_handle,
                                uint16_t offset, uint8_t *buffer, uint16_t buffer_size)
{
    (void)con_handle;
    if (phon_br50_gfps_handles_att(att_handle)) {
        return phon_br50_gfps_att_read(hdl, att_handle, offset, buffer, buffer_size);
    }
    if (att_handle == PHON_ATT_HDL_FW_REV) {
        const char *rev = PHON_BUILD_STR;
        const uint16_t tot = (rev != NULL) ? (uint16_t)strlen(rev) : 0u;
        if (offset >= tot) { return 0u; }
        uint16_t rem = (uint16_t)(tot - offset);
        if (buffer != NULL) {
            if (rem > buffer_size) { rem = buffer_size; }
            memcpy(buffer, rev + offset, rem);
        }
        return rem;
    }
    if (att_handle == PHON_ATT_HDL_GAP_NAME) {
        const char *name = phon_hal_bt_get_device_name();
        const uint16_t tot = (name != NULL) ? (uint16_t)strlen(name) : 0u;
        if (offset >= tot) { return 0u; }
        uint16_t rem = (uint16_t)(tot - offset);
        if (buffer != NULL) {
            if (rem > buffer_size) { rem = buffer_size; }
            memcpy(buffer, name + offset, rem);
        }
        return rem;
    }
    if (att_handle == PHON_ATT_HDL_BAS_LVL) {
        uint8_t bat_val;
        if (g_bat_cb != NULL) {
            bat_val = g_bat_cb();
            if (bat_val > 100u) { bat_val = 100u; }
            phon_br50_ble_state_lock();
            g_bat_pct = bat_val;
            phon_br50_ble_state_unlock();
        } else {
            phon_br50_ble_state_lock();
            bat_val = g_bat_pct;
            phon_br50_ble_state_unlock();
        }
        if (buffer != NULL && buffer_size >= 1u && offset == 0u) { buffer[0] = bat_val; }
        return (offset == 0u) ? 1u : 0u;
    }
    if (att_handle == PHON_ATT_HDL_CMD_VAL || att_handle == PHON_ATT_HDL_EVT_VAL) {
        const bool is_cmd = (att_handle == PHON_ATT_HDL_CMD_VAL);
        const uint16_t cap = is_cmd ? (uint16_t)sizeof(g_last_rsp) : (uint16_t)sizeof(g_last_evt);
        uint16_t rem = 0u;
        phon_br50_ble_state_lock();
        uint16_t tot = is_cmd ? g_last_rsp_n : g_last_evt_n;
        if (tot > cap) { tot = cap; }
        if (offset < tot) {
            rem = (uint16_t)(tot - offset);
            if (buffer != NULL) {
                if (rem > buffer_size) { rem = buffer_size; }
                memcpy(buffer, &(is_cmd ? g_last_rsp : g_last_evt)[offset], rem);
            }
        }
        phon_br50_ble_state_unlock();
        return rem;
    }
    phon_br50_ble_state_lock();
    uint16_t ccc = (att_handle == PHON_ATT_HDL_BAS_CCC) ? g_ccc_bas
                 : (att_handle == PHON_ATT_HDL_CMD_CCC) ? g_ccc_cmd
                 : (att_handle == PHON_ATT_HDL_EVT_CCC) ? g_ccc_evt : 0xFFFFu;
    phon_br50_ble_state_unlock();
    if (ccc == 0xFFFFu || offset >= 2u) { return 0u; }
    uint16_t count = (uint16_t)(2u - offset);
    if (buffer != NULL) {
        if (count > buffer_size) { count = buffer_size; }
        const uint8_t bytes[2] = {(uint8_t)ccc, (uint8_t)(ccc >> 8u)};
        memcpy(buffer, bytes + offset, count);
    }
    return count;
}

static int phon_att_write_cb(void *hdl, uint16_t con_handle, uint16_t att_handle,
                            uint16_t tx_mode, uint16_t offset, uint8_t *buf, uint16_t len)
{
    (void)con_handle; (void)tx_mode; (void)offset;
    if (buf == NULL || len == 0u) { return 0; }
    if (phon_br50_gfps_handles_att(att_handle)) {
        return phon_br50_gfps_att_write(hdl, att_handle, buf, len);
    }
    if (att_handle == PHON_ATT_HDL_BAS_CCC && len >= 2u) {
        const uint16_t new_ccc = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8u));
        uint8_t push_pct = 0u;
        void *push_hdl = NULL;
        phon_br50_ble_state_lock();
        g_ccc_bas = new_ccc;
        if ((new_ccc & 0x0001u) != 0u) {
            push_pct = (g_bat_cb != NULL) ? g_bat_cb() : g_bat_pct;
            if (push_pct > 100u) { push_pct = 100u; }
            g_bat_pct = push_pct;
            g_bat_notified_pct = push_pct;
            push_hdl = g_ble_hdl;
        }
        phon_br50_ble_state_unlock();
        if (push_hdl != NULL) {
            (void)app_ble_att_send_data(push_hdl, PHON_ATT_HDL_BAS_LVL, &push_pct, 1u, ATT_OP_NOTIFY);
        }
    } else if (att_handle == PHON_ATT_HDL_CMD_CCC && len >= 2u) {
        phon_br50_ble_state_lock(); g_ccc_cmd = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8u)); phon_br50_ble_state_unlock();
    } else if (att_handle == PHON_ATT_HDL_EVT_CCC && len >= 2u) {
        phon_br50_ble_state_lock(); g_ccc_evt = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8u)); phon_br50_ble_state_unlock();
    } else if (att_handle == PHON_ATT_HDL_CMD_VAL && g_cmd_cb != NULL) {
        (void)os_mutex_pend(&g_cmd_staging_lock, 0);
        const uint32_t now_cmd_ms = phon_hal_uptime_ms();
        phon_br50_ble_state_lock();
        ++g_command_count;
        if (hdl == g_ble_hdl) {
            if (!g_primary_conn_active) {
                g_primary_conn_active = true;
                g_conn_window_start_ms = now_cmd_ms;
            }
            g_last_cmd_ms = now_cmd_ms;
            g_has_cmd_activity = true;
        }
        phon_br50_ble_state_unlock();
        uint16_t tx_len = (uint16_t)sizeof(g_cmd_rsp_staging);
        g_cmd_rsp_staging[0] = 0u;
        (void)g_cmd_cb(buf, len, g_cmd_rsp_staging, &tx_len);
        if (tx_len >= 10u && tx_len <= sizeof(g_last_rsp) &&
            g_cmd_rsp_staging[0] == PHON_FRAME_MAGIC_0 &&
            g_cmd_rsp_staging[1] == PHON_FRAME_MAGIC_1) {
            phon_br50_ble_state_lock();
            memcpy(g_last_rsp, g_cmd_rsp_staging, tx_len);
            g_last_rsp_n = tx_len;
            const bool send_notify = (hdl != NULL && (g_ccc_cmd & 0x0001u) != 0u);
            phon_br50_ble_state_unlock();
            if (send_notify) {
                (void)phon_ble_send_or_enqueue(hdl, PHON_ATT_HDL_CMD_VAL,
                                               g_cmd_rsp_staging, tx_len);
            }
        }
        (void)os_mutex_post(&g_cmd_staging_lock);
    } else if (att_handle == PHON_ATT_HDL_OTA_VAL && g_ota_cb != NULL) { (void)g_ota_cb(buf, len); }
    return 0;
}

static void phon_ble_set_stage(const char *stage)
{ phon_br50_ble_state_lock(); g_ble_stage = stage; phon_br50_ble_state_unlock(); }

static int phon_ble_start_advertising(void *hdl)
{
    phon_ble_set_stage("adv_config");
    if (phon_br50_ble_configure_advertising(hdl) != 0) { return PHON_ERR_IO; }
    phon_ble_set_stage("adv_enable");
    if (phon_br50_ble_enable_advertising(hdl) != 0) { return PHON_ERR_IO; }
    phon_ble_set_stage("ready");
    return PHON_OK;
}

static void phon_ble_hci_cb(void *hdl, uint8_t pkt_type, uint16_t ch, uint8_t *pkt, uint16_t size)
{
    (void)ch;
    if (hdl == NULL || pkt_type != HCI_EVENT_PACKET || pkt == NULL || size < 5u ||
        pkt[0] != HCI_EVENT_DISCONNECTION_COMPLETE || pkt[1] < 4u || pkt[2] != 0u) { return; }
    phon_br50_gfps_on_disconnect(hdl);
    phon_br50_ble_state_lock();
    if (hdl == g_ble_hdl) {
        g_ccc_bas = 0u; g_ccc_cmd = 0u; g_ccc_evt = 0u; g_last_rsp_n = 0u;
        g_bat_notified_pct = 0xFFu;
        g_primary_conn_active = false;
        g_has_cmd_activity = false;
        ++g_restart_requests;
    }
    phon_ble_tx_drop_hdl_locked(hdl);
    phon_br50_ble_state_unlock();
    phon_br50_ble_mark_adv_dirty();
}

void *phon_br50_ble_peek_fp_gatt_hdl(void)
{
    return g_fp_gatt_hdl;
}

bool phon_br50_ble_is_control_con_handle(uint16_t con_handle)
{
    if (con_handle == 0u || !g_ble_state_ready) { return false; }
    phon_br50_ble_state_lock();
    void *primary = g_ble_hdl;
    void *fp      = g_fp_gatt_hdl;
    phon_br50_ble_state_unlock();
    if (primary != NULL && app_ble_get_hdl_con_handle(primary) == con_handle) { return true; }
    if (fp != NULL && app_ble_get_hdl_con_handle(fp) == con_handle) { return true; }
    return false;
}

void *phon_br50_ble_get_or_alloc_fp_gatt_hdl(const uint8_t mac_le[6])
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
            app_ble_profile_set(fp, k_phon_att_profile_db) != 0 ||
            app_ble_att_read_callback_register(fp, phon_att_read_cb) != 0 ||
            app_ble_att_write_callback_register(fp, phon_att_write_cb) != 0 ||
            app_ble_hci_event_callback_register(fp, phon_ble_hci_cb) != 0) {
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

void phon_br50_ble_poll(uint32_t now_ms)
{
    if (!g_ble_state_ready) { return; }
    phon_br50_ble_state_lock();
    const uint32_t request = g_restart_requests;
    void *hdl = g_ble_hdl;
    phon_br50_ble_state_unlock();
    if (hdl == NULL) { return; }

    const uint16_t con_handle = app_ble_get_hdl_con_handle(hdl);
    const bool primary_conn = (con_handle != 0u);
    if (primary_conn != g_prev_primary_conn) {
        g_prev_primary_conn = primary_conn;
        g_conn_param_req_sent = false;
        g_conn_established_ms = now_ms;
        phon_br50_ble_state_lock();
        g_primary_conn_active = primary_conn;
        g_conn_window_start_ms = now_ms;
        if (!primary_conn) {
            g_has_cmd_activity = false;
        }
        phon_br50_ble_state_unlock();
        phon_br50_ble_mark_adv_dirty();
    }
    if (primary_conn && !g_conn_param_req_sent &&
        (uint32_t)(now_ms - g_conn_established_ms) >= PHON_BLE_CONN_PARAM_MS) {
        g_conn_param_req_sent = true;
        (void)ble_op_conn_param_request(con_handle, &g_phon_ble_conn_param);
    }

    phon_br50_ble_state_lock();
    if (g_has_cmd_activity &&
        (uint32_t)(now_ms - g_last_cmd_ms) >= PHON_BLE_CMD_ACTIVE_MS &&
        (uint32_t)(g_last_cmd_ms - now_ms) >= 1000u) {
        g_has_cmd_activity = false;
    }
    phon_br50_ble_state_unlock();

    /* Drain command/telemetry TX FIFO in strict order under A2DP/LDAC/LE Audio contention. */
    phon_ble_drain_tx_fifo();

    if (!primary_conn && request != g_completed_restart &&
        now_ms - g_last_restart_ms >= PHON_ADV_RETRY_MS) {
        g_last_restart_ms = now_ms;
        phon_br50_ble_stop_fp_legacy_adv();
        const int rc = phon_ble_start_advertising(hdl);
        phon_br50_ble_state_lock(); ++g_restart_attempts; g_restart_rc = rc; phon_br50_ble_state_unlock();
        if (rc == PHON_OK) { g_completed_restart = request; }
    }

    phon_br50_ble_reconcile_adv_poll(hdl, primary_conn, now_ms);
}

bool phon_br50_ble_has_pending_notify(void)
{
    if (!g_ble_state_ready) { return false; }
    phon_br50_ble_state_lock();
    const bool pending = (g_tx_count > 0u);
    phon_br50_ble_state_unlock();
    return pending;
}

bool phon_br50_ble_is_hydration_window(uint32_t now_ms)
{
    if (!g_ble_state_ready) { return false; }
    phon_br50_ble_state_lock();
    const bool conn_window = g_primary_conn_active &&
                             (((uint32_t)(g_conn_window_start_ms - now_ms) < 1000u) ||
                              ((uint32_t)(now_ms - g_conn_window_start_ms) < PHON_BLE_HYDRATION_MS));
    const bool cmd_window = g_primary_conn_active && g_has_cmd_activity &&
                            (((uint32_t)(g_last_cmd_ms - now_ms) < 1000u) ||
                             ((uint32_t)(now_ms - g_last_cmd_ms) < PHON_BLE_CMD_ACTIVE_MS));
    phon_br50_ble_state_unlock();
    return conn_window || cmd_window;
}

const uint8_t *phon_br50_ble_get_att_db(void)
{
    return k_phon_att_profile_db;
}

void phon_br50_ble_bind_callbacks(phon_hal_gatt_cmd_cb_t cmd_cb,
                                 phon_hal_gatt_ota_cb_t ota_cb, phon_hal_bat_pct_cb_t bat_cb)
{
    if (!g_gatt_locks_ready) {
        g_gatt_locks_ready = (os_mutex_create(&g_cmd_staging_lock) == 0) &&
                             (os_mutex_create(&g_ble_tx_send_lock) == 0);
    }
    if (!g_ble_state_ready) {
        g_ble_state_ready = g_gatt_locks_ready && (phon_br50_ble_state_init() == 0);
    }
    g_cmd_cb = cmd_cb; g_ota_cb = ota_cb; g_bat_cb = bat_cb;
}

int phon_br50_ble_start_stack(uint8_t address[6])
{
    if (!g_ble_state_ready) { return PHON_ERR_IO; }
    if (g_ble_hdl != NULL) { return PHON_OK; }
    phon_br50_ble_set_base_mac(address);
    phon_ble_set_stage("callbacks");
    if (g_cmd_cb == NULL || g_ota_cb == NULL || g_bat_cb == NULL) { return PHON_ERR_STATE; }
    le_device_db_init();
    phon_ble_set_stage("sm");
    const u8 auth_req = SM_AUTHREQ_SECURE_CONNECTION | SM_AUTHREQ_BONDING;
    const u8 lea_auth_req = SM_AUTHREQ_SECURE_CONNECTION | SM_AUTHREQ_BONDING | SM_AUTHREQ_MITM_PROTECTION;
    if (app_ble_sm_init(IO_CAPABILITY_NO_INPUT_NO_OUTPUT, auth_req, 7u, 0u) != 0) { return PHON_ERR_IO; }
    if (le_audio_sm_setup_init != NULL) { le_audio_sm_setup_init(IO_CAPABILITY_NO_INPUT_NO_OUTPUT, lea_auth_req, 7u, 0u); }
    phon_ble_set_stage("stack");
    if (app_ble_init() != 0) { return PHON_ERR_IO; }
    ble_op_multi_att_send_init(g_att_ram_buf, sizeof(g_att_ram_buf), 517u);
    (void)ble_vendor_set_default_att_mtu(517u);
    phon_ble_set_stage("handle");
    void *hdl = app_ble_hdl_alloc();
    if (hdl == NULL) { (void)app_ble_exit(); return PHON_ERR_IO; }
    phon_ble_set_stage("profile");
    if (app_ble_set_mac_addr(hdl, address) != 0 || app_ble_profile_set(hdl, k_phon_att_profile_db) != 0 ||
        app_ble_att_read_callback_register(hdl, phon_att_read_cb) != 0 ||
        app_ble_att_write_callback_register(hdl, phon_att_write_cb) != 0 ||
        app_ble_hci_event_callback_register(hdl, phon_ble_hci_cb) != 0 ||
        phon_ble_start_advertising(hdl) != PHON_OK) {
        (void)app_ble_hdl_free(hdl); (void)app_ble_exit(); return PHON_ERR_IO;
    }
    phon_br50_ble_state_lock(); g_ble_hdl = hdl; phon_br50_ble_state_unlock();
    return PHON_OK;
}

bool phon_hal_ble_diag(phon_ble_diag_t *out)
{
    if (out == NULL || !g_ble_state_ready) { return false; }
    phon_br50_ble_state_lock();
    void *hdl = g_ble_hdl;
    *out = (phon_ble_diag_t){
        .stage = g_ble_stage, .restart_requests = g_restart_requests,
        .restart_attempts = g_restart_attempts, .restart_rc = g_restart_rc, .commands = g_command_count,
    };
    phon_br50_ble_controller_diag(out);
    phon_br50_ble_state_unlock();
    out->adv_requested = hdl != NULL && app_ble_adv_state_get(hdl) == 1;
    out->connected = hdl != NULL && app_ble_get_hdl_con_handle(hdl) != 0u;
    return true;
}

void phon_hal_bt_notify_battery_1pct(uint8_t pct)
{
    uint8_t clamped = (pct > 100u) ? 100u : pct;
    phon_br50_ble_state_lock();
    bool beacon_chg = (clamped != g_bat_pct);
    bool bas_chg    = (clamped != g_bat_notified_pct);
    bool hfp_chg    = (clamped != g_bat_hfp_pct);
    g_bat_pct = clamped;
    uint8_t flags = g_beacon_flags;
    void *hdl = (bas_chg && g_ble_state_ready && (g_ccc_bas & 0x0001u) != 0u) ? g_ble_hdl : NULL;
    if (hdl != NULL) { g_bat_notified_pct = clamped; }
    if (hfp_chg) { g_bat_hfp_pct = clamped; }
    phon_br50_ble_state_unlock();
    if (hdl != NULL) { (void)app_ble_att_send_data(hdl, PHON_ATT_HDL_BAS_LVL, &clamped, 1u, ATT_OP_NOTIFY); }
    if (beacon_chg) { phon_br50_lea_notify_battery_1pct(clamped); }
    if (hfp_chg) { phon_br50_bt_notify_hfp_battery(); }
    if (beacon_chg) { (void)phon_br50_ble_update_beacon(clamped, flags); }
}

void phon_hal_bt_update_beacon_status(uint8_t pct, uint8_t beacon_flags)
{
    uint8_t clamped = (pct > 100u) ? 100u : pct;
    uint8_t norm_flags = (uint8_t)(beacon_flags | PHON_BEACON_FLAG_CONNECTABLE);
    phon_br50_ble_state_lock();
    bool pct_chg = (clamped != g_bat_pct);
    bool flg_chg = (norm_flags != g_beacon_flags);
    bool bas_chg = (clamped != g_bat_notified_pct);
    bool hfp_chg = (clamped != g_bat_hfp_pct);
    g_bat_pct = clamped;
    g_beacon_flags = norm_flags;
    void *hdl = (bas_chg && g_ble_state_ready && (g_ccc_bas & 0x0001u) != 0u) ? g_ble_hdl : NULL;
    if (hdl != NULL) { g_bat_notified_pct = clamped; }
    if (hfp_chg) { g_bat_hfp_pct = clamped; }
    phon_br50_ble_state_unlock();
    if (hdl != NULL) { (void)app_ble_att_send_data(hdl, PHON_ATT_HDL_BAS_LVL, &clamped, 1u, ATT_OP_NOTIFY); }
    if (pct_chg) { phon_br50_lea_notify_battery_1pct(clamped); }
    if (hfp_chg) { phon_br50_bt_notify_hfp_battery(); }
    if (pct_chg || flg_chg) { (void)phon_br50_ble_update_beacon(clamped, norm_flags); }
}

int phon_hal_gatt_notify_telemetry(uint8_t evt_id, const uint8_t *payload, uint16_t len)
{
    if ((len > 0u && payload == NULL) || len > 240u) { return PHON_ERR_ARG; }
    uint8_t pkt[256];
    const uint16_t plen = (uint16_t)(1u + len), pkt_n = (uint16_t)(9u + plen);
    pkt[0] = PHON_FRAME_MAGIC_0; pkt[1] = PHON_FRAME_MAGIC_1;
    pkt[2] = PHON_PROTO_VER; pkt[4] = PHON_EVT_NOTIFY;
    pkt[5] = (uint8_t)(plen & 0xFFu); pkt[6] = (uint8_t)((plen >> 8u) & 0xFFu); pkt[7] = evt_id;
    if (len > 0u) { memcpy(&pkt[8], payload, len); }
    phon_br50_ble_state_lock();
    pkt[3] = ++g_evt_seq;
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0u; i < (size_t)(7u + plen); ++i) {
        crc ^= (uint16_t)((uint16_t)pkt[i] << 8u);
        for (uint8_t b = 0u; b < 8u; ++b) { crc = ((crc & 0x8000u) != 0u) ? (uint16_t)((crc << 1u) ^ 0x1021u) : (uint16_t)(crc << 1u); }
    }
    pkt[7u + plen] = (uint8_t)(crc & 0xFFu); pkt[8u + plen] = (uint8_t)((crc >> 8u) & 0xFFu);
    memcpy(g_last_evt, pkt, pkt_n); g_last_evt_n = pkt_n;
    void *hdl = (g_ble_state_ready && (g_ccc_evt & 0x0001u) != 0u) ? g_ble_hdl : NULL;
    phon_br50_ble_state_unlock();
    if (hdl == NULL) { return PHON_ERR_STATE; }
    return phon_ble_send_or_enqueue(hdl, PHON_ATT_HDL_EVT_VAL, pkt, pkt_n);
}
