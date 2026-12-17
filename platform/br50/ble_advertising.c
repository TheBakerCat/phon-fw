/* Phon BLE advertising, multi-handle D2/D3 beacons, and controller link diagnostics. */
#include "ble_advertising.h"
#include "gfps_gatt.h"
#include "lea_audio.h"
#include "phon/proto/gatt_wire.h"
#include "phon/proto/beacon_wire.h"

#include <string.h>

#include "btstack/bluetooth.h"
#include "btctrler/ble/hci_ll.h"
#include "app_ble_spp_api.h"
#include "os/os_api.h"
#include "phon/board/descriptor.h"
#include "phon/hal/bt_radio.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

#define PHON_ADV_EXT_NONCONN_NONSCAN          0x0000u
#define PHON_ADV_LEGACY_CONNECTABLE_SCANNABLE 0x0013u
#define PHON_ADV_GFPS_DISC_UNITS              144u /* 90 ms (<= 100 ms per GFPS spec) */
#define PHON_ADV_INTERVAL_UNITS               160u /* 100 ms default */
#define PHON_ADV_INTERVAL_CONNECTED_UNITS     338u /* 211.25 ms Apple/Android coexistence under Classic A2DP */
#define PHON_ADV_GFPS_ACCT_UNITS              400u /* 250 ms non-discoverable Account Filter */
#define PHON_GFPS_RPA_ROTATE_MS               (15u * 60u * 1000u)
#define PHON_ADV_PHY_1M                       1u
#define PHON_ADV_COMPLETE_DATA                3u
#define PHON_ADV_SID_SWIFT_PAIR               1u
#define PHON_ADV_SID_FINDMY_APPLE             2u
#define PHON_ADV_SID_FINDMY_GOOGLE            3u
#define PHON_HCI_ADV_PARAMS                   0x2036u
#define PHON_HCI_LE_ENH_CONN_V2               0x29u
#define PHON_HCI_REMOTE_NAME_COMPLETE         0x07u

static const uint8_t k_service_adv[] = {
    0x02, 0x01, 0x06,
    0x11, 0x07,
    PHON_UUID128_LE(PHON_GATT_SVC_SHORT_ID),
};

#define PHON_FEATURE_HINT_LO ((uint8_t)(PHON_S40_FEATURE_FLAGS & 0xFFU))
#define PHON_FEATURE_HINT_HI ((uint8_t)((PHON_S40_FEATURE_FLAGS >> 8U) & 0xFFU))
#define PHON_FLAGS_OFFSET    8u
#define PHON_BATTERY_OFFSET  9u

/* 13B 0x464F Manufacturer Beacon only so OS BT list shows Classic A2DP only */
static uint8_t g_scan_rsp[] = {
    PHON_BEACON_AD_LEN_FIELD, PHON_BEACON_AD_TYPE_MFG,
    PHON_BEACON_MFG_ID_LO, PHON_BEACON_MFG_ID_HI,
    PHON_BEACON_VER,
    (uint8_t)(PHON_BEACON_MODEL_S40 & 0xFFU),
    (uint8_t)((PHON_BEACON_MODEL_S40 >> 8U) & 0xFFU),
    PHON_PROTO_VER,
    PHON_BEACON_FLAG_CONNECTABLE, PHON_BEACON_BATTERY_UNKNOWN,
    PHON_FEATURE_HINT_LO, PHON_FEATURE_HINT_HI, 0x00u,
};
_Static_assert(sizeof(g_scan_rsp) <= 31u, "Phon scan response exceeds 31B");

/* 0xff means no completion was observed. */
static OS_MUTEX g_ble_state_lock;
static void *g_adv_handle;
static uint8_t g_adv_status[4] = {0xffu, 0xffu, 0xffu, 0xffu};
static phon_ble_hci_sample_t g_connect;
static phon_ble_hci_sample_t g_adv_end;
static phon_ble_hci_sample_t g_disconnect;
static phon_ble_hci_sample_t g_phy;
static bool g_hci_handler_registered;
static phon_br50_remote_name_cb_t g_remote_name_cb;

/* Lazy multi-handle D2 (Swift Pair) & D3 (Apple / Google Find-My) ext-adv state */
static void *g_sp_hdl;
static void *g_fm_apple_hdl;
static void *g_fm_google_hdl;

static bool g_ble_primary_dirty;
static bool g_ble_aux_dirty;
static bool g_fp_legacy_adv_active;
static bool g_prev_lea_conn_for_adv;
static uint32_t g_ble_cfg_seq;
static uint32_t g_last_fp_retry_ms;

extern u8 bt_get_total_connect_dev(void) __attribute__((weak));

static bool g_pair_cfg_valid;
static phon_hal_pairing_adv_cfg_t g_pair_cfg;
static uint8_t g_pair_edr_mac[6];
static bool g_classic_connected;

static bool g_ble_base_mac_valid;
static uint8_t g_ble_base_mac[6];
static bool g_rpa_valid;
static bool g_prev_fp_enabled;
static uint32_t g_rpa_last_rot_ms;
static uint8_t g_rpa_primary_le[6];
static uint8_t g_rpa_secondary_le[6];

static bool g_fm_cfg_valid;
static phon_hal_findmy_adv_cfg_t g_fm_cfg;
static bool g_fm_fast_burst;

int phon_br50_ble_state_init(void)
{
    return os_mutex_create(&g_ble_state_lock);
}

void phon_br50_ble_state_lock(void)
{
    (void)os_mutex_pend(&g_ble_state_lock, 0);
}

void phon_br50_ble_state_unlock(void)
{
    (void)os_mutex_post(&g_ble_state_lock);
}

void phon_br50_ble_set_remote_name_cb(phon_br50_remote_name_cb_t cb)
{
    g_remote_name_cb = cb;
}

static uint16_t get_le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8u));
}

static void record_hci(phon_ble_hci_sample_t *sample, uint8_t subevent, uint8_t status,
                       uint16_t handle, uint16_t value)
{
    const uint32_t now_ms = phon_hal_uptime_ms();
    phon_br50_ble_state_lock();
    *sample = (phon_ble_hci_sample_t){
        .count = sample->count + 1u,
        .uptime_ms = now_ms,
        .handle = handle,
        .value = value,
        .subevent = subevent,
        .status = status,
    };
    phon_br50_ble_state_unlock();
}

static void phon_ble_hci_event(uint8_t type, uint16_t channel, uint8_t *packet, uint16_t len)
{
    (void)channel;
    /* For several event types the SDK passes parameter length + 1. */
    if (type != HCI_EVENT_PACKET || packet == NULL || len < 2u) { return; }
    const unsigned params = packet[1];
    if (len < params + 1u) { return; }

    if (packet[0] == PHON_HCI_REMOTE_NAME_COMPLETE && params >= 8u && packet[2] == 0u) {
        if (g_remote_name_cb != NULL) {
            uint8_t mac[6];
            for (size_t i = 0u; i < 6u; ++i) {
                mac[i] = packet[8u - i];
            }
            char name[PHON_BT_HOST_NAME_LEN];
            memset(name, 0, sizeof(name));
            const unsigned avail = (len > 9u) ? (unsigned)(len - 9u) : 0u;
            unsigned copy = avail;
            if (copy >= sizeof(name)) { copy = (unsigned)(sizeof(name) - 1u); }
            for (unsigned i = 0u; i < copy && packet[9u + i] != 0u; ++i) {
                name[i] = (char)packet[9u + i];
            }
            g_remote_name_cb(mac, name);
        }
        return;
    }

    if (packet[0] == HCI_EVENT_COMMAND_COMPLETE && params >= 4u) {
        const unsigned opcode = get_le16(packet + 3u);
        if (opcode >= PHON_HCI_ADV_PARAMS && opcode < PHON_HCI_ADV_PARAMS + sizeof(g_adv_status)) {
            phon_br50_ble_state_lock();
            g_adv_status[opcode - PHON_HCI_ADV_PARAMS] = packet[5];
            phon_br50_ble_state_unlock();
        }
    } else if (packet[0] == HCI_EVENT_DISCONNECTION_COMPLETE && params >= 4u) {
        record_hci(&g_disconnect, 0u, packet[2], get_le16(packet + 3u), packet[5]);
    } else if (packet[0] == HCI_EVENT_LE_META && params >= 4u) {
        const uint8_t subevent = packet[2];
        switch (subevent) {
        case HCI_SUBEVENT_LE_CONNECTION_COMPLETE:
            if (params >= 15u) {
                record_hci(&g_connect, subevent, packet[3], get_le16(packet + 4u), get_le16(packet + 14u));
            }
            break;
        case HCI_SUBEVENT_LE_ENHANCED_CONNECTION_COMPLETE:
        case PHON_HCI_LE_ENH_CONN_V2:
            if (params >= 27u) {
                record_hci(&g_connect, subevent, packet[3], get_le16(packet + 4u), get_le16(packet + 26u));
            }
            break;
        case HCI_SUBEVENT_LE_ADVERTISING_SET_TERMINATED:
            if (params >= 6u) {
                record_hci(&g_adv_end, subevent, packet[3], get_le16(packet + 5u), packet[4]);
            }
            break;
        case HCI_SUBEVENT_LE_PHY_UPDATE_COMPLETE:
            if (params >= 6u) {
                record_hci(&g_phy, subevent, packet[3], get_le16(packet + 4u), get_le16(packet + 6u));
            }
            break;
        }
    }
}

/* ABI of the SDK hci_add_event_handler list entries. */
static struct {
    void *next;
    btstack_packet_handler_t callback;
} g_adv_hci_registration = { .callback = phon_ble_hci_event };

typedef enum {
    PHON_GFPS_ADV_NONE = 0,
    PHON_GFPS_ADV_DISCOVERABLE = 1,
    PHON_GFPS_ADV_ACCOUNT_FILTER = 2,
} phon_gfps_adv_mode_t;

/* Caller holds phon_br50_ble_state_lock(). */
static phon_gfps_adv_mode_t phon_ble_eval_gfps_locked(int8_t *out_tx_dbm)
{
    int8_t tx = g_pair_cfg.fp_tx_dbm;
    if (tx < -100) { tx = -100; }
    if (tx > 20)   { tx = 20; }
    if (out_tx_dbm != NULL) { *out_tx_dbm = tx; }

    if (!g_pair_cfg_valid || !g_pair_cfg.fp_enabled) {
        return PHON_GFPS_ADV_NONE;
    }
    const bool model_nonzero = (g_pair_cfg.fp_model_id[0] |
                                g_pair_cfg.fp_model_id[1] |
                                g_pair_cfg.fp_model_id[2]) != 0u;
    if (model_nonzero && (!g_classic_connected || !g_pair_cfg.fp_discoverable_only)) {
        return PHON_GFPS_ADV_DISCOVERABLE;
    }
    if (g_classic_connected && g_pair_cfg.fp_discoverable_only &&
        g_pair_cfg.fp_account_filter_len > 0u) {
        return PHON_GFPS_ADV_ACCOUNT_FILTER;
    }
    return PHON_GFPS_ADV_NONE;
}

/*
 * Builds primary ADV_IND + SCAN_RSP for g_ble_hdl:
 *   - Discoverable GFP: [Flags 3B] + [0xFE2C Model ID 7B] + [TX 3B] + [Phon UUID128 18B] = 31B exact;
 *                       scan_rsp = [Complete Name "Phon-S40" 10B] + [0x464F beacon 13B] = 23B.
 *   - Account Filter:   [Flags 3B] + [0xFE2C Bloom+Salt (4+flen)B] + [TX 3B] <= 26B;
 *                       scan_rsp = [Phon UUID128 18B] + [0x464F beacon 13B] = 31B exact.
 *   - Default (GFP off): k_service_adv (21B) + g_scan_rsp (13B).
 */
static uint8_t phon_ble_encode_local_name_ad(uint8_t *dst, size_t max_total_bytes)
{
    if (dst == NULL || max_total_bytes < 3u) { return 0u; }
    const char *dev_name = phon_hal_bt_get_device_name();
    if (dev_name == NULL || dev_name[0] == '\0') {
        const phon_board_descriptor_t *bd = phon_board_descriptor();
        dev_name = (bd != NULL && bd->bt_name_classic != NULL) ? bd->bt_name_classic : PHON_BLE_NAME_CLASSIC;
    }
    const size_t full_len = strlen(dev_name);
    const size_t max_name = max_total_bytes - 2u;
    size_t copy_len = full_len;
    uint8_t ad_type = 0x09u; /* Complete Local Name */
    if (copy_len > max_name) {
        copy_len = max_name;
        while (copy_len > 0u && (((uint8_t)dev_name[copy_len] & 0xC0u) == 0x80u)) {
            --copy_len;
        }
        ad_type = 0x08u; /* Shortened Local Name */
    }
    if (copy_len == 0u) { return 0u; }
    dst[0] = (uint8_t)(1u + copy_len);
    dst[1] = ad_type;
    memcpy(&dst[2], dev_name, copy_len);
    return (uint8_t)(2u + copy_len);
}

/* Caller holds phon_br50_ble_state_lock(). */
static void phon_ble_build_primary_payloads_locked(uint8_t out_adv[31], uint8_t *out_adv_len,
                                                  uint8_t out_rsp[31], uint8_t *out_rsp_len)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    if (bd != NULL) {
        g_scan_rsp[5]  = (uint8_t)(bd->bt_beacon_model_id & 0xFFu);
        g_scan_rsp[6]  = (uint8_t)(bd->bt_beacon_model_id >> 8u);
        g_scan_rsp[10] = (uint8_t)(bd->bt_feature_flags & 0xFFu);
        g_scan_rsp[11] = (uint8_t)((bd->bt_feature_flags >> 8u) & 0xFFu);
    }
    int8_t tx_dbm = -18;
    const phon_gfps_adv_mode_t mode = phon_ble_eval_gfps_locked(&tx_dbm);

    if (mode == PHON_GFPS_ADV_DISCOVERABLE) {
        out_adv[0] = 0x02u; out_adv[1] = 0x01u; out_adv[2] = 0x06u;
        out_adv[3] = 0x06u; out_adv[4] = 0x16u; out_adv[5] = 0x2Cu; out_adv[6] = 0xFEu;
        out_adv[7] = g_pair_cfg.fp_model_id[0];
        out_adv[8] = g_pair_cfg.fp_model_id[1];
        out_adv[9] = g_pair_cfg.fp_model_id[2];
        out_adv[10] = 0x02u; out_adv[11] = 0x0Au; out_adv[12] = (uint8_t)tx_dbm;
        memcpy(&out_adv[13], &k_service_adv[3], 18u);
        *out_adv_len = 31u;

        const uint8_t pos = phon_ble_encode_local_name_ad(out_rsp, 31u - sizeof(g_scan_rsp));
        memcpy(&out_rsp[pos], g_scan_rsp, sizeof(g_scan_rsp));
        *out_rsp_len = (uint8_t)(pos + sizeof(g_scan_rsp));
    } else if (mode == PHON_GFPS_ADV_ACCOUNT_FILTER) {
        uint8_t flen = g_pair_cfg.fp_account_filter_len;
        if (flen > 16u) { flen = 16u; }
        out_adv[0] = 0x02u; out_adv[1] = 0x01u; out_adv[2] = 0x06u;
        out_adv[3] = (uint8_t)(3u + flen);
        out_adv[4] = 0x16u; out_adv[5] = 0x2Cu; out_adv[6] = 0xFEu;
        memcpy(&out_adv[7], g_pair_cfg.fp_account_filter, flen);
        out_adv[7u + flen] = 0x02u;
        out_adv[8u + flen] = 0x0Au;
        out_adv[9u + flen] = (uint8_t)tx_dbm;
        *out_adv_len = (uint8_t)(10u + flen);

        memcpy(&out_rsp[0], &k_service_adv[3], 18u);
        memcpy(&out_rsp[18], g_scan_rsp, sizeof(g_scan_rsp));
        *out_rsp_len = (uint8_t)(18u + sizeof(g_scan_rsp));
    } else {
        memcpy(out_adv, k_service_adv, sizeof(k_service_adv));
        *out_adv_len = (uint8_t)sizeof(k_service_adv);
        memcpy(out_rsp, g_scan_rsp, sizeof(g_scan_rsp));
        *out_rsp_len = (uint8_t)sizeof(g_scan_rsp);
    }
}

static void phon_ble_build_primary_payloads(uint8_t out_adv[31], uint8_t *out_adv_len,
                                           uint8_t out_rsp[31], uint8_t *out_rsp_len)
{
    phon_br50_ble_state_lock();
    phon_ble_build_primary_payloads_locked(out_adv, out_adv_len, out_rsp, out_rsp_len);
    phon_br50_ble_state_unlock();
}

/* Caller holds phon_br50_ble_state_lock(). */
static void phon_ble_rotate_rpas_locked(uint32_t now_ms)
{
    phon_br50_gfps_generate_rpa(g_rpa_primary_le);
    phon_br50_gfps_generate_rpa(g_rpa_secondary_le);
    if (memcmp(g_rpa_primary_le, g_rpa_secondary_le, 6u) == 0) {
        phon_br50_gfps_generate_rpa(g_rpa_secondary_le);
    }
    g_rpa_valid = true;
    g_rpa_last_rot_ms = now_ms;
}

void phon_br50_ble_set_base_mac(const uint8_t mac_le[6])
{
    if (mac_le == NULL) {
        return;
    }
    phon_br50_ble_state_lock();
    memcpy(g_ble_base_mac, mac_le, 6u);
    g_ble_base_mac_valid = true;
    phon_br50_ble_state_unlock();
}

static bool phon_ble_build_secondary_fp_payload(uint8_t out_adv[31], uint8_t *out_adv_len,
                                               uint8_t out_mac_le[6], uint16_t *out_int_ms)
{
    bool active = false;
    phon_br50_ble_state_lock();
    int8_t tx_dbm = -18;
    const phon_gfps_adv_mode_t mode = phon_ble_eval_gfps_locked(&tx_dbm);
    if (!g_rpa_valid) {
        phon_ble_rotate_rpas_locked(phon_hal_uptime_ms());
    }
    memcpy(out_mac_le, g_rpa_secondary_le, 6u);

    if (mode == PHON_GFPS_ADV_DISCOVERABLE) {
        *out_int_ms = 90u; /* 144 units = 90 ms (<= 100 ms per GFPS spec) */
        out_adv[0] = 0x02u; out_adv[1] = 0x01u; out_adv[2] = 0x06u;
        out_adv[3] = 0x06u; out_adv[4] = 0x16u; out_adv[5] = 0x2Cu; out_adv[6] = 0xFEu;
        out_adv[7] = g_pair_cfg.fp_model_id[0];
        out_adv[8] = g_pair_cfg.fp_model_id[1];
        out_adv[9] = g_pair_cfg.fp_model_id[2];
        out_adv[10] = 0x02u; out_adv[11] = 0x0Au; out_adv[12] = (uint8_t)tx_dbm;
        *out_adv_len = 13u;
        active = true;
    } else if (mode == PHON_GFPS_ADV_ACCOUNT_FILTER) {
        *out_int_ms = 250u; /* Non-discoverable Account-Key Bloom mode */
        uint8_t flen = g_pair_cfg.fp_account_filter_len;
        if (flen > 16u) { flen = 16u; }
        out_adv[0] = 0x02u; out_adv[1] = 0x01u; out_adv[2] = 0x06u;
        out_adv[3] = (uint8_t)(3u + flen);
        out_adv[4] = 0x16u; out_adv[5] = 0x2Cu; out_adv[6] = 0xFEu;
        memcpy(&out_adv[7], g_pair_cfg.fp_account_filter, flen);
        out_adv[7u + flen] = 0x02u;
        out_adv[8u + flen] = 0x0Au;
        out_adv[9u + flen] = (uint8_t)tx_dbm;
        *out_adv_len = (uint8_t)(10u + flen);
        active = true;
    } else {
        *out_int_ms = 100u;
    }
    phon_br50_ble_state_unlock();
    return active;
}

/*
 * Non-legacy BLE 5.0 Extended Advertising set (Properties = 0x0000 -> __new_ext_link).
 * Never touches the shared legacy ll_adv.c.o state used by g_ble_hdl / g_fp_gatt_hdl.
 */
static int phon_ble_ext_nonconn_adv_set(void **hdl_slot, uint8_t sid, bool enable,
                                       const uint8_t mac[6], bool random_addr,
                                       uint16_t interval_ms,
                                       const uint8_t *adv_data, uint8_t adv_len)
{
    if (!enable || adv_data == NULL || adv_len == 0u || adv_len > 31u) {
        if (*hdl_slot != NULL) {
            le_set_ext_adv_en_t dis = { .Enable = 0u, .Number_of_Sets = 1u };
            (void)app_ble_adv_enable_5_0(*hdl_slot, &dis);
            (void)app_ble_hdl_free(*hdl_slot);
            *hdl_slot = NULL;
        }
        return PHON_OK;
    }

    if (g_adv_handle == NULL) {
        return PHON_OK;
    }

    if (*hdl_slot == NULL) {
        *hdl_slot = app_ble_hdl_alloc();
        if (*hdl_slot == NULL) {
            return PHON_ERR_IO;
        }
    } else {
        le_set_ext_adv_en_t dis = { .Enable = 0u, .Number_of_Sets = 1u };
        (void)app_ble_adv_enable_5_0(*hdl_slot, &dis);
    }

    /* Keep no_profile_flag = 0! In btstack.a's app_ble_hci_event_handler (0x4056638),
     * bit 0x10 bypasses the adv_handle check on every LE_ADVERTISING_SET_TERMINATED (0x12),
     * hijacking non-connectable beacon handles, freeing [hdl+0x34]=NULL on the 1st 0x12,
     * and dereferencing NULL inside app_ble_adv_enable (0x4056402) on the 2nd 0x12! */
    (void)app_ble_no_profile_flag_set(*hdl_slot, 0u);

    uint8_t addr_buf[6];
    memcpy(addr_buf, mac, 6u);
    (void)app_ble_set_mac_addr(*hdl_slot, addr_buf);
    (void)app_ble_adv_address_type_set(*hdl_slot, random_addr ? 1u : 0u);

    uint32_t units = ((uint32_t)interval_ms * 16u) / 10u;
    if (units < 32u) { units = 32u; }
    if (units > 0x00FFFFFFu) { units = 0x00FFFFFFu; }

    le_set_ext_adv_param_t params;
    memset(&params, 0, sizeof(params));
    params.Advertising_Event_Properties = PHON_ADV_EXT_NONCONN_NONSCAN;
    params.Primary_Advertising_Interval_Min[0] = (uint8_t)(units & 0xFFu);
    params.Primary_Advertising_Interval_Min[1] = (uint8_t)((units >> 8u) & 0xFFu);
    params.Primary_Advertising_Interval_Min[2] = (uint8_t)((units >> 16u) & 0xFFu);
    params.Primary_Advertising_Interval_Max[0] = params.Primary_Advertising_Interval_Min[0];
    params.Primary_Advertising_Interval_Max[1] = params.Primary_Advertising_Interval_Min[1];
    params.Primary_Advertising_Interval_Max[2] = params.Primary_Advertising_Interval_Min[2];
    params.Primary_Advertising_Channel_Map = APP_ADV_CHANNEL_ALL;
    params.Own_Address_Type = random_addr ? 1u : 0u;
    params.Advertising_Tx_Power = 0x7Fu;
    params.Primary_Advertising_PHY = PHON_ADV_PHY_1M;
    params.Secondary_Advertising_PHY = PHON_ADV_PHY_1M;
    params.Advertising_SID = sid;

    int rc = app_ble_set_adv_param_5_0(*hdl_slot, &params);
    if (rc != 0) { return PHON_ERR_IO; }

    le_set_ext_adv_data_t data;
    memset(&data, 0, sizeof(data));
    data.Operation = PHON_ADV_COMPLETE_DATA;
    data.Advertising_Data_Length = adv_len;
    memcpy(data.Advertising_Data, adv_data, adv_len);
    rc = app_ble_adv_data_set_5_0(*hdl_slot, &data);
    if (rc != 0) { return PHON_ERR_IO; }

    le_set_ext_adv_en_t en = { .Enable = 1u, .Number_of_Sets = 1u };
    return (app_ble_adv_enable_5_0(*hdl_slot, &en) == 0) ? PHON_OK : PHON_ERR_IO;
}

static int phon_ble_reconcile_aux_ext_sets(void)
{
    int rc_sp = PHON_OK;
    if (g_pair_cfg_valid || g_sp_hdl != NULL) {
        phon_br50_ble_state_lock();
        const phon_hal_pairing_adv_cfg_t cfg = g_pair_cfg;
        uint8_t edr_mac[6];
        memcpy(edr_mac, g_pair_edr_mac, 6u);
        const bool valid = g_pair_cfg_valid;
        phon_br50_ble_state_unlock();

        uint8_t sp_adv[31];
        uint8_t sp_len = 0u;
        const bool sp_on = valid && cfg.sp_enabled;
        if (sp_on) {
            sp_adv[0] = 0x02u; sp_adv[1] = 0x01u; sp_adv[2] = 0x06u;
            sp_adv[4] = 0xFFu; sp_adv[5] = 0x06u; sp_adv[6] = 0x00u;
            sp_adv[7] = 0x03u; /* Microsoft Swift Pair */
            sp_adv[8] = 0x01u; /* Pairing over BR/EDR with CoD + Display Name */
            sp_adv[9] = 0x80u; /* Reserved RSSI byte */
            sp_adv[10] = (cfg.sp_icon == 1u) ? 0x04u : 0x18u;
            sp_adv[11] = 0x04u;
            sp_adv[12] = 0x24u;
            size_t name_len = 0u;
            while (name_len < 18u && name_len < PHON_SP_NAME_MAX_LEN &&
                   cfg.sp_name[name_len] != '\0') {
                sp_adv[13u + name_len] = (uint8_t)cfg.sp_name[name_len];
                ++name_len;
            }
            sp_adv[3] = (uint8_t)(9u + name_len);
            sp_len = (uint8_t)(13u + name_len);
        }
        rc_sp = phon_ble_ext_nonconn_adv_set(&g_sp_hdl, PHON_ADV_SID_SWIFT_PAIR,
                                            sp_on, edr_mac, false,
                                            cfg.sp_interval_ms, sp_adv, sp_len);
    }

    int rc_a = PHON_OK;
    int rc_g = PHON_OK;
    if (g_fm_cfg_valid || g_fm_apple_hdl != NULL || g_fm_google_hdl != NULL) {
        phon_br50_ble_state_lock();
        const phon_hal_findmy_adv_cfg_t fm = g_fm_cfg;
        const bool fm_valid = g_fm_cfg_valid;
        const uint16_t interval_ms = g_fm_fast_burst ? 200u : 2000u;
        phon_br50_ble_state_unlock();

        rc_a = phon_ble_ext_nonconn_adv_set(&g_fm_apple_hdl, PHON_ADV_SID_FINDMY_APPLE,
                                           fm_valid && fm.apple_enabled,
                                           fm.apple_addr, true, interval_ms,
                                           fm.apple_payload, fm.apple_payload_len);
        rc_g = phon_ble_ext_nonconn_adv_set(&g_fm_google_hdl, PHON_ADV_SID_FINDMY_GOOGLE,
                                           fm_valid && fm.google_enabled,
                                           fm.google_addr, true, interval_ms,
                                           fm.google_payload, fm.google_payload_len);
    }
    return (rc_sp != PHON_OK) ? rc_sp : ((rc_a != PHON_OK) ? rc_a : rc_g);
}

void phon_br50_ble_mark_adv_dirty(void)
{
    phon_br50_ble_state_lock();
    ++g_ble_cfg_seq;
    g_ble_primary_dirty = true;
    phon_br50_ble_state_unlock();
}

void phon_br50_ble_stop_fp_legacy_adv(void)
{
    void *fp_hdl = phon_br50_ble_peek_fp_gatt_hdl();
    if (fp_hdl != NULL && (g_fp_legacy_adv_active || app_ble_adv_state_get(fp_hdl) == 1)) {
        le_set_ext_adv_en_t dis = { .Enable = 0u, .Number_of_Sets = 1u };
        (void)app_ble_adv_enable_5_0(fp_hdl, &dis);
    }
    g_fp_legacy_adv_active = false;
}

static void phon_ble_try_immediate_primary_refresh(void)
{
    phon_br50_ble_state_lock();
    void *primary_hdl = g_adv_handle;
    phon_br50_ble_state_unlock();
    if (primary_hdl == NULL) {
        return;
    }
    void *fp_hdl = phon_br50_ble_peek_fp_gatt_hdl();
    const bool any_ble_conn = (app_ble_get_hdl_con_handle(primary_hdl) != 0u) ||
                              (fp_hdl != NULL && app_ble_get_hdl_con_handle(fp_hdl) != 0u);
    if (any_ble_conn || app_ble_adv_state_get(primary_hdl) != 1) {
        /* A BLE GATT connection is active (possibly inside an ATT callback) or primary is restarting.
         * Defer advertising transition to phon_br50_ble_reconcile_adv_poll() on app_core. */
        return;
    }
    phon_br50_ble_stop_fp_legacy_adv();
    le_set_ext_adv_en_t dis = { .Enable = 0u, .Number_of_Sets = 1u };
    (void)app_ble_adv_enable_5_0(primary_hdl, &dis);
    if (phon_br50_ble_configure_advertising(primary_hdl) == 0) {
        (void)phon_br50_ble_enable_advertising(primary_hdl);
    }
}

void phon_br50_ble_reconcile_adv_poll(void *primary_hdl, bool primary_connected, uint32_t now_ms)
{
    if (primary_hdl == NULL) {
        return;
    }

    const bool lea_conn = phon_br50_lea_is_connected();

    phon_br50_ble_state_lock();
    if (lea_conn != g_prev_lea_conn_for_adv) {
        g_prev_lea_conn_for_adv = lea_conn;
        g_ble_primary_dirty = true;
    }
    if (bt_get_total_connect_dev != NULL) {
        const bool live_classic = (bt_get_total_connect_dev() > 0u);
        if (live_classic != g_classic_connected) {
            g_classic_connected = live_classic;
            ++g_ble_cfg_seq;
            g_ble_primary_dirty = true;
        }
    }
    if (g_pair_cfg_valid && g_pair_cfg.fp_enabled &&
        (!g_rpa_valid || (now_ms - g_rpa_last_rot_ms >= PHON_GFPS_RPA_ROTATE_MS)) &&
        !phon_br50_gfps_is_session_active()) {
        phon_ble_rotate_rpas_locked(now_ms);
        ++g_ble_cfg_seq;
        g_ble_primary_dirty = true;
    }
    if (primary_connected && !lea_conn &&
        phon_ble_eval_gfps_locked(NULL) != PHON_GFPS_ADV_NONE) {
        void *cur_fp = phon_br50_ble_peek_fp_gatt_hdl();
        const bool fp_idle = (cur_fp == NULL) ||
                             (app_ble_get_hdl_con_handle(cur_fp) == 0u &&
                              app_ble_adv_state_get(cur_fp) != 1);
        if (fp_idle && (now_ms - g_last_fp_retry_ms) >= 500u) {
            g_last_fp_retry_ms = now_ms;
            g_ble_primary_dirty = true;
        }
    }
    const uint32_t snap_seq = g_ble_cfg_seq;
    const bool do_aux = g_ble_aux_dirty;
    const bool do_pri = g_ble_primary_dirty;
    g_ble_aux_dirty = false;
    g_ble_primary_dirty = false;
    phon_br50_ble_state_unlock();

    if (do_aux) {
        if (phon_ble_reconcile_aux_ext_sets() != PHON_OK) {
            phon_br50_ble_state_lock();
            g_ble_aux_dirty = true;
            phon_br50_ble_state_unlock();
        }
    }
    if (!do_pri) {
        return;
    }

    if (!primary_connected) {
        phon_br50_ble_stop_fp_legacy_adv();
        if (app_ble_adv_state_get(primary_hdl) == 1) {
            le_set_ext_adv_en_t dis = { .Enable = 0u, .Number_of_Sets = 1u };
            (void)app_ble_adv_enable_5_0(primary_hdl, &dis);
            if (phon_br50_ble_configure_advertising(primary_hdl) == 0) {
                (void)phon_br50_ble_enable_advertising(primary_hdl);
            }
        }
        return;
    }

    /* primary_hdl IS connected to Phon app -> ll_adv.c.o is free for secondary GFP GATT handle,
     * unless LE Audio is also connected (suppress secondary GFP adv to avoid 3rd ACL contention). */
    if (lea_conn) {
        phon_br50_ble_stop_fp_legacy_adv();
        return;
    }
    uint8_t fp_adv[31];
    uint8_t fp_len = 0u;
    uint8_t fp_mac[6];
    uint16_t fp_int_ms = 90u;
    if (!phon_ble_build_secondary_fp_payload(fp_adv, &fp_len, fp_mac, &fp_int_ms)) {
        phon_br50_ble_stop_fp_legacy_adv();
        return;
    }

    void *fp_hdl = phon_br50_ble_get_or_alloc_fp_gatt_hdl(fp_mac);
    if (fp_hdl == NULL) {
        phon_br50_ble_state_lock();
        g_ble_primary_dirty = true;
        phon_br50_ble_state_unlock();
        return;
    }
    if (app_ble_get_hdl_con_handle(fp_hdl) != 0u) {
        return;
    }

    g_last_fp_retry_ms = now_ms;
    le_set_ext_adv_en_t dis = { .Enable = 0u, .Number_of_Sets = 1u };
    (void)app_ble_adv_enable_5_0(fp_hdl, &dis);

    uint32_t units = ((uint32_t)fp_int_ms * 16u) / 10u;
    if (units < 32u) { units = 32u; }
    le_set_ext_adv_param_t params;
    memset(&params, 0, sizeof(params));
    params.Advertising_Event_Properties = PHON_ADV_LEGACY_CONNECTABLE_SCANNABLE;
    params.Primary_Advertising_Interval_Min[0] = (uint8_t)(units & 0xFFu);
    params.Primary_Advertising_Interval_Min[1] = (uint8_t)((units >> 8u) & 0xFFu);
    params.Primary_Advertising_Interval_Min[2] = (uint8_t)((units >> 16u) & 0xFFu);
    params.Primary_Advertising_Interval_Max[0] = params.Primary_Advertising_Interval_Min[0];
    params.Primary_Advertising_Interval_Max[1] = params.Primary_Advertising_Interval_Min[1];
    params.Primary_Advertising_Interval_Max[2] = params.Primary_Advertising_Interval_Min[2];
    params.Primary_Advertising_Channel_Map = APP_ADV_CHANNEL_ALL;
    params.Own_Address_Type = 1u; /* Cryptographic BLE RPA (0b01 MSB in fp_mac[5] = 0x40..0x7F) */
    params.Advertising_Tx_Power = 0x7Fu;
    params.Primary_Advertising_PHY = PHON_ADV_PHY_1M;
    params.Secondary_Advertising_PHY = PHON_ADV_PHY_1M;

    bool ok = (app_ble_set_adv_param_5_0(fp_hdl, &params) == 0);
    if (ok) {
        le_set_ext_adv_data_t data;
        memset(&data, 0, sizeof(data));
        data.Operation = PHON_ADV_COMPLETE_DATA;
        data.Advertising_Data_Length = fp_len;
        memcpy(data.Advertising_Data, fp_adv, fp_len);
        ok = (app_ble_adv_data_set_5_0(fp_hdl, &data) == 0);
        if (ok) {
            data.Advertising_Data_Length =
                phon_ble_encode_local_name_ad(data.Advertising_Data, sizeof(data.Advertising_Data));
            ok = (app_ble_rsp_data_set_5_0(fp_hdl, &data) == 0);
        }
    }
    if (ok) {
        le_set_ext_adv_en_t en = { .Enable = 1u, .Number_of_Sets = 1u };
        ok = (app_ble_adv_enable_5_0(fp_hdl, &en) == 0);
    }
    if (ok) {
        g_fp_legacy_adv_active = true;
    }

    phon_br50_ble_state_lock();
    if (!ok || g_ble_cfg_seq != snap_seq) {
        g_ble_primary_dirty = true;
    }
    phon_br50_ble_state_unlock();
}

int phon_br50_ble_apply_pairing_adv(const phon_hal_pairing_adv_cfg_t *cfg,
                                   const uint8_t edr_mac[6],
                                   bool classic_connected)
{
    if (cfg == NULL || edr_mac == NULL) { return PHON_ERR_ARG; }
    phon_br50_ble_state_lock();
    const bool enabling_fp = cfg->fp_enabled && (!g_prev_fp_enabled || !g_rpa_valid);
    g_pair_cfg = *cfg;
    g_prev_fp_enabled = cfg->fp_enabled;
    memcpy(g_pair_edr_mac, edr_mac, 6u);
    g_classic_connected = classic_connected;
    g_pair_cfg_valid = true;
    if (enabling_fp) {
        phon_ble_rotate_rpas_locked(phon_hal_uptime_ms());
    }
    ++g_ble_cfg_seq;
    g_ble_primary_dirty = true;
    g_ble_aux_dirty = true;
    phon_br50_ble_state_unlock();

    phon_ble_try_immediate_primary_refresh();
    return PHON_OK;
}

void phon_br50_ble_set_classic_connected(bool classic_connected)
{
    phon_br50_ble_state_lock();
    if (g_classic_connected == classic_connected) {
        phon_br50_ble_state_unlock();
        return;
    }
    g_classic_connected = classic_connected;
    ++g_ble_cfg_seq;
    g_ble_primary_dirty = true;
    phon_br50_ble_state_unlock();

    phon_ble_try_immediate_primary_refresh();
}

int phon_br50_ble_apply_findmy_adv(const phon_hal_findmy_adv_cfg_t *cfg, bool fast_burst)
{
    if (cfg == NULL) { return PHON_ERR_ARG; }
    phon_br50_ble_state_lock();
    const bool burst_changed = (g_fm_fast_burst != fast_burst);
    g_fm_cfg = *cfg;
    g_fm_fast_burst = fast_burst;
    g_fm_cfg_valid = true;
    g_ble_aux_dirty = true;
    if (burst_changed) {
        ++g_ble_cfg_seq;
        g_ble_primary_dirty = true;
    }
    void *primary_hdl = g_adv_handle;
    phon_br50_ble_state_unlock();

    /* When invoked outside any BLE connection (e.g., periodic soft_poweroff wake burst),
     * apply the Extended Advertising Find-My beacons immediately. */
    void *fp_hdl = phon_br50_ble_peek_fp_gatt_hdl();
    const bool any_ble_conn = (primary_hdl != NULL && app_ble_get_hdl_con_handle(primary_hdl) != 0u) ||
                              (fp_hdl != NULL && app_ble_get_hdl_con_handle(fp_hdl) != 0u);
    if (primary_hdl != NULL && !any_ble_conn) {
        phon_br50_ble_state_lock();
        g_ble_aux_dirty = false;
        phon_br50_ble_state_unlock();
        return phon_ble_reconcile_aux_ext_sets();
    }
    return PHON_OK;
}

int phon_br50_ble_configure_advertising(void *handle)
{
    if (!g_hci_handler_registered) {
        hci_add_event_handler(&g_adv_hci_registration);
        g_hci_handler_registered = true;
    }

    uint8_t mac_to_set[6];
    bool set_mac = false;
    uint8_t own_addr_type = 0u;
    uint32_t adv_units = PHON_ADV_INTERVAL_UNITS;
    uint8_t adv_buf[31];
    uint8_t adv_len = 0u;
    uint8_t rsp_buf[31];
    uint8_t rsp_len = 0u;

    phon_br50_ble_state_lock();
    const uint32_t snap_seq = g_ble_cfg_seq;
    const phon_gfps_adv_mode_t mode = phon_ble_eval_gfps_locked(NULL);
    const bool use_rpa = (g_pair_cfg_valid && g_pair_cfg.fp_enabled);
    if (use_rpa) {
        if (!g_rpa_valid) {
            phon_ble_rotate_rpas_locked(phon_hal_uptime_ms());
        }
        memcpy(mac_to_set, g_rpa_primary_le, 6u);
        set_mac = true;
        own_addr_type = 1u;
    } else if (g_ble_base_mac_valid) {
        memcpy(mac_to_set, g_ble_base_mac, 6u);
        set_mac = true;
        own_addr_type = 0u;
    }
    if (mode == PHON_GFPS_ADV_DISCOVERABLE) {
        adv_units = PHON_ADV_GFPS_DISC_UNITS; /* 90 ms (<= 100 ms per GFPS spec) */
    } else if (mode == PHON_GFPS_ADV_ACCOUNT_FILTER) {
        adv_units = PHON_ADV_GFPS_ACCT_UNITS; /* 250 ms non-discoverable Bloom mode */
    } else if (g_classic_connected && !g_fm_fast_burst) {
        adv_units = PHON_ADV_INTERVAL_CONNECTED_UNITS; /* 600 ms when Classic connected */
    }
    phon_ble_build_primary_payloads_locked(adv_buf, &adv_len, rsp_buf, &rsp_len);
    phon_br50_ble_state_unlock();

    if (set_mac) {
        (void)app_ble_set_mac_addr(handle, mac_to_set);
    }
    (void)app_ble_adv_address_type_set(handle, own_addr_type);

    le_set_ext_adv_param_t params = {
        .Advertising_Event_Properties = PHON_ADV_LEGACY_CONNECTABLE_SCANNABLE,
        .Primary_Advertising_Interval_Min = {
            (uint8_t)(adv_units & 0xFFu),
            (uint8_t)((adv_units >> 8u) & 0xFFu),
            (uint8_t)((adv_units >> 16u) & 0xFFu),
        },
        .Primary_Advertising_Interval_Max = {
            (uint8_t)(adv_units & 0xFFu),
            (uint8_t)((adv_units >> 8u) & 0xFFu),
            (uint8_t)((adv_units >> 16u) & 0xFFu),
        },
        .Primary_Advertising_Channel_Map = APP_ADV_CHANNEL_ALL,
        .Own_Address_Type = own_addr_type,
        .Advertising_Tx_Power = 0x7fu,
        .Primary_Advertising_PHY = PHON_ADV_PHY_1M,
        .Secondary_Advertising_PHY = PHON_ADV_PHY_1M,
    };
    int rc = app_ble_set_adv_param_5_0(handle, &params);
    if (rc != 0) { return rc; }

    le_set_ext_adv_data_t data;
    memset(&data, 0, sizeof(data));
    data.Operation = PHON_ADV_COMPLETE_DATA;
    data.Advertising_Data_Length = adv_len;
    memcpy(data.Advertising_Data, adv_buf, adv_len);
    rc = app_ble_adv_data_set_5_0(handle, &data);
    if (rc != 0) { return rc; }

    data.Advertising_Data_Length = rsp_len;
    memcpy(data.Advertising_Data, rsp_buf, rsp_len);
    rc = app_ble_rsp_data_set_5_0(handle, &data);
    if (rc != 0) { return rc; }

    phon_br50_ble_state_lock();
    g_adv_handle = handle;
    if (g_ble_cfg_seq == snap_seq) {
        g_ble_primary_dirty = false;
    } else {
        g_ble_primary_dirty = true;
    }
    if (g_pair_cfg_valid || g_fm_cfg_valid) {
        g_ble_aux_dirty = true;
    }
    phon_br50_ble_state_unlock();
    return 0;
}

int phon_br50_ble_update_beacon(uint8_t battery_pct, uint8_t flags)
{
    phon_br50_ble_state_lock();
    g_scan_rsp[PHON_FLAGS_OFFSET] = (uint8_t)(flags | PHON_BEACON_FLAG_CONNECTABLE);
    g_scan_rsp[PHON_BATTERY_OFFSET] = battery_pct;
    void *handle = g_adv_handle;
    phon_br50_ble_state_unlock();

    if (handle == NULL || app_ble_get_hdl_con_handle(handle) != 0u) {
        /* Do not touch shared legacy ll_adv.c.o while primary handle is connected! */
        return 0;
    }

    uint8_t adv_buf[31];
    uint8_t adv_len = 0u;
    uint8_t rsp_buf[31];
    uint8_t rsp_len = 0u;
    phon_ble_build_primary_payloads(adv_buf, &adv_len, rsp_buf, &rsp_len);
    (void)adv_buf;
    (void)adv_len;

    le_set_ext_adv_data_t data;
    memset(&data, 0, sizeof(data));
    data.Operation = PHON_ADV_COMPLETE_DATA;
    data.Advertising_Data_Length = rsp_len;
    memcpy(data.Advertising_Data, rsp_buf, rsp_len);
    return app_ble_rsp_data_set_5_0(handle, &data);
}

int phon_br50_ble_enable_advertising(void *handle)
{
    le_set_ext_adv_en_t enable = { .Enable = 1u, .Number_of_Sets = 1u };
    return app_ble_adv_enable_5_0(handle, &enable);
}

void phon_br50_ble_controller_diag(phon_ble_diag_t *out)
{
    for (size_t i = 0u; i < sizeof(g_adv_status); ++i) {
        out->adv_status[i] = g_adv_status[i];
    }
    out->connect = g_connect;
    out->advertising_end = g_adv_end;
    out->disconnect = g_disconnect;
    out->phy = g_phy;
}
