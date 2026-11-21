/* OpenFW advertising and controller link diagnostics. */
#include "ble_advertising.h"

#include <string.h>

#include "btstack/bluetooth.h"
#include "btctrler/ble/hci_ll.h"
#include "app_ble_spp_api.h"
#include "os/os_api.h"
#include "s40/hal/pm.h"

#define S40_ADV_LEGACY_CONNECTABLE_SCANNABLE 0x0013u
#define S40_ADV_INTERVAL_UNITS 160u /* 100 ms */
#define S40_ADV_PHY_1M 1u
#define S40_ADV_COMPLETE_DATA 3u
#define S40_HCI_ADV_PARAMS 0x2036u
#define S40_HCI_LE_ENH_CONN_V2 0x29u

static const uint8_t k_service_adv[] = {
    0x02, 0x01, 0x02,
    0x03, 0x02, 0x0F, 0x18,
    0x11, 0x07,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00,
    0x30, 0x34, 0x53, 0x4F, 0x4C, 0x59, 0x55, 0x48,
};

#define S40_OF_FEATURE_HINT_LO 0xADu /* S40_S40_FEATURE_FLAGS & 0xFF */
#define S40_OF_FEATURE_HINT_HI 0xBFu /* (S40_S40_FEATURE_FLAGS >> 8) & 0xFF */
#define S40_OF_FLAGS_OFFSET    20u
#define S40_OF_BATTERY_OFFSET  21u

/* 12B Complete Local Name ("S40-OpenFW") + 13B 0x464F ("OF") Manufacturer Beacon = 25B <= 31B */
static uint8_t g_scan_rsp[] = {
    11, 0x09, 'S', '4', '0', '-', 'O', 'p', 'e', 'n', 'F', 'W',
    12, 0xFF, 0x4F, 0x46,
    0x01, 0x12, 0x00, 0x01,
    S40_OF_BEACON_FLAG_CONNECTABLE, 0xFFu,
    S40_OF_FEATURE_HINT_LO, S40_OF_FEATURE_HINT_HI, 0x00u,
};
_Static_assert(sizeof(g_scan_rsp) <= 31u, "OpenFW scan response exceeds 31B");

/* 0xff means no completion was observed. */
static OS_MUTEX g_ble_state_lock;
static void *g_adv_handle;
static uint8_t g_adv_status[4] = {0xffu, 0xffu, 0xffu, 0xffu};
static s40_ble_hci_sample_t g_connect;
static s40_ble_hci_sample_t g_adv_end;
static s40_ble_hci_sample_t g_disconnect;
static s40_ble_hci_sample_t g_phy;
static bool g_hci_handler_registered;

int s40_br50_ble_state_init(void)
{
    return os_mutex_create(&g_ble_state_lock);
}

void s40_br50_ble_state_lock(void)
{
    (void)os_mutex_pend(&g_ble_state_lock, 0);
}

void s40_br50_ble_state_unlock(void)
{
    (void)os_mutex_post(&g_ble_state_lock);
}

static uint16_t get_le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8u));
}

static void record_hci(s40_ble_hci_sample_t *sample, uint8_t subevent, uint8_t status,
                       uint16_t handle, uint16_t value)
{
    const uint32_t now_ms = s40_hal_uptime_ms();
    s40_br50_ble_state_lock();
    *sample = (s40_ble_hci_sample_t){
        .count = sample->count + 1u,
        .uptime_ms = now_ms,
        .handle = handle,
        .value = value,
        .subevent = subevent,
        .status = status,
    };
    s40_br50_ble_state_unlock();
}

static void s40_ble_hci_event(uint8_t type, uint16_t channel, uint8_t *packet, uint16_t len)
{
    (void)channel;
    /* For several event types the SDK passes parameter length + 1. */
    if (type != HCI_EVENT_PACKET || packet == NULL || len < 2u) { return; }
    const unsigned params = packet[1];
    if (len < params + 1u) { return; }

    if (packet[0] == HCI_EVENT_COMMAND_COMPLETE && params >= 4u) {
        const unsigned opcode = get_le16(packet + 3u);
        if (opcode >= S40_HCI_ADV_PARAMS && opcode < S40_HCI_ADV_PARAMS + sizeof(g_adv_status)) {
            s40_br50_ble_state_lock();
            g_adv_status[opcode - S40_HCI_ADV_PARAMS] = packet[5];
            s40_br50_ble_state_unlock();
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
        case S40_HCI_LE_ENH_CONN_V2:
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
} g_adv_hci_registration = { .callback = s40_ble_hci_event };

int s40_br50_ble_configure_advertising(void *handle)
{
    if (!g_hci_handler_registered) {
        hci_add_event_handler(&g_adv_hci_registration);
        g_hci_handler_registered = true;
    }

    le_set_ext_adv_param_t params = {
        .Advertising_Event_Properties = S40_ADV_LEGACY_CONNECTABLE_SCANNABLE,
        .Primary_Advertising_Interval_Min = {S40_ADV_INTERVAL_UNITS, 0u, 0u},
        .Primary_Advertising_Interval_Max = {S40_ADV_INTERVAL_UNITS, 0u, 0u},
        .Primary_Advertising_Channel_Map = APP_ADV_CHANNEL_ALL,
        .Advertising_Tx_Power = 0x7fu,
        .Primary_Advertising_PHY = S40_ADV_PHY_1M,
        .Secondary_Advertising_PHY = S40_ADV_PHY_1M,
    };
    int rc = app_ble_set_adv_param_5_0(handle, &params);
    if (rc != 0) { return rc; }

    le_set_ext_adv_data_t data = {
        .Operation = S40_ADV_COMPLETE_DATA,
        .Advertising_Data_Length = sizeof(k_service_adv),
    };
    memcpy(data.Advertising_Data, k_service_adv, sizeof(k_service_adv));
    rc = app_ble_adv_data_set_5_0(handle, &data);
    if (rc != 0) { return rc; }

    s40_br50_ble_state_lock();
    g_adv_handle = handle;
    data.Advertising_Data_Length = sizeof(g_scan_rsp);
    memcpy(data.Advertising_Data, g_scan_rsp, sizeof(g_scan_rsp));
    s40_br50_ble_state_unlock();
    return app_ble_rsp_data_set_5_0(handle, &data);
}

int s40_br50_ble_update_beacon(uint8_t battery_pct, uint8_t flags)
{
    le_set_ext_adv_data_t data = {
        .Operation = S40_ADV_COMPLETE_DATA,
        .Advertising_Data_Length = sizeof(g_scan_rsp),
    };
    s40_br50_ble_state_lock();
    g_scan_rsp[S40_OF_FLAGS_OFFSET] = (uint8_t)(flags | S40_OF_BEACON_FLAG_CONNECTABLE);
    g_scan_rsp[S40_OF_BATTERY_OFFSET] = battery_pct;
    memcpy(data.Advertising_Data, g_scan_rsp, sizeof(g_scan_rsp));
    void *handle = g_adv_handle;
    s40_br50_ble_state_unlock();
    return (handle != NULL) ? app_ble_rsp_data_set_5_0(handle, &data) : 0;
}

int s40_br50_ble_enable_advertising(void *handle)
{
    le_set_ext_adv_en_t enable = { .Enable = 1u, .Number_of_Sets = 1u };
    return app_ble_adv_enable_5_0(handle, &enable);
}

void s40_br50_ble_controller_diag(s40_ble_diag_t *out)
{
    for (size_t i = 0u; i < sizeof(g_adv_status); ++i) {
        out->adv_status[i] = g_adv_status[i];
    }
    out->connect = g_connect;
    out->advertising_end = g_adv_end;
    out->disconnect = g_disconnect;
    out->phy = g_phy;
}
