#ifndef S40_HAL_BT_RADIO_H
#define S40_HAL_BT_RADIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    S40_BT_EVT_PAIRING_STARTED = 1,
    S40_BT_EVT_CONNECTED = 2,
    S40_BT_EVT_DISCONNECTED = 3,
    S40_BT_EVT_A2DP_SR_CHANGED = 4
} s40_bt_event_id_t;

typedef void (*s40_hal_bt_event_cb_t)(s40_bt_event_id_t evt, uint32_t arg);
typedef int (*s40_hal_gatt_cmd_cb_t)(const uint8_t *rx, uint16_t rx_len, uint8_t *tx, uint16_t *tx_inout_len);
typedef int (*s40_hal_gatt_ota_cb_t)(const uint8_t *chunk, uint16_t len);
typedef uint8_t (*s40_hal_bat_pct_cb_t)(void);

int s40_hal_bt_init(s40_hal_bt_event_cb_t evt_cb, s40_hal_gatt_cmd_cb_t cmd_cb, s40_hal_gatt_ota_cb_t ota_cb, s40_hal_bat_pct_cb_t bat_cb);
int s40_hal_bt_set_ldac_enabled(bool en);
void s40_hal_bt_pause_a2dp(void);
int s40_hal_bt_set_lea_cis_enabled(bool en);
int s40_hal_bt_auracast_scan(bool en);
int s40_hal_bt_auracast_join(uint32_t broadcast_id, const uint8_t code16[16], bool encrypted);
int s40_hal_bt_auracast_leave(void);
void s40_hal_bt_notify_battery_1pct(uint8_t pct);
int s40_hal_gatt_notify_telemetry(uint8_t evt_id, const uint8_t *payload, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* S40_HAL_BT_RADIO_H */
