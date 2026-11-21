#ifndef S40_BR50_BLE_ADVERTISING_H
#define S40_BR50_BLE_ADVERTISING_H

#include "s40/hal/bt_radio.h"

#define S40_OF_BEACON_FLAG_CONNECTABLE  (1u << 0)
#define S40_OF_BEACON_FLAG_TENTATIVE    (1u << 1)
#define S40_OF_BEACON_FLAG_CHARGING     (1u << 2)
#define S40_OF_BEACON_FLAG_TWS_DUAL_BAT (1u << 3)

int s40_br50_ble_state_init(void);
void s40_br50_ble_state_lock(void);
void s40_br50_ble_state_unlock(void);
int s40_br50_ble_configure_advertising(void *handle);
int s40_br50_ble_enable_advertising(void *handle);
int s40_br50_ble_update_beacon(uint8_t battery_pct, uint8_t flags);
/* Caller holds the BLE state lock. */
void s40_br50_ble_controller_diag(s40_ble_diag_t *out);

#endif
