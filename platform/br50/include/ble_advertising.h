#ifndef S40_BR50_BLE_ADVERTISING_H
#define S40_BR50_BLE_ADVERTISING_H

#include "s40/hal/bt_radio.h"

int s40_br50_ble_state_init(void);
void s40_br50_ble_state_lock(void);
void s40_br50_ble_state_unlock(void);
int s40_br50_ble_configure_advertising(void *handle);
int s40_br50_ble_enable_advertising(void *handle);
/* Caller holds the BLE state lock. */
void s40_br50_ble_controller_diag(s40_ble_diag_t *out);

#endif
