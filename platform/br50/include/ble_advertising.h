#ifndef S40_BR50_BLE_ADVERTISING_H
#define S40_BR50_BLE_ADVERTISING_H

#include "s40/hal/bt_radio.h"

#define S40_OF_BEACON_FLAG_CONNECTABLE  (1u << 0)
#define S40_OF_BEACON_FLAG_TENTATIVE    (1u << 1)
#define S40_OF_BEACON_FLAG_CHARGING     (1u << 2)
#define S40_OF_BEACON_FLAG_TWS_DUAL_BAT (1u << 3)

typedef void (*s40_br50_remote_name_cb_t)(const uint8_t mac[6], const char *name);

int s40_br50_ble_state_init(void);
void s40_br50_ble_state_lock(void);
void s40_br50_ble_state_unlock(void);
int s40_br50_ble_configure_advertising(void *handle);
int s40_br50_ble_enable_advertising(void *handle);
int s40_br50_ble_update_beacon(uint8_t battery_pct, uint8_t flags);
/* Caller holds the BLE state lock. */
void s40_br50_ble_controller_diag(s40_ble_diag_t *out);

/* Wave 3 D1/D2/D3 hooks */
void s40_br50_ble_set_remote_name_cb(s40_br50_remote_name_cb_t cb);
int s40_br50_ble_apply_pairing_adv(const s40_hal_pairing_adv_cfg_t *cfg,
                                   const uint8_t edr_mac[6],
                                   bool classic_connected);
void s40_br50_ble_set_classic_connected(bool classic_connected);
int s40_br50_ble_apply_findmy_adv(const s40_hal_findmy_adv_cfg_t *cfg,
                                  bool fast_burst);

#endif
