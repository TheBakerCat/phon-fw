#ifndef PHON_BR50_BLE_ADVERTISING_H
#define PHON_BR50_BLE_ADVERTISING_H

#include "phon/hal/bt_radio.h"
#include "phon/proto/beacon_wire.h"

typedef void (*phon_br50_remote_name_cb_t)(const uint8_t mac[6], const char *name);

int phon_br50_ble_state_init(void);
void phon_br50_ble_state_lock(void);
void phon_br50_ble_state_unlock(void);
int phon_br50_ble_configure_advertising(void *handle);
int phon_br50_ble_enable_advertising(void *handle);
int phon_br50_ble_update_beacon(uint8_t battery_pct, uint8_t flags);
bool phon_br50_ble_has_pending_notify(void);
bool phon_br50_ble_is_hydration_window(uint32_t now_ms);
/* Caller holds the BLE state lock. */
void phon_br50_ble_controller_diag(phon_ble_diag_t *out);

/* Wave 3 D1/D2/D3 hooks */
void phon_br50_ble_set_remote_name_cb(phon_br50_remote_name_cb_t cb);
int phon_br50_ble_apply_pairing_adv(const phon_hal_pairing_adv_cfg_t *cfg,
                                   const uint8_t edr_mac[6],
                                   bool classic_connected);
void phon_br50_ble_set_classic_connected(bool classic_connected);
int phon_br50_ble_apply_findmy_adv(const phon_hal_findmy_adv_cfg_t *cfg,
                                  bool fast_burst);

#endif
