/*
 * Haylou S40 Clean-Slate Open Firmware — Bluetooth Audio & Auracast Manager
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_SERVICES_BT_AUDIO_MGR_H
#define S40_SERVICES_BT_AUDIO_MGR_H

#include "s40/hal/bt_radio.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S40_BT_MODE_CLASSIC_LDAC    0u
#define S40_BT_MODE_CLASSIC_AAC_SBC 1u
#define S40_BT_MODE_LE_UNICAST_CIS  2u
#define S40_BT_MODE_AURACAST_BIS    3u

typedef struct {
    uint32_t broadcast_id;
    int8_t   rssi_dbm;
    uint8_t  encrypted;
    char     broadcast_name[26];
} s40_auracast_item_t;

int s40_bt_audio_mgr_init(s40_hal_gatt_cmd_cb_t gatt_cmd_cb,
                          s40_hal_gatt_ota_cb_t gatt_ota_cb);

int s40_bt_audio_set_mode(uint8_t mode);
int s40_bt_audio_restore_boot_mode(uint8_t mode);
uint8_t s40_bt_audio_get_mode(void);
uint8_t s40_bt_audio_get_active_codec(void);
uint32_t s40_bt_audio_get_sample_rate_hz(void);
bool s40_bt_audio_is_ota_confirmed(void);
bool s40_bt_audio_is_streaming(void);
bool s40_bt_audio_is_in_call(void);
void s40_bt_audio_set_streaming(bool streaming);
void s40_bt_audio_set_uac_active(bool active, uint32_t sample_rate_hz);

/* Auracast 2-BIS & BASS 0x184F control */
int s40_bt_auracast_scan_control(bool start_scan);
int s40_bt_auracast_join(uint32_t broadcast_id, const uint8_t code16[16], bool encrypted);
int s40_bt_auracast_stop(bool recover_after_call);
int s40_bt_auracast_recover_after_call(void);
uint8_t s40_bt_auracast_get_state(uint32_t *out_broadcast_id);
void s40_bt_auracast_inject_source(uint32_t broadcast_id, int8_t rssi_dbm,
                                   bool encrypted, const char *name);
uint8_t s40_bt_auracast_get_sources(s40_auracast_item_t *out_list, uint8_t max_entries);
int s40_bt_auracast_on_bass_write(uint8_t bass_event, const uint8_t *packet, uint16_t size);

#ifdef __cplusplus
}
#endif

#endif /* S40_SERVICES_BT_AUDIO_MGR_H */
