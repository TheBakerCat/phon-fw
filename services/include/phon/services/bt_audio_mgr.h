/*
 * Phon S40 Firmware — Bluetooth Audio & Auracast Manager
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef PHON_SERVICES_BT_AUDIO_MGR_H
#define PHON_SERVICES_BT_AUDIO_MGR_H

#include "phon/hal/bt_radio.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_BT_MODE_CLASSIC_LDAC    0u
#define PHON_BT_MODE_CLASSIC_AAC_SBC 1u
#define PHON_BT_MODE_LE_UNICAST_CIS  2u
#define PHON_BT_MODE_AURACAST_BIS    3u

typedef struct {
    uint32_t broadcast_id;
    int8_t   rssi_dbm;
    uint8_t  encrypted;
    char     broadcast_name[26];
} phon_auracast_item_t;

int phon_bt_audio_mgr_init(phon_hal_gatt_cmd_cb_t gatt_cmd_cb,
                          phon_hal_gatt_ota_cb_t gatt_ota_cb);

int phon_bt_audio_set_mode(uint8_t mode);
int phon_bt_audio_restore_boot_mode(uint8_t mode);
uint8_t phon_bt_audio_get_mode(void);
uint8_t phon_bt_audio_get_active_codec(void);
uint32_t phon_bt_audio_get_sample_rate_hz(void);
bool phon_bt_audio_is_ota_confirmed(void);
bool phon_bt_audio_is_streaming(void);
bool phon_bt_audio_is_in_call(void);
void phon_bt_audio_set_streaming(bool streaming);
void phon_bt_audio_set_uac_active(bool active, uint32_t sample_rate_hz);

/* Auracast 2-BIS & BASS 0x184F control */
int phon_bt_auracast_scan_control(bool start_scan);
int phon_bt_auracast_join(uint32_t broadcast_id, const uint8_t code16[16], bool encrypted);
int phon_bt_auracast_stop(bool recover_after_call);
int phon_bt_auracast_recover_after_call(void);
uint8_t phon_bt_auracast_get_state(uint32_t *out_broadcast_id);
void phon_bt_auracast_inject_source(uint32_t broadcast_id, int8_t rssi_dbm,
                                   bool encrypted, const char *name);
uint8_t phon_bt_auracast_get_sources(phon_auracast_item_t *out_list, uint8_t max_entries);
int phon_bt_auracast_on_bass_write(uint8_t bass_event, const uint8_t *packet, uint16_t size);

#ifdef __cplusplus
}
#endif

#endif /* PHON_SERVICES_BT_AUDIO_MGR_H */
