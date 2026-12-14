/*
 * Phon S40 Firmware — Auracast, BASS & LE Unicast Service API
 *
 * Pure C11 interface (no br50 SDK or host-test conditionals) coordinating
 * BASS 0x184F control-point writes, BIG_SYNCED stream gating, and Classic <->
 * LE Audio CIS/BIS runtime transitions.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef PHON_SERVICES_AURACAST_MGR_H
#define PHON_SERVICES_AURACAST_MGR_H

#include "phon/services/bt_audio_mgr.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_AURA_STATE_IDLE             0u
#define PHON_AURA_STATE_SCANNING         1u
#define PHON_AURA_STATE_PA_SYNCED        2u
#define PHON_AURA_STATE_CODE_REQ         3u
#define PHON_AURA_STATE_BIG_SYNCED       4u

#define PHON_BASS_EVT_SCAN_STOPPED       0x00u
#define PHON_BASS_EVT_SCAN_STARTED       0x01u
#define PHON_BASS_EVT_SOURCE_ADDED       0x02u
#define PHON_BASS_EVT_SOURCE_MODIFIED    0x03u
#define PHON_BASS_EVT_SOURCE_DELETED     0x04u
#define PHON_BASS_EVT_BROADCAST_CODE     0x05u

#define PHON_BASS_BIG_ENC_NOT_ENCRYPTED  0x00u
#define PHON_BASS_BIG_ENC_CODE_REQUIRED  0x01u
#define PHON_BASS_BIG_ENC_DECRYPTING     0x02u
#define PHON_BASS_BIG_ENC_BAD_CODE       0x03u

#define PHON_AURA_SINK_EVT_BIG_SYNC_CREATE 0x01u
#define PHON_AURA_SINK_EVT_BIG_SYNC_FAIL   0x02u
#define PHON_AURA_SINK_EVT_BIG_SYNC_LOST   0x03u
#define PHON_AURA_SINK_EVT_BIG_TERMINATE   0x04u

#define PHON_LEA_UNICAST_EVT_STREAM_START     0x01u
#define PHON_LEA_UNICAST_EVT_STREAM_STOP      0x02u
#define PHON_LEA_UNICAST_EVT_ACL_CONNECTED    0x03u
#define PHON_LEA_UNICAST_EVT_ACL_DISCONNECTED 0x04u

void phon_bt_auracast_on_sink_event(uint8_t sink_evt, uint32_t broadcast_id,
                                   uint8_t status_or_open);
bool phon_bt_auracast_has_broadcast_code(uint8_t out_code16[16]);
uint8_t phon_bt_auracast_get_bass_enc_state(void);
void phon_bt_lea_on_unicast_event(uint8_t unicast_evt, uint32_t sample_rate_hz,
                                 uint8_t channels);

#ifdef __cplusplus
}
#endif

#endif /* PHON_SERVICES_AURACAST_MGR_H */
