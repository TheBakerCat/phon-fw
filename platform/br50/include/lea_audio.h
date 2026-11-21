/*
 * JL7083F6 (br50) Phase A LE Audio Unicast (CIS) & Auracast (BIS + BASS) Bridge
 *
 * Internal platform/br50 contract between hal_bt_radio, hal_ble_gatt,
 * lea_unicast, and lea_auracast.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_BR50_LEA_AUDIO_H
#define S40_BR50_LEA_AUDIO_H

#include <stdbool.h>
#include <stdint.h>

#define S40_LEA_PIPELINE_UUID    0x99AAu
#define S40_LEA_MEDIA_NODE_NAME  "LE_Audio_Media"
#define S40_LEA_BIS_NODE_NAME    "LE_Audio_Sink0"

/* Mirrors SDK le_audio_profile.a lc3_codec_config_t binary layout. */
typedef struct {
    uint16_t sampling_frequency_hz;
    uint8_t  frame_duration;
    uint16_t number_samples_per_frame;
    uint16_t octets_per_frame;
    uint8_t  num_bis;
    uint8_t  num_channels;
} s40_lea_lc3_cfg_t;

void s40_br50_lea_gatt_register(const uint8_t *user_profile_db);
void s40_br50_lea_unicast_init(void);
void s40_br50_lea_auracast_init(void);

int s40_br50_lea_open_sink_stream(bool is_bis, uint32_t sample_rate_hz,
                                  uint8_t frame_dms, uint8_t nch,
                                  uint32_t bit_rate);
void s40_br50_lea_close_sink_stream(bool is_bis);
int s40_br50_lea_push_lc3_frame(bool is_bis, const uint8_t *data,
                                uint16_t len, uint32_t ts_us);
bool s40_br50_lea_is_cis_streaming(void);
bool s40_br50_lea_is_bis_streaming(void);
int s40_br50_lea_on_bass_cp_write(const uint8_t *buf, uint16_t len);

#endif /* S40_BR50_LEA_AUDIO_H */
