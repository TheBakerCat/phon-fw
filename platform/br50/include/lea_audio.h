/*
 * JL7083F6 (br50) Phase A LE Audio Unicast (CIS) & Auracast (BIS + BASS) Bridge
 *
 * Internal platform/br50 contract between hal_bt_radio, hal_ble_gatt,
 * lea_unicast, and lea_auracast.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef PHON_BR50_LEA_AUDIO_H
#define PHON_BR50_LEA_AUDIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PHON_LEA_PIPELINE_UUID    0x99AAu
#define PHON_LEA_MEDIA_NODE_NAME  "LE_Audio_Media"
#define PHON_LEA_BIS_NODE_NAME    "LE_Audio_Sink0"
#define PHON_LEA_MAX_SDU          320u /* Covers BAP 48_6 stereo (155 B/ch * 2 = 310 B) */
#define PHON_LEA_DUAL_SLOTS       12u  /* Buffers up to BN=2 * FT=6 = 12 in-flight CIS/BIS subevents */

/* Mirrors SDK le_audio_profile.a lc3_codec_config_t binary layout. */
typedef struct {
    uint16_t sampling_frequency_hz;
    uint8_t  frame_duration;
    uint16_t number_samples_per_frame;
    uint16_t octets_per_frame;
    uint8_t  num_bis;
    uint8_t  num_channels;
} phon_lea_lc3_cfg_t;

typedef struct {
    bool     used, has_ts, has_l, has_r, bad;
    uint16_t l_len, r_len;
    uint32_t seq, ble_ts, local_ts;
    uint8_t  l[PHON_LEA_MAX_SDU / 2u];
    uint8_t  r[PHON_LEA_MAX_SDU / 2u];
} phon_lea_dual_slot_t;

typedef struct {
    uint32_t            next_seq;
    phon_lea_dual_slot_t slots[PHON_LEA_DUAL_SLOTS];
} phon_lea_dual_reasm_t;

void phon_br50_lea_gatt_register(const uint8_t *user_profile_db);
void phon_br50_lea_refresh_device_name(void);
void phon_br50_lea_unicast_init(void);
void phon_br50_lea_auracast_init(void);

int phon_br50_lea_open_sink_stream(bool is_bis, uint32_t sample_rate_hz,
                                  uint8_t frame_dms, uint8_t nch,
                                  uint32_t bit_rate);
void phon_br50_lea_close_sink_stream(bool is_bis);
int phon_br50_lea_push_lc3_frame(bool is_bis, const uint8_t *data,
                                uint16_t len, uint32_t ts_us);
uint32_t phon_br50_lea_ble_ts_to_local_us(uint32_t ble_ts_28);
void phon_br50_lea_dual_reasm_reset(phon_lea_dual_reasm_t *r);
void phon_br50_lea_dual_reasm_step(phon_lea_dual_reasm_t *r,
                                  bool is_left, bool bad_pkt,
                                  const uint8_t *sdu, uint16_t sdu_len,
                                  bool has_ts, uint32_t ble_ts_28,
                                  uint32_t local_ts, uint8_t frame_dms,
                                  uint32_t out_pre_plc_ts[PHON_LEA_DUAL_SLOTS],
                                  uint8_t *out_pre_plc_n,
                                  bool *out_emit_now, bool *out_emit_plc,
                                  uint8_t out_stereo[PHON_LEA_MAX_SDU],
                                  uint16_t *out_emit_len, uint32_t *out_emit_ts);
bool phon_br50_lea_is_enabled(void);
bool phon_br50_lea_is_connected(void);
bool phon_br50_lea_get_peer_host(uint8_t out_mac[6], bool *out_streaming, bool *out_mic);
void phon_br50_lea_disconnect_peer(void);
bool phon_br50_lea_is_cis_streaming(void);
bool phon_br50_lea_is_bis_streaming(void);
void phon_br50_lea_poll(void);
void phon_br50_lea_notify_battery_1pct(uint8_t pct);
void phon_br50_lea_hold_clock(void);
void phon_br50_lea_release_clock_if_idle(void);
void phon_br50_lea_mic_request_start(uint16_t cis_hdl, uint16_t acl_hdl,
                                    uint16_t max_pdu, uint8_t bn);
void phon_br50_lea_mic_request_stop(uint16_t cis_hdl);
void phon_br50_lea_mic_set_muted(bool muted);
bool phon_br50_lea_mic_is_active(void);
void phon_br50_lea_mic_poll(void);
void phon_br50_lea_mic_diag(char *out, size_t max);
int phon_br50_lea_on_bass_cp_write(const uint8_t *buf, uint16_t len);

#endif /* PHON_BR50_LEA_AUDIO_H */
