#ifndef S40_HAL_BT_RADIO_H
#define S40_HAL_BT_RADIO_H

#include "s40/hal/audio_hw.h"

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
    S40_BT_EVT_A2DP_FORMAT = 4, /* codec in the high byte, sample rate in the low 24 bits */
    S40_BT_EVT_A2DP_STREAMING = 5,
    S40_BT_EVT_READY = 6,
    S40_BT_EVT_HFP_AUDIO = 7,
} s40_bt_event_id_t;

/* The Classic codec IDs also appear in the device-state payload. */
typedef enum {
    S40_BT_A2DP_CODEC_UNKNOWN = 0,
    S40_BT_A2DP_CODEC_SBC = 1,
    S40_BT_A2DP_CODEC_AAC = 2,
    S40_BT_A2DP_CODEC_LDAC = 3
} s40_bt_a2dp_codec_t;

typedef void (*s40_hal_bt_event_cb_t)(s40_bt_event_id_t evt, uint32_t arg);
typedef enum {
    S40_MEDIA_PLAY_PAUSE,
    S40_MEDIA_NEXT,
    S40_MEDIA_PREVIOUS
} s40_media_control_t;
typedef int (*s40_hal_gatt_cmd_cb_t)(const uint8_t *rx, uint16_t rx_len, uint8_t *tx, uint16_t *tx_inout_len);
typedef int (*s40_hal_gatt_ota_cb_t)(const uint8_t *chunk, uint16_t len);
typedef uint8_t (*s40_hal_bat_pct_cb_t)(void);

typedef struct {
    unsigned rate_hz;
    unsigned bits;
} s40_a2dp_pcm_format_t;

typedef struct {
    unsigned blocks;
    unsigned nonzero;
} s40_a2dp_pcm_meter_t;

typedef struct {
    unsigned media_packets;
    unsigned repair_packets;
    unsigned empty_pulls;
    unsigned rtp_sequence;
    unsigned rtp_timestamp;
    unsigned max_packet_bytes;
    unsigned dac_blocks;
    unsigned dac_signal_blocks;
    unsigned dac_digital_mute;
    s40_dac_queue_diag_t dac_after_write;
    uint32_t dac_peak_gap_us;
    uint32_t dac_gaps_at_least_20ms;
    s40_a2dp_pcm_meter_t decoder_out;
    s40_a2dp_pcm_meter_t plc_out;
    s40_a2dp_pcm_meter_t sync_out;
    s40_a2dp_pcm_meter_t volume_out;
    unsigned decoder_fill;
} s40_a2dp_flow_t;

typedef struct {
    int stack_state;
    unsigned graph_state;
    bool source_muted;
    int decoder_queue_frames;
    bool dac_running;
    int dac_rate_hz;
    int dac_frames;
    unsigned dac_read_ptr;
    unsigned dac_write_ptr;
    unsigned dac_rate_sel;
    uint32_t sys_clock_hz;
    /* Presence bits: bit 0 decoder, bit 1 DAC. State values are SDK node flags. */
    unsigned node_presence;
    unsigned thread_state;
    unsigned source_node_state;
    unsigned decoder_node_state;
    unsigned decoder_input_state;
    unsigned dac_node_state;
    unsigned dac_input_state;
    unsigned source_rate_hz;
    s40_a2dp_pcm_format_t decoder_out;
    s40_a2dp_pcm_format_t sync_in;
    s40_a2dp_pcm_format_t sync_out;
    s40_a2dp_pcm_format_t convert_in;
    s40_a2dp_pcm_format_t convert_out;
    s40_a2dp_pcm_format_t mixer_out;
    s40_a2dp_pcm_format_t dac_in;
    s40_a2dp_flow_t flow;
} s40_a2dp_snapshot_t;

typedef struct {
    uint32_t count;
    uint32_t uptime_ms;
    uint16_t handle;
    uint16_t value;
    uint8_t subevent;
    uint8_t status;
} s40_ble_hci_sample_t;

typedef struct {
    const char *stage;
    bool adv_requested;
    bool connected;
    uint8_t adv_status[4]; /* HCI 0x2036..0x2039, 0xff before completion */
    uint32_t restart_requests;
    uint32_t restart_attempts;
    int restart_rc;
    uint32_t commands;
    s40_ble_hci_sample_t connect;
    s40_ble_hci_sample_t advertising_end;
    s40_ble_hci_sample_t disconnect;
    s40_ble_hci_sample_t phy;
} s40_ble_diag_t;

int s40_hal_bt_init(s40_hal_bt_event_cb_t evt_cb, s40_hal_gatt_cmd_cb_t cmd_cb, s40_hal_gatt_ota_cb_t ota_cb, s40_hal_bat_pct_cb_t bat_cb);
bool s40_hal_bt_a2dp_snapshot(s40_a2dp_snapshot_t *out);
bool s40_hal_ble_diag(s40_ble_diag_t *out);
int s40_hal_bt_set_ldac_enabled(bool en);
void s40_hal_bt_pause_a2dp(void);
void s40_hal_bt_prepare_poweroff(void);
void s40_hal_bt_media_control(s40_media_control_t control);
void s40_hal_bt_step_media_volume(bool increase);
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
