#ifndef PHON_HAL_BT_RADIO_H
#define PHON_HAL_BT_RADIO_H

#include "phon/hal/audio_hw.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PHON_BT_EVT_PAIRING_STARTED = 1,
    PHON_BT_EVT_CONNECTED = 2,
    PHON_BT_EVT_DISCONNECTED = 3,
    PHON_BT_EVT_A2DP_FORMAT = 4, /* codec in the high byte, sample rate in the low 24 bits */
    PHON_BT_EVT_A2DP_STREAMING = 5,
    PHON_BT_EVT_READY = 6,
    PHON_BT_EVT_HFP_AUDIO = 7,
} phon_bt_event_id_t;

/* The Classic codec IDs also appear in the device-state payload. */
typedef enum {
    PHON_BT_A2DP_CODEC_UNKNOWN = 0,
    PHON_BT_A2DP_CODEC_SBC = 1,
    PHON_BT_A2DP_CODEC_AAC = 2,
    PHON_BT_A2DP_CODEC_LDAC = 3
} phon_bt_a2dp_codec_t;

typedef void (*phon_hal_bt_event_cb_t)(phon_bt_event_id_t evt, uint32_t arg);
typedef enum {
    PHON_MEDIA_PLAY_PAUSE,
    PHON_MEDIA_NEXT,
    PHON_MEDIA_PREVIOUS,
    PHON_MEDIA_PLAY,
    PHON_MEDIA_PAUSE
} phon_media_control_t;
typedef int (*phon_hal_gatt_cmd_cb_t)(const uint8_t *rx, uint16_t rx_len, uint8_t *tx, uint16_t *tx_inout_len);
typedef int (*phon_hal_gatt_ota_cb_t)(const uint8_t *chunk, uint16_t len);
typedef uint8_t (*phon_hal_bat_pct_cb_t)(void);

typedef struct {
    unsigned rate_hz;
    unsigned bits;
} phon_a2dp_pcm_format_t;

typedef struct {
    unsigned blocks;
    unsigned nonzero;
} phon_a2dp_pcm_meter_t;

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
    phon_dac_queue_diag_t dac_after_write;
    uint32_t dac_peak_gap_us;
    uint32_t dac_gaps_at_least_20ms;
    phon_a2dp_pcm_meter_t decoder_out;
    phon_a2dp_pcm_meter_t plc_out;
    phon_a2dp_pcm_meter_t sync_out;
    phon_a2dp_pcm_meter_t volume_out;
    unsigned decoder_fill;
} phon_a2dp_flow_t;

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
    phon_a2dp_pcm_format_t decoder_out;
    phon_a2dp_pcm_format_t sync_in;
    phon_a2dp_pcm_format_t sync_out;
    phon_a2dp_pcm_format_t convert_in;
    phon_a2dp_pcm_format_t convert_out;
    phon_a2dp_pcm_format_t mixer_out;
    phon_a2dp_pcm_format_t dac_in;
    phon_a2dp_flow_t flow;
} phon_a2dp_snapshot_t;

typedef struct {
    uint32_t count;
    uint32_t uptime_ms;
    uint16_t handle;
    uint16_t value;
    uint8_t subevent;
    uint8_t status;
} phon_ble_hci_sample_t;

typedef struct {
    const char *stage;
    bool adv_requested;
    bool connected;
    uint8_t adv_status[4]; /* HCI 0x2036..0x2039, 0xff before completion */
    uint32_t restart_requests;
    uint32_t restart_attempts;
    int restart_rc;
    uint32_t commands;
    phon_ble_hci_sample_t connect;
    phon_ble_hci_sample_t advertising_end;
    phon_ble_hci_sample_t disconnect;
    phon_ble_hci_sample_t phy;
} phon_ble_diag_t;

/* D1: Dual-Mode Multipoint (1T2) */
#define PHON_BT_MAX_HOSTS             2u
#define PHON_BT_HOST_NAME_LEN         28u

#define PHON_BT_HOST_FLAG_CONNECTED   (1u << 0)
#define PHON_BT_HOST_FLAG_A2DP        (1u << 1)
#define PHON_BT_HOST_FLAG_HFP         (1u << 2)
#define PHON_BT_HOST_FLAG_ACTIVE_SRC  (1u << 3)
#define PHON_BT_HOST_FLAG_PAIRED      (1u << 4)

typedef enum {
    PHON_BT_MP_POLICY_CALL_PRIO   = 0,
    PHON_BT_MP_POLICY_LAST_ACTIVE = 1,
    PHON_BT_MP_POLICY_MANUAL_LOCK = 2
} phon_bt_multipoint_policy_t;

typedef struct {
    uint8_t mac[6];
    uint8_t flags;
    int8_t  rssi;
    char    name[PHON_BT_HOST_NAME_LEN]; /* NUL-padded UTF-8 */
} phon_bt_host_info_t;

/* D2: Google Fast Pair (0xFE2C) & Microsoft Swift Pair (0xFF 0x06 0x00) */
#define PHON_SP_NAME_MAX_LEN          32u

typedef struct {
    bool     fp_enabled;
    bool     fp_discoverable_only;
    uint8_t  fp_model_id[3];
    int8_t   fp_tx_dbm;
    uint8_t  fp_account_filter[16];
    uint8_t  fp_account_filter_len;
    bool     sp_enabled;
    uint16_t sp_interval_ms;
    uint8_t  sp_icon; /* 0 = Headphones, 1 = Earbuds */
    char     sp_name[PHON_SP_NAME_MAX_LEN];
} phon_hal_pairing_adv_cfg_t;

/* D3: Offline Find-My Beacons (Apple FMDN / MaclessHaystack & Google FMDN) */
typedef struct {
    bool     apple_enabled;
    uint8_t  apple_addr[6];
    uint8_t  apple_payload[31];
    uint8_t  apple_payload_len;
    bool     google_enabled;
    uint8_t  google_addr[6];
    uint8_t  google_payload[31];
    uint8_t  google_payload_len;
    int8_t   tx_dbm;
} phon_hal_findmy_adv_cfg_t;

int phon_hal_bt_init(phon_hal_bt_event_cb_t evt_cb, phon_hal_gatt_cmd_cb_t cmd_cb, phon_hal_gatt_ota_cb_t ota_cb, phon_hal_bat_pct_cb_t bat_cb);
bool phon_hal_bt_a2dp_snapshot(phon_a2dp_snapshot_t *out);
bool phon_hal_ble_diag(phon_ble_diag_t *out);
bool phon_hal_bt_lea_diag(char *out, size_t max);
bool phon_hal_bt_ldac_diag(char *out, size_t max);
int phon_hal_bt_set_ldac_enabled(bool en);
void phon_hal_bt_pause_a2dp(void);
void phon_hal_bt_disconnect_classic_all(void);
void phon_hal_bt_reconnect_last_classic(void);
void phon_hal_bt_prepare_poweroff(void);
void phon_hal_bt_media_control(phon_media_control_t control);
void phon_hal_bt_step_media_volume(bool increase);
int phon_hal_bt_set_lea_cis_enabled(bool en);
int phon_hal_bt_auracast_scan(bool en);
int phon_hal_bt_auracast_join(uint32_t broadcast_id, const uint8_t code16[16], bool encrypted);
int phon_hal_bt_auracast_leave(void);
#include "phon/proto/beacon_wire.h"

void phon_hal_bt_notify_battery_1pct(uint8_t pct);
void phon_hal_bt_update_beacon_status(uint8_t pct, uint8_t beacon_flags);
int phon_hal_gatt_notify_telemetry(uint8_t evt_id, const uint8_t *payload, uint16_t len);
const char *phon_hal_bt_get_device_name(void);
int phon_hal_bt_set_device_name(const char *utf8_name);

/* Optional Bluetooth SDP PnP (0x1200) / DIS (0x2A50) VID/PID spoof (OFF by default). */
#define PHON_BT_PNP_DEFAULT_SRC  0x01u
#define PHON_BT_PNP_DEFAULT_VID  0x05D6u
#define PHON_BT_PNP_DEFAULT_PID  0x000Au
#define PHON_BT_PNP_DEFAULT_VER  0x0240u

typedef struct {
    bool     enabled;
    uint8_t  vendor_id_source; /* 0x01 = Bluetooth SIG, 0x02 = USB-IF */
    uint16_t vendor_id;
    uint16_t product_id;
    uint16_t version;
} phon_bt_pnp_cfg_t;

void phon_hal_bt_get_pnp_id(phon_bt_pnp_cfg_t *out);
int  phon_hal_bt_set_pnp_id(const phon_bt_pnp_cfg_t *cfg);

/* D1: Dual-Mode Multipoint (1T2) */
int     phon_hal_bt_multipoint_set_enabled(bool enabled);
int     phon_hal_bt_multipoint_set_policy(phon_bt_multipoint_policy_t policy);
uint8_t phon_hal_bt_multipoint_get_hosts(phon_bt_host_info_t *out, uint8_t max_hosts,
                                        uint8_t *out_active_slot);
int     phon_hal_bt_multipoint_switch_active(uint8_t slot);
int     phon_hal_bt_multipoint_disconnect_host(uint8_t slot);

/* D2: Google Fast Pair + Microsoft Swift Pair */
int     phon_hal_bt_set_pairing_adv(const phon_hal_pairing_adv_cfg_t *cfg);

/* D3: Offline Find-My Beacons + P11 soft_poweroff periodic wakeup */
int     phon_hal_bt_set_findmy_adv(const phon_hal_findmy_adv_cfg_t *cfg);
int     phon_hal_bt_schedule_findmy_wake(bool enabled, uint16_t wake_interval_s, uint8_t burst_s);
bool    phon_hal_bt_was_findmy_wake(void);

#ifdef __cplusplus
}
#endif

#endif /* PHON_HAL_BT_RADIO_H */
