/*
 * Haylou S40 (JL7083F6 / br50) Clean-Slate Open Firmware
 * Module: Zero-RCSP Bluetooth Stack, Custom BLE GATT Protocol v1,
 *         1% Battery Engine, LDAC + LE Audio (2-CIS) + Auracast (2-BIS + BASS)
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_GATT_PROTO_H
#define S40_GATT_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 1. BLE GATT Services & Characteristic UUIDs (Zero RCSP, Zero Classic SPP)
 * ========================================================================== */

/* Standard Bluetooth SIG 16-bit Service / Characteristic UUIDs */
#define S40_BLE_UUID_SVC_DEVICE_INFO        0x180AU
#define S40_BLE_UUID_SVC_BATTERY            0x180FU
#define S40_BLE_UUID_SVC_BASS               0x184FU  /* Broadcast Audio Scan Service */
#define S40_BLE_UUID_SVC_ASCS               0x184EU  /* Audio Stream Control Service */
#define S40_BLE_UUID_SVC_PACS               0x1850U  /* Published Audio Capabilities */
#define S40_BLE_UUID_CHAR_BATTERY_LEVEL     0x2A19U  /* 1% step 0..100% Read | Notify */

/*
 * Custom S40 Open Firmware 128-bit UUIDs ("HUYLOS40" ASCII prefix):
 *   Service:        4855594C-4F53-3430-0001-000000000000
 *   Cmd / Response: 4855594C-4F53-3430-0002-000000000000 (Write, WriteNoRsp, Notify, Read)
 *   Telemetry/Evt:  4855594C-4F53-3430-0003-000000000000 (Read, Notify)
 *   Fast OTA Data:  4855594C-4F53-3430-0004-000000000000 (WriteNoRsp, MTU 517 / DLE 251 / 2M PHY)
 */
#define S40_GATT_SVC_UUID_STR   "4855594C-4F53-3430-0001-000000000000"
#define S40_GATT_CMD_UUID_STR   "4855594C-4F53-3430-0002-000000000000"
#define S40_GATT_TELEM_UUID_STR "4855594C-4F53-3430-0003-000000000000"
#define S40_GATT_OTA_UUID_STR   "4855594C-4F53-3430-0004-000000000000"

/* Little-endian 16-byte representation for ATT attribute tables & Adv EIR */
#define S40_UUID128_S40_LE(short16_lo, short16_hi) \
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00,            \
    (short16_lo), (short16_hi),                    \
    0x30, 0x34, 0x53, 0x4F, 0x4C, 0x59, 0x55, 0x48

/* Negotiated High-Speed BLE Link Parameters */
#define S40_BLE_DEFAULT_ATT_MTU             517U
#define S40_BLE_MAX_ATT_VALUE_LEN           512U
#define S40_BLE_DLE_TX_OCTETS               251U
#define S40_BLE_DLE_TX_TIME_US              2120U
#define S40_GATT_OTA_WINDOW_BYTES           4096U
#define S40_GATT_OTA_MAX_CHUNK_BYTES        508U

/* ==========================================================================
 * 2. Lightweight Binary Packet Framing ("S4" v1 + CRC-16/CCITT-FALSE)
 * ==========================================================================
 *
 * Wire Frame Layout (Little-Endian multi-byte integers & IEEE-754 floats):
 *   Offset  Size  Field
 *   0       1     magic0    = 0x53 ('S')
 *   1       1     magic1    = 0x34 ('4')
 *   2       1     version   = 0x01
 *   3       1     seq       = caller sequence ID (echoed in response)
 *   4       1     opcode    = command opcode (responses set bit 7: opcode | 0x80)
 *   5       2     len_le16  = payload length in bytes (0 .. S40_GATT_MAX_PAYLOAD)
 *   7       N     payload   = command/response/event payload (status is byte 0 of rsp)
 *   7 + N   2     crc16_le  = CRC-16/CCITT-FALSE over bytes [0 .. 7 + N - 1]
 */
#define S40_GATT_MAGIC_0                    0x53U   /* 'S' */
#define S40_GATT_MAGIC_1                    0x34U   /* '4' */
#define S40_GATT_PROTO_VERSION              0x01U
#define S40_GATT_HEADER_SIZE                7U
#define S40_GATT_CRC_SIZE                   2U
#define S40_GATT_OVERHEAD_SIZE              (S40_GATT_HEADER_SIZE + S40_GATT_CRC_SIZE)
#define S40_GATT_MAX_FRAME_SIZE             S40_BLE_MAX_ATT_VALUE_LEN
#define S40_GATT_MAX_PAYLOAD                (S40_GATT_MAX_FRAME_SIZE - S40_GATT_OVERHEAD_SIZE)

#define S40_GATT_OP_RSP_FLAG                0x80U
#define S40_GATT_OP_EVT_NOTIFY              0x7FU

/* Confirmation tokens for state-altering flash/boot commands */
#define S40_OTA_ROLLBACK_MAGIC_LE           0x214B4252UL /* "RBK!" */
#define S40_MASKROM_DFU_MAGIC_LE            0x21554644UL /* "DFU!" */

/* Firmware version reported in GET_DEVICE_STATE */
#define S40_FW_VER_MAJOR                    1U
#define S40_FW_VER_MINOR                    0U
#define S40_FW_VER_PATCH                    0U

/* ==========================================================================
 * 3. Protocol Enumerations & Payload Wire Structures
 * ========================================================================== */

/* Required Public Audio Transport Mode Enum */
typedef enum {
    S40_AUDIO_MODE_CLASSIC_LDAC    = 0,
    S40_AUDIO_MODE_CLASSIC_AAC_SBC = 1,
    S40_AUDIO_MODE_LE_UNICAST_CIS  = 2,
    S40_AUDIO_MODE_AURACAST_BIS    = 3
} s40_bt_audio_mode_t;

/* Active Audio Codec Telemetry ID */
typedef enum {
    S40_CODEC_IDLE      = 0,
    S40_CODEC_SBC       = 1,
    S40_CODEC_AAC       = 2,
    S40_CODEC_LDAC      = 3,
    S40_CODEC_LC3_CIS   = 4,
    S40_CODEC_LC3_BIS   = 5,
    S40_CODEC_HFP_MSBC  = 6,
    S40_CODEC_UAC_PCM   = 7
} s40_active_codec_t;

/* Command Opcodes */
typedef enum {
    S40_OP_GET_DEVICE_STATE       = 0x01,
    S40_OP_SET_ANC_MODE           = 0x02,
    S40_OP_SET_AUDIO_MODE         = 0x03,
    S40_OP_AURACAST_CONTROL       = 0x04,

    S40_OP_PEQ_SET_PREAMP         = 0x10,
    S40_OP_PEQ_SET_BANDS_BATCH    = 0x11,
    S40_OP_PEQ_COMMIT             = 0x12,
    S40_OP_PEQ_DRIVER_COMP_TOGGLE = 0x13,

    S40_OP_SLEEP_AND_GESTURE_CFG  = 0x20,

    S40_OP_OTA_BEGIN              = 0x30,
    S40_OP_OTA_DATA               = 0x31,
    S40_OP_OTA_FINALIZE           = 0x32,
    S40_OP_OTA_ROLLBACK           = 0x33,
    S40_OP_REBOOT_MASKROM_DFU     = 0x34,
    S40_OP_READ_CRASH_DUMP        = 0x35
} s40_gatt_opcode_t;

/* Response Status Codes (payload[0] on every command response) */
typedef enum {
    S40_GATT_STATUS_OK                = 0x00,
    S40_GATT_STATUS_ERR_BAD_MAGIC     = 0x01,
    S40_GATT_STATUS_ERR_BAD_VERSION   = 0x02,
    S40_GATT_STATUS_ERR_BAD_CRC       = 0x03,
    S40_GATT_STATUS_ERR_BAD_LEN       = 0x04,
    S40_GATT_STATUS_ERR_UNKNOWN_OP    = 0x05,
    S40_GATT_STATUS_ERR_INVALID_ARG   = 0x06,
    S40_GATT_STATUS_ERR_STATE         = 0x07,
    S40_GATT_STATUS_ERR_HW_FAIL       = 0x08,
    S40_GATT_STATUS_ERR_BUF_TOO_SMALL = 0x09
} s40_gatt_status_t;

/* Auracast Control Sub-Actions (S40_OP_AURACAST_CONTROL) */
typedef enum {
    S40_AURACAST_ACT_STOP         = 0x00,
    S40_AURACAST_ACT_SCAN_START   = 0x01,
    S40_AURACAST_ACT_SCAN_STOP    = 0x02,
    S40_AURACAST_ACT_JOIN         = 0x03,
    S40_AURACAST_ACT_GET_SOURCES  = 0x04
} s40_auracast_action_t;

/* Auracast Receiver State */
typedef enum {
    S40_AURACAST_STATE_IDLE       = 0,
    S40_AURACAST_STATE_SCANNING   = 1,
    S40_AURACAST_STATE_PA_SYNCED  = 2,
    S40_AURACAST_STATE_CODE_REQ   = 3,
    S40_AURACAST_STATE_BIG_SYNCED = 4
} s40_auracast_state_t;

/* Asynchronous Event IDs pushed on Telemetry Notify Characteristic (...0003) */
typedef enum {
    S40_EVT_GESTURE_DETECTED      = 0x01,
    S40_EVT_BATTERY_CHANGED       = 0x02,
    S40_EVT_ANC_MODE_CHANGED      = 0x03,
    S40_EVT_AUDIO_MODE_CHANGED    = 0x04,
    S40_EVT_AURACAST_STATE        = 0x05,
    S40_EVT_SLEEP_TIER_CHANGED    = 0x06,
    S40_EVT_OTA_WINDOW_ACK        = 0x07
} s40_gatt_event_id_t;

/* Maximum PEQ bands packed into a single MTU-517 batch frame:
 * 7B header + 1B count + 31 * 16B (= 496B) + 2B CRC = 506B <= 512B */
#define S40_GATT_PEQ_MAX_BATCH_PER_PACKET   31U
#define S40_GATT_PEQ_WIRE_BAND_BYTES        16U

/* Device State Snapshot returned by S40_OP_GET_DEVICE_STATE (24 bytes after status) */
typedef struct {
    uint8_t  fw_ver_major;
    uint8_t  fw_ver_minor;
    uint8_t  fw_ver_patch;
    uint8_t  active_bank;          /* 1 = 0x001000, 2 = 0x0fb000 */
    uint8_t  battery_pct;          /* 0..100 (1% resolution) */
    uint16_t battery_mv;           /* Calibrated terminal voltage in mV */
    uint8_t  charging_flags;       /* bit0: charging, bit1: vbus_present, bit2: full */
    uint8_t  audio_mode;           /* s40_bt_audio_mode_t */
    uint8_t  active_codec;         /* s40_active_codec_t */
    uint32_t sample_rate_hz;       /* Active pipeline Fs (e.g. 96000, 48000) */
    uint8_t  anc_mode;             /* s40_anc_mode_t (0..3) */
    uint8_t  anc_depth;            /* s40_anc_depth_t (1..3) */
    uint8_t  wind_noise_cancel;    /* 0 or 1 */
    uint8_t  sleep_tier;           /* s40_power_tier_t (0..3) */
    uint8_t  imu_status;           /* bit0: online, bit1: int1_wired, bits4..7: gestures */
    uint8_t  auracast_state;       /* s40_auracast_state_t */
    uint32_t auracast_broadcast_id;/* 24-bit Broadcast_ID if joined/syncing, else 0 */
} s40_device_state_snapshot_t;

#define S40_DEVICE_STATE_WIRE_BYTES         24U

/* Discovered Auracast Broadcast Source Entry */
typedef struct {
    uint32_t broadcast_id;         /* 24-bit Bluetooth SIG Broadcast_ID */
    int8_t   rssi_dbm;
    uint8_t  encrypted;            /* 0 = open, 1 = 16-byte Broadcast_Code required */
    char     broadcast_name[26];   /* Null-terminated UTF-8 broadcast name */
} s40_auracast_source_entry_t;

/* Stack Trap-Fix Verification Diagnostic Summary */
typedef struct {
    bool zero_rcsp_enforced;
    bool zero_spp_enforced;
    bool full_ble_gatt_enabled;    /* Trap 1 fix: BT_BTSTACK_LE active without RCSP */
    bool le_2m_phy_in_default;     /* Trap 3 fix: LE_2M_PHY | CIS | BIS enabled */
    bool ctkd_aes_ccm_edr_enabled; /* Commit a313dca CTKD fix */
    bool android_lea_adv_flag_fix; /* Commit 397e4fa secondary adv flag fix */
    bool ota_bank_confirmed;       /* s40_ota_confirm_running_bank() invoked */
    uint8_t ldac_sep_bytes[10];    /* 00 ff 2d 01 00 00 aa 00 3c 07 */
} s40_bt_stack_diag_t;

/* ==========================================================================
 * 4. Required Public API Prototypes
 * ========================================================================== */

int s40_bt_gatt_init(void);
int s40_bt_set_audio_mode(s40_bt_audio_mode_t mode);
s40_bt_audio_mode_t s40_bt_get_audio_mode(void);
int s40_auracast_join_broadcast(uint32_t broadcast_id, const uint8_t broadcast_code[16], bool encrypted);
uint8_t s40_battery_get_percent_1pct(uint16_t *out_mv, bool *out_charging);
void s40_battery_feed_adc_sample(uint16_t vbat_raw, uint16_t vbg_raw, bool vbus_present, bool audio_active);
int s40_gatt_handle_packet(const uint8_t *rx, uint16_t rx_len, uint8_t *tx_out, uint16_t *tx_inout_len);
int s40_gatt_handle_ota_stream(const uint8_t *chunk, uint16_t len);
void s40_gatt_notify_gesture_or_state(uint8_t event_id, const uint8_t *payload, uint16_t len);

/* ==========================================================================
 * 5. Module Co-ordination & Protocol Helper APIs
 * ========================================================================== */

/* CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, xorout=0x0000) */
uint16_t s40_crc16_ccitt(const uint8_t *data, size_t len);

/* Build a framed S40 GATT v1 packet into out_frame; returns total frame length or <0 */
int s40_gatt_build_frame(uint8_t seq, uint8_t opcode, const uint8_t *payload,
                         uint16_t payload_len, uint8_t *out_frame, uint16_t out_cap);

/* Battery subsystem lifecycle & open-circuit voltage query */
void s40_battery_init(void);
uint16_t s40_battery_get_vocv_mv(void);
uint8_t s40_battery_curve_lookup_1pct(uint16_t vocv_mv);

/* BT & GATT Server subsystem hooks */
int s40_gatt_server_init(void);
void s40_gatt_notify_battery_1pct(uint8_t pct);
uint32_t s40_bt_get_active_sample_rate_hz(void);
s40_active_codec_t s40_bt_get_active_codec(void);
void s40_bt_get_stack_diag(s40_bt_stack_diag_t *out_diag);
void s40_bt_on_hfp_battery_changed(uint8_t pct_1_to_100);

/* LE Audio (2-CIS) & Auracast (2-BIS + BASS 0x184F) subsystem hooks */
int s40_le_audio_auracast_init(void);
int s40_lea_cis_set_enabled(bool enable);
bool s40_lea_cis_is_streaming(void);
int s40_auracast_scan_control(bool start_scan);
int s40_auracast_stop_and_leave(bool need_recover_after_call);
int s40_auracast_recover_after_call(void);
s40_auracast_state_t s40_auracast_get_state(uint32_t *out_broadcast_id);
uint8_t s40_auracast_get_discovered_sources(s40_auracast_source_entry_t *out_list, uint8_t max_entries);
int s40_auracast_on_bass_write(uint8_t bass_event, const uint8_t *packet, uint16_t size);
void s40_auracast_inject_discovered_source(uint32_t broadcast_id, int8_t rssi_dbm,
                                           bool encrypted, const char *name);

/* GATT OTA & Telemetry state inspection (used by runtime & host tests) */
void s40_gatt_get_ota_progress(uint32_t *out_rx_offset, uint32_t *out_total_size, bool *out_active);
uint16_t s40_gatt_get_last_notification(uint8_t *out_buf, uint16_t max_len, uint32_t *out_count);

#ifdef __cplusplus
}
#endif

#endif /* S40_GATT_PROTO_H */
