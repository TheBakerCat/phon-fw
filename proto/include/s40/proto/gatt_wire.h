/*
 * Haylou S40 Clean-Slate Open Firmware — BLE GATT v1 Wire Specification
 * Pure C11 / C++20 header (zero firmware-internal dependencies).
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_PROTO_GATT_WIRE_H
#define S40_PROTO_GATT_WIRE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "s40/proto/smart_anc_wire.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Standard Bluetooth SIG 16-bit Service & Characteristic UUIDs */
#define S40_BLE_UUID_SVC_DEVICE_INFO        0x180AU
#define S40_BLE_UUID_SVC_BATTERY            0x180FU
#define S40_BLE_UUID_SVC_BASS               0x184FU
#define S40_BLE_UUID_SVC_ASCS               0x184EU
#define S40_BLE_UUID_SVC_PACS               0x1850U
#define S40_BLE_UUID_CHAR_BATTERY_LEVEL     0x2A19U

/* Custom S40 Open Firmware 128-bit UUIDs ("HUYLOS40" ASCII prefix) */
#define S40_GATT_SVC_UUID_STR   "4855594C-4F53-3430-0001-000000000000"
#define S40_GATT_CMD_UUID_STR   "4855594C-4F53-3430-0002-000000000000"
#define S40_GATT_TELEM_UUID_STR "4855594C-4F53-3430-0003-000000000000"
#define S40_GATT_OTA_UUID_STR   "4855594C-4F53-3430-0004-000000000000"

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

/* "S4" v1 Binary Packet Envelope (7B header + N payload + 2B CRC16-CCITT) */
#define S40_GATT_MAGIC_0                    0x53U
#define S40_GATT_MAGIC_1                    0x34U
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

/* PEQ & Cue Config wire constants */
#define S40_GATT_PEQ_MAX_BATCH_PER_PACKET   31U
#define S40_GATT_PEQ_WIRE_BAND_BYTES        16U
#define S40_DEVICE_STATE_WIRE_BYTES         24U
#define S40_CAPABILITIES_WIRE_BYTES         16U
#define S40_CUE_CONFIG_WIRE_BYTES           6U
#ifndef S40_CUE_DEFAULT_VOL_PCT
#define S40_CUE_DEFAULT_VOL_PCT             60u
#endif
#define S40_CUE_MASK_ALL                    0x0000FFFFUL

typedef enum {
    S40_AUDIO_MODE_CLASSIC_LDAC    = 0,
    S40_AUDIO_MODE_CLASSIC_AAC_SBC = 1,
    S40_AUDIO_MODE_LE_UNICAST_CIS  = 2,
    S40_AUDIO_MODE_AURACAST_BIS    = 3
} s40_bt_audio_mode_t;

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

typedef enum {
    S40_OP_GET_DEVICE_STATE       = 0x01,
    S40_OP_SET_ANC_MODE           = 0x02,
    S40_OP_SET_AUDIO_MODE         = 0x03,
    S40_OP_AURACAST_CONTROL       = 0x04,
    S40_OP_GET_CAPABILITIES       = 0x05,

    S40_OP_PEQ_SET_PREAMP         = 0x10,
    S40_OP_PEQ_SET_BANDS_BATCH    = 0x11,
    S40_OP_PEQ_COMMIT             = 0x12,
    S40_OP_PEQ_DRIVER_COMP_TOGGLE = 0x13,
    S40_OP_PEQ_STUDIO_CMD         = 0x14,
    S40_OP_PSYCHO_CFG             = 0x15,
    S40_OP_CONVOLVER_CMD          = 0x16,

    S40_OP_SLEEP_AND_GESTURE_CFG  = 0x20,
    S40_OP_SMART_ANC_SET_CFG      = 0x21,
    S40_OP_SMART_ANC_GET_CFG      = 0x22,
    S40_OP_SMART_ANC_GET_TELEM    = 0x23,
    S40_OP_FIT_CALIB_CMD          = 0x24,
    S40_OP_MULTIPOINT_CMD         = 0x25,
    S40_OP_PAIRING_PROTO_CMD      = 0x26,
    S40_OP_FIND_MY_CMD            = 0x27,

    S40_OP_OTA_BEGIN              = 0x30,
    S40_OP_OTA_DATA               = 0x31,
    S40_OP_OTA_FINALIZE           = 0x32,
    S40_OP_OTA_ROLLBACK           = 0x33,
    S40_OP_REBOOT_MASKROM_DFU     = 0x34,
    S40_OP_READ_CRASH_DUMP        = 0x35,
    S40_OP_HW1_DIAG_PROBE         = 0x36,

    S40_OP_SET_CUE_CONFIG         = 0x42,
    S40_OP_GET_CUE_CONFIG         = 0x43
} s40_gatt_opcode_t;

/* Actions & flags for S40_OP_PEQ_STUDIO_CMD (0x14) */
#define S40_PEQ_STUDIO_ACT_GET_STATE        0x00u
#define S40_PEQ_STUDIO_ACT_LIVE_DELTA_APPLY 0x01u
#define S40_PEQ_STUDIO_ACT_SAVE_TO_FLASH    0x02u
#define S40_PEQ_STUDIO_ACT_REVERT_SAVED     0x03u
#define S40_PEQ_STUDIO_ACT_RESET_FLAT       0x04u
#define S40_PEQ_STUDIO_ACT_GET_BANDS        0x05u
#define S40_PEQ_STUDIO_MAX_DELTA_BANDS      30u
#define S40_PEQ_STUDIO_MAX_READ_BANDS       28u

/* Layer tag in wire band b[2] bits [5:4] (bit 0 = enabled) */
#define S40_PEQ_STUDIO_BAND_EN_MASK         0x01u
#define S40_PEQ_STUDIO_LAYER_TAG_SHIFT      4u
#define S40_PEQ_STUDIO_LAYER_TAG_MASK       0x03u
#define S40_PEQ_STUDIO_LAYER_TAG_LEGACY     0u
#define S40_PEQ_STUDIO_LAYER_TAG_USER       1u
#define S40_PEQ_STUDIO_LAYER_TAG_AUTOEQ     2u
#define S40_PEQ_STUDIO_LAYER_TAG_EMULATION  3u

#define S40_PEQ_STUDIO_REQ_BYPASS           (1u << 0)
#define S40_PEQ_STUDIO_REQ_AUTO_PREAMP      (1u << 1)
#define S40_PEQ_STUDIO_REQ_REPLACE_ALL      (1u << 2)
#define S40_PEQ_STUDIO_REQ_APPLY_PREAMP     (1u << 3)

#define S40_PEQ_STUDIO_RSP_BYPASS           (1u << 0)
#define S40_PEQ_STUDIO_RSP_AUTO_PREAMP      (1u << 1)
#define S40_PEQ_STUDIO_RSP_DIRTY            (1u << 2)
#define S40_PEQ_STUDIO_RSP_FACTORY_COMP     (1u << 3)

/* Wire constants for S40_OP_PSYCHO_CFG (0x15) */
#define S40_PSYCHO_CFG_WIRE_BYTES           20u
#define S40_PSYCHO_FLAG_LOUDNESS_EN         (1u << 0)
#define S40_PSYCHO_FLAG_SPATIAL_MS_EN       (1u << 1)
#define S40_PSYCHO_FLAG_TUBE_EN             (1u << 2)
#define S40_PSYCHO_FLAG_PBASS_EN            (1u << 3)
#define S40_PSYCHO_FLAG_LOUD_HEADROOM       (1u << 4)
#define S40_PSYCHO_FLAG_MS_CLIP_PROTECT     (1u << 5)
#define S40_PSYCHO_VOL_FOLLOW_A2DP          0xFFu

/* Actions & formats for S40_OP_CONVOLVER_CMD (0x16) */
#define S40_CONV_ACT_GET_STATUS             0x00u
#define S40_CONV_ACT_SET_PARAMS             0x01u
#define S40_CONV_ACT_UPLOAD_BEGIN           0x02u
#define S40_CONV_ACT_UPLOAD_CHUNK           0x03u
#define S40_CONV_ACT_UPLOAD_COMMIT          0x04u
#define S40_CONV_ACT_CLEAR_IR               0x05u
#define S40_CONV_FMT_PCM16_LE               0x00u
#define S40_CONV_FMT_WAV_IRS                0x01u
#define S40_CONV_MAX_CHUNK_BYTES            480u

/* Extended S40_OP_SLEEP_AND_GESTURE_CFG (0x20) wire length */
#define S40_PERIPH_CFG_EXT_WIRE_BYTES       16u

/* Wave 3 Ecosystem wire constants (0x25 Multipoint, 0x26 Fast/Swift Pair, 0x27 Find-My) */
#define S40_MP_ACT_GET_STATE                0x00u
#define S40_MP_ACT_SET_CFG                  0x01u
#define S40_MP_ACT_SWITCH_ACTIVE            0x02u
#define S40_MP_ACT_DISCONNECT_HOST          0x03u
#define S40_MP_HOST_WIRE_BYTES              36u
#define S40_MP_MAX_HOSTS                    2u
#define S40_MP_POLICY_CALL_PRIO             0u
#define S40_MP_POLICY_LAST_ACTIVE           1u
#define S40_MP_POLICY_MANUAL_LOCK           2u

#define S40_PAIR_ACT_GET_CFG                0x00u
#define S40_PAIR_ACT_SET_CFG                0x01u
#define S40_PAIR_ACT_SET_FP_KEY             0x02u
#define S40_PAIR_CFG_WIRE_BYTES             40u
#define S40_PAIR_FP_KEY_BYTES               32u
#define S40_PAIR_FLAG_FP_EN                 (1u << 0)
#define S40_PAIR_FLAG_SP_EN                 (1u << 1)
#define S40_PAIR_FLAG_FP_KEY_LOADED         (1u << 2)
#define S40_PAIR_FLAG_FP_DISC_ONLY          (1u << 3)

#define S40_FINDMY_ACT_GET_STATE            0x00u
#define S40_FINDMY_ACT_SET_SIREN            0x01u
#define S40_FINDMY_ACT_SET_BEACON_CFG       0x02u
#define S40_FINDMY_ACT_SET_BEACON_KEY       0x03u
#define S40_FINDMY_STATE_WIRE_BYTES         16u
#define S40_FINDMY_NET_APPLE                0u
#define S40_FINDMY_NET_GOOGLE               1u
#define S40_FINDMY_FLAG_SIREN_ON            (1u << 0)
#define S40_FINDMY_FLAG_APPLE_EN            (1u << 1)
#define S40_FINDMY_FLAG_GOOGLE_EN           (1u << 2)
#define S40_FINDMY_FLAG_PERIODIC_WAKE       (1u << 3)
#define S40_FINDMY_FLAG_APPLE_KEY_LOADED    (1u << 4)
#define S40_FINDMY_FLAG_GOOGLE_KEY_LOADED   (1u << 5)

/* Extra status bits in GET_DEVICE_STATE byte 7 (charging_flags; bits 0..2 = chg/vbus/full) */
#define S40_DEV_FLAG_UNREAD_CRASH           (1u << 3)
#define S40_DEV_FLAG_SILENT_CRASH_BOOT      (1u << 4)

/* Sub-commands for S40_OP_READ_CRASH_DUMP (0x35) with 1-byte payload */
#define S40_CRASH_CMD_CLEAR                 0x01u
#define S40_CRASH_CMD_MARK_READ             0x02u

/* Actions for S40_OP_HW1_DIAG_PROBE (0x36) */
#define S40_HW1_ACT_GET_RESULT              0x00u
#define S40_HW1_ACT_START_PROBE             0x01u
#define S40_HW1_ACT_GET_POWER               0x02u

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
    S40_GATT_STATUS_ERR_BUF_TOO_SMALL = 0x09,
    S40_GATT_STATUS_PENDING           = 0x0A
} s40_gatt_status_t;

typedef enum {
    S40_AURACAST_ACT_STOP         = 0x00,
    S40_AURACAST_ACT_SCAN_START   = 0x01,
    S40_AURACAST_ACT_SCAN_STOP    = 0x02,
    S40_AURACAST_ACT_JOIN         = 0x03,
    S40_AURACAST_ACT_GET_SOURCES  = 0x04
} s40_auracast_action_t;

typedef enum {
    S40_AURACAST_STATE_IDLE       = 0,
    S40_AURACAST_STATE_SCANNING   = 1,
    S40_AURACAST_STATE_PA_SYNCED  = 2,
    S40_AURACAST_STATE_CODE_REQ   = 3,
    S40_AURACAST_STATE_BIG_SYNCED = 4
} s40_auracast_state_t;

typedef enum {
    S40_EVT_GESTURE_DETECTED      = 0x01,
    S40_EVT_BATTERY_CHANGED       = 0x02,
    S40_EVT_ANC_MODE_CHANGED      = 0x03,
    S40_EVT_AUDIO_MODE_CHANGED    = 0x04,
    S40_EVT_AURACAST_STATE        = 0x05,
    S40_EVT_SLEEP_TIER_CHANGED    = 0x06,
    S40_EVT_OTA_WINDOW_ACK        = 0x07,
    S40_EVT_SMART_ANC_STATE       = 0x08,
    S40_EVT_MULTIPOINT_CHANGED    = 0x09
} s40_gatt_event_id_t;

typedef struct {
    uint8_t  fw_ver_major;
    uint8_t  fw_ver_minor;
    uint8_t  fw_ver_patch;
    uint8_t  active_bank;
    uint8_t  battery_pct;
    uint16_t battery_mv;
    uint8_t  charging_flags;
    uint8_t  audio_mode;
    uint8_t  active_codec;
    uint32_t sample_rate_hz;
    uint8_t  anc_mode;
    uint8_t  anc_depth;
    uint8_t  wind_noise_cancel;
    uint8_t  sleep_tier;
    uint8_t  imu_status;
    uint8_t  auracast_state;
    uint32_t auracast_broadcast_id;
} s40_device_state_snapshot_t;

typedef struct {
    uint32_t broadcast_id;
    int8_t   rssi_dbm;
    uint8_t  encrypted;
    char     broadcast_name[26];
} s40_auracast_source_entry_t;

/* Wire payload for S40_OP_SET_CUE_CONFIG (0x42) & S40_OP_GET_CUE_CONFIG (0x43):
 * serialized byte-tight as [enabled:u8, volume_pct:u8, enabled_mask_le32:u32_le] (6 B) */
typedef struct {
    uint8_t  enabled;
    uint8_t  volume_pct;
    uint32_t enabled_mask;
} s40_cue_config_wire_t;

/* S40_OP_GET_CAPABILITIES (0x05) constants matching core OpenFwCapabilities */
#define S40_OPENFW_MODEL_ID_S40       18u
#define S40_OPENFW_HW_REV             1u
#define S40_OPENFW_MAX_PEQ_BANDS      64u
#define S40_OPENFW_FACTORY_PEQ_BANDS  10u
#define S40_OPENFW_ANC_DEPTH_LEVELS   3u

#define S40_CODEC_MASK_SBC      (1u << 0)
#define S40_CODEC_MASK_AAC      (1u << 1)
#define S40_CODEC_MASK_LDAC     (1u << 2)
#define S40_CODEC_MASK_LC3_CIS  (1u << 3)
#define S40_CODEC_MASK_LC3_BIS  (1u << 4)
#define S40_CODEC_MASK_HFP_MSBC (1u << 5)
#define S40_CODEC_MASK_UAC_PCM  (1u << 6)
#define S40_S40_SUPPORTED_CODECS 0x7Fu /* SBC | AAC | LDAC | LC3_CIS | LC3_BIS | HFP_MSBC | UAC_PCM */

#define S40_CAP_FEAT_SINGLE_BATTERY       (1ULL << 0)
#define S40_CAP_FEAT_ANC_FIXED            (1ULL << 2)
#define S40_CAP_FEAT_ANC_TRANSPARENCY     (1ULL << 3)
#define S40_CAP_FEAT_ANC_ADAPTIVE         (1ULL << 4)
#define S40_CAP_FEAT_ANC_DEPTH            (1ULL << 5)
#define S40_CAP_FEAT_ANC_WIND_CANCEL      (1ULL << 6)
#define S40_CAP_FEAT_HW_PEQ               (1ULL << 7)
#define S40_CAP_FEAT_INDEPENDENT_LR_PEQ   (1ULL << 8)
#define S40_CAP_FEAT_FACTORY_CURVE_TOGGLE (1ULL << 9)
#define S40_CAP_FEAT_AUDIO_MODE_SWITCH    (1ULL << 10)
#define S40_CAP_FEAT_LE_AUDIO_UNICAST     (1ULL << 11)
#define S40_CAP_FEAT_AURACAST_SINK        (1ULL << 12)
#define S40_CAP_FEAT_IMU_GESTURES         (1ULL << 13)
#define S40_CAP_FEAT_SMART_SLEEP_P11      (1ULL << 15)
#define S40_CAP_FEAT_CUSTOM_CUES          (1ULL << 16)
#define S40_CAP_FEAT_SIGNED_DUALBANK_OTA  (1ULL << 17)
#define S40_CAP_FEAT_CRASH_DUMP_READ      (1ULL << 18)
#define S40_CAP_FEAT_MASKROM_DFU_REBOOT   (1ULL << 19)
#define S40_CAP_FEAT_QUIET_ROOM_ANC       (1ULL << 20)
#define S40_CAP_FEAT_HOOD_MODE            (1ULL << 21)
#define S40_CAP_FEAT_FIT_SEAL_CALIB       (1ULL << 22)
#define S40_CAP_FEAT_ANTI_SHOCK_DRC       (1ULL << 23)
#define S40_CAP_FEAT_HUM_NOTCH_TRACKER    (1ULL << 24)
#define S40_CAP_FEAT_SPEAK_TO_CHAT        (1ULL << 25)
#define S40_CAP_FEAT_TRANSPARENCY_PROFILES (1ULL << 26)
#define S40_CAP_FEAT_PEQ_STUDIO_FAST_DELTA (1ULL << 27)
#define S40_CAP_FEAT_PSYCHOACOUSTICS       (1ULL << 28)
#define S40_CAP_FEAT_CONVOLVER_48K         (1ULL << 29)
#define S40_CAP_FEAT_TOUCH_PALM_DUAL_LED   (1ULL << 30)
#define S40_CAP_FEAT_MULTIPOINT            (1ULL << 31)
#define S40_CAP_FEAT_FAST_SWIFT_PAIR       (1ULL << 32)
#define S40_CAP_FEAT_FIND_MY_BEACONS       (1ULL << 33)
#define S40_S40_FEATURE_FLAGS ( \
    S40_CAP_FEAT_SINGLE_BATTERY | S40_CAP_FEAT_ANC_FIXED | S40_CAP_FEAT_ANC_TRANSPARENCY | \
    S40_CAP_FEAT_ANC_ADAPTIVE | S40_CAP_FEAT_ANC_DEPTH | S40_CAP_FEAT_ANC_WIND_CANCEL | \
    S40_CAP_FEAT_HW_PEQ | S40_CAP_FEAT_INDEPENDENT_LR_PEQ | S40_CAP_FEAT_FACTORY_CURVE_TOGGLE | \
    S40_CAP_FEAT_AUDIO_MODE_SWITCH | S40_CAP_FEAT_LE_AUDIO_UNICAST | S40_CAP_FEAT_AURACAST_SINK | \
    S40_CAP_FEAT_IMU_GESTURES | S40_CAP_FEAT_SMART_SLEEP_P11 | S40_CAP_FEAT_CUSTOM_CUES | \
    S40_CAP_FEAT_SIGNED_DUALBANK_OTA | S40_CAP_FEAT_CRASH_DUMP_READ | S40_CAP_FEAT_MASKROM_DFU_REBOOT | \
    S40_CAP_FEAT_QUIET_ROOM_ANC | S40_CAP_FEAT_HOOD_MODE | S40_CAP_FEAT_FIT_SEAL_CALIB | \
    S40_CAP_FEAT_ANTI_SHOCK_DRC | S40_CAP_FEAT_HUM_NOTCH_TRACKER | S40_CAP_FEAT_SPEAK_TO_CHAT | \
    S40_CAP_FEAT_TRANSPARENCY_PROFILES | S40_CAP_FEAT_PEQ_STUDIO_FAST_DELTA | \
    S40_CAP_FEAT_PSYCHOACOUSTICS | S40_CAP_FEAT_CONVOLVER_48K | \
    S40_CAP_FEAT_TOUCH_PALM_DUAL_LED | S40_CAP_FEAT_MULTIPOINT | \
    S40_CAP_FEAT_FAST_SWIFT_PAIR | S40_CAP_FEAT_FIND_MY_BEACONS)

#ifdef __cplusplus
}
#endif

#endif /* S40_PROTO_GATT_WIRE_H */
