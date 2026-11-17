/*
 * Haylou S40 (JL7083F6 / br50) Clean-Slate Open Firmware
 * Module: Custom BLE GATT Server & Binary Protocol v1 Dispatcher
 *         (s40_gatt_server.c)
 *
 * Implements:
 *   1. Standard BLE Battery Service 0x180F (0x2A19 1% notifications) +
 *      Device Information Service 0x180A + Custom S40 Open GATT Service:
 *        - Service UUID:        4855594C-4F53-3430-0001-000000000000
 *        - Cmd/Rsp Char:        4855594C-4F53-3430-0002-000000000000
 *        - Telemetry/Evt Char:  4855594C-4F53-3430-0003-000000000000
 *        - Fast OTA Data Char:  4855594C-4F53-3430-0004-000000000000
 *   2. High-speed BLE link negotiation: ATT MTU 517 + DLE 251 B (2120 us) +
 *      LE 2M PHY + sliding-window Write-Without-Response OTA bursts (~10-15s).
 *   3. Android LE Audio coexistence fix (commit 397e4fa): secondary custom BLE
 *      advertisement omits FLAGS_GENERAL_DISCOVERABLE_MODE (0x06) so Android
 *      routes LE Audio via 0x184E/0x184F Extended Advertising cleanly.
 *   4. Alignment-safe CRC-16/CCITT-FALSE binary frame parser & dispatcher
 *      covering Device State, ANC, Audio Modes, Auracast, 64-Band Float PEQ,
 *      Smart Sleep / 3D Head Gestures, Dual-Bank OTA, MaskROM DFU, & Crash Dump.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/s40_gatt_proto.h"

#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(__has_include)
#if __has_include("s40/s40_board.h")
#include "s40/s40_board.h"
#define S40_GATT_HAS_BOARD_H 1
#endif
#if __has_include("s40/s40_ota_rescue.h")
#include "s40/s40_ota_rescue.h"
#define S40_GATT_HAS_OTA_H 1
#endif
#if __has_include("s40/s40_audio_eq.h")
#include "s40/s40_audio_eq.h"
#define S40_GATT_HAS_AUDIO_EQ_H 1
#endif
#if __has_include("s40/s40_imu_p11.h")
#include "s40/s40_imu_p11.h"
#define S40_GATT_HAS_IMU_H 1
#endif
#endif

/* ==========================================================================
 * Guarded Cross-Module Prototypes (Exact Parity with Sibling Headers)
 * ========================================================================== */
#ifndef S40_GATT_HAS_BOARD_H
extern void s40_log(const char *fmt, ...);
#endif

#ifndef S40_GATT_HAS_OTA_H
#define S40_BANK2_FLASH_OFFSET_FALLBACK 0x000FB000UL
extern int s40_ota_begin(uint32_t image_size, uint32_t expected_crc16,
                         const uint8_t sha256[32], const uint8_t ecdsa_sig[64]);
extern int s40_ota_write_chunk(uint32_t offset, const uint8_t *data, uint32_t len);
extern int s40_ota_finalize_and_arm_tentative(void);
extern int s40_ota_force_rollback(void);
extern void s40_reboot_to_maskrom_dfu(void);
extern int s40_crash_read_last(uint8_t *out_buf, uint32_t max_len);
#endif

#ifndef S40_GATT_HAS_AUDIO_EQ_H
#define S40_PEQ_MAX_BANDS 64U
typedef enum {
    S40_ANC_OFF          = 0,
    S40_ANC_ON           = 1,
    S40_ANC_TRANSPARENCY = 2,
    S40_ANC_ADAPTIVE     = 3
} s40_anc_mode_t;

typedef enum {
    S40_ANC_DEPTH_MILD     = 1,
    S40_ANC_DEPTH_MODERATE = 2,
    S40_ANC_DEPTH_DEEP     = 3
} s40_anc_depth_t;

typedef enum {
    S40_BIQUAD_PEAKING    = 0,
    S40_BIQUAD_LOW_SHELF  = 1,
    S40_BIQUAD_HIGH_SHELF = 2,
    S40_BIQUAD_LPF        = 3,
    S40_BIQUAD_HPF        = 4,
    S40_BIQUAD_NOTCH      = 5,
    S40_BIQUAD_BANDPASS   = 6,
    S40_BIQUAD_ALLPASS    = 7
} s40_biquad_type_t;

typedef struct {
    uint8_t enabled;
    uint8_t type;
    float   freq_hz;
    float   q;
    float   gain_db;
} s40_peq_band_t;

extern int s40_anc_set_mode(s40_anc_mode_t mode, s40_anc_depth_t depth, bool wind_noise_cancel);
extern s40_anc_mode_t s40_anc_get_mode(void);
extern int s40_peq_set_preamp(float preamp_l_db, float preamp_r_db);
extern int s40_peq_set_band(uint8_t channel_mask, uint8_t band_idx, const s40_peq_band_t *band);
extern int s40_peq_commit(uint32_t sample_rate_hz);
extern int s40_peq_set_driver_comp_enabled(bool enabled);
#endif

#ifndef S40_GATT_HAS_IMU_H
typedef enum {
    S40_PWR_ACTIVE          = 0,
    S40_PWR_LIGHT_IDLE      = 1,
    S40_PWR_LAYFLAT_STANDBY = 2,
    S40_PWR_P11_DEEP_SLEEP  = 3
} s40_power_tier_t;

extern int s40_sleep_set_config(uint16_t idle_to_standby_sec,
                                uint16_t layflat_to_deep_sec,
                                uint8_t wom_threshold_mg,
                                uint8_t gestures_mask);
extern s40_power_tier_t s40_sleep_get_tier(void);
extern int s40_imu_get_detected_int_pin(void);
#endif

/* ==========================================================================
 * 1. Alignment-Safe Little-Endian Serialization & CRC-16/CCITT-FALSE
 * ========================================================================== */
static inline uint16_t s40_rd_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static inline uint32_t s40_rd_le32(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) |
           ((uint32_t)p[3] << 24U);
}

static inline float s40_rd_f32_le(const uint8_t *p)
{
    uint32_t bits = s40_rd_le32(p);
    float val = 0.0f;
    memcpy(&val, &bits, sizeof(val));
    return val;
}

static inline void s40_wr_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

static inline void s40_wr_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
    p[2] = (uint8_t)((v >> 16U) & 0xFFU);
    p[3] = (uint8_t)((v >> 24U) & 0xFFU);
}

uint16_t s40_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    if (data == NULL) {
        return crc;
    }
    for (size_t i = 0U; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8U);
        for (uint8_t b = 0U; b < 8U; b++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1U) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1U);
            }
        }
    }
    return crc;
}

int s40_gatt_build_frame(uint8_t seq, uint8_t opcode, const uint8_t *payload,
                         uint16_t payload_len, uint8_t *out_frame, uint16_t out_cap)
{
    if (out_frame == NULL || payload_len > S40_GATT_MAX_PAYLOAD) {
        return -EINVAL;
    }
    if (payload_len > 0U && payload == NULL) {
        return -EINVAL;
    }
    uint32_t total = (uint32_t)S40_GATT_HEADER_SIZE + (uint32_t)payload_len +
                     (uint32_t)S40_GATT_CRC_SIZE;
    if (total > (uint32_t)out_cap) {
        return -ENOSPC;
    }

    out_frame[0] = S40_GATT_MAGIC_0;
    out_frame[1] = S40_GATT_MAGIC_1;
    out_frame[2] = S40_GATT_PROTO_VERSION;
    out_frame[3] = seq;
    out_frame[4] = opcode;
    s40_wr_le16(&out_frame[5], payload_len);
    if (payload_len > 0U) {
        memcpy(&out_frame[S40_GATT_HEADER_SIZE], payload, payload_len);
    }

    uint16_t crc = s40_crc16_ccitt(out_frame, (size_t)S40_GATT_HEADER_SIZE + payload_len);
    s40_wr_le16(&out_frame[S40_GATT_HEADER_SIZE + payload_len], crc);
    return (int)total;
}

/* ==========================================================================
 * 2. ATT Attribute Handle Layout & JieLi Binary GATT Profile Table
 * ========================================================================== */
#define S40_ATT_HDL_GAP_DEVICE_NAME         0x0003U
#define S40_ATT_HDL_DIS_MANUFACTURER        0x0007U
#define S40_ATT_HDL_DIS_MODEL_NUMBER        0x0009U
#define S40_ATT_HDL_DIS_FW_REVISION         0x000BU
#define S40_ATT_HDL_BAS_BATTERY_LEVEL       0x000EU
#define S40_ATT_HDL_BAS_BATTERY_CCCD        0x000FU
#define S40_ATT_HDL_S40_CMD_RSP_VAL         0x0012U
#define S40_ATT_HDL_S40_CMD_RSP_CCCD        0x0013U
#define S40_ATT_HDL_S40_TELEM_VAL           0x0015U
#define S40_ATT_HDL_S40_TELEM_CCCD          0x0016U
#define S40_ATT_HDL_S40_OTA_DATA_VAL        0x0018U

static const uint8_t k_s40_att_profile_db[] = {
    /* 0x0001 PRIMARY_SERVICE 0x1800 (GAP) */
    0x0A, 0x00, 0x02, 0x00, 0x01, 0x00, 0x00, 0x28, 0x00, 0x18,
    /* 0x0002 CHARACTERISTIC 0x2A00 (Device Name: Read | Dynamic) */
    0x0D, 0x00, 0x02, 0x00, 0x02, 0x00, 0x03, 0x28, 0x02, 0x03, 0x00, 0x00, 0x2A,
    0x08, 0x00, 0x02, 0x01, 0x03, 0x00, 0x00, 0x2A,

    /* 0x0005 PRIMARY_SERVICE 0x180A (Device Information Service) */
    0x0A, 0x00, 0x02, 0x00, 0x05, 0x00, 0x00, 0x28, 0x0A, 0x18,
    /* 0x0006/0x0007 Manufacturer Name String (0x2A29: Read | Dynamic) */
    0x0D, 0x00, 0x02, 0x00, 0x06, 0x00, 0x03, 0x28, 0x02, 0x07, 0x00, 0x29, 0x2A,
    0x08, 0x00, 0x02, 0x01, 0x07, 0x00, 0x29, 0x2A,
    /* 0x0008/0x0009 Model Number String (0x2A24: Read | Dynamic) */
    0x0D, 0x00, 0x02, 0x00, 0x08, 0x00, 0x03, 0x28, 0x02, 0x09, 0x00, 0x24, 0x2A,
    0x08, 0x00, 0x02, 0x01, 0x09, 0x00, 0x24, 0x2A,
    /* 0x000A/0x000B Firmware Revision String (0x2A26: Read | Dynamic) */
    0x0D, 0x00, 0x02, 0x00, 0x0A, 0x00, 0x03, 0x28, 0x02, 0x0B, 0x00, 0x26, 0x2A,
    0x08, 0x00, 0x02, 0x01, 0x0B, 0x00, 0x26, 0x2A,

    /* 0x000C PRIMARY_SERVICE 0x180F (Battery Service - 1% Resolution) */
    0x0A, 0x00, 0x02, 0x00, 0x0C, 0x00, 0x00, 0x28, 0x0F, 0x18,
    /* 0x000D/0x000E Battery Level (0x2A19: Read | Notify | Dynamic) + 0x000F CCCD */
    0x0D, 0x00, 0x02, 0x00, 0x0D, 0x00, 0x03, 0x28, 0x12, 0x0E, 0x00, 0x19, 0x2A,
    0x08, 0x00, 0x12, 0x01, 0x0E, 0x00, 0x19, 0x2A,
    0x0A, 0x00, 0x0A, 0x01, 0x0F, 0x00, 0x02, 0x29, 0x00, 0x00,

    /* 0x0010 PRIMARY_SERVICE 4855594C-4F53-3430-0001-000000000000 (S40 Service) */
    0x18, 0x00, 0x02, 0x00, 0x10, 0x00, 0x00, 0x28, S40_UUID128_S40_LE(0x01, 0x00),

    /* 0x0011/0x0012 Cmd/Response ...0002 (Read | Write | WriteNoRsp | Notify | Dynamic) */
    0x1B, 0x00, 0x02, 0x00, 0x11, 0x00, 0x03, 0x28, 0x1E, 0x12, 0x00, S40_UUID128_S40_LE(0x02, 0x00),
    0x16, 0x00, 0x1E, 0x03, 0x12, 0x00, S40_UUID128_S40_LE(0x02, 0x00),
    0x0A, 0x00, 0x0A, 0x01, 0x13, 0x00, 0x02, 0x29, 0x00, 0x00,

    /* 0x0014/0x0015 Live Telemetry/Event ...0003 (Read | Notify | Dynamic) */
    0x1B, 0x00, 0x02, 0x00, 0x14, 0x00, 0x03, 0x28, 0x12, 0x15, 0x00, S40_UUID128_S40_LE(0x03, 0x00),
    0x16, 0x00, 0x12, 0x03, 0x15, 0x00, S40_UUID128_S40_LE(0x03, 0x00),
    0x0A, 0x00, 0x0A, 0x01, 0x16, 0x00, 0x02, 0x29, 0x00, 0x00,

    /* 0x0017/0x0018 Fast OTA Data ...0004 (WriteWithoutResponse | Dynamic) */
    0x1B, 0x00, 0x02, 0x00, 0x17, 0x00, 0x03, 0x28, 0x04, 0x18, 0x00, S40_UUID128_S40_LE(0x04, 0x00),
    0x16, 0x00, 0x04, 0x03, 0x18, 0x00, S40_UUID128_S40_LE(0x04, 0x00),

    /* End of ATT table */
    0x00, 0x00
};

/*
 * Secondary Custom BLE Advertisement Payload (Commit 397e4fa Android LEA Fix):
 * Intentionally OMITS AD Type 0x01 Flags (0x06 FLAGS_GENERAL_DISCOVERABLE_MODE)
 * so Android 14-16 pairs S40 as a unified Dual-Mode Classic + LE Audio headset
 * via the 0x184E/0x184F Extended Advertisement while discovering our 128-bit
 * Custom S40 GATT Service UUID seamlessly!
 */
static const uint8_t k_s40_custom_adv_data[] = {
    17U, 0x07U, S40_UUID128_S40_LE(0x01, 0x00) /* Complete 128-bit Service UUID */
};

static const uint8_t k_s40_custom_scan_rsp[] = {
    11U, 0x09U, 'H', 'a', 'y', 'l', 'o', 'u', ' ', 'S', '4', '0'
};

/* ==========================================================================
 * 3. Server Runtime State & Sliding-Window OTA Context
 * ========================================================================== */
typedef struct {
    bool     initialized;
    uint8_t  anc_depth_cached;
    bool     wind_cancel_cached;
    uint8_t  gestures_mask_cached;
    bool     driver_comp_enabled;

    /* Sliding-Window Fast GATT OTA Stream (...0004) */
    bool     ota_active;
    uint32_t ota_total_size;
    uint32_t ota_rx_offset;
    uint32_t ota_window_accum;

    /* Telemetry / Notification state */
    uint8_t  notify_seq;
    uint32_t notify_count;
    uint16_t last_notify_len;
    uint8_t  last_notify_buf[S40_GATT_MAX_FRAME_SIZE];
    uint16_t last_cmd_rsp_len;
    uint8_t  last_cmd_rsp_buf[S40_GATT_MAX_FRAME_SIZE];
} s40_gatt_srv_ctx_t;

static s40_gatt_srv_ctx_t g_gatt = {
    .initialized          = false,
    .anc_depth_cached     = 3U, /* S40_ANC_DEPTH_DEEP default */
    .wind_cancel_cached   = false,
    .gestures_mask_cached = 0x07U, /* Nod | Shake | Double-Tap */
    .driver_comp_enabled  = true,
    .ota_active           = false,
    .ota_total_size       = 0U,
    .ota_rx_offset        = 0U,
    .ota_window_accum     = 0U,
    .notify_seq           = 0U,
    .notify_count         = 0U,
    .last_notify_len      = 0U,
    .last_cmd_rsp_len     = 0U
};

/* ==========================================================================
 * 4. Target JL7083F6 (br50) app_ble Hooks (MTU 517 + DLE 251B + LE 2M PHY)
 * ========================================================================== */
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)

#define S40_ATT_CTRL_BLOCK_SIZE     188U
#define S40_ATT_SEND_CBUF_SIZE      (512U * 4U) /* 2 KB multi-ATT TX ring */
#define S40_ATT_RAM_BUFSIZE         (S40_ATT_CTRL_BLOCK_SIZE + S40_BLE_DEFAULT_ATT_MTU + S40_ATT_SEND_CBUF_SIZE)

static uint8_t s_att_ram_buffer[S40_ATT_RAM_BUFSIZE] __attribute__((aligned(4)));
static void   *s_s40_ble_hdl = NULL;

extern void le_device_db_init(void);
extern uint16_t ble_vendor_set_default_att_mtu(uint16_t mtu_size);
extern void ble_op_multi_att_send_init(uint8_t *buf, uint32_t buf_size, uint16_t mtu);
extern int  app_ble_sm_init(int io_type, uint8_t auth_req, uint8_t min_key_size, uint8_t security_en);
extern void le_audio_sm_setup_init(int io_type, uint8_t auth_req, uint8_t min_key_size, uint8_t security_en);
extern int  app_ble_init(void);
extern void *app_ble_hdl_alloc(void);
extern int  app_ble_profile_set(void *hdl, const uint8_t *db);
extern int  app_ble_no_profile_flag_set(void *hdl, uint8_t flag);
extern int  app_ble_set_adv_param(void *hdl, uint32_t adv_interval, uint8_t adv_type, uint8_t adv_channel);
extern int  app_ble_adv_data_set(void *hdl, uint8_t *data, uint8_t length);
extern int  app_ble_rsp_data_set(void *hdl, uint8_t *data, uint8_t length);
extern int  app_ble_adv_enable(void *hdl, uint8_t en);
extern int  app_ble_att_read_callback_register(void *hdl,
                uint16_t (*cb)(void *, uint16_t, uint16_t, uint16_t, uint8_t *, uint16_t));
extern int  app_ble_att_write_callback_register(void *hdl,
                int (*cb)(void *, uint16_t, uint16_t, uint16_t, uint16_t, uint8_t *, uint16_t));
extern int  app_ble_hci_event_callback_register(void *hdl,
                void (*cb)(void *, uint8_t, uint16_t, uint8_t *, uint16_t));
extern int  app_ble_att_send_data(void *hdl, uint16_t att_handle, uint8_t *data,
                                  uint16_t len, int att_op_type);
extern void att_server_set_exchange_mtu(uint16_t con_handle);
extern int  ble_user_cmd_prepare(int cmd, int argc, ...);
extern void battery_service_server_set_battery_value(uint8_t battery_level);

#define S40_BLE_CMD_SET_DATA_LENGTH     0x09
#define S40_BLE_CMD_SET_PHY             0x0E
#define S40_BLE_CMD_SET_RXMAXBUF        0x15
#define S40_CONN_SET_2M_PHY             0x02U
#define S40_HCI_SUBEVT_LE_CONN_CMPL     0x01U
#define S40_HCI_SUBEVT_LE_EXT_CONN_CMPL 0x0AU
#define S40_HCI_EVENT_LE_META           0x3EU
#define S40_ATT_OP_AUTO_READ_CCC        0

static uint16_t s40_ble_att_read_cb(void *hdl, uint16_t con_handle, uint16_t att_handle,
                                    uint16_t offset, uint8_t *buffer, uint16_t buffer_size)
{
    (void)hdl;
    (void)con_handle;

    const void *src = NULL;
    uint16_t    len = 0U;
    uint8_t     bat_pct = 0U;

    switch (att_handle) {
    case S40_ATT_HDL_GAP_DEVICE_NAME:
        src = "Haylou S40 Custom";
        len = 17U;
        break;
    case S40_ATT_HDL_DIS_MANUFACTURER:
        src = "Haylou / OpenS40";
        len = 16U;
        break;
    case S40_ATT_HDL_DIS_MODEL_NUMBER:
        src = "S40-JL7083F6";
        len = 12U;
        break;
    case S40_ATT_HDL_DIS_FW_REVISION:
        src = "1.0.0-open";
        len = 10U;
        break;
    case S40_ATT_HDL_BAS_BATTERY_LEVEL:
        bat_pct = s40_battery_get_percent_1pct(NULL, NULL);
        src = &bat_pct;
        len = 1U;
        break;
    case S40_ATT_HDL_S40_CMD_RSP_VAL:
        src = g_gatt.last_cmd_rsp_buf;
        len = g_gatt.last_cmd_rsp_len;
        break;
    case S40_ATT_HDL_S40_TELEM_VAL:
        src = g_gatt.last_notify_buf;
        len = g_gatt.last_notify_len;
        break;
    default:
        return 0U;
    }

    if (buffer == NULL) {
        return len;
    }
    if (offset >= len) {
        return 0U;
    }
    uint16_t copy_len = (uint16_t)(len - offset);
    if (copy_len > buffer_size) {
        copy_len = buffer_size;
    }
    memcpy(buffer, (const uint8_t *)src + offset, copy_len);
    return copy_len;
}

static int s40_ble_att_write_cb(void *hdl, uint16_t con_handle, uint16_t att_handle,
                                uint16_t transaction_mode, uint16_t offset,
                                uint8_t *buffer, uint16_t buffer_size)
{
    (void)con_handle;
    (void)transaction_mode;
    (void)offset;

    if (att_handle == S40_ATT_HDL_S40_OTA_DATA_VAL) {
        (void)s40_gatt_handle_ota_stream(buffer, buffer_size);
        return 0;
    }
    if (att_handle == S40_ATT_HDL_S40_CMD_RSP_VAL) {
        uint16_t rsp_len = sizeof(g_gatt.last_cmd_rsp_buf);
        (void)s40_gatt_handle_packet(buffer, buffer_size,
                                     g_gatt.last_cmd_rsp_buf, &rsp_len);
        g_gatt.last_cmd_rsp_len = rsp_len;
        if (rsp_len > 0U && hdl != NULL) {
            (void)app_ble_att_send_data(hdl, S40_ATT_HDL_S40_CMD_RSP_VAL,
                                        g_gatt.last_cmd_rsp_buf, rsp_len,
                                        S40_ATT_OP_AUTO_READ_CCC);
        }
        return 0;
    }
    return 0;
}

static void s40_ble_hci_event_cb(void *hdl, uint8_t packet_type, uint16_t channel,
                                 uint8_t *packet, uint16_t size)
{
    (void)hdl;
    (void)channel;
    if (packet_type != 0x04U || packet == NULL || size < 6U) {
        return;
    }
    if (packet[0] == S40_HCI_EVENT_LE_META) {
        uint8_t sub = packet[2];
        if ((sub == S40_HCI_SUBEVT_LE_CONN_CMPL || sub == S40_HCI_SUBEVT_LE_EXT_CONN_CMPL) &&
            packet[3] == 0x00U) {
            uint16_t con_hdl = s40_rd_le16(&packet[4]);
            /* High-speed link upgrade: MTU 517 + DLE 251B/2120us + LE 2M PHY */
            att_server_set_exchange_mtu(con_hdl);
            (void)ble_user_cmd_prepare(S40_BLE_CMD_SET_RXMAXBUF, 2, (int)con_hdl, 255);
            (void)ble_user_cmd_prepare(S40_BLE_CMD_SET_DATA_LENGTH, 3,
                                       (int)con_hdl, (int)S40_BLE_DLE_TX_OCTETS,
                                       (int)S40_BLE_DLE_TX_TIME_US);
            (void)ble_user_cmd_prepare(S40_BLE_CMD_SET_PHY, 5, (int)con_hdl,
                                       0, (int)S40_CONN_SET_2M_PHY,
                                       (int)S40_CONN_SET_2M_PHY, 0);
        }
    }
}
#endif /* CONFIG_CPU_BR50 && !S40_HOST_TEST */

/* ==========================================================================
 * 5. Server Initialization & Outbound Notifications
 * ========================================================================== */

int s40_gatt_server_init(void)
{
    uint8_t  saved_depth = g_gatt.anc_depth_cached;
    bool     saved_wind  = g_gatt.wind_cancel_cached;
    memset(&g_gatt, 0, sizeof(g_gatt));
    g_gatt.anc_depth_cached     = (saved_depth >= 1U && saved_depth <= 3U) ? saved_depth : 3U;
    g_gatt.wind_cancel_cached   = saved_wind;
    g_gatt.gestures_mask_cached = 0x07U;
    g_gatt.driver_comp_enabled  = true;

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    (void)ble_vendor_set_default_att_mtu((uint16_t)S40_BLE_DEFAULT_ATT_MTU);
    le_device_db_init();

    /* SM_AUTHREQ_BONDING (0x01) | SM_AUTHREQ_MITM (0x04) | SM_AUTHREQ_SC (0x08) | CT2 (0x20) */
    const uint8_t auth_req = 0x01U | 0x08U | 0x20U;
    (void)app_ble_sm_init(3 /* IO_CAPABILITY_NO_INPUT_NO_OUTPUT */, auth_req, 7U, 0U);
    le_audio_sm_setup_init(3, auth_req, 7U, 0U);
    (void)app_ble_init();
    ble_op_multi_att_send_init(s_att_ram_buffer, sizeof(s_att_ram_buffer),
                               (uint16_t)S40_BLE_DEFAULT_ATT_MTU);

    s_s40_ble_hdl = app_ble_hdl_alloc();
    if (s_s40_ble_hdl == NULL) {
        return -ENOMEM;
    }
    (void)app_ble_profile_set(s_s40_ble_hdl, k_s40_att_profile_db);
    (void)app_ble_no_profile_flag_set(s_s40_ble_hdl, 1U); /* Share ACL with LE Audio */
    (void)app_ble_att_read_callback_register(s_s40_ble_hdl, s40_ble_att_read_cb);
    (void)app_ble_att_write_callback_register(s_s40_ble_hdl, s40_ble_att_write_cb);
    (void)app_ble_hci_event_callback_register(s_s40_ble_hdl, s40_ble_hci_event_cb);

    /* Secondary GATT advertising (160 * 0.625ms = 100ms, 0x06 flag omitted per 397e4fa) */
    (void)app_ble_set_adv_param(s_s40_ble_hdl, 160U, 0U /* ADV_IND */, 0x07U);
    (void)app_ble_adv_data_set(s_s40_ble_hdl, (uint8_t *)(uintptr_t)k_s40_custom_adv_data,
                               (uint8_t)sizeof(k_s40_custom_adv_data));
    (void)app_ble_rsp_data_set(s_s40_ble_hdl, (uint8_t *)(uintptr_t)k_s40_custom_scan_rsp,
                               (uint8_t)sizeof(k_s40_custom_scan_rsp));
    (void)app_ble_adv_enable(s_s40_ble_hdl, 1U);
#else
    /* Keep profile/adv tables referenced in host builds so -Wall -Wextra -Werror sees usage */
    (void)k_s40_att_profile_db[0];
    (void)k_s40_custom_adv_data[0];
    (void)k_s40_custom_scan_rsp[0];
#endif

    g_gatt.initialized = true;
    return 0;
}

void s40_gatt_notify_battery_1pct(uint8_t pct)
{
    uint8_t clamped = (pct > 100U) ? 100U : pct;
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    battery_service_server_set_battery_value(clamped);
    if (s_s40_ble_hdl != NULL) {
        (void)app_ble_att_send_data(s_s40_ble_hdl, S40_ATT_HDL_BAS_BATTERY_LEVEL,
                                    &clamped, 1U, S40_ATT_OP_AUTO_READ_CCC);
    }
#else
    (void)clamped;
#endif
}

void s40_gatt_notify_gesture_or_state(uint8_t event_id, const uint8_t *payload, uint16_t len)
{
    if (len > (S40_GATT_MAX_PAYLOAD - 1U)) {
        return;
    }
    if (len > 0U && payload == NULL) {
        return;
    }

    uint8_t body[S40_GATT_MAX_PAYLOAD];
    body[0] = event_id;
    if (len > 0U) {
        memcpy(&body[1], payload, len);
    }

    uint8_t seq = ++g_gatt.notify_seq;
    int frame_len = s40_gatt_build_frame(seq, (uint8_t)S40_GATT_OP_EVT_NOTIFY,
                                         body, (uint16_t)(1U + len),
                                         g_gatt.last_notify_buf,
                                         (uint16_t)sizeof(g_gatt.last_notify_buf));
    if (frame_len > 0) {
        g_gatt.last_notify_len = (uint16_t)frame_len;
        g_gatt.notify_count++;
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
        if (s_s40_ble_hdl != NULL) {
            (void)app_ble_att_send_data(s_s40_ble_hdl, S40_ATT_HDL_S40_TELEM_VAL,
                                        g_gatt.last_notify_buf, g_gatt.last_notify_len,
                                        S40_ATT_OP_AUTO_READ_CCC);
        }
#endif
    }
}

uint16_t s40_gatt_get_last_notification(uint8_t *out_buf, uint16_t max_len, uint32_t *out_count)
{
    if (out_count != NULL) {
        *out_count = g_gatt.notify_count;
    }
    if (out_buf == NULL || max_len == 0U || g_gatt.last_notify_len == 0U) {
        return g_gatt.last_notify_len;
    }
    uint16_t n = (g_gatt.last_notify_len < max_len) ? g_gatt.last_notify_len : max_len;
    memcpy(out_buf, g_gatt.last_notify_buf, n);
    return n;
}

void s40_gatt_get_ota_progress(uint32_t *out_rx_offset, uint32_t *out_total_size, bool *out_active)
{
    if (out_rx_offset != NULL) {
        *out_rx_offset = g_gatt.ota_rx_offset;
    }
    if (out_total_size != NULL) {
        *out_total_size = g_gatt.ota_total_size;
    }
    if (out_active != NULL) {
        *out_active = g_gatt.ota_active;
    }
}

/* ==========================================================================
 * 6. High-Speed Write-Without-Response OTA Stream Handler (...0004)
 * ========================================================================== */

int s40_gatt_handle_ota_stream(const uint8_t *chunk, uint16_t len)
{
    if (chunk == NULL || len == 0U) {
        return -EINVAL;
    }
    if (!g_gatt.ota_active || g_gatt.ota_total_size == 0U) {
        return -EPERM;
    }
    if ((uint64_t)g_gatt.ota_rx_offset + (uint64_t)len > (uint64_t)g_gatt.ota_total_size) {
        return -EOVERFLOW;
    }

    int rc = s40_ota_write_chunk(g_gatt.ota_rx_offset, chunk, (uint32_t)len);
    if (rc != 0) {
        return rc;
    }

    g_gatt.ota_rx_offset    += (uint32_t)len;
    g_gatt.ota_window_accum += (uint32_t)len;

    /* Emit sliding-window flow-control ACK every 4 KB or upon reaching end-of-image */
    if (g_gatt.ota_window_accum >= S40_GATT_OTA_WINDOW_BYTES ||
        g_gatt.ota_rx_offset == g_gatt.ota_total_size) {
        g_gatt.ota_window_accum = 0U;
        uint8_t ack[6];
        s40_wr_le32(&ack[0], g_gatt.ota_rx_offset);
        ack[4] = (uint8_t)S40_GATT_STATUS_OK;
        ack[5] = (uint8_t)(((uint64_t)g_gatt.ota_rx_offset * 100ULL) /
                           (uint64_t)g_gatt.ota_total_size);
        s40_gatt_notify_gesture_or_state((uint8_t)S40_EVT_OTA_WINDOW_ACK, ack, sizeof(ack));
    }

    return 0;
}

/* ==========================================================================
 * 7. Binary Command Packet Dispatcher (Characteristic ...0002)
 * ========================================================================== */

static int s40_write_error_rsp(uint8_t seq, uint8_t req_op, s40_gatt_status_t st,
                               uint8_t *tx_out, uint16_t *tx_inout_len, int ret_errno)
{
    uint8_t status_byte = (uint8_t)st;
    uint16_t cap = *tx_inout_len;
    int flen = s40_gatt_build_frame(seq, (uint8_t)(req_op | S40_GATT_OP_RSP_FLAG),
                                    &status_byte, 1U, tx_out, cap);
    if (flen > 0) {
        *tx_inout_len = (uint16_t)flen;
    } else {
        *tx_inout_len = 0U;
    }
    return ret_errno;
}

static uint8_t s40_query_active_bank_num(void)
{
#ifdef S40_GATT_HAS_OTA_H
    uint32_t base = s40_ota_get_active_bank_base();
    return (base == 0x000FB000UL) ? 2U : 1U;
#else
    return 1U;
#endif
}

int s40_gatt_handle_packet(const uint8_t *rx, uint16_t rx_len,
                           uint8_t *tx_out, uint16_t *tx_inout_len)
{
    if (rx == NULL || tx_out == NULL || tx_inout_len == NULL) {
        return -EINVAL;
    }
    if (*tx_inout_len < (S40_GATT_OVERHEAD_SIZE + 1U)) {
        return -ENOSPC;
    }
    if (rx_len < S40_GATT_OVERHEAD_SIZE || rx_len > S40_GATT_MAX_FRAME_SIZE) {
        uint8_t seq = (rx_len >= 4U) ? rx[3] : 0U;
        uint8_t op  = (rx_len >= 5U) ? rx[4] : 0U;
        return s40_write_error_rsp(seq, op, S40_GATT_STATUS_ERR_BAD_LEN,
                                   tx_out, tx_inout_len, -EBADMSG);
    }

    uint8_t  seq    = rx[3];
    uint8_t  opcode = rx[4];
    uint16_t plen   = s40_rd_le16(&rx[5]);

    if (rx[0] != S40_GATT_MAGIC_0 || rx[1] != S40_GATT_MAGIC_1) {
        return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_BAD_MAGIC,
                                   tx_out, tx_inout_len, -EBADMSG);
    }
    if (rx[2] != S40_GATT_PROTO_VERSION) {
        return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_BAD_VERSION,
                                   tx_out, tx_inout_len, -EPROTONOSUPPORT);
    }
    if ((uint32_t)S40_GATT_HEADER_SIZE + (uint32_t)plen + (uint32_t)S40_GATT_CRC_SIZE !=
        (uint32_t)rx_len) {
        return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_BAD_LEN,
                                   tx_out, tx_inout_len, -EBADMSG);
    }

    uint16_t expected_crc = s40_crc16_ccitt(rx, (size_t)S40_GATT_HEADER_SIZE + plen);
    uint16_t packet_crc   = s40_rd_le16(&rx[S40_GATT_HEADER_SIZE + plen]);
    if (expected_crc != packet_crc) {
        return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_BAD_CRC,
                                   tx_out, tx_inout_len, -EBADMSG);
    }

    const uint8_t *p = &rx[S40_GATT_HEADER_SIZE];
    uint8_t  rsp_payload[S40_GATT_MAX_PAYLOAD];
    uint16_t rsp_len = 0U;
    rsp_payload[rsp_len++] = (uint8_t)S40_GATT_STATUS_OK;

    switch (opcode) {
    /* ----------------------------------------------------------------------
     * 0x01: GET_DEVICE_STATE
     * ---------------------------------------------------------------------- */
    case S40_OP_GET_DEVICE_STATE: {
        if (plen != 0U) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        uint16_t bat_mv = 0U;
        bool     charging = false;
        uint8_t  bat_pct = s40_battery_get_percent_1pct(&bat_mv, &charging);
        uint32_t bcast_id = 0U;
        s40_auracast_state_t aura_st = s40_auracast_get_state(&bcast_id);
        int      imu_pin = s40_imu_get_detected_int_pin();
        uint32_t sr_hz   = s40_bt_get_active_sample_rate_hz();

        rsp_payload[rsp_len++] = S40_FW_VER_MAJOR;
        rsp_payload[rsp_len++] = S40_FW_VER_MINOR;
        rsp_payload[rsp_len++] = S40_FW_VER_PATCH;
        rsp_payload[rsp_len++] = s40_query_active_bank_num();
        rsp_payload[rsp_len++] = bat_pct;
        s40_wr_le16(&rsp_payload[rsp_len], bat_mv);
        rsp_len += 2U;
        rsp_payload[rsp_len++] = charging ? 0x03U : 0x00U;
        rsp_payload[rsp_len++] = (uint8_t)s40_bt_get_audio_mode();
        rsp_payload[rsp_len++] = (uint8_t)s40_bt_get_active_codec();
        s40_wr_le32(&rsp_payload[rsp_len], sr_hz);
        rsp_len += 4U;
        rsp_payload[rsp_len++] = (uint8_t)s40_anc_get_mode();
        rsp_payload[rsp_len++] = g_gatt.anc_depth_cached;
        rsp_payload[rsp_len++] = g_gatt.wind_cancel_cached ? 1U : 0U;
        rsp_payload[rsp_len++] = (uint8_t)s40_sleep_get_tier();
        rsp_payload[rsp_len++] = (uint8_t)(0x01U |
                                           ((imu_pin >= 0) ? 0x02U : 0x00U) |
                                           ((g_gatt.gestures_mask_cached & 0x0FU) << 4U));
        rsp_payload[rsp_len++] = (uint8_t)aura_st;
        s40_wr_le32(&rsp_payload[rsp_len], bcast_id);
        rsp_len += 4U;
        break;
    }

    /* ----------------------------------------------------------------------
     * 0x02: SET_ANC_MODE [mode:u8, depth:u8, wind_cancel:u8]
     * ---------------------------------------------------------------------- */
    case S40_OP_SET_ANC_MODE: {
        if (plen != 3U || p[0] > 3U || p[1] < 1U || p[1] > 3U) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        bool wind = (p[2] != 0U);
        int rc = s40_anc_set_mode((s40_anc_mode_t)p[0], (s40_anc_depth_t)p[1], wind);
        if (rc != 0) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_HW_FAIL,
                                       tx_out, tx_inout_len, rc);
        }
        g_gatt.anc_depth_cached   = p[1];
        g_gatt.wind_cancel_cached = wind;
        rsp_payload[rsp_len++]    = p[0];
        rsp_payload[rsp_len++]    = p[1];
        rsp_payload[rsp_len++]    = wind ? 1U : 0U;
        break;
    }

    /* ----------------------------------------------------------------------
     * 0x03: SET_AUDIO_MODE [mode:u8] (Zero-Reboot Runtime Transition)
     * ---------------------------------------------------------------------- */
    case S40_OP_SET_AUDIO_MODE: {
        if (plen != 1U || p[0] > (uint8_t)S40_AUDIO_MODE_AURACAST_BIS) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        int rc = s40_bt_set_audio_mode((s40_bt_audio_mode_t)p[0]);
        if (rc != 0) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_STATE,
                                       tx_out, tx_inout_len, rc);
        }
        rsp_payload[rsp_len++] = (uint8_t)s40_bt_get_audio_mode();
        s40_wr_le32(&rsp_payload[rsp_len], s40_bt_get_active_sample_rate_hz());
        rsp_len += 4U;
        break;
    }

    /* ----------------------------------------------------------------------
     * 0x04: AURACAST_CONTROL [action:u8, ...]
     * ---------------------------------------------------------------------- */
    case S40_OP_AURACAST_CONTROL: {
        if (plen < 1U) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        uint8_t act = p[0];
        if (act == (uint8_t)S40_AURACAST_ACT_STOP) {
            (void)s40_auracast_stop_and_leave(false);
        } else if (act == (uint8_t)S40_AURACAST_ACT_SCAN_START) {
            int rc = s40_auracast_scan_control(true);
            if (rc != 0) {
                return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_STATE,
                                           tx_out, tx_inout_len, rc);
            }
        } else if (act == (uint8_t)S40_AURACAST_ACT_SCAN_STOP) {
            (void)s40_auracast_scan_control(false);
        } else if (act == (uint8_t)S40_AURACAST_ACT_JOIN) {
            /* [act:u8, broadcast_id:u32_le, encrypted:u8, (opt code:u8[16])] */
            if (plen != 6U && plen != 22U) {
                return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                           tx_out, tx_inout_len, -EINVAL);
            }
            uint32_t bid = s40_rd_le32(&p[1]);
            bool     enc = (p[5] != 0U);
            if (enc && plen < 22U) {
                return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                           tx_out, tx_inout_len, -EINVAL);
            }
            int rc = s40_auracast_join_broadcast(bid, enc ? &p[6] : NULL, enc);
            if (rc != 0) {
                return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                           tx_out, tx_inout_len, rc);
            }
        } else if (act == (uint8_t)S40_AURACAST_ACT_GET_SOURCES) {
            s40_auracast_source_entry_t list[8];
            uint8_t cnt = s40_auracast_get_discovered_sources(list, 8U);
            rsp_payload[rsp_len++] = cnt;
            for (uint8_t i = 0U; i < cnt; i++) {
                s40_wr_le32(&rsp_payload[rsp_len], list[i].broadcast_id);
                rsp_len += 4U;
                rsp_payload[rsp_len++] = (uint8_t)list[i].rssi_dbm;
                rsp_payload[rsp_len++] = list[i].encrypted;
                memcpy(&rsp_payload[rsp_len], list[i].broadcast_name, 26U);
                rsp_len += 26U;
            }
            break;
        } else {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        uint32_t cur_bid = 0U;
        rsp_payload[rsp_len++] = (uint8_t)s40_auracast_get_state(&cur_bid);
        s40_wr_le32(&rsp_payload[rsp_len], cur_bid);
        rsp_len += 4U;
        break;
    }

    /* ----------------------------------------------------------------------
     * 0x10: PEQ_SET_PREAMP [preamp_l_db:f32_le, preamp_r_db:f32_le]
     * ---------------------------------------------------------------------- */
    case S40_OP_PEQ_SET_PREAMP: {
        if (plen != 8U) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        float pre_l = s40_rd_f32_le(&p[0]);
        float pre_r = s40_rd_f32_le(&p[4]);
        if (!isfinite(pre_l) || !isfinite(pre_r) ||
            pre_l < -36.0f || pre_l > 18.0f || pre_r < -36.0f || pre_r > 18.0f) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        int rc = s40_peq_set_preamp(pre_l, pre_r);
        if (rc != 0) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, rc);
        }
        break;
    }

    /* ----------------------------------------------------------------------
     * 0x11: PEQ_SET_BANDS_BATCH
     *   [count:u8, count * (band_idx:u8, ch_mask:u8, enabled:u8, type:u8,
     *                       freq_hz:f32_le, q:f32_le, gain_db:f32_le)]
     * ---------------------------------------------------------------------- */
    case S40_OP_PEQ_SET_BANDS_BATCH: {
        if (plen < (1U + S40_GATT_PEQ_WIRE_BAND_BYTES)) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        uint8_t count = p[0];
        if (count == 0U || count > S40_GATT_PEQ_MAX_BATCH_PER_PACKET ||
            plen != (uint16_t)(1U + (uint16_t)count * S40_GATT_PEQ_WIRE_BAND_BYTES)) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }

        for (uint8_t i = 0U; i < count; i++) {
            const uint8_t *bp = &p[1U + (uint16_t)i * S40_GATT_PEQ_WIRE_BAND_BYTES];
            uint8_t band_idx  = bp[0];
            uint8_t ch_mask   = bp[1];
            uint8_t enabled   = bp[2];
            uint8_t filt_type = bp[3];
            float   freq_hz   = s40_rd_f32_le(&bp[4]);
            float   q_val     = s40_rd_f32_le(&bp[8]);
            float   gain_db   = s40_rd_f32_le(&bp[12]);

            if (band_idx >= S40_PEQ_MAX_BANDS || ch_mask < 1U || ch_mask > 3U ||
                filt_type > 7U || !isfinite(freq_hz) || !isfinite(q_val) ||
                !isfinite(gain_db) || freq_hz < 5.0f || freq_hz > 48000.0f ||
                q_val <= 0.02f || q_val > 40.0f || gain_db < -40.0f || gain_db > 40.0f) {
                return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                           tx_out, tx_inout_len, -EINVAL);
            }

            s40_peq_band_t band;
            band.enabled = (enabled != 0U) ? 1U : 0U;
            band.type    = filt_type;
            band.freq_hz = freq_hz;
            band.q       = q_val;
            band.gain_db = gain_db;

            int rc = s40_peq_set_band(ch_mask, band_idx, &band);
            if (rc != 0) {
                return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                           tx_out, tx_inout_len, rc);
            }
        }
        rsp_payload[rsp_len++] = count;
        break;
    }

    /* ----------------------------------------------------------------------
     * 0x12: PEQ_COMMIT [optional sample_rate_hz:u32_le]
     * ---------------------------------------------------------------------- */
    case S40_OP_PEQ_COMMIT: {
        if (plen != 0U && plen != 4U) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        uint32_t sr_hz = (plen == 4U) ? s40_rd_le32(&p[0]) : 0U;
        if (sr_hz == 0U) {
            sr_hz = s40_bt_get_active_sample_rate_hz();
        }
        int rc = s40_peq_commit(sr_hz);
        if (rc != 0) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, rc);
        }
        s40_wr_le32(&rsp_payload[rsp_len], sr_hz);
        rsp_len += 4U;
        break;
    }

    /* ----------------------------------------------------------------------
     * 0x13: PEQ_DRIVER_COMP_TOGGLE [enabled:u8]
     * ---------------------------------------------------------------------- */
    case S40_OP_PEQ_DRIVER_COMP_TOGGLE: {
        if (plen != 1U) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        bool en = (p[0] != 0U);
        int rc = s40_peq_set_driver_comp_enabled(en);
        if (rc != 0) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_HW_FAIL,
                                       tx_out, tx_inout_len, rc);
        }
        g_gatt.driver_comp_enabled = en;
        rsp_payload[rsp_len++]     = en ? 1U : 0U;
        break;
    }

    /* ----------------------------------------------------------------------
     * 0x20: SLEEP_AND_GESTURE_CFG
     *   [idle_to_standby_sec:u16_le, layflat_to_deep_sec:u16_le,
     *    wom_threshold_mg:u8, gestures_mask:u8]
     * ---------------------------------------------------------------------- */
    case S40_OP_SLEEP_AND_GESTURE_CFG: {
        if (plen != 6U) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        uint16_t idle_sec = s40_rd_le16(&p[0]);
        uint16_t deep_sec = s40_rd_le16(&p[2]);
        uint8_t  wom_mg   = p[4];
        uint8_t  g_mask   = p[5];
        int rc = s40_sleep_set_config(idle_sec, deep_sec, wom_mg, g_mask);
        if (rc != 0) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, rc);
        }
        g_gatt.gestures_mask_cached = g_mask;
        break;
    }

    /* ----------------------------------------------------------------------
     * 0x30: OTA_BEGIN
     *   [image_size:u32_le, expected_crc16:u16_le, flags:u8,
     *    sha256:u8[32], (optional ecdsa_sig:u8[64])]
     * ---------------------------------------------------------------------- */
    case S40_OP_OTA_BEGIN: {
        if (plen != 39U && plen != 103U) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        uint32_t img_size = s40_rd_le32(&p[0]);
        uint16_t exp_crc  = s40_rd_le16(&p[4]);
        bool     has_sig  = ((p[6] & 0x01U) != 0U) && (plen == 103U);
        const uint8_t *sha256    = &p[7];
        const uint8_t *ecdsa_sig = has_sig ? &p[39] : NULL;

        g_gatt.ota_active       = false;
        g_gatt.ota_rx_offset    = 0U;
        g_gatt.ota_window_accum = 0U;
        g_gatt.ota_total_size   = 0U;

        int rc = s40_ota_begin(img_size, (uint32_t)exp_crc, sha256, ecdsa_sig);
        if (rc != 0) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, rc);
        }

        g_gatt.ota_active     = true;
        g_gatt.ota_total_size = img_size;
        s40_wr_le16(&rsp_payload[rsp_len], (uint16_t)S40_GATT_OTA_WINDOW_BYTES);
        rsp_len += 2U;
        s40_wr_le16(&rsp_payload[rsp_len], (uint16_t)S40_GATT_OTA_MAX_CHUNK_BYTES);
        rsp_len += 2U;
        break;
    }

    /* ----------------------------------------------------------------------
     * 0x31: OTA_DATA [offset:u32_le, chunk...] (Framed fallback to ...0004)
     * ---------------------------------------------------------------------- */
    case S40_OP_OTA_DATA: {
        if (plen <= 4U || !g_gatt.ota_active) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_STATE,
                                       tx_out, tx_inout_len, -EPERM);
        }
        uint32_t off = s40_rd_le32(&p[0]);
        uint16_t chunk_len = (uint16_t)(plen - 4U);
        if (off != g_gatt.ota_rx_offset) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_STATE,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        int rc = s40_gatt_handle_ota_stream(&p[4], chunk_len);
        if (rc != 0) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_HW_FAIL,
                                       tx_out, tx_inout_len, rc);
        }
        s40_wr_le32(&rsp_payload[rsp_len], g_gatt.ota_rx_offset);
        rsp_len += 4U;
        break;
    }

    /* ----------------------------------------------------------------------
     * 0x32: OTA_FINALIZE (Verify CRC16 + SHA-256 + Write h1000 + Tentative)
     * ---------------------------------------------------------------------- */
    case S40_OP_OTA_FINALIZE: {
        if (plen != 0U) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        if (!g_gatt.ota_active || g_gatt.ota_rx_offset != g_gatt.ota_total_size) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_STATE,
                                       tx_out, tx_inout_len, -EPERM);
        }
        int rc = s40_ota_finalize_and_arm_tentative();
        g_gatt.ota_active = false;
        if (rc != 0) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_HW_FAIL,
                                       tx_out, tx_inout_len, rc);
        }
        s40_wr_le32(&rsp_payload[rsp_len], g_gatt.ota_rx_offset);
        rsp_len += 4U;
        break;
    }

    /* ----------------------------------------------------------------------
     * 0x33: OTA_ROLLBACK [magic_le32 == "RBK!"]
     * ---------------------------------------------------------------------- */
    case S40_OP_OTA_ROLLBACK: {
        if (plen != 4U || s40_rd_le32(&p[0]) != S40_OTA_ROLLBACK_MAGIC_LE) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        int rc = s40_ota_force_rollback();
        if (rc != 0) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_STATE,
                                       tx_out, tx_inout_len, rc);
        }
        break;
    }

    /* ----------------------------------------------------------------------
     * 0x34: REBOOT_MASKROM_DFU [magic_le32 == "DFU!"]
     * ---------------------------------------------------------------------- */
    case S40_OP_REBOOT_MASKROM_DFU: {
        if (plen != 4U || s40_rd_le32(&p[0]) != S40_MASKROM_DFU_MAGIC_LE) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        s40_reboot_to_maskrom_dfu();
        break;
    }

    /* ----------------------------------------------------------------------
     * 0x35: READ_CRASH_DUMP [optional offset:u16_le, max_bytes:u16_le]
     * ---------------------------------------------------------------------- */
    case S40_OP_READ_CRASH_DUMP: {
        if (plen != 0U && plen != 4U) {
            return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_INVALID_ARG,
                                       tx_out, tx_inout_len, -EINVAL);
        }
        uint16_t off = (plen == 4U) ? s40_rd_le16(&p[0]) : 0U;
        uint16_t req_max = (plen == 4U) ? s40_rd_le16(&p[2]) : 256U;
        if (req_max > (S40_GATT_MAX_PAYLOAD - 5U)) {
            req_max = (uint16_t)(S40_GATT_MAX_PAYLOAD - 5U);
        }

        uint8_t dump_buf[256];
        int total_read = s40_crash_read_last(dump_buf, sizeof(dump_buf));
        if (total_read < 0) {
            total_read = 0;
        }
        uint16_t total_u16 = (uint16_t)total_read;
        uint16_t slice_len = 0U;
        if (off < total_u16) {
            slice_len = (uint16_t)(total_u16 - off);
            if (slice_len > req_max) {
                slice_len = req_max;
            }
        }
        s40_wr_le16(&rsp_payload[rsp_len], total_u16);
        rsp_len += 2U;
        s40_wr_le16(&rsp_payload[rsp_len], slice_len);
        rsp_len += 2U;
        if (slice_len > 0U) {
            memcpy(&rsp_payload[rsp_len], &dump_buf[off], slice_len);
            rsp_len += slice_len;
        }
        break;
    }

    default:
        return s40_write_error_rsp(seq, opcode, S40_GATT_STATUS_ERR_UNKNOWN_OP,
                                   tx_out, tx_inout_len, -ENOTSUP);
    }

    int out_len = s40_gatt_build_frame(seq, (uint8_t)(opcode | S40_GATT_OP_RSP_FLAG),
                                       rsp_payload, rsp_len, tx_out, *tx_inout_len);
    if (out_len < 0) {
        *tx_inout_len = 0U;
        return out_len;
    }
    *tx_inout_len = (uint16_t)out_len;
    return 0;
}
