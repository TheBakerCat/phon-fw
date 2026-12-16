/*
 * Phon S40 Firmware — Table-Driven GATT Command Dispatcher
 *
 * Dispatches S40 GATT v1 opcodes (0x01..0x35 + 0x42/0x43 Audio Cue Config)
 * across Services (ANC, Audio/PEQ/Cues, BT/Auracast, Sleep/Gestures, OTA, Crash).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "gatt_ops_priv.h"
#include "phon/proto/smart_anc_wire.h"
#include "phon/services/anc_mgr.h"
#include "phon/services/audio_router.h"
#include "phon/services/battery.h"
#include "phon/services/bt_audio_mgr.h"
#include "phon/services/crash_store.h"
#include "phon/services/led_mgr.h"
#include "phon/services/ota_dualbank.h"
#include "phon/services/smart_anc.h"
#include "phon/services/smart_sleep.h"
#include "phon/board/descriptor.h"
#include "phon/dsp/peq_engine.h"
#include "phon/hal/bt_radio.h"
#include "phon/hal/flash_layout.h"
#include "phon/hal/types.h"

#include <string.h>

#ifndef PHON_BUILD_VER_MAJOR
#define PHON_BUILD_VER_MAJOR PHON_FW_VER_MAJOR
#endif
#ifndef PHON_BUILD_VER_MINOR
#define PHON_BUILD_VER_MINOR PHON_FW_VER_MINOR
#endif
#ifndef PHON_BUILD_VER_PATCH
#define PHON_BUILD_VER_PATCH PHON_FW_VER_PATCH
#endif
#ifndef PHON_BUILD_IS_RELEASE
#define PHON_BUILD_IS_RELEASE 0
#endif
#ifndef PHON_BUILD_IS_DIRTY
#define PHON_BUILD_IS_DIRTY 0
#endif
#ifndef PHON_BUILD_STR
#define PHON_BUILD_STR "dev"
#endif

extern void phon_smart_anc_pack_telem_wire(const phon_smart_anc_telem_t *t, uint8_t *out);

static phon_gatt_status_t op_get_state(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    (void)p;
    if (plen != 0u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    uint16_t bat_mv = 0u;
    uint8_t bat_pct = phon_battery_get_percent_1pct(&bat_mv, NULL);
    uint32_t bid = 0u;
    uint8_t aura_st = phon_bt_auracast_get_state(&bid);
    uint32_t sr = phon_bt_audio_get_sample_rate_hz();

    r[(*rl)++] = (uint8_t)PHON_BUILD_VER_MAJOR;
    r[(*rl)++] = (uint8_t)PHON_BUILD_VER_MINOR;
    r[(*rl)++] = (uint8_t)PHON_BUILD_VER_PATCH;
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const uint32_t bank2_off = (bd != NULL) ? bd->bank2_offset : PHON_FLASH_BANK2_BASE;
    r[(*rl)++] = (phon_ota_get_active_bank_base() == bank2_off) ? 2u : 1u;
    r[(*rl)++] = bat_pct;
    phon_wire_wr_le16(&r[*rl], bat_mv); *rl += 2u;
    uint8_t dev_flags = phon_battery_get_charging_flags();
    if (phon_crash_has_unread()) { dev_flags |= PHON_DEV_FLAG_UNREAD_CRASH; }
    if (phon_crash_is_silent_boot()) { dev_flags |= PHON_DEV_FLAG_SILENT_CRASH_BOOT; }
    r[(*rl)++] = dev_flags;
    r[(*rl)++] = phon_bt_audio_get_mode();
    r[(*rl)++] = phon_bt_audio_get_active_codec();
    phon_wire_wr_le32(&r[*rl], sr); *rl += 4u;
    r[(*rl)++] = (uint8_t)phon_anc_get_mode();
    r[(*rl)++] = (uint8_t)phon_anc_get_depth();
    r[(*rl)++] = phon_anc_get_wind_noise_cancel() ? 1u : 0u;
    r[(*rl)++] = (uint8_t)phon_smart_sleep_get_tier();
    r[(*rl)++] = phon_smart_sleep_get_imu_status_byte();
    r[(*rl)++] = aura_st;
    phon_wire_wr_le32(&r[*rl], bid); *rl += 4u;
    return PHON_GATT_STATUS_OK;
}

static phon_gatt_status_t op_set_anc(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    if (plen != 3u || p[0] > 3u || p[1] < 1u || p[1] > 3u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    phon_anc_mode_t prev_mode = phon_anc_get_mode();
    phon_anc_mode_t new_mode  = (phon_anc_mode_t)p[0];
    bool wind = (p[2] != 0u);
    if (phon_anc_set_mode(new_mode, (phon_anc_depth_t)p[1], wind) != 0) {
        return PHON_GATT_STATUS_ERR_HW_FAIL;
    }
    if (new_mode != prev_mode) {
        static const phon_cue_id_t k_anc_cues[4] = {
            PHON_CUE_ANC_OFF, PHON_CUE_ANC_ON, PHON_CUE_ANC_TRANSPARENCY, PHON_CUE_ANC_ADAPTIVE
        };
        (void)phon_cues_play(k_anc_cues[(uint8_t)new_mode], false);
    }
    phon_proto_kv_mark_anc_dirty();
    const uint8_t eff_wind = phon_anc_get_wind_noise_cancel() ? 1u : 0u;
    uint8_t anc_evt[3] = { p[0], p[1], eff_wind };
    phon_gatt_notify_event((uint8_t)PHON_EVT_ANC_MODE_CHANGED, anc_evt, sizeof(anc_evt));
    phon_smart_anc_telem_t telem;
    phon_smart_anc_get_telem(&telem);
    uint8_t telem_pl[PHON_SMART_ANC_TELEM_WIRE_BYTES];
    phon_smart_anc_pack_telem_wire(&telem, telem_pl);
    phon_gatt_notify_event((uint8_t)PHON_EVT_SMART_ANC_STATE, telem_pl, sizeof(telem_pl));
    r[(*rl)++] = p[0]; r[(*rl)++] = p[1]; r[(*rl)++] = wind ? 1u : 0u;
    return PHON_GATT_STATUS_OK;
}

static phon_gatt_status_t op_set_audio(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    if (plen != 1u || p[0] > (uint8_t)PHON_AUDIO_MODE_AURACAST_BIS) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    if (phon_bt_audio_set_mode(p[0]) != 0) { return PHON_GATT_STATUS_ERR_STATE; }
    phon_proto_kv_mark_bt_mode_dirty();
    r[(*rl)++] = phon_bt_audio_get_mode();
    phon_wire_wr_le32(&r[*rl], phon_bt_audio_get_sample_rate_hz()); *rl += 4u;
    return PHON_GATT_STATUS_OK;
}

static phon_gatt_status_t op_auracast(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    static phon_auracast_item_t s_list[8];
    if (plen < 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    uint8_t act = p[0];
    if (act == (uint8_t)PHON_AURACAST_ACT_STOP) {
        (void)phon_bt_auracast_stop(false);
    } else if (act == (uint8_t)PHON_AURACAST_ACT_SCAN_START) {
        if (phon_bt_auracast_scan_control(true) != 0) { return PHON_GATT_STATUS_ERR_STATE; }
    } else if (act == (uint8_t)PHON_AURACAST_ACT_SCAN_STOP) {
        (void)phon_bt_auracast_scan_control(false);
    } else if (act == (uint8_t)PHON_AURACAST_ACT_JOIN) {
        if (plen != 6u && plen != 22u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        bool enc = (p[5] != 0u);
        if ((enc && plen < 22u) ||
            phon_bt_auracast_join(phon_wire_rd_le32(&p[1]), enc ? &p[6] : NULL, enc) != 0) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
    } else if (act == (uint8_t)PHON_AURACAST_ACT_GET_SOURCES) {
        uint8_t cnt = phon_bt_auracast_get_sources(s_list, 8u);
        r[(*rl)++] = cnt;
        for (uint8_t i = 0u; i < cnt; i++) {
            phon_wire_wr_le32(&r[*rl], s_list[i].broadcast_id); *rl += 4u;
            r[(*rl)++] = (uint8_t)s_list[i].rssi_dbm;
            r[(*rl)++] = s_list[i].encrypted;
            memcpy(&r[*rl], s_list[i].broadcast_name, 26u); *rl += 26u;
        }
        return PHON_GATT_STATUS_OK;
    } else {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    uint32_t cur_bid = 0u;
    r[(*rl)++] = phon_bt_auracast_get_state(&cur_bid);
    phon_wire_wr_le32(&r[*rl], cur_bid); *rl += 4u;
    return PHON_GATT_STATUS_OK;
}

static phon_gatt_status_t op_set_cues(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    if (plen != PHON_CUE_CONFIG_WIRE_BYTES ||
        phon_cues_set_config(p[0] != 0u, p[1], phon_wire_rd_le32(&p[2])) != 0) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    phon_proto_kv_mark_cue_dirty();
    bool en = false; uint8_t vol = 0u; uint32_t mask = 0u;
    phon_cues_get_config(&en, &vol, &mask);
    r[(*rl)++] = en ? 1u : 0u; r[(*rl)++] = vol;
    phon_wire_wr_le32(&r[*rl], mask); *rl += 4u;
    return PHON_GATT_STATUS_OK;
}

static phon_gatt_status_t op_get_capabilities(const uint8_t *p, uint16_t plen,
                                             uint8_t *r, uint16_t *rl)
{
    (void)p;
    if (plen != 0u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const uint64_t feats = bd->bt_feature_flags;
    const uint8_t factory_bands = (uint8_t)phon_driver_curve_get_bands(NULL, PHON_DRIVER_COMP_BANDS);
    phon_wire_wr_le16(&r[*rl], bd->bt_model_id); *rl += 2u;
    r[(*rl)++] = PHON_HW_REV;
    r[(*rl)++] = PHON_MAX_PEQ_BANDS;
    r[(*rl)++] = factory_bands;
    r[(*rl)++] = PHON_ANC_DEPTH_LEVELS;
    r[(*rl)++] = (uint8_t)bd->bt_supported_codecs;
    r[(*rl)++] = 0u;
    phon_wire_wr_le32(&r[*rl], (uint32_t)feats); *rl += 4u;
    phon_wire_wr_le32(&r[*rl], (uint32_t)(feats >> 32)); *rl += 4u;
    return PHON_GATT_STATUS_OK;
}

static phon_gatt_status_t op_get_cues(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    (void)p;
    if (plen != 0u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    bool en = false; uint8_t vol = 0u; uint32_t mask = 0u;
    phon_cues_get_config(&en, &vol, &mask);
    r[(*rl)++] = en ? 1u : 0u; r[(*rl)++] = vol;
    phon_wire_wr_le32(&r[*rl], mask); *rl += 4u;
    return PHON_GATT_STATUS_OK;
}

static bool is_ascii_space(uint8_t c)
{
    return (c == ' ' || c == '\t' || c == '\r' || c == '\n');
}

static phon_gatt_status_t op_device_name(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    if (plen > 0u) {
        size_t start = 0u;
        size_t end = plen;
        while (start < end && is_ascii_space(p[start])) { ++start; }
        while (end > start && is_ascii_space(p[end - 1u])) { --end; }
        const size_t n = end - start;
        if (n == 0u || n > PHON_DEVICE_NAME_MAX_BYTES) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        char buf[PHON_DEVICE_NAME_MAX_BYTES + 1u];
        for (size_t i = 0u; i < n; ++i) {
            const uint8_t c = p[start + i];
            if (c < 0x20u || c == 0x7Fu) {
                return PHON_GATT_STATUS_ERR_INVALID_ARG;
            }
            buf[i] = (char)c;
        }
        buf[n] = '\0';
        if (phon_hal_bt_set_device_name(buf) != PHON_OK) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        phon_proto_kv_mark_device_name_dirty();
    }
    const char *active = phon_hal_bt_get_device_name();
    if (active == NULL || active[0] == '\0') {
        const phon_board_descriptor_t *bd = phon_board_descriptor();
        active = (bd != NULL && bd->bt_name_classic != NULL) ? bd->bt_name_classic : "";
    }
    size_t len = strlen(active);
    if (len > PHON_DEVICE_NAME_MAX_BYTES) { len = PHON_DEVICE_NAME_MAX_BYTES; }
    memcpy(&r[*rl], active, len);
    *rl = (uint16_t)(*rl + len);
    return PHON_GATT_STATUS_OK;
}

static phon_gatt_status_t op_get_build_info(const uint8_t *p, uint16_t plen,
                                            uint8_t *r, uint16_t *rl)
{
    (void)p;
    if (plen != 0u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }

    uint8_t active_bank = 1u;
    bool b1_valid = false;
    bool b2_valid = false;
    uint16_t b1_seq = 0u;
    uint16_t b2_seq = 0u;
    phon_ota_get_bank_status(&active_bank, &b1_valid, &b2_valid, &b1_seq, &b2_seq);

    uint8_t build_flags = 0u;
    if (PHON_BUILD_IS_RELEASE != 0) { build_flags |= PHON_BUILD_FLAG_RELEASE; }
    if (PHON_BUILD_IS_DIRTY != 0)   { build_flags |= PHON_BUILD_FLAG_DIRTY; }

    uint8_t bank_flags = 0u;
    if (b1_valid) { bank_flags |= PHON_BANK_FLAG_BANK1_VALID; }
    if (b2_valid) { bank_flags |= PHON_BANK_FLAG_BANK2_VALID; }

    const char *ver_str = PHON_BUILD_STR;
    size_t ver_len = (ver_str != NULL) ? strlen(ver_str) : 0u;
    if (ver_len > PHON_BUILD_STR_MAX_BYTES) { ver_len = PHON_BUILD_STR_MAX_BYTES; }

    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const char *model_str = (bd != NULL && bd->model_name != NULL) ? bd->model_name : "";
    size_t model_len = strlen(model_str);
    if (model_len > PHON_MODEL_NAME_MAX_BYTES) { model_len = PHON_MODEL_NAME_MAX_BYTES; }

    r[(*rl)++] = (uint8_t)PHON_BUILD_VER_MAJOR;
    r[(*rl)++] = (uint8_t)PHON_BUILD_VER_MINOR;
    r[(*rl)++] = (uint8_t)PHON_BUILD_VER_PATCH;
    r[(*rl)++] = build_flags;
    r[(*rl)++] = active_bank;
    r[(*rl)++] = bank_flags;
    phon_wire_wr_le16(&r[*rl], b1_seq); *rl += 2u;
    phon_wire_wr_le16(&r[*rl], b2_seq); *rl += 2u;
    r[(*rl)++] = (uint8_t)ver_len;
    if (ver_len > 0u) {
        memcpy(&r[*rl], ver_str, ver_len);
        *rl = (uint16_t)(*rl + ver_len);
    }
    r[(*rl)++] = (uint8_t)model_len;
    if (model_len > 0u) {
        memcpy(&r[*rl], model_str, model_len);
        *rl = (uint16_t)(*rl + model_len);
    }
    return PHON_GATT_STATUS_OK;
}

static phon_gatt_status_t op_pnp_id_cfg(const uint8_t *p, uint16_t plen,
                                        uint8_t *r, uint16_t *rl)
{
    if (plen == PHON_PNP_CFG_WIRE_BYTES) {
        if (p[0] > 1u) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        phon_bt_pnp_cfg_t cfg;
        cfg.enabled          = (p[0] != 0u);
        cfg.vendor_id_source = p[1];
        cfg.vendor_id        = phon_wire_rd_le16(&p[2]);
        cfg.product_id       = phon_wire_rd_le16(&p[4]);
        cfg.version          = phon_wire_rd_le16(&p[6]);
        if (phon_hal_bt_set_pnp_id(&cfg) != PHON_OK) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        phon_proto_kv_mark_pnp_dirty();
    } else if (plen != 0u) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }

    phon_bt_pnp_cfg_t cur;
    phon_hal_bt_get_pnp_id(&cur);
    r[(*rl)++] = cur.enabled ? 1u : 0u;
    r[(*rl)++] = cur.vendor_id_source;
    phon_wire_wr_le16(&r[*rl], cur.vendor_id);  *rl += 2u;
    phon_wire_wr_le16(&r[*rl], cur.product_id); *rl += 2u;
    phon_wire_wr_le16(&r[*rl], cur.version);    *rl += 2u;
    return PHON_GATT_STATUS_OK;
}

static const struct { uint8_t op; phon_op_fn_t fn; } k_ops[] = {
    { PHON_OP_GET_DEVICE_STATE,       op_get_state        },
    { PHON_OP_SET_ANC_MODE,           op_set_anc          },
    { PHON_OP_SET_AUDIO_MODE,         op_set_audio        },
    { PHON_OP_AURACAST_CONTROL,       op_auracast         },
    { PHON_OP_GET_CAPABILITIES,       op_get_capabilities },
    { PHON_OP_DEVICE_NAME,            op_device_name      },
    { PHON_OP_GET_BUILD_INFO,         op_get_build_info   },
    { PHON_OP_PNP_ID_CFG,             op_pnp_id_cfg       },
    { PHON_OP_PEQ_SET_PREAMP,         phon_op_peq_preamp           },
    { PHON_OP_PEQ_SET_BANDS_BATCH,    phon_op_peq_batch            },
    { PHON_OP_PEQ_COMMIT,             phon_op_peq_commit           },
    { PHON_OP_PEQ_DRIVER_COMP_TOGGLE, phon_op_peq_comp             },
    { PHON_OP_PEQ_STUDIO_CMD,         phon_op_peq_studio_cmd       },
    { PHON_OP_PSYCHO_CFG,             phon_op_psycho_cfg           },
    { PHON_OP_CONVOLVER_CMD,          phon_op_convolver_cmd        },
    { PHON_OP_SLEEP_AND_GESTURE_CFG,  phon_op_sleep_and_periph_cfg },
    { PHON_OP_SMART_ANC_SET_CFG,      phon_op_smart_anc_set_cfg   },
    { PHON_OP_SMART_ANC_GET_CFG,      phon_op_smart_anc_get_cfg   },
    { PHON_OP_SMART_ANC_GET_TELEM,    phon_op_smart_anc_get_telem },
    { PHON_OP_FIT_CALIB_CMD,          phon_op_fit_calib_cmd       },
    { PHON_OP_MULTIPOINT_CMD,         phon_op_multipoint_cmd      },
    { PHON_OP_PAIRING_PROTO_CMD,      phon_op_pairing_proto_cmd   },
    { PHON_OP_FIND_MY_CMD,            phon_op_find_my_cmd         },
    { PHON_OP_OTA_BEGIN,              phon_op_ota_begin   },
    { PHON_OP_OTA_DATA,               phon_op_ota_data    },
    { PHON_OP_OTA_FINALIZE,           phon_op_ota_finalize},
    { PHON_OP_OTA_ROLLBACK,           phon_op_rollback    },
    { PHON_OP_REBOOT_MASKROM_DFU,     phon_op_dfu         },
    { PHON_OP_READ_CRASH_DUMP,        phon_op_crash_dump  },
    { PHON_OP_HW1_DIAG_PROBE,         phon_op_hw1_probe   },
    { PHON_OP_SWITCH_BANK,            phon_op_switch_bank },
    { PHON_OP_READ_DEVICE_LOGS,       phon_op_read_device_logs },
    { PHON_OP_SET_CUE_CONFIG,         op_set_cues        },
    { PHON_OP_GET_CUE_CONFIG,         op_get_cues        }
};

static bool gatt_op_allowed_while_ota_busy(const phon_gatt_parsed_frame_t *req)
{
    const uint8_t op = req->opcode;
    const uint8_t sub = (req->payload_len >= 1u) ? req->payload[0] : 0xFFu;
    switch (op) {
    case PHON_OP_GET_DEVICE_STATE:
    case PHON_OP_GET_CAPABILITIES:
    case PHON_OP_GET_BUILD_INFO:
    case PHON_OP_SMART_ANC_GET_CFG:
    case PHON_OP_SMART_ANC_GET_TELEM:
    case PHON_OP_OTA_BEGIN:
    case PHON_OP_OTA_DATA:
    case PHON_OP_OTA_FINALIZE:
    case PHON_OP_OTA_ROLLBACK:
    case PHON_OP_REBOOT_MASKROM_DFU:
    case PHON_OP_READ_CRASH_DUMP:
    case PHON_OP_HW1_DIAG_PROBE:
    case PHON_OP_READ_DEVICE_LOGS:
    case PHON_OP_GET_CUE_CONFIG:
        return true;
    case PHON_OP_DEVICE_NAME:
    case PHON_OP_PNP_ID_CFG:
        return req->payload_len == 0u;
    case PHON_OP_AURACAST_CONTROL:
        return sub == (uint8_t)PHON_AURACAST_ACT_GET_SOURCES;
    case PHON_OP_PEQ_STUDIO_CMD:
        return (sub == PHON_PEQ_STUDIO_ACT_GET_STATE) || (sub == PHON_PEQ_STUDIO_ACT_GET_BANDS);
    case PHON_OP_PSYCHO_CFG:
    case PHON_OP_CONVOLVER_CMD:
    case PHON_OP_FIT_CALIB_CMD:
        return sub == 0x00u;
    case PHON_OP_SLEEP_AND_GESTURE_CFG:
        return (req->payload_len == 1u) && (sub == 0x00u);
    case PHON_OP_MULTIPOINT_CMD:
        return sub == PHON_MP_ACT_GET_STATE;
    case PHON_OP_PAIRING_PROTO_CMD:
        return sub == PHON_PAIR_ACT_GET_CFG;
    case PHON_OP_FIND_MY_CMD:
        return sub == PHON_FINDMY_ACT_GET_STATE;
    default:
        return false;
    }
}

int phon_gatt_handle_packet(const uint8_t *rx, uint16_t rx_len,
                           uint8_t *tx_out, uint16_t *tx_inout_len)
{
    static uint8_t s_rsp_payload[PHON_GATT_MAX_PAYLOAD];
    if (rx == NULL || tx_out == NULL || tx_inout_len == NULL ||
        *tx_inout_len < (PHON_GATT_OVERHEAD_SIZE + 1u)) {
        return PHON_ERR_ARG;
    }

    phon_gatt_parsed_frame_t req;
    phon_gatt_status_t st = phon_gatt_parse_frame(rx, rx_len, &req);
    uint8_t seq = (rx_len >= 4u) ? rx[3] : 0u;
    uint8_t op  = (rx_len >= 5u) ? rx[4] : 0u;

    uint16_t rsp_len = 1u;
    if (st == PHON_GATT_STATUS_OK) {
        if (phon_gatt_ota_is_busy() && !gatt_op_allowed_while_ota_busy(&req)) {
            st = PHON_GATT_STATUS_ERR_STATE;
        } else {
            st = PHON_GATT_STATUS_ERR_UNKNOWN_OP;
            for (size_t i = 0u; i < (sizeof(k_ops) / sizeof(k_ops[0])); i++) {
                if (k_ops[i].op == req.opcode) {
                    st = k_ops[i].fn(req.payload, req.payload_len, s_rsp_payload, &rsp_len);
                    break;
                }
            }
        }
        if (st != PHON_GATT_STATUS_OK) { rsp_len = 1u; }
    }
    s_rsp_payload[0] = (uint8_t)st;

    int flen = phon_gatt_build_frame(seq, (uint8_t)(op | PHON_RSP_FLAG),
                                    s_rsp_payload, rsp_len, tx_out, *tx_inout_len);
    *tx_inout_len = (flen > 0) ? (uint16_t)flen : 0u;
    return (st == PHON_GATT_STATUS_OK && flen > 0) ? PHON_OK : PHON_ERR_ARG;
}
