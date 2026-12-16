/*
 * Portable Clean-Room C11 LE Audio GATT Server State Machine
 *
 * Implements PACS, ASCS, CSIS, VCS, BASS, CAS, TMAS, MICS, BAS, DIS, GAP, GATT.
 * Zero JieLi SDK headers, zero dynamic heap allocation, stack <= 512 B/fn.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/util/le_audio_profile.h"
#include "phon/util/bits.h"

#include <string.h>

/* =========================================================================
 * Notification Priority Bits (Bit 0 = Highest Priority)
 * ========================================================================= */

enum {
    LEA_NTF_ASCS_CP = 0,
    LEA_NTF_ASCS_SINK1,
    LEA_NTF_ASCS_SINK2,
    LEA_NTF_ASCS_SRC,
    LEA_NTF_VCS_STATE,
    LEA_NTF_VCS_FLAGS,
    LEA_NTF_MICS_MUTE,
    LEA_NTF_BASS_RECV,
    LEA_NTF_CSIS_LOCK,
    LEA_NTF_CSIS_SIZE,
    LEA_NTF_CSIS_SIRK,
    LEA_NTF_PACS_SINK_PAC,
    LEA_NTF_PACS_SINK_LOC,
    LEA_NTF_PACS_SRC_PAC,
    LEA_NTF_PACS_SRC_LOC,
    LEA_NTF_PACS_AVAIL_CTX,
    LEA_NTF_PACS_SUP_CTX,
    LEA_NTF_BAS_LVL,
    LEA_NTF_COUNT
};

typedef struct {
    uint16_t val_hdl;
    uint16_t ccc_hdl;
    uint8_t  ntf_bit;
} lea_ccc_desc_t;

static const lea_ccc_desc_t k_ccc_table[PHON_LEA_NUM_CCCS] = {
    { PHON_LEA_HDL_ASCS_CP,           PHON_LEA_HDL_ASCS_CP_CCC,           LEA_NTF_ASCS_CP },
    { PHON_LEA_HDL_ASCS_SINK_ASE1,    PHON_LEA_HDL_ASCS_SINK_ASE1_CCC,    LEA_NTF_ASCS_SINK1 },
    { PHON_LEA_HDL_ASCS_SINK_ASE2,    PHON_LEA_HDL_ASCS_SINK_ASE2_CCC,    LEA_NTF_ASCS_SINK2 },
    { PHON_LEA_HDL_ASCS_SRC_ASE,      PHON_LEA_HDL_ASCS_SRC_ASE_CCC,      LEA_NTF_ASCS_SRC },
    { PHON_LEA_HDL_VCS_VOL_STATE,     PHON_LEA_HDL_VCS_VOL_STATE_CCC,     LEA_NTF_VCS_STATE },
    { PHON_LEA_HDL_VCS_VOL_FLAGS,     PHON_LEA_HDL_VCS_VOL_FLAGS_CCC,     LEA_NTF_VCS_FLAGS },
    { PHON_LEA_HDL_MICS_MUTE,         PHON_LEA_HDL_MICS_MUTE_CCC,         LEA_NTF_MICS_MUTE },
    { PHON_LEA_HDL_BASS_RECV_STATE,   PHON_LEA_HDL_BASS_RECV_STATE_CCC,   LEA_NTF_BASS_RECV },
    { PHON_LEA_HDL_CSIS_LOCK,         PHON_LEA_HDL_CSIS_LOCK_CCC,         LEA_NTF_CSIS_LOCK },
    { PHON_LEA_HDL_CSIS_SET_SIZE,     PHON_LEA_HDL_CSIS_SET_SIZE_CCC,     LEA_NTF_CSIS_SIZE },
    { PHON_LEA_HDL_CSIS_SIRK,         PHON_LEA_HDL_CSIS_SIRK_CCC,         LEA_NTF_CSIS_SIRK },
    { PHON_LEA_HDL_PACS_SINK_PAC,     PHON_LEA_HDL_PACS_SINK_PAC_CCC,     LEA_NTF_PACS_SINK_PAC },
    { PHON_LEA_HDL_PACS_SINK_LOC,     PHON_LEA_HDL_PACS_SINK_LOC_CCC,     LEA_NTF_PACS_SINK_LOC },
    { PHON_LEA_HDL_PACS_SRC_PAC,      PHON_LEA_HDL_PACS_SRC_PAC_CCC,      LEA_NTF_PACS_SRC_PAC },
    { PHON_LEA_HDL_PACS_SRC_LOC,      PHON_LEA_HDL_PACS_SRC_LOC_CCC,      LEA_NTF_PACS_SRC_LOC },
    { PHON_LEA_HDL_PACS_AVAIL_CTX,    PHON_LEA_HDL_PACS_AVAIL_CTX_CCC,    LEA_NTF_PACS_AVAIL_CTX },
    { PHON_LEA_HDL_PACS_SUP_CTX,      PHON_LEA_HDL_PACS_SUP_CTX_CCC,      LEA_NTF_PACS_SUP_CTX },
    { PHON_LEA_HDL_BAS_BATTERY_LEVEL, PHON_LEA_HDL_BAS_BATTERY_LEVEL_CCC, LEA_NTF_BAS_LVL },
};

/* =========================================================================
 * Internal Helpers
 * ========================================================================= */

static void lea_le24_write(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
}

static uint32_t lea_le24_read(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
}

static uint32_t lea_sr_from_code(uint8_t code)
{
    static const uint32_t k_sr_hz[] = {
        0u, 8000u, 11025u, 16000u, 22050u, 24000u, 32000u,
        44100u, 48000u, 88200u, 96000u, 176400u, 192000u, 384000u
    };
    if (code >= PHON_ARRAY_SIZE(k_sr_hz)) {
        return 0u;
    }
    return k_sr_hz[code];
}

static phon_lea_conn_t *lea_find_conn(phon_lea_server_t *srv, uint16_t con_hdl)
{
    if (srv == NULL || con_hdl == 0u) {
        return NULL;
    }
    for (size_t i = 0u; i < PHON_LEA_MAX_CONNS; ++i) {
        if (srv->conns[i].active && srv->conns[i].con_hdl == con_hdl) {
            return &srv->conns[i];
        }
    }
    return NULL;
}

static const phon_lea_conn_t *lea_find_conn_const(const phon_lea_server_t *srv,
                                                  uint16_t con_hdl)
{
    if (srv == NULL || con_hdl == 0u) {
        return NULL;
    }
    for (size_t i = 0u; i < PHON_LEA_MAX_CONNS; ++i) {
        if (srv->conns[i].active && srv->conns[i].con_hdl == con_hdl) {
            return &srv->conns[i];
        }
    }
    return NULL;
}

static int lea_find_ccc_by_hdl(uint16_t ccc_hdl)
{
    for (size_t i = 0u; i < PHON_LEA_NUM_CCCS; ++i) {
        if (k_ccc_table[i].ccc_hdl == ccc_hdl) {
            return (int)i;
        }
    }
    return -1;
}

static void lea_schedule_notify(phon_lea_server_t *srv, phon_lea_conn_t *conn, uint8_t bit)
{
    if (srv == NULL || conn == NULL || !conn->active || bit >= LEA_NTF_COUNT) {
        return;
    }
    /* k_ccc_table is indexed identically to LEA_NTF_* */
    if ((conn->ccc[bit] & 0x0001u) == 0u) {
        return;
    }
    const uint32_t prev = conn->pending_notify_mask;
    conn->pending_notify_mask |= (1u << bit);
    if (prev == 0u && conn->pending_notify_mask != 0u && srv->cbs.request_notify != NULL) {
        srv->cbs.request_notify(srv->user, conn->con_hdl);
    }
}

static void lea_notify_target_or_all(phon_lea_server_t *srv, uint16_t con_hdl, uint8_t bit)
{
    if (srv == NULL) {
        return;
    }
    if (con_hdl != 0u) {
        phon_lea_conn_t *conn = lea_find_conn(srv, con_hdl);
        if (conn != NULL) {
            lea_schedule_notify(srv, conn, bit);
        }
        return;
    }
    for (size_t i = 0u; i < PHON_LEA_MAX_CONNS; ++i) {
        if (srv->conns[i].active) {
            lea_schedule_notify(srv, &srv->conns[i], bit);
        }
    }
}

static void lea_reset_ase(phon_lea_ase_t *ase, uint8_t ase_id, bool is_source)
{
    memset(ase, 0, sizeof(*ase));
    ase->ase_id = ase_id;
    ase->is_source = is_source;
    ase->state = PHON_LEA_ASE_STATE_IDLE;
    ase->cig_id = 0xFFu;
    ase->cis_id = 0xFFu;
}

static phon_lea_ase_t *lea_find_ase_mut(phon_lea_conn_t *conn, uint8_t ase_id)
{
    if (conn == NULL || ase_id == 0u) {
        return NULL;
    }
    for (size_t i = 0u; i < PHON_LEA_NUM_ASES; ++i) {
        if (conn->ases[i].ase_id == ase_id) {
            return &conn->ases[i];
        }
    }
    return NULL;
}

static uint8_t lea_ase_notify_bit(uint8_t ase_id)
{
    if (ase_id == 1u) { return LEA_NTF_ASCS_SINK1; }
    if (ase_id == 2u) { return LEA_NTF_ASCS_SINK2; }
    return LEA_NTF_ASCS_SRC;
}

static uint16_t lea_find_active_cis(const phon_lea_conn_t *conn,
                                    uint8_t cig_id, uint8_t cis_id)
{
    if (conn == NULL || cig_id == 0xFFu || cis_id == 0xFFu) {
        return 0u;
    }
    for (size_t i = 0u; i < PHON_LEA_MAX_CIS_PER_CONN; ++i) {
        if (conn->active_cis[i].used &&
            conn->active_cis[i].cig_id == cig_id &&
            conn->active_cis[i].cis_id == cis_id) {
            return conn->active_cis[i].cis_hdl;
        }
    }
    return 0u;
}

/* =========================================================================
 * Characteristic Serialization
 * ========================================================================= */

static uint16_t lea_serialize_pac(bool is_source, uint8_t *out, uint16_t cap)
{
    const uint8_t pac[31] = {
        0x01u,                                     /* Number of PAC records */
        0x06u, 0x00u, 0x00u, 0x00u, 0x00u,         /* Codec ID: LC3 */
        0x13u,                                     /* Codec Specific Capabilities Len (19) */
        0x03u, 0x01u, 0xBFu, 0x00u,                /* Freqs: 0x00BF (8..48 kHz) */
        0x02u, 0x02u, 0x03u,                       /* Frame durations: 7.5 | 10 ms */
        0x02u, 0x03u, is_source ? 0x01u : 0x03u,   /* Channel counts: 1ch src / 1|2ch sink */
        0x05u, 0x04u, 0x1Au, 0x00u, 0x9Bu, 0x00u,  /* Octets: 26..155 */
        0x02u, 0x05u, is_source ? 0x01u : 0x02u,   /* Max frames/SDU: 1 src / 2 sink */
        0x04u,                                     /* Metadata Len (4) */
        0x03u, 0x01u, 0x07u, 0x00u                 /* Preferred Audio Contexts: 0x0007 */
    };
    if (cap < sizeof(pac)) {
        return 0u;
    }
    memcpy(out, pac, sizeof(pac));
    return (uint16_t)sizeof(pac);
}

static uint16_t lea_serialize_ase(const phon_lea_ase_t *ase, uint8_t *out, uint16_t cap)
{
    if (ase == NULL || cap < 2u) {
        return 0u;
    }
    out[0] = ase->ase_id;
    out[1] = ase->state;

    if (ase->state == PHON_LEA_ASE_STATE_IDLE ||
        ase->state == PHON_LEA_ASE_STATE_RELEASING) {
        return 2u;
    }

    if (ase->state == PHON_LEA_ASE_STATE_CODEC_CFG) {
        uint16_t need = (uint16_t)(25u + ase->codec_cfg_len);
        if (cap < need) {
            return 0u;
        }
        /* Match BT-SIG BAP Table 5.2 High Reliability media (RTN=5, 75/100 ms) vs
         * low-latency conversational voice (16/8 kHz: RTN=2, 10 ms). */
        const bool is_voice = (ase->sample_rate_hz == 16000u ||
                               ase->sample_rate_hz == 8000u ||
                               ase->target_latency == 0x01u);
        const uint8_t  pref_rtn = is_voice ? 2u : 5u;
        const uint16_t pref_lat = is_voice ? 10u : ((ase->frame_dms == 75u) ? 75u : 100u);
        const uint32_t pd_min   = is_voice ? 0u : 10000u;
        const uint32_t pd_max   = 40000u;
        const uint32_t pref_pd_min = is_voice ? 5300u : 10000u;
        const uint32_t pref_pd_max = is_voice ? 5300u : 40000u;
        out[2] = 0x00u;                              /* Framing: unframed supported */
        out[3] = 0x02u;                              /* Preferred PHY: 2M */
        out[4] = pref_rtn;                           /* Preferred RTN */
        phon_le16_write(&out[5], pref_lat);          /* Preferred Max Transport Latency */
        lea_le24_write(&out[7], pd_min);             /* Pres Delay Min */
        lea_le24_write(&out[10], pd_max);            /* Pres Delay Max */
        lea_le24_write(&out[13], pref_pd_min);       /* Pref Pres Delay Min */
        lea_le24_write(&out[16], pref_pd_max);       /* Pref Pres Delay Max */
        memcpy(&out[19], ase->codec_id, 5u);
        out[24] = ase->codec_cfg_len;
        if (ase->codec_cfg_len > 0u) {
            memcpy(&out[25], ase->codec_cfg, ase->codec_cfg_len);
        }
        return (uint16_t)(25u + ase->codec_cfg_len);
    }

    if (ase->state == PHON_LEA_ASE_STATE_QOS_CFG) {
        if (cap < 17u) {
            return 0u;
        }
        out[2] = ase->cig_id;
        out[3] = ase->cis_id;
        lea_le24_write(&out[4], ase->sdu_interval_us);
        out[7] = ase->framing;
        out[8] = ase->phy;
        phon_le16_write(&out[9], ase->max_sdu);
        out[11] = ase->rtn;
        phon_le16_write(&out[12], ase->max_latency_ms);
        lea_le24_write(&out[14], ase->pres_delay_us);
        return 17u;
    }

    /* ENABLING, STREAMING, DISABLING */
    uint16_t need = (uint16_t)(5u + ase->metadata_len);
    if (cap < need) {
        return 0u;
    }
    out[2] = ase->cig_id;
    out[3] = ase->cis_id;
    out[4] = ase->metadata_len;
    if (ase->metadata_len > 0u) {
        memcpy(&out[5], ase->metadata, ase->metadata_len);
    }
    return need;
}

static uint16_t lea_serialize_bass_recv_state(const phon_lea_bass_state_t *b,
                                              uint8_t *out, uint16_t cap)
{
    if (b == NULL || !b->active) {
        return 0u;
    }
    uint16_t need = (uint16_t)(20u + b->metadata_len);
    if (cap < need) {
        return 0u;
    }
    uint16_t pos = 0u;
    out[pos++] = b->source_id;
    out[pos++] = b->addr_type;
    memcpy(&out[pos], b->addr, 6u);
    pos = (uint16_t)(pos + 6u);
    out[pos++] = b->adv_sid;
    lea_le24_write(&out[pos], b->broadcast_id);
    pos = (uint16_t)(pos + 3u);
    out[pos++] = b->pa_sync_state;
    out[pos++] = b->big_enc;
    out[pos++] = 1u; /* Num_Subgroups */
    phon_le32_write(&out[pos], b->bis_sync_state);
    pos = (uint16_t)(pos + 4u);
    out[pos++] = b->metadata_len;
    if (b->metadata_len > 0u) {
        memcpy(&out[pos], b->metadata, b->metadata_len);
        pos = (uint16_t)(pos + b->metadata_len);
    }
    return pos;
}

static uint16_t lea_serialize_sirk(const phon_lea_server_t *srv, uint16_t con_hdl,
                                   uint8_t *out, uint16_t cap)
{
    uint8_t ltk_msb[16];
    uint8_t enc_msb[16];
    const uint8_t *src_msb = srv->sirk_msb;

    if (cap < 17u) {
        return 0u;
    }
    if (srv->sirk_encrypted) {
        if (srv->cbs.get_ltk == NULL || !srv->cbs.get_ltk(srv->user, con_hdl, ltk_msb)) {
            return 0u;
        }
        phon_lea_csis_sef(ltk_msb, srv->sirk_msb, enc_msb);
        src_msb = enc_msb;
        out[0] = 0x00u; /* Encrypted SIRK */
    } else {
        out[0] = 0x01u; /* Plaintext SIRK */
    }
    for (size_t i = 0u; i < 16u; ++i) {
        out[1u + i] = src_msb[15u - i];
    }
    return 17u;
}

static uint16_t lea_serialize_str(const char *str, uint8_t len, uint8_t *out, uint16_t cap)
{
    if (cap < len) {
        return 0u;
    }
    if (len > 0u) {
        memcpy(out, str, len);
    }
    return len;
}

static uint16_t lea_serialize_cstr(const char *str, uint8_t *out, uint16_t cap)
{
    size_t len = strlen(str);
    if (cap < len) {
        return 0u;
    }
    memcpy(out, str, len);
    return (uint16_t)len;
}

static uint16_t lea_serialize_attr(const phon_lea_server_t *srv,
                                   const phon_lea_conn_t *conn,
                                   uint16_t con_hdl,
                                   uint16_t att_hdl,
                                   uint8_t *out, uint16_t cap)
{
    int ccc_idx = lea_find_ccc_by_hdl(att_hdl);
    if (ccc_idx >= 0) {
        if (conn == NULL || cap < 2u) {
            return 0u;
        }
        phon_le16_write(out, conn->ccc[ccc_idx]);
        return 2u;
    }

    switch (att_hdl) {
    /* GATT */
    case PHON_LEA_HDL_GATT_SERVER_SUP_FEAT:
        if (cap < 1u) { return 0u; }
        out[0] = 0x00u;
        return 1u;
    case PHON_LEA_HDL_GATT_CLIENT_SUP_FEAT:
        if (cap < 1u) { return 0u; }
        out[0] = (conn != NULL) ? conn->client_sup_feat : 0x00u;
        return 1u;

    /* GAP */
    case PHON_LEA_HDL_GAP_DEV_NAME:
        return lea_serialize_str(srv->device_name, srv->device_name_len, out, cap);
    case PHON_LEA_HDL_GAP_APPEARANCE:
        if (cap < 2u) { return 0u; }
        phon_le16_write(out, PHON_LEA_APPEARANCE_EARBUD);
        return 2u;
    case PHON_LEA_HDL_GAP_CENTRAL_ADDR_RES:
        if (cap < 1u) { return 0u; }
        out[0] = 0x01u;
        return 1u;

    /* DIS */
    case PHON_LEA_HDL_DIS_SYSTEM_ID: {
        static const uint8_t k_sys_id[8] = {0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x01u};
        if (cap < sizeof(k_sys_id)) { return 0u; }
        memcpy(out, k_sys_id, sizeof(k_sys_id));
        return (uint16_t)sizeof(k_sys_id);
    }
    case PHON_LEA_HDL_DIS_MODEL_NUM:
        return lea_serialize_cstr("Phon", out, cap);
    case PHON_LEA_HDL_DIS_SERIAL_NUM:
        return lea_serialize_cstr("PHON-0001", out, cap);
    case PHON_LEA_HDL_DIS_FW_REV:
    case PHON_LEA_HDL_DIS_SW_REV:
        return lea_serialize_str(srv->fw_rev, srv->fw_rev_len, out, cap);
    case PHON_LEA_HDL_DIS_HW_REV:
        return lea_serialize_cstr("Phon-HW", out, cap);
    case PHON_LEA_HDL_DIS_MFR_NAME:
        return lea_serialize_cstr("Phon", out, cap);
    case PHON_LEA_HDL_DIS_REG_CERT:
        if (cap < 1u) { return 0u; }
        out[0] = 0x00u;
        return 1u;
    case PHON_LEA_HDL_DIS_PNP_ID: {
        static const uint8_t k_pnp[7] = {0x01u, 0xE0u, 0x00u, 0x40u, 0x00u, 0x01u, 0x00u};
        const uint8_t *src = srv->pnp_override ? srv->pnp_id : k_pnp;
        if (cap < 7u) { return 0u; }
        memcpy(out, src, 7u);
        return 7u;
    }

    /* PACS */
    case PHON_LEA_HDL_PACS_SINK_PAC:
        return lea_serialize_pac(false, out, cap);
    case PHON_LEA_HDL_PACS_SRC_PAC:
        return lea_serialize_pac(true, out, cap);
    case PHON_LEA_HDL_PACS_SINK_LOC:
        if (cap < 4u) { return 0u; }
        phon_le32_write(out, srv->sink_loc);
        return 4u;
    case PHON_LEA_HDL_PACS_SRC_LOC:
        if (cap < 4u) { return 0u; }
        phon_le32_write(out, srv->src_loc);
        return 4u;
    case PHON_LEA_HDL_PACS_AVAIL_CTX:
        if (cap < 4u) { return 0u; }
        phon_le16_write(&out[0], srv->avail_sink_ctx);
        phon_le16_write(&out[2], srv->avail_src_ctx);
        return 4u;
    case PHON_LEA_HDL_PACS_SUP_CTX:
        if (cap < 4u) { return 0u; }
        phon_le16_write(&out[0], srv->sup_sink_ctx);
        phon_le16_write(&out[2], srv->sup_src_ctx);
        return 4u;

    /* ASCS */
    case PHON_LEA_HDL_ASCS_SINK_ASE1:
        return (conn != NULL) ? lea_serialize_ase(&conn->ases[0], out, cap) : 0u;
    case PHON_LEA_HDL_ASCS_SINK_ASE2:
        return (conn != NULL) ? lea_serialize_ase(&conn->ases[1], out, cap) : 0u;
    case PHON_LEA_HDL_ASCS_SRC_ASE:
        return (conn != NULL) ? lea_serialize_ase(&conn->ases[2], out, cap) : 0u;
    case PHON_LEA_HDL_ASCS_CP:
        if (conn == NULL || cap < conn->ascs_cp_rsp_len) { return 0u; }
        if (conn->ascs_cp_rsp_len > 0u) {
            memcpy(out, conn->ascs_cp_rsp, conn->ascs_cp_rsp_len);
        }
        return conn->ascs_cp_rsp_len;

    /* CSIS */
    case PHON_LEA_HDL_CSIS_SIRK:
        return lea_serialize_sirk(srv, con_hdl, out, cap);
    case PHON_LEA_HDL_CSIS_SET_SIZE:
        if (cap < 1u) { return 0u; }
        out[0] = srv->csis_size;
        return 1u;
    case PHON_LEA_HDL_CSIS_LOCK:
        if (cap < 1u) { return 0u; }
        out[0] = srv->csis_lock;
        return 1u;
    case PHON_LEA_HDL_CSIS_RANK:
        if (cap < 1u) { return 0u; }
        out[0] = srv->csis_rank;
        return 1u;

    /* VCS */
    case PHON_LEA_HDL_VCS_VOL_STATE:
        if (cap < 3u) { return 0u; }
        out[0] = srv->vcs_vol;
        out[1] = srv->vcs_mute;
        out[2] = srv->vcs_change_cnt;
        return 3u;
    case PHON_LEA_HDL_VCS_VOL_FLAGS:
        if (cap < 1u) { return 0u; }
        out[0] = srv->vcs_flags;
        return 1u;

    /* BASS */
    case PHON_LEA_HDL_BASS_RECV_STATE:
        return lea_serialize_bass_recv_state(&srv->bass, out, cap);

    /* TMAS */
    case PHON_LEA_HDL_TMAS_ROLE:
        if (cap < 2u) { return 0u; }
        phon_le16_write(out, PHON_LEA_TMAP_ROLE_DEFAULT);
        return 2u;

    /* MICS */
    case PHON_LEA_HDL_MICS_MUTE:
        if (cap < 1u) { return 0u; }
        out[0] = srv->mics_mute;
        return 1u;

    /* BAS */
    case PHON_LEA_HDL_BAS_BATTERY_LEVEL:
        if (cap < 1u) { return 0u; }
        out[0] = srv->battery_pct;
        return 1u;

    default:
        return 0u;
    }
}

/* =========================================================================
 * ASCS Control Point Write Handler
 * ========================================================================= */

static bool lea_parse_ascs_codec_cfg(const uint8_t *cfg, uint8_t len,
                                     uint32_t *sr_hz, uint8_t *dms,
                                     uint32_t *loc, uint16_t *octets,
                                     uint8_t *blocks)
{
    uint8_t pos = 0u;
    while (pos < len) {
        uint8_t item_len = cfg[pos];
        if (item_len == 0u || (uint16_t)pos + 1u + item_len > len) {
            return false;
        }
        uint8_t type = cfg[pos + 1u];
        const uint8_t *val = &cfg[pos + 2u];
        uint8_t vlen = (uint8_t)(item_len - 1u);

        if (type == 0x01u && vlen == 1u) {
            *sr_hz = lea_sr_from_code(val[0]);
        } else if (type == 0x02u && vlen == 1u) {
            *dms = (val[0] == 0u) ? 75u : (val[0] == 1u ? 100u : 0u);
        } else if (type == 0x03u && vlen == 4u) {
            *loc = phon_le32_read(val);
        } else if (type == 0x04u && vlen == 2u) {
            *octets = phon_le16_read(val);
        } else if (type == 0x05u && vlen == 1u) {
            *blocks = val[0];
        }
        pos = (uint8_t)(pos + 1u + item_len);
    }
    return true;
}

static bool lea_validate_ascs_cp_frame(uint8_t opcode, uint8_t num_ases,
                                       const uint8_t *buf, uint16_t len)
{
    uint16_t pos = 2u;
    for (uint8_t i = 0u; i < num_ases; ++i) {
        if (pos >= len) {
            return false;
        }
        if (opcode == PHON_LEA_ASCS_EVT_CODEC_CFG) {
            if ((uint16_t)(pos + 9u) > len) { return false; }
            uint8_t cfg_len = buf[pos + 8u];
            pos = (uint16_t)(pos + 9u);
            if ((uint16_t)(pos + cfg_len) > len) { return false; }
            pos = (uint16_t)(pos + cfg_len);
        } else if (opcode == PHON_LEA_ASCS_EVT_QOS_CFG) {
            if ((uint16_t)(pos + 16u) > len) { return false; }
            pos = (uint16_t)(pos + 16u);
        } else if (opcode == PHON_LEA_ASCS_EVT_ENABLE ||
                   opcode == PHON_LEA_ASCS_EVT_UPDATE_META) {
            if ((uint16_t)(pos + 2u) > len) { return false; }
            uint8_t meta_len = buf[pos + 1u];
            pos = (uint16_t)(pos + 2u);
            if ((uint16_t)(pos + meta_len) > len) { return false; }
            pos = (uint16_t)(pos + meta_len);
        } else {
            /* START_READY, DISABLE, STOP_READY, RELEASE */
            pos = (uint16_t)(pos + 1u);
        }
    }
    return (pos == len);
}

static void lea_apply_ascs_entry(phon_lea_server_t *srv, phon_lea_conn_t *conn,
                                 uint8_t opcode, const uint8_t *entry,
                                 uint16_t *pos_inout,
                                 uint8_t *out_rsp, uint8_t *out_reason)
{
    uint16_t pos = *pos_inout;
    uint8_t ase_id = entry[pos];
    phon_lea_ase_t *ase = lea_find_ase_mut(conn, ase_id);
    uint8_t rsp = PHON_LEA_ASCS_RSP_SUCCESS;
    uint8_t reason = 0x00u;
    const uint8_t *evt_meta = NULL;
    uint8_t evt_meta_len = 0u;

    if (opcode == PHON_LEA_ASCS_EVT_CODEC_CFG) {
        uint8_t target_lat = entry[pos + 1u];
        uint8_t target_phy = entry[pos + 2u];
        const uint8_t *codec_id = &entry[pos + 3u];
        uint8_t cfg_len = entry[pos + 8u];
        const uint8_t *cfg = &entry[pos + 9u];
        *pos_inout = (uint16_t)(pos + 9u + cfg_len);

        if (ase == NULL) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_ASE_ID;
        } else if (ase->state != PHON_LEA_ASE_STATE_IDLE &&
                   ase->state != PHON_LEA_ASE_STATE_CODEC_CFG &&
                   ase->state != PHON_LEA_ASE_STATE_QOS_CFG) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_STATE;
        } else if (cfg_len > PHON_LEA_MAX_CODEC_CFG_LEN) {
            rsp = PHON_LEA_ASCS_RSP_REJECTED_CFG;
            reason = 0x02u;
        } else {
            uint32_t sr = 0u, loc = ase->is_source ? srv->src_loc : srv->sink_loc;
            uint8_t dms = 0u, blocks = 1u;
            uint16_t octets = 0u;
            if (!lea_parse_ascs_codec_cfg(cfg, cfg_len, &sr, &dms, &loc, &octets, &blocks)) {
                rsp = PHON_LEA_ASCS_RSP_INVALID_CFG;
                reason = 0x02u;
            } else {
                ase->state = PHON_LEA_ASE_STATE_CODEC_CFG;
                ase->target_latency = target_lat;
                ase->target_phy = target_phy;
                memcpy(ase->codec_id, codec_id, 5u);
                ase->codec_cfg_len = cfg_len;
                if (cfg_len > 0u) {
                    memcpy(ase->codec_cfg, cfg, cfg_len);
                }
                ase->sample_rate_hz = sr;
                ase->frame_dms = dms;
                ase->audio_loc = loc;
                ase->octets_per_frame = octets;
                ase->blocks_per_sdu = blocks;
                ase->cig_id = 0xFFu;
                ase->cis_id = 0xFFu;
                ase->cis_hdl = 0u;
            }
        }
    } else if (opcode == PHON_LEA_ASCS_EVT_QOS_CFG) {
        uint8_t cig_id = entry[pos + 1u];
        uint8_t cis_id = entry[pos + 2u];
        uint32_t sdu_int = lea_le24_read(&entry[pos + 3u]);
        uint8_t framing = entry[pos + 6u];
        uint8_t phy = entry[pos + 7u];
        uint16_t max_sdu = phon_le16_read(&entry[pos + 8u]);
        uint8_t rtn = entry[pos + 10u];
        uint16_t max_lat = phon_le16_read(&entry[pos + 11u]);
        uint32_t pres_delay = lea_le24_read(&entry[pos + 13u]);
        *pos_inout = (uint16_t)(pos + 16u);

        if (ase == NULL) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_ASE_ID;
        } else if (ase->state != PHON_LEA_ASE_STATE_CODEC_CFG &&
                   ase->state != PHON_LEA_ASE_STATE_QOS_CFG) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_STATE;
        } else {
            ase->state = PHON_LEA_ASE_STATE_QOS_CFG;
            ase->cig_id = cig_id;
            ase->cis_id = cis_id;
            ase->sdu_interval_us = sdu_int;
            ase->framing = framing;
            ase->phy = phy;
            ase->max_sdu = max_sdu;
            ase->rtn = rtn;
            ase->max_latency_ms = max_lat;
            ase->pres_delay_us = pres_delay;
        }
    } else if (opcode == PHON_LEA_ASCS_EVT_ENABLE) {
        uint8_t meta_len = entry[pos + 1u];
        const uint8_t *meta = &entry[pos + 2u];
        *pos_inout = (uint16_t)(pos + 2u + meta_len);

        if (ase == NULL) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_ASE_ID;
        } else if (ase->state != PHON_LEA_ASE_STATE_QOS_CFG) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_STATE;
        } else if (meta_len > PHON_LEA_MAX_META_LEN) {
            rsp = PHON_LEA_ASCS_RSP_REJECTED_META;
        } else {
            ase->metadata_len = meta_len;
            if (meta_len > 0u) {
                memcpy(ase->metadata, meta, meta_len);
            }
            evt_meta = ase->metadata;
            evt_meta_len = ase->metadata_len;

            uint16_t existing_cis = lea_find_active_cis(conn, ase->cig_id, ase->cis_id);
            ase->cis_hdl = existing_cis;
            if (!ase->is_source && existing_cis != 0u) {
                ase->state = PHON_LEA_ASE_STATE_STREAMING;
            } else {
                ase->state = PHON_LEA_ASE_STATE_ENABLING;
            }
        }
    } else if (opcode == PHON_LEA_ASCS_EVT_START_READY) {
        *pos_inout = (uint16_t)(pos + 1u);
        if (ase == NULL) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_ASE_ID;
        } else if (!ase->is_source) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_DIR;
        } else if (ase->state != PHON_LEA_ASE_STATE_ENABLING) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_STATE;
        } else {
            ase->state = PHON_LEA_ASE_STATE_STREAMING;
            evt_meta = ase->metadata;
            evt_meta_len = ase->metadata_len;
        }
    } else if (opcode == PHON_LEA_ASCS_EVT_DISABLE) {
        *pos_inout = (uint16_t)(pos + 1u);
        if (ase == NULL) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_ASE_ID;
        } else if (ase->state != PHON_LEA_ASE_STATE_ENABLING &&
                   ase->state != PHON_LEA_ASE_STATE_STREAMING) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_STATE;
        } else {
            ase->state = ase->is_source ? PHON_LEA_ASE_STATE_DISABLING
                                        : PHON_LEA_ASE_STATE_QOS_CFG;
        }
    } else if (opcode == PHON_LEA_ASCS_EVT_STOP_READY) {
        *pos_inout = (uint16_t)(pos + 1u);
        if (ase == NULL) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_ASE_ID;
        } else if (!ase->is_source) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_DIR;
        } else if (ase->state != PHON_LEA_ASE_STATE_DISABLING) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_STATE;
        } else {
            ase->state = PHON_LEA_ASE_STATE_QOS_CFG;
        }
    } else if (opcode == PHON_LEA_ASCS_EVT_UPDATE_META) {
        uint8_t meta_len = entry[pos + 1u];
        const uint8_t *meta = &entry[pos + 2u];
        *pos_inout = (uint16_t)(pos + 2u + meta_len);

        if (ase == NULL) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_ASE_ID;
        } else if (ase->state != PHON_LEA_ASE_STATE_ENABLING &&
                   ase->state != PHON_LEA_ASE_STATE_STREAMING) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_STATE;
        } else if (meta_len > PHON_LEA_MAX_META_LEN) {
            rsp = PHON_LEA_ASCS_RSP_REJECTED_META;
        } else {
            ase->metadata_len = meta_len;
            if (meta_len > 0u) {
                memcpy(ase->metadata, meta, meta_len);
            }
            evt_meta = ase->metadata;
            evt_meta_len = ase->metadata_len;
        }
    } else {
        /* RELEASE */
        *pos_inout = (uint16_t)(pos + 1u);
        if (ase == NULL) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_ASE_ID;
        } else if (ase->state == PHON_LEA_ASE_STATE_IDLE ||
                   ase->state == PHON_LEA_ASE_STATE_RELEASING) {
            rsp = PHON_LEA_ASCS_RSP_INVALID_STATE;
        } else if (ase->cis_hdl == 0u) {
            lea_reset_ase(ase, ase->ase_id, ase->is_source);
        } else {
            ase->state = PHON_LEA_ASE_STATE_RELEASING;
        }
    }

    *out_rsp = rsp;
    *out_reason = reason;

    if (rsp == PHON_LEA_ASCS_RSP_SUCCESS && ase != NULL) {
        lea_schedule_notify(srv, conn, lea_ase_notify_bit(ase->ase_id));
        if (srv->cbs.on_ascs_event != NULL) {
            srv->cbs.on_ascs_event(srv->user, conn->con_hdl, ase->ase_id,
                                   opcode, PHON_LEA_ASCS_RSP_SUCCESS,
                                   evt_meta, evt_meta_len);
        }
    }
}

static int lea_handle_ascs_cp_write(phon_lea_server_t *srv, phon_lea_conn_t *conn,
                                    const uint8_t *buf, uint16_t len)
{
    if (conn == NULL) {
        return PHON_LEA_ATT_ERR_INVALID_LEN;
    }
    if (len < 2u) {
        return PHON_LEA_ATT_ERR_INVALID_LEN;
    }

    uint8_t opcode = buf[0];
    uint8_t num_ases = buf[1];

    if (opcode < PHON_LEA_ASCS_EVT_CODEC_CFG || opcode > PHON_LEA_ASCS_EVT_RELEASE) {
        conn->ascs_cp_rsp[0] = opcode;
        conn->ascs_cp_rsp[1] = 0xFFu;
        conn->ascs_cp_rsp[2] = 0x00u;
        conn->ascs_cp_rsp[3] = PHON_LEA_ASCS_RSP_UNSUP_OPCODE;
        conn->ascs_cp_rsp[4] = 0x00u;
        conn->ascs_cp_rsp_len = 5u;
        lea_schedule_notify(srv, conn, LEA_NTF_ASCS_CP);
        return 0;
    }

    if (num_ases == 0u || (uint16_t)(2u + (uint16_t)num_ases * 3u) > PHON_LEA_MAX_CP_RSP_LEN ||
        !lea_validate_ascs_cp_frame(opcode, num_ases, buf, len)) {
        return PHON_LEA_ATT_ERR_INVALID_LEN;
    }

    /* Queue CP response first (bit 0 = highest priority) before ASE state notifications */
    conn->ascs_cp_rsp[0] = opcode;
    conn->ascs_cp_rsp[1] = num_ases;
    conn->ascs_cp_rsp_len = (uint8_t)(2u + num_ases * 3u);

    uint16_t pos = 2u;
    for (uint8_t i = 0u; i < num_ases; ++i) {
        uint8_t ase_id = buf[pos];
        uint8_t rsp = 0u;
        uint8_t reason = 0u;
        lea_apply_ascs_entry(srv, conn, opcode, buf, &pos, &rsp, &reason);
        conn->ascs_cp_rsp[2u + i * 3u] = ase_id;
        conn->ascs_cp_rsp[3u + i * 3u] = rsp;
        conn->ascs_cp_rsp[4u + i * 3u] = reason;
    }
    lea_schedule_notify(srv, conn, LEA_NTF_ASCS_CP);
    return 0;
}

/* =========================================================================
 * VCS / MICS / CSIS / BASS Write Handlers
 * ========================================================================= */

static int lea_handle_vcs_cp_write(phon_lea_server_t *srv, uint16_t con_hdl,
                                   const uint8_t *buf, uint16_t len)
{
    if (len < 2u) {
        return PHON_LEA_ATT_ERR_INVALID_LEN;
    }
    uint8_t op = buf[0];
    uint8_t cnt = buf[1];
    if (op > PHON_LEA_VCS_OP_MUTE) {
        return PHON_LEA_VCS_ERR_UNSUP_OPCODE;
    }
    uint16_t expected_len = (op == PHON_LEA_VCS_OP_SET_ABS_VOL) ? 3u : 2u;
    if (len != expected_len) {
        return PHON_LEA_ATT_ERR_INVALID_LEN;
    }
    if (cnt != srv->vcs_change_cnt) {
        return PHON_LEA_VCS_ERR_INVALID_CNT;
    }

    uint8_t new_vol = srv->vcs_vol;
    uint8_t new_mute = srv->vcs_mute;

    switch (op) {
    case PHON_LEA_VCS_OP_REL_VOL_DOWN:
        new_vol = (new_vol > PHON_LEA_VCS_STEP) ? (uint8_t)(new_vol - PHON_LEA_VCS_STEP) : 0u;
        break;
    case PHON_LEA_VCS_OP_REL_VOL_UP:
        new_vol = (new_vol <= 255u - PHON_LEA_VCS_STEP) ? (uint8_t)(new_vol + PHON_LEA_VCS_STEP) : 255u;
        break;
    case PHON_LEA_VCS_OP_UNMUTE_REL_DOWN:
        new_mute = 0u;
        new_vol = (new_vol > PHON_LEA_VCS_STEP) ? (uint8_t)(new_vol - PHON_LEA_VCS_STEP) : 0u;
        break;
    case PHON_LEA_VCS_OP_UNMUTE_REL_UP:
        new_mute = 0u;
        new_vol = (new_vol <= 255u - PHON_LEA_VCS_STEP) ? (uint8_t)(new_vol + PHON_LEA_VCS_STEP) : 255u;
        break;
    case PHON_LEA_VCS_OP_SET_ABS_VOL:
        new_vol = buf[2];
        break;
    case PHON_LEA_VCS_OP_UNMUTE:
        new_mute = 0u;
        break;
    case PHON_LEA_VCS_OP_MUTE:
        new_mute = 1u;
        break;
    default:
        break;
    }

    if (new_vol != srv->vcs_vol || new_mute != srv->vcs_mute) {
        srv->vcs_vol = new_vol;
        srv->vcs_mute = new_mute;
        srv->vcs_change_cnt = (uint8_t)(srv->vcs_change_cnt + 1u);
        lea_notify_target_or_all(srv, 0u, LEA_NTF_VCS_STATE);
        if (srv->cbs.on_vcs_change != NULL) {
            srv->cbs.on_vcs_change(srv->user, con_hdl,
                                   srv->vcs_vol, srv->vcs_change_cnt, srv->vcs_mute);
        }
    }
    return 0;
}

static int lea_handle_mics_write(phon_lea_server_t *srv, uint16_t con_hdl,
                                 const uint8_t *buf, uint16_t len)
{
    if (len != 1u) {
        return PHON_LEA_ATT_ERR_INVALID_LEN;
    }
    if (srv->mics_mute == 0x02u) {
        return PHON_LEA_MICS_ERR_DISABLED;
    }
    if (buf[0] != 0x00u && buf[0] != 0x01u) {
        return PHON_LEA_MICS_ERR_OUT_OF_RANGE;
    }
    if (buf[0] != srv->mics_mute) {
        srv->mics_mute = buf[0];
        lea_notify_target_or_all(srv, 0u, LEA_NTF_MICS_MUTE);
        if (srv->cbs.on_mics_change != NULL) {
            srv->cbs.on_mics_change(srv->user, con_hdl, srv->mics_mute);
        }
    }
    return 0;
}

static int lea_handle_csis_lock_write(phon_lea_server_t *srv, uint16_t con_hdl,
                                      const uint8_t *buf, uint16_t len)
{
    if (len != 1u) {
        return PHON_LEA_ATT_ERR_INVALID_LEN;
    }
    if (buf[0] != 0x01u && buf[0] != 0x02u) {
        return PHON_LEA_CSIS_ERR_LOCK_DENIED;
    }
    if (buf[0] == 0x02u) {
        if (srv->csis_lock == 0x02u && srv->csis_lock_owner != con_hdl) {
            return PHON_LEA_CSIS_ERR_LOCK_DENIED;
        }
        if (srv->csis_lock != 0x02u) {
            srv->csis_lock = 0x02u;
            srv->csis_lock_owner = con_hdl;
            lea_notify_target_or_all(srv, 0u, LEA_NTF_CSIS_LOCK);
        } else {
            srv->csis_lock_owner = con_hdl;
        }
    } else {
        if (srv->csis_lock == 0x02u && srv->csis_lock_owner != con_hdl) {
            return PHON_LEA_CSIS_ERR_LOCK_RELEASE;
        }
        if (srv->csis_lock != 0x01u) {
            srv->csis_lock = 0x01u;
            srv->csis_lock_owner = 0u;
            lea_notify_target_or_all(srv, 0u, LEA_NTF_CSIS_LOCK);
        }
    }
    return 0;
}

static int lea_parse_bass_subgroups(const uint8_t *buf, uint16_t len, uint16_t pos,
                                    uint8_t num_sg, uint32_t *out_bis_sync,
                                    uint8_t *out_meta, uint8_t *out_meta_len)
{
    uint32_t bis_sync = 0u;
    uint8_t meta_len = 0u;
    for (uint8_t i = 0u; i < num_sg; ++i) {
        if ((uint16_t)(pos + 5u) > len) {
            return -1;
        }
        uint32_t sg_bis = phon_le32_read(&buf[pos]);
        uint8_t sg_mlen = buf[pos + 4u];
        pos = (uint16_t)(pos + 5u);
        if ((uint16_t)(pos + sg_mlen) > len) {
            return -1;
        }
        if (i == 0u) {
            bis_sync = sg_bis;
            meta_len = (sg_mlen > PHON_LEA_MAX_META_LEN) ? (uint8_t)PHON_LEA_MAX_META_LEN : sg_mlen;
            if (meta_len > 0u) {
                memcpy(out_meta, &buf[pos], meta_len);
            }
        }
        pos = (uint16_t)(pos + sg_mlen);
    }
    if (pos != len) {
        return -1;
    }
    *out_bis_sync = bis_sync;
    *out_meta_len = meta_len;
    return 0;
}

static int lea_handle_bass_cp_write(phon_lea_server_t *srv, uint16_t con_hdl,
                                    const uint8_t *buf, uint16_t len)
{
    phon_lea_bass_event_t evt;
    if (len < 1u) {
        return PHON_LEA_ATT_ERR_INVALID_LEN;
    }
    memset(&evt, 0, sizeof(evt));
    evt.opcode = buf[0];

    if (evt.opcode > PHON_LEA_BASS_OP_REMOVE_SOURCE) {
        return PHON_LEA_BASS_ERR_UNSUP_OPCODE;
    }

    if (evt.opcode == PHON_LEA_BASS_OP_SCAN_STOPPED ||
        evt.opcode == PHON_LEA_BASS_OP_SCAN_STARTED) {
        if (len != 1u) {
            return PHON_LEA_ATT_ERR_INVALID_LEN;
        }
        if (srv->cbs.on_bass_cp != NULL) {
            srv->cbs.on_bass_cp(srv->user, con_hdl, evt.opcode, &evt);
        }
        return 0;
    }

    if (evt.opcode == PHON_LEA_BASS_OP_ADD_SOURCE) {
        if (len < 16u) {
            return PHON_LEA_ATT_ERR_INVALID_LEN;
        }
        evt.addr_type = buf[1];
        memcpy(evt.addr, &buf[2], 6u);
        evt.adv_sid = buf[8];
        evt.broadcast_id = lea_le24_read(&buf[9]);
        evt.pa_sync = buf[12];
        evt.pa_interval = phon_le16_read(&buf[13]);
        evt.num_subgroups = buf[15];
        if (lea_parse_bass_subgroups(buf, len, 16u, evt.num_subgroups,
                                     &evt.bis_sync, evt.metadata, &evt.metadata_len) != 0) {
            return PHON_LEA_ATT_ERR_INVALID_LEN;
        }
        evt.source_id = 1u;

        srv->bass.active = true;
        srv->bass.source_id = evt.source_id;
        srv->bass.addr_type = evt.addr_type;
        memcpy(srv->bass.addr, evt.addr, 6u);
        srv->bass.adv_sid = evt.adv_sid;
        srv->bass.broadcast_id = evt.broadcast_id;
        srv->bass.pa_sync_state = 0x00u;
        srv->bass.big_enc = 0x00u;
        srv->bass.bis_sync_state = evt.bis_sync;
        srv->bass.metadata_len = evt.metadata_len;
        if (evt.metadata_len > 0u) {
            memcpy(srv->bass.metadata, evt.metadata, evt.metadata_len);
        }
        lea_notify_target_or_all(srv, 0u, LEA_NTF_BASS_RECV);
    } else if (evt.opcode == PHON_LEA_BASS_OP_MODIFY_SOURCE) {
        if (len < 6u) {
            return PHON_LEA_ATT_ERR_INVALID_LEN;
        }
        evt.source_id = buf[1];
        if (!srv->bass.active || evt.source_id != srv->bass.source_id) {
            return PHON_LEA_BASS_ERR_INVALID_SRC_ID;
        }
        evt.pa_sync = buf[2];
        evt.pa_interval = phon_le16_read(&buf[3]);
        evt.num_subgroups = buf[5];
        if (lea_parse_bass_subgroups(buf, len, 6u, evt.num_subgroups,
                                     &evt.bis_sync, evt.metadata, &evt.metadata_len) != 0) {
            return PHON_LEA_ATT_ERR_INVALID_LEN;
        }
        srv->bass.bis_sync_state = evt.bis_sync;
        srv->bass.metadata_len = evt.metadata_len;
        if (evt.metadata_len > 0u) {
            memcpy(srv->bass.metadata, evt.metadata, evt.metadata_len);
        }
        lea_notify_target_or_all(srv, 0u, LEA_NTF_BASS_RECV);
    } else if (evt.opcode == PHON_LEA_BASS_OP_SET_BCAST_CODE) {
        if (len != 18u) {
            return PHON_LEA_ATT_ERR_INVALID_LEN;
        }
        evt.source_id = buf[1];
        if (!srv->bass.active || evt.source_id != srv->bass.source_id) {
            return PHON_LEA_BASS_ERR_INVALID_SRC_ID;
        }
        memcpy(evt.broadcast_code, &buf[2], 16u);
    } else {
        /* REMOVE_SOURCE */
        if (len != 2u) {
            return PHON_LEA_ATT_ERR_INVALID_LEN;
        }
        evt.source_id = buf[1];
        if (!srv->bass.active || evt.source_id != srv->bass.source_id) {
            return PHON_LEA_BASS_ERR_INVALID_SRC_ID;
        }
        memset(&srv->bass, 0, sizeof(srv->bass));
        lea_notify_target_or_all(srv, 0u, LEA_NTF_BASS_RECV);
    }

    if (srv->cbs.on_bass_cp != NULL) {
        srv->cbs.on_bass_cp(srv->user, con_hdl, evt.opcode, &evt);
    }
    return 0;
}

/* =========================================================================
 * Public API
 * ========================================================================= */

void phon_lea_server_init(phon_lea_server_t *srv,
                          const phon_lea_server_cbs_t *cbs, void *user)
{
    if (srv == NULL) {
        return;
    }
    memset(srv, 0, sizeof(*srv));
    if (cbs != NULL) {
        srv->cbs = *cbs;
    }
    srv->user = user;

    phon_lea_server_set_device_name(srv, "Phon-S40 LE", 11u);
    phon_lea_server_set_fw_version(srv, "dev");

    srv->csis_size = 1u;
    srv->csis_rank = 1u;
    srv->csis_lock = 1u;

    srv->sink_loc = 0x00000003u; /* FL | FR */
    srv->src_loc  = 0x00000001u; /* FL */
    srv->avail_sink_ctx = 0x0FFFu;
    srv->avail_src_ctx  = 0x0FFFu;
    srv->sup_sink_ctx   = 0x0FFFu;
    srv->sup_src_ctx    = 0x0FFFu;

    srv->battery_pct = 100u;
    srv->vcs_vol     = 128u;
    srv->vcs_mute    = 0u;
    srv->vcs_flags   = 0x01u;
    srv->mics_mute   = 0u;
}

void phon_lea_server_set_device_name(phon_lea_server_t *srv,
                                     const char *name, uint8_t len)
{
    if (srv == NULL || name == NULL) {
        return;
    }
    if (len > PHON_LEA_MAX_NAME_LEN) {
        len = PHON_LEA_MAX_NAME_LEN;
    }
    if (len > 0u) {
        memcpy(srv->device_name, name, len);
    }
    srv->device_name[len] = '\0';
    srv->device_name_len = len;
}

void phon_lea_server_set_fw_version(phon_lea_server_t *srv, const char *fw_rev)
{
    if (srv == NULL || fw_rev == NULL) {
        return;
    }
    size_t len = strlen(fw_rev);
    if (len > PHON_LEA_MAX_FW_REV_LEN) {
        len = PHON_LEA_MAX_FW_REV_LEN;
    }
    if (len > 0u) {
        memcpy(srv->fw_rev, fw_rev, len);
    }
    srv->fw_rev[len] = '\0';
    srv->fw_rev_len = (uint8_t)len;
}

void phon_lea_server_set_pnp_id(phon_lea_server_t *srv, bool enabled,
                                uint8_t vendor_id_source, uint16_t vendor_id,
                                uint16_t product_id, uint16_t version)
{
    if (srv == NULL) {
        return;
    }
    srv->pnp_override = enabled;
    if (enabled) {
        srv->pnp_id[0] = vendor_id_source;
        phon_le16_write(&srv->pnp_id[1], vendor_id);
        phon_le16_write(&srv->pnp_id[3], product_id);
        phon_le16_write(&srv->pnp_id[5], version);
    } else {
        memset(srv->pnp_id, 0, sizeof(srv->pnp_id));
    }
}

void phon_lea_server_set_sirk(phon_lea_server_t *srv,
                              const uint8_t sirk_msb[16], bool encrypted)
{
    if (srv == NULL || sirk_msb == NULL) {
        return;
    }
    bool changed = (memcmp(srv->sirk_msb, sirk_msb, 16u) != 0) ||
                   (srv->sirk_encrypted != encrypted);
    memcpy(srv->sirk_msb, sirk_msb, 16u);
    srv->sirk_encrypted = encrypted;
    if (changed) {
        lea_notify_target_or_all(srv, 0u, LEA_NTF_CSIS_SIRK);
    }
}

void phon_lea_server_set_pacs_locations(phon_lea_server_t *srv,
                                        uint32_t sink_loc, uint32_t src_loc)
{
    if (srv == NULL) {
        return;
    }
    if (srv->sink_loc != sink_loc) {
        srv->sink_loc = sink_loc;
        lea_notify_target_or_all(srv, 0u, LEA_NTF_PACS_SINK_LOC);
    }
    if (srv->src_loc != src_loc) {
        srv->src_loc = src_loc;
        lea_notify_target_or_all(srv, 0u, LEA_NTF_PACS_SRC_LOC);
    }
}

void phon_lea_server_set_pacs_contexts(phon_lea_server_t *srv,
                                       uint16_t avail_sink, uint16_t avail_src,
                                       uint16_t sup_sink, uint16_t sup_src)
{
    if (srv == NULL) {
        return;
    }
    if (srv->avail_sink_ctx != avail_sink || srv->avail_src_ctx != avail_src) {
        srv->avail_sink_ctx = avail_sink;
        srv->avail_src_ctx = avail_src;
        lea_notify_target_or_all(srv, 0u, LEA_NTF_PACS_AVAIL_CTX);
    }
    if (srv->sup_sink_ctx != sup_sink || srv->sup_src_ctx != sup_src) {
        srv->sup_sink_ctx = sup_sink;
        srv->sup_src_ctx = sup_src;
        lea_notify_target_or_all(srv, 0u, LEA_NTF_PACS_SUP_CTX);
    }
}

void phon_lea_server_set_battery(phon_lea_server_t *srv,
                                 uint16_t con_hdl, uint8_t pct)
{
    if (srv == NULL) {
        return;
    }
    if (pct > 100u) {
        pct = 100u;
    }
    if (pct == srv->battery_pct) {
        return;
    }
    srv->battery_pct = pct;
    lea_notify_target_or_all(srv, con_hdl, LEA_NTF_BAS_LVL);
}

void phon_lea_server_set_volume(phon_lea_server_t *srv,
                                uint16_t con_hdl, uint8_t vol, uint8_t mute)
{
    if (srv == NULL) {
        return;
    }
    uint8_t norm_mute = (mute != 0u) ? 1u : 0u;
    if (vol == srv->vcs_vol && norm_mute == srv->vcs_mute) {
        return;
    }
    srv->vcs_vol = vol;
    srv->vcs_mute = norm_mute;
    srv->vcs_change_cnt = (uint8_t)(srv->vcs_change_cnt + 1u);
    lea_notify_target_or_all(srv, con_hdl, LEA_NTF_VCS_STATE);
}

void phon_lea_server_set_bass_state(phon_lea_server_t *srv,
                                    uint8_t pa_sync_state,
                                    uint8_t big_enc,
                                    uint32_t bis_sync_state)
{
    if (srv == NULL) {
        return;
    }
    if (!srv->bass.active && (pa_sync_state != 0u || bis_sync_state != 0u)) {
        srv->bass.active = true;
        srv->bass.source_id = 1u;
    }
    if (!srv->bass.active) {
        return;
    }
    bool changed = (srv->bass.pa_sync_state != pa_sync_state) ||
                   (srv->bass.big_enc != big_enc) ||
                   (srv->bass.bis_sync_state != bis_sync_state);
    srv->bass.pa_sync_state = pa_sync_state;
    srv->bass.big_enc = big_enc;
    srv->bass.bis_sync_state = bis_sync_state;
    if (changed) {
        lea_notify_target_or_all(srv, 0u, LEA_NTF_BASS_RECV);
    }
}

void phon_lea_server_on_connect(phon_lea_server_t *srv, uint16_t con_hdl)
{
    if (srv == NULL || con_hdl == 0u) {
        return;
    }
    phon_lea_conn_t *slot = lea_find_conn(srv, con_hdl);
    if (slot == NULL) {
        for (size_t i = 0u; i < PHON_LEA_MAX_CONNS; ++i) {
            if (!srv->conns[i].active) {
                slot = &srv->conns[i];
                break;
            }
        }
    }
    if (slot == NULL) {
        return;
    }
    memset(slot, 0, sizeof(*slot));
    slot->active = true;
    slot->con_hdl = con_hdl;
    lea_reset_ase(&slot->ases[0], 1u, false);
    lea_reset_ase(&slot->ases[1], 2u, false);
    lea_reset_ase(&slot->ases[2], 3u, true);
}

void phon_lea_server_on_disconnect(phon_lea_server_t *srv, uint16_t con_hdl)
{
    if (srv == NULL || con_hdl == 0u) {
        return;
    }
    if (srv->csis_lock == 0x02u && srv->csis_lock_owner == con_hdl) {
        srv->csis_lock = 0x01u;
        srv->csis_lock_owner = 0u;
    }
    phon_lea_conn_t *slot = lea_find_conn(srv, con_hdl);
    if (slot != NULL) {
        memset(slot, 0, sizeof(*slot));
    }
    if (srv->csis_lock == 0x01u) {
        lea_notify_target_or_all(srv, 0u, LEA_NTF_CSIS_LOCK);
    }
}

void phon_lea_server_on_cis_established(phon_lea_server_t *srv,
                                        uint16_t con_hdl,
                                        uint8_t cig_id, uint8_t cis_id,
                                        uint16_t cis_hdl)
{
    phon_lea_conn_t *conn = lea_find_conn(srv, con_hdl);
    if (conn == NULL || cis_hdl == 0u) {
        return;
    }

    int free_idx = -1;
    bool updated = false;
    for (size_t i = 0u; i < PHON_LEA_MAX_CIS_PER_CONN; ++i) {
        if (conn->active_cis[i].used &&
            conn->active_cis[i].cig_id == cig_id &&
            conn->active_cis[i].cis_id == cis_id) {
            conn->active_cis[i].cis_hdl = cis_hdl;
            updated = true;
            break;
        }
        if (!conn->active_cis[i].used && free_idx < 0) {
            free_idx = (int)i;
        }
    }
    if (!updated && free_idx >= 0) {
        conn->active_cis[free_idx].used = true;
        conn->active_cis[free_idx].cig_id = cig_id;
        conn->active_cis[free_idx].cis_id = cis_id;
        conn->active_cis[free_idx].cis_hdl = cis_hdl;
    }

    for (size_t i = 0u; i < PHON_LEA_NUM_ASES; ++i) {
        phon_lea_ase_t *ase = &conn->ases[i];
        if (ase->state != PHON_LEA_ASE_STATE_IDLE &&
            ase->cig_id == cig_id && ase->cis_id == cis_id) {
            ase->cis_hdl = cis_hdl;
            if (!ase->is_source && ase->state == PHON_LEA_ASE_STATE_ENABLING) {
                ase->state = PHON_LEA_ASE_STATE_STREAMING;
                lea_schedule_notify(srv, conn, lea_ase_notify_bit(ase->ase_id));
            }
        }
    }
}

void phon_lea_server_on_cis_disconnected(phon_lea_server_t *srv, uint16_t cis_hdl)
{
    if (srv == NULL || cis_hdl == 0u) {
        return;
    }
    for (size_t c = 0u; c < PHON_LEA_MAX_CONNS; ++c) {
        phon_lea_conn_t *conn = &srv->conns[c];
        if (!conn->active) {
            continue;
        }
        for (size_t k = 0u; k < PHON_LEA_MAX_CIS_PER_CONN; ++k) {
            if (conn->active_cis[k].used && conn->active_cis[k].cis_hdl == cis_hdl) {
                memset(&conn->active_cis[k], 0, sizeof(conn->active_cis[k]));
            }
        }
        for (size_t a = 0u; a < PHON_LEA_NUM_ASES; ++a) {
            phon_lea_ase_t *ase = &conn->ases[a];
            if (ase->cis_hdl != cis_hdl) {
                continue;
            }
            ase->cis_hdl = 0u;
            if (ase->state == PHON_LEA_ASE_STATE_RELEASING) {
                lea_reset_ase(ase, ase->ase_id, ase->is_source);
                lea_schedule_notify(srv, conn, lea_ase_notify_bit(ase->ase_id));
            } else if (ase->state == PHON_LEA_ASE_STATE_ENABLING ||
                       ase->state == PHON_LEA_ASE_STATE_STREAMING ||
                       ase->state == PHON_LEA_ASE_STATE_DISABLING) {
                ase->state = PHON_LEA_ASE_STATE_QOS_CFG;
                lea_schedule_notify(srv, conn, lea_ase_notify_bit(ase->ase_id));
            }
        }
    }
}

uint16_t phon_lea_server_att_read(phon_lea_server_t *srv, uint16_t con_hdl,
                                  uint16_t att_hdl, uint16_t offset,
                                  uint8_t *buf, uint16_t buf_cap)
{
    uint8_t tmp[96];
    if (srv == NULL) {
        return 0u;
    }
    if (con_hdl != 0u && lea_find_conn_const(srv, con_hdl) == NULL) {
        phon_lea_server_on_connect(srv, con_hdl);
    }
    const phon_lea_conn_t *conn = lea_find_conn_const(srv, con_hdl);
    uint16_t total = lea_serialize_attr(srv, conn, con_hdl, att_hdl, tmp, (uint16_t)sizeof(tmp));
    if (offset >= total) {
        return 0u;
    }
    uint16_t rem = (uint16_t)(total - offset);
    if (buf == NULL) {
        return total;
    }
    if (rem > buf_cap) {
        rem = buf_cap;
    }
    if (rem > 0u) {
        memcpy(buf, &tmp[offset], rem);
    }
    return rem;
}

int phon_lea_server_att_write(phon_lea_server_t *srv, uint16_t con_hdl,
                              uint16_t att_hdl, const uint8_t *buf, uint16_t len)
{
    if (srv == NULL || buf == NULL) {
        return PHON_LEA_ATT_ERR_INVALID_LEN;
    }
    if (con_hdl != 0u && lea_find_conn(srv, con_hdl) == NULL) {
        phon_lea_server_on_connect(srv, con_hdl);
    }
    phon_lea_conn_t *conn = lea_find_conn(srv, con_hdl);

    int ccc_idx = lea_find_ccc_by_hdl(att_hdl);
    if (ccc_idx >= 0) {
        if (conn == NULL || len != 2u) {
            return PHON_LEA_ATT_ERR_INVALID_LEN;
        }
        conn->ccc[ccc_idx] = phon_le16_read(buf);
        return 0;
    }

    switch (att_hdl) {
    case PHON_LEA_HDL_GATT_CLIENT_SUP_FEAT:
        if (conn == NULL || len != 1u) {
            return PHON_LEA_ATT_ERR_INVALID_LEN;
        }
        conn->client_sup_feat = buf[0];
        return 0;

    case PHON_LEA_HDL_ASCS_CP:
        return lea_handle_ascs_cp_write(srv, conn, buf, len);

    case PHON_LEA_HDL_CSIS_LOCK:
        return lea_handle_csis_lock_write(srv, con_hdl, buf, len);

    case PHON_LEA_HDL_VCS_VOL_CP:
        return lea_handle_vcs_cp_write(srv, con_hdl, buf, len);

    case PHON_LEA_HDL_MICS_MUTE:
        return lea_handle_mics_write(srv, con_hdl, buf, len);

    case PHON_LEA_HDL_BASS_SCAN_CP:
        return lea_handle_bass_cp_write(srv, con_hdl, buf, len);

    default:
        return 0;
    }
}

bool phon_lea_server_pop_notification(phon_lea_server_t *srv, uint16_t con_hdl,
                                      uint16_t *out_att_hdl,
                                      uint8_t *out_buf, uint16_t out_cap,
                                      uint16_t *out_len)
{
    uint8_t tmp[96];
    phon_lea_conn_t *conn = lea_find_conn(srv, con_hdl);
    if (conn == NULL || conn->pending_notify_mask == 0u) {
        return false;
    }

    for (uint8_t bit = 0u; bit < LEA_NTF_COUNT; ++bit) {
        const uint32_t mask = (1u << bit);
        if ((conn->pending_notify_mask & mask) == 0u) {
            continue;
        }
        if ((conn->ccc[bit] & 0x0001u) == 0u) {
            conn->pending_notify_mask &= ~mask;
            continue;
        }
        uint16_t att_hdl = k_ccc_table[bit].val_hdl;
        uint16_t nlen = lea_serialize_attr(srv, conn, con_hdl, att_hdl,
                                           tmp, (uint16_t)sizeof(tmp));
        if (nlen == 0u && att_hdl != PHON_LEA_HDL_BASS_RECV_STATE) {
            conn->pending_notify_mask &= ~mask;
            continue;
        }
        if (out_len != NULL) {
            *out_len = nlen;
        }
        if (out_att_hdl != NULL) {
            *out_att_hdl = att_hdl;
        }
        if (out_buf == NULL || out_cap < nlen) {
            return false;
        }
        if (nlen > 0u) {
            memcpy(out_buf, tmp, nlen);
        }
        conn->pending_notify_mask &= ~mask;
        return true;
    }
    return false;
}

bool phon_lea_server_has_pending_notifications(const phon_lea_server_t *srv,
                                               uint16_t con_hdl)
{
    const phon_lea_conn_t *conn = lea_find_conn_const(srv, con_hdl);
    if (conn == NULL || conn->pending_notify_mask == 0u) {
        return false;
    }
    for (uint8_t bit = 0u; bit < LEA_NTF_COUNT; ++bit) {
        if ((conn->pending_notify_mask & (1u << bit)) != 0u &&
            (conn->ccc[bit] & 0x0001u) != 0u) {
            return true;
        }
    }
    return false;
}

bool phon_lea_server_bind_cis_handle(phon_lea_server_t *srv, uint16_t con_hdl,
                                     uint8_t cig_id, uint8_t cis_id,
                                     uint16_t cis_hdl)
{
    phon_lea_conn_t *conn = lea_find_conn(srv, con_hdl);
    if (conn == NULL || cis_hdl == 0u) {
        return false;
    }
    bool bound = false;
    for (size_t i = 0u; i < PHON_LEA_NUM_ASES; ++i) {
        phon_lea_ase_t *ase = &conn->ases[i];
        if (ase->state != PHON_LEA_ASE_STATE_IDLE &&
            ase->cig_id == cig_id && ase->cis_id == cis_id) {
            ase->cis_hdl = cis_hdl;
            bound = true;
        }
    }
    return bound;
}

const phon_lea_ase_t *phon_lea_server_get_ase(const phon_lea_server_t *srv,
                                              uint16_t con_hdl, uint8_t ase_id)
{
    const phon_lea_conn_t *conn = lea_find_conn_const(srv, con_hdl);
    if (conn == NULL || ase_id == 0u) {
        return NULL;
    }
    for (size_t i = 0u; i < PHON_LEA_NUM_ASES; ++i) {
        if (conn->ases[i].ase_id == ase_id) {
            return &conn->ases[i];
        }
    }
    return NULL;
}

bool phon_lea_server_find_source_ase_by_cis(const phon_lea_server_t *srv,
                                            uint16_t cis_hdl,
                                            uint16_t *out_con_hdl,
                                            uint8_t *out_ase_id)
{
    if (srv == NULL || cis_hdl == 0u) {
        return false;
    }
    for (size_t c = 0u; c < PHON_LEA_MAX_CONNS; ++c) {
        const phon_lea_conn_t *conn = &srv->conns[c];
        if (!conn->active) {
            continue;
        }
        for (size_t a = 0u; a < PHON_LEA_NUM_ASES; ++a) {
            const phon_lea_ase_t *ase = &conn->ases[a];
            if (ase->is_source && ase->cis_hdl == cis_hdl &&
                ase->state != PHON_LEA_ASE_STATE_IDLE) {
                if (out_con_hdl != NULL) { *out_con_hdl = conn->con_hdl; }
                if (out_ase_id != NULL) { *out_ase_id = ase->ase_id; }
                return true;
            }
        }
    }
    return false;
}

bool phon_lea_server_is_sink_ase_streaming(const phon_lea_server_t *srv,
                                           uint8_t ase_id)
{
    if (srv == NULL || ase_id == 0u) {
        return false;
    }
    for (size_t c = 0u; c < PHON_LEA_MAX_CONNS; ++c) {
        const phon_lea_conn_t *conn = &srv->conns[c];
        if (!conn->active) {
            continue;
        }
        for (size_t a = 0u; a < PHON_LEA_NUM_ASES; ++a) {
            const phon_lea_ase_t *ase = &conn->ases[a];
            if (!ase->is_source && ase->ase_id == ase_id &&
                ase->state == PHON_LEA_ASE_STATE_STREAMING) {
                return true;
            }
        }
    }
    return false;
}

bool phon_lea_server_is_ascs_connected(const phon_lea_server_t *srv,
                                       uint16_t con_hdl)
{
    const phon_lea_conn_t *conn = lea_find_conn_const(srv, con_hdl);
    if (conn == NULL) {
        return false;
    }
    if ((conn->ccc[LEA_NTF_ASCS_CP] & 0x0001u) != 0u ||
        (conn->ccc[LEA_NTF_ASCS_SINK1] & 0x0001u) != 0u ||
        (conn->ccc[LEA_NTF_ASCS_SINK2] & 0x0001u) != 0u ||
        (conn->ccc[LEA_NTF_ASCS_SRC] & 0x0001u) != 0u) {
        return true;
    }
    for (size_t i = 0u; i < PHON_LEA_NUM_ASES; ++i) {
        if (conn->ases[i].state != PHON_LEA_ASE_STATE_IDLE) {
            return true;
        }
    }
    return false;
}
