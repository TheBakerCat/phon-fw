/*
 * Portable Clean-Room C11 LE Audio Profile Core
 *
 * Implements the Bluetooth SIG LE Audio GATT database (12 services, ATT
 * handles 0x1000..0x1066), CSIS cryptographic helpers (s1, k1, sef, sih/RSI),
 * Extended Advertising AD payload builder, Auracast BASE (0x1851) LTV parser,
 * and freestanding GATT Server state machines (PACS, ASCS, CSIS, VCS, BASS,
 * CAS, TMAS, MICS, BAS, DIS, GAP, GATT).
 *
 * Zero JieLi SDK headers, zero dynamic heap allocation, stack <= 512 B/fn.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef PHON_UTIL_LE_AUDIO_PROFILE_H
#define PHON_UTIL_LE_AUDIO_PROFILE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * ATT Handle Map (0x1000..0x1066)
 * ========================================================================= */

/* GATT (0x1801) */
#define PHON_LEA_HDL_GATT_SVC              0x1000u
#define PHON_LEA_HDL_GATT_SERVER_SUP_FEAT  0x1002u
#define PHON_LEA_HDL_GATT_CLIENT_SUP_FEAT  0x1004u

/* GAP (0x1800) */
#define PHON_LEA_HDL_GAP_SVC               0x1005u
#define PHON_LEA_HDL_GAP_DEV_NAME          0x1007u
#define PHON_LEA_HDL_GAP_APPEARANCE        0x1009u
#define PHON_LEA_HDL_GAP_CENTRAL_ADDR_RES  0x100Bu

/* DIS (0x180A) */
#define PHON_LEA_HDL_DIS_SVC               0x100Cu
#define PHON_LEA_HDL_DIS_SYSTEM_ID         0x100Eu
#define PHON_LEA_HDL_DIS_MODEL_NUM         0x1010u
#define PHON_LEA_HDL_DIS_SERIAL_NUM        0x1012u
#define PHON_LEA_HDL_DIS_FW_REV            0x1014u
#define PHON_LEA_HDL_DIS_HW_REV            0x1016u
#define PHON_LEA_HDL_DIS_SW_REV            0x1018u
#define PHON_LEA_HDL_DIS_MFR_NAME          0x101Au
#define PHON_LEA_HDL_DIS_REG_CERT          0x101Cu
#define PHON_LEA_HDL_DIS_PNP_ID            0x101Eu

/* PACS (0x1850) */
#define PHON_LEA_HDL_PACS_SVC              0x101Fu
#define PHON_LEA_HDL_PACS_SINK_PAC         0x1021u
#define PHON_LEA_HDL_PACS_SINK_PAC_CCC     0x1022u
#define PHON_LEA_HDL_PACS_SINK_LOC         0x1024u
#define PHON_LEA_HDL_PACS_SINK_LOC_CCC     0x1025u
#define PHON_LEA_HDL_PACS_SRC_PAC          0x1027u
#define PHON_LEA_HDL_PACS_SRC_PAC_CCC      0x1028u
#define PHON_LEA_HDL_PACS_SRC_LOC          0x102Au
#define PHON_LEA_HDL_PACS_SRC_LOC_CCC      0x102Bu
#define PHON_LEA_HDL_PACS_AVAIL_CTX        0x102Du
#define PHON_LEA_HDL_PACS_AVAIL_CTX_CCC    0x102Eu
#define PHON_LEA_HDL_PACS_SUP_CTX          0x1030u
#define PHON_LEA_HDL_PACS_SUP_CTX_CCC      0x1031u

/* ASCS (0x184E) */
#define PHON_LEA_HDL_ASCS_SVC              0x1032u
#define PHON_LEA_HDL_ASCS_SINK_ASE1        0x1034u
#define PHON_LEA_HDL_ASCS_SINK_ASE1_CCC    0x1035u
#define PHON_LEA_HDL_ASCS_SINK_ASE2        0x1037u
#define PHON_LEA_HDL_ASCS_SINK_ASE2_CCC    0x1038u
#define PHON_LEA_HDL_ASCS_SRC_ASE          0x103Au
#define PHON_LEA_HDL_ASCS_SRC_ASE_CCC      0x103Bu
#define PHON_LEA_HDL_ASCS_CP               0x103Du
#define PHON_LEA_HDL_ASCS_CP_CCC           0x103Eu

/* CSIS (0x1846) */
#define PHON_LEA_HDL_CSIS_SVC              0x103Fu
#define PHON_LEA_HDL_CSIS_SIRK             0x1041u
#define PHON_LEA_HDL_CSIS_SIRK_CCC         0x1042u
#define PHON_LEA_HDL_CSIS_SET_SIZE         0x1044u
#define PHON_LEA_HDL_CSIS_SET_SIZE_CCC     0x1045u
#define PHON_LEA_HDL_CSIS_LOCK             0x1047u
#define PHON_LEA_HDL_CSIS_LOCK_CCC         0x1048u
#define PHON_LEA_HDL_CSIS_RANK             0x104Au

/* VCS (0x1844) */
#define PHON_LEA_HDL_VCS_SVC               0x104Bu
#define PHON_LEA_HDL_VCS_VOL_STATE         0x104Du
#define PHON_LEA_HDL_VCS_VOL_STATE_CCC     0x104Eu
#define PHON_LEA_HDL_VCS_VOL_CP            0x1050u
#define PHON_LEA_HDL_VCS_VOL_FLAGS         0x1052u
#define PHON_LEA_HDL_VCS_VOL_FLAGS_CCC     0x1053u

/* BASS (0x184F) */
#define PHON_LEA_HDL_BASS_SVC              0x1054u
#define PHON_LEA_HDL_BASS_SCAN_CP          0x1056u
#define PHON_LEA_HDL_BASS_RECV_STATE       0x1058u
#define PHON_LEA_HDL_BASS_RECV_STATE_CCC   0x1059u

/* CAS (0x1853) */
#define PHON_LEA_HDL_CAS_SVC               0x105Au
#define PHON_LEA_HDL_CAS_INCLUDE_CSIS      0x105Bu

/* TMAS (0x1855) */
#define PHON_LEA_HDL_TMAS_SVC              0x105Cu
#define PHON_LEA_HDL_TMAS_ROLE             0x105Eu

/* MICS (0x184D) */
#define PHON_LEA_HDL_MICS_SVC              0x105Fu
#define PHON_LEA_HDL_MICS_MUTE             0x1061u
#define PHON_LEA_HDL_MICS_MUTE_CCC         0x1062u

/* BAS (0x180F) */
#define PHON_LEA_HDL_BAS_SVC               0x1063u
#define PHON_LEA_HDL_BAS_BATTERY_LEVEL     0x1065u
#define PHON_LEA_HDL_BAS_BATTERY_LEVEL_CCC 0x1066u

/* =========================================================================
 * Protocol Constants & Error Codes
 * ========================================================================= */

#define PHON_LEA_MAX_CONNS                 2u
#define PHON_LEA_NUM_ASES                  3u
#define PHON_LEA_MAX_CIS_PER_CONN          4u
#define PHON_LEA_NUM_CCCS                  18u
#define PHON_LEA_MAX_NAME_LEN              32u
#define PHON_LEA_MAX_FW_REV_LEN            32u
#define PHON_LEA_MAX_CODEC_CFG_LEN         32u
#define PHON_LEA_MAX_META_LEN              48u
#define PHON_LEA_MAX_CP_RSP_LEN            32u

#define PHON_LEA_TMAP_ROLE_DEFAULT         0x002Au /* CT (0x02) | UMR (0x08) | BMR (0x20) */
#define PHON_LEA_APPEARANCE_EARBUD         0x0942u

/* ATT / Profile Error Codes */
#define PHON_LEA_ATT_ERR_INSUFF_AUTH       0x05u
#define PHON_LEA_ATT_ERR_INVALID_LEN       0x0Du
#define PHON_LEA_VCS_ERR_INVALID_CNT       0x80u
#define PHON_LEA_VCS_ERR_UNSUP_OPCODE      0x81u
#define PHON_LEA_MICS_ERR_DISABLED         0x80u
#define PHON_LEA_MICS_ERR_OUT_OF_RANGE     0x81u
#define PHON_LEA_CSIS_ERR_LOCK_DENIED      0x80u
#define PHON_LEA_CSIS_ERR_LOCK_RELEASE     0x82u
#define PHON_LEA_BASS_ERR_UNSUP_OPCODE     0x80u
#define PHON_LEA_BASS_ERR_INVALID_SRC_ID   0x81u

/* ASCS ASE States (BT-SIG ASCS v1.0 §4.1) */
#define PHON_LEA_ASE_STATE_IDLE            0x00u
#define PHON_LEA_ASE_STATE_CODEC_CFG       0x01u
#define PHON_LEA_ASE_STATE_QOS_CFG         0x02u
#define PHON_LEA_ASE_STATE_ENABLING        0x03u
#define PHON_LEA_ASE_STATE_STREAMING       0x04u
#define PHON_LEA_ASE_STATE_DISABLING       0x05u
#define PHON_LEA_ASE_STATE_RELEASING       0x06u

/* ASCS Control Point Opcodes & on_ascs_event evt_type */
#define PHON_LEA_ASCS_EVT_CODEC_CFG        0x01u
#define PHON_LEA_ASCS_EVT_QOS_CFG          0x02u
#define PHON_LEA_ASCS_EVT_ENABLE           0x03u
#define PHON_LEA_ASCS_EVT_START_READY      0x04u
#define PHON_LEA_ASCS_EVT_DISABLE          0x05u
#define PHON_LEA_ASCS_EVT_STOP_READY       0x06u
#define PHON_LEA_ASCS_EVT_UPDATE_META      0x07u
#define PHON_LEA_ASCS_EVT_RELEASE          0x08u

/* ASCS CP Response Codes */
#define PHON_LEA_ASCS_RSP_SUCCESS          0x00u
#define PHON_LEA_ASCS_RSP_UNSUP_OPCODE     0x01u
#define PHON_LEA_ASCS_RSP_INVALID_LEN      0x02u
#define PHON_LEA_ASCS_RSP_INVALID_ASE_ID   0x03u
#define PHON_LEA_ASCS_RSP_INVALID_STATE    0x04u
#define PHON_LEA_ASCS_RSP_INVALID_DIR      0x05u
#define PHON_LEA_ASCS_RSP_UNSUP_CAP        0x06u
#define PHON_LEA_ASCS_RSP_UNSUP_CFG_VAL    0x07u
#define PHON_LEA_ASCS_RSP_REJECTED_CFG     0x08u
#define PHON_LEA_ASCS_RSP_INVALID_CFG      0x09u
#define PHON_LEA_ASCS_RSP_UNSUP_META       0x0Au
#define PHON_LEA_ASCS_RSP_REJECTED_META    0x0Bu
#define PHON_LEA_ASCS_RSP_INVALID_META     0x0Cu

/* VCS Opcodes */
#define PHON_LEA_VCS_OP_REL_VOL_DOWN       0x00u
#define PHON_LEA_VCS_OP_REL_VOL_UP         0x01u
#define PHON_LEA_VCS_OP_UNMUTE_REL_DOWN    0x02u
#define PHON_LEA_VCS_OP_UNMUTE_REL_UP      0x03u
#define PHON_LEA_VCS_OP_SET_ABS_VOL        0x04u
#define PHON_LEA_VCS_OP_UNMUTE             0x05u
#define PHON_LEA_VCS_OP_MUTE               0x06u
#define PHON_LEA_VCS_STEP                  16u

/* BASS Opcodes */
#define PHON_LEA_BASS_OP_SCAN_STOPPED      0x00u
#define PHON_LEA_BASS_OP_SCAN_STARTED      0x01u
#define PHON_LEA_BASS_OP_ADD_SOURCE        0x02u
#define PHON_LEA_BASS_OP_MODIFY_SOURCE     0x03u
#define PHON_LEA_BASS_OP_SET_BCAST_CODE    0x04u
#define PHON_LEA_BASS_OP_REMOVE_SOURCE     0x05u

/* =========================================================================
 * BTstack ATT Profile Database Export
 * ========================================================================= */

extern const uint8_t  phon_lea_att_profile_db[];
extern const uint16_t phon_lea_att_profile_db_len;

/* =========================================================================
 * CSIS Crypto Helpers (BT-SIG CSIS v1.0 §4.3 - §4.7)
 * ========================================================================= */

void phon_lea_csis_s1(const uint8_t *m, size_t m_len, uint8_t out16[16]);
void phon_lea_csis_k1(const uint8_t n[16], const uint8_t salt[16],
                      const uint8_t *p, size_t p_len, uint8_t out16[16]);
void phon_lea_csis_sef(const uint8_t k_msb[16], const uint8_t sirk_msb[16],
                       uint8_t out_enc_msb[16]);
void phon_lea_csis_generate_rsi(const uint8_t sirk_msb[16],
                                const uint8_t prand3_lsb[3],
                                uint8_t out_rsi6[6]);
bool phon_lea_csis_verify_rsi(const uint8_t sirk_msb[16], const uint8_t rsi6[6]);

/* =========================================================================
 * Extended Advertising Builder & BASE (0x1851) Parser
 * ========================================================================= */

uint16_t phon_lea_build_ext_adv_data(const char *device_name,
                                     const uint8_t rsi6[6],
                                     bool targeted,
                                     bool discoverable,
                                     uint16_t sink_ctx,
                                     uint16_t src_ctx,
                                     uint16_t tmap_role,
                                     uint8_t *out,
                                     uint16_t out_cap);

#define PHON_LEA_BASE_MAX_SUBGROUPS 2u
#define PHON_LEA_BASE_MAX_BIS       4u
#define PHON_LEA_BASE_MAX_META      32u

typedef struct {
    uint8_t  bis_index;
    uint32_t audio_loc;
} phon_lea_base_bis_t;

typedef struct {
    uint8_t             num_bis;
    uint8_t             codec_id[5];
    uint32_t            sr_hz;
    uint8_t             frame_dms;
    uint16_t            octets;
    uint8_t             blocks_per_sdu;
    uint32_t            audio_loc;
    uint8_t             metadata_len;
    uint8_t             metadata[PHON_LEA_BASE_MAX_META];
    phon_lea_base_bis_t bis[PHON_LEA_BASE_MAX_BIS];
} phon_lea_base_subgroup_t;

typedef struct {
    uint32_t                 presentation_delay_us;
    uint8_t                  num_subgroups;
    phon_lea_base_subgroup_t subgroups[PHON_LEA_BASE_MAX_SUBGROUPS];
} phon_lea_base_info_t;

/* Parses BAP Basic Audio Announcement BASE payload (starting at Presentation_Delay[3]). */
bool phon_lea_base_parse(const uint8_t *data, uint16_t len, phon_lea_base_info_t *out);

/* =========================================================================
 * LE Audio GATT Server State Machine
 * ========================================================================= */

typedef struct {
    uint8_t  ase_id;
    bool     is_source;
    uint8_t  state;
    uint8_t  target_latency;
    uint8_t  target_phy;
    uint8_t  codec_id[5];
    uint8_t  codec_cfg_len;
    uint8_t  codec_cfg[PHON_LEA_MAX_CODEC_CFG_LEN];
    uint32_t sample_rate_hz;
    uint8_t  frame_dms;
    uint16_t octets_per_frame;
    uint8_t  blocks_per_sdu;
    uint32_t audio_loc;
    uint8_t  cig_id;
    uint8_t  cis_id;
    uint16_t cis_hdl;
    uint32_t sdu_interval_us;
    uint8_t  framing;
    uint8_t  phy;
    uint16_t max_sdu;
    uint8_t  rtn;
    uint16_t max_latency_ms;
    uint32_t pres_delay_us;
    uint8_t  metadata_len;
    uint8_t  metadata[PHON_LEA_MAX_META_LEN];
} phon_lea_ase_t;

typedef struct {
    uint8_t  opcode;
    uint8_t  source_id;
    uint8_t  addr_type;
    uint8_t  addr[6];
    uint8_t  adv_sid;
    uint32_t broadcast_id;
    uint8_t  pa_sync;
    uint16_t pa_interval;
    uint8_t  num_subgroups;
    uint32_t bis_sync;
    uint8_t  broadcast_code[16];
    uint8_t  metadata_len;
    uint8_t  metadata[PHON_LEA_MAX_META_LEN];
} phon_lea_bass_event_t;

typedef struct {
    bool (*get_ltk)(void *user, uint16_t con_hdl, uint8_t out_ltk_msb[16]);
    void (*on_ascs_event)(void *user, uint16_t con_hdl, uint8_t ase_id,
                          uint8_t evt_type, uint8_t status,
                          const uint8_t *meta, uint8_t meta_len);
    void (*on_vcs_change)(void *user, uint16_t con_hdl,
                          uint8_t volume, uint8_t change_cnt, uint8_t mute);
    void (*on_mics_change)(void *user, uint16_t con_hdl, uint8_t mute);
    void (*on_bass_cp)(void *user, uint16_t con_hdl,
                       uint8_t opcode, const phon_lea_bass_event_t *evt);
    void (*request_notify)(void *user, uint16_t con_hdl);
} phon_lea_server_cbs_t;

typedef struct {
    bool     used;
    uint8_t  cig_id;
    uint8_t  cis_id;
    uint16_t cis_hdl;
} phon_lea_cis_entry_t;

typedef struct {
    bool                 active;
    uint16_t             con_hdl;
    uint8_t              client_sup_feat;
    uint16_t             ccc[PHON_LEA_NUM_CCCS];
    uint32_t             pending_notify_mask;
    uint8_t              ascs_cp_rsp_len;
    uint8_t              ascs_cp_rsp[PHON_LEA_MAX_CP_RSP_LEN];
    phon_lea_ase_t       ases[PHON_LEA_NUM_ASES];
    phon_lea_cis_entry_t active_cis[PHON_LEA_MAX_CIS_PER_CONN];
} phon_lea_conn_t;

typedef struct {
    bool     active;
    uint8_t  source_id;
    uint8_t  addr_type;
    uint8_t  addr[6];
    uint8_t  adv_sid;
    uint32_t broadcast_id;
    uint8_t  pa_sync_state;
    uint8_t  big_enc;
    uint32_t bis_sync_state;
    uint8_t  metadata_len;
    uint8_t  metadata[PHON_LEA_MAX_META_LEN];
} phon_lea_bass_state_t;

typedef struct {
    phon_lea_server_cbs_t cbs;
    void                 *user;

    char     device_name[PHON_LEA_MAX_NAME_LEN + 1u];
    uint8_t  device_name_len;
    char     fw_rev[PHON_LEA_MAX_FW_REV_LEN + 1u];
    uint8_t  fw_rev_len;
    bool     pnp_override;
    uint8_t  pnp_id[7];

    uint8_t  sirk_msb[16];
    bool     sirk_encrypted;
    uint8_t  csis_size;
    uint8_t  csis_rank;
    uint8_t  csis_lock;
    uint16_t csis_lock_owner;

    uint32_t sink_loc;
    uint32_t src_loc;
    uint16_t avail_sink_ctx;
    uint16_t avail_src_ctx;
    uint16_t sup_sink_ctx;
    uint16_t sup_src_ctx;

    uint8_t  battery_pct;
    uint8_t  vcs_vol;
    uint8_t  vcs_mute;
    uint8_t  vcs_change_cnt;
    uint8_t  vcs_flags;
    uint8_t  mics_mute;

    phon_lea_bass_state_t bass;
    phon_lea_conn_t       conns[PHON_LEA_MAX_CONNS];
} phon_lea_server_t;

void phon_lea_server_init(phon_lea_server_t *srv,
                          const phon_lea_server_cbs_t *cbs, void *user);
void phon_lea_server_set_device_name(phon_lea_server_t *srv,
                                     const char *name, uint8_t len);
void phon_lea_server_set_fw_version(phon_lea_server_t *srv, const char *fw_rev);
void phon_lea_server_set_pnp_id(phon_lea_server_t *srv, bool enabled,
                                uint8_t vendor_id_source, uint16_t vendor_id,
                                uint16_t product_id, uint16_t version);
void phon_lea_server_set_sirk(phon_lea_server_t *srv,
                              const uint8_t sirk_msb[16], bool encrypted);
void phon_lea_server_set_pacs_locations(phon_lea_server_t *srv,
                                        uint32_t sink_loc, uint32_t src_loc);
void phon_lea_server_set_pacs_contexts(phon_lea_server_t *srv,
                                       uint16_t avail_sink, uint16_t avail_src,
                                       uint16_t sup_sink, uint16_t sup_src);
void phon_lea_server_set_battery(phon_lea_server_t *srv,
                                 uint16_t con_hdl, uint8_t pct);
void phon_lea_server_set_volume(phon_lea_server_t *srv,
                                uint16_t con_hdl, uint8_t vol, uint8_t mute);
void phon_lea_server_set_bass_state(phon_lea_server_t *srv,
                                    uint8_t pa_sync_state,
                                    uint8_t big_enc,
                                    uint32_t bis_sync_state);

void phon_lea_server_on_connect(phon_lea_server_t *srv, uint16_t con_hdl);
void phon_lea_server_on_disconnect(phon_lea_server_t *srv, uint16_t con_hdl);
void phon_lea_server_on_cis_established(phon_lea_server_t *srv,
                                        uint16_t con_hdl,
                                        uint8_t cig_id, uint8_t cis_id,
                                        uint16_t cis_hdl);
void phon_lea_server_on_cis_disconnected(phon_lea_server_t *srv,
                                         uint16_t cis_hdl);

uint16_t phon_lea_server_att_read(phon_lea_server_t *srv, uint16_t con_hdl,
                                  uint16_t att_hdl, uint16_t offset,
                                  uint8_t *buf, uint16_t buf_cap);
int phon_lea_server_att_write(phon_lea_server_t *srv, uint16_t con_hdl,
                              uint16_t att_hdl, const uint8_t *buf, uint16_t len);
bool phon_lea_server_pop_notification(phon_lea_server_t *srv, uint16_t con_hdl,
                                      uint16_t *out_att_hdl,
                                      uint8_t *out_buf, uint16_t out_cap,
                                      uint16_t *out_len);
bool phon_lea_server_has_pending_notifications(const phon_lea_server_t *srv,
                                               uint16_t con_hdl);
bool phon_lea_server_bind_cis_handle(phon_lea_server_t *srv, uint16_t con_hdl,
                                     uint8_t cig_id, uint8_t cis_id,
                                     uint16_t cis_hdl);

const phon_lea_ase_t *phon_lea_server_get_ase(const phon_lea_server_t *srv,
                                              uint16_t con_hdl, uint8_t ase_id);
bool phon_lea_server_find_source_ase_by_cis(const phon_lea_server_t *srv,
                                            uint16_t cis_hdl,
                                            uint16_t *out_con_hdl,
                                            uint8_t *out_ase_id);
bool phon_lea_server_is_sink_ase_streaming(const phon_lea_server_t *srv,
                                           uint8_t ase_id);
bool phon_lea_server_is_ascs_connected(const phon_lea_server_t *srv,
                                       uint16_t con_hdl);

#ifdef __cplusplus
}
#endif

#endif /* PHON_UTIL_LE_AUDIO_PROFILE_H */
