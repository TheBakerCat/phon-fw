/*
 * platform/br50/open_le_audio_profile_bridge.c
 *
 * Wave 8 (Layer B): Open C11 BR50 LE Audio Profile Bridge replacing closed
 * JieLi le_audio_profile.a (41 members -> 0) atop portable Layer A
 * (platform/common_util/src/le_audio_{services,gatt_db}.c).
 *
 * Implements:
 *   - 6 btstack.a ISO/ADV integration entry points (hci_iso_init,
 *     hci_iso_event_handler, handle_iso_command_complete_event,
 *     hci_iso_handle_command_status_event, hci_iso_packet_handler,
 *     weak set_address_for_adv_handle)
 *   - Unicast GATT/ASCS/PACS/CSIS/VCS/MICS/BAS APIs & ABI-pinned ASE views
 *   - Auracast Sink & BASS (0x184F) controller orchestration
 *   - Thread-safe app_core -> btstack run-loop notification pump
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/util/le_audio_profile.h"
#include "phon/util/bits.h"
#include "lea_audio.h"
#include "phon/hal/bt_radio.h"
#include "phon/hal/types.h"
#include "phon/board/descriptor.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "app_config.h"
#include "app_ble_spp_api.h"
#include "btctrler/ble/hci_ll.h"
#include "btstack/bluetooth.h"
#include "btstack/le/att.h"
#include "btstack/le/auracast_sink_api.h"
#include "btstack/le/ble_api.h"
#include "btstack/le/le_user.h"
#include "btstack/le/sm.h"
#include "system/includes.h"

/* =========================================================================
 * External SDK & Application Hooks
 * ========================================================================= */

typedef struct {
    void *next;
    void (*callback)(void *priv);
    void *priv;
} phon_run_loop_reg_t;

typedef struct {
    void *next;
    void (*callback)(void *context);
    void *context;
} phon_can_send_reg_t;

extern void stack_run_loop_register(phon_run_loop_reg_t *reg,
                                    void (*callback)(void *priv), void *priv);
extern void stack_run_loop_resume(void);
extern void att_server_register_can_send_now_callback(phon_can_send_reg_t *reg,
                                                     uint16_t con_handle);
extern uint8_t sm_get_ltk(uint16_t con_handle, uint8_t *ltk);
extern void sm_set_master_request_pair(int enable);
extern void sm_allow_ltk_reconstruction_without_le_device_db_entry(int allow);
extern void sm_add_event_handler(void *callback_handler);
extern void sm_just_works_confirm(uint16_t con_handle);
extern void sm_numeric_comparison_confirm(uint16_t con_handle);
extern void sm_passkey_input(uint16_t con_handle, uint32_t passkey);
extern void att_set_le_audio_profile_db(const uint8_t *db);
extern void att_set_handler_db(const uint8_t *db);
extern int  app_ble_adv_handle_get(void *_hdl);
extern void set_address_for_adv_handle(uint8_t adv_handle, uint8_t *addr);
extern void get_random_number(u8 *ptr, u8 len);
extern void hci_iso_receive_callback_register_for_bis(
    void (*callback)(uint8_t *packet, uint16_t size));

/* Unicast callbacks in platform/br50/lea_unicast.c & hal_ble_gatt.c */
extern bool phon_br50_ble_is_control_con_handle(uint16_t con_handle);
extern const u8 *phon_br50_bt_get_lea_mac(void);
extern void *le_hci_connection_for_handle(u16 con_handle);
extern void *ll_cis_by_handle(u16 handle);
typedef void (*phon_iso_rx_cb_t)(uint8_t packet_type, uint16_t channel,
                                 uint8_t *packet, uint16_t size);
static phon_iso_rx_cb_t g_unicast_iso_rx_cb;

static bool                g_lea_pnp_override;
static uint8_t             g_lea_pnp_src = 0x01u;
static uint16_t            g_lea_pnp_vid;
static uint16_t            g_lea_pnp_pid;
static uint16_t            g_lea_pnp_ver;

void phon_open_lea_register_iso_rx_cb(phon_iso_rx_cb_t cb)
{
    g_unicast_iso_rx_cb = cb;
}
extern u8   le_audio_get_user_sirk(u8 *sirk);
extern void le_audio_adv_open_success(void *le_audio_ble_hdl, u8 *addr);
extern u8   le_audio_need_requesting_phone_connection(void) __attribute__((weak));
extern void le_audio_profile_event_to_user(u16 type, u8 *data, u16 len);
extern void lea_profile_set_unicast_lc3_decoder_param(void *lc3_info);
extern void lea_profile_ase_codec_configure_status(u16 con_hdl, u8 flag, u8 *param);
extern void lea_profile_ase_qos_configure_status(u16 con_hdl, u8 flag, u8 *param) __attribute__((weak));
extern void lea_profile_ase_enable_status(u16 con_hdl, u8 flag, u8 *param);
extern void lea_profile_ase_disable_status(u16 con_hdl, u8 flag, u8 *param);
extern void lea_profile_stop_unicast_lc3_encoder(void);

/* =========================================================================
 * ABI-Exact ASCS Mirror Layout (verified by lea_unicast.c & lea_mic.c)
 * ========================================================================= */

typedef struct {
    uint8_t  hdr[8];          /* 0x00..0x07 */
    uint32_t state;           /* 0x08 */
    uint8_t  codec_cfg[0x24]; /* 0x0C..0x2F (returned by ascs_server_get_codec_configuration) */
    uint32_t sr_idx;          /* 0x30 (cfg + 0x24) */
    uint32_t fd_idx;          /* 0x34 (cfg + 0x28) */
    uint32_t audio_loc;       /* 0x38 (cfg + 0x2C) */
    uint16_t octets;          /* 0x3C (cfg + 0x30) */
    uint16_t pad_3e;          /* 0x3E..0x3F */
    uint8_t  cig_id;          /* 0x40 */
    uint8_t  cis_id;          /* 0x41 */
    uint8_t  pad_42[2];       /* 0x42..0x43 */
} phon_br50_ase_abi_t;

#define PHON_OFFSETOF(T, M) __builtin_offsetof(T, M)
_Static_assert(PHON_OFFSETOF(phon_br50_ase_abi_t, state) == 0x08u,
               "ase ABI state offset mismatch");
_Static_assert(PHON_OFFSETOF(phon_br50_ase_abi_t, codec_cfg) == 0x0Cu,
               "ase ABI codec_cfg offset mismatch");
_Static_assert(PHON_OFFSETOF(phon_br50_ase_abi_t, codec_cfg) + 0x24u ==
                   PHON_OFFSETOF(phon_br50_ase_abi_t, sr_idx),
               "ase ABI sr_idx offset mismatch");
_Static_assert(PHON_OFFSETOF(phon_br50_ase_abi_t, codec_cfg) + 0x28u ==
                   PHON_OFFSETOF(phon_br50_ase_abi_t, fd_idx),
               "ase ABI fd_idx offset mismatch");
_Static_assert(PHON_OFFSETOF(phon_br50_ase_abi_t, codec_cfg) + 0x2Cu ==
                   PHON_OFFSETOF(phon_br50_ase_abi_t, audio_loc),
               "ase ABI audio_loc offset mismatch");
_Static_assert(PHON_OFFSETOF(phon_br50_ase_abi_t, codec_cfg) + 0x30u ==
                   PHON_OFFSETOF(phon_br50_ase_abi_t, octets),
               "ase ABI octets offset mismatch");
_Static_assert(PHON_OFFSETOF(phon_br50_ase_abi_t, cig_id) == 0x40u,
               "ase ABI cig_id offset mismatch");
_Static_assert(PHON_OFFSETOF(phon_br50_ase_abi_t, cis_id) == 0x41u,
               "ase ABI cis_id offset mismatch");
#undef PHON_OFFSETOF

/* =========================================================================
 * HCI Constants & Static Command Staging
 * ========================================================================= */

#define PHON_HCI_EVT_DISCONN_COMPLETE      0x05u
#define PHON_HCI_EVT_CMD_COMPLETE          0x0Eu
#define PHON_HCI_EVT_CMD_STATUS            0x0Fu
#define PHON_HCI_EVT_LE_META               0x3Eu

#define PHON_HCI_LE_EXT_ADV_REPORT         0x0Du
#define PHON_HCI_LE_PA_SYNC_ESTABLISHED    0x0Eu
#define PHON_HCI_LE_PA_REPORT              0x0Fu
#define PHON_HCI_LE_PA_SYNC_LOST           0x10u
#define PHON_HCI_LE_ADV_SET_TERMINATED     0x12u
#define PHON_HCI_LE_CIS_ESTABLISHED        0x19u
#define PHON_HCI_LE_CIS_REQUEST            0x1Au
#define PHON_HCI_LE_BIG_SYNC_ESTABLISHED   0x1Du
#define PHON_HCI_LE_BIG_SYNC_LOST          0x1Eu
#define PHON_HCI_LE_BIGINFO_ADV_REPORT     0x22u

#define PHON_HCI_OP_LE_PA_CREATE_SYNC      0x2044u
#define PHON_HCI_OP_LE_BIG_CREATE_SYNC     0x206Bu

#define PHON_LEA_CIS_MAP_CAP               8u
#define PHON_LEA_MAX_STAGED_ASCS           4u
#define PHON_LEA_NTF_BUF_CAP               96u

typedef struct {
    bool     used;
    uint16_t acl_hdl;
    uint16_t cis_hdl;
    uint8_t  cig_id;
    uint8_t  cis_id;
} phon_cis_map_entry_t;

typedef struct {
    bool     valid;
    uint16_t con_hdl;
    uint8_t  ase_id;
    uint8_t  evt_type;
    uint8_t  status;
    bool     is_sink;
    uint16_t sample_rate_hz;
    uint8_t  frame_dms;
    uint16_t octets_per_frame;
    uint8_t  num_channels;
} phon_staged_ascs_t;

typedef struct {
    bool     valid;
    uint16_t con_hdl;
    uint8_t  vol;
    uint8_t  cnt;
    uint8_t  mute;
} phon_staged_vcs_t;

typedef struct {
    bool     valid;
    uint16_t con_hdl;
    uint8_t  mute;
} phon_staged_mics_t;

typedef struct {
    bool                  valid;
    uint8_t               opcode;
    phon_lea_bass_event_t evt;
} phon_staged_bass_t;

/* =========================================================================
 * Bridge State (Guarded by g_lea_bridge_lock where cross-task accessed)
 * ========================================================================= */

static DEFINE_SPINLOCK(g_lea_bridge_lock);

static phon_lea_server_t   g_lea_srv;
static bool                g_srv_initialized;
static phon_br50_ase_abi_t g_ase_abi[PHON_LEA_MAX_CONNS][PHON_LEA_NUM_ASES];
static phon_cis_map_entry_t g_cis_map[PHON_LEA_CIS_MAP_CAP];

static void               *g_lea_ble_hdl;
static const uint8_t      *g_user_profile_db;
static uint16_t            g_lea_con_hdl;
static uint8_t             g_lea_adv_discoverable = 1u;
static uint8_t             g_lea_request_conn_flag;

static phon_run_loop_reg_t g_notify_loop;
static bool                g_run_loop_registered;
static bool                g_notify_pending;
static phon_can_send_reg_t g_can_send_reg[PHON_LEA_MAX_CONNS];
static bool                g_can_send_armed[PHON_LEA_MAX_CONNS];
static uint8_t             g_can_send_depth;

/* Staged events populated inside phon_lea_server_att_write and dispatched unlocked. */
static phon_staged_ascs_t  g_stage_ascs[PHON_LEA_MAX_STAGED_ASCS];
static uint8_t             g_stage_ascs_n;
static phon_staged_vcs_t   g_stage_vcs;
static phon_staged_mics_t  g_stage_mics;
static phon_staged_bass_t  g_stage_bass;

/* Static HCI command payload buffers (btctrler queues raw pointers asynchronously). */
static uint8_t                     g_cis_accept_cmd[4][2];
static uint8_t                     g_cis_accept_cmd_idx;
static le_ext_scan_param_lite_t    g_ext_scan_param_cmd;
static struct __ext_scan_enable    g_ext_scan_enable_cmd;
static struct __periodic_creat_sync g_pa_create_sync_cmd;
static le_big_create_sync_lite_t   g_big_create_sync_cmd;
static le_big_terminate_sync_t     g_big_term_sync_cmd;
static uint8_t                     g_bis_iso_dp_cmd[2][13];

/* Auracast Sink & BASS state (runs on btstack / app_core cleanly). */
static auracast_sink_event_callback_t    g_auracast_cb;
static le_audio_bass_server_event_callback_t g_bass_cb;
static auracast_sink_source_info_t       g_auracast_src;
static auracast_sink_scan_state_t        g_auracast_scan_state;
static auracast_sink_big_state_t         g_auracast_big_state;
static bool                              g_auracast_inited;
static bool                              g_auracast_has_src;
static bool                              g_auracast_has_bcast_code;
static uint8_t                           g_auracast_bcast_code[16];
static uint16_t                          g_auracast_pa_sync_hdl = 0xFFFFu;
static bool                              g_auracast_big_sync_pending;
static bool                              g_auracast_biginfo_valid;
static bool                              g_auracast_big_active;

/* =========================================================================
 * Internal Helpers
 * ========================================================================= */

static uint32_t phon_sr_hz_to_idx(uint32_t sr_hz)
{
    switch (sr_hz) {
    case 8000u:  return 1u;
    case 11025u: return 2u;
    case 16000u: return 3u;
    case 22050u: return 4u;
    case 24000u: return 5u;
    case 32000u: return 6u;
    case 44100u: return 7u;
    case 48000u: return 8u;
    default:     return 0u;
    }
}

static uint32_t phon_frame_dms_to_idx(uint8_t dms)
{
    return (dms == 75u) ? 0u : 1u;
}

static uint16_t phon_lc3_samples_per_frame(uint32_t sr_hz, uint8_t frame_dms)
{
    return (uint16_t)((sr_hz * (uint32_t)frame_dms) / 10000u);
}

static void phon_sync_conn_ase_abi_locked(size_t conn_idx)
{
    const phon_lea_conn_t *conn = &g_lea_srv.conns[conn_idx];
    for (size_t a = 0u; a < PHON_LEA_NUM_ASES; ++a) {
        const phon_lea_ase_t *src = &conn->ases[a];
        phon_br50_ase_abi_t *dst = &g_ase_abi[conn_idx][a];
        dst->state = conn->active ? (uint32_t)src->state : 0u;
        memset(dst->codec_cfg, 0, sizeof(dst->codec_cfg));
        if (conn->active && src->codec_cfg_len > 0u) {
            const uint8_t copy_len = (src->codec_cfg_len <= sizeof(dst->codec_cfg))
                                         ? src->codec_cfg_len
                                         : (uint8_t)sizeof(dst->codec_cfg);
            memcpy(dst->codec_cfg, src->codec_cfg, copy_len);
        }
        dst->sr_idx    = phon_sr_hz_to_idx(src->sample_rate_hz);
        dst->fd_idx    = phon_frame_dms_to_idx(src->frame_dms);
        dst->audio_loc = src->audio_loc;
        dst->octets    = src->octets_per_frame;
        dst->cig_id    = conn->active ? src->cig_id : 0xFFu;
        dst->cis_id    = conn->active ? src->cis_id : 0xFFu;
    }
}

static void phon_sync_all_ase_abi_locked(void)
{
    for (size_t c = 0u; c < PHON_LEA_MAX_CONNS; ++c) {
        phon_sync_conn_ase_abi_locked(c);
    }
}

static int phon_find_conn_slot_locked(uint16_t con_hdl)
{
    if (con_hdl == 0u) {
        return -1;
    }
    for (size_t c = 0u; c < PHON_LEA_MAX_CONNS; ++c) {
        if (g_lea_srv.conns[c].active && g_lea_srv.conns[c].con_hdl == con_hdl) {
            return (int)c;
        }
    }
    return -1;
}

static void phon_lea_kick_btstack_if_needed(void)
{
    bool wake = false;
    spin_lock(&g_lea_bridge_lock);
    wake = g_notify_pending;
    spin_unlock(&g_lea_bridge_lock);
    if (wake && g_run_loop_registered) {
        stack_run_loop_resume();
    }
}

static bool phon_is_lea_acl_handle(uint16_t con_hdl)
{
    if (con_hdl == 0u || phon_br50_ble_is_control_con_handle(con_hdl)) {
        return false;
    }
    if (g_lea_ble_hdl != NULL && app_ble_get_hdl_con_handle(g_lea_ble_hdl) == con_hdl) {
        return true;
    }
    const uint8_t *conn = (const uint8_t *)le_hci_connection_for_handle(con_hdl);
    const u8 *lea_mac = phon_br50_bt_get_lea_mac();
    return (conn != NULL && lea_mac != NULL && memcmp(conn + 0x1cu, lea_mac, 6u) == 0);
}

/* =========================================================================
 * Layer A Server Callbacks (invoked synchronously under g_lea_bridge_lock)
 * ========================================================================= */

static bool phon_srv_get_ltk(void *user, uint16_t con_hdl, uint8_t out_ltk_msb[16])
{
    (void)user;
    if (con_hdl == 0u || out_ltk_msb == NULL) {
        return false;
    }
    memset(out_ltk_msb, 0, 16u);
    /* btstack.a(sm.c.o): sm_get_ltk returns 0 on success, non-zero (2) if no sm_connection. */
    if (sm_get_ltk(con_hdl, out_ltk_msb) != 0u) {
        return false;
    }
    uint8_t acc = 0u;
    for (size_t i = 0u; i < 16u; ++i) {
        acc |= out_ltk_msb[i];
    }
    return (acc != 0u);
}

static uint8_t phon_count_configured_sink_channels_locked(uint16_t con_hdl)
{
    uint8_t ch = 0u;
    for (uint8_t id = 1u; id <= 2u; ++id) {
        const phon_lea_ase_t *ase = phon_lea_server_get_ase(&g_lea_srv, con_hdl, id);
        if (ase != NULL && ase->state != PHON_LEA_ASE_STATE_IDLE &&
            ase->state != PHON_LEA_ASE_STATE_RELEASING) {
            if ((ase->audio_loc & 0x03u) == 0x03u) {
                return 2u;
            }
            ++ch;
        }
    }
    return (ch == 0u) ? 1u : ch;
}

static void phon_srv_on_ascs_event(void *user, uint16_t con_hdl, uint8_t ase_id,
                                   uint8_t evt_type, uint8_t status,
                                   const uint8_t *meta, uint8_t meta_len)
{
    (void)user;
    (void)meta;
    (void)meta_len;
    if (g_stage_ascs_n >= PHON_LEA_MAX_STAGED_ASCS) {
        return;
    }
    phon_staged_ascs_t *st = &g_stage_ascs[g_stage_ascs_n++];
    memset(st, 0, sizeof(*st));
    st->valid    = true;
    st->con_hdl  = con_hdl;
    st->ase_id   = ase_id;
    st->evt_type = evt_type;
    st->status   = status;

    const phon_lea_ase_t *ase = phon_lea_server_get_ase(&g_lea_srv, con_hdl, ase_id);
    if (ase != NULL) {
        st->is_sink = !ase->is_source;
        st->sample_rate_hz = (uint16_t)ase->sample_rate_hz;
        st->frame_dms = ase->frame_dms;
        st->octets_per_frame = ase->octets_per_frame;
        st->num_channels = phon_count_configured_sink_channels_locked(con_hdl);
    }
}

static void phon_srv_on_vcs_change(void *user, uint16_t con_hdl,
                                   uint8_t volume, uint8_t change_cnt, uint8_t mute)
{
    (void)user;
    g_stage_vcs.valid   = true;
    g_stage_vcs.con_hdl = con_hdl;
    g_stage_vcs.vol     = volume;
    g_stage_vcs.cnt     = change_cnt;
    g_stage_vcs.mute    = mute;
}

static void phon_srv_on_mics_change(void *user, uint16_t con_hdl, uint8_t mute)
{
    (void)user;
    g_stage_mics.valid   = true;
    g_stage_mics.con_hdl = con_hdl;
    g_stage_mics.mute    = mute;
}

static void phon_srv_on_bass_cp(void *user, uint16_t con_hdl,
                                uint8_t opcode, const phon_lea_bass_event_t *evt)
{
    (void)user;
    (void)con_hdl;
    g_stage_bass.valid  = true;
    g_stage_bass.opcode = opcode;
    if (evt != NULL) {
        g_stage_bass.evt = *evt;
    } else {
        memset(&g_stage_bass.evt, 0, sizeof(g_stage_bass.evt));
    }
}

static void phon_srv_request_notify(void *user, uint16_t con_hdl)
{
    (void)user;
    (void)con_hdl;
    /* Safe under g_lea_bridge_lock; actual stack_run_loop_resume() runs after unlock. */
    g_notify_pending = true;
}

static void phon_ensure_srv_initialized(void)
{
    bool need_init = false;
    spin_lock(&g_lea_bridge_lock);
    if (!g_srv_initialized) {
        need_init = true;
    }
    spin_unlock(&g_lea_bridge_lock);
    if (!need_init) {
        return;
    }

    uint8_t sirk[16];
    memset(sirk, 0, sizeof(sirk));
    (void)le_audio_get_user_sirk(sirk);

#ifndef PHON_BUILD_STR
#define PHON_BUILD_STR "dev"
#endif
    const char *fw = PHON_BUILD_STR;

    const phon_lea_server_cbs_t cbs = {
        .get_ltk        = phon_srv_get_ltk,
        .on_ascs_event  = phon_srv_on_ascs_event,
        .on_vcs_change  = phon_srv_on_vcs_change,
        .on_mics_change = phon_srv_on_mics_change,
        .on_bass_cp     = phon_srv_on_bass_cp,
        .request_notify = phon_srv_request_notify,
    };

    spin_lock(&g_lea_bridge_lock);
    if (!g_srv_initialized) {
        phon_lea_server_init(&g_lea_srv, &cbs, NULL);
        phon_lea_server_set_fw_version(&g_lea_srv, fw);
        if (g_lea_pnp_override) {
            phon_lea_server_set_pnp_id(&g_lea_srv, true, g_lea_pnp_src,
                                       g_lea_pnp_vid, g_lea_pnp_pid, g_lea_pnp_ver);
        }
        phon_lea_server_set_sirk(&g_lea_srv, sirk, true);
        phon_lea_server_set_volume(&g_lea_srv, 0u, 0x80u, 0u);
        phon_lea_server_set_pacs_locations(&g_lea_srv, 0x00000003u, 0x00000001u);
        phon_sync_all_ase_abi_locked();
        g_srv_initialized = true;
    }
    spin_unlock(&g_lea_bridge_lock);
}

void phon_open_lea_set_pnp_id(bool enabled, uint8_t vendor_id_source,
                              uint16_t vendor_id, uint16_t product_id, uint16_t version)
{
    spin_lock(&g_lea_bridge_lock);
    g_lea_pnp_override = enabled;
    g_lea_pnp_src      = vendor_id_source;
    g_lea_pnp_vid      = vendor_id;
    g_lea_pnp_pid      = product_id;
    g_lea_pnp_ver      = version;
    if (g_srv_initialized) {
        phon_lea_server_set_pnp_id(&g_lea_srv, enabled, vendor_id_source,
                                   vendor_id, product_id, version);
    }
    spin_unlock(&g_lea_bridge_lock);
}

/* =========================================================================
 * Thread-Safe btstack Notification Pump (runs strictly on btstack task)
 * ========================================================================= */

static void phon_lea_can_send_now_cb(void *context);

static void phon_arm_can_send_now(size_t slot, uint16_t con_hdl)
{
    g_can_send_reg[slot].next     = NULL;
    g_can_send_reg[slot].callback = phon_lea_can_send_now_cb;
    g_can_send_reg[slot].context  = (void *)(uintptr_t)con_hdl;
    att_server_register_can_send_now_callback(&g_can_send_reg[slot], con_hdl);
}

static void phon_lea_can_send_now_cb(void *context)
{
    const uint16_t con_hdl = (uint16_t)(uintptr_t)context;
    uint16_t att_hdl = 0u;
    uint16_t ntf_len = 0u;
    uint8_t  ntf_buf[PHON_LEA_NTF_BUF_CAP];
    bool     popped = false;
    bool     more   = false;
    bool     arm_now = false;
    bool     defer   = false;
    int      slot    = -1;

    ++g_can_send_depth;

    spin_lock(&g_lea_bridge_lock);
    slot = phon_find_conn_slot_locked(con_hdl);
    if (slot >= 0) {
        g_can_send_armed[slot] = false;
        popped = phon_lea_server_pop_notification(&g_lea_srv, con_hdl,
                                                  &att_hdl, ntf_buf,
                                                  (uint16_t)sizeof(ntf_buf), &ntf_len);
        more = phon_lea_server_has_pending_notifications(&g_lea_srv, con_hdl);
        if (more && !g_can_send_armed[slot]) {
            if (g_can_send_depth < 2u) {
                g_can_send_armed[slot] = true;
                arm_now = true;
            } else {
                g_notify_pending = true;
                defer = true;
            }
        }
    }
    spin_unlock(&g_lea_bridge_lock);

    if (popped) {
        (void)att_server_notify(con_hdl, att_hdl, ntf_buf, ntf_len);
    }
    if (arm_now && slot >= 0) {
        phon_arm_can_send_now((size_t)slot, con_hdl);
    } else if (defer && g_run_loop_registered) {
        stack_run_loop_resume();
    }

    --g_can_send_depth;
}

static void phon_lea_run_loop_cb(void *priv)
{
    (void)priv;
    uint16_t arm_con[PHON_LEA_MAX_CONNS] = { 0u, 0u };

    spin_lock(&g_lea_bridge_lock);
    g_notify_pending = false;
    for (size_t c = 0u; c < PHON_LEA_MAX_CONNS; ++c) {
        const uint16_t h = g_lea_srv.conns[c].con_hdl;
        if (g_lea_srv.conns[c].active && h != 0u && !g_can_send_armed[c] &&
            phon_lea_server_has_pending_notifications(&g_lea_srv, h)) {
            g_can_send_armed[c] = true;
            arm_con[c] = h;
        }
    }
    spin_unlock(&g_lea_bridge_lock);

    for (size_t c = 0u; c < PHON_LEA_MAX_CONNS; ++c) {
        if (arm_con[c] != 0u) {
            phon_arm_can_send_now(c, arm_con[c]);
        }
    }
}

/* =========================================================================
 * ATT Server Read & Write Callbacks
 * ========================================================================= */

static uint16_t phon_lea_att_read_cb(void *hdl, uint16_t con_handle,
                                     uint16_t attribute_handle, uint16_t offset,
                                     uint8_t *buffer, uint16_t buffer_size)
{
    (void)hdl;
    phon_ensure_srv_initialized();

    spin_lock(&g_lea_bridge_lock);
    if (con_handle != 0u && phon_find_conn_slot_locked(con_handle) < 0) {
        phon_lea_server_on_connect(&g_lea_srv, con_handle);
        if (g_lea_con_hdl == 0u) {
            g_lea_con_hdl = con_handle;
        }
        phon_sync_all_ase_abi_locked();
    }
    const uint16_t rc = phon_lea_server_att_read(&g_lea_srv, con_handle,
                                                 attribute_handle, offset,
                                                 buffer, buffer_size);
    spin_unlock(&g_lea_bridge_lock);
    return rc;
}

static void phon_dispatch_staged_events(const phon_staged_ascs_t ascs[], uint8_t ascs_n,
                                        const phon_staged_vcs_t *vcs,
                                        const phon_staged_mics_t *mics,
                                        const phon_staged_bass_t *bass)
{
    for (uint8_t i = 0u; i < ascs_n; ++i) {
        const phon_staged_ascs_t *e = &ascs[i];
        if (!e->valid) {
            continue;
        }
        switch (e->evt_type) {
        case PHON_LEA_ASCS_EVT_CODEC_CFG:
            if (e->is_sink && e->sample_rate_hz != 0u) {
                phon_lea_lc3_cfg_t lc3 = {
                    .sampling_frequency_hz    = e->sample_rate_hz,
                    .frame_duration           = e->frame_dms,
                    .number_samples_per_frame = phon_lc3_samples_per_frame(
                        e->sample_rate_hz, e->frame_dms),
                    .octets_per_frame         = e->octets_per_frame,
                    .num_bis                  = 0u,
                    .num_channels             = e->num_channels,
                };
                lea_profile_set_unicast_lc3_decoder_param(&lc3);
            }
            lea_profile_ase_codec_configure_status(e->con_hdl, e->status, NULL);
            break;
        case PHON_LEA_ASCS_EVT_QOS_CFG:
            if (lea_profile_ase_qos_configure_status != NULL) {
                lea_profile_ase_qos_configure_status(e->con_hdl, e->status, NULL);
            }
            break;
        case PHON_LEA_ASCS_EVT_ENABLE:
            lea_profile_ase_enable_status(e->con_hdl, e->status, NULL);
            break;
        case PHON_LEA_ASCS_EVT_DISABLE:
        case PHON_LEA_ASCS_EVT_RELEASE:
            lea_profile_ase_disable_status(e->con_hdl, e->status, NULL);
            if (!e->is_sink) {
                lea_profile_stop_unicast_lc3_encoder();
            }
            break;
        default:
            break;
        }
    }

    if (vcs->valid) {
        uint8_t pkt5[5] = {
            (uint8_t)(vcs->con_hdl & 0xFFu),
            (uint8_t)(vcs->con_hdl >> 8),
            vcs->vol, vcs->cnt, vcs->mute
        };
        le_audio_profile_event_to_user(0x00u, pkt5, (uint16_t)sizeof(pkt5));
    }

    if (mics->valid) {
        uint8_t pkt3[3] = {
            (uint8_t)(mics->con_hdl & 0xFFu),
            (uint8_t)(mics->con_hdl >> 8),
            mics->mute
        };
        le_audio_profile_event_to_user(0x02u, pkt3, (uint16_t)sizeof(pkt3));
    }

    if (bass->valid && g_bass_cb != NULL) {
        const phon_lea_bass_event_t *ev = &bass->evt;
        if (bass->opcode == PHON_LEA_BASS_OP_SCAN_STOPPED) {
            (void)g_bass_cb(BASS_SERVER_EVENT_SCAN_STOPPED, NULL, 0u);
        } else if (bass->opcode == PHON_LEA_BASS_OP_SCAN_STARTED) {
            (void)g_bass_cb(BASS_SERVER_EVENT_SCAN_STARTED, NULL, 0u);
        } else if (bass->opcode == PHON_LEA_BASS_OP_ADD_SOURCE ||
                   bass->opcode == PHON_LEA_BASS_OP_MODIFY_SOURCE) {
            struct le_audio_bass_add_source_info_t info;
            memset(&info, 0, sizeof(info));
            info.broadcast_id   = ev->broadcast_id;
            memcpy(info.address, ev->addr, 6u);
            info.source_id      = ev->source_id;
            info.sid            = ev->adv_sid;
            info.bis_sync_state = ev->bis_sync;
            info.pa_sync        = ev->pa_sync;
            const uint8_t b_evt = (bass->opcode == PHON_LEA_BASS_OP_ADD_SOURCE)
                                      ? BASS_SERVER_EVENT_SOURCE_ADDED
                                      : BASS_SERVER_EVENT_SOURCE_MODIFIED;
            (void)g_bass_cb(b_evt, (uint8_t *)&info, (uint16_t)sizeof(info));
        } else if (bass->opcode == PHON_LEA_BASS_OP_REMOVE_SOURCE) {
            uint8_t sid = ev->source_id;
            (void)g_bass_cb(BASS_SERVER_EVENT_SOURCE_DELETED, &sid, 1u);
        } else if (bass->opcode == PHON_LEA_BASS_OP_SET_BCAST_CODE) {
            uint8_t code_pkt[17];
            code_pkt[0] = ev->source_id;
            memcpy(&code_pkt[1], ev->broadcast_code, 16u);
            (void)g_bass_cb(BASS_SERVER_EVENT_BROADCAST_CODE, code_pkt, (uint16_t)sizeof(code_pkt));
        }
    }
}

static int phon_lea_att_write_cb(void *hdl, uint16_t con_handle,
                                 uint16_t attribute_handle, uint16_t transaction_mode,
                                 uint16_t offset, uint8_t *buffer, uint16_t buffer_size)
{
    (void)hdl;
    (void)transaction_mode;
    (void)offset;
    if (buffer == NULL || buffer_size == 0u) {
        return 0;
    }
    phon_ensure_srv_initialized();

    phon_staged_ascs_t ascs[PHON_LEA_MAX_STAGED_ASCS];
    uint8_t            ascs_n = 0u;
    phon_staged_vcs_t  vcs;
    phon_staged_mics_t mics;
    phon_staged_bass_t bass;
    memset(ascs, 0, sizeof(ascs));
    memset(&vcs, 0, sizeof(vcs));
    memset(&mics, 0, sizeof(mics));
    memset(&bass, 0, sizeof(bass));

    spin_lock(&g_lea_bridge_lock);
    if (con_handle != 0u && phon_find_conn_slot_locked(con_handle) < 0) {
        phon_lea_server_on_connect(&g_lea_srv, con_handle);
        if (g_lea_con_hdl == 0u) {
            g_lea_con_hdl = con_handle;
        }
    }
    g_stage_ascs_n     = 0u;
    g_stage_vcs.valid  = false;
    g_stage_mics.valid = false;
    g_stage_bass.valid = false;

    const int rc = phon_lea_server_att_write(&g_lea_srv, con_handle,
                                             attribute_handle, buffer, buffer_size);
    phon_sync_all_ase_abi_locked();

    ascs_n = g_stage_ascs_n;
    for (uint8_t i = 0u; i < ascs_n && i < PHON_LEA_MAX_STAGED_ASCS; ++i) {
        ascs[i] = g_stage_ascs[i];
    }
    vcs  = g_stage_vcs;
    mics = g_stage_mics;
    bass = g_stage_bass;

    g_stage_ascs_n     = 0u;
    g_stage_vcs.valid  = false;
    g_stage_mics.valid = false;
    g_stage_bass.valid = false;
    spin_unlock(&g_lea_bridge_lock);

    phon_dispatch_staged_events(ascs, ascs_n, &vcs, &mics, &bass);
    phon_lea_kick_btstack_if_needed();
    return rc;
}

/* =========================================================================
 * Auracast Sink HCI Helpers
 * ========================================================================= */

static void phon_auracast_setup_bis_datapaths(uint8_t num_bis, const uint16_t *handles)
{
    const uint8_t n = (num_bis <= 2u) ? num_bis : 2u;
    for (uint8_t i = 0u; i < n; ++i) {
        const uint16_t h = handles[i];
        if (h == 0u) {
            continue;
        }
        uint8_t *dp = g_bis_iso_dp_cmd[i];
        memset(dp, 0, 13u);
        dp[0]  = (uint8_t)(h & 0xFFu);
        dp[1]  = (uint8_t)(h >> 8);
        dp[2]  = 0x01u; /* Controller -> Host output */
        dp[3]  = 0x00u; /* Data_Path_ID = HCI */
        dp[10] = 0x04u;
        ll_hci_setup_iso_data_path(dp, 13u);
    }
}

static void phon_auracast_try_issue_big_sync(void)
{
    if (!g_auracast_big_sync_pending || !g_auracast_biginfo_valid ||
        g_auracast_pa_sync_hdl == 0xFFFFu) {
        return;
    }
    if (g_auracast_src.enc != 0u && !g_auracast_has_bcast_code) {
        return;
    }

    uint8_t n_bis = (g_auracast_src.Num_BIS > 0u && g_auracast_src.Num_BIS <= 2u)
                        ? g_auracast_src.Num_BIS
                        : 2u;

    memset(&g_big_create_sync_cmd, 0, sizeof(g_big_create_sync_cmd));
    g_big_create_sync_cmd.BIG_Handle       = g_auracast_src.BIG_Handle;
    g_big_create_sync_cmd.Sync_Handle      = g_auracast_pa_sync_hdl;
    g_big_create_sync_cmd.Encryption       = (g_auracast_src.enc != 0u) ? 1u : 0u;
    if (g_big_create_sync_cmd.Encryption != 0u) {
        memcpy(g_big_create_sync_cmd.Broadcast_Code, g_auracast_bcast_code, 16u);
    }
    g_big_create_sync_cmd.MSE              = 0u;
    g_big_create_sync_cmd.BIG_Sync_Timeout = 0x01F4u; /* 5000 ms */
    g_big_create_sync_cmd.Num_BIS          = n_bis;
    for (uint8_t i = 0u; i < n_bis; ++i) {
        g_big_create_sync_cmd.BIS[i] = (g_auracast_src.BIS[i] != 0u)
                                           ? g_auracast_src.BIS[i]
                                           : (uint8_t)(i + 1u);
    }

    g_auracast_big_state = SINK_BIG_STATE_BIG_TRY_SYNC;
    const size_t cmd_len = offsetof(le_big_create_sync_lite_t, BIS) + n_bis;
    ll_hci_big_create_sync((uint8_t *)&g_big_create_sync_cmd, cmd_len);
}

static bool phon_parse_ext_adv_bcast_source(const uint8_t *ad, uint8_t ad_len,
                                            uint32_t *out_bcast_id,
                                            char out_name[33], bool *out_has_name)
{
    bool found_bcast = false;
    *out_bcast_id = 0u;
    *out_has_name = false;
    out_name[0] = '\0';

    uint8_t pos = 0u;
    while (pos < ad_len) {
        const uint8_t len = ad[pos];
        if (len == 0u || (uint16_t)pos + 1u + len > ad_len) {
            break;
        }
        const uint8_t type = ad[pos + 1u];
        const uint8_t *val = &ad[pos + 2u];
        const uint8_t vlen = (uint8_t)(len - 1u);

        if (type == 0x16u && vlen >= 5u && val[0] == 0x52u && val[1] == 0x18u) {
            *out_bcast_id = (uint32_t)val[2] | ((uint32_t)val[3] << 8) | ((uint32_t)val[4] << 16);
            found_bcast = true;
        } else if (type == 0x30u || (type == 0x09u && !*out_has_name) ||
                   (type == 0x08u && !*out_has_name)) {
            const uint8_t cpy = (vlen <= 32u) ? vlen : 32u;
            if (cpy > 0u) {
                memcpy(out_name, val, cpy);
            }
            out_name[cpy] = '\0';
            *out_has_name = (type == 0x30u || type == 0x09u || cpy > 0u);
        }
        pos = (uint8_t)(pos + 1u + len);
    }
    return found_bcast;
}

static void phon_handle_ext_adv_report(const uint8_t *packet, uint16_t size)
{
    if (g_auracast_scan_state == SINK_SCAN_STATE_IDLE || size < 4u) {
        return;
    }
    const uint8_t num_reports = packet[3];
    uint16_t off = 4u;
    for (uint8_t r = 0u; r < num_reports; ++r) {
        if ((uint16_t)(off + 24u) > size) {
            break;
        }
        const uint8_t addr_type  = packet[off + 2u];
        const uint8_t *addr      = &packet[off + 3u];
        const uint8_t sid        = packet[off + 11u];
        const uint16_t pa_int    = phon_le16_read(&packet[off + 14u]);
        const uint8_t data_len   = packet[off + 23u];
        const uint8_t *ad        = &packet[off + 24u];
        if ((uint16_t)(off + 24u + data_len) > size) {
            break;
        }
        off = (uint16_t)(off + 24u + data_len);

        uint32_t bcast_id = 0u;
        char name[33];
        bool has_name = false;
        if (pa_int != 0u &&
            phon_parse_ext_adv_bcast_source(ad, data_len, &bcast_id, name, &has_name)) {
            memset(&g_auracast_src, 0, sizeof(g_auracast_src));
            memcpy(g_auracast_src.source_mac_addr, addr, 6u);
            g_auracast_src.Address_Type    = addr_type;
            g_auracast_src.Advertising_SID = sid;
            g_auracast_src.broadcast_id    = bcast_id;
            memcpy(g_auracast_src.broadcast_name, name, sizeof(name));
            g_auracast_src.sample_rate    = 48000;
            g_auracast_src.bit_rate       = 96000;
            g_auracast_src.frame_duration = FRAME_DURATION_10;
            g_auracast_src.sdu_period     = 10000;
            g_auracast_src.frame_len      = 120;
            g_auracast_src.Num_BIS        = 2u;
            g_auracast_src.BIS[0]         = 1u;
            g_auracast_src.BIS[1]         = 2u;
            g_auracast_has_src            = true;
            g_auracast_scan_state         = SINK_SCAN_STATE_EXT_REPORTED;

            if (g_auracast_cb != NULL) {
                g_auracast_cb(AURACAST_SINK_SOURCE_INFO_REPORT_EVENT,
                              (uint8_t *)&g_auracast_src,
                              (uint16_t)sizeof(g_auracast_src));
            }
            return;
        }
    }
}

static void phon_handle_pa_report(const uint8_t *packet, uint16_t size)
{
    if (size < 10u) {
        return;
    }
    const uint16_t sync_hdl = phon_le16_read(&packet[3]);
    if (sync_hdl != g_auracast_pa_sync_hdl) {
        return;
    }
    const uint8_t data_status = packet[8];
    const uint8_t data_len    = packet[9];
    if (data_status != 0u || (uint16_t)(10u + data_len) > size) {
        return;
    }

    const uint8_t *ad = &packet[10];
    uint8_t pos = 0u;
    while (pos < data_len) {
        const uint8_t len = ad[pos];
        if (len == 0u || (uint16_t)pos + 1u + len > data_len) {
            break;
        }
        const uint8_t type = ad[pos + 1u];
        const uint8_t *val = &ad[pos + 2u];
        const uint8_t vlen = (uint8_t)(len - 1u);
        if (type == 0x16u && vlen >= 6u && val[0] == 0x51u && val[1] == 0x18u) {
            phon_lea_base_info_t base;
            if (phon_lea_base_parse(&val[2], (uint16_t)(vlen - 2u), &base) &&
                base.num_subgroups > 0u) {
                const phon_lea_base_subgroup_t *sg = &base.subgroups[0];
                const uint8_t dms = (sg->frame_dms == 75u) ? 75u : 100u;
                g_auracast_src.presentation_delay_us = base.presentation_delay_us;
                if (sg->sr_hz != 0u) {
                    g_auracast_src.sample_rate = (int)sg->sr_hz;
                }
                g_auracast_src.frame_duration =
                    (dms == 75u) ? FRAME_DURATION_7_5 : FRAME_DURATION_10;
                g_auracast_src.sdu_period = (dms == 75u) ? 7500 : 10000;
                if (sg->octets != 0u) {
                    g_auracast_src.frame_len = (s16)sg->octets;
                    g_auracast_src.bit_rate  = (int)(((uint32_t)sg->octets * 80000u) / dms);
                }
                if (sg->num_bis > 0u) {
                    const uint8_t nb = (sg->num_bis <= 8u) ? sg->num_bis : 8u;
                    g_auracast_src.Num_BIS = nb;
                    for (uint8_t i = 0u; i < nb; ++i) {
                        g_auracast_src.BIS[i] = sg->bis[i].bis_index;
                    }
                }
                g_auracast_scan_state = SINK_SCAN_STATE_PADV_REPORTED;
                if (g_auracast_cb != NULL) {
                    g_auracast_cb(AURACAST_SINK_PADV_REPORT_EVENT,
                                  (uint8_t *)&g_auracast_src,
                                  (uint16_t)sizeof(g_auracast_src));
                }
                break;
            }
        }
        pos = (uint8_t)(pos + 1u + len);
    }
}

static void phon_auracast_iso_bis_cb(uint8_t *packet, uint16_t size)
{
    if (!g_auracast_big_active || g_auracast_cb == NULL ||
        packet == NULL || size < 4u) {
        return;
    }
    const uint16_t hdl = (uint16_t)(((uint16_t)packet[0] | ((uint16_t)packet[1] << 8)) & 0x0FFFu);
    if (hdl != 0u &&
        (hdl == g_auracast_src.Connection_Handle[0] ||
         hdl == g_auracast_src.Connection_Handle[1])) {
        g_auracast_cb(AURACAST_SINK_ISO_RX_CALLBACK_EVENT, packet, size);
    }
}

/* =========================================================================
 * btstack.a ISO & ADV Hooks (6 Cross-Archive Symbols)
 * ========================================================================= */

void hci_iso_init(void)
{
    phon_ensure_srv_initialized();
    spin_lock(&g_lea_bridge_lock);
    memset(g_cis_map, 0, sizeof(g_cis_map));
    spin_unlock(&g_lea_bridge_lock);
    hci_iso_receive_callback_register_for_bis(phon_auracast_iso_bis_cb);
}

void hci_iso_event_handler(uint8_t *packet, uint16_t size)
{
    if (packet == NULL || size < 3u) {
        return;
    }

    if (packet[0] == PHON_HCI_EVT_DISCONN_COMPLETE && size >= 5u) {
        const uint16_t hdl = phon_le16_read(&packet[3]);
        if (hdl == 0u) {
            return;
        }
        bool is_cis = false;
        bool is_acl = false;
        uint16_t cis_acl_hdl = 0u;
        uint8_t  cis_cig_id  = 0xFFu;
        spin_lock(&g_lea_bridge_lock);
        for (size_t i = 0u; i < PHON_LEA_CIS_MAP_CAP; ++i) {
            if (g_cis_map[i].used && g_cis_map[i].cis_hdl == hdl) {
                cis_acl_hdl = g_cis_map[i].acl_hdl;
                cis_cig_id  = g_cis_map[i].cig_id;
                memset(&g_cis_map[i], 0, sizeof(g_cis_map[i]));
                is_cis = true;
            }
        }
        if (phon_find_conn_slot_locked(hdl) >= 0 || hdl == g_lea_con_hdl) {
            is_acl = true;
        }
        if (is_cis) {
            phon_lea_server_on_cis_disconnected(&g_lea_srv, hdl);
            /* BR50 btctrler.a ll_cis_close_selective() calls ll_cig_destroy() on peripheral
             * CIS disconnect, freeing sibling CISes in the same CIG without emitting a second
             * HCI 0x05 event. Reap sibling CISes that btctrler already freed or whose ASE is
             * already RELEASING so the central receives ASE 2 -> IDLE before its 3.5 s watchdog. */
            for (size_t i = 0u; i < PHON_LEA_CIS_MAP_CAP; ++i) {
                if (!g_cis_map[i].used || g_cis_map[i].cis_hdl == 0u) {
                    continue;
                }
                const uint16_t sib_hdl = g_cis_map[i].cis_hdl;
                const bool same_cig = (g_cis_map[i].acl_hdl == cis_acl_hdl &&
                                       g_cis_map[i].cig_id == cis_cig_id);
                bool sib_releasing = false;
                if (same_cig) {
                    const int cslot = phon_find_conn_slot_locked(cis_acl_hdl);
                    if (cslot >= 0) {
                        for (size_t a = 0u; a < PHON_LEA_NUM_ASES; ++a) {
                            const phon_lea_ase_t *ase = &g_lea_srv.conns[cslot].ases[a];
                            if (ase->cis_hdl == sib_hdl &&
                                ase->state == PHON_LEA_ASE_STATE_RELEASING) {
                                sib_releasing = true;
                                break;
                            }
                        }
                    }
                }
                if (sib_releasing || ll_cis_by_handle(sib_hdl) == NULL) {
                    memset(&g_cis_map[i], 0, sizeof(g_cis_map[i]));
                    phon_lea_server_on_cis_disconnected(&g_lea_srv, sib_hdl);
                }
            }
        }
        if (is_acl) {
            const int slot = phon_find_conn_slot_locked(hdl);
            if (slot >= 0) {
                g_can_send_armed[slot] = false;
            }
            if (hdl == g_lea_con_hdl) {
                g_lea_con_hdl = 0u;
            }
            phon_lea_server_on_disconnect(&g_lea_srv, hdl);
        }
        phon_sync_all_ase_abi_locked();
        spin_unlock(&g_lea_bridge_lock);

        if (is_cis || is_acl) {
            phon_lea_kick_btstack_if_needed();
        }
        return;
    }

    if (packet[0] != PHON_HCI_EVT_LE_META) {
        return;
    }

    const uint8_t subevt = packet[2];
    switch (subevt) {
    case PHON_HCI_LE_ADV_SET_TERMINATED:
        if (size >= 7u && packet[3] == 0x00u) {
            const uint16_t con_hdl = phon_le16_read(&packet[5]);
            if (phon_is_lea_acl_handle(con_hdl)) {
                phon_ensure_srv_initialized();
                spin_lock(&g_lea_bridge_lock);
                g_lea_con_hdl = con_hdl;
                phon_lea_server_on_connect(&g_lea_srv, con_hdl);
                phon_sync_all_ase_abi_locked();
                spin_unlock(&g_lea_bridge_lock);
                phon_lea_kick_btstack_if_needed();
            }
        }
        break;

    case PHON_HCI_LE_CIS_REQUEST:
        if (size >= 9u) {
            const uint16_t acl_hdl = phon_le16_read(&packet[3]);
            const uint16_t cis_hdl = phon_le16_read(&packet[5]);
            const uint8_t  cig_id  = packet[7];
            const uint8_t  cis_id  = packet[8];
            bool accept_for_source = false;

            spin_lock(&g_lea_bridge_lock);
            int free_slot = -1;
            bool replaced = false;
            for (size_t i = 0u; i < PHON_LEA_CIS_MAP_CAP; ++i) {
                if (g_cis_map[i].used && g_cis_map[i].cis_hdl == cis_hdl) {
                    g_cis_map[i].acl_hdl = acl_hdl;
                    g_cis_map[i].cig_id  = cig_id;
                    g_cis_map[i].cis_id  = cis_id;
                    replaced = true;
                    break;
                }
                if (!g_cis_map[i].used && free_slot < 0) {
                    free_slot = (int)i;
                }
            }
            if (!replaced && free_slot >= 0) {
                g_cis_map[free_slot].used    = true;
                g_cis_map[free_slot].acl_hdl = acl_hdl;
                g_cis_map[free_slot].cis_hdl = cis_hdl;
                g_cis_map[free_slot].cig_id  = cig_id;
                g_cis_map[free_slot].cis_id  = cis_id;
            }
            (void)phon_lea_server_bind_cis_handle(&g_lea_srv, acl_hdl, cig_id, cis_id, cis_hdl);
            const phon_lea_ase_t *src_ase = phon_lea_server_get_ase(&g_lea_srv, acl_hdl, 3u);
            if (src_ase != NULL &&
                src_ase->cig_id == cig_id && src_ase->cis_id == cis_id &&
                (src_ase->state == PHON_LEA_ASE_STATE_ENABLING ||
                 src_ase->state == PHON_LEA_ASE_STATE_STREAMING)) {
                accept_for_source = true;
            }
            phon_sync_all_ase_abi_locked();
            spin_unlock(&g_lea_bridge_lock);

            /* Accept once here ONLY for Source/Bidirectional CIS so lea_unicast.c does not double-accept. */
            if (accept_for_source) {
                uint8_t *slot = g_cis_accept_cmd[g_cis_accept_cmd_idx++ & 3u];
                slot[0] = packet[5];
                slot[1] = packet[6];
                ll_hci_accept_cis_req(slot, 2u);
            }
        }
        break;

    case PHON_HCI_LE_CIS_ESTABLISHED:
        if (size >= 6u && packet[3] == 0x00u) {
            const uint16_t cis_hdl = phon_le16_read(&packet[4]);
            spin_lock(&g_lea_bridge_lock);
            for (size_t i = 0u; i < PHON_LEA_CIS_MAP_CAP; ++i) {
                if (g_cis_map[i].used && g_cis_map[i].cis_hdl == cis_hdl) {
                    phon_lea_server_on_cis_established(&g_lea_srv,
                                                       g_cis_map[i].acl_hdl,
                                                       g_cis_map[i].cig_id,
                                                       g_cis_map[i].cis_id,
                                                       cis_hdl);
                    break;
                }
            }
            phon_sync_all_ase_abi_locked();
            spin_unlock(&g_lea_bridge_lock);
            phon_lea_kick_btstack_if_needed();
        }
        break;

    case PHON_HCI_LE_EXT_ADV_REPORT:
        phon_handle_ext_adv_report(packet, size);
        break;

    case PHON_HCI_LE_PA_SYNC_ESTABLISHED:
        if (size >= 6u) {
            const uint8_t status = packet[3];
            const uint16_t sync_hdl = phon_le16_read(&packet[4]);
            if (status == 0x00u) {
                g_auracast_pa_sync_hdl = sync_hdl;
                g_auracast_big_state   = SINK_BIG_STATE_PADV_SYNC;
            } else {
                g_auracast_pa_sync_hdl      = 0xFFFFu;
                g_auracast_big_sync_pending = false;
                g_auracast_big_state        = SINK_BIG_STATE_IDLE;
                if (g_auracast_cb != NULL) {
                    uint8_t err = status;
                    g_auracast_cb(AURACAST_SINK_BIG_SYNC_FAIL_EVENT, &err, 1u);
                }
            }
        }
        break;

    case PHON_HCI_LE_PA_REPORT:
        phon_handle_pa_report(packet, size);
        break;

    case PHON_HCI_LE_PA_SYNC_LOST:
        g_auracast_pa_sync_hdl   = 0xFFFFu;
        g_auracast_biginfo_valid = false;
        if (!g_auracast_big_active) {
            g_auracast_big_sync_pending = false;
            g_auracast_big_state        = SINK_BIG_STATE_IDLE;
        }
        if (g_auracast_cb != NULL) {
            g_auracast_cb(AURACAST_SINK_PERIODIC_ADVERTISING_SYNC_LOST_EVENT, NULL, 0u);
        }
        break;

    case PHON_HCI_LE_BIGINFO_ADV_REPORT:
        if (size >= 22u) {
            const uint16_t sync_hdl = phon_le16_read(&packet[3]);
            if (sync_hdl == g_auracast_pa_sync_hdl) {
                const uint8_t num_bis = packet[5];
                const uint8_t bn      = packet[9];
                uint8_t       enc     = packet[21];
                g_auracast_src.enc    = enc;
                g_auracast_src.bn     = bn;
                if (g_auracast_src.Num_BIS == 0u && num_bis > 0u) {
                    g_auracast_src.Num_BIS = (num_bis <= 8u) ? num_bis : 8u;
                }
                g_auracast_biginfo_valid = true;
                if (g_auracast_cb != NULL) {
                    g_auracast_cb(AURACAST_SINK_BIG_INFO_REPORT_EVENT, &enc, 1u);
                }
                phon_auracast_try_issue_big_sync();
            }
        }
        break;

    case PHON_HCI_LE_BIG_SYNC_ESTABLISHED:
        if (size >= 17u) {
            const uint8_t status  = packet[3];
            const uint8_t big_hdl = packet[4];
            uint8_t num_bis       = packet[16];
            g_auracast_big_sync_pending = false;
            if (status == 0x00u && num_bis > 0u) {
                const uint8_t max_hdls = (uint8_t)((size - 17u) / 2u);
                if (num_bis > max_hdls) {
                    num_bis = max_hdls;
                }
                g_auracast_src.BIG_Handle = big_hdl;
                g_auracast_src.Num_BIS    = (num_bis <= 8u) ? num_bis : 8u;
                g_auracast_src.Connection_Handle[0] = (num_bis >= 1u) ? phon_le16_read(&packet[17]) : 0u;
                g_auracast_src.Connection_Handle[1] = (num_bis >= 2u) ? phon_le16_read(&packet[19]) : 0u;
                g_auracast_big_active = true;
                g_auracast_big_state  = SINK_BIG_STATE_BIG_SYNC;
                phon_auracast_setup_bis_datapaths(num_bis, g_auracast_src.Connection_Handle);
                if (g_auracast_cb != NULL) {
                    g_auracast_cb(AURACAST_SINK_BIG_SYNC_CREATE_EVENT,
                                  (uint8_t *)&g_auracast_src,
                                  (uint16_t)sizeof(g_auracast_src));
                }
            } else {
                uint8_t err = status;
                g_auracast_big_active = false;
                g_auracast_big_state  = SINK_BIG_STATE_IDLE;
                if (g_auracast_cb != NULL) {
                    g_auracast_cb(AURACAST_SINK_BIG_SYNC_FAIL_EVENT, &err, 1u);
                }
            }
        }
        break;

    case PHON_HCI_LE_BIG_SYNC_LOST:
        if (size >= 5u) {
            uint8_t reason = packet[4];
            g_auracast_big_active       = false;
            g_auracast_big_sync_pending = false;
            g_auracast_biginfo_valid    = false;
            g_auracast_big_state        = SINK_BIG_STATE_IDLE;
            g_auracast_src.Connection_Handle[0] = 0u;
            g_auracast_src.Connection_Handle[1] = 0u;
            if (g_auracast_cb != NULL) {
                g_auracast_cb(AURACAST_SINK_BIG_SYNC_LOST_EVENT, &reason, 1u);
            }
        }
        break;

    default:
        break;
    }
}

void handle_iso_command_complete_event(uint8_t *packet, uint16_t size)
{
    (void)packet;
    (void)size;
}

void hci_iso_handle_command_status_event(uint8_t *packet, uint16_t size)
{
    if (packet == NULL || size < 6u || packet[0] != PHON_HCI_EVT_CMD_STATUS) {
        return;
    }
    const uint8_t  status = packet[2];
    const uint16_t opcode = phon_le16_read(&packet[4]);
    if (status != 0x00u &&
        (opcode == PHON_HCI_OP_LE_BIG_CREATE_SYNC || opcode == PHON_HCI_OP_LE_PA_CREATE_SYNC)) {
        uint8_t err = status;
        g_auracast_big_sync_pending = false;
        g_auracast_big_state        = SINK_BIG_STATE_IDLE;
        if (g_auracast_cb != NULL) {
            g_auracast_cb(AURACAST_SINK_BIG_SYNC_FAIL_EVENT, &err, 1u);
        }
    }
}

void hci_iso_packet_handler(uint8_t *packet, uint16_t size)
{
    if (packet == NULL || size < 4u) {
        return;
    }
    phon_iso_rx_cb_t rx_cb = g_unicast_iso_rx_cb;
    if (rx_cb != NULL) {
        rx_cb(0x05u, 0u, packet, size);
    }
    phon_auracast_iso_bis_cb(packet, size);
}

/* =========================================================================
 * Public Unicast & GATT Profile APIs (matching JieLi SDK contracts)
 * ========================================================================= */

static void phon_lea_app_ble_pkt_handler(void *hdl, uint8_t packet_type,
                                         uint16_t channel, uint8_t *packet,
                                         uint16_t size)
{
    (void)hdl;
    (void)packet_type;
    (void)channel;
    (void)packet;
    (void)size;
}

typedef struct {
    void *next;
    void (*callback)(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size);
} phon_sm_cb_reg_t;

static phon_sm_cb_reg_t g_lea_sm_cb_reg;
static bool             g_lea_sm_cb_added;

static void phon_lea_sm_event_cb(uint8_t packet_type, uint16_t channel,
                                 uint8_t *packet, uint16_t size)
{
    (void)channel;
    if (packet_type != 0x04u || packet == NULL || size < 4u) {
        return;
    }
    const uint8_t evt = packet[0];
    const uint16_t con_hdl = phon_le16_read(&packet[2]);
    if (evt == 0xD0u) {
        /* SM_EVENT_JUST_WORKS_REQUEST */
        sm_just_works_confirm(con_hdl);
    } else if (evt == 0xD6u) {
        /* SM_EVENT_NUMERIC_COMPARISON_REQUEST */
        sm_numeric_comparison_confirm(con_hdl);
    } else if (evt == 0xD4u) {
        /* SM_EVENT_PASSKEY_INPUT_NUMBER */
        sm_passkey_input(con_hdl, 123456u);
    }
}

void le_audio_init(u8 mode)
{
    (void)mode;
    phon_ensure_srv_initialized();

    if (!g_run_loop_registered) {
        g_run_loop_registered = true;
        stack_run_loop_register(&g_notify_loop, phon_lea_run_loop_cb, NULL);
    }

    if (g_lea_ble_hdl == NULL) {
        void *hdl = app_ble_hdl_alloc();
        if (hdl != NULL) {
            const uint8_t *db = (g_user_profile_db != NULL)
                                    ? g_user_profile_db
                                    : phon_lea_att_profile_db;
            (void)ble_vendor_set_default_att_mtu(517u);
            att_set_le_audio_profile_db((g_user_profile_db != NULL)
                                            ? phon_lea_att_profile_db
                                            : NULL);
            att_set_db(db);
            att_set_handler_db(db);
            (void)app_ble_adv_address_type_set(hdl, 1u);
            (void)app_ble_profile_set(hdl, db);
            (void)app_ble_att_read_callback_register(hdl, phon_lea_att_read_cb);
            (void)app_ble_att_write_callback_register(hdl, phon_lea_att_write_cb);
            (void)app_ble_att_server_packet_handler_register(hdl, phon_lea_app_ble_pkt_handler);
            (void)app_ble_hci_event_callback_register(hdl, phon_lea_app_ble_pkt_handler);
            (void)app_ble_l2cap_packet_handler_register(hdl, phon_lea_app_ble_pkt_handler);
            g_lea_ble_hdl = hdl;
        }
    }
}

void le_audio_sm_setup_init(io_capability_t io_type, u8 auth_req,
                            uint8_t min_key_size, u8 security_en)
{
    (void)io_type;
    (void)auth_req;
    (void)min_key_size;
    sm_set_master_request_pair((int)security_en);
    sm_allow_ltk_reconstruction_without_le_device_db_entry(0);
    if (!g_lea_sm_cb_added) {
        g_lea_sm_cb_added = true;
        g_lea_sm_cb_reg.next     = NULL;
        g_lea_sm_cb_reg.callback = phon_lea_sm_event_cb;
        sm_add_event_handler(&g_lea_sm_cb_reg);
    }
}

void le_audio_user_server_profile_init(const uint8_t *profile_tb)
{
    g_user_profile_db = profile_tb;
    if (g_lea_ble_hdl != NULL) {
        const uint8_t *db = (profile_tb != NULL) ? profile_tb : phon_lea_att_profile_db;
        (void)app_ble_profile_set(g_lea_ble_hdl, db);
    }
}

void le_audio_name_reset(u8 *name, u8 len)
{
    if (name == NULL || len == 0u) {
        return;
    }
    phon_ensure_srv_initialized();
    spin_lock(&g_lea_bridge_lock);
    phon_lea_server_set_device_name(&g_lea_srv, (const char *)name, len);
    spin_unlock(&g_lea_bridge_lock);
}

void le_audio_set_discover_mode(u8 flag)
{
    g_lea_adv_discoverable = (flag != 0u) ? 1u : 0u;
}

void le_audio_set_requesting_a_connection_flag(u8 flag)
{
    g_lea_request_conn_flag = (flag != 0u) ? 1u : 0u;
}

void bt_le_audio_adv_enable(u8 enable)
{
    if (g_lea_ble_hdl == NULL) {
        return;
    }
    phon_ensure_srv_initialized();

    if (enable == 0u) {
        le_set_ext_adv_en_t dis = {
            .Enable                          = 0u,
            .Number_of_Sets                  = 1u,
            .Advertising_Handle              = 0u,
            .Duration                        = 0u,
            .Max_Extended_Advertising_Events = 0u,
        };
        (void)app_ble_adv_enable_5_0(g_lea_ble_hdl, &dis);
        return;
    }

    uint8_t adv_addr[6] = { 0u };
    const u8 *lea_mac = phon_br50_bt_get_lea_mac();
    if (lea_mac != NULL) {
        memcpy(adv_addr, lea_mac, 6u);
    }
    le_audio_adv_open_success(g_lea_ble_hdl, adv_addr);
    /* Bind g_phon_lea_mac to the REAL allocated adv_handle (1 or 2, NOT 0 which belongs to
     * g_ble_hdl) so btstack 0x3E/0x12 populates conn+0x1c = lea_mac and sm.c.o finds LTK. */
    const int adv_hdl = app_ble_adv_handle_get(g_lea_ble_hdl);
    if (adv_hdl >= 0 && adv_hdl < 4) {
        set_address_for_adv_handle((uint8_t)adv_hdl, adv_addr);
    }
    (void)app_ble_set_mac_addr(g_lea_ble_hdl, adv_addr);

    bool targeted = (g_lea_request_conn_flag != 0u);
    if (!targeted && le_audio_need_requesting_phone_connection != NULL) {
        targeted = (le_audio_need_requesting_phone_connection() != 0u);
    }
    g_lea_request_conn_flag = 0u;

    uint8_t prand3[3] = { 0x11u, 0x22u, 0x33u };
    get_random_number(prand3, 3u);
    prand3[2] = (uint8_t)((prand3[2] & 0x3Fu) | 0x40u);

    char     dev_name[PHON_LEA_MAX_NAME_LEN + 1u];
    uint8_t  sirk_msb[16];
    uint16_t sink_ctx = 0x0FFFu;
    uint16_t src_ctx  = 0x0FFFu;
    spin_lock(&g_lea_bridge_lock);
    memcpy(dev_name, g_lea_srv.device_name, sizeof(dev_name));
    memcpy(sirk_msb, g_lea_srv.sirk_msb, 16u);
    sink_ctx = g_lea_srv.avail_sink_ctx;
    src_ctx  = g_lea_srv.avail_src_ctx;
    spin_unlock(&g_lea_bridge_lock);

    uint8_t rsi6[6];
    phon_lea_csis_generate_rsi(sirk_msb, prand3, rsi6);

    le_set_ext_adv_data_t adv_data;
    memset(&adv_data, 0, sizeof(adv_data));
    adv_data.Advertising_Handle      = 0u;
    adv_data.Operation               = 3u;
    adv_data.Fragment_Preference     = 0u;
    const uint16_t adv_len = phon_lea_build_ext_adv_data(
        dev_name, rsi6, targeted, (g_lea_adv_discoverable != 0u),
        sink_ctx, src_ctx, PHON_LEA_TMAP_ROLE_DEFAULT,
        adv_data.Advertising_Data, (uint16_t)sizeof(adv_data.Advertising_Data));
    adv_data.Advertising_Data_Length = (uint8_t)adv_len;
    (void)app_ble_adv_data_set_5_0(g_lea_ble_hdl, &adv_data);

    le_set_ext_adv_en_t en = {
        .Enable                          = 1u,
        .Number_of_Sets                  = 1u,
        .Advertising_Handle              = 0u,
        .Duration                        = 0u,
        .Max_Extended_Advertising_Events = 0u,
    };
    (void)app_ble_adv_enable_5_0(g_lea_ble_hdl, &en);
}

void battery_service_server_set_battery_value(u16 hci_handle, u8 value)
{
    phon_ensure_srv_initialized();
    spin_lock(&g_lea_bridge_lock);
    phon_lea_server_set_battery(&g_lea_srv, hci_handle, value);
    spin_unlock(&g_lea_bridge_lock);
    phon_lea_kick_btstack_if_needed();
}

int le_audio_unicast_sink_init(u8 mode)
{
    (void)mode;
    phon_ensure_srv_initialized();
    return 0;
}

void pacs_server_conn_init(u16 con_handle)
{
    if (con_handle == 0u || con_handle == 0xFFFFu) {
        return;
    }
    phon_ensure_srv_initialized();
    spin_lock(&g_lea_bridge_lock);
    if (phon_find_conn_slot_locked(con_handle) < 0) {
        phon_lea_server_on_connect(&g_lea_srv, con_handle);
        phon_sync_all_ase_abi_locked();
    }
    spin_unlock(&g_lea_bridge_lock);
}

void pacs_server_set_source_audio_locations(u32 locations)
{
    phon_ensure_srv_initialized();
    spin_lock(&g_lea_bridge_lock);
    const uint32_t sink_loc = g_lea_srv.sink_loc;
    phon_lea_server_set_pacs_locations(&g_lea_srv, sink_loc, locations);
    spin_unlock(&g_lea_bridge_lock);
    phon_lea_kick_btstack_if_needed();
}

void *ascs_server_get_codec_configuration(u16 con_handle, u8 ase_id)
{
    if (con_handle == 0u || con_handle == 0xFFFFu ||
        ase_id < 1u || ase_id > PHON_LEA_NUM_ASES) {
        return NULL;
    }
    phon_ensure_srv_initialized();
    void *ret = NULL;
    spin_lock(&g_lea_bridge_lock);
    const int slot = phon_find_conn_slot_locked(con_handle);
    if (slot >= 0) {
        phon_sync_conn_ase_abi_locked((size_t)slot);
        ret = g_ase_abi[slot][ase_id - 1u].codec_cfg;
    }
    spin_unlock(&g_lea_bridge_lock);
    return ret;
}

int get_source_ase_id_by_cis_handle(u16 cis_handle, u16 *acl_handle, u8 *ase_id)
{
    if (cis_handle == 0u) {
        return 0;
    }
    phon_ensure_srv_initialized();
    uint16_t found_acl = 0u;
    uint8_t  found_ase = 0u;
    bool     ok = false;

    spin_lock(&g_lea_bridge_lock);
    ok = phon_lea_server_find_source_ase_by_cis(&g_lea_srv, cis_handle,
                                                &found_acl, &found_ase);
    spin_unlock(&g_lea_bridge_lock);

    if (ok) {
        if (acl_handle != NULL) { *acl_handle = found_acl; }
        if (ase_id != NULL)     { *ase_id     = found_ase; }
        return 1;
    }
    return 0;
}

u8 ascs_server_check_profile_connect_ok(u16 con_handle)
{
    if (con_handle == 0u || con_handle == 0xFFFFu) {
        return 0u;
    }
    phon_ensure_srv_initialized();
    spin_lock(&g_lea_bridge_lock);
    const bool ok = phon_lea_server_is_ascs_connected(&g_lea_srv, con_handle);
    spin_unlock(&g_lea_bridge_lock);
    return ok ? 1u : 0u;
}

u8 check_sink_ase_id_cis_is_streaming(u8 ase_id)
{
    phon_ensure_srv_initialized();
    spin_lock(&g_lea_bridge_lock);
    const bool ok = phon_lea_server_is_sink_ase_streaming(&g_lea_srv, ase_id);
    spin_unlock(&g_lea_bridge_lock);
    return ok ? 1u : 0u;
}

u8 vcs_server_get_volume(u16 con_handle)
{
    (void)con_handle;
    phon_ensure_srv_initialized();
    spin_lock(&g_lea_bridge_lock);
    const uint8_t vol = g_lea_srv.vcs_vol;
    spin_unlock(&g_lea_bridge_lock);
    return vol;
}

/* =========================================================================
 * Auracast Sink & BASS Public APIs (btstack/le/auracast_sink_api.h)
 * ========================================================================= */

int auracast_sink_init(u32 version)
{
    (void)version;
    g_auracast_inited           = true;
    g_auracast_scan_state       = SINK_SCAN_STATE_IDLE;
    g_auracast_big_state        = SINK_BIG_STATE_IDLE;
    g_auracast_pa_sync_hdl      = 0xFFFFu;
    g_auracast_big_sync_pending = false;
    g_auracast_biginfo_valid    = false;
    g_auracast_big_active       = false;
    hci_iso_receive_callback_register_for_bis(phon_auracast_iso_bis_cb);
    return 0;
}

int auracast_sink_uninit(void)
{
    (void)auracast_sink_scan_stop();
    (void)auracast_sink_big_sync_terminate();
    g_auracast_cb               = NULL;
    g_auracast_inited           = false;
    g_auracast_has_src          = false;
    g_auracast_has_bcast_code   = false;
    g_auracast_pa_sync_hdl      = 0xFFFFu;
    memset(g_auracast_bcast_code, 0, sizeof(g_auracast_bcast_code));
    memset(&g_auracast_src, 0, sizeof(g_auracast_src));
    return 0;
}

int auracast_sink_scan_start(void)
{
    if (!g_auracast_inited) {
        (void)auracast_sink_init(AURACAST_SINK_API_VERSION);
    }
    g_ext_scan_param_cmd.Own_Address_Type       = 1u;
    g_ext_scan_param_cmd.Scanning_Filter_Policy = 0u;
    g_ext_scan_param_cmd.Scanning_PHYs          = 0x01u; /* 1M PHY */
    g_ext_scan_param_cmd.Scan_Type              = 0x00u; /* Passive */
    g_ext_scan_param_cmd.Scan_Interval          = 0x0060u;
    g_ext_scan_param_cmd.Scan_Window            = 0x0030u;
    ll_hci_set_ext_scan_params((u8 *)&g_ext_scan_param_cmd,
                               (u32)sizeof(g_ext_scan_param_cmd));

    g_ext_scan_enable_cmd.Enable            = 1u;
    g_ext_scan_enable_cmd.Filter_Duplicates = 0u;
    g_ext_scan_enable_cmd.Duration          = 0u;
    g_ext_scan_enable_cmd.Period            = 0u;
    ll_hci_set_ext_scan_enable((u8 *)&g_ext_scan_enable_cmd,
                               (u32)sizeof(g_ext_scan_enable_cmd));
    g_auracast_scan_state = SINK_SCAN_STATE_EXT_SCANNING;
    return 0;
}

int auracast_sink_scan_stop(void)
{
    g_ext_scan_enable_cmd.Enable            = 0u;
    g_ext_scan_enable_cmd.Filter_Duplicates = 0u;
    g_ext_scan_enable_cmd.Duration          = 0u;
    g_ext_scan_enable_cmd.Period            = 0u;
    ll_hci_set_ext_scan_enable((u8 *)&g_ext_scan_enable_cmd,
                               (u32)sizeof(g_ext_scan_enable_cmd));
    g_auracast_scan_state = SINK_SCAN_STATE_IDLE;
    return 0;
}

int auracast_sink_big_sync_create(auracast_sink_source_info_t *param)
{
    if (param == NULL) {
        return -1;
    }
    if (param != &g_auracast_src) {
        g_auracast_src = *param;
    }
    g_auracast_has_src          = true;
    g_auracast_big_sync_pending = true;

    if (g_auracast_pa_sync_hdl != 0xFFFFu) {
        phon_auracast_try_issue_big_sync();
        return 0;
    }

    memset(&g_pa_create_sync_cmd, 0, sizeof(g_pa_create_sync_cmd));
    g_pa_create_sync_cmd.Filter_Policy            = 0u;
    g_pa_create_sync_cmd.Advertising_SID          = g_auracast_src.Advertising_SID;
    g_pa_create_sync_cmd.Advertising_Address_Type = g_auracast_src.Address_Type;
    memcpy(g_pa_create_sync_cmd.Advertiser_Address, g_auracast_src.source_mac_addr, 6u);
    g_pa_create_sync_cmd.Skip[0]         = 0u;
    g_pa_create_sync_cmd.Skip[1]         = 0u;
    g_pa_create_sync_cmd.Sync_Timeout[0] = 0xF4u; /* 5000 ms */
    g_pa_create_sync_cmd.Sync_Timeout[1] = 0x01u;
    g_pa_create_sync_cmd.Unused          = 0u;

    g_auracast_big_state = SINK_BIG_STATE_PADV_TRY_SYNC;
    ll_hci_periodic_adv_creat_sync((u8 *)&g_pa_create_sync_cmd,
                                   (u32)sizeof(g_pa_create_sync_cmd));
    return 0;
}

int auracast_sink_big_sync_terminate(void)
{
    const bool was_active = (g_auracast_big_active || g_auracast_big_sync_pending ||
                             g_auracast_pa_sync_hdl != 0xFFFFu);

    g_auracast_big_sync_pending = false;
    g_auracast_biginfo_valid    = false;

    if (g_auracast_big_active) {
        g_big_term_sync_cmd.BIG_Handle = g_auracast_src.BIG_Handle;
        ll_hci_big_terminate_sync((uint8_t *)&g_big_term_sync_cmd,
                                  sizeof(g_big_term_sync_cmd));
    }
    if (g_auracast_pa_sync_hdl != 0xFFFFu) {
        static periodic_adv_terminate_sync s_pa_term_cmd;
        s_pa_term_cmd.Sync_Handle = g_auracast_pa_sync_hdl;
        ll_hci_periodic_adv_terminate_sync((u8 *)&s_pa_term_cmd,
                                           (u32)sizeof(s_pa_term_cmd));
        g_auracast_pa_sync_hdl = 0xFFFFu;
    } else if (g_auracast_big_state == SINK_BIG_STATE_PADV_TRY_SYNC) {
        ll_hci_periodic_adv_create_sync_cancel();
    }

    g_auracast_big_active               = false;
    g_auracast_big_state                = SINK_BIG_STATE_IDLE;
    g_auracast_src.Connection_Handle[0] = 0u;
    g_auracast_src.Connection_Handle[1] = 0u;

    if (was_active && g_auracast_cb != NULL) {
        g_auracast_cb(AURACAST_SINK_BIG_SYNC_TERMINATE_EVENT, NULL, 0u);
    }
    return 0;
}

void auracast_sink_set_broadcast_code(u8 *key)
{
    if (key == NULL) {
        return;
    }
    memcpy(g_auracast_bcast_code, key, 16u);
    memcpy(g_auracast_src.broadcast_code, key, 16u);
    g_auracast_has_bcast_code = true;
    phon_auracast_try_issue_big_sync();
}

auracast_sink_source_info_t *auracast_sink_listening_source_info_get(void)
{
    return g_auracast_has_src ? &g_auracast_src : NULL;
}

auracast_sink_scan_state_t auracast_sink_scan_state_get(void)
{
    return g_auracast_scan_state;
}

auracast_sink_big_state_t auracast_sink_big_state_get(void)
{
    return g_auracast_big_state;
}

void auracast_sink_event_callback_register(auracast_sink_event_callback_t callback)
{
    g_auracast_cb = callback;
}

void le_audio_bass_event_callback_register(le_audio_bass_server_event_callback_t callback)
{
    g_bass_cb = callback;
}

void app_le_audio_bass_notify_pa_sync_state(u8 pa_sync_state, u8 big_encryption, u32 bis_sync_state)
{
    phon_ensure_srv_initialized();
    spin_lock(&g_lea_bridge_lock);
    phon_lea_server_set_bass_state(&g_lea_srv, pa_sync_state, big_encryption, bis_sync_state);
    spin_unlock(&g_lea_bridge_lock);
    phon_lea_kick_btstack_if_needed();
}
