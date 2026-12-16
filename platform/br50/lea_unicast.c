/*
 * JL7083F6 (br50) Phase A LE Audio Unicast Sink (ASCS 0x184E / PACS 0x1850 / CIS)
 *
 * Anchors le_audio_unicast_sink, ascs_server, pacs_server, and le_audio_services
 * in LTO, registers the 0x2DFB source plug feeding 0x99AA LE_Audio_Media (LC3
 * -> DAC) and LE_Audio_Sink0 (Auracast BIS), and handles ASE/CIS sink events.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "lea_audio.h"
#include "a2dp_player.h"
#include "phon/hal/bt_radio.h"
#include "phon/hal/pm.h"
#include "phon/proto/gatt_wire.h"
#include "phon/board/descriptor.h"
#include "phon/hal/types.h"
#include <string.h>
#include "app_config.h"
#include "btstack/le/ble_api.h"
#include "app_ble_spp_api.h"
#include "btctrler/ble/hci_ll.h"
#include "jlstream.h"
#include "clock_manager.h"
#include "media/audio_base.h"
#include "source_node.h"
#include "sync/audio_syncts.h"
#include "system/includes.h"

#define PHON_LEA_RING_SLOTS 24u
#define PHON_LEA_LATENCY_US 60000u
#define PHON_LEA_LATENCY_MAX_US 180000u
#define PHON_LEA_LATENCY_HEADROOM_US 40000u
#define PHON_LEA_BLE_TS_MASK 0x0FFFFFFFu
#define PHON_LEA_VCS_SERVER_VOLUME_STATE 0x00u

extern void le_audio_init(u8 mode);
extern void le_audio_user_server_profile_init(const uint8_t *profile_tb);
extern void le_audio_name_reset(u8 *name, u8 len);
extern void le_audio_set_discover_mode(u8 flag);
extern void le_audio_set_requesting_a_connection_flag(u8 flag) __attribute__((weak));
extern void bt_le_audio_adv_enable(u8 enable);
extern void battery_service_server_set_battery_value(u16 hci_handle, u8 value);
extern int ll_hci_disconnect(u16 handle, u8 reason);
extern int le_audio_unicast_sink_init(u8 mode);
extern void pacs_server_conn_init(u16 con_handle);
extern void pacs_server_set_source_audio_locations(u32 locations);
extern void *ascs_server_get_codec_configuration(u16 con_handle, u8 ase_id);
extern int get_source_ase_id_by_cis_handle(u16 cis_handle, u16 *acl_handle, u8 *ase_id);
extern u8 ascs_server_check_profile_connect_ok(u16 con_handle);
extern u8 check_sink_ase_id_cis_is_streaming(u8 ase_id);
extern const u8 *phon_br50_bt_get_lea_mac(void);
extern bool phon_br50_bt_is_ready(void);
extern bool phon_br50_ble_is_control_con_handle(uint16_t con_handle);
extern void hci_add_event_handler(void *callback_handler);
extern void *le_hci_connection_for_handle(u16 con_handle);
extern void *ll_cis_by_handle(u16 handle);
extern uint8_t le_hci_stack[];
extern void phon_bt_lea_on_unicast_event(uint8_t evt, uint32_t rate_hz, uint8_t ch);
extern void phon_log(const char *fmt, ...);

#define PHON_LE_HCI_STACK_ISO_CB_OFF 0x0B10u /* le_hci_stack[0x2c4] verified in phon_sdk.lst */

typedef struct { uint16_t len; uint32_t ts_us; uint8_t data[PHON_LEA_MAX_SDU]; } phon_lea_slot_t;

typedef struct {
    spinlock_t lock;
    bool lock_init, active, started, pts_seeded;
    struct jlstream *stream;
    struct stream_node *node;
    uint32_t sample_rate_hz, bit_rate, next_pts_us;
    uint8_t frame_dms, nch, rd, wr, count;
    phon_lea_slot_t *slots;
} phon_lea_sink_ctx_t;

typedef struct { struct stream_node *node; phon_lea_sink_ctx_t *sink; bool started; } phon_lea_plug_hdl_t;

static phon_lea_sink_ctx_t g_sinks[2];
static bool g_lea_gatt_ready, g_unicast_ready;
static volatile bool g_cis_streaming;
static volatile bool g_cis_en = false;
static DEFINE_SPINLOCK(g_lea_req_lock);
static volatile u16  g_lea_con_handle = 0u;
static volatile bool g_lea_adv_restart_req = false;
static uint32_t      g_lea_adv_restart_due_ms = 0u;
static volatile bool g_lea_targeted_adv = false;
static uint32_t      g_lea_targeted_until_ms = 0u;
static volatile uint8_t g_lea_bat_pct = 100u;
static volatile uint8_t g_lea_bat_notified_pct = 0xFFu;
static volatile u16     g_lea_bat_notified_hdl = 0u;
static volatile bool g_lea_open_req = false;
static volatile bool g_lea_close_req = false;
static volatile bool g_lea_ase_enabled = false;
static uint8_t       g_lea_enabled_ase_cnt = 0u;
static uint32_t g_lea_req_rate = 48000u, g_lea_req_br = 96000u;
static uint16_t g_lea_req_octets = 120u;
static uint8_t  g_lea_req_dms = 100u, g_lea_req_ch = 2u;
static uint8_t           g_lea_vol_raw = 0x80u; /* Matches vcs_server initial 128/255 (50%) */
static bool              g_lea_vol_muted = false;
static volatile bool     g_lea_vol_sync_req = false;
static volatile bool     g_lea_vol_opening = false;
static struct conn_update_param_t g_lea_conn_param = {
    .interval_min = 24u,  /* 30.0 ms (avoids 10/20 ms Dual-CIS beat collisions) */
    .interval_max = 32u,  /* 40.0 ms */
    .latency      = 0u,
    .timeout      = 600u, /* 6000 ms supervision timeout (matches SDK table[0]) */
};
static u16               g_lea_conn_param_hdl = 0u;
static bool              g_lea_conn_param_sent = false;
static uint32_t          g_lea_conn_param_due_ms = 0u;
static volatile uint16_t g_lea_disconn_pending_hdl;
static uint32_t          g_lea_disconn_deadline_ms;
static volatile uint8_t  g_lea_acl_evt_req; /* 1=connected, 2=disconnected */

/* Dual-CIS stereo reassembly (12-slot heap-allocated window for BN=2, FT_C_To_P <= 6). */
static volatile u16          g_cis_hdl[2];
static phon_lea_dual_reasm_t *g_cis_reasm_ptr;
static volatile uint32_t     g_lea_play_latency_us = PHON_LEA_LATENCY_US;
static volatile uint32_t     g_lea_transport_lat_us;
static bool                  g_ble_ts_seeded;
static uint32_t              g_ble_ts_last_28;
static uint32_t              g_ble_ts_est_local;
static int32_t               g_ble_ts_frac_q5;
static bool                  g_lea_clk_held;
static const uint8_t         k_phon_lc3_err_pkt[2] = { 0x02u, 0x00u };

static struct {
    uint32_t cis_req_n, cis_est_n, setup_dp_n, cis_disconn_n, acl_disconn_n;
    uint32_t ase_codec_n, ase_enable_n, open_n;
    uint32_t iso_wrap_n, iso_wrap_fix_n;
    uint32_t iso_rx_n, iso_drop_not_stream, iso_drop_psf, plc_n, desync_flush_n;
    uint32_t push_ok, push_err, plug_get_ok, plug_get_empty;
    uint16_t last_cis_req_acl, last_cis_req_cis;
    uint16_t last_cis_est_cis, last_cis_disconn_hdl, last_acl_disconn_hdl;
    uint16_t last_wrap_in, last_wrap_load;
    uint16_t last_iso_hdl, last_iso_len;
    uint8_t  last_cis_req_cig, last_cis_req_id, last_cis_est_st;
    uint8_t  last_cis_disconn_reason, last_acl_disconn_reason, last_iso_pb;
    int32_t  last_open_rc;
} g_lea_diag;

static int32_t phon_lea_ts28_diff_us(uint32_t ts_a, uint32_t ts_b)
{
    const uint32_t d_raw = ((ts_a - ts_b) & PHON_LEA_BLE_TS_MASK);
    return ((d_raw & 0x08000000u) != 0u) ? (int32_t)(d_raw | 0xF0000000u) : (int32_t)d_raw;
}

static bool phon_lea_slot_is_older(const phon_lea_dual_slot_t *a,
                                  const phon_lea_dual_slot_t *b,
                                  uint32_t half_interval_us)
{
    if (a->has_ts && b->has_ts) {
        return phon_lea_ts28_diff_us(a->ble_ts, b->ble_ts) <= -(int32_t)half_interval_us;
    }
    return (int32_t)(a->seq - b->seq) < 0;
}

void phon_br50_lea_dual_reasm_reset(phon_lea_dual_reasm_t *r)
{
    if (r != NULL) {
        memset(r, 0, sizeof(*r));
    }
}

void phon_br50_lea_dual_reasm_step(phon_lea_dual_reasm_t *r,
                                  bool is_left, bool bad_pkt,
                                  const uint8_t *sdu, uint16_t sdu_len,
                                  bool has_ts, uint32_t ble_ts_28,
                                  uint32_t local_ts, uint8_t frame_dms,
                                  uint32_t out_pre_plc_ts[PHON_LEA_DUAL_SLOTS],
                                  uint8_t *out_pre_plc_n,
                                  bool *out_emit_now, bool *out_emit_plc,
                                  uint8_t out_stereo[PHON_LEA_MAX_SDU],
                                  uint16_t *out_emit_len, uint32_t *out_emit_ts)
{
    *out_pre_plc_n = 0u;
    *out_emit_now  = false;
    *out_emit_plc  = false;
    *out_emit_len  = 0u;
    *out_emit_ts   = 0u;
    if (r == NULL || (!bad_pkt && (sdu == NULL || sdu_len == 0u || sdu_len > (PHON_LEA_MAX_SDU / 2u)))) {
        return;
    }

    const uint32_t half_interval_us =
        ((uint32_t)((frame_dms != 0u) ? frame_dms : 100u) * 100u) / 2u;
    phon_lea_dual_slot_t *match = NULL;

    for (unsigned i = 0u; i < PHON_LEA_DUAL_SLOTS; ++i) {
        phon_lea_dual_slot_t *sl = &r->slots[i];
        if (!sl->used) { continue; }
        const bool ch_taken = is_left ? sl->has_l : sl->has_r;
        if (ch_taken) { continue; }
        if (has_ts && sl->has_ts) {
            const int32_t d_us = phon_lea_ts28_diff_us(ble_ts_28, sl->ble_ts);
            const uint32_t abs_d = (d_us < 0) ? (uint32_t)(-d_us) : (uint32_t)d_us;
            if (abs_d < half_interval_us) {
                match = sl;
                break;
            }
        } else if (!has_ts && !sl->has_ts) {
            if (match == NULL || (int32_t)(sl->seq - match->seq) < 0) {
                match = sl;
            }
        }
    }

    if (match == NULL) {
        for (unsigned i = 0u; i < PHON_LEA_DUAL_SLOTS; ++i) {
            if (!r->slots[i].used) {
                match = &r->slots[i];
                break;
            }
        }
        if (match == NULL) {
            /* All 6 slots occupied (peer CIS stalled > 60 ms): evict oldest incomplete slot as PLC. */
            phon_lea_dual_slot_t *oldest = &r->slots[0];
            for (unsigned i = 1u; i < PHON_LEA_DUAL_SLOTS; ++i) {
                if (phon_lea_slot_is_older(&r->slots[i], oldest, half_interval_us)) {
                    oldest = &r->slots[i];
                }
            }
            out_pre_plc_ts[(*out_pre_plc_n)++] = oldest->local_ts;
            oldest->used = false;
            match = oldest;
        }
        memset(match, 0, sizeof(*match));
        match->used     = true;
        match->seq      = ++r->next_seq;
        match->has_ts   = has_ts;
        match->ble_ts   = ble_ts_28 & PHON_LEA_BLE_TS_MASK;
        match->local_ts = local_ts;
    } else if (has_ts) {
        if (!match->has_ts ||
            (phon_lea_ts28_diff_us(ble_ts_28, match->ble_ts) < 0 && local_ts != 0u)) {
            match->has_ts   = true;
            match->ble_ts   = ble_ts_28 & PHON_LEA_BLE_TS_MASK;
            match->local_ts = local_ts;
        }
    }

    if (bad_pkt) {
        match->bad = true;
        if (is_left) { match->has_l = true; match->l_len = 0u; }
        else         { match->has_r = true; match->r_len = 0u; }
    } else if (is_left) {
        memcpy(match->l, sdu, sdu_len);
        match->l_len = sdu_len;
        match->has_l = true;
    } else {
        memcpy(match->r, sdu, sdu_len);
        match->r_len = sdu_len;
        match->has_r = true;
    }

    if (match->has_l && match->has_r) {
        /* Both CIS/BIS links have now delivered up to match->ble_ts (LL ISO is FIFO per handle),
         * so any incomplete slot strictly older than match is permanently lost; flush in order. */
        phon_lea_dual_slot_t *older[PHON_LEA_DUAL_SLOTS];
        uint8_t older_n = 0u;
        for (unsigned i = 0u; i < PHON_LEA_DUAL_SLOTS; ++i) {
            phon_lea_dual_slot_t *sl = &r->slots[i];
            if (sl->used && sl != match && phon_lea_slot_is_older(sl, match, half_interval_us)) {
                uint8_t pos = older_n;
                while (pos > 0u && phon_lea_slot_is_older(sl, older[pos - 1u], half_interval_us)) {
                    older[pos] = older[pos - 1u];
                    --pos;
                }
                older[pos] = sl;
                ++older_n;
                sl->used = false;
            }
        }
        for (uint8_t i = 0u; i < older_n && *out_pre_plc_n < PHON_LEA_DUAL_SLOTS; ++i) {
            out_pre_plc_ts[(*out_pre_plc_n)++] = older[i]->local_ts;
        }

        *out_emit_now = true;
        *out_emit_ts  = match->local_ts;
        if (match->bad || match->l_len == 0u || match->r_len == 0u ||
            (uint32_t)match->l_len + (uint32_t)match->r_len > PHON_LEA_MAX_SDU) {
            *out_emit_plc = true;
        } else {
            memcpy(out_stereo, match->l, match->l_len);
            memcpy(out_stereo + match->l_len, match->r, match->r_len);
            *out_emit_len = (uint16_t)(match->l_len + match->r_len);
        }
        match->used = false;
    }
}

static void phon_lea_reset_ble_ts_pll(void)
{
    local_irq_disable();
    g_ble_ts_seeded = false;
    g_ble_ts_frac_q5 = 0;
    local_irq_enable();
}

static void phon_lea_ensure_cis_reasm_alloc(void)
{
    spin_lock(&g_lea_req_lock);
    const bool already = (g_cis_reasm_ptr != NULL);
    spin_unlock(&g_lea_req_lock);
    if (already) { return; }
    phon_lea_dual_reasm_t *mem = (phon_lea_dual_reasm_t *)zalloc(sizeof(phon_lea_dual_reasm_t));
    if (mem == NULL) { return; }
    spin_lock(&g_lea_req_lock);
    if (g_cis_reasm_ptr == NULL) {
        g_cis_reasm_ptr = mem;
        mem = NULL;
    }
    spin_unlock(&g_lea_req_lock);
    if (mem != NULL) { free(mem); }
}

static void phon_lea_free_cis_reasm(void)
{
    phon_lea_dual_reasm_t *old = NULL;
    spin_lock(&g_lea_req_lock);
    old = g_cis_reasm_ptr;
    g_cis_reasm_ptr = NULL;
    spin_unlock(&g_lea_req_lock);
    if (old != NULL) { free(old); }
}

static void phon_lea_reset_cis_reassembly(void)
{
    spin_lock(&g_lea_req_lock);
    g_cis_hdl[0] = 0u;
    g_cis_hdl[1] = 0u;
    g_lea_transport_lat_us = 0u;
    g_lea_play_latency_us = PHON_LEA_LATENCY_US;
    if (g_cis_reasm_ptr != NULL) {
        phon_br50_lea_dual_reasm_reset(g_cis_reasm_ptr);
    }
    spin_unlock(&g_lea_req_lock);
    phon_lea_reset_ble_ts_pll();
}

uint32_t phon_br50_lea_ble_ts_to_local_us(uint32_t ble_ts_28)
{
    const uint32_t ts28 = ble_ts_28 & PHON_LEA_BLE_TS_MASK;
    local_irq_disable();
    const uint32_t bb_now  = bb_le_clk_get_time_us() & PHON_LEA_BLE_TS_MASK;
    const uint32_t aud_now = audio_jiffies_usec();
    const int32_t  delta_us = phon_lea_ts28_diff_us(ts28, bb_now);
    if (delta_us < -250000 || delta_us > 250000) {
        local_irq_enable();
        return 0u;
    }
    const uint32_t raw_local = aud_now + (uint32_t)delta_us;
    uint32_t local_us;
    if (!g_ble_ts_seeded) {
        g_ble_ts_seeded    = true;
        g_ble_ts_last_28   = ts28;
        g_ble_ts_est_local = raw_local;
        g_ble_ts_frac_q5   = 0;
        local_us           = raw_local;
    } else {
        const int32_t ble_step = phon_lea_ts28_diff_us(ts28, g_ble_ts_last_28);
        const uint32_t pred_local = g_ble_ts_est_local + (uint32_t)ble_step;
        const int32_t phase_err = (int32_t)(raw_local - pred_local);
        if (phase_err < -5000 || phase_err > 5000 || ble_step < -200000 || ble_step > 200000) {
            g_ble_ts_last_28   = ts28;
            g_ble_ts_est_local = raw_local;
            g_ble_ts_frac_q5   = 0;
            local_us           = raw_local;
        } else {
            const int32_t acc  = phase_err + g_ble_ts_frac_q5;
            const int32_t corr = acc / 32;
            g_ble_ts_frac_q5   = acc - (corr * 32);
            g_ble_ts_est_local = pred_local + (uint32_t)corr;
            g_ble_ts_last_28   = ts28;
            local_us           = g_ble_ts_est_local;
        }
    }
    local_irq_enable();
    return (local_us != 0u) ? local_us : 1u;
}

static bool phon_lea_sdu_is_all_zero(const uint8_t *p, uint16_t n)
{
    if (p == NULL || n == 0u) { return true; }
    uint8_t acc = 0u;
    for (uint16_t i = 0u; i < n; ++i) { acc |= p[i]; }
    return (acc == 0u);
}

typedef void (*phon_iso_cb_t)(u8 packet_type, u16 channel, u8 *packet, u16 size);
static phon_iso_cb_t g_sdk_iso_cb;

u8 le_audio_get_tws_ear_side(void) { return 3u; } /* LE_AUDIO_BOTH_EAR */
u8 le_audio_get_tws_role(void) { return 1u; }
/* Emit Targeted Announcement (0x01) for 20 s on LE mode entry / reconnect so bonded
 * Android LeAudioService auto-reconnects on its first scan cycle, then fall back to
 * General Announcement (0x00) + General Discoverable (0x1A) for unbonded pairing. */
static uint16_t            g_mic_cis_hdl;
static uint16_t            g_mic_max_pdu;
static uint8_t             g_mic_bn;
static bool                g_lea_pacs_notify_req;
static uint32_t            g_lea_pacs_notify_due_ms;

/* Force-refresh PACS Source Audio Locations = 0x00000001 (Front Left) and actively push
 * a GATT 0x2BCC notification to connected peers. pacs_server_set_source_audio_locations()
 * early-exits when value == current (0x01) and drops notifies if pacs_server_con_handle
 * is 0xFFFF, so a 0 -> 1 dirty edge after pacs_server_conn_init(con_hdl) queues one
 * async 0x01 notification via pacs_server_can_send_now, refreshing Android's bonded cache. */
static void phon_lea_force_notify_source_loc(u16 con_hdl)
{
    if (!g_lea_gatt_ready) { return; }
    if (con_hdl != 0u && con_hdl != 0xFFFFu) {
        pacs_server_conn_init(con_hdl);
        pacs_server_set_source_audio_locations(0x00000000u);
    }
    pacs_server_set_source_audio_locations(0x00000001u);
}

#define PHON_LEA_TARGETED_ADV_WINDOW_MS 20000u
u8 le_audio_need_requesting_phone_connection(void) { return (g_cis_en && g_lea_targeted_adv) ? 1u : 0u; }
u8 le_audio_enable_adv_when_disconnect(void) { return g_cis_en ? 1u : 0u; }

/* Start/restart SDK LE Audio ExtAdv and immediately restore Source Audio Locations = 0x01
 * (Front Left): libbtstack.a set_adv_enable() -> generate_adv_data() ->
 * le_audio_earphone_side_info_reflash() overwrites Source Audio Locations to 0x40
 * (Front Left of Center) on EVERY adv enable, which AOSP masks to 0 in
 * device_groups.cc:898 and filters out in devices.cc:357, preventing ASE 3 (mic) activation! */
static void phon_lea_start_adv(bool targeted, bool discoverable)
{
    bt_le_audio_adv_enable(0u);
    if (le_audio_set_requesting_a_connection_flag != NULL) {
        le_audio_set_requesting_a_connection_flag(targeted ? 1u : 0u);
    }
    /* generate_adv_data() (L51239-51247): discover_mode != 0 -> AD Flags 0x1A (General
     * Discoverable), 0 -> 0x18 (Non-Discoverable). Keep 0x1A enabled when discoverable. */
    le_audio_set_discover_mode(discoverable ? 1u : 0u);
    bt_le_audio_adv_enable(1u);
    pacs_server_set_source_audio_locations(0x00000001u);
}

/* Fix libbtstack.a(ascs_server) Release->IDLE bug (phon_sdk.lst:L187570-187593):
 * ascs_server never clears ase->qos.{cig_id,cis_id} (ase+0x40..0x41) on Release/Idle,
 * and ascs_server_write_callback rejects swapped CIS IDs (MEDIA CIS 0/1 -> CONV CIS 1/0)
 * with 0x09/0x0a (Invalid ASE CIS mapping), deadlocking voice/mic setup forever.
 * ascs_server_get_codec_configuration() returns ase+0x0C (verified L81855-81865). */
static bool phon_lea_source_ase_is_active(u16 con_hdl)
{
    if (con_hdl == 0u || con_hdl == 0xFFFFu) { return false; }
    u8 src_ase_id = 3u;
    u16 acl_tmp = con_hdl;
    if (g_mic_cis_hdl != 0u) {
        u8 mapped_id = 0u;
        if (get_source_ase_id_by_cis_handle(g_mic_cis_hdl, &acl_tmp, &mapped_id) > 0 && mapped_id != 0u) {
            src_ase_id = mapped_id;
        }
    }
    uint8_t *cfg = (uint8_t *)ascs_server_get_codec_configuration(con_hdl, src_ase_id);
    if (cfg == NULL) { return false; }
    uint8_t *ase = cfg - 0x0Cu;
    uint32_t state = 0u;
    memcpy(&state, ase + 0x08u, sizeof(state));
    return (state == 3u || state == 4u); /* ENABLING or STREAMING */
}

static void phon_lea_clear_stale_ase_cis_ids(u16 con_hdl)
{
    if (con_hdl == 0u || con_hdl == 0xFFFFu) { return; }
    for (u8 ase_id = 1u; ase_id <= 3u; ++ase_id) {
        uint8_t *cfg = (uint8_t *)ascs_server_get_codec_configuration(con_hdl, ase_id);
        if (cfg == NULL) { continue; }
        uint8_t *ase = cfg - 0x0Cu;
        uint32_t state = 0u;
        memcpy(&state, ase + 0x08u, sizeof(state));
        if (state <= 1u || state == 6u) {
            ase[0x40u] = 0xFFu;
            ase[0x41u] = 0xFFu;
        }
    }
}

void phon_br50_lea_notify_battery_1pct(uint8_t pct)
{
    const uint8_t clamped = (pct > 100u) ? 100u : pct;
    g_lea_bat_pct = clamped;
    const u16 hdl = g_lea_con_handle;
    if (!g_lea_gatt_ready || hdl == 0u) {
        return;
    }
    if (g_lea_bat_notified_hdl == hdl && g_lea_bat_notified_pct == clamped) {
        return;
    }
    g_lea_bat_notified_hdl = hdl;
    g_lea_bat_notified_pct = clamped;
    battery_service_server_set_battery_value(hdl, clamped);
}

void phon_br50_lea_hold_clock(void)
{
    if (!g_lea_clk_held) {
        /* 192 MHz covers concurrent Dual-CIS 48 kHz LC3 dec + LC3 enc + 2x JL_EQ + Limiter + 4-mic Smart ANC */
        clock_alloc("lea_lc3", 192000000u);
        g_lea_clk_held = true;
    }
    if (clk_get("sys") < 192000000u) {
        (void)clk_set_api("sys", 192000000u);
    }
}

void phon_br50_lea_release_clock_if_idle(void)
{
    if (!g_sinks[0].active && !g_sinks[1].active && !phon_br50_lea_mic_is_active()) {
        if (!g_cis_en) {
            phon_br50_a2dp_hold_for_lea(false);
        }
        if (g_lea_clk_held) {
            clock_free("lea_lc3");
            g_lea_clk_held = false;
        }
    }
}

/* Deterministic 16-byte CSIS SIRK derived from g_phon_lea_mac so Android CSIS recognizes
 * the same LE Audio set consistently across reconnects. */
u8 le_audio_get_user_sirk(u8 *sirk)
{
    if (sirk == NULL) { return 0u; }
    static const u8 k_sirk_seed[16] = {
        0x53u, 0x34u, 0x30u, 0x4Cu, 0x45u, 0x41u, 0x2Du, 0x4Fu,
        0x50u, 0x45u, 0x4Eu, 0x46u, 0x57u, 0x56u, 0x33u, 0x01u
    };
    const u8 *lea_mac = phon_br50_bt_get_lea_mac();
    for (unsigned i = 0u; i < 16u; ++i) {
        sirk[i] = (u8)(k_sirk_seed[i] ^ ((lea_mac != NULL) ? lea_mac[i % 6u] : 0u));
    }
    return 0u;
}

void le_audio_adv_open_success(void *le_audio_ble_hdl, u8 *addr)
{
    if (le_audio_ble_hdl != NULL) {
        /* Override SDK 71.25 ms ExtAdv interval with BAP Table 4.1 Fast Reconnect Advertising
         * (20..30 ms) during Targeted Announcement so Android's 11.25/1280 ms background scan
         * catches the first window (~1 s instead of 8..41 s). */
        le_set_ext_adv_param_t adv_param = {
            .Advertising_Handle               = 0u,
            .Advertising_Event_Properties     = 1u,
            .Primary_Advertising_Interval_Min = { g_lea_targeted_adv ? 0x20u : 0x72u, 0u, 0u },
            .Primary_Advertising_Interval_Max = { g_lea_targeted_adv ? 0x30u : 0x72u, 0u, 0u },
            .Primary_Advertising_Channel_Map  = 7u,
            .Primary_Advertising_PHY          = 1u,
            .Secondary_Advertising_PHY        = 1u,
            .Advertising_SID                  = 8u,
        };
        (void)app_ble_set_adv_param_5_0(le_audio_ble_hdl, &adv_param);
    }
    const u8 *lea_mac = phon_br50_bt_get_lea_mac();
    if (lea_mac != NULL) {
        /* set_adv_enable() copies *addr into both le_hci_stack ExtAdv random addr table
         * and app_ble_set_mac_addr(le_audio_ble_hdl, addr) right after this hook returns! */
        if (addr != NULL) {
            memcpy(addr, lea_mac, 6u);
        }
        if (le_audio_ble_hdl != NULL) {
            (void)app_ble_set_mac_addr(le_audio_ble_hdl, (void *)lea_mac);
            (void)app_ble_adv_address_type_set(le_audio_ble_hdl, 1u);
        }
    }
}

void le_audio_profile_event_to_user(u16 type, u8 *data, u16 len)
{
    if (!g_cis_en || data == NULL || len < 3u) { return; }
    if (type == PHON_LEA_VCS_SERVER_VOLUME_STATE) {
        g_lea_vol_raw   = data[2];
        g_lea_vol_muted = (len >= 5u && data[4] != 0u);
        phon_br50_lea_set_vcs_volume_state(g_lea_vol_raw, g_lea_vol_muted);
        g_lea_vol_sync_req = true;
    }
}

bool phon_br50_lea_uses_vcs_volume(void)
{
    return g_lea_vol_opening || g_sinks[0].active;
}

static void lea_stream_callback(void *context, int event)
{
    const bool is_bis = (context != NULL);
    if (!is_bis && event == STREAM_EVENT_START) {
        g_lea_vol_sync_req = true;
    }
}

typedef struct {
    void *next;
    void (*callback)(u8 packet_type, u16 channel, u8 *packet, u16 size);
} phon_hci_cb_reg_t;

static phon_hci_cb_reg_t g_lea_hci_cb;
static bool g_lea_hci_cb_reg;
static uint8_t g_cis_accept_buf[4][2];
static uint8_t g_cis_accept_idx;
static uint8_t g_iso_dp_buf[4][13];
static uint8_t g_iso_dp_idx;

/* Fix btstack.a 5.0 ExtAdv bug: on LE_ADVERTISING_SET_TERMINATED (0x12),
 * hci_event_handler copies g_phon_lea_mac into conn+0x1c (when conn+0x18 == 0)
 * but leaves conn+0x18 (own_addr_type) = 0 (Public) while over-the-air TxAdd = 1
 * (Random). That makes gap_le_get_own_address() feed RA=[0x00, mac] into SMP SC
 * f6 DHKey Check & Identity Address Info while Android uses RA=[0x01, mac],
 * causing DHKey Check Failed (0x0b / "wrong PIN"). Since btstack.a emits 0x12
 * via le_hci_emit_event() right after writing conn+0x1c, fix conn+0x18 -> 1 here. */
static void phon_lea_refresh_sm_id_addr(u16 con_handle)
{
    /* Fix btstack.a multi-MAC reconnect race: sm_event_packet_handler runs
     * ble_list_get_id_addr() on 0x3e/0x0a BEFORE 0x3e/0x12 updates g_sm_conn_local_addr
     * to g_phon_lea_mac. Re-resolve sm_conn+0xe (conn+0x3c verified in phon_sdk.lst:147080). */
    uint8_t *conn = (uint8_t *)le_hci_connection_for_handle(con_handle);
    if (conn != NULL) {
        uint8_t *sm = conn + 0x3cu;
        (void)ble_list_get_id_addr(sm + 0x08u, sm[0x07u], sm + 0x0eu);
    }
}

static void phon_lea_hci_event_cb(u8 packet_type, u16 channel, u8 *packet, u16 size)
{
    (void)channel;
    if (packet_type != 0x04u || packet == NULL || size < 5u) { return; }
    if (packet[0] == 0x05u && size >= 5u && packet[1] >= 4u && packet[2] == 0x00u) {
        /* HCI_EVENT_DISCONNECTION_COMPLETE (btstack le_hci_emit_event passes size = packet[1] + 1):
         * restart LEA adv on app_core after 150 ms so btstack finishes tearing down server_connection. */
        const u16 con_handle = (u16)((u16)packet[3] | ((u16)packet[4] << 8));
        const bool is_cis_hdl = (con_handle != 0u) &&
            (con_handle == g_cis_hdl[0] || con_handle == g_cis_hdl[1] ||
             (con_handle >= 0x0060u && con_handle <= 0x006fu));
        if (is_cis_hdl && con_handle != g_lea_con_handle) {
            g_lea_diag.cis_disconn_n++;
            g_lea_diag.last_cis_disconn_hdl = con_handle;
            g_lea_diag.last_cis_disconn_reason = packet[5];
            phon_br50_lea_mic_request_stop(con_handle);
            u16 reaped_mic_hdl = 0u;
            spin_lock(&g_lea_req_lock);
            if (con_handle == g_cis_hdl[0]) {
                g_cis_hdl[0] = g_cis_hdl[1];
                g_cis_hdl[1] = 0u;
            } else if (con_handle == g_cis_hdl[1]) {
                g_cis_hdl[1] = 0u;
            }
            /* Reap sibling CIS freed by BR50 ll_cig_destroy() without a second HCI 0x05. */
            if (g_cis_hdl[0] != 0u && ll_cis_by_handle(g_cis_hdl[0]) == NULL) {
                g_cis_hdl[0] = g_cis_hdl[1];
                g_cis_hdl[1] = 0u;
            }
            if (g_cis_hdl[1] != 0u && ll_cis_by_handle(g_cis_hdl[1]) == NULL) {
                g_cis_hdl[1] = 0u;
            }
            if (g_cis_reasm_ptr != NULL) {
                phon_br50_lea_dual_reasm_reset(g_cis_reasm_ptr);
            }
            if (g_mic_cis_hdl == con_handle ||
                (g_mic_cis_hdl != 0u && ll_cis_by_handle(g_mic_cis_hdl) == NULL)) {
                reaped_mic_hdl = g_mic_cis_hdl;
                g_mic_cis_hdl = 0u;
                g_mic_max_pdu = 0u;
                g_mic_bn = 0u;
            }
            if (g_cis_hdl[0] == 0u) {
                g_lea_transport_lat_us = 0u;
                g_lea_play_latency_us = PHON_LEA_LATENCY_US;
            }
            spin_unlock(&g_lea_req_lock);
            if (reaped_mic_hdl != 0u && reaped_mic_hdl != con_handle) {
                phon_br50_lea_mic_request_stop(reaped_mic_hdl);
            }
            phon_lea_clear_stale_ase_cis_ids(g_lea_con_handle);
            return;
        }
        if ((g_lea_con_handle != 0u && con_handle == g_lea_con_handle) ||
            (g_lea_disconn_pending_hdl != 0u && con_handle == g_lea_disconn_pending_hdl)) {
            g_lea_diag.acl_disconn_n++;
            g_lea_diag.last_acl_disconn_hdl = con_handle;
            g_lea_diag.last_acl_disconn_reason = packet[5];
            const bool was_connected = (con_handle == g_lea_con_handle);
            if (was_connected) {
                g_lea_con_handle = 0u;
                g_lea_bat_notified_hdl = 0u;
                g_lea_bat_notified_pct = 0xFFu;
            }
            if (con_handle == g_lea_disconn_pending_hdl) { g_lea_disconn_pending_hdl = 0u; }
            g_mic_cis_hdl = 0u;
            g_mic_max_pdu = 0u;
            g_mic_bn = 0u;
            g_lea_pacs_notify_req = false;
            phon_br50_lea_mic_request_stop(0u);
            spin_lock(&g_lea_req_lock);
            g_lea_ase_enabled = false;
            g_lea_enabled_ase_cnt = 0u;
            g_lea_open_req = false;
            g_lea_close_req = true;
            if (was_connected && g_cis_en) { g_lea_acl_evt_req = 2u; }
            spin_unlock(&g_lea_req_lock);
            phon_lea_reset_cis_reassembly();
            if (g_lea_gatt_ready) {
                /* SDK packet_handler.13521 re-enables ADV on 0x05 and clobbers 0x2BCC=0x40. */
                pacs_server_set_source_audio_locations(0x00000001u);
            }
            if (g_cis_en) {
                const uint32_t now_ms = phon_hal_uptime_ms();
                const uint8_t reason = packet[5];
                /* Only use Targeted Announcement (fast auto-reconnect) on unexpected link-loss
                 * (e.g. 0x08 supervision timeout). Respect intentional user/host disconnects
                 * (0x13 remote user, 0x14 low resources, 0x15 power off, 0x16 local host) by
                 * advertising General Announcement only so the phone stays disconnected until
                 * the user chooses to reconnect. */
                const bool intentional_disconn =
                    (reason == 0x13u || reason == 0x14u || reason == 0x15u || reason == 0x16u);
                if (intentional_disconn) {
                    g_lea_targeted_adv = false;
                    g_lea_targeted_until_ms = 0u;
                    if (le_audio_set_requesting_a_connection_flag != NULL) {
                        le_audio_set_requesting_a_connection_flag(0u);
                    }
                } else {
                    g_lea_targeted_adv = true;
                    g_lea_targeted_until_ms = now_ms + PHON_LEA_TARGETED_ADV_WINDOW_MS;
                }
                g_lea_adv_restart_due_ms = now_ms + 50u;
                g_lea_adv_restart_req = true;
            }
            phon_log("[PHON:LEA HCI DISCONN con=0x%04x reason=0x%02x]\n",
                    (unsigned)con_handle, (unsigned)packet[5]);
        }
        return;
    }
    if (packet[0] != 0x3eu) { return; }
    if (packet[2] == 0x05u && size >= 5u && g_lea_con_handle != 0u) {
        /* HCI_LE_LONG_TERM_KEY_REQUEST: ensure sm_conn+0xe resolved after 0x3e/0x12. */
        const u16 con_handle = (u16)((u16)packet[3] | ((u16)packet[4] << 8));
        if (con_handle == g_lea_con_handle) {
            phon_lea_refresh_sm_id_addr(con_handle);
        }
        return;
    }
    if (packet[2] == 0x1au && size >= 8u && packet[1] >= 7u && g_cis_en) {
        /* HCI_LE_CIS_REQUEST (btstack le_hci_emit_event passes packet[1] + 1 = 8 at phon_sdk.lst:4058bca):
         * Phon does not open btstack.a(cig_peripheral), so hci_run_iso_tasks() skips 0x2066; accept here. */
        const u16 acl_hdl = (u16)((u16)packet[3] | ((u16)packet[4] << 8));
        const u16 cis_hdl = (u16)((u16)packet[5] | ((u16)packet[6] << 8));
        g_lea_diag.cis_req_n++;
        g_lea_diag.last_cis_req_acl = acl_hdl;
        g_lea_diag.last_cis_req_cis = cis_hdl;
        g_lea_diag.last_cis_req_cig = packet[7];
        g_lea_diag.last_cis_req_id  = packet[8];
        if (g_lea_con_handle == 0u || acl_hdl == g_lea_con_handle) {
            /* SDK packet_handler.14230 runs before us and already calls gap_cis_accept()
             * for Source/Bidirectional CISes registered in usrc; only accept here when
             * SDK did not already claim this cis_hdl (Sink-only media CISes). */
            u16 src_acl = 0u;
            u8 src_ase = 0u;
            if (get_source_ase_id_by_cis_handle(cis_hdl, &src_acl, &src_ase) <= 0 ||
                !phon_lea_source_ase_is_active(acl_hdl)) {
                uint8_t *slot = g_cis_accept_buf[g_cis_accept_idx++ & 3u];
                slot[0] = packet[5];
                slot[1] = packet[6];
                ll_hci_accept_cis_req(slot, 2u);
                phon_log("[PHON:LEA CIS_REQ acl=0x%04x cis=0x%04x cig=%u id=%u -> accept]\n",
                        (unsigned)acl_hdl, (unsigned)cis_hdl,
                        (unsigned)packet[7], (unsigned)packet[8]);
            } else {
                phon_log("[PHON:LEA CIS_REQ acl=0x%04x cis=0x%04x cig=%u id=%u (usrc accepted)]\n",
                        (unsigned)acl_hdl, (unsigned)cis_hdl,
                        (unsigned)packet[7], (unsigned)packet[8]);
            }
        }
        return;
    }
    if (packet[2] == 0x19u && size >= 6u && g_cis_en) {
        /* HCI_LE_CIS_ESTABLISHED */
        const u16 cis_hdl = (u16)((u16)packet[4] | ((u16)packet[5] << 8));
        g_lea_diag.cis_est_n++;
        g_lea_diag.last_cis_est_cis = cis_hdl;
        g_lea_diag.last_cis_est_st  = packet[3];
        if (packet[3] == 0x00u && cis_hdl != 0u) {
            /* Parse BOTH Central->Peripheral (sink RX) and Peripheral->Central (mic TX) CIS params.
             * Bidirectional call CIS has both; media CIS has C_To_P only; voice-note mic CIS has P_To_C only. */
            bool has_c_to_p_rx = true;
            bool has_p_to_c_tx = false;
            uint8_t  bn_p_to_c = 0u;
            uint16_t pdu_p_to_c = 0u;
            uint32_t tlat_c_to_p_us = 0u;
            if (packet[1] >= 13u && size >= 15u) {
                tlat_c_to_p_us = (uint32_t)packet[12] |
                                 ((uint32_t)packet[13] << 8) |
                                 ((uint32_t)packet[14] << 16);
            }
            if (packet[1] >= 25u && size >= 27u) {
                const uint8_t  bn_c_to_p  = packet[21];
                const uint16_t pdu_c_to_p = (uint16_t)((uint16_t)packet[25] | ((uint16_t)packet[26] << 8));
                if (bn_c_to_p == 0u || pdu_c_to_p == 0u) {
                    has_c_to_p_rx = false;
                }
            }
            if (packet[1] >= 27u && size >= 29u) {
                bn_p_to_c  = packet[22];
                pdu_p_to_c = (uint16_t)((uint16_t)packet[27] | ((uint16_t)packet[28] << 8));
                if (bn_p_to_c != 0u && pdu_p_to_c != 0u) {
                    has_p_to_c_tx = true;
                }
            }
            if (has_p_to_c_tx) {
                /* Route Host HCI -> Controller ISO TX data path (direction = 0x00 Input). */
                uint8_t *tx_dp = g_iso_dp_buf[g_iso_dp_idx++ & 3u];
                memset(tx_dp, 0, 13u);
                tx_dp[0]  = (uint8_t)(cis_hdl & 0xFFu);
                tx_dp[1]  = (uint8_t)(cis_hdl >> 8);
                tx_dp[2]  = 0x00u; /* Host -> Controller input */
                tx_dp[3]  = 0x00u; /* Data_Path_ID = HCI */
                tx_dp[10] = 0x04u; /* Controller_Delay matching SDK */
                ll_hci_setup_iso_data_path(tx_dp, 13u);
                g_lea_diag.setup_dp_n++;
                g_mic_cis_hdl = cis_hdl;
                g_mic_max_pdu = pdu_p_to_c;
                g_mic_bn      = bn_p_to_c;
                phon_br50_lea_mic_request_start(cis_hdl, g_lea_con_handle, pdu_p_to_c, bn_p_to_c);
                phon_log("[PHON:LEA CIS_EST cis=0x%04x tx_dp pdu=%u bn=%u]\n",
                        (unsigned)cis_hdl, (unsigned)pdu_p_to_c, (unsigned)bn_p_to_c);
            }
            if (!has_c_to_p_rx) {
                return;
            }
            spin_lock(&g_lea_req_lock);
            if (tlat_c_to_p_us > g_lea_transport_lat_us && tlat_c_to_p_us <= 250000u) {
                g_lea_transport_lat_us = tlat_c_to_p_us;
                uint32_t target_lat = tlat_c_to_p_us + PHON_LEA_LATENCY_HEADROOM_US;
                if (target_lat < PHON_LEA_LATENCY_US)     { target_lat = PHON_LEA_LATENCY_US; }
                if (target_lat > PHON_LEA_LATENCY_MAX_US) { target_lat = PHON_LEA_LATENCY_MAX_US; }
                g_lea_play_latency_us = target_lat;
            }
            if (g_cis_hdl[0] == 0u) {
                g_cis_hdl[0] = cis_hdl;
                if (!g_sinks[0].active) {
                    g_lea_close_req = false;
                    g_lea_open_req = true;
                }
            } else if (cis_hdl != g_cis_hdl[0] && g_cis_hdl[1] == 0u) {
                g_cis_hdl[1] = cis_hdl;
                if (g_lea_req_dms != 0u && (!g_sinks[0].active || g_sinks[0].nch != 2u || g_lea_req_ch != 2u)) {
                    const uint16_t oct = (g_lea_req_octets != 0u) ? g_lea_req_octets : 120u;
                    g_lea_req_ch = 2u;
                    g_lea_req_br = 2u * (uint32_t)oct * 80000u / g_lea_req_dms;
                    g_lea_close_req = false;
                    g_lea_open_req = true;
                }
            }
            spin_unlock(&g_lea_req_lock);
            /* Route CIS ISO RX SDUs from controller to Host HCI (opcode 0x206E). */
            uint8_t *dp = g_iso_dp_buf[g_iso_dp_idx++ & 3u];
            memset(dp, 0, 13u);
            dp[0]  = (uint8_t)(cis_hdl & 0xFFu);
            dp[1]  = (uint8_t)(cis_hdl >> 8);
            dp[2]  = 0x01u; /* Controller -> Host output */
            dp[3]  = 0x00u; /* Data_Path_ID = HCI */
            dp[10] = 0x04u; /* Controller_Delay matching SDK hci_le_setup_iso_data_path */
            ll_hci_setup_iso_data_path(dp, 13u);
            g_lea_diag.setup_dp_n++;
            phon_log("[PHON:LEA CIS_EST cis=0x%04x st=0x%02x -> dp]\n",
                    (unsigned)cis_hdl, (unsigned)packet[3]);
        } else {
            phon_log("[PHON:LEA CIS_EST cis=0x%04x st=0x%02x]\n",
                    (unsigned)cis_hdl, (unsigned)packet[3]);
        }
        return;
    }
    /* Only match LE Advertising Set Terminated (0x12): on 0x0a btstack has NOT updated
     * conn+0x1c yet, so a reused pool slot still holds stale lea_mac when control GATT connects! */
    if (size < 7u || packet[2] != 0x12u || packet[3] != 0x00u) { return; }
    const u16 con_handle = (u16)((u16)packet[5] | ((u16)packet[6] << 8));
    if (phon_br50_ble_is_control_con_handle(con_handle)) { return; }
    void *conn = le_hci_connection_for_handle(con_handle);
    if (conn == NULL) { return; }
    uint8_t *raw = (uint8_t *)conn;
    uint32_t *own_type = (uint32_t *)(uintptr_t)(raw + 0x18u);
    const u8 *lea_mac = phon_br50_bt_get_lea_mac();
    if (lea_mac != NULL && memcmp(raw + 0x1cu, lea_mac, 6u) == 0) {
        const bool newly_connected = (g_lea_con_handle != con_handle);
        g_lea_con_handle = con_handle;
        g_lea_targeted_adv = false;
        g_lea_targeted_until_ms = 0u;
        if (le_audio_set_requesting_a_connection_flag != NULL) {
            le_audio_set_requesting_a_connection_flag(0u);
        }
        if (*own_type == 0u) {
            *own_type = 1u;
            phon_log("[PHON:LEA HCI 0x%02x con=0x%04x own_addr_type 0->1]\n",
                    (unsigned)packet[2], (unsigned)con_handle);
        }
        phon_lea_refresh_sm_id_addr(con_handle);
        if (g_lea_gatt_ready) {
            /* Guarantee PACS Source Audio Locations is 0x01 (Front Left) before central reads 0x2BCC,
             * and schedule a post-SMP GATT 0x2BCC notification to refresh already-bonded peers. */
            phon_lea_force_notify_source_loc(con_handle);
            g_lea_pacs_notify_due_ms = phon_hal_uptime_ms() + 1500u;
            g_lea_pacs_notify_req = true;
            g_lea_bat_notified_hdl = con_handle;
            g_lea_bat_notified_pct = g_lea_bat_pct;
            battery_service_server_set_battery_value(con_handle, g_lea_bat_pct);
        }
        if (newly_connected && g_cis_en) {
            spin_lock(&g_lea_req_lock);
            g_lea_acl_evt_req = 1u;
            spin_unlock(&g_lea_req_lock);
        }
    }
}

extern void hci_iso_handler(uint8_t *packet, uint32_t size);

/* Workaround btctrler.a(ll_iso_cis_sdu_recombination_emit_to_host) length bug:
 * unlike BIS emit, CIS emit calls ll_iso_pack_hdr() (which adds 4 B SDU hdr +
 * optional 4 B TS to ISO_Data_Load_Length) without re-reading ISO_Data_Load_Length,
 * passing size = payload_len + 4 (8 B short when TS=1, 4 B short when TS=0) so
 * hci_iso_handler drops every CIS packet at (load_len + 4 != size).
 * prepare_br50_lea_iso.py redirects hci_send_iso_data() -> here before hci_iso_handler(). */
void phon_lea_hci_send_iso_data(uint8_t *packet, uint32_t size)
{
    g_lea_diag.iso_wrap_n++;
    if (packet != NULL && size >= 4u) {
        const uint16_t hdr0 = (uint16_t)((uint16_t)packet[0] | ((uint16_t)packet[1] << 8));
        const uint16_t load_len =
            (uint16_t)(((uint16_t)packet[2] | ((uint16_t)packet[3] << 8)) & 0x3FFFu);
        const uint8_t pb = (uint8_t)((hdr0 >> 12) & 3u);
        const uint16_t extra =
            ((pb == 0u || pb == 2u) ? (((hdr0 & 0x4000u) != 0u) ? 8u : 4u) : 0u);
        g_lea_diag.last_wrap_in = (uint16_t)size;
        g_lea_diag.last_wrap_load = load_len;
        if (extra != 0u && load_len >= extra &&
            (size + extra) == ((uint32_t)load_len + 4u)) {
            size = (uint32_t)load_len + 4u;
            g_lea_diag.iso_wrap_fix_n++;
        }
    }
    hci_iso_handler(packet, size);
}

/* Chained into le_hci_stack[0x2c4] after le_audio_unicast_sink_init(): forwards
 * reassembled Unicast CIS LC3 SDUs (both 1-CIS stereo/mono and 2-CIS L+R) into
 * 0x99AA LE_Audio_Media with drift-tracked BLE->local timestamps and {0x02, 0x00} BFI PLC. */
static void phon_lea_cis_iso_packet_handler(u8 packet_type, u16 channel, u8 *packet, u16 size)
{
    if (g_sdk_iso_cb != NULL) {
        g_sdk_iso_cb(packet_type, channel, packet, size);
    }
    if (packet == NULL || size < 4u) { return; }
    const u16 cis_hdl = (u16)(((u16)packet[0] | ((u16)packet[1] << 8)) & 0x0FFFu);
    const uint8_t pb  = (uint8_t)((packet[1] >> 4) & 3u);
    const bool has_ts = ((pb == 0u || pb == 2u) && ((packet[1] & 0x40u) != 0u));
    g_lea_diag.iso_rx_n++;
    g_lea_diag.last_iso_hdl = cis_hdl;
    g_lea_diag.last_iso_pb  = pb;
    if (!g_cis_en || !g_cis_streaming || phon_br50_lea_is_bis_streaming() || cis_hdl == 0u) {
        g_lea_diag.iso_drop_not_stream++;
        return;
    }
    hci_iso_hdr_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    ll_iso_unpack_hdr(packet, &hdr);
    g_lea_diag.last_iso_len = hdr.iso_sdu_length;

    const bool bad_pkt = (hdr.packet_status_flag != 0u ||
                          hdr.iso_sdu == NULL ||
                          hdr.iso_sdu_length == 0u ||
                          phon_lea_sdu_is_all_zero(hdr.iso_sdu, hdr.iso_sdu_length));
    if (bad_pkt) {
        g_lea_diag.iso_drop_psf++;
    }
    const uint32_t local_ts = has_ts ? phon_br50_lea_ble_ts_to_local_us(hdr.time_stamp) : 0u;

    spin_lock(&g_lea_req_lock);
    if (g_cis_hdl[0] == 0u) {
        if (bad_pkt) {
            spin_unlock(&g_lea_req_lock);
            return;
        }
        g_cis_hdl[0] = cis_hdl;
    } else if (cis_hdl != g_cis_hdl[0] && g_cis_hdl[1] == 0u) {
        if (bad_pkt) {
            spin_unlock(&g_lea_req_lock);
            return;
        }
        g_cis_hdl[1] = cis_hdl;
        /* Android opened 2 mono CISes (Left + Right): upgrade stream to 2-ch stereo! */
        if (g_sinks[0].nch != 2u && g_lea_req_dms != 0u) {
            const uint16_t oct = (g_lea_req_octets != 0u) ? g_lea_req_octets : hdr.iso_sdu_length;
            g_lea_req_ch = 2u;
            g_lea_req_br = 2u * (uint32_t)oct * 80000u / g_lea_req_dms;
            g_lea_open_req = true;
        }
    }

    const bool full_stereo_sdu = (!bad_pkt && g_lea_req_octets != 0u &&
                                  hdr.iso_sdu_length == (u16)(2u * g_lea_req_octets));
    /* Only enter dual-CIS stereo reassembly when two distinct Sink RX CIS handles are active;
     * never treat bidirectional Call (1 Sink + 1 Source ASE on 1 CIS) as dual-CIS stereo! */
    const bool expect_dual_cis = (g_cis_hdl[1] != 0u);
    if (!expect_dual_cis || full_stereo_sdu) {
        const uint8_t active_nch = g_sinks[0].nch;
        if (full_stereo_sdu && active_nch == 1u && g_lea_req_dms != 0u) {
            g_lea_req_ch = 2u;
            g_lea_req_br = 2u * (uint32_t)g_lea_req_octets * 80000u / g_lea_req_dms;
            g_lea_open_req = true;
            spin_unlock(&g_lea_req_lock);
            return;
        }
        spin_unlock(&g_lea_req_lock);
        if (bad_pkt) {
            g_lea_diag.plc_n++;
            (void)phon_br50_lea_push_lc3_frame(false, k_phon_lc3_err_pkt, 2u, local_ts);
        } else if (hdr.iso_sdu_length <= PHON_LEA_MAX_SDU) {
            (void)phon_br50_lea_push_lc3_frame(false, hdr.iso_sdu, hdr.iso_sdu_length, local_ts);
        }
        return;
    }

    /* Dual-CIS 12-slot timestamp-indexed stereo reassembly (handles out-of-order BN=2, FT <= 6 subevents). */
    if ((cis_hdl != g_cis_hdl[0] && cis_hdl != g_cis_hdl[1]) || g_cis_reasm_ptr == NULL) {
        spin_unlock(&g_lea_req_lock);
        return;
    }
    const bool upgrading_1_to_2 = (g_sinks[0].nch < 2u);

    uint32_t pre_plc_ts[PHON_LEA_DUAL_SLOTS];
    uint8_t  pre_plc_n = 0u;
    bool     emit_now = false;
    bool     emit_plc = false;
    uint16_t emit_len = 0u;
    uint32_t emit_ts  = 0u;
    uint8_t  stereo[PHON_LEA_MAX_SDU];

    phon_br50_lea_dual_reasm_step(g_cis_reasm_ptr,
                                 cis_hdl == g_cis_hdl[0], bad_pkt,
                                 hdr.iso_sdu, hdr.iso_sdu_length,
                                 has_ts, hdr.time_stamp, local_ts,
                                 g_lea_req_dms,
                                 pre_plc_ts, &pre_plc_n,
                                 &emit_now, &emit_plc,
                                 stereo, &emit_len, &emit_ts);
    spin_unlock(&g_lea_req_lock);
    if (upgrading_1_to_2) {
        return;
    }

    for (uint8_t i = 0u; i < pre_plc_n; ++i) {
        g_lea_diag.plc_n++;
        g_lea_diag.desync_flush_n++;
        (void)phon_br50_lea_push_lc3_frame(false, k_phon_lc3_err_pkt, 2u, pre_plc_ts[i]);
    }
    if (emit_now) {
        if (emit_plc) {
            g_lea_diag.plc_n++;
            (void)phon_br50_lea_push_lc3_frame(false, k_phon_lc3_err_pkt, 2u, emit_ts);
        } else {
            (void)phon_br50_lea_push_lc3_frame(false, stereo, emit_len, emit_ts);
        }
    }
}

static phon_lea_sink_ctx_t *sink_ctx(bool is_bis) { return &g_sinks[is_bis ? 1u : 0u]; }

static void *lea_plug_init(void *priv, struct stream_node *node)
{
    (void)priv;
    phon_lea_plug_hdl_t *h = zalloc(sizeof(*h));
    if (h == NULL) { return NULL; }
    h->node = node;
    node->type |= NODE_TYPE_FLOW_CTRL;
    return h;
}

static enum stream_node_state lea_plug_get_frame(void *file, struct stream_frame **pframe)
{
    phon_lea_plug_hdl_t *h = (phon_lea_plug_hdl_t *)file;
    phon_lea_sink_ctx_t *s = (h != NULL) ? h->sink : NULL;
    if (s == NULL) { *pframe = NULL; return NODE_STA_RUN | NODE_STA_SOURCE_NO_DATA; }
    phon_lea_slot_t slot;
    spin_lock(&s->lock);
    if (s->slots == NULL || s->count == 0u) {
        spin_unlock(&s->lock);
        if (s == &g_sinks[0]) { g_lea_diag.plug_get_empty++; }
        *pframe = NULL;
        return NODE_STA_RUN | NODE_STA_SOURCE_NO_DATA;
    }
    slot = s->slots[s->rd];
    s->rd = (uint8_t)((s->rd + 1u) % PHON_LEA_RING_SLOTS);
    --s->count;
    spin_unlock(&s->lock);
    if (s == &g_sinks[0]) { g_lea_diag.plug_get_ok++; }
    struct stream_frame *f = jlstream_get_frame(h->node->oport, slot.len);
    if (f == NULL) { *pframe = NULL; return NODE_STA_RUN; }
    memcpy(f->data, slot.data, slot.len);
    f->len = slot.len;
    if (slot.ts_us != 0u) {
        const uint32_t play_lat = (s == &g_sinks[0]) ? g_lea_play_latency_us : PHON_LEA_LATENCY_US;
        f->timestamp = ((slot.ts_us + play_lat) & 0x0fffffffu) * TIMESTAMP_US_DENOMINATOR;
        f->flags |= FRAME_FLAG_TIMESTAMP_ENABLE | FRAME_FLAG_UPDATE_TIMESTAMP;
    }
    *pframe = f;
    return NODE_STA_RUN;
}

static int lea_plug_ioctl(void *file, int cmd, int arg)
{
    phon_lea_plug_hdl_t *h = (phon_lea_plug_hdl_t *)file;
    if (h == NULL) { return -EINVAL; }
    if (cmd == NODE_IOC_SET_BTADDR) {
        h->sink = (phon_lea_sink_ctx_t *)(uintptr_t)arg;
        if (h->sink != NULL) { h->sink->node = h->node; }
        return 0;
    }
    if (cmd == NODE_IOC_GET_FMT) {
        struct stream_fmt *fmt = (struct stream_fmt *)(uintptr_t)arg;
        if (h->sink == NULL || fmt == NULL || h->sink->sample_rate_hz == 0u) { return -EAGAIN; }
        fmt->coding_type = AUDIO_CODING_LC3;
        fmt->sample_rate = (int)h->sink->sample_rate_hz;
        fmt->bit_rate    = (int)h->sink->bit_rate;
        fmt->frame_dms   = h->sink->frame_dms;
        fmt->channel_mode = (h->sink->nch >= 2u) ? AUDIO_CH_LR : AUDIO_CH_MIX;
        /* Match BLOB_LEA_SINK ble_to_local_time=1: Sync_LEAudio uses audio_jiffies_usec()
         * so dac_adpater_detect_timestamp triggers cleanly without external BLE ref clock. */
        stream_node_ioctl(h->node, NODE_UUID_BT_AUDIO_SYNC, NODE_IOC_SET_SYNC_NETWORK, AUDIO_NETWORK_LOCAL);
        return 0;
    }
    if (cmd == NODE_IOC_GET_FMT_EX) {
        struct stream_fmt_ex *ex = (struct stream_fmt_ex *)(uintptr_t)arg;
        if (ex != NULL) { ex->nplc_mode = 0; }
        return 1;
    }
    if (cmd == NODE_IOC_START) {
        h->started = true;
        if (h->sink != NULL) { h->sink->started = true; }
        (void)stream_node_ioctl(h->node, NODE_UUID_BT_AUDIO_SYNC, NODE_IOC_SYNCTS, 0);
    } else if (cmd == NODE_IOC_STOP || cmd == NODE_IOC_SUSPEND) {
        h->started = false;
        if (h->sink != NULL) { h->sink->started = false; }
    }
    return 0;
}

static void lea_plug_release(void *file)
{
    phon_lea_plug_hdl_t *h = (phon_lea_plug_hdl_t *)file;
    if (h != NULL && h->sink != NULL) { h->sink->node = NULL; h->sink->started = false; }
    free(file);
}

REGISTER_SOURCE_NODE_PLUG(phon_lea_source_plug) = {
    .uuid = NODE_UUID_LE_AUDIO_SINK, .init = lea_plug_init,
    .get_frame = lea_plug_get_frame, .ioctl = lea_plug_ioctl, .release = lea_plug_release,
};

int phon_br50_lea_open_sink_stream(bool is_bis, uint32_t sample_rate_hz,
                                  uint8_t frame_dms, uint8_t nch, uint32_t bit_rate)
{
    phon_lea_sink_ctx_t *s = sink_ctx(is_bis);
    if (!s->lock_init) { spin_lock_init(&s->lock); s->lock_init = true; }
    if (!is_bis) {
        phon_lea_ensure_cis_reasm_alloc();
    }
    phon_lea_reset_ble_ts_pll();
    phon_br50_lea_close_sink_stream(is_bis);
    phon_lea_slot_t *ring = zalloc(sizeof(phon_lea_slot_t) * PHON_LEA_RING_SLOTS);
    if (ring == NULL) { return -12; }
    phon_br50_lea_hold_clock();
    phon_br50_a2dp_hold_for_lea(true);
    (void)jlstream_init();
    spin_lock(&s->lock);
    s->slots = ring;
    s->sample_rate_hz = (sample_rate_hz != 0u) ? sample_rate_hz : 48000u;
    s->frame_dms = (frame_dms == 75u || frame_dms == 100u) ? frame_dms : 100u;
    s->nch = (nch >= 2u) ? 2u : 1u;
    s->bit_rate = (bit_rate != 0u) ? bit_rate : 96000u;
    s->rd = 0u; s->wr = 0u; s->count = 0u; s->pts_seeded = false; s->next_pts_us = 0u;
    spin_unlock(&s->lock);

    const char *node_name = is_bis ? PHON_LEA_BIS_NODE_NAME : PHON_LEA_MEDIA_NODE_NAME;
    struct jlstream *st = jlstream_pipeline_parse_by_node_name(PHON_LEA_PIPELINE_UUID, node_name);
    if (st == NULL) { st = jlstream_pipeline_parse(PHON_LEA_PIPELINE_UUID, NODE_UUID_LE_AUDIO_SINK); }
    if (st == NULL) {
        phon_br50_lea_close_sink_stream(is_bis);
        return -10;
    }
    jlstream_set_scene(st, STREAM_SCENE_LE_AUDIO);
    jlstream_node_ioctl(st, NODE_UUID_SOURCE, NODE_IOC_SET_BTADDR, (int)(uintptr_t)s);
    jlstream_ioctl(st, NODE_IOC_SET_CHANNEL, (s->nch >= 2u) ? AUDIO_CH_LR : AUDIO_CH_MIX);
    jlstream_set_callback(st, (void *)(uintptr_t)(is_bis ? 1u : 0u), lea_stream_callback);
    if (!is_bis) {
        phon_br50_lea_set_vcs_volume_state(g_lea_vol_raw, g_lea_vol_muted);
        g_lea_vol_opening = true;
    }
    const int start_rc = jlstream_start(st);
    if (!is_bis) {
        g_lea_vol_opening = false;
    }
    if (start_rc != 0) {
        jlstream_release(st);
        phon_br50_lea_close_sink_stream(is_bis);
        return -11;
    }
    spin_lock(&s->lock);
    s->stream = st;
    s->active = true;
    spin_unlock(&s->lock);
    if (!is_bis) {
        g_lea_vol_sync_req = true;
    }
    return PHON_OK;
}
void phon_br50_lea_close_sink_stream(bool is_bis)
{
    phon_lea_sink_ctx_t *s = sink_ctx(is_bis);
    if (s->stream != NULL) { jlstream_stop(s->stream, 50u); jlstream_release(s->stream); s->stream = NULL; }
    if (!s->lock_init) { spin_lock_init(&s->lock); s->lock_init = true; }
    spin_lock(&s->lock);
    phon_lea_slot_t *old_slots = s->slots;
    s->slots = NULL;
    s->active = false; s->started = false; s->pts_seeded = false; s->next_pts_us = 0u;
    s->rd = 0u; s->wr = 0u; s->count = 0u; s->node = NULL;
    spin_unlock(&s->lock);
    phon_br50_lea_release_clock_if_idle();
    if (old_slots != NULL) { free(old_slots); }
}
int phon_br50_lea_push_lc3_frame(bool is_bis, const uint8_t *data, uint16_t len, uint32_t ts_us)
{
    phon_lea_sink_ctx_t *s = sink_ctx(is_bis);
    if (!s->active || data == NULL || len == 0u || len > PHON_LEA_MAX_SDU) {
        if (!is_bis) { g_lea_diag.push_err++; }
        return PHON_ERR_STATE;
    }
    const uint32_t now_us = audio_jiffies_usec();
    spin_lock(&s->lock);
    if (!s->active || s->slots == NULL) {
        spin_unlock(&s->lock);
        if (!is_bis) { g_lea_diag.push_err++; }
        return PHON_ERR_STATE;
    }
    uint32_t frame_pts = ts_us;
    if (frame_pts != 0u) {
        s->next_pts_us = frame_pts + (uint32_t)((s->frame_dms != 0u) ? s->frame_dms : 100u) * 100u;
        s->pts_seeded  = true;
    } else {
        const uint32_t step_us = (uint32_t)((s->frame_dms != 0u) ? s->frame_dms : 100u) * 100u;
        if (!s->pts_seeded) {
            s->next_pts_us = now_us;
            s->pts_seeded = true;
        } else {
            const int32_t drift = (int32_t)(now_us - s->next_pts_us);
            if (drift > 35000 || drift < -35000) {
                s->next_pts_us = now_us;
            }
        }
        frame_pts = (s->next_pts_us != 0u) ? s->next_pts_us : 1u;
        s->next_pts_us += step_us;
    }
    if (s->count == PHON_LEA_RING_SLOTS) { s->rd = (uint8_t)((s->rd + 1u) % PHON_LEA_RING_SLOTS); --s->count; }
    s->slots[s->wr].len = len; s->slots[s->wr].ts_us = frame_pts;
    memcpy(s->slots[s->wr].data, data, len);
    s->wr = (uint8_t)((s->wr + 1u) % PHON_LEA_RING_SLOTS);
    ++s->count;
    struct stream_node *node = s->node;
    spin_unlock(&s->lock);
    if (!is_bis) { g_lea_diag.push_ok++; }
    if (node != NULL) { jlstream_wakeup_thread(NULL, node, NULL); }
    return PHON_OK;
}
void lea_profile_set_unicast_lc3_decoder_param(void *lc3_info)
{
    const phon_lea_lc3_cfg_t *cfg = (const phon_lea_lc3_cfg_t *)lc3_info;
    if (!g_cis_en || cfg == NULL) { return; }
    uint8_t ch = (cfg->num_channels != 0u) ? cfg->num_channels : 2u;
    uint8_t dms = (cfg->frame_duration != 0u) ? cfg->frame_duration : 100u;
    uint32_t rate = (cfg->sampling_frequency_hz != 0u) ? cfg->sampling_frequency_hz : 48000u;
    uint16_t oct = (cfg->octets_per_frame != 0u) ? cfg->octets_per_frame : 120u;
    /* ASCS Config_Codec runs at idle BLE connect time (before ASE Enable or CIS establishment).
     * Cache stream parameters here and only trigger jlstream open/reopen if ASE Enable or CIS
     * is already active, keeping Classic A2DP and 192 MHz clock free while LE Audio is idle. */
    spin_lock(&g_lea_req_lock);
    if (g_cis_hdl[1] != 0u) { ch = 2u; }
    g_lea_req_rate   = rate;
    g_lea_req_dms    = dms;
    g_lea_req_ch     = ch;
    g_lea_req_octets = oct;
    g_lea_req_br     = (uint32_t)ch * (uint32_t)oct * 80000u / dms;
    if ((g_lea_ase_enabled && g_cis_hdl[0] != 0u) || g_cis_hdl[0] != 0u || g_sinks[0].active) {
        g_lea_close_req = false;
        g_lea_open_req  = true;
    }
    spin_unlock(&g_lea_req_lock);
}
int lea_profile_unicast_lc3_decoder_data(void *buf, u16 len, u16 ts, u8 status)
{
    (void)ts;
    if (!g_cis_en || status != 0u) { return 0; }
    return (phon_br50_lea_push_lc3_frame(false, (const uint8_t *)buf, len, 0u) == PHON_OK) ? 0 : -1;
}
void lea_profile_stop_unicast_lc3_decoder(void)
{
    /* Preserve active HCI CIS handles (g_cis_hdl[0..1]) and Transport_Latency_C_To_P across
     * ASCS Disable (Pause) -> Enable (Resume) when the phone keeps the CIS link alive;
     * HCI 0x05 DISCONNECTION_COMPLETE clears g_cis_hdl[] when CIS actually tears down. */
    spin_lock(&g_lea_req_lock);
    g_lea_ase_enabled = false;
    g_lea_enabled_ase_cnt = 0u;
    g_lea_open_req = false;
    g_lea_close_req = true;
    if (g_cis_reasm_ptr != NULL) {
        phon_br50_lea_dual_reasm_reset(g_cis_reasm_ptr);
    }
    spin_unlock(&g_lea_req_lock);
    g_cis_streaming = false;
    phon_lea_reset_ble_ts_pll();
}
void lea_profile_ase_codec_configure_status(u16 con_hdl, u8 flag, u8 *param)
{
    (void)param;
    phon_lea_force_notify_source_loc(con_hdl);
    phon_lea_clear_stale_ase_cis_ids(con_hdl);
    g_lea_diag.ase_codec_n++;
    phon_log("[PHON:LEA ASE_CODEC con=0x%04x st=%u]\n", (unsigned)con_hdl, (unsigned)flag);
}
void lea_profile_ase_enable_status(u16 con_hdl, u8 flag, u8 *param)
{
    (void)param; (void)ascs_server_check_profile_connect_ok(con_hdl);
    (void)check_sink_ase_id_cis_is_streaming(1u);
    if (g_cis_en && g_mic_cis_hdl != 0u && !phon_br50_lea_mic_is_active() &&
        phon_lea_source_ase_is_active(con_hdl)) {
        phon_br50_lea_mic_request_start(g_mic_cis_hdl, con_hdl, g_mic_max_pdu, g_mic_bn);
    }
    if (g_cis_en && g_lea_req_rate != 0u) {
        spin_lock(&g_lea_req_lock);
        g_lea_ase_enabled = true;
        /* Only reopen the Sink decoder here if a Sink RX CIS is already established (e.g.
         * Pause->Resume while CIS stays alive). Fresh Sink CISes open in HCI 0x3e/0x19, and
         * mic-only Source ASE enables (Telegram voice notes) leave g_cis_hdl[0] == 0 so we
         * never open a dead Sink decoder during uplink-only capture. */
        if (g_cis_hdl[0] != 0u) {
            if (g_cis_hdl[1] != 0u && g_lea_req_ch < 2u) {
                const uint16_t oct = (g_lea_req_octets != 0u) ? g_lea_req_octets : 120u;
                const uint8_t  dms = (g_lea_req_dms != 0u) ? g_lea_req_dms : 100u;
                g_lea_req_ch = 2u;
                g_lea_req_br = 2u * (uint32_t)oct * 80000u / dms;
            }
            g_lea_close_req = false;
            g_lea_open_req  = true;
        }
        spin_unlock(&g_lea_req_lock);
    }
    g_lea_diag.ase_enable_n++;
    phon_log("[PHON:LEA ASE_ENABLE con=0x%04x st=%u]\n", (unsigned)con_hdl, (unsigned)flag);
}
void lea_profile_stop_unicast_lc3_encoder(void)
{
    phon_br50_lea_mic_request_stop(0u);
}
void lea_profile_ase_disable_status(u16 con_hdl, u8 flag, u8 *param)
{
    (void)flag; (void)param;
    /* Stop Sink decoder unconditionally, and halt Source mic uplink immediately whenever
     * Source ASE 3 is no longer ENABLING/STREAMING — before the phone sends LL_TERMINATE_IND
     * and btctrler calls ll_cis_destroy()/free(cis) while phon_mic is still pushing ISO TX! */
    lea_profile_stop_unicast_lc3_decoder();
    if (phon_br50_lea_mic_is_active() && !phon_lea_source_ase_is_active(con_hdl)) {
        phon_br50_lea_mic_request_stop(0u);
    }
    phon_lea_clear_stale_ase_cis_ids(con_hdl);
}
void phon_br50_lea_refresh_device_name(void)
{
    if (!g_lea_gatt_ready) { return; }
    const char *base = phon_hal_bt_get_device_name();
    if (base == NULL || base[0] == '\0') {
        const phon_board_descriptor_t *bd = phon_board_descriptor();
        base = (bd != NULL && bd->bt_name_classic != NULL) ? bd->bt_name_classic : PHON_BLE_NAME_CLASSIC;
    }
    static char s_lea_name[32];
    size_t blen = strlen(base);
    if (blen > PHON_DEVICE_NAME_MAX_BYTES) { blen = PHON_DEVICE_NAME_MAX_BYTES; }
    memcpy(s_lea_name, base, blen);
    s_lea_name[blen] = ' ';
    s_lea_name[blen + 1u] = 'L';
    s_lea_name[blen + 2u] = 'E';
    s_lea_name[blen + 3u] = '\0';
    le_audio_name_reset((u8 *)s_lea_name, (u8)(blen + 3u));
    if (g_cis_en && g_lea_con_handle == 0u) {
        g_lea_adv_restart_due_ms = phon_hal_uptime_ms() + 50u;
        g_lea_adv_restart_req = true;
    }
}
void phon_br50_lea_gatt_register(const uint8_t *user_profile_db)
{
    if (g_lea_gatt_ready) { return; }
    g_lea_gatt_ready = true;
    phon_br50_lea_refresh_device_name();
    if (!g_lea_hci_cb_reg) {
        g_lea_hci_cb_reg = true;
        g_lea_hci_cb.next = NULL;
        g_lea_hci_cb.callback = phon_lea_hci_event_cb;
        hci_add_event_handler(&g_lea_hci_cb);
    }
    if (user_profile_db != NULL) { le_audio_user_server_profile_init(user_profile_db); }
    le_audio_init(1u);
    /* Expose standard Front Left mono Source Audio Location (0x01) instead of SDK default 0x40. */
    pacs_server_set_source_audio_locations(0x00000001u);
    if (g_lea_con_handle != 0u) {
        g_lea_bat_notified_hdl = g_lea_con_handle;
        g_lea_bat_notified_pct = g_lea_bat_pct;
        battery_service_server_set_battery_value(g_lea_con_handle, g_lea_bat_pct);
    }
}
extern void phon_open_lea_register_iso_rx_cb(phon_iso_cb_t cb) __attribute__((weak));

void phon_br50_lea_unicast_init(void)
{
    if (g_unicast_ready) { return; }
    g_unicast_ready = true;
    (void)le_audio_unicast_sink_init(1u);
    if (phon_open_lea_register_iso_rx_cb != NULL) {
        g_sdk_iso_cb = NULL;
        phon_open_lea_register_iso_rx_cb(phon_lea_cis_iso_packet_handler);
    } else {
        phon_iso_cb_t *iso_slot = (phon_iso_cb_t *)(uintptr_t)(le_hci_stack + PHON_LE_HCI_STACK_ISO_CB_OFF);
        if (*iso_slot != phon_lea_cis_iso_packet_handler) {
            g_sdk_iso_cb = *iso_slot;
            *iso_slot = phon_lea_cis_iso_packet_handler;
        }
    }
}
void phon_br50_lea_poll(void)
{
    bool do_close = false;
    bool do_open = false;
    uint8_t acl_evt = 0u;
    uint32_t rate = 0u, br = 0u;
    uint8_t dms = 0u, ch = 0u;
    spin_lock(&g_lea_req_lock);
    if (g_lea_acl_evt_req != 0u) {
        acl_evt = g_lea_acl_evt_req;
        g_lea_acl_evt_req = 0u;
    }
    if (g_lea_close_req) {
        g_lea_close_req = false;
        do_close = true;
    }
    if (g_lea_open_req && g_cis_en) {
        g_lea_open_req = false;
        do_open = true;
        rate = g_lea_req_rate;
        dms  = g_lea_req_dms;
        ch   = g_lea_req_ch;
        br   = g_lea_req_br;
    }
    spin_unlock(&g_lea_req_lock);

    if (acl_evt == 1u) {
        phon_bt_lea_on_unicast_event(3u, 0u, 0u);
    } else if (acl_evt == 2u) {
        phon_bt_lea_on_unicast_event(4u, 0u, 0u);
    }

    if (do_close) {
        const bool was = g_sinks[0].active;
        phon_br50_lea_close_sink_stream(false);
        g_cis_streaming = false;
        if (was) { phon_bt_lea_on_unicast_event(2u, 0u, 0u); }
    }
    if (do_open && g_cis_en) {
        const uint32_t norm_rate = (rate != 0u) ? rate : 48000u;
        const uint8_t  norm_dms  = (dms == 75u || dms == 100u) ? dms : 100u;
        const uint8_t  norm_ch   = (ch >= 2u) ? 2u : 1u;
        const uint32_t norm_br   = (br != 0u) ? br : 96000u;
        if (g_sinks[0].active && g_sinks[0].stream != NULL &&
            g_sinks[0].sample_rate_hz == norm_rate &&
            g_sinks[0].frame_dms == norm_dms &&
            g_sinks[0].nch == norm_ch &&
            g_sinks[0].bit_rate == norm_br) {
            g_cis_streaming = true;
        } else {
            const int rc = phon_br50_lea_open_sink_stream(false, norm_rate, norm_dms, norm_ch, norm_br);
            g_lea_diag.open_n++;
            g_lea_diag.last_open_rc = rc;
            phon_log("[PHON:LEA OPEN rc=%d sr=%u dms=%u ch=%u br=%u]\n",
                    rc, (unsigned)norm_rate, (unsigned)norm_dms, (unsigned)norm_ch, (unsigned)norm_br);
            if (rc == PHON_OK) {
                g_cis_streaming = true;
                phon_bt_lea_on_unicast_event(1u, norm_rate, norm_ch);
            }
        }
    }
    const uint32_t now_ms = phon_hal_uptime_ms();
    if (g_lea_vol_sync_req) {
        g_lea_vol_sync_req = false;
        phon_br50_lea_sync_vcs_volume(g_lea_vol_raw, g_lea_vol_muted);
    }
    const u16 lea_hdl = g_lea_con_handle;
    if (lea_hdl != g_lea_conn_param_hdl) {
        g_lea_conn_param_hdl = lea_hdl;
        g_lea_conn_param_sent = false;
        g_lea_conn_param_due_ms = (lea_hdl != 0u) ? (now_ms + 1200u) : 0u;
    }
    if (lea_hdl != 0u && !g_lea_conn_param_sent &&
        (int32_t)(now_ms - g_lea_conn_param_due_ms) >= 0) {
        g_lea_conn_param_sent = true;
        const int cprc = ble_op_conn_param_request(lea_hdl, &g_lea_conn_param);
        phon_log("[PHON:LEA conn_param con=0x%04x 30-40ms to=6000ms rc=%d]\n",
                 (unsigned)lea_hdl, cprc);
    }
    if (g_lea_pacs_notify_req && (int32_t)(now_ms - g_lea_pacs_notify_due_ms) >= 0) {
        g_lea_pacs_notify_req = false;
        if (g_cis_en && g_lea_con_handle != 0u) {
            phon_lea_force_notify_source_loc(g_lea_con_handle);
        }
    }
    if (g_lea_adv_restart_req && (int32_t)(now_ms - g_lea_adv_restart_due_ms) >= 0) {
        g_lea_adv_restart_req = false;
        if (g_cis_en && g_unicast_ready && g_lea_con_handle == 0u) {
            phon_lea_start_adv(g_lea_targeted_adv, true);
        }
    } else if (g_cis_en && g_unicast_ready && g_lea_con_handle == 0u &&
               g_lea_targeted_adv && (int32_t)(now_ms - g_lea_targeted_until_ms) >= 0) {
        /* Targeted auto-reconnect window elapsed without bonded reconnect: fall back to
         * General Announcement (0x00) + General Discoverable (0x1A) for unbonded pairing. */
        g_lea_targeted_adv = false;
        phon_lea_start_adv(false, true);
    }
    phon_br50_lea_mic_poll();
}

bool phon_br50_lea_is_disconnecting(void)
{
    if (g_lea_disconn_pending_hdl == 0u) { return false; }
    if ((int32_t)(phon_hal_uptime_ms() - g_lea_disconn_deadline_ms) >= 0) {
        g_lea_disconn_pending_hdl = 0u;
        return false;
    }
    return true;
}

int phon_hal_bt_set_lea_cis_enabled(bool en)
{
    g_cis_en = en;
    if (en) {
        phon_lea_ensure_cis_reasm_alloc();
        /* Only bring up SDK LE Audio AFTER BT_STATUS_INIT_OK -> app_ble_init() so
         * 0x11b2f0 handles stay intact and Classic A2DP / AVRCP stays isolated on g_phon_edr_mac. */
        if (!phon_br50_bt_is_ready()) {
            return PHON_OK;
        }
        /* Pass NULL for user_profile_db so OpenS40 GATT stays on g_ble_hdl without
         * duplicating GAP/DIS/BAS inside le_audio_profile_data_phone. */
        if (!g_lea_gatt_ready) {
            phon_br50_lea_gatt_register(NULL);
        }
        if (!g_unicast_ready) {
            phon_br50_lea_unicast_init();
        }
        /* Start with fast 20..30 ms Targeted Announcement (0x01) for 20 s so bonded Android
         * auto-reconnects on its first scan cycle, then fall back to General (0x00). */
        g_lea_adv_restart_req = false;
        if (g_lea_con_handle == 0u && !phon_br50_lea_is_disconnecting()) {
            const uint32_t now_ms = phon_hal_uptime_ms();
            g_lea_targeted_adv = true;
            g_lea_targeted_until_ms = now_ms + PHON_LEA_TARGETED_ADV_WINDOW_MS;
            phon_lea_start_adv(true, true);
        } else if (phon_br50_lea_is_disconnecting()) {
            /* Previous LE ACL disconnect is still in flight; defer targeted adv until 0x05 arrives. */
            const uint32_t now_ms = phon_hal_uptime_ms();
            g_lea_targeted_adv = true;
            g_lea_targeted_until_ms = now_ms + PHON_LEA_TARGETED_ADV_WINDOW_MS;
            g_lea_adv_restart_due_ms = now_ms + 60u;
            g_lea_adv_restart_req = true;
        }
        return PHON_OK;
    }

    phon_br50_lea_mic_request_stop(0u);
    g_mic_cis_hdl = 0u;
    g_mic_max_pdu = 0u;
    g_mic_bn = 0u;
    g_lea_pacs_notify_req = false;
    spin_lock(&g_lea_req_lock);
    g_lea_adv_restart_req = false;
    g_lea_targeted_adv = false;
    g_lea_acl_evt_req = 0u;
    g_lea_ase_enabled = false;
    g_lea_enabled_ase_cnt = 0u;
    g_lea_open_req = false;
    g_lea_close_req = false;
    spin_unlock(&g_lea_req_lock);
    phon_lea_reset_cis_reassembly();
    if (g_unicast_ready) {
        bt_le_audio_adv_enable(0u);
        le_audio_set_discover_mode(0u);
        if (g_lea_con_handle != 0u) {
            g_lea_disconn_pending_hdl = g_lea_con_handle;
            g_lea_disconn_deadline_ms = phon_hal_uptime_ms() + 150u;
            (void)ll_hci_disconnect(g_lea_con_handle, 0x13u);
        }
    }
    g_lea_con_handle = 0u;
    g_lea_bat_notified_hdl = 0u;
    g_lea_bat_notified_pct = 0xFFu;
    const bool was = g_cis_streaming || g_sinks[0].active;
    phon_br50_lea_close_sink_stream(false);
    phon_br50_a2dp_hold_for_lea(false);
    phon_lea_free_cis_reasm();
    g_cis_streaming = false;
    if (was) { phon_bt_lea_on_unicast_event(2u, 0u, 0u); }
    return PHON_OK;
}
bool phon_br50_lea_is_enabled(void) { return g_cis_en; }
bool phon_br50_lea_is_connected(void) { return g_lea_con_handle != 0u; }
bool phon_br50_lea_get_peer_host(uint8_t out_mac[6], bool *out_streaming, bool *out_mic)
{
    const u16 hdl = g_lea_con_handle;
    if (hdl == 0u) { return false; }
    if (out_mac != NULL) {
        uint8_t mac[6] = {0};
        uint8_t *conn = (uint8_t *)le_hci_connection_for_handle(hdl);
        if (conn != NULL) {
            const uint8_t *sm = conn + 0x3cu;
            /* Prefer resolved Identity Address (sm+0x0e); fall back to peer BLE addr (sm+0x08). */
            bool id_nonzero = false;
            for (unsigned i = 0u; i < 6u; ++i) {
                if (sm[0x0eu + i] != 0u) { id_nonzero = true; break; }
            }
            memcpy(mac, id_nonzero ? (sm + 0x0eu) : (sm + 0x08u), 6u);
        }
        bool any = false;
        for (unsigned i = 0u; i < 6u; ++i) {
            if (mac[i] != 0u) { any = true; break; }
        }
        if (!any) {
            mac[0] = 0x02u; mac[1] = 0x4Cu; mac[2] = 0x45u; mac[3] = 0x41u;
            mac[4] = (uint8_t)(hdl >> 8); mac[5] = (uint8_t)(hdl & 0xFFu);
        }
        memcpy(out_mac, mac, 6u);
    }
    if (out_streaming != NULL) { *out_streaming = g_cis_streaming; }
    if (out_mic != NULL)       { *out_mic = phon_br50_lea_mic_is_active(); }
    return true;
}
void phon_br50_lea_disconnect_peer(void)
{
    const u16 hdl = g_lea_con_handle;
    if (hdl != 0u) {
        g_lea_disconn_pending_hdl = hdl;
        g_lea_disconn_deadline_ms = phon_hal_uptime_ms() + 350u;
        (void)ll_hci_disconnect(hdl, 0x13u);
    }
}
bool phon_br50_lea_is_cis_streaming(void) { return g_cis_streaming; }
bool phon_br50_lea_is_bis_streaming(void) { return g_sinks[1].active; }

bool phon_hal_bt_lea_diag(char *out, size_t max)
{
    if (out == NULL || max == 0u) { return false; }
    const phon_lea_sink_ctx_t *s0 = &g_sinks[0];
    int lea_lvl = 0, media_lvl = 0, vol_rc = 0;
    phon_br50_lea_get_volume_diag(&lea_lvl, &media_lvl, &vol_rc);
    (void)snprintf(out, max,
        "LEA en=%u gatt=%u unicast=%u con=0x%04x active=%u started=%u stream=%u cis=0x%04x/0x%04x\n"
        "LEA cfg sr=%u dms=%u ch=%u br=%u ring=%u open=%u(rc=%d) ase=%u/%u vol=%u/255(%d/16,m=%d,mute=%u,rc=%d)\n"
        "LEA cis req=%u(acl=%04x,cis=%04x,cig=%u,id=%u) est=%u(%04x,st=%02x) dp=%u dis=%u(%04x,r=%02x) acl_dis=%u(%04x,r=%02x)\n"
        "LEA iso rx=%u drop_st=%u drop_psf=%u plc=%u/%u last=%04x/%u/pb%u push=%u/%u plug=%u/%u wrap=%u/%u(in=%u,ld=%u)\n",
        (unsigned)g_cis_en, (unsigned)g_lea_gatt_ready, (unsigned)g_unicast_ready,
        (unsigned)g_lea_con_handle, (unsigned)s0->active, (unsigned)s0->started,
        (unsigned)g_cis_streaming, (unsigned)g_cis_hdl[0], (unsigned)g_cis_hdl[1],
        (unsigned)s0->sample_rate_hz, (unsigned)s0->frame_dms, (unsigned)s0->nch,
        (unsigned)s0->bit_rate, (unsigned)s0->count,
        (unsigned)g_lea_diag.open_n, (int)g_lea_diag.last_open_rc,
        (unsigned)g_lea_diag.ase_codec_n, (unsigned)g_lea_diag.ase_enable_n,
        (unsigned)g_lea_vol_raw, lea_lvl, media_lvl, (unsigned)g_lea_vol_muted, vol_rc,
        (unsigned)g_lea_diag.cis_req_n, (unsigned)g_lea_diag.last_cis_req_acl,
        (unsigned)g_lea_diag.last_cis_req_cis, (unsigned)g_lea_diag.last_cis_req_cig,
        (unsigned)g_lea_diag.last_cis_req_id, (unsigned)g_lea_diag.cis_est_n,
        (unsigned)g_lea_diag.last_cis_est_cis, (unsigned)g_lea_diag.last_cis_est_st,
        (unsigned)g_lea_diag.setup_dp_n,
        (unsigned)g_lea_diag.cis_disconn_n, (unsigned)g_lea_diag.last_cis_disconn_hdl,
        (unsigned)g_lea_diag.last_cis_disconn_reason,
        (unsigned)g_lea_diag.acl_disconn_n, (unsigned)g_lea_diag.last_acl_disconn_hdl,
        (unsigned)g_lea_diag.last_acl_disconn_reason,
        (unsigned)g_lea_diag.iso_rx_n, (unsigned)g_lea_diag.iso_drop_not_stream,
        (unsigned)g_lea_diag.iso_drop_psf, (unsigned)g_lea_diag.plc_n,
        (unsigned)g_lea_diag.desync_flush_n, (unsigned)g_lea_diag.last_iso_hdl,
        (unsigned)g_lea_diag.last_iso_len, (unsigned)g_lea_diag.last_iso_pb,
        (unsigned)g_lea_diag.push_ok, (unsigned)g_lea_diag.push_err,
        (unsigned)g_lea_diag.plug_get_ok, (unsigned)g_lea_diag.plug_get_empty,
        (unsigned)g_lea_diag.iso_wrap_n, (unsigned)g_lea_diag.iso_wrap_fix_n,
        (unsigned)g_lea_diag.last_wrap_in, (unsigned)g_lea_diag.last_wrap_load);
    const size_t used = strlen(out);
    if (used + 16u < max) {
        phon_br50_lea_mic_diag(out + used, max - used);
    }
    return true;
}
