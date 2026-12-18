/*
 * Deterministic Host Simulator: Differential DAC Cue Capture, JL_EQ 64-Band Slot
 * Capture, Hybrid ANC State, USB-C Composite (CDC + Custom HID), and BT/BLE GATT.
 */

#include "phon/proto/gatt_wire.h"
#include "phon/board/descriptor.h"
#include "phon/sim/sim_harness.h"
#if !PHON_APP_DOOM
#include "phon/dsp/peq_engine.h"
#endif
#include "phon/hal/audio_profile.h"
#include "phon/hal/audio_balance.h"
#include "phon/hal/graph_trace.h"
#include "phon/hal/sram.h"

#include <math.h>
#include <string.h>

extern void phon_sim_smart_anc_reset(void);
extern size_t phon_sim_smart_anc_push_dma_4ch(const int16_t *lff, const int16_t *lfb,
                                             const int16_t *rff, const int16_t *rfb, size_t frames);

#define SIM_CUE_MAX_FRAMES  24000u
#define SIM_EQ_MAX_SLOTS    76u
#define SIM_CDC_BUF_BYTES   65536u

static struct {
    bool                    dac_inited;
    int16_t                 cue_pcm[SIM_CUE_MAX_FRAMES * 2u];
    size_t                  cue_frames;
    uint32_t                cue_sr_hz;
    uint32_t                cue_writes;
    bool                    cue_blocking;

    float                   eq_l[SIM_EQ_MAX_SLOTS][5];
    float                   eq_r[SIM_EQ_MAX_SLOTS][5];
    size_t                  eq_count;
    bool                    eq_unavailable;
    uint32_t                eq_output_rate;
    float                   eq_preamp_l;
    float                   eq_preamp_r;

    uint8_t                 anc_sdk_mode;
    uint16_t                anc_fade_q14;
    uint16_t                anc_wind_q14;
    bool                    anc_adaptive;

    phon_hal_usb_hid_rx_cb_t usb_hid_cb;
    bool                    usb_enumerated;
    uint8_t                 cdc_rx[SIM_CDC_BUF_BYTES];
    size_t                  cdc_rx_r;
    size_t                  cdc_rx_w;
    char                    cdc_tx[SIM_CDC_BUF_BYTES];
    size_t                  cdc_tx_r;
    size_t                  cdc_tx_w;
    uint8_t                 hid_last_tx[64];
    size_t                  hid_last_tx_len;

    phon_hal_bt_event_cb_t   bt_evt_cb;
    phon_hal_gatt_cmd_cb_t   gatt_cmd_cb;
    phon_hal_gatt_ota_cb_t   gatt_ota_cb;
    phon_hal_bat_pct_cb_t    bat_pct_cb;
    bool                    bt_inited;
    bool                    ldac_en;
    bool                    lea_cis_en;
    bool                    auracast_scan;
    uint32_t                auracast_bid;
    bool                    auracast_enc;
    uint8_t                 auracast_code[16];
    uint8_t                 last_bat_pct;
    uint8_t                 last_beacon_flags;
    uint8_t                 telem_evt_id;
    uint16_t                telem_len;
    uint8_t                 telem_payload[512];
    uint32_t                telem_count;
    uint32_t                media_control_count;
    phon_media_control_t     last_media_control;
    uint32_t                media_volume_count;
    bool                    last_volume_increase;
    uint32_t                prepare_poweroff_count;
    uint32_t                classic_disconnect_all_count;
    uint32_t                classic_reconnect_count;

    /* Wave 3 D1/D2/D3 simulator state */
    bool                       mp_enabled;
    phon_bt_multipoint_policy_t mp_policy;
    uint8_t                    mp_active_slot;
    uint8_t                    mp_host_count;
    phon_bt_host_info_t         mp_hosts[PHON_BT_MAX_HOSTS];
    phon_hal_pairing_adv_cfg_t  pairing_adv;
    phon_hal_findmy_adv_cfg_t   findmy_adv;
    bool                       findmy_wake_en;
    uint16_t                   findmy_wake_interval_s;
    uint8_t                    findmy_burst_s;
    bool                       findmy_was_wake;
    char                       dev_name[PHON_DEVICE_NAME_MAX_BYTES + 1u];
} g_io;

void phon_sim_bt_audio_usb_reset(void)
{
    memset(&g_io, 0, sizeof(g_io));
    g_io.last_beacon_flags = PHON_BEACON_FLAG_CONNECTABLE;
    g_io.mp_enabled = true;
    g_io.mp_active_slot = 0xFFu;
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const char *def_name = (bd != NULL && bd->bt_name_classic != NULL) ? bd->bt_name_classic : PHON_BLE_NAME_CLASSIC;
    strncpy(g_io.dev_name, def_name, sizeof(g_io.dev_name) - 1u);
    phon_bt_pnp_cfg_t def_pnp = { false, PHON_BT_PNP_DEFAULT_SRC, PHON_BT_PNP_DEFAULT_VID,
                                  PHON_BT_PNP_DEFAULT_PID, PHON_BT_PNP_DEFAULT_VER };
    (void)phon_hal_bt_set_pnp_id(&def_pnp);
    phon_sim_smart_anc_reset();
}

void phon_hal_sram_poll(void) {}

void phon_hal_sram_get(phon_sram_stats_t *out)
{
    if (out != NULL) { *out = (phon_sram_stats_t){0}; }
}

unsigned phon_hal_sram_get_stacks(phon_sram_stack_t *out, unsigned capacity)
{
    (void)out;
    (void)capacity;
    return 0u;
}

int phon_hal_audio_init_diff_dac(void)
{
    g_io.dac_inited = true;
    return PHON_OK;
}

int phon_hal_audio_begin_cue(bool blocking)
{
    if (!g_io.dac_inited) { return PHON_ERR_STATE; }
    g_io.cue_frames   = 0u;
    g_io.cue_blocking = blocking;
    return PHON_OK;
}

void phon_hal_audio_end_cue(void) {}
int phon_hal_audio_cue_queued_frames(void) { return -1; }
bool phon_hal_audio_dispatch_async_cue(uint8_t cue_id) { (void)cue_id; return false; }
void phon_hal_audio_set_volume_pct(uint8_t pct) { (void)pct; }

int phon_hal_audio_write_cue_pcm(const int16_t *stereo_lr, size_t frames, uint32_t sr_hz, bool blocking)
{
    if (!g_io.dac_inited) {
        return PHON_ERR_STATE;
    }
    if ((frames > 0u && stereo_lr == NULL) || sr_hz == 0u) {
        return PHON_ERR_ARG;
    }
    size_t rem  = (g_io.cue_frames < SIM_CUE_MAX_FRAMES) ? (SIM_CUE_MAX_FRAMES - g_io.cue_frames) : 0u;
    size_t take = (frames > rem) ? rem : frames;
    if (take > 0u) {
        memcpy(&g_io.cue_pcm[g_io.cue_frames * 2u], stereo_lr, take * 2u * sizeof(int16_t));
    }
    g_io.cue_frames  += take;
    g_io.cue_sr_hz    = sr_hz;
    g_io.cue_blocking = blocking;
    g_io.cue_writes++;
    if (blocking && frames > 0u) {
        phon_hal_delay_ms((uint32_t)((frames * 1000u) / sr_hz));
    }
    return PHON_OK;
}

uint32_t phon_hal_eq_output_rate(void) { return g_io.eq_output_rate; }

bool phon_hal_eq_diagnostics(phon_eq_diag_t *out)
{
    if (out == NULL) { return false; }
    memset(out, 0, sizeof(*out));
    return true;
}

int phon_hal_audio_profile_set_enabled(bool enabled) { (void)enabled; return PHON_ERR_NOSUP; }
bool phon_hal_audio_profile_enabled(void) { return false; }
uint32_t phon_hal_audio_profile_counter(void) { return 0u; }

bool phon_hal_graph_trace_status(phon_graph_trace_status_t *out)
{
    (void)out;
    return false;
}

bool phon_hal_graph_trace_read(unsigned index, phon_graph_trace_point_t *out)
{
    (void)index;
    (void)out;
    return false;
}

const char *phon_hal_graph_task_name(uint32_t peer)
{
    (void)peer;
    return "?";
}
bool phon_hal_eq_profile(unsigned bands, phon_eq_profile_t *out)
{
    (void)bands;
    (void)out;
    return false;
}
int phon_hal_eq_bench(unsigned bands, phon_eq_profile_t *out)
{
    (void)bands;
    (void)out;
    return PHON_ERR_NOSUP;
}
bool phon_hal_ldac_profile(phon_ldac_profile_t *out) { (void)out; return false; }
bool phon_hal_eq_clock_diag(phon_eq_clock_diag_t *out) { (void)out; return false; }
bool phon_hal_eq_dac_event(phon_peq_dac_event_t *out) { (void)out; return false; }
int phon_hal_eq_worker_set(bool enabled) { return enabled ? PHON_ERR_NOSUP : PHON_OK; }
void phon_hal_eq_worker_diag(phon_eq_worker_diag_t *out)
{
    if (out != NULL) { memset(out, 0, sizeof(*out)); }
}

uint32_t phon_hal_audio_balance_run(unsigned *points)
{
    if (points != NULL) { *points = 0u; }
    return 0u;
}

bool phon_hal_audio_balance_read(unsigned index, phon_audio_balance_sample_t *out)
{
    (void)index;
    (void)out;
    return false;
}
bool phon_hal_eq_dac_first(phon_peq_dac_event_t *out) { (void)out; return false; }
bool phon_hal_dac_profile(phon_dac_profile_t *out) { (void)out; return false; }
bool phon_hal_dac_trace(bool startup, unsigned index, phon_dac_trace_point_t *out)
{
    (void)startup;
    (void)index;
    (void)out;
    return false;
}

void phon_sim_eq_set_output_rate(uint32_t sample_rate_hz)
{
    g_io.eq_output_rate = sample_rate_hz;
}

int phon_hal_eq_push_slots_lr(const float (*slots_l)[5], const float (*slots_r)[5], size_t count,
                             uint32_t sample_rate_hz, float preamp_l_db, float preamp_r_db,
                             const float (*driver_slots_l)[5],
                             const float (*driver_slots_r)[5], size_t driver_count)
{
    (void)sample_rate_hz;
    if (count > SIM_EQ_MAX_SLOTS || driver_count > count ||
        (driver_count > 0u && (driver_slots_l == NULL || driver_slots_r == NULL)) ||
        (count > 0u && (slots_l == NULL || slots_r == NULL))) {
        return PHON_ERR_ARG;
    }
    if (g_io.eq_unavailable) {
        return PHON_ERR_NOSUP;
    }
#if PHON_ENABLE_AUDIO_CODECS
    if (phon_peq_pack_slots(NULL, driver_slots_l, driver_count, slots_l, count) > count ||
        phon_peq_pack_slots(NULL, driver_slots_r, driver_count, slots_r, count) > count) {
        return PHON_ERR_ARG;
    }
    (void)phon_peq_pack_slots(g_io.eq_l, driver_slots_l, driver_count, slots_l, count);
    (void)phon_peq_pack_slots(g_io.eq_r, driver_slots_r, driver_count, slots_r, count);
#else
    if (count > 0u) {
        memcpy(g_io.eq_l, slots_l, count * sizeof(g_io.eq_l[0]));
        memcpy(g_io.eq_r, slots_r, count * sizeof(g_io.eq_r[0]));
    }
#endif
    g_io.eq_count    = count;
    g_io.eq_preamp_l = preamp_l_db;
    g_io.eq_preamp_r = preamp_r_db;
    return PHON_OK;
}

int phon_hal_eq_push_slots(const float (*slots_l)[5], const float (*slots_r)[5], size_t count,
                          uint32_t sample_rate_hz, float preamp_l_db, float preamp_r_db,
                          const float (*driver_slots)[5], size_t driver_count)
{
    return phon_hal_eq_push_slots_lr(slots_l, slots_r, count, sample_rate_hz,
                                    preamp_l_db, preamp_r_db,
                                    driver_slots, driver_slots, driver_count);
}

void phon_sim_eq_set_unavailable(bool unavailable)
{
    g_io.eq_unavailable = unavailable;
}

int phon_hal_eq_selftest(phon_eq_selftest_t *result)
{
    if (result == NULL) { return PHON_ERR_ARG; }
    memset(result, 0, sizeof(*result));
    return PHON_ERR_NOSUP;
}

int phon_hal_eq_selftest64(phon_eq_selftest_t *result)
{
    return phon_hal_eq_selftest(result);
}

bool phon_hal_anc_backend_ready(void)
{
    return false;
}

int phon_hal_anc_load_factory(const uint8_t *gains, size_t gains_size,
                             const phon_anc_coeff_layout_t *layout)
{
    (void)gains;
    (void)gains_size;
    (void)layout;
    return PHON_ERR_NOSUP;
}

void phon_hal_anc_hw_diag(phon_anc_hw_diag_t *diag)
{
    *diag = (phon_anc_hw_diag_t){ .setup_result = PHON_ERR_NOSUP };
}

void phon_hal_anc_vfs_probe(bool coefficients, phon_anc_vfs_record_t *record)
{
    (void)coefficients;
    if (record != NULL) {
        memset(record, 0, sizeof(*record));
        record->result = PHON_ERR_NOSUP;
    }
}

const uint8_t *phon_hal_anc_db_probe(bool coefficients, const phon_anc_vfs_record_t *vfs,
                                    phon_anc_db_record_t *record)
{
    (void)coefficients;
    (void)vfs;
    if (record != NULL) {
        *record = (phon_anc_db_record_t){ .result = PHON_ERR_NOSUP };
    }
    return NULL;
}

int phon_hal_anc_apply(uint8_t sdk_mode, uint16_t fade_q14, uint16_t wind_q14, bool adaptive_en)
{
    g_io.anc_sdk_mode = sdk_mode;
    g_io.anc_fade_q14 = fade_q14;
    g_io.anc_wind_q14 = wind_q14;
    g_io.anc_adaptive = adaptive_en;
    return PHON_OK;
}

int phon_hal_usb_init(phon_hal_usb_hid_rx_cb_t hid_cb)
{
    g_io.usb_hid_cb = hid_cb;
    return PHON_OK;
}

void phon_hal_usb_poll_vbus(bool vbus_present)
{
    g_io.usb_enumerated = vbus_present;
}

bool phon_hal_usb_cdc_is_open(void)
{
    return g_io.usb_enumerated;
}

size_t phon_hal_usb_cdc_read(uint8_t *out, size_t max_len)
{
    if (!g_io.usb_enumerated || out == NULL || max_len == 0u) {
        return 0u;
    }
    size_t n = 0u;
    while (n < max_len && g_io.cdc_rx_r != g_io.cdc_rx_w) {
        out[n++] = g_io.cdc_rx[g_io.cdc_rx_r];
        g_io.cdc_rx_r = (g_io.cdc_rx_r + 1u) % SIM_CDC_BUF_BYTES;
    }
    return n;
}

size_t phon_hal_usb_cdc_write(const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0u) {
        return 0u;
    }
    for (size_t i = 0u; i < len; i++) {
        g_io.cdc_tx[g_io.cdc_tx_w] = (char)data[i];
        g_io.cdc_tx_w = (g_io.cdc_tx_w + 1u) % SIM_CDC_BUF_BYTES;
        if (g_io.cdc_tx_w == g_io.cdc_tx_r) {
            g_io.cdc_tx_r = (g_io.cdc_tx_r + 1u) % SIM_CDC_BUF_BYTES;
        }
    }
    return len;
}

int phon_hal_usb_hid_send(const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0u || len > sizeof(g_io.hid_last_tx)) {
        return PHON_ERR_ARG;
    }
    memcpy(g_io.hid_last_tx, data, len);
    g_io.hid_last_tx_len = len;
    return PHON_OK;
}

int phon_hal_bt_init(phon_hal_bt_event_cb_t evt_cb, phon_hal_gatt_cmd_cb_t cmd_cb,
                    phon_hal_gatt_ota_cb_t ota_cb, phon_hal_bat_pct_cb_t bat_cb)
{
    g_io.bt_evt_cb   = evt_cb;
    g_io.gatt_cmd_cb = cmd_cb;
    g_io.gatt_ota_cb = ota_cb;
    g_io.bat_pct_cb  = bat_cb;
    g_io.bt_inited   = true;
    g_io.ldac_en     = true;
    g_io.lea_cis_en  = true;
    return PHON_OK;
}

int phon_hal_bt_set_ldac_enabled(bool en) { g_io.ldac_en = en; return PHON_OK; }
void phon_hal_bt_pause_a2dp(void) {}
void phon_hal_bt_disconnect_classic_all(void) { g_io.classic_disconnect_all_count++; }
void phon_hal_bt_reconnect_last_classic(void) { g_io.classic_reconnect_count++; }
uint32_t phon_sim_bt_classic_disconnect_all_count(void) { return g_io.classic_disconnect_all_count; }
uint32_t phon_sim_bt_classic_reconnect_count(void) { return g_io.classic_reconnect_count; }
bool phon_hal_bt_a2dp_snapshot(phon_a2dp_snapshot_t *out) { (void)out; return false; }
bool phon_hal_ble_diag(phon_ble_diag_t *out) { (void)out; return false; }
bool phon_hal_bt_lea_diag(char *out, size_t max) { (void)out; (void)max; return false; }
bool phon_hal_bt_ldac_diag(char *out, size_t max) { (void)out; (void)max; return false; }
void phon_hal_bt_prepare_poweroff(void) { g_io.prepare_poweroff_count++; }
void phon_hal_bt_media_control(phon_media_control_t control)
{
    g_io.last_media_control = control;
    g_io.media_control_count++;
}
void phon_hal_bt_step_media_volume(bool increase)
{
    g_io.last_volume_increase = increase;
    g_io.media_volume_count++;
}
uint32_t phon_sim_media_control_count(void) { return g_io.media_control_count; }
phon_media_control_t phon_sim_last_media_control(void) { return g_io.last_media_control; }
uint32_t phon_sim_media_volume_count(void) { return g_io.media_volume_count; }
bool phon_sim_last_volume_increase(void) { return g_io.last_volume_increase; }
uint32_t phon_sim_prepare_poweroff_count(void) { return g_io.prepare_poweroff_count; }
int phon_hal_bt_set_lea_cis_enabled(bool en) { g_io.lea_cis_en = en; return PHON_OK; }
int phon_hal_bt_auracast_scan(bool en) { g_io.auracast_scan = en; return PHON_OK; }

int phon_hal_bt_auracast_join(uint32_t broadcast_id, const uint8_t code16[16], bool encrypted)
{
    if (broadcast_id == 0u || (encrypted && code16 == NULL)) {
        return PHON_ERR_ARG;
    }
    g_io.auracast_scan = false;
    g_io.auracast_bid  = broadcast_id;
    g_io.auracast_enc  = encrypted;
    if (encrypted) {
        memcpy(g_io.auracast_code, code16, 16u);
    } else {
        memset(g_io.auracast_code, 0, 16u);
    }
    return PHON_OK;
}

int phon_hal_bt_auracast_leave(void)
{
    g_io.auracast_scan = false;
    g_io.auracast_bid  = 0u;
    g_io.auracast_enc  = false;
    memset(g_io.auracast_code, 0, 16u);
    return PHON_OK;
}

void phon_hal_bt_notify_battery_1pct(uint8_t pct) { g_io.last_bat_pct = pct; }
void phon_hal_bt_update_beacon_status(uint8_t pct, uint8_t beacon_flags)
{
    g_io.last_bat_pct = pct;
    g_io.last_beacon_flags = (uint8_t)(beacon_flags | PHON_BEACON_FLAG_CONNECTABLE);
}

int phon_hal_gatt_notify_telemetry(uint8_t evt_id, const uint8_t *payload, uint16_t len)
{
    if (len > sizeof(g_io.telem_payload) || (len > 0u && payload == NULL)) {
        return PHON_ERR_ARG;
    }
    g_io.telem_evt_id = evt_id;
    g_io.telem_len    = len;
    if (len > 0u) {
        memcpy(g_io.telem_payload, payload, len);
    }
    g_io.telem_count++;
    return PHON_OK;
}

int phon_hal_bt_multipoint_set_enabled(bool enabled)
{
    g_io.mp_enabled = enabled;
    return PHON_OK;
}

int phon_hal_bt_multipoint_set_policy(phon_bt_multipoint_policy_t policy)
{
    if ((uint8_t)policy > (uint8_t)PHON_BT_MP_POLICY_MANUAL_LOCK) {
        return PHON_ERR_ARG;
    }
    g_io.mp_policy = policy;
    return PHON_OK;
}

uint8_t phon_hal_bt_multipoint_get_hosts(phon_bt_host_info_t *out, uint8_t max_hosts,
                                        uint8_t *out_active_slot)
{
    if (out_active_slot != NULL) {
        *out_active_slot = g_io.mp_active_slot;
    }
    uint8_t cnt = g_io.mp_host_count;
    if (cnt > PHON_BT_MAX_HOSTS) { cnt = PHON_BT_MAX_HOSTS; }
    if (out != NULL && max_hosts > 0u) {
        uint8_t copy = (cnt < max_hosts) ? cnt : max_hosts;
        if (copy > 0u) {
            memcpy(out, g_io.mp_hosts, (size_t)copy * sizeof(phon_bt_host_info_t));
        }
    }
    return cnt;
}

int phon_hal_bt_multipoint_switch_active(uint8_t slot)
{
    if (slot >= g_io.mp_host_count ||
        (g_io.mp_hosts[slot].flags & PHON_BT_HOST_FLAG_CONNECTED) == 0u) {
        return PHON_ERR_ARG;
    }
    for (uint8_t i = 0u; i < g_io.mp_host_count; ++i) {
        g_io.mp_hosts[i].flags &= (uint8_t)~PHON_BT_HOST_FLAG_ACTIVE_SRC;
    }
    g_io.mp_hosts[slot].flags |= PHON_BT_HOST_FLAG_ACTIVE_SRC;
    g_io.mp_active_slot = slot;
    return PHON_OK;
}

int phon_hal_bt_multipoint_disconnect_host(uint8_t slot)
{
    if (slot >= g_io.mp_host_count ||
        (g_io.mp_hosts[slot].flags & PHON_BT_HOST_FLAG_CONNECTED) == 0u) {
        return PHON_ERR_ARG;
    }
    g_io.mp_hosts[slot].flags &= (uint8_t)~(PHON_BT_HOST_FLAG_CONNECTED |
                                            PHON_BT_HOST_FLAG_A2DP |
                                            PHON_BT_HOST_FLAG_HFP |
                                            PHON_BT_HOST_FLAG_ACTIVE_SRC);
    if (g_io.mp_active_slot == slot) {
        g_io.mp_active_slot = 0xFFu;
    }
    return PHON_OK;
}

int phon_hal_bt_set_pairing_adv(const phon_hal_pairing_adv_cfg_t *cfg)
{
    if (cfg == NULL) { return PHON_ERR_ARG; }
    g_io.pairing_adv = *cfg;
    return PHON_OK;
}

int phon_hal_bt_set_findmy_adv(const phon_hal_findmy_adv_cfg_t *cfg)
{
    if (cfg == NULL) { return PHON_ERR_ARG; }
    g_io.findmy_adv = *cfg;
    return PHON_OK;
}

int phon_hal_bt_schedule_findmy_wake(bool enabled, uint16_t wake_interval_s, uint8_t burst_s)
{
    g_io.findmy_wake_en = enabled;
    g_io.findmy_wake_interval_s = wake_interval_s;
    g_io.findmy_burst_s = burst_s;
    return PHON_OK;
}

bool phon_hal_bt_was_findmy_wake(void)
{
    const bool v = g_io.findmy_was_wake;
    g_io.findmy_was_wake = false;
    return v;
}

const char *phon_hal_bt_get_device_name(void)
{
    if (g_io.dev_name[0] == '\0') {
        strncpy(g_io.dev_name, PHON_BLE_NAME_CLASSIC, sizeof(g_io.dev_name) - 1u);
    }
    return g_io.dev_name;
}

int phon_hal_bt_set_device_name(const char *utf8_name)
{
    if (utf8_name == NULL) { return PHON_ERR_ARG; }
    const size_t n = strlen(utf8_name);
    if (n == 0u || n > PHON_DEVICE_NAME_MAX_BYTES) { return PHON_ERR_ARG; }
    for (size_t i = 0u; i < n; ++i) {
        const uint8_t c = (uint8_t)utf8_name[i];
        if (c < 0x20u || c == 0x7Fu) { return PHON_ERR_ARG; }
    }
    memcpy(g_io.dev_name, utf8_name, n);
    g_io.dev_name[n] = '\0';
    return PHON_OK;
}

static phon_bt_pnp_cfg_t g_sim_pnp_cfg = {
    .enabled          = false,
    .vendor_id_source = PHON_BT_PNP_DEFAULT_SRC,
    .vendor_id        = PHON_BT_PNP_DEFAULT_VID,
    .product_id       = PHON_BT_PNP_DEFAULT_PID,
    .version          = PHON_BT_PNP_DEFAULT_VER,
};

void phon_hal_bt_get_pnp_id(phon_bt_pnp_cfg_t *out)
{
    if (out != NULL) { *out = g_sim_pnp_cfg; }
}

int phon_hal_bt_set_pnp_id(const phon_bt_pnp_cfg_t *cfg)
{
    if (cfg == NULL) { return PHON_ERR_ARG; }
    if (cfg->enabled) {
        if ((cfg->vendor_id_source != 0x01u && cfg->vendor_id_source != 0x02u) ||
            cfg->vendor_id == 0u || cfg->vendor_id == 0xFFFFu) {
            return PHON_ERR_ARG;
        }
        g_sim_pnp_cfg = *cfg;
    } else {
        g_sim_pnp_cfg.enabled          = false;
        g_sim_pnp_cfg.vendor_id_source = PHON_BT_PNP_DEFAULT_SRC;
        g_sim_pnp_cfg.vendor_id        = PHON_BT_PNP_DEFAULT_VID;
        g_sim_pnp_cfg.product_id       = PHON_BT_PNP_DEFAULT_PID;
        g_sim_pnp_cfg.version          = PHON_BT_PNP_DEFAULT_VER;
    }
    return PHON_OK;
}

/* Simulator Inspection & Injection Helpers */
bool phon_sim_audio_is_diff_dac_inited(void) { return g_io.dac_inited; }
size_t phon_sim_audio_get_cue_frames(int16_t *out_lr, size_t max_frames, uint32_t *out_sr)
{
    if (out_sr != NULL) { *out_sr = g_io.cue_sr_hz; }
    size_t n = (g_io.cue_frames < max_frames) ? g_io.cue_frames : max_frames;
    if (out_lr != NULL && n > 0u) { memcpy(out_lr, g_io.cue_pcm, n * 2u * sizeof(int16_t)); }
    return g_io.cue_frames;
}
uint32_t phon_sim_audio_get_cue_write_count(void) { return g_io.cue_writes; }
bool phon_sim_audio_last_cue_was_blocking(void) { return g_io.cue_blocking; }
void phon_sim_audio_clear_cues(void) { g_io.cue_frames = 0u; g_io.cue_writes = 0u; }

size_t phon_sim_eq_get_pushed_count(float *out_pl, float *out_pr)
{
    if (out_pl != NULL) { *out_pl = g_io.eq_preamp_l; }
    if (out_pr != NULL) { *out_pr = g_io.eq_preamp_r; }
    return g_io.eq_count;
}
int phon_sim_eq_get_slot(size_t idx, float out_l[5], float out_r[5])
{
    if (idx >= g_io.eq_count) { return PHON_ERR_ARG; }
    if (out_l != NULL) { memcpy(out_l, g_io.eq_l[idx], sizeof(g_io.eq_l[0])); }
    if (out_r != NULL) { memcpy(out_r, g_io.eq_r[idx], sizeof(g_io.eq_r[0])); }
    return PHON_OK;
}
uint8_t phon_sim_anc_get_sdk_mode(uint16_t *f, uint16_t *w, bool *adp)
{
    if (f != NULL) { *f = g_io.anc_fade_q14; }
    if (w != NULL) { *w = g_io.anc_wind_q14; }
    if (adp != NULL) { *adp = g_io.anc_adaptive; }
    return g_io.anc_sdk_mode;
}

size_t phon_sim_anc_push_dma_4ch(const int16_t *lff, const int16_t *lfb,
                                const int16_t *rff, const int16_t *rfb, size_t frames)
{
    return phon_sim_smart_anc_push_dma_4ch(lff, lfb, rff, rfb, frames);
}

size_t phon_sim_anc_feed_synth_4ch(size_t frames, int16_t amp, float freq_hz)
{
    size_t pushed = 0u;
    int16_t lff[64], lfb[64], rff[64], rfb[64];
    const float w = 2.0f * 3.14159265f * freq_hz / 46875.0f;
    while (pushed < frames) {
        const size_t chunk = (frames - pushed) < 64u ? (frames - pushed) : 64u;
        for (size_t i = 0u; i < chunk; ++i) {
            const float s = sinf(w * (float)(pushed + i));
            const int16_t v = (int16_t)((float)amp * s);
            lff[i] = v;
            lfb[i] = (int16_t)(v / 4);
            rff[i] = v;
            rfb[i] = (int16_t)(v / 4);
        }
        const size_t n = phon_sim_smart_anc_push_dma_4ch(lff, lfb, rff, rfb, chunk);
        pushed += n;
        if (n < chunk) { break; }
    }
    return pushed;
}

bool phon_sim_usb_is_enumerated(void) { return g_io.usb_enumerated; }
void phon_sim_usb_inject_cdc_rx(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    for (size_t i = 0u; p != NULL && i < len; i++) {
        g_io.cdc_rx[g_io.cdc_rx_w] = p[i];
        g_io.cdc_rx_w = (g_io.cdc_rx_w + 1u) % SIM_CDC_BUF_BYTES;
    }
}
size_t phon_sim_usb_drain_cdc_tx(char *out_buf, size_t max_len)
{
    if (out_buf == NULL || max_len == 0u) { return 0u; }
    size_t n = 0u;
    while (n + 1u < max_len && g_io.cdc_tx_r != g_io.cdc_tx_w) {
        out_buf[n++] = g_io.cdc_tx[g_io.cdc_tx_r];
        g_io.cdc_tx_r = (g_io.cdc_tx_r + 1u) % SIM_CDC_BUF_BYTES;
    }
    out_buf[n] = '\0';
    return n;
}
void phon_sim_usb_inject_hid_rx(const uint8_t *report, size_t len)
{
    if (g_io.usb_hid_cb != NULL && report != NULL) { g_io.usb_hid_cb(report, len); }
}
size_t phon_sim_usb_get_last_hid_tx(uint8_t *out_buf, size_t max_len)
{
    size_t n = (g_io.hid_last_tx_len < max_len) ? g_io.hid_last_tx_len : max_len;
    if (out_buf != NULL && n > 0u) { memcpy(out_buf, g_io.hid_last_tx, n); }
    return g_io.hid_last_tx_len;
}

void phon_sim_bt_fire_event(phon_bt_event_id_t evt, uint32_t arg)
{
    if (g_io.bt_evt_cb != NULL) { g_io.bt_evt_cb(evt, arg); }
}
int phon_sim_gatt_send_cmd(const uint8_t *rx, uint16_t rx_len, uint8_t *tx, uint16_t *tx_inout_len)
{
    return (g_io.gatt_cmd_cb != NULL) ? g_io.gatt_cmd_cb(rx, rx_len, tx, tx_inout_len) : PHON_ERR_STATE;
}
int phon_sim_gatt_send_ota_chunk(const uint8_t *chunk, uint16_t len)
{
    return (g_io.gatt_ota_cb != NULL) ? g_io.gatt_ota_cb(chunk, len) : PHON_ERR_STATE;
}
uint8_t phon_sim_bt_poll_bat_cb(void) { return (g_io.bat_pct_cb != NULL) ? g_io.bat_pct_cb() : 0u; }
uint8_t phon_sim_bt_get_last_notified_bat_pct(void) { return g_io.last_bat_pct; }
uint8_t phon_sim_bt_get_last_beacon_flags(void) { return g_io.last_beacon_flags; }
uint16_t phon_sim_gatt_get_last_telemetry(uint8_t *out_id, uint8_t *out_pl, uint16_t max_len, uint32_t *out_cnt)
{
    if (out_id != NULL) { *out_id = g_io.telem_evt_id; }
    if (out_cnt != NULL) { *out_cnt = g_io.telem_count; }
    uint16_t n = (g_io.telem_len < max_len) ? g_io.telem_len : max_len;
    if (out_pl != NULL && n > 0u) { memcpy(out_pl, g_io.telem_payload, n); }
    return g_io.telem_len;
}
bool phon_sim_bt_is_ldac_enabled(void) { return g_io.ldac_en; }
bool phon_sim_bt_is_lea_cis_enabled(void) { return g_io.lea_cis_en; }
bool phon_sim_bt_is_auracast_scanning(void) { return g_io.auracast_scan; }
uint32_t phon_sim_bt_get_auracast_joined_id(bool *out_enc, uint8_t out_code16[16])
{
    if (out_enc != NULL) { *out_enc = g_io.auracast_enc; }
    if (out_code16 != NULL) { memcpy(out_code16, g_io.auracast_code, 16u); }
    return g_io.auracast_bid;
}
