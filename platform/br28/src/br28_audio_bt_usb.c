/*
 * JL701N (br28) Platform Skeleton: Audio/EQ/ANC, BT Radio & USB HAL Stubs.
 *
 * Keeps the complete s40_hal contract satisfied for cross-compilation and
 * linking on pi32v2 (r3 +fprev1), ready for incremental JL701N SDK bring-up
 * (jlstream, EQ_CORE_V1, FFT_EXT, 20-order JL_ANC, google_fps.a, LE Audio).
 */

#include "phon/proto/gatt_wire.h"
#include "s40/hal/audio_balance.h"
#include "s40/hal/audio_hw.h"
#include "s40/hal/audio_profile.h"
#include "s40/hal/bt_radio.h"
#include "s40/hal/graph_trace.h"
#include "s40/hal/types.h"
#include "s40/hal/usb.h"
#include "s40/util/ringbuf.h"

#include <string.h>

static uint8_t g_br28_cdc_rx_mem[64];
static s40_ringbuf_t g_br28_cdc_rx;
static bool g_br28_usb_ready;

/* ==========================================================================
 * Audio DAC, Cue, EQ & Profiling
 * ========================================================================== */
int s40_hal_audio_init_diff_dac(void) { return S40_OK; }
int s40_hal_audio_begin_cue(bool blocking) { (void)blocking; return S40_OK; }
void s40_hal_audio_end_cue(void) {}
int s40_hal_audio_cue_queued_frames(void) { return -1; }
bool s40_hal_audio_dispatch_async_cue(uint8_t cue_id) { (void)cue_id; return false; }

int s40_hal_audio_write_cue_pcm(const int16_t *stereo_lr, size_t frames,
                                uint32_t sr_hz, bool blocking)
{
    (void)stereo_lr;
    (void)frames;
    (void)sr_hz;
    (void)blocking;
    return S40_OK;
}

uint32_t s40_hal_eq_output_rate(void) { return 48000u; }

int s40_hal_eq_push_slots(const float (*slots_l)[5], const float (*slots_r)[5],
                          size_t count, uint32_t sample_rate_hz,
                          float preamp_l_db, float preamp_r_db,
                          const float (*driver_slots)[5], size_t driver_count)
{
    return s40_hal_eq_push_slots_lr(slots_l, slots_r, count, sample_rate_hz,
                                    preamp_l_db, preamp_r_db,
                                    driver_slots, driver_slots, driver_count);
}

int s40_hal_eq_push_slots_lr(const float (*slots_l)[5], const float (*slots_r)[5],
                             size_t count, uint32_t sample_rate_hz,
                             float preamp_l_db, float preamp_r_db,
                             const float (*driver_slots_l)[5],
                             const float (*driver_slots_r)[5], size_t driver_count)
{
    (void)slots_l;
    (void)slots_r;
    (void)count;
    (void)sample_rate_hz;
    (void)preamp_l_db;
    (void)preamp_r_db;
    (void)driver_slots_l;
    (void)driver_slots_r;
    (void)driver_count;
    return S40_OK;
}

bool s40_hal_eq_diagnostics(s40_eq_diag_t *out)
{
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    return false;
}

int s40_hal_eq_worker_set(bool enabled) { (void)enabled; return S40_ERR_NOSUP; }
void s40_hal_eq_worker_diag(s40_eq_worker_diag_t *out)
{
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
}

int s40_hal_eq_selftest(s40_eq_selftest_t *result)
{
    if (result != NULL) {
        memset(result, 0, sizeof(*result));
    }
    return S40_ERR_NOSUP;
}

int s40_hal_eq_selftest64(s40_eq_selftest_t *result)
{
    return s40_hal_eq_selftest(result);
}

int s40_hal_audio_profile_set_enabled(bool enabled) { (void)enabled; return S40_ERR_NOSUP; }
bool s40_hal_audio_profile_enabled(void) { return false; }
uint32_t s40_hal_audio_profile_counter(void) { return 0u; }
bool s40_hal_eq_profile(unsigned bands, s40_eq_profile_t *out) { (void)bands; (void)out; return false; }
int s40_hal_eq_bench(unsigned bands, s40_eq_profile_t *out) { (void)bands; (void)out; return S40_ERR_NOSUP; }
bool s40_hal_ldac_profile(s40_ldac_profile_t *out) { (void)out; return false; }
bool s40_hal_eq_clock_diag(s40_eq_clock_diag_t *out) { (void)out; return false; }
bool s40_hal_eq_dac_event(s40_peq_dac_event_t *out) { (void)out; return false; }
bool s40_hal_eq_dac_first(s40_peq_dac_event_t *out) { (void)out; return false; }
bool s40_hal_dac_profile(s40_dac_profile_t *out) { (void)out; return false; }
bool s40_hal_dac_trace(bool startup, unsigned index, s40_dac_trace_point_t *out)
{
    (void)startup;
    (void)index;
    (void)out;
    return false;
}

uint32_t s40_hal_audio_balance_run(unsigned *points)
{
    if (points != NULL) {
        *points = 0u;
    }
    return 0u;
}

bool s40_hal_audio_balance_read(unsigned index, s40_audio_balance_sample_t *out)
{
    (void)index;
    (void)out;
    return false;
}

bool s40_hal_graph_trace_status(s40_graph_trace_status_t *out) { (void)out; return false; }
bool s40_hal_graph_trace_read(unsigned index, s40_graph_trace_point_t *out) { (void)index; (void)out; return false; }
const char *s40_hal_graph_task_name(uint32_t peer) { (void)peer; return NULL; }

/* ==========================================================================
 * ANC (br28 supports up to 20 biquad orders per channel)
 * ========================================================================== */
bool s40_hal_anc_backend_ready(void) { return false; }

int s40_hal_anc_load_factory(const uint8_t *gains, size_t gains_size,
                             const s40_anc_coeff_layout_t *layout)
{
    (void)gains;
    (void)gains_size;
    (void)layout;
    return S40_ERR_NOSUP;
}

void s40_hal_anc_hw_diag(s40_anc_hw_diag_t *diag)
{
    if (diag != NULL) {
        memset(diag, 0, sizeof(*diag));
        diag->setup_result = S40_ERR_NOSUP;
    }
}

void s40_hal_anc_vfs_probe(bool coefficients, s40_anc_vfs_record_t *record)
{
    (void)coefficients;
    if (record != NULL) {
        memset(record, 0, sizeof(*record));
        record->result = S40_ERR_NOSUP;
    }
}

const uint8_t *s40_hal_anc_db_probe(bool coefficients, const s40_anc_vfs_record_t *vfs,
                                    s40_anc_db_record_t *record)
{
    (void)coefficients;
    (void)vfs;
    if (record != NULL) {
        memset(record, 0, sizeof(*record));
        record->result = S40_ERR_NOSUP;
    }
    return NULL;
}

static uint8_t  g_br28_anc_mode;
static uint16_t g_br28_anc_fade_q14;
static uint16_t g_br28_anc_wind_q14;
static bool     g_br28_anc_adaptive;
static uint8_t  g_br28_media_duck_pct;

int s40_hal_anc_apply(uint8_t sdk_mode, uint16_t fade_q14, uint16_t wind_q14, bool adaptive_en)
{
    g_br28_anc_mode     = sdk_mode;
    g_br28_anc_fade_q14 = fade_q14;
    g_br28_anc_wind_q14 = wind_q14;
    g_br28_anc_adaptive = adaptive_en;
    return S40_OK;
}

int s40_hal_anc_set_channel_gains_q14(uint16_t lff_q14, uint16_t lfb_q14,
                                      uint16_t rff_q14, uint16_t rfb_q14)
{
    (void)lff_q14;
    (void)lfb_q14;
    (void)rff_q14;
    (void)rfb_q14;
    return S40_OK;
}

int s40_hal_anc_set_anti_shock_drc(bool enabled, uint16_t threshold_10b, uint8_t ratio)
{
    (void)enabled;
    (void)threshold_10b;
    (void)ratio;
    return S40_OK;
}

int s40_hal_anc_set_overlay(const s40_anc_overlay_t *overlay)
{
    if (overlay == NULL) {
        return S40_ERR_ARG;
    }
    return S40_OK;
}

int s40_hal_anc_dma_enable(bool enabled) { (void)enabled; return S40_OK; }

size_t s40_hal_anc_dma_read_4ch(int16_t *lff, int16_t *lfb,
                                int16_t *rff, int16_t *rfb, size_t max_frames)
{
    (void)lff;
    (void)lfb;
    (void)rff;
    (void)rfb;
    (void)max_frames;
    return 0u;
}

void s40_hal_anc_set_dac_cmp_enabled(bool enabled) { (void)enabled; }
void s40_hal_audio_set_media_duck_pct(uint8_t duck_pct) { g_br28_media_duck_pct = duck_pct; }
uint16_t s40_hal_audio_get_playback_level_q15(void) { return 0u; }

/* ==========================================================================
 * Bluetooth Classic / BLE / LE Audio / Auracast
 * ========================================================================== */
int s40_hal_bt_init(s40_hal_bt_event_cb_t evt_cb, s40_hal_gatt_cmd_cb_t cmd_cb,
                    s40_hal_gatt_ota_cb_t ota_cb, s40_hal_bat_pct_cb_t bat_cb)
{
    (void)evt_cb;
    (void)cmd_cb;
    (void)ota_cb;
    (void)bat_cb;
    return S40_OK;
}

static bool g_br28_ldac_en;
static bool g_br28_lea_cis_en;
static bool g_br28_multipoint_en;
static s40_bt_multipoint_policy_t g_br28_multipoint_policy;
static uint32_t g_br28_classic_disconnect_count;
static uint32_t g_br28_classic_reconnect_count;
static uint8_t  g_br28_last_battery_pct;
static uint8_t  g_br28_beacon_flags;

bool s40_hal_bt_a2dp_snapshot(s40_a2dp_snapshot_t *out)
{
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    return false;
}

bool s40_hal_ble_diag(s40_ble_diag_t *out)
{
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    return false;
}

bool s40_hal_bt_lea_diag(char *out, size_t max)
{
    (void)out;
    (void)max;
    return false;
}

bool s40_hal_bt_ldac_diag(char *out, size_t max)
{
    (void)out;
    (void)max;
    return false;
}

int s40_hal_bt_set_ldac_enabled(bool en) { g_br28_ldac_en = en; return S40_OK; }
void s40_hal_bt_pause_a2dp(void) {}
void s40_hal_bt_disconnect_classic_all(void) { ++g_br28_classic_disconnect_count; }
void s40_hal_bt_reconnect_last_classic(void) { ++g_br28_classic_reconnect_count; }
void s40_hal_bt_prepare_poweroff(void) { g_br28_lea_cis_en = false; }
void s40_hal_bt_media_control(s40_media_control_t control) { (void)control; }
void s40_hal_bt_step_media_volume(bool increase) { (void)increase; }
int s40_hal_bt_set_lea_cis_enabled(bool en) { g_br28_lea_cis_en = en; return S40_OK; }
int s40_hal_bt_auracast_scan(bool en) { (void)en; return S40_OK; }

int s40_hal_bt_auracast_join(uint32_t broadcast_id, const uint8_t code16[16], bool encrypted)
{
    (void)broadcast_id;
    (void)code16;
    (void)encrypted;
    return S40_OK;
}

int s40_hal_bt_auracast_leave(void) { return S40_OK; }
void s40_hal_bt_notify_battery_1pct(uint8_t pct) { g_br28_last_battery_pct = pct; }
void s40_hal_bt_update_beacon_status(uint8_t pct, uint8_t beacon_flags)
{
    g_br28_last_battery_pct = pct;
    g_br28_beacon_flags     = beacon_flags;
}

int s40_hal_gatt_notify_telemetry(uint8_t evt_id, const uint8_t *payload, uint16_t len)
{
    (void)evt_id;
    (void)payload;
    (void)len;
    return S40_OK;
}

int s40_hal_bt_multipoint_set_enabled(bool enabled) { g_br28_multipoint_en = enabled; return S40_OK; }

int s40_hal_bt_multipoint_set_policy(s40_bt_multipoint_policy_t policy)
{
    g_br28_multipoint_policy = policy;
    return S40_OK;
}

uint8_t s40_hal_bt_multipoint_get_hosts(s40_bt_host_info_t *out, uint8_t max_hosts,
                                        uint8_t *out_active_slot)
{
    (void)out;
    (void)max_hosts;
    if (out_active_slot != NULL) {
        *out_active_slot = 0xFFu;
    }
    return 0u;
}

int s40_hal_bt_multipoint_switch_active(uint8_t slot) { (void)slot; return S40_ERR_NOSUP; }
int s40_hal_bt_multipoint_disconnect_host(uint8_t slot) { (void)slot; return S40_ERR_NOSUP; }

int s40_hal_bt_set_pairing_adv(const s40_hal_pairing_adv_cfg_t *cfg)
{
    return (cfg != NULL) ? S40_OK : S40_ERR_ARG;
}

int s40_hal_bt_set_findmy_adv(const s40_hal_findmy_adv_cfg_t *cfg)
{
    return (cfg != NULL) ? S40_OK : S40_ERR_ARG;
}

int s40_hal_bt_schedule_findmy_wake(bool enabled, uint16_t wake_interval_s, uint8_t burst_s)
{
    (void)enabled;
    (void)wake_interval_s;
    (void)burst_s;
    return S40_OK;
}

bool s40_hal_bt_was_findmy_wake(void) { return false; }

static char g_br28_dev_name[PHON_DEVICE_NAME_MAX_BYTES + 1u] = PHON_BLE_NAME_CLASSIC;

const char *s40_hal_bt_get_device_name(void) { return g_br28_dev_name; }

int s40_hal_bt_set_device_name(const char *utf8_name)
{
    if (utf8_name == NULL) { return S40_ERR_ARG; }
    const size_t n = strlen(utf8_name);
    if (n == 0u || n > PHON_DEVICE_NAME_MAX_BYTES) { return S40_ERR_ARG; }
    for (size_t i = 0u; i < n; ++i) {
        const uint8_t c = (uint8_t)utf8_name[i];
        if (c < 0x20u || c == 0x7Fu) { return S40_ERR_ARG; }
    }
    memcpy(g_br28_dev_name, utf8_name, n);
    g_br28_dev_name[n] = '\0';
    return S40_OK;
}

/* ==========================================================================
 * USB CDC-ACM / Custom HID
 * ========================================================================== */
int s40_hal_usb_init(s40_hal_usb_hid_rx_cb_t hid_cb)
{
    (void)hid_cb;
    (void)s40_ringbuf_init(&g_br28_cdc_rx, g_br28_cdc_rx_mem, sizeof(g_br28_cdc_rx_mem));
    g_br28_usb_ready = true;
    return S40_OK;
}

void s40_hal_usb_poll_vbus(bool vbus_present) { (void)vbus_present; }
bool s40_hal_usb_cdc_is_open(void) { return g_br28_usb_ready; }

size_t s40_hal_usb_cdc_read(uint8_t *out, size_t max_len)
{
    return s40_ringbuf_read(&g_br28_cdc_rx, out, max_len);
}

size_t s40_hal_usb_cdc_write(const uint8_t *data, size_t len)
{
    (void)data;
    return len;
}

int s40_hal_usb_hid_send(const uint8_t *data, size_t len)
{
    (void)data;
    (void)len;
    return S40_OK;
}
