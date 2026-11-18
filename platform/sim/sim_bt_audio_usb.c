/*
 * Deterministic Host Simulator: Differential DAC Cue Capture, JL_EQ 64-Band Slot
 * Capture, Hybrid ANC State, USB-C Composite (CDC + Custom HID), and BT/BLE GATT.
 */

#include "s40/sim/sim_harness.h"

#include <string.h>

#define SIM_CUE_MAX_FRAMES  24000u
#define SIM_EQ_MAX_SLOTS    76u
#define SIM_CDC_BUF_BYTES   4096u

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
    float                   eq_preamp_l;
    float                   eq_preamp_r;

    uint8_t                 anc_sdk_mode;
    uint16_t                anc_fade_q14;
    uint16_t                anc_wind_q14;
    bool                    anc_adaptive;

    s40_hal_usb_hid_rx_cb_t usb_hid_cb;
    bool                    usb_enumerated;
    uint8_t                 cdc_rx[SIM_CDC_BUF_BYTES];
    size_t                  cdc_rx_r;
    size_t                  cdc_rx_w;
    char                    cdc_tx[SIM_CDC_BUF_BYTES];
    size_t                  cdc_tx_r;
    size_t                  cdc_tx_w;
    uint8_t                 hid_last_tx[64];
    size_t                  hid_last_tx_len;

    s40_hal_bt_event_cb_t   bt_evt_cb;
    s40_hal_gatt_cmd_cb_t   gatt_cmd_cb;
    s40_hal_gatt_ota_cb_t   gatt_ota_cb;
    s40_hal_bat_pct_cb_t    bat_pct_cb;
    bool                    bt_inited;
    bool                    ldac_en;
    bool                    lea_cis_en;
    bool                    auracast_scan;
    uint32_t                auracast_bid;
    bool                    auracast_enc;
    uint8_t                 auracast_code[16];
    uint8_t                 last_bat_pct;
    uint8_t                 telem_evt_id;
    uint16_t                telem_len;
    uint8_t                 telem_payload[512];
    uint32_t                telem_count;
} g_io;

void s40_sim_bt_audio_usb_reset(void)
{
    memset(&g_io, 0, sizeof(g_io));
}

int s40_hal_audio_init_diff_dac(void)
{
    g_io.dac_inited = true;
    return S40_OK;
}

int s40_hal_audio_write_cue_pcm(const int16_t *stereo_lr, size_t frames, uint32_t sr_hz, bool blocking)
{
    if (!g_io.dac_inited) {
        return S40_ERR_STATE;
    }
    if ((frames > 0u && stereo_lr == NULL) || sr_hz == 0u) {
        return S40_ERR_ARG;
    }
    size_t take = (frames > SIM_CUE_MAX_FRAMES) ? SIM_CUE_MAX_FRAMES : frames;
    if (take > 0u) {
        memcpy(g_io.cue_pcm, stereo_lr, take * 2u * sizeof(int16_t));
    }
    g_io.cue_frames   = take;
    g_io.cue_sr_hz    = sr_hz;
    g_io.cue_blocking = blocking;
    g_io.cue_writes++;
    if (blocking && frames > 0u) {
        s40_hal_delay_ms((uint32_t)((frames * 1000u) / sr_hz));
    }
    return S40_OK;
}

int s40_hal_eq_push_slots(const float (*slots_l)[5], const float (*slots_r)[5], size_t count,
                          float preamp_l_db, float preamp_r_db)
{
    if (count > SIM_EQ_MAX_SLOTS || (count > 0u && (slots_l == NULL || slots_r == NULL))) {
        return S40_ERR_ARG;
    }
    if (count > 0u) {
        memcpy(g_io.eq_l, slots_l, count * sizeof(g_io.eq_l[0]));
        memcpy(g_io.eq_r, slots_r, count * sizeof(g_io.eq_r[0]));
    }
    g_io.eq_count    = count;
    g_io.eq_preamp_l = preamp_l_db;
    g_io.eq_preamp_r = preamp_r_db;
    return S40_OK;
}

int s40_hal_anc_apply(uint8_t sdk_mode, uint16_t fade_q14, uint16_t wind_q14, bool adaptive_en)
{
    g_io.anc_sdk_mode = sdk_mode;
    g_io.anc_fade_q14 = fade_q14;
    g_io.anc_wind_q14 = wind_q14;
    g_io.anc_adaptive = adaptive_en;
    return S40_OK;
}

int s40_hal_usb_init(s40_hal_usb_hid_rx_cb_t hid_cb)
{
    g_io.usb_hid_cb = hid_cb;
    return S40_OK;
}

void s40_hal_usb_poll_vbus(bool vbus_present)
{
    g_io.usb_enumerated = vbus_present;
}

size_t s40_hal_usb_cdc_read(uint8_t *out, size_t max_len)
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

size_t s40_hal_usb_cdc_write(const uint8_t *data, size_t len)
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

int s40_hal_usb_hid_send(const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0u || len > sizeof(g_io.hid_last_tx)) {
        return S40_ERR_ARG;
    }
    memcpy(g_io.hid_last_tx, data, len);
    g_io.hid_last_tx_len = len;
    return S40_OK;
}

int s40_hal_bt_init(s40_hal_bt_event_cb_t evt_cb, s40_hal_gatt_cmd_cb_t cmd_cb,
                    s40_hal_gatt_ota_cb_t ota_cb, s40_hal_bat_pct_cb_t bat_cb)
{
    g_io.bt_evt_cb   = evt_cb;
    g_io.gatt_cmd_cb = cmd_cb;
    g_io.gatt_ota_cb = ota_cb;
    g_io.bat_pct_cb  = bat_cb;
    g_io.bt_inited   = true;
    g_io.ldac_en     = true;
    g_io.lea_cis_en  = true;
    return S40_OK;
}

int s40_hal_bt_set_ldac_enabled(bool en) { g_io.ldac_en = en; return S40_OK; }
void s40_hal_bt_pause_a2dp(void) {}
int s40_hal_bt_set_lea_cis_enabled(bool en) { g_io.lea_cis_en = en; return S40_OK; }
int s40_hal_bt_auracast_scan(bool en) { g_io.auracast_scan = en; return S40_OK; }

int s40_hal_bt_auracast_join(uint32_t broadcast_id, const uint8_t code16[16], bool encrypted)
{
    if (broadcast_id == 0u || (encrypted && code16 == NULL)) {
        return S40_ERR_ARG;
    }
    g_io.auracast_scan = false;
    g_io.auracast_bid  = broadcast_id;
    g_io.auracast_enc  = encrypted;
    if (encrypted) {
        memcpy(g_io.auracast_code, code16, 16u);
    } else {
        memset(g_io.auracast_code, 0, 16u);
    }
    return S40_OK;
}

int s40_hal_bt_auracast_leave(void)
{
    g_io.auracast_scan = false;
    g_io.auracast_bid  = 0u;
    g_io.auracast_enc  = false;
    memset(g_io.auracast_code, 0, 16u);
    return S40_OK;
}

void s40_hal_bt_notify_battery_1pct(uint8_t pct) { g_io.last_bat_pct = pct; }

int s40_hal_gatt_notify_telemetry(uint8_t evt_id, const uint8_t *payload, uint16_t len)
{
    if (len > sizeof(g_io.telem_payload) || (len > 0u && payload == NULL)) {
        return S40_ERR_ARG;
    }
    g_io.telem_evt_id = evt_id;
    g_io.telem_len    = len;
    if (len > 0u) {
        memcpy(g_io.telem_payload, payload, len);
    }
    g_io.telem_count++;
    return S40_OK;
}

/* Simulator Inspection & Injection Helpers */
bool s40_sim_audio_is_diff_dac_inited(void) { return g_io.dac_inited; }
size_t s40_sim_audio_get_cue_frames(int16_t *out_lr, size_t max_frames, uint32_t *out_sr)
{
    if (out_sr != NULL) { *out_sr = g_io.cue_sr_hz; }
    size_t n = (g_io.cue_frames < max_frames) ? g_io.cue_frames : max_frames;
    if (out_lr != NULL && n > 0u) { memcpy(out_lr, g_io.cue_pcm, n * 2u * sizeof(int16_t)); }
    return g_io.cue_frames;
}
uint32_t s40_sim_audio_get_cue_write_count(void) { return g_io.cue_writes; }
bool s40_sim_audio_last_cue_was_blocking(void) { return g_io.cue_blocking; }
void s40_sim_audio_clear_cues(void) { g_io.cue_frames = 0u; g_io.cue_writes = 0u; }

size_t s40_sim_eq_get_pushed_count(float *out_pl, float *out_pr)
{
    if (out_pl != NULL) { *out_pl = g_io.eq_preamp_l; }
    if (out_pr != NULL) { *out_pr = g_io.eq_preamp_r; }
    return g_io.eq_count;
}
int s40_sim_eq_get_slot(size_t idx, float out_l[5], float out_r[5])
{
    if (idx >= g_io.eq_count) { return S40_ERR_ARG; }
    if (out_l != NULL) { memcpy(out_l, g_io.eq_l[idx], sizeof(g_io.eq_l[0])); }
    if (out_r != NULL) { memcpy(out_r, g_io.eq_r[idx], sizeof(g_io.eq_r[0])); }
    return S40_OK;
}
uint8_t s40_sim_anc_get_sdk_mode(uint16_t *f, uint16_t *w, bool *adp)
{
    if (f != NULL) { *f = g_io.anc_fade_q14; }
    if (w != NULL) { *w = g_io.anc_wind_q14; }
    if (adp != NULL) { *adp = g_io.anc_adaptive; }
    return g_io.anc_sdk_mode;
}

bool s40_sim_usb_is_enumerated(void) { return g_io.usb_enumerated; }
void s40_sim_usb_inject_cdc_rx(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    for (size_t i = 0u; p != NULL && i < len; i++) {
        g_io.cdc_rx[g_io.cdc_rx_w] = p[i];
        g_io.cdc_rx_w = (g_io.cdc_rx_w + 1u) % SIM_CDC_BUF_BYTES;
    }
}
size_t s40_sim_usb_drain_cdc_tx(char *out_buf, size_t max_len)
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
void s40_sim_usb_inject_hid_rx(const uint8_t *report, size_t len)
{
    if (g_io.usb_hid_cb != NULL && report != NULL) { g_io.usb_hid_cb(report, len); }
}
size_t s40_sim_usb_get_last_hid_tx(uint8_t *out_buf, size_t max_len)
{
    size_t n = (g_io.hid_last_tx_len < max_len) ? g_io.hid_last_tx_len : max_len;
    if (out_buf != NULL && n > 0u) { memcpy(out_buf, g_io.hid_last_tx, n); }
    return g_io.hid_last_tx_len;
}

void s40_sim_bt_fire_event(s40_bt_event_id_t evt, uint32_t arg)
{
    if (g_io.bt_evt_cb != NULL) { g_io.bt_evt_cb(evt, arg); }
}
int s40_sim_gatt_send_cmd(const uint8_t *rx, uint16_t rx_len, uint8_t *tx, uint16_t *tx_inout_len)
{
    return (g_io.gatt_cmd_cb != NULL) ? g_io.gatt_cmd_cb(rx, rx_len, tx, tx_inout_len) : S40_ERR_STATE;
}
int s40_sim_gatt_send_ota_chunk(const uint8_t *chunk, uint16_t len)
{
    return (g_io.gatt_ota_cb != NULL) ? g_io.gatt_ota_cb(chunk, len) : S40_ERR_STATE;
}
uint8_t s40_sim_bt_poll_bat_cb(void) { return (g_io.bat_pct_cb != NULL) ? g_io.bat_pct_cb() : 0u; }
uint8_t s40_sim_bt_get_last_notified_bat_pct(void) { return g_io.last_bat_pct; }
uint16_t s40_sim_gatt_get_last_telemetry(uint8_t *out_id, uint8_t *out_pl, uint16_t max_len, uint32_t *out_cnt)
{
    if (out_id != NULL) { *out_id = g_io.telem_evt_id; }
    if (out_cnt != NULL) { *out_cnt = g_io.telem_count; }
    uint16_t n = (g_io.telem_len < max_len) ? g_io.telem_len : max_len;
    if (out_pl != NULL && n > 0u) { memcpy(out_pl, g_io.telem_payload, n); }
    return g_io.telem_len;
}
bool s40_sim_bt_is_ldac_enabled(void) { return g_io.ldac_en; }
bool s40_sim_bt_is_lea_cis_enabled(void) { return g_io.lea_cis_en; }
bool s40_sim_bt_is_auracast_scanning(void) { return g_io.auracast_scan; }
uint32_t s40_sim_bt_get_auracast_joined_id(bool *out_enc, uint8_t out_code16[16])
{
    if (out_enc != NULL) { *out_enc = g_io.auracast_enc; }
    if (out_code16 != NULL) { memcpy(out_code16, g_io.auracast_code, 16u); }
    return g_io.auracast_bid;
}
