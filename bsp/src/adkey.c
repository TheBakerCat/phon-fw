/*
 * Haylou S40 PB01 4-Button ADKEY Resistor-Ladder Decoder & Edge/Long-Press Tracker
 */

#include "s40/bsp/adkey.h"
#include "s40/hal/adc.h"

#include <string.h>

typedef struct {
    uint32_t prev_mask;
    uint32_t pwr_down_ms;
    uint32_t volume_down_ms;
    uint32_t volume_key;
    bool     pwr_down_active;
    bool     pwr_long_fired;
    bool     chord_latched;
    bool     volume_long_fired;
} s40_adkey_tracker_t;

static s40_adkey_tracker_t g_adkey;

void s40_adkey_reset(void)
{
    memset(&g_adkey, 0, sizeof(g_adkey));
}

uint32_t s40_adkey_decode_raw(uint16_t adc_10bit)
{
    if (adc_10bit <= S40_ADKEY_ADC_KEY0_MAX) {
        return S40_KEY_POWER_PLAY;
    }
    if (adc_10bit >= S40_ADKEY_ADC_CHORD_ANC_VOLM_LO &&
        adc_10bit <= S40_ADKEY_ADC_CHORD_ANC_VOLM_HI) {
        return S40_CHORD_ANC_PLUS_VOLDOWN;
    }
    if (adc_10bit >= S40_ADKEY_ADC_KEY1_VOLP_LO &&
        adc_10bit <= S40_ADKEY_ADC_KEY1_VOLP_HI) {
        return S40_KEY_VOL_UP;
    }
    if (adc_10bit >= S40_ADKEY_ADC_KEY2_VOLM_LO &&
        adc_10bit <= S40_ADKEY_ADC_KEY2_VOLM_HI) {
        return S40_KEY_VOL_DOWN;
    }
    if (adc_10bit >= S40_ADKEY_ADC_KEY3_ANC_LO &&
        adc_10bit <= S40_ADKEY_ADC_KEY3_ANC_HI) {
        return S40_KEY_ANC;
    }
    return S40_KEY_NONE;
}

uint32_t s40_adkey_read_mask(void)
{
    return s40_adkey_decode_raw(s40_hal_adc_read_adkey_raw(false));
}

void s40_adkey_scan(uint32_t now_ms, s40_adkey_event_t *out_evt)
{
    const uint32_t cur      = s40_adkey_read_mask();
    const uint32_t pressed  = cur & ~g_adkey.prev_mask;
    const uint32_t released = g_adkey.prev_mask & ~cur;
    uint32_t short_clicks   = released;
    uint32_t volume_long_presses = 0u;
    bool power_long_3s      = false;
    const bool is_chord     = (cur == S40_CHORD_ANC_PLUS_VOLDOWN);

    if (is_chord) {
        g_adkey.chord_latched = true;
    }

    if (g_adkey.volume_long_fired) {
        short_clicks &= ~g_adkey.volume_key;
    }
    if (!g_adkey.chord_latched &&
        (cur == S40_KEY_VOL_UP || cur == S40_KEY_VOL_DOWN)) {
        if (cur != g_adkey.volume_key) {
            g_adkey.volume_key = cur;
            g_adkey.volume_down_ms = now_ms;
            g_adkey.volume_long_fired = false;
        } else if (!g_adkey.volume_long_fired &&
                   (now_ms - g_adkey.volume_down_ms) >= S40_ADKEY_VOLUME_LONG_MS) {
            g_adkey.volume_long_fired = true;
            volume_long_presses = cur;
        }
    } else {
        g_adkey.volume_key = S40_KEY_NONE;
        g_adkey.volume_long_fired = false;
    }

    if ((cur & S40_KEY_POWER_PLAY) != 0u) {
        if (!g_adkey.pwr_down_active || (pressed & S40_KEY_POWER_PLAY) != 0u) {
            g_adkey.pwr_down_active = true;
            g_adkey.pwr_down_ms     = now_ms;
            g_adkey.pwr_long_fired  = false;
        } else if (!g_adkey.pwr_long_fired &&
                   (now_ms - g_adkey.pwr_down_ms) >= S40_ADKEY_POWER_LONG_MS) {
            g_adkey.pwr_long_fired = true;
            power_long_3s          = true;
        }
    } else {
        if (g_adkey.pwr_long_fired) {
            short_clicks &= ~(uint32_t)S40_KEY_POWER_PLAY;
        }
        g_adkey.pwr_down_active = false;
        g_adkey.pwr_long_fired  = false;
    }

    const bool rescue_chord = g_adkey.chord_latched;
    if (rescue_chord) {
        short_clicks &= ~(uint32_t)S40_CHORD_ANC_PLUS_VOLDOWN;
        if (cur == S40_KEY_NONE) {
            g_adkey.chord_latched = false;
        }
    }

    g_adkey.prev_mask = cur;

    if (out_evt != NULL) {
        out_evt->held_mask      = cur;
        out_evt->pressed_edges  = pressed;
        out_evt->released_edges = released;
        out_evt->short_clicks   = short_clicks;
        out_evt->volume_long_presses = volume_long_presses;
        out_evt->power_long_3s  = power_long_3s;
        out_evt->rescue_chord   = rescue_chord;
    }
}
