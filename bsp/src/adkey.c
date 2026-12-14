/*
 * Board-Driven ADKEY Resistor-Ladder Decoder & Edge/Long-Press Tracker
 */

#include "phon/bsp/adkey.h"
#include "phon/board/descriptor.h"
#include "phon/hal/adc.h"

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
} phon_adkey_tracker_t;

static phon_adkey_tracker_t g_adkey;

void phon_adkey_reset(void)
{
    memset(&g_adkey, 0, sizeof(g_adkey));
}

uint32_t phon_adkey_decode_raw(uint16_t adc_10bit)
{
    const phon_board_descriptor_t *board = phon_board_descriptor();
    if (board == NULL || board->adkey_windows == NULL) {
        return PHON_KEY_NONE;
    }
    for (size_t i = 0u; i < board->adkey_window_count; ++i) {
        const phon_adkey_window_t *w = &board->adkey_windows[i];
        if (adc_10bit >= w->adc_min && adc_10bit <= w->adc_max) {
            return w->key_mask;
        }
    }
    return PHON_KEY_NONE;
}

uint32_t phon_adkey_read_mask(void)
{
    return phon_adkey_decode_raw(phon_hal_adc_read_adkey_raw(false));
}

void phon_adkey_scan(uint32_t now_ms, phon_adkey_event_t *out_evt)
{
    const phon_board_descriptor_t *board = phon_board_descriptor();
    const uint32_t power_long_ms  = board->adkey_power_long_ms;
    const uint32_t volume_long_ms = board->adkey_volume_long_ms;
    const uint32_t chord_mask     = board->adkey_rescue_chord_mask;

    const uint32_t cur      = phon_adkey_read_mask();
    const uint32_t pressed  = cur & ~g_adkey.prev_mask;
    const uint32_t released = g_adkey.prev_mask & ~cur;
    uint32_t short_clicks   = released;
    uint32_t volume_long_presses = 0u;
    bool power_long_3s      = false;
    const bool is_chord     = (cur == chord_mask);

    if (is_chord) {
        g_adkey.chord_latched = true;
    }

    if (g_adkey.volume_long_fired) {
        short_clicks &= ~g_adkey.volume_key;
    }
    if (!g_adkey.chord_latched &&
        (cur == PHON_KEY_VOL_UP || cur == PHON_KEY_VOL_DOWN)) {
        if (cur != g_adkey.volume_key) {
            g_adkey.volume_key = cur;
            g_adkey.volume_down_ms = now_ms;
            g_adkey.volume_long_fired = false;
        } else if (!g_adkey.volume_long_fired &&
                   (now_ms - g_adkey.volume_down_ms) >= volume_long_ms) {
            g_adkey.volume_long_fired = true;
            volume_long_presses = cur;
        }
    } else {
        g_adkey.volume_key = PHON_KEY_NONE;
        g_adkey.volume_long_fired = false;
    }

    if ((cur & PHON_KEY_POWER_PLAY) != 0u) {
        if (!g_adkey.pwr_down_active || (pressed & PHON_KEY_POWER_PLAY) != 0u) {
            g_adkey.pwr_down_active = true;
            g_adkey.pwr_down_ms     = now_ms;
            g_adkey.pwr_long_fired  = false;
        } else if (!g_adkey.pwr_long_fired &&
                   (now_ms - g_adkey.pwr_down_ms) >= power_long_ms) {
            g_adkey.pwr_long_fired = true;
            power_long_3s          = true;
        }
    } else {
        if (g_adkey.pwr_long_fired) {
            short_clicks &= ~(uint32_t)PHON_KEY_POWER_PLAY;
        }
        g_adkey.pwr_down_active = false;
        g_adkey.pwr_long_fired  = false;
    }

    const bool rescue_chord = g_adkey.chord_latched;
    if (rescue_chord) {
        short_clicks &= ~chord_mask;
        if (cur == PHON_KEY_NONE) {
            g_adkey.chord_latched = false;
        }
    }

    g_adkey.prev_mask = cur;

    if (out_evt != NULL) {
        out_evt->held_mask           = cur;
        out_evt->pressed_edges       = pressed;
        out_evt->released_edges      = released;
        out_evt->short_clicks        = short_clicks;
        out_evt->volume_long_presses = volume_long_presses;
        out_evt->power_long_3s       = power_long_3s;
        out_evt->rescue_chord        = rescue_chord;
    }
}
