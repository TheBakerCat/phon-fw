#ifndef S40_BSP_ADKEY_H
#define S40_BSP_ADKEY_H

/*
 * ADKEY Resistor-Ladder Decoder & Edge/Long-Press Tracker.
 * Board-specific ADC window tables and timings live in boards/<board>/.
 */

#include <stdbool.h>
#include <stdint.h>

#include "s40/boards/haylou_s40.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t held_mask;
    uint32_t pressed_edges;
    uint32_t released_edges;
    uint32_t short_clicks;
    uint32_t volume_long_presses;
    bool     power_long_3s;
    bool     rescue_chord;
} s40_adkey_event_t;

void     s40_adkey_reset(void);
uint32_t s40_adkey_decode_raw(uint16_t adc_10bit);
uint32_t s40_adkey_read_mask(void);
void     s40_adkey_scan(uint32_t now_ms, s40_adkey_event_t *out_evt);

#ifdef __cplusplus
}
#endif

#endif /* S40_BSP_ADKEY_H */
