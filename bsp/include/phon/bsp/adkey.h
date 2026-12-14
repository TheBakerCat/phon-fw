#ifndef PHON_BSP_ADKEY_H
#define PHON_BSP_ADKEY_H

/*
 * ADKEY Resistor-Ladder Decoder & Edge/Long-Press Tracker.
 * Board-specific ADC window tables and timings live in boards/<board>/.
 */

#include <stdbool.h>
#include <stdint.h>

#include "phon/board/descriptor.h"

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
} phon_adkey_event_t;

void     phon_adkey_reset(void);
uint32_t phon_adkey_decode_raw(uint16_t adc_10bit);
uint32_t phon_adkey_read_mask(void);
void     phon_adkey_scan(uint32_t now_ms, phon_adkey_event_t *out_evt);

#ifdef __cplusplus
}
#endif

#endif /* PHON_BSP_ADKEY_H */
