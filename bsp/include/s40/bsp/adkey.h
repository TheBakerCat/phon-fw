#ifndef S40_BSP_ADKEY_H
#define S40_BSP_ADKEY_H

/*
 * Haylou S40 PB01 4-Button ADKEY Resistor-Ladder Decoder & Edge/Long-Press Tracker
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 10-bit PB01 windows based on hardware measurements:
 *   Power/Play (2):      0 ..  60
 *   Vol+ (215):       195 .. 231
 *   ANC+Vol- (252):   240 .. 266
 *   Vol- (362):       311 .. 400
 *   ANC (455):        417 .. 720
 * Unmatched readings are idle. Leave a gap around the rollback chord.
 */
#define S40_ADKEY_MAX_ADC               1023u
#define S40_ADKEY_ADC_KEY0_MAX          60u
#define S40_ADKEY_ADC_CHORD_ANC_VOLM_LO 240u
#define S40_ADKEY_ADC_CHORD_ANC_VOLM_HI 266u
#define S40_ADKEY_ADC_KEY1_VOLP_LO      195u
#define S40_ADKEY_ADC_KEY1_VOLP_HI      231u
#define S40_ADKEY_ADC_KEY2_VOLM_LO      311u
#define S40_ADKEY_ADC_KEY2_VOLM_HI      400u
#define S40_ADKEY_ADC_KEY3_ANC_LO       417u
#define S40_ADKEY_ADC_KEY3_ANC_HI       720u

#define S40_ADKEY_POWER_LONG_MS         3000u
/* New media mapping: hold a volume key for 800 ms to skip one track. */
#define S40_ADKEY_VOLUME_LONG_MS         800u

typedef enum {
    S40_KEY_NONE       = 0u,
    S40_KEY_POWER_PLAY = (1u << 0), /* PB01 0 Ohm */
    S40_KEY_ANC        = (1u << 1), /* PB01 9.1 kOhm */
    S40_KEY_VOL_UP     = (1u << 2), /* PB01 3.0 kOhm */
    S40_KEY_VOL_DOWN   = (1u << 3)  /* PB01 6.2 kOhm */
} s40_key_mask_t;

#define S40_CHORD_ANC_PLUS_VOLDOWN      (S40_KEY_ANC | S40_KEY_VOL_DOWN)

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
