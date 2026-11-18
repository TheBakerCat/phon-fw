/*
 * Haylou S40 Safe Interactive LED Pin Discovery Probe
 *
 * Strictly guards PC07 (RF bond), PC03 (power hold), PC01 (IMU VDD), PC04 (wake),
 * PB01..PB03 (ADKEY & SW I2C0), and all 5 differential mic/bias groups (ADC0..4).
 */

#include "s40/bsp/led_probe.h"
#include "s40/bsp/board_pins.h"
#include "s40/hal/gpio.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

/* Forbidden mapped-pin masks per GPIO port (0=A, 1=B, 2=C, 3=D) */
#define S40_FORBID_PORTA_MASK   0xFFFEu /* PA01..PA06 (ADC0, ADC1, ADC3 mics) + upper */
#define S40_FORBID_PORTB_MASK   0xFFEEu /* PB01 (ADKEY), PB02 (SDA), PB03 (SCL) + upper */
#define S40_FORBID_PORTC_MASK   0xFF9Au /* PC01 (IMU), PC03 (HOLD), PC04 (WAKE), PC07 (RF) */
#define S40_FORBID_PORTD_MASK   0xFF9Cu /* PD02..04, PD07..09 (ADC2, ADC4, mic biases) */

_Static_assert((S40_UNMAPPED_PORTA_MASK & S40_FORBID_PORTA_MASK) == 0u,
               "LED probe safety: Port A candidates must exclude ADC0/ADC1/ADC3 pins");
_Static_assert((S40_UNMAPPED_PORTB_MASK & S40_FORBID_PORTB_MASK) == 0u,
               "LED probe safety: Port B candidates must exclude PB01..PB03");
_Static_assert((S40_UNMAPPED_PORTC_MASK & S40_FORBID_PORTC_MASK) == 0u,
               "LED probe safety: Port C candidates must exclude PC01/PC03/PC04/PC07");
_Static_assert((S40_UNMAPPED_PORTD_MASK & S40_FORBID_PORTD_MASK) == 0u,
               "LED probe safety: Port D candidates must exclude ADC2/ADC4/bias pins");
_Static_assert(S40_PIN_LED_CANDIDATE != S40_PIN_RF_CURRENT_BOND,
               "LED probe safety: primary candidate must never equal PC07 RF bond");

static const uint8_t k_led_candidates[S40_LED_PROBE_CANDIDATE_COUNT] = {
    S40_PIN_LED_CANDIDATE, /* PC02 (34): primary candidate first */
    S40_IO_PORTA(0),       /* PA00 (0)  */
    S40_IO_PORTB(0),       /* PB00 (16) */
    S40_IO_PORTB(4),       /* PB04 (20) */
    S40_IO_PORTC(0),       /* PC00 (32) */
    S40_IO_PORTC(5),       /* PC05 (37) */
    S40_IO_PORTC(6),       /* PC06 (38) */
    S40_IO_PORTD(0),       /* PD00 (48) */
    S40_IO_PORTD(1),       /* PD01 (49) */
    S40_IO_PORTD(5),       /* PD05 (53) */
    S40_IO_PORTD(6)        /* PD06 (54) */
};

static const uint16_t k_forbid_masks[4] = {
    S40_FORBID_PORTA_MASK,
    S40_FORBID_PORTB_MASK,
    S40_FORBID_PORTC_MASK,
    S40_FORBID_PORTD_MASK
};

static size_t g_probe_cursor = 0u;

static size_t append_str(char *dst, size_t pos, size_t cap, const char *s)
{
    if (dst == NULL || cap == 0u) {
        return 0u;
    }
    while (*s != '\0' && (pos + 1u) < cap) {
        dst[pos++] = *s++;
    }
    dst[pos] = '\0';
    return pos;
}

static size_t append_u32(char *dst, size_t pos, size_t cap, uint32_t val)
{
    char tmp[12];
    size_t n = 0u;
    if (val == 0u) {
        tmp[n++] = '0';
    } else {
        while (val > 0u && n < sizeof(tmp)) {
            tmp[n++] = (char)('0' + (val % 10u));
            val /= 10u;
        }
    }
    while (n > 0u && dst != NULL && (pos + 1u) < cap) {
        dst[pos++] = tmp[--n];
    }
    if (dst != NULL && cap > 0u) {
        dst[pos] = '\0';
    }
    return pos;
}

void s40_led_probe_reset(void)
{
    g_probe_cursor = 0u;
}

const uint8_t *s40_led_probe_candidates(size_t *out_count)
{
    if (out_count != NULL) {
        *out_count = S40_LED_PROBE_CANDIDATE_COUNT;
    }
    return k_led_candidates;
}

bool s40_led_probe_is_pin_safe(int pin)
{
    if (pin < 0 || pin >= 64) {
        return false;
    }
    const uint8_t u_pin = (uint8_t)pin;
    const uint8_t port  = (uint8_t)(u_pin / S40_IO_GROUP_STRIDE);
    const uint8_t bit   = (uint8_t)(u_pin % S40_IO_GROUP_STRIDE);
    if (port >= 4u || (k_forbid_masks[port] & (uint16_t)(1u << bit)) != 0u) {
        return false;
    }
    for (size_t i = 0u; i < S40_LED_PROBE_CANDIDATE_COUNT; i++) {
        if (k_led_candidates[i] == u_pin) {
            return true;
        }
    }
    return false;
}

int s40_led_probe_step(int pin_or_neg1_for_next, char *report_out, size_t max_len)
{
    if (report_out != NULL && max_len > 0u) {
        report_out[0] = '\0';
    }

    uint8_t target_pin = 0u;
    if (pin_or_neg1_for_next == -1) {
        target_pin = k_led_candidates[g_probe_cursor];
        g_probe_cursor = (g_probe_cursor + 1u) % S40_LED_PROBE_CANDIDATE_COUNT;
    } else {
        if (!s40_led_probe_is_pin_safe(pin_or_neg1_for_next)) {
            size_t p = append_str(report_out, 0u, max_len, "LED_PROBE REJECTED unsafe pin=");
            if (pin_or_neg1_for_next < 0) {
                p = append_str(report_out, p, max_len, "-");
                (void)append_u32(report_out, p, max_len, (uint32_t)(-pin_or_neg1_for_next));
            } else {
                (void)append_u32(report_out, p, max_len, (uint32_t)pin_or_neg1_for_next);
            }
            return S40_ERR_ARG;
        }
        target_pin = (uint8_t)pin_or_neg1_for_next;
    }

    if (!s40_led_probe_is_pin_safe((int)target_pin)) {
        return S40_ERR_ARG;
    }

    /* 2.4 mA current-limited bi-polarity pulse -> immediate High-Z restore */
    s40_hal_gpio_configure(target_pin, S40_GPIO_OUT_HIGH_2MA4);
    s40_hal_delay_ms(S40_LED_PROBE_PULSE_MS);
    s40_hal_gpio_configure(target_pin, S40_GPIO_OUT_LOW_2MA4);
    s40_hal_delay_ms(S40_LED_PROBE_PULSE_MS);
    s40_hal_gpio_configure(target_pin, S40_GPIO_HIGHZ);

    if (report_out != NULL && max_len > 0u) {
        const char port_ch = (char)('A' + (target_pin / S40_IO_GROUP_STRIDE));
        const uint8_t idx  = (uint8_t)(target_pin % S40_IO_GROUP_STRIDE);
        char pname[5]      = {'P', port_ch, (char)('0' + (idx / 10u)), (char)('0' + (idx % 10u)), '\0'};
        size_t p = append_str(report_out, 0u, max_len, "LED_PROBE ");
        p = append_str(report_out, p, max_len, pname);
        p = append_str(report_out, p, max_len, " (");
        p = append_u32(report_out, p, max_len, (uint32_t)target_pin);
        (void)append_str(report_out, p, max_len, ") HIGH_2MA4->LOW_2MA4->HIGHZ");
    }
    return (int)target_pin;
}
