#ifndef S40_BSP_LED_PROBE_H
#define S40_BSP_LED_PROBE_H

/*
 * Haylou S40 Safe Interactive LED Pin Discovery Probe
 *
 * Strictly restricts 2.4 mA current-limited test pulses to verified unmapped
 * candidate GPIOs (PC02 first, then PA00, PB00, PB04, PC00, PC05, PC06, PD00,
 * PD01, PD05, PD06) and always restores S40_GPIO_HIGHZ immediately.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S40_LED_PROBE_CANDIDATE_COUNT   11u
#define S40_LED_PROBE_PULSE_MS          60u
#define S40_HW1_TOUCH_CANDIDATE_COUNT   10u
#define S40_HW1_LPCTMU_CH_COUNT         2u
#define S40_HW1_DEFAULT_DURATION_MS     10000u

#define S40_HW1_PWR_FLAG_VBUS           (1u << 0)
#define S40_HW1_PWR_FLAG_PC04           (1u << 1)
#define S40_HW1_PWR_FLAG_USB_SIE        (1u << 2)
#define S40_HW1_PWR_FLAG_ANC_DMA        (1u << 3)
#define S40_HW1_PWR_FLAG_SNIFF_REQ      (1u << 4)

typedef struct {
    uint32_t sys_hz;
    uint32_t lsb_hz;
    uint32_t hsb_sel;
    uint32_t hsb_div;
    uint32_t dcdc_reg;
    uint8_t  dcdc_type;
    uint8_t  ana_read;
    uint8_t  lp_sel;
    uint8_t  flags;
    uint8_t  lp_target_total;
    uint8_t  lp_locks_active;
    char     active_locks[64];
} s40_hw1_power_snap_t;

typedef struct {
    uint8_t  pin;
    uint8_t  ch;
    uint16_t base_khz;
    uint16_t min_khz;
    uint16_t max_khz;
    uint16_t max_delta_khz;
} s40_hw1_lpctmu_ch_t;

typedef struct {
    bool                 valid;
    bool                 running;
    uint32_t             duration_ms;
    uint32_t             elapsed_ms;
    uint16_t             gpio_pu_init_mask;
    uint16_t             gpio_pd_init_mask;
    uint16_t             gpio_changed_mask;
    uint16_t             gpio_toggles[S40_HW1_TOUCH_CANDIDATE_COUNT];
    s40_hw1_lpctmu_ch_t  lpctmu[S40_HW1_LPCTMU_CH_COUNT];
    uint8_t              led_tested_count;
    uint8_t              imu_addr;
    uint8_t              imu_who_am_i;
    int8_t               imu_rc;
    bool                 imu_ok;
    s40_hw1_power_snap_t pwr;
} s40_hw1_probe_result_t;

typedef struct {
    bool (*read_power_snap)(s40_hw1_power_snap_t *out);
    bool (*read_lpctmu_khz)(uint8_t ch, uint16_t *out_khz);
    void (*log_line)(const char *msg);
} s40_hw1_platform_ops_t;

void           s40_led_probe_reset(void);
bool           s40_led_probe_is_pin_safe(int pin);
const uint8_t *s40_led_probe_candidates(size_t *out_count);

/*
 * Pulses the requested safe candidate pin (or advances through the 11 safe
 * candidates starting with PC02 when pin_or_neg1_for_next == -1) via
 * S40_GPIO_OUT_HIGH_2MA4 -> S40_GPIO_OUT_LOW_2MA4 -> S40_GPIO_HIGHZ.
 *
 * Returns the pulsed GPIO number (>= 0) on success, or S40_ERR_ARG (-22) if
 * the requested pin is forbidden/mapped (PC07, PC03, PC01, PB01..03, ADC0..4).
 */
int s40_led_probe_step(int pin_or_neg1_for_next, char *report_out, size_t max_len);

void   s40_hw1_probe_register_ops(const s40_hw1_platform_ops_t *ops);
bool   s40_hw1_probe_capture_power(s40_hw1_power_snap_t *out);
int    s40_hw1_probe_run(uint32_t duration_ms, s40_hw1_probe_result_t *out);
int    s40_hw1_probe_request_async(uint32_t duration_ms);
bool   s40_hw1_probe_poll_async(void);
bool   s40_hw1_probe_get_last(s40_hw1_probe_result_t *out);
bool   s40_hw1_probe_is_running(void);
size_t s40_hw1_probe_format_power(const s40_hw1_power_snap_t *pwr, char *buf, size_t cap);
size_t s40_hw1_probe_format_report(const s40_hw1_probe_result_t *res, char *buf, size_t cap);

#ifdef __cplusplus
}
#endif

#endif /* S40_BSP_LED_PROBE_H */
