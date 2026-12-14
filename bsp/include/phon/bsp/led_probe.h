#ifndef PHON_BSP_LED_PROBE_H
#define PHON_BSP_LED_PROBE_H

/*
 * Phon S40 Safe Interactive LED Pin Discovery Probe
 *
 * Strictly restricts 2.4 mA current-limited test pulses to verified unmapped
 * candidate GPIOs (PC02 first, then PA00, PB00, PB04, PC00, PC05, PC06, PD00,
 * PD01, PD05, PD06) and always restores PHON_GPIO_HIGHZ immediately.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_LED_PROBE_CANDIDATE_COUNT   11u
#define PHON_LED_PROBE_PULSE_MS          60u
#define PHON_HW1_TOUCH_CANDIDATE_COUNT   10u
#define PHON_HW1_LPCTMU_CH_COUNT         2u
#define PHON_HW1_DEFAULT_DURATION_MS     10000u

#define PHON_HW1_PWR_FLAG_VBUS           (1u << 0)
#define PHON_HW1_PWR_FLAG_PC04           (1u << 1)
#define PHON_HW1_PWR_FLAG_USB_SIE        (1u << 2)
#define PHON_HW1_PWR_FLAG_ANC_DMA        (1u << 3)
#define PHON_HW1_PWR_FLAG_SNIFF_REQ      (1u << 4)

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
} phon_hw1_power_snap_t;

typedef struct {
    uint8_t  pin;
    uint8_t  ch;
    uint16_t base_khz;
    uint16_t min_khz;
    uint16_t max_khz;
    uint16_t max_delta_khz;
} phon_hw1_lpctmu_ch_t;

typedef struct {
    bool                 valid;
    bool                 running;
    uint32_t             duration_ms;
    uint32_t             elapsed_ms;
    uint16_t             gpio_pu_init_mask;
    uint16_t             gpio_pd_init_mask;
    uint16_t             gpio_changed_mask;
    uint16_t             gpio_toggles[PHON_HW1_TOUCH_CANDIDATE_COUNT];
    phon_hw1_lpctmu_ch_t  lpctmu[PHON_HW1_LPCTMU_CH_COUNT];
    uint8_t              led_tested_count;
    uint8_t              imu_addr;
    uint8_t              imu_who_am_i;
    int8_t               imu_rc;
    bool                 imu_ok;
    phon_hw1_power_snap_t pwr;
} phon_hw1_probe_result_t;

typedef struct {
    bool (*read_power_snap)(phon_hw1_power_snap_t *out);
    bool (*read_lpctmu_khz)(uint8_t ch, uint16_t *out_khz);
    void (*log_line)(const char *msg);
} phon_hw1_platform_ops_t;

void           phon_led_probe_reset(void);
bool           phon_led_probe_is_pin_safe(int pin);
const uint8_t *phon_led_probe_candidates(size_t *out_count);

/*
 * Pulses the requested safe candidate pin (or advances through the 11 safe
 * candidates starting with PC02 when pin_or_neg1_for_next == -1) via
 * PHON_GPIO_OUT_HIGH_2MA4 -> PHON_GPIO_OUT_LOW_2MA4 -> PHON_GPIO_HIGHZ.
 *
 * Returns the pulsed GPIO number (>= 0) on success, or PHON_ERR_ARG (-22) if
 * the requested pin is forbidden/mapped (PC07, PC03, PC01, PB01..03, ADC0..4).
 */
int phon_led_probe_step(int pin_or_neg1_for_next, char *report_out, size_t max_len);

void   phon_hw1_probe_register_ops(const phon_hw1_platform_ops_t *ops);
bool   phon_hw1_probe_capture_power(phon_hw1_power_snap_t *out);
int    phon_hw1_probe_run(uint32_t duration_ms, phon_hw1_probe_result_t *out);
int    phon_hw1_probe_request_async(uint32_t duration_ms);
bool   phon_hw1_probe_poll_async(void);
bool   phon_hw1_probe_get_last(phon_hw1_probe_result_t *out);
bool   phon_hw1_probe_is_running(void);
size_t phon_hw1_probe_format_power(const phon_hw1_power_snap_t *pwr, char *buf, size_t cap);
size_t phon_hw1_probe_format_report(const phon_hw1_probe_result_t *res, char *buf, size_t cap);

#ifdef __cplusplus
}
#endif

#endif /* PHON_BSP_LED_PROBE_H */
