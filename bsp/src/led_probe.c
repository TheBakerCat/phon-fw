/*
 * Haylou S40 Safe Interactive LED Pin Discovery Probe
 *
 * Strictly guards PC07 (RF bond), PC03 (power hold), PC01 (IMU VDD), PC04 (wake),
 * PB01..PB03 (ADKEY & SW I2C0), and all 5 differential mic/bias groups (ADC0..4).
 */

#include "s40/bsp/led_probe.h"
#include "s40/bsp/board_pins.h"
#include "s40/hal/gpio.h"
#include "s40/hal/i2c.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

#include <string.h>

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

/* ---------------- HW-1 10-Second Peripheral Diagnostic Probe ---------------- */

#define S40_ICM42607P_REG_WHO_AM_I    0x75u
#define S40_ICM42607P_WHO_AM_I_VAL    0x60u
#define S40_ICM42607P_ADDR_PRIMARY    0x69u
#define S40_ICM42607P_ADDR_ALT        0x68u
#define S40_HW1_SCAN_STEP_MS          20u

static const uint8_t k_lpctmu_pins[S40_HW1_LPCTMU_CH_COUNT] = {
    S40_IO_PORTB(0), /* PB00 -> LPCTMU ch 0 */
    S40_IO_PORTB(4)  /* PB04 -> LPCTMU ch 4 */
};
static const uint8_t k_lpctmu_chs[S40_HW1_LPCTMU_CH_COUNT] = { 0u, 4u };

static const s40_hw1_platform_ops_t *g_hw1_ops = NULL;
static s40_hw1_probe_result_t        g_hw1_last;
static volatile bool                 g_hw1_running = false;
static volatile uint32_t             g_hw1_pending_ms = 0u;

static size_t append_hex(char *dst, size_t pos, size_t cap, uint32_t val, unsigned digits)
{
    static const char k_hex[] = "0123456789abcdef";
    for (unsigned i = digits; i > 0u; i--) {
        if (dst != NULL && (pos + 1u) < cap) {
            dst[pos++] = k_hex[(val >> ((i - 1u) * 4u)) & 0x0Fu];
        }
    }
    if (dst != NULL && cap > 0u) {
        dst[pos] = '\0';
    }
    return pos;
}

static size_t append_pin_name(char *dst, size_t pos, size_t cap, uint8_t pin)
{
    const char port_ch = (char)('A' + (pin / S40_IO_GROUP_STRIDE));
    const uint8_t idx  = (uint8_t)(pin % S40_IO_GROUP_STRIDE);
    char pname[5] = {'P', port_ch, (char)('0' + (idx / 10u)), (char)('0' + (idx % 10u)), '\0'};
    return append_str(dst, pos, cap, pname);
}

static void hw1_emit_log(const char *line)
{
    if (g_hw1_ops != NULL && g_hw1_ops->log_line != NULL && line != NULL) {
        g_hw1_ops->log_line(line);
    }
}

void s40_hw1_probe_register_ops(const s40_hw1_platform_ops_t *ops)
{
    g_hw1_ops = ops;
}

bool s40_hw1_probe_capture_power(s40_hw1_power_snap_t *out)
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (g_hw1_ops != NULL && g_hw1_ops->read_power_snap != NULL) {
        return g_hw1_ops->read_power_snap(out);
    }
    out->dcdc_type = S40_PMU_DCDC_TYPE;
    if (s40_hal_pm_is_vbus_present()) {
        out->flags |= S40_HW1_PWR_FLAG_VBUS;
    }
    if (s40_hal_gpio_read(S40_PIN_EXT_WAKEUP)) {
        out->flags |= S40_HW1_PWR_FLAG_PC04;
    }
    (void)append_str(out->active_locks, 0u, sizeof(out->active_locks), "sim");
    return true;
}

static void hw1_probe_imu(s40_hw1_probe_result_t *res)
{
    s40_hal_gpio_configure(S40_PIN_IMU_VDD_EN, S40_GPIO_OUT_HIGH);
    s40_hal_wdt_kick();
    s40_hal_delay_ms(25u);
    s40_hal_wdt_kick();

    (void)s40_hal_i2c_init(S40_PIN_I2C0_SCL, S40_PIN_I2C0_SDA);
    uint8_t who = 0u;
    int rc = s40_hal_i2c_read_reg(S40_IMU_I2C_ADDR_7BIT,
                                  S40_ICM42607P_REG_WHO_AM_I, &who, 1u);
    uint8_t found_addr = S40_IMU_I2C_ADDR_7BIT;
    if (rc != S40_OK) {
        int alt_rc = s40_hal_i2c_read_reg(S40_ICM42607P_ADDR_ALT,
                                          S40_ICM42607P_REG_WHO_AM_I, &who, 1u);
        if (alt_rc == S40_OK) {
            rc = alt_rc;
            found_addr = S40_ICM42607P_ADDR_ALT;
        } else {
            found_addr = 0u;
        }
    }
    res->imu_rc       = (int8_t)rc;
    res->imu_addr     = found_addr;
    res->imu_who_am_i = (rc == S40_OK) ? who : 0u;
    res->imu_ok       = (rc == S40_OK && who == S40_IMU_WHOAMI_ICM42607P);
}

static void hw1_probe_white_led(s40_hw1_probe_result_t *res, bool quick_mode)
{
    const uint32_t pc02_ms = quick_mode ? 20u : 180u;
    const uint32_t cand_ms = quick_mode ? 10u : S40_LED_PROBE_PULSE_MS;
    char msg[64];

    /* 1. Test PC02 explicitly in both polarities (ONE_IO_TWO_LED Red vs White check) */
    if (s40_led_probe_is_pin_safe(S40_PIN_LED_CANDIDATE)) {
        hw1_emit_log("[HW1:LED] PC02 HIGH_2MA4\n");
        s40_hal_gpio_configure(S40_PIN_LED_CANDIDATE, S40_GPIO_OUT_HIGH_2MA4);
        s40_hal_wdt_kick();
        s40_hal_delay_ms(pc02_ms);
        s40_hal_gpio_configure(S40_PIN_LED_CANDIDATE, S40_GPIO_HIGHZ);
        s40_hal_delay_ms(quick_mode ? 10u : 40u);

        hw1_emit_log("[HW1:LED] PC02 LOW_2MA4\n");
        s40_hal_gpio_configure(S40_PIN_LED_CANDIDATE, S40_GPIO_OUT_LOW_2MA4);
        s40_hal_wdt_kick();
        s40_hal_delay_ms(pc02_ms);
        s40_hal_gpio_configure(S40_PIN_LED_CANDIDATE, S40_GPIO_HIGHZ);
        res->led_tested_count = 1u;
    }

    /* 2. Pulse each of the 10 free candidate pins safely at 2.4 mA -> High-Z */
    for (size_t i = 1u; i < S40_LED_PROBE_CANDIDATE_COUNT; i++) {
        const uint8_t pin = k_led_candidates[i];
        if (!s40_led_probe_is_pin_safe((int)pin)) {
            continue;
        }
        size_t p = append_str(msg, 0u, sizeof(msg), "[HW1:LED] ");
        p = append_pin_name(msg, p, sizeof(msg), pin);
        (void)append_str(msg, p, sizeof(msg), " 2.4mA\n");
        hw1_emit_log(msg);

        s40_hal_gpio_configure(pin, S40_GPIO_OUT_HIGH_2MA4);
        s40_hal_wdt_kick();
        s40_hal_delay_ms(cand_ms);
        s40_hal_gpio_configure(pin, S40_GPIO_OUT_LOW_2MA4);
        s40_hal_wdt_kick();
        s40_hal_delay_ms(cand_ms);
        s40_hal_gpio_configure(pin, S40_GPIO_HIGHZ);
        res->led_tested_count++;
    }
}

static uint16_t hw1_read_touch_mask(void)
{
    uint16_t mask = 0u;
    for (size_t i = 0u; i < S40_HW1_TOUCH_CANDIDATE_COUNT; i++) {
        const uint8_t pin = k_led_candidates[i + 1u];
        if (s40_hal_gpio_read(pin)) {
            mask |= (uint16_t)(1u << i);
        }
    }
    return mask;
}

static void hw1_scan_touch_and_lpctmu(s40_hw1_probe_result_t *res,
                                      uint32_t start_ms, uint32_t duration_ms)
{
    /* Snapshot PD10K vs PU10K idle states to distinguish floating vs externally driven pins */
    for (size_t i = 0u; i < S40_HW1_TOUCH_CANDIDATE_COUNT; i++) {
        s40_hal_gpio_configure(k_led_candidates[i + 1u], S40_GPIO_IN_PD10K);
    }
    s40_hal_delay_ms(10u);
    res->gpio_pd_init_mask = hw1_read_touch_mask();

    for (size_t i = 0u; i < S40_HW1_TOUCH_CANDIDATE_COUNT; i++) {
        s40_hal_gpio_configure(k_led_candidates[i + 1u], S40_GPIO_IN_PU10K);
    }
    s40_hal_delay_ms(10u);
    uint16_t prev_mask = hw1_read_touch_mask();
    res->gpio_pu_init_mask = prev_mask;

    uint32_t base_sum[S40_HW1_LPCTMU_CH_COUNT] = { 0u, 0u };
    uint8_t  base_cnt[S40_HW1_LPCTMU_CH_COUNT] = { 0u, 0u };
    for (size_t c = 0u; c < S40_HW1_LPCTMU_CH_COUNT; c++) {
        res->lpctmu[c].pin     = k_lpctmu_pins[c];
        res->lpctmu[c].ch      = k_lpctmu_chs[c];
        res->lpctmu[c].min_khz = 0xFFFFu;
    }

    hw1_emit_log("[HW1:TOUCH] Place palm on right earcup now...\n");

    uint32_t step = 0u;
    uint32_t max_steps = (duration_ms / S40_HW1_SCAN_STEP_MS) + 2u;
    while (step < max_steps) {
        const uint32_t elapsed = s40_hal_uptime_ms() - start_ms;
        if (elapsed >= duration_ms) {
            break;
        }
        s40_hal_wdt_kick();

        const uint16_t cur_mask = hw1_read_touch_mask();
        const uint16_t diff = (uint16_t)(cur_mask ^ prev_mask);
        if (diff != 0u) {
            res->gpio_changed_mask |= diff;
            for (size_t i = 0u; i < S40_HW1_TOUCH_CANDIDATE_COUNT; i++) {
                if ((diff & (uint16_t)(1u << i)) != 0u && res->gpio_toggles[i] < 0xFFFFu) {
                    res->gpio_toggles[i]++;
                }
            }
            prev_mask = cur_mask;
        }

        if ((step % 5u) == 0u && g_hw1_ops != NULL && g_hw1_ops->read_lpctmu_khz != NULL) {
            for (size_t c = 0u; c < S40_HW1_LPCTMU_CH_COUNT; c++) {
                uint16_t khz = 0u;
                if (g_hw1_ops->read_lpctmu_khz(k_lpctmu_chs[c], &khz)) {
                    s40_hw1_lpctmu_ch_t *st = &res->lpctmu[c];
                    if (khz < st->min_khz) { st->min_khz = khz; }
                    if (khz > st->max_khz) { st->max_khz = khz; }
                    if (base_cnt[c] < 3u) {
                        base_sum[c] += khz;
                        base_cnt[c]++;
                        st->base_khz = (uint16_t)(base_sum[c] / base_cnt[c]);
                    } else {
                        uint16_t delta = (khz >= st->base_khz)
                                             ? (uint16_t)(khz - st->base_khz)
                                             : (uint16_t)(st->base_khz - khz);
                        if (delta > st->max_delta_khz) {
                            st->max_delta_khz = delta;
                        }
                    }
                }
                s40_hal_gpio_configure(k_lpctmu_pins[c], S40_GPIO_IN_PU10K);
            }
            /* Re-sync prev_mask after temporary LPCTMU switch on PB00/PB04 */
            prev_mask = hw1_read_touch_mask();
        }

        s40_hal_delay_ms(S40_HW1_SCAN_STEP_MS);
        step++;
    }

    for (size_t c = 0u; c < S40_HW1_LPCTMU_CH_COUNT; c++) {
        if (res->lpctmu[c].min_khz == 0xFFFFu) {
            res->lpctmu[c].min_khz = 0u;
        }
    }

    /* Always restore all 10 candidate pins to High-Z to prevent idle leakage */
    for (size_t i = 0u; i < S40_HW1_TOUCH_CANDIDATE_COUNT; i++) {
        s40_hal_gpio_configure(k_led_candidates[i + 1u], S40_GPIO_HIGHZ);
    }
}

int s40_hw1_probe_run(uint32_t duration_ms, s40_hw1_probe_result_t *out)
{
    if (g_hw1_running) {
        return S40_ERR_BUSY;
    }
    if (duration_ms == 0u) {
        duration_ms = S40_HW1_DEFAULT_DURATION_MS;
    }
    if (duration_ms < 100u) {
        duration_ms = 100u;
    } else if (duration_ms > 15000u) {
        duration_ms = 15000u;
    }

    g_hw1_running = true;
    const uint32_t start_ms = s40_hal_uptime_ms();

    s40_hw1_probe_result_t res;
    memset(&res, 0, sizeof(res));
    res.running     = true;
    res.duration_ms = duration_ms;

    hw1_emit_log("[HW1] Starting peripheral probe...\n");
    (void)s40_hw1_probe_capture_power(&res.pwr);
    hw1_probe_imu(&res);
    hw1_probe_white_led(&res, duration_ms < 2500u);
    hw1_scan_touch_and_lpctmu(&res, start_ms, duration_ms);

    res.elapsed_ms = s40_hal_uptime_ms() - start_ms;
    res.running    = false;
    res.valid      = true;
    g_hw1_last     = res;
    g_hw1_running  = false;

    if (out != NULL) {
        *out = res;
    }
    hw1_emit_log("[HW1] Probe complete.\n");
    return S40_OK;
}

int s40_hw1_probe_request_async(uint32_t duration_ms)
{
    if (g_hw1_running || g_hw1_pending_ms != 0u) {
        return S40_ERR_BUSY;
    }
    if (duration_ms == 0u) {
        duration_ms = S40_HW1_DEFAULT_DURATION_MS;
    }
    if (duration_ms < 100u) {
        duration_ms = 100u;
    } else if (duration_ms > 15000u) {
        duration_ms = 15000u;
    }
    g_hw1_pending_ms = duration_ms;
    return S40_OK;
}

bool s40_hw1_probe_poll_async(void)
{
    const uint32_t dur = g_hw1_pending_ms;
    if (dur == 0u) {
        return false;
    }
    g_hw1_pending_ms = 0u;
    (void)s40_hw1_probe_run(dur, NULL);
    return true;
}

bool s40_hw1_probe_get_last(s40_hw1_probe_result_t *out)
{
    if (out == NULL || !g_hw1_last.valid) {
        return false;
    }
    *out = g_hw1_last;
    return true;
}

bool s40_hw1_probe_is_running(void)
{
    return g_hw1_running || (g_hw1_pending_ms != 0u);
}

size_t s40_hw1_probe_format_power(const s40_hw1_power_snap_t *pwr, char *buf, size_t cap)
{
    if (pwr == NULL || buf == NULL || cap == 0u) {
        return 0u;
    }
    size_t p = append_str(buf, 0u, cap, "PWR sys=");
    p = append_u32(buf, p, cap, pwr->sys_hz / 1000000u);
    p = append_str(buf, p, cap, "MHz lsb=");
    p = append_u32(buf, p, cap, pwr->lsb_hz / 1000000u);
    p = append_str(buf, p, cap, "MHz hsb_sel=0x");
    p = append_hex(buf, p, cap, pwr->hsb_sel, 2u);
    p = append_str(buf, p, cap, " div=0x");
    p = append_hex(buf, p, cap, pwr->hsb_div, 2u);
    p = append_str(buf, p, cap, " dcdc=type");
    p = append_u32(buf, p, cap, pwr->dcdc_type);
    p = append_str(buf, p, cap, "/0x");
    p = append_hex(buf, p, cap, pwr->dcdc_reg, 8u);
    p = append_str(buf, p, cap, " ana=0x");
    p = append_hex(buf, p, cap, pwr->ana_read, 2u);
    p = append_str(buf, p, cap, " lp=");
    p = append_u32(buf, p, cap, pwr->lp_sel);
    p = append_str(buf, p, cap, " flg=0x");
    p = append_hex(buf, p, cap, pwr->flags, 2u);
    p = append_str(buf, p, cap, " locks=");
    p = append_u32(buf, p, cap, pwr->lp_locks_active);
    p = append_str(buf, p, cap, "/");
    p = append_u32(buf, p, cap, pwr->lp_target_total);
    p = append_str(buf, p, cap, " [");
    p = append_str(buf, p, cap, (pwr->active_locks[0] != '\0') ? pwr->active_locks : "none");
    p = append_str(buf, p, cap, "]\n");
    return p;
}

size_t s40_hw1_probe_format_report(const s40_hw1_probe_result_t *res, char *buf, size_t cap)
{
    if (res == NULL || buf == NULL || cap == 0u) {
        return 0u;
    }
    size_t p = append_str(buf, 0u, cap, "HW1 elapsed=");
    p = append_u32(buf, p, cap, res->elapsed_ms);
    p = append_str(buf, p, cap, "ms IMU: addr=0x");
    p = append_hex(buf, p, cap, res->imu_addr, 2u);
    p = append_str(buf, p, cap, " who=0x");
    p = append_hex(buf, p, cap, res->imu_who_am_i, 2u);
    p = append_str(buf, p, cap, res->imu_ok ? " OK" : " FAIL");
    p = append_str(buf, p, cap, " LED_TESTED=");
    p = append_u32(buf, p, cap, res->led_tested_count);
    p = append_str(buf, p, cap, "\nTOUCH pu=0x");
    p = append_hex(buf, p, cap, res->gpio_pu_init_mask, 3u);
    p = append_str(buf, p, cap, " pd=0x");
    p = append_hex(buf, p, cap, res->gpio_pd_init_mask, 3u);
    p = append_str(buf, p, cap, " chg=0x");
    p = append_hex(buf, p, cap, res->gpio_changed_mask, 3u);
    p = append_str(buf, p, cap, " edges:");
    for (size_t i = 0u; i < S40_HW1_TOUCH_CANDIDATE_COUNT; i++) {
        if (res->gpio_toggles[i] > 0u) {
            p = append_str(buf, p, cap, " ");
            p = append_pin_name(buf, p, cap, k_led_candidates[i + 1u]);
            p = append_str(buf, p, cap, "=");
            p = append_u32(buf, p, cap, res->gpio_toggles[i]);
        }
    }
    if (res->gpio_changed_mask == 0u) {
        p = append_str(buf, p, cap, " none");
    }
    p = append_str(buf, p, cap, "\nLPCTMU:");
    for (size_t c = 0u; c < S40_HW1_LPCTMU_CH_COUNT; c++) {
        p = append_str(buf, p, cap, " ");
        p = append_pin_name(buf, p, cap, res->lpctmu[c].pin);
        p = append_str(buf, p, cap, "(ch");
        p = append_u32(buf, p, cap, res->lpctmu[c].ch);
        p = append_str(buf, p, cap, ") base=");
        p = append_u32(buf, p, cap, res->lpctmu[c].base_khz);
        p = append_str(buf, p, cap, " min=");
        p = append_u32(buf, p, cap, res->lpctmu[c].min_khz);
        p = append_str(buf, p, cap, " max=");
        p = append_u32(buf, p, cap, res->lpctmu[c].max_khz);
        p = append_str(buf, p, cap, " d=");
        p = append_u32(buf, p, cap, res->lpctmu[c].max_delta_khz);
        p = append_str(buf, p, cap, "kHz");
    }
    p = append_str(buf, p, cap, "\n");
    if (p < cap) {
        p += s40_hw1_probe_format_power(&res->pwr, buf + p, cap - p);
    }
    return p;
}
