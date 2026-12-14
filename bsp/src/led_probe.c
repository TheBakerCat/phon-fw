/*
 * Phon S40 Safe Interactive LED Pin Discovery Probe
 *
 * Strictly guards PC07 (RF bond), PC03 (power hold), PC01 (IMU VDD), PC04 (wake),
 * PB01..PB03 (ADKEY & SW I2C0), and all 5 differential mic/bias groups (ADC0..4).
 */

#include "phon/bsp/led_probe.h"
#include "phon/board/descriptor.h"
#include "phon/hal/gpio.h"
#include "phon/hal/i2c.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

#include <string.h>

#define PHON_LED_PROBE_MAX_PINS 64u

static const phon_board_descriptor_t *g_cached_board = NULL;
static uint8_t                       g_led_candidates[PHON_LED_PROBE_MAX_PINS];
static size_t                        g_led_candidate_count = 0u;
static size_t                        g_probe_cursor = 0u;

static bool is_mapped_protected_pin(const phon_board_descriptor_t *bd, uint8_t pin)
{
    if (pin == PHON_PIN_NONE) {
        return true;
    }
    return (bd->pin_rf_bond_untouchable != PHON_PIN_NONE && pin == bd->pin_rf_bond_untouchable) ||
           (bd->pin_power_hold != PHON_PIN_NONE && pin == bd->pin_power_hold) ||
           (bd->pin_imu_vdd_en != PHON_PIN_NONE && pin == bd->pin_imu_vdd_en) ||
           (bd->pin_ext_wakeup != PHON_PIN_NONE && pin == bd->pin_ext_wakeup) ||
           (bd->pin_adkey != PHON_PIN_NONE && pin == bd->pin_adkey) ||
           (bd->pin_i2c0_sda != PHON_PIN_NONE && pin == bd->pin_i2c0_sda) ||
           (bd->pin_i2c0_scl != PHON_PIN_NONE && pin == bd->pin_i2c0_scl) ||
           (bd->pin_adc0_ff_p != PHON_PIN_NONE && pin == bd->pin_adc0_ff_p) ||
           (bd->pin_adc0_ff_n != PHON_PIN_NONE && pin == bd->pin_adc0_ff_n);
}

static void ensure_candidates_loaded(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    if (bd == NULL || g_cached_board == bd) {
        return;
    }
    const uint16_t masks[4] = {
        bd->unmapped_porta_mask,
        bd->unmapped_portb_mask,
        bd->unmapped_portc_mask,
        bd->unmapped_portd_mask
    };
    size_t n = 0u;
    if (bd->pin_led_red < 64u && !is_mapped_protected_pin(bd, bd->pin_led_red)) {
        const uint8_t port = (uint8_t)(bd->pin_led_red / PHON_IO_GROUP_STRIDE);
        const uint8_t bit  = (uint8_t)(bd->pin_led_red % PHON_IO_GROUP_STRIDE);
        if (port < 4u && (masks[port] & (uint16_t)(1u << bit)) != 0u) {
            g_led_candidates[n++] = bd->pin_led_red;
        }
    }
    for (uint8_t port = 0u; port < 4u; port++) {
        for (uint8_t bit = 0u; bit < 16u; bit++) {
            if ((masks[port] & (uint16_t)(1u << bit)) == 0u) {
                continue;
            }
            const uint8_t pin = (uint8_t)(port * PHON_IO_GROUP_STRIDE + bit);
            if (pin == bd->pin_led_red && n > 0u && g_led_candidates[0] == bd->pin_led_red) {
                continue;
            }
            if (!is_mapped_protected_pin(bd, pin) && n < PHON_LED_PROBE_MAX_PINS) {
                g_led_candidates[n++] = pin;
            }
        }
    }
    g_led_candidate_count = n;
    g_cached_board = bd;
}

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

void phon_led_probe_reset(void)
{
    g_probe_cursor = 0u;
}

const uint8_t *phon_led_probe_candidates(size_t *out_count)
{
    ensure_candidates_loaded();
    if (out_count != NULL) {
        *out_count = g_led_candidate_count;
    }
    return g_led_candidates;
}

bool phon_led_probe_is_pin_safe(int pin)
{
    ensure_candidates_loaded();
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    if (bd == NULL || pin < 0 || pin >= 64) {
        return false;
    }
    const uint8_t u_pin = (uint8_t)pin;
    if (is_mapped_protected_pin(bd, u_pin)) {
        return false;
    }
    for (size_t i = 0u; i < g_led_candidate_count; i++) {
        if (g_led_candidates[i] == u_pin) {
            return true;
        }
    }
    return false;
}

int phon_led_probe_step(int pin_or_neg1_for_next, char *report_out, size_t max_len)
{
    ensure_candidates_loaded();
    if (report_out != NULL && max_len > 0u) {
        report_out[0] = '\0';
    }

    uint8_t target_pin = 0u;
    if (pin_or_neg1_for_next == -1) {
        if (g_led_candidate_count == 0u) {
            return PHON_ERR_ARG;
        }
        target_pin = g_led_candidates[g_probe_cursor % g_led_candidate_count];
        g_probe_cursor = (g_probe_cursor + 1u) % g_led_candidate_count;
    } else {
        if (!phon_led_probe_is_pin_safe(pin_or_neg1_for_next)) {
            size_t p = append_str(report_out, 0u, max_len, "LED_PROBE REJECTED unsafe pin=");
            if (pin_or_neg1_for_next < 0) {
                p = append_str(report_out, p, max_len, "-");
                (void)append_u32(report_out, p, max_len, (uint32_t)(-pin_or_neg1_for_next));
            } else {
                (void)append_u32(report_out, p, max_len, (uint32_t)pin_or_neg1_for_next);
            }
            return PHON_ERR_ARG;
        }
        target_pin = (uint8_t)pin_or_neg1_for_next;
    }

    if (!phon_led_probe_is_pin_safe((int)target_pin)) {
        return PHON_ERR_ARG;
    }

    /* 2.4 mA current-limited bi-polarity pulse -> immediate High-Z restore */
    phon_hal_gpio_configure(target_pin, PHON_GPIO_OUT_HIGH_2MA4);
    phon_hal_delay_ms(PHON_LED_PROBE_PULSE_MS);
    phon_hal_gpio_configure(target_pin, PHON_GPIO_OUT_LOW_2MA4);
    phon_hal_delay_ms(PHON_LED_PROBE_PULSE_MS);
    phon_hal_gpio_configure(target_pin, PHON_GPIO_HIGHZ);

    if (report_out != NULL && max_len > 0u) {
        const char port_ch = (char)('A' + (target_pin / PHON_IO_GROUP_STRIDE));
        const uint8_t idx  = (uint8_t)(target_pin % PHON_IO_GROUP_STRIDE);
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

#define PHON_ICM42607P_REG_WHO_AM_I    0x75u
#define PHON_ICM42607P_WHO_AM_I_VAL    0x60u
#define PHON_ICM42607P_ADDR_ALT        0x68u
#define PHON_HW1_SCAN_STEP_MS          20u

static const phon_hw1_platform_ops_t *g_hw1_ops = NULL;
static phon_hw1_probe_result_t        g_hw1_last;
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
    const char port_ch = (char)('A' + (pin / PHON_IO_GROUP_STRIDE));
    const uint8_t idx  = (uint8_t)(pin % PHON_IO_GROUP_STRIDE);
    char pname[5] = {'P', port_ch, (char)('0' + (idx / 10u)), (char)('0' + (idx % 10u)), '\0'};
    return append_str(dst, pos, cap, pname);
}

static void hw1_emit_log(const char *line)
{
    if (g_hw1_ops != NULL && g_hw1_ops->log_line != NULL && line != NULL) {
        g_hw1_ops->log_line(line);
    }
}

void phon_hw1_probe_register_ops(const phon_hw1_platform_ops_t *ops)
{
    g_hw1_ops = ops;
}

bool phon_hw1_probe_capture_power(phon_hw1_power_snap_t *out)
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (g_hw1_ops != NULL && g_hw1_ops->read_power_snap != NULL) {
        return g_hw1_ops->read_power_snap(out);
    }
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    out->dcdc_type = bd->pmu_dcdc_type;
    if (phon_hal_pm_is_vbus_present()) {
        out->flags |= PHON_HW1_PWR_FLAG_VBUS;
    }
    if (phon_hal_gpio_read(bd->pin_ext_wakeup)) {
        out->flags |= PHON_HW1_PWR_FLAG_PC04;
    }
    (void)append_str(out->active_locks, 0u, sizeof(out->active_locks), "sim");
    return true;
}

static void hw1_probe_imu(phon_hw1_probe_result_t *res)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    phon_hal_gpio_configure(bd->pin_imu_vdd_en, PHON_GPIO_OUT_HIGH);
    phon_hal_wdt_kick();
    phon_hal_delay_ms(25u);
    phon_hal_wdt_kick();

    (void)phon_hal_i2c_init(bd->pin_i2c0_scl, bd->pin_i2c0_sda);
    uint8_t who = 0u;
    int rc = phon_hal_i2c_read_reg(bd->imu_i2c_addr_7bit,
                                  PHON_ICM42607P_REG_WHO_AM_I, &who, 1u);
    uint8_t found_addr = bd->imu_i2c_addr_7bit;
    if (rc != PHON_OK) {
        int alt_rc = phon_hal_i2c_read_reg(PHON_ICM42607P_ADDR_ALT,
                                          PHON_ICM42607P_REG_WHO_AM_I, &who, 1u);
        if (alt_rc == PHON_OK) {
            rc = alt_rc;
            found_addr = PHON_ICM42607P_ADDR_ALT;
        } else {
            found_addr = 0u;
        }
    }
    res->imu_rc       = (int8_t)rc;
    res->imu_addr     = found_addr;
    res->imu_who_am_i = (rc == PHON_OK) ? who : 0u;
    res->imu_ok       = (rc == PHON_OK && who == PHON_ICM42607P_WHO_AM_I_VAL);
}

static void hw1_probe_white_led(phon_hw1_probe_result_t *res, bool quick_mode)
{
    ensure_candidates_loaded();
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const uint32_t pc02_ms = quick_mode ? 20u : 180u;
    const uint32_t cand_ms = quick_mode ? 10u : PHON_LED_PROBE_PULSE_MS;
    char msg[64];

    /* 1. Test primary LED candidate explicitly in both polarities */
    if (phon_led_probe_is_pin_safe(bd->pin_led_red)) {
        hw1_emit_log("[HW1:LED] PRIMARY HIGH_2MA4\n");
        phon_hal_gpio_configure(bd->pin_led_red, PHON_GPIO_OUT_HIGH_2MA4);
        phon_hal_wdt_kick();
        phon_hal_delay_ms(pc02_ms);
        phon_hal_gpio_configure(bd->pin_led_red, PHON_GPIO_HIGHZ);
        phon_hal_delay_ms(quick_mode ? 10u : 40u);

        hw1_emit_log("[HW1:LED] PRIMARY LOW_2MA4\n");
        phon_hal_gpio_configure(bd->pin_led_red, PHON_GPIO_OUT_LOW_2MA4);
        phon_hal_wdt_kick();
        phon_hal_delay_ms(pc02_ms);
        phon_hal_gpio_configure(bd->pin_led_red, PHON_GPIO_HIGHZ);
        res->led_tested_count = 1u;
    }

    /* 2. Pulse each of the free candidate pins safely at 2.4 mA -> High-Z */
    for (size_t i = 1u; i < g_led_candidate_count; i++) {
        const uint8_t pin = g_led_candidates[i];
        if (!phon_led_probe_is_pin_safe((int)pin)) {
            continue;
        }
        size_t p = append_str(msg, 0u, sizeof(msg), "[HW1:LED] ");
        p = append_pin_name(msg, p, sizeof(msg), pin);
        (void)append_str(msg, p, sizeof(msg), " 2.4mA\n");
        hw1_emit_log(msg);

        phon_hal_gpio_configure(pin, PHON_GPIO_OUT_HIGH_2MA4);
        phon_hal_wdt_kick();
        phon_hal_delay_ms(cand_ms);
        phon_hal_gpio_configure(pin, PHON_GPIO_OUT_LOW_2MA4);
        phon_hal_wdt_kick();
        phon_hal_delay_ms(cand_ms);
        phon_hal_gpio_configure(pin, PHON_GPIO_HIGHZ);
        res->led_tested_count++;
    }
}

static size_t hw1_touch_cand_count(void)
{
    if (g_led_candidate_count <= 1u) {
        return 0u;
    }
    const size_t avail = g_led_candidate_count - 1u;
    return (avail < PHON_HW1_TOUCH_CANDIDATE_COUNT) ? avail : PHON_HW1_TOUCH_CANDIDATE_COUNT;
}

static uint16_t hw1_read_touch_mask(void)
{
    uint16_t mask = 0u;
    const size_t n = hw1_touch_cand_count();
    for (size_t i = 0u; i < n; i++) {
        const uint8_t pin = g_led_candidates[i + 1u];
        if (phon_hal_gpio_read(pin)) {
            mask |= (uint16_t)(1u << i);
        }
    }
    return mask;
}

static void hw1_scan_touch_and_lpctmu(phon_hw1_probe_result_t *res,
                                      uint32_t start_ms, uint32_t duration_ms)
{
    ensure_candidates_loaded();
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const uint8_t lpctmu_pins[PHON_HW1_LPCTMU_CH_COUNT] = { bd->pin_touch_right, bd->pin_led_white };
    const uint8_t lpctmu_chs[PHON_HW1_LPCTMU_CH_COUNT]  = { bd->touch_lpctm_ch, 4u };
    const size_t touch_n = hw1_touch_cand_count();

    /* Snapshot PD10K vs PU10K idle states to distinguish floating vs externally driven pins */
    for (size_t i = 0u; i < touch_n; i++) {
        phon_hal_gpio_configure(g_led_candidates[i + 1u], PHON_GPIO_IN_PD10K);
    }
    phon_hal_delay_ms(10u);
    res->gpio_pd_init_mask = hw1_read_touch_mask();

    for (size_t i = 0u; i < touch_n; i++) {
        phon_hal_gpio_configure(g_led_candidates[i + 1u], PHON_GPIO_IN_PU10K);
    }
    phon_hal_delay_ms(10u);
    uint16_t prev_mask = hw1_read_touch_mask();
    res->gpio_pu_init_mask = prev_mask;

    uint32_t base_sum[PHON_HW1_LPCTMU_CH_COUNT] = { 0u, 0u };
    uint8_t  base_cnt[PHON_HW1_LPCTMU_CH_COUNT] = { 0u, 0u };
    for (size_t c = 0u; c < PHON_HW1_LPCTMU_CH_COUNT; c++) {
        res->lpctmu[c].pin     = lpctmu_pins[c];
        res->lpctmu[c].ch      = lpctmu_chs[c];
        res->lpctmu[c].min_khz = 0xFFFFu;
    }

    hw1_emit_log("[HW1:TOUCH] Place palm on right earcup now...\n");

    uint32_t step = 0u;
    uint32_t max_steps = (duration_ms / PHON_HW1_SCAN_STEP_MS) + 2u;
    while (step < max_steps) {
        const uint32_t elapsed = phon_hal_uptime_ms() - start_ms;
        if (elapsed >= duration_ms) {
            break;
        }
        phon_hal_wdt_kick();

        const uint16_t cur_mask = hw1_read_touch_mask();
        const uint16_t diff = (uint16_t)(cur_mask ^ prev_mask);
        if (diff != 0u) {
            res->gpio_changed_mask |= diff;
            for (size_t i = 0u; i < touch_n; i++) {
                if ((diff & (uint16_t)(1u << i)) != 0u && res->gpio_toggles[i] < 0xFFFFu) {
                    res->gpio_toggles[i]++;
                }
            }
            prev_mask = cur_mask;
        }

        if ((step % 5u) == 0u && g_hw1_ops != NULL && g_hw1_ops->read_lpctmu_khz != NULL) {
            for (size_t c = 0u; c < PHON_HW1_LPCTMU_CH_COUNT; c++) {
                uint16_t khz = 0u;
                if (g_hw1_ops->read_lpctmu_khz(lpctmu_chs[c], &khz)) {
                    phon_hw1_lpctmu_ch_t *st = &res->lpctmu[c];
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
                phon_hal_gpio_configure(lpctmu_pins[c], PHON_GPIO_IN_PU10K);
            }
            /* Re-sync prev_mask after temporary LPCTMU switch */
            prev_mask = hw1_read_touch_mask();
        }

        phon_hal_delay_ms(PHON_HW1_SCAN_STEP_MS);
        step++;
    }

    for (size_t c = 0u; c < PHON_HW1_LPCTMU_CH_COUNT; c++) {
        if (res->lpctmu[c].min_khz == 0xFFFFu) {
            res->lpctmu[c].min_khz = 0u;
        }
    }

    /* Always restore all candidate pins to High-Z to prevent idle leakage */
    for (size_t i = 0u; i < touch_n; i++) {
        phon_hal_gpio_configure(g_led_candidates[i + 1u], PHON_GPIO_HIGHZ);
    }
}

int phon_hw1_probe_run(uint32_t duration_ms, phon_hw1_probe_result_t *out)
{
    if (g_hw1_running) {
        return PHON_ERR_BUSY;
    }
    if (duration_ms == 0u) {
        duration_ms = PHON_HW1_DEFAULT_DURATION_MS;
    }
    if (duration_ms < 100u) {
        duration_ms = 100u;
    } else if (duration_ms > 15000u) {
        duration_ms = 15000u;
    }

    g_hw1_running = true;
    const uint32_t start_ms = phon_hal_uptime_ms();

    phon_hw1_probe_result_t res;
    memset(&res, 0, sizeof(res));
    res.running     = true;
    res.duration_ms = duration_ms;

    hw1_emit_log("[HW1] Starting peripheral probe...\n");
    (void)phon_hw1_probe_capture_power(&res.pwr);
    hw1_probe_imu(&res);
    hw1_probe_white_led(&res, duration_ms < 2500u);
    hw1_scan_touch_and_lpctmu(&res, start_ms, duration_ms);

    res.elapsed_ms = phon_hal_uptime_ms() - start_ms;
    res.running    = false;
    res.valid      = true;
    g_hw1_last     = res;
    g_hw1_running  = false;

    if (out != NULL) {
        *out = res;
    }
    hw1_emit_log("[HW1] Probe complete.\n");
    return PHON_OK;
}

int phon_hw1_probe_request_async(uint32_t duration_ms)
{
    if (g_hw1_running || g_hw1_pending_ms != 0u) {
        return PHON_ERR_BUSY;
    }
    if (duration_ms == 0u) {
        duration_ms = PHON_HW1_DEFAULT_DURATION_MS;
    }
    if (duration_ms < 100u) {
        duration_ms = 100u;
    } else if (duration_ms > 15000u) {
        duration_ms = 15000u;
    }
    g_hw1_pending_ms = duration_ms;
    return PHON_OK;
}

bool phon_hw1_probe_poll_async(void)
{
    const uint32_t dur = g_hw1_pending_ms;
    if (dur == 0u) {
        return false;
    }
    g_hw1_pending_ms = 0u;
    (void)phon_hw1_probe_run(dur, NULL);
    return true;
}

bool phon_hw1_probe_get_last(phon_hw1_probe_result_t *out)
{
    if (out == NULL || !g_hw1_last.valid) {
        return false;
    }
    *out = g_hw1_last;
    return true;
}

bool phon_hw1_probe_is_running(void)
{
    return g_hw1_running || (g_hw1_pending_ms != 0u);
}

size_t phon_hw1_probe_format_power(const phon_hw1_power_snap_t *pwr, char *buf, size_t cap)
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

size_t phon_hw1_probe_format_report(const phon_hw1_probe_result_t *res, char *buf, size_t cap)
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
    ensure_candidates_loaded();
    const size_t touch_n = hw1_touch_cand_count();
    for (size_t i = 0u; i < touch_n; i++) {
        if (res->gpio_toggles[i] > 0u) {
            p = append_str(buf, p, cap, " ");
            p = append_pin_name(buf, p, cap, g_led_candidates[i + 1u]);
            p = append_str(buf, p, cap, "=");
            p = append_u32(buf, p, cap, res->gpio_toggles[i]);
        }
    }
    if (res->gpio_changed_mask == 0u) {
        p = append_str(buf, p, cap, " none");
    }
    p = append_str(buf, p, cap, "\nLPCTMU:");
    for (size_t c = 0u; c < PHON_HW1_LPCTMU_CH_COUNT; c++) {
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
        p += phon_hw1_probe_format_power(&res->pwr, buf + p, cap - p);
    }
    return p;
}
