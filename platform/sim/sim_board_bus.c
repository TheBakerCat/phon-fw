/*
 * Deterministic Host Simulator: GPIO, SARADC, I2C + Virtual ICM-42607-P (0x69),
 * Power Management, Watchdog, and P11 WOM Staging.
 */

#include "phon/sim/sim_harness.h"
#include "phon/board/descriptor.h"
#include "phon/hal/os.h"

#include <string.h>

#define SIM_TOUCH_MAX_CH       4u
#define SIM_FIFO_CAP_PKTS     128u

static struct {
    phon_gpio_mode_t gpio_mode[256];
    bool            gpio_out[256];
    bool            gpio_ext_in[256];
    bool            gpio_ext_driven[256];
    uint32_t        pc07_touch_cnt;

    uint16_t        adkey_raw;
    uint16_t        vbat_raw;
    uint16_t        vbg_raw;
    uint16_t        hpvdd_mv;

    uint16_t        touch_khz[SIM_TOUCH_MAX_CH];
    bool            touch_ready[SIM_TOUCH_MAX_CH];
    bool            led_red_on;
    bool            led_white_on;
    uint16_t        led_red_q10k;
    uint16_t        led_white_q10k;

    uint32_t        uptime_ms;
    bool            wdt_armed;
    uint32_t        wdt_kicks;
    bool            vbus_present;
    uint16_t        charger_max_ma;
    uint32_t        reboot_cnt;
    bool            entered_dfu;
    bool            entered_smart_soff;
    bool            entered_hard_poff;
    bool            p11_wom_staged;
    uint8_t         p11_wom_thr_mg;
    int             p11_wom_int_pin;

    bool            i2c_inited;
    uint8_t         icm_whoami;
    int             icm_int1_pin;
    int             icm_int2_pin;
    bool            icm_vdd_on;
    uint8_t         icm_b0[256];
    uint8_t         icm_m1[256];
    uint8_t         fifo[SIM_FIFO_CAP_PKTS][16];
    uint16_t        fifo_head;
    uint16_t        fifo_count;
} g_bus;

extern void phon_sim_bt_audio_usb_reset(void);

static void sim_icm_por_reset(void)
{
    memset(g_bus.icm_b0, 0, sizeof(g_bus.icm_b0));
    memset(g_bus.icm_m1, 0, sizeof(g_bus.icm_m1));
    g_bus.icm_b0[0x75] = g_bus.icm_whoami;
    g_bus.icm_b0[0x28] = 0x01u;
    g_bus.fifo_head    = 0u;
    g_bus.fifo_count   = 0u;
}

static bool sim_icm_eval_int_pin(uint8_t pin, bool *out_lvl)
{
    if (!g_bus.icm_vdd_on) {
        return false;
    }
    const uint8_t cfg = g_bus.icm_b0[0x06];
    const bool wom_on = (g_bus.icm_b0[0x3B] & 0x07u) != 0u;

    if ((int)pin == g_bus.icm_int1_pin && (cfg & 0x02u) != 0u) {
        bool act_hi = (cfg & 0x01u) != 0u;
        bool fire   = wom_on && ((g_bus.icm_b0[0x2C] & 0x07u) != 0u);
        *out_lvl    = fire ? act_hi : !act_hi;
        return true;
    }
    if ((int)pin == g_bus.icm_int2_pin && (cfg & 0x10u) != 0u) {
        bool act_hi = (cfg & 0x08u) != 0u;
        bool fire   = wom_on && ((g_bus.icm_b0[0x2F] & 0x07u) != 0u);
        *out_lvl    = fire ? act_hi : !act_hi;
        return true;
    }
    return false;
}

void phon_hal_gpio_configure(uint8_t pin, phon_gpio_mode_t mode)
{
    if (pin == PHON_PIN_NONE) {
        return;
    }
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    if (bd->pin_rf_bond_untouchable != PHON_PIN_NONE && pin == bd->pin_rf_bond_untouchable) {
        g_bus.pc07_touch_cnt++;
        return;
    }
    g_bus.gpio_mode[pin] = mode;
    if (mode == PHON_GPIO_OUT_HIGH || mode == PHON_GPIO_OUT_HIGH_2MA4) {
        g_bus.gpio_out[pin] = true;
    } else if (mode == PHON_GPIO_OUT_LOW || mode == PHON_GPIO_OUT_LOW_2MA4) {
        g_bus.gpio_out[pin] = false;
    }
    if (pin == bd->pin_imu_vdd_en) {
        bool vdd = (mode == PHON_GPIO_OUT_HIGH || mode == PHON_GPIO_OUT_HIGH_2MA4) && g_bus.gpio_out[pin];
        if (vdd != g_bus.icm_vdd_on) {
            g_bus.icm_vdd_on = vdd;
            sim_icm_por_reset();
        }
    }
}

void phon_hal_gpio_write(uint8_t pin, bool high)
{
    if (pin == PHON_PIN_NONE) {
        return;
    }
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    if (bd->pin_rf_bond_untouchable != PHON_PIN_NONE && pin == bd->pin_rf_bond_untouchable) {
        g_bus.pc07_touch_cnt++;
        return;
    }
    g_bus.gpio_out[pin] = high;
    if (pin == bd->pin_imu_vdd_en && high != g_bus.icm_vdd_on) {
        g_bus.icm_vdd_on = high;
        sim_icm_por_reset();
    }
}

bool phon_hal_gpio_read(uint8_t pin)
{
    if (pin == PHON_PIN_NONE) {
        return false;
    }
    phon_gpio_mode_t m = g_bus.gpio_mode[pin];
    if (m == PHON_GPIO_OUT_LOW || m == PHON_GPIO_OUT_HIGH ||
        m == PHON_GPIO_OUT_LOW_2MA4 || m == PHON_GPIO_OUT_HIGH_2MA4) {
        return g_bus.gpio_out[pin];
    }
    bool icm_lvl = false;
    if (sim_icm_eval_int_pin(pin, &icm_lvl)) {
        return icm_lvl;
    }
    if (g_bus.gpio_ext_driven[pin]) {
        return g_bus.gpio_ext_in[pin];
    }
    return (m == PHON_GPIO_IN_PU10K);
}

uint32_t phon_hal_gpio_read_port(uint8_t port_idx)
{
    if (port_idx >= 4u) {
        return 0u;
    }
    uint32_t mask = 0u;
    for (uint8_t b = 0u; b < 16u; b++) {
        if (phon_hal_gpio_read((uint8_t)(port_idx * 16u + b))) {
            mask |= (1u << b);
        }
    }
    return mask;
}

int phon_hal_i2c_init(uint8_t scl_pin, uint8_t sda_pin)
{
    (void)scl_pin;
    (void)sda_pin;
    g_bus.i2c_inited = true;
    return PHON_OK;
}

int phon_hal_i2c_write_reg(uint8_t addr7, uint8_t reg, const uint8_t *data, size_t len)
{
    if (addr7 != phon_board_descriptor()->imu_i2c_addr_7bit || !g_bus.icm_vdd_on || (len > 0u && data == NULL)) {
        return PHON_ERR_IO;
    }
    for (size_t i = 0u; i < len; i++) {
        uint8_t r = (uint8_t)(reg + i);
        uint8_t v = data[i];
        if (r == 0x02u) {
            if ((v & 0x10u) != 0u) {
                sim_icm_por_reset();
            } else if ((v & 0x04u) != 0u) {
                g_bus.fifo_head  = 0u;
                g_bus.fifo_count = 0u;
            }
        } else if (r == 0x7Bu) {
            if ((g_bus.icm_b0[0x1F] & 0x10u) != 0u && g_bus.icm_b0[0x79] == 0x00u) {
                uint8_t m = g_bus.icm_b0[0x7A];
                g_bus.icm_m1[m] = v;
                g_bus.icm_b0[0x7A] = (uint8_t)(m + 1u);
            }
            g_bus.icm_b0[r] = v;
        } else if (r != 0x75u) {
            g_bus.icm_b0[r] = v;
        }
    }
    return PHON_OK;
}

int phon_hal_i2c_read_reg(uint8_t addr7, uint8_t reg, uint8_t *out, size_t len)
{
    if (addr7 != phon_board_descriptor()->imu_i2c_addr_7bit || !g_bus.icm_vdd_on || out == NULL) {
        return PHON_ERR_IO;
    }
    if (reg == 0x3Fu && len == 16u) {
        if (g_bus.fifo_count == 0u) {
            memset(out, 0, 16u);
            out[0] = 0x80u;
            return PHON_OK;
        }
        memcpy(out, g_bus.fifo[g_bus.fifo_head], 16u);
        g_bus.fifo_head = (uint16_t)((g_bus.fifo_head + 1u) % SIM_FIFO_CAP_PKTS);
        g_bus.fifo_count--;
        return PHON_OK;
    }
    for (size_t i = 0u; i < len; i++) {
        uint8_t r = (uint8_t)(reg + i);
        uint16_t cnt = ((g_bus.icm_b0[0x35] & 0x40u) != 0u) ? g_bus.fifo_count
                                                             : (uint16_t)(g_bus.fifo_count * 16u);
        if (r == 0x00u) {
            out[i] = ((g_bus.icm_b0[0x1F] & 0x1Fu) != 0u) ? 0x08u : 0x00u;
        } else if (r == 0x3Bu) {
            out[i] = g_bus.icm_b0[0x3B];
            g_bus.icm_b0[0x3B] = 0u;
        } else if (r == 0x3Du) {
            out[i] = ((g_bus.icm_b0[0x35] & 0x20u) != 0u) ? (uint8_t)(cnt >> 8) : (uint8_t)cnt;
        } else if (r == 0x3Eu) {
            out[i] = ((g_bus.icm_b0[0x35] & 0x20u) != 0u) ? (uint8_t)cnt : (uint8_t)(cnt >> 8);
        } else if (r == 0x7Eu) {
            uint8_t m = g_bus.icm_b0[0x7D];
            out[i] = ((g_bus.icm_b0[0x1F] & 0x10u) != 0u && g_bus.icm_b0[0x7C] == 0u)
                         ? g_bus.icm_m1[m] : 0xFFu;
            g_bus.icm_b0[0x7D] = (uint8_t)(m + 1u);
        } else {
            out[i] = g_bus.icm_b0[r];
        }
    }
    return PHON_OK;
}

void phon_hal_adc_enable_pin(uint8_t pin) { (void)pin; }
uint16_t phon_hal_adc_read_adkey_raw(bool fresh)
{
    (void)fresh;
    return g_bus.adkey_raw;
}
uint16_t phon_hal_adc_read_vbat_raw(void) { return g_bus.vbat_raw; }
uint16_t phon_hal_adc_read_vbg_raw(void) { return g_bus.vbg_raw; }
uint16_t phon_hal_adc_read_hpvdd_mv(void) { return g_bus.hpvdd_mv; }

uint32_t phon_hal_uptime_ms(void) { return g_bus.uptime_ms; }
void phon_hal_delay_us(uint32_t us) { (void)us; }
void phon_hal_delay_ms(uint32_t ms) { g_bus.uptime_ms += ms; }
void phon_hal_wdt_arm_hw_reset_8s(void) { g_bus.wdt_armed = true; }
void phon_hal_wdt_kick(void) { g_bus.wdt_kicks++; }
bool phon_hal_pm_is_vbus_present(void) { return g_bus.vbus_present; }

int phon_hal_pm_init_rails_and_charger(uint8_t dcdc_mode, uint16_t max_ma, uint8_t full_v_enum)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    (void)dcdc_mode;
    if (max_ma > bd->charger_safety_max_ma || full_v_enum > bd->charger_safety_full_v_enum) {
        return PHON_ERR_ARG;
    }
    g_bus.charger_max_ma = max_ma;
    return PHON_OK;
}

void phon_hal_pm_reboot_system(void)
{
    g_bus.reboot_cnt++;
    phon_sim_flash_select_bank_like_uboot();
}

void phon_hal_pm_reboot_maskrom_dfu(void)
{
    g_bus.entered_dfu = true;
    g_bus.reboot_cnt++;
}

int phon_hal_p11_stage_wom_watch(uint8_t wom_thr_mg, int detected_int_pin)
{
    if (wom_thr_mg == 0u) {
        return PHON_ERR_ARG;
    }
    g_bus.p11_wom_staged  = true;
    g_bus.p11_wom_thr_mg  = wom_thr_mg;
    g_bus.p11_wom_int_pin = detected_int_pin;
    return PHON_OK;
}

void phon_hal_pm_enter_smart_soff(void) { g_bus.entered_smart_soff = true; }

void phon_hal_pm_enter_hard_poweroff(uint8_t hold_pin, uint8_t imu_pwr_pin)
{
    g_bus.p11_wom_staged    = false;
    g_bus.entered_hard_poff = true;
    phon_hal_gpio_configure(imu_pwr_pin, PHON_GPIO_OUT_LOW);
    phon_hal_gpio_configure(hold_pin, PHON_GPIO_OUT_LOW);
}

bool phon_hal_touch_read_lpctmu_khz(uint8_t ch, uint16_t *out_khz)
{
    if (ch >= SIM_TOUCH_MAX_CH || out_khz == NULL || !g_bus.touch_ready[ch]) {
        return false;
    }
    *out_khz = g_bus.touch_khz[ch];
    return true;
}

void phon_hal_led_set_pwm(uint16_t red_q10k, uint16_t white_q10k)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    if (red_q10k > 10000u)   { red_q10k   = 10000u; }
    if (white_q10k > 10000u) { white_q10k = 10000u; }
    g_bus.led_red_q10k   = red_q10k;
    g_bus.led_white_q10k = white_q10k;
    g_bus.led_red_on     = (red_q10k > 0u);
    g_bus.led_white_on   = (white_q10k > 0u);
    phon_hal_gpio_configure(bd->pin_led_red,
                           g_bus.led_red_on ? PHON_GPIO_OUT_HIGH_2MA4 : PHON_GPIO_HIGHZ);
    phon_hal_gpio_configure(bd->pin_led_white,
                           g_bus.led_white_on ? PHON_GPIO_OUT_HIGH_2MA4 : PHON_GPIO_HIGHZ);
}

void phon_hal_led_set_raw(bool red_on, bool white_on)
{
    phon_hal_led_set_pwm(red_on ? 10000u : 0u, white_on ? 10000u : 0u);
}

void phon_sim_reset_all(void)
{
    memset(&g_bus, 0, sizeof(g_bus));
    g_bus.adkey_raw       = 1023u;
    g_bus.vbat_raw        = 760u;
    g_bus.vbg_raw         = 200u;
    g_bus.hpvdd_mv        = 1200u;
    g_bus.touch_khz[0]    = 1221u;
    g_bus.touch_ready[0]  = true;
    g_bus.icm_whoami      = 0x60u;
    g_bus.icm_int1_pin    = -1;
    g_bus.icm_int2_pin    = -1;
    g_bus.p11_wom_int_pin = -1;
    sim_icm_por_reset();
    phon_sim_flash_reset_with_bank1(1u);
    phon_sim_bt_audio_usb_reset();
}

void phon_sim_advance_ms(uint32_t delta_ms) { g_bus.uptime_ms += delta_ms; }
void phon_sim_set_uptime_ms(uint32_t now_ms) { g_bus.uptime_ms = now_ms; }
bool phon_sim_is_wdt_hw_reset_armed(void) { return g_bus.wdt_armed; }
uint32_t phon_sim_get_wdt_kick_count(void) { return g_bus.wdt_kicks; }
void phon_sim_set_vbus(bool present) { g_bus.vbus_present = present; }
uint32_t phon_sim_get_reboot_count(void) { return g_bus.reboot_cnt; }
bool phon_sim_did_enter_maskrom_dfu(void) { return g_bus.entered_dfu; }
bool phon_sim_did_enter_smart_soff(void) { return g_bus.entered_smart_soff; }
bool phon_sim_did_enter_hard_poweroff(void) { return g_bus.entered_hard_poff; }
uint16_t phon_sim_get_charger_max_ma(void) { return g_bus.charger_max_ma; }
bool phon_sim_is_p11_wom_staged(void) { return g_bus.p11_wom_staged; }
uint8_t phon_sim_get_p11_wom_thr_mg(void) { return g_bus.p11_wom_thr_mg; }
int phon_sim_get_p11_wom_int_pin(void) { return g_bus.p11_wom_int_pin; }

phon_gpio_mode_t phon_sim_gpio_get_mode(uint8_t pin) { return g_bus.gpio_mode[pin]; }
bool phon_sim_gpio_get_level(uint8_t pin) { return phon_hal_gpio_read(pin); }
void phon_sim_gpio_set_ext_input(uint8_t pin, bool high)
{
    g_bus.gpio_ext_driven[pin] = true;
    g_bus.gpio_ext_in[pin]     = high;
}
uint32_t phon_sim_gpio_get_pc07_touch_count(void) { return g_bus.pc07_touch_cnt; }
void phon_sim_adc_set_adkey_raw(uint16_t raw_10bit) { g_bus.adkey_raw = raw_10bit; }

void phon_sim_touch_set_khz(uint8_t ch, uint16_t khz)
{
    if (ch < SIM_TOUCH_MAX_CH) {
        g_bus.touch_khz[ch]   = khz;
        g_bus.touch_ready[ch] = (khz != 0u);
    }
}

void phon_sim_touch_set_ready(uint8_t ch, bool ready)
{
    if (ch < SIM_TOUCH_MAX_CH) {
        g_bus.touch_ready[ch] = ready;
    }
}

void phon_sim_led_get_raw(bool *out_red, bool *out_white)
{
    if (out_red != NULL) {
        *out_red = g_bus.led_red_on;
    }
    if (out_white != NULL) {
        *out_white = g_bus.led_white_on;
    }
}

void phon_sim_led_get_pwm(uint16_t *out_red_q10k, uint16_t *out_white_q10k)
{
    if (out_red_q10k != NULL) {
        *out_red_q10k = g_bus.led_red_q10k;
    }
    if (out_white_q10k != NULL) {
        *out_white_q10k = g_bus.led_white_q10k;
    }
}
void phon_sim_adc_set_vbat_vbg(uint16_t vbat_raw, uint16_t vbg_raw)
{
    g_bus.vbat_raw = vbat_raw;
    g_bus.vbg_raw  = vbg_raw;
}
void phon_sim_adc_set_hpvdd_mv(uint16_t mv) { g_bus.hpvdd_mv = mv; }

void phon_sim_icm_configure_chip(uint8_t whoami, int wired_int1_pin, int wired_int2_pin)
{
    g_bus.icm_whoami   = whoami;
    g_bus.icm_int1_pin = wired_int1_pin;
    g_bus.icm_int2_pin = wired_int2_pin;
    g_bus.icm_b0[0x75] = whoami;
}

static int16_t sim_clamp_i16(float v)
{
    if (v >= 32767.0f) { return 32767; }
    if (v <= -32768.0f) { return -32768; }
    return (int16_t)(v >= 0.0f ? (v + 0.5f) : (v - 0.5f));
}

void phon_sim_icm_push_earcup_sample(float acc_up_g, float acc_fwd_g, float acc_right_g,
                                    float gyro_pitch_dps, float gyro_roll_dps, float gyro_yaw_dps,
                                    bool include_gyro)
{
    if (g_bus.fifo_count >= SIM_FIFO_CAP_PKTS) {
        return;
    }
    uint16_t slot = (uint16_t)((g_bus.fifo_head + g_bus.fifo_count) % SIM_FIFO_CAP_PKTS);
    uint8_t *p = g_bus.fifo[slot];
    memset(p, 0, 16u);
    p[0] = (uint8_t)(0x40u | (include_gyro ? 0x20u : 0x00u));
    int16_t raw[6] = {
        sim_clamp_i16(-acc_up_g * 2048.0f),
        sim_clamp_i16(-acc_fwd_g * 2048.0f),
        sim_clamp_i16(-acc_right_g * 2048.0f),
        sim_clamp_i16(-gyro_yaw_dps * (32768.0f / 2000.0f)),
        sim_clamp_i16(-gyro_roll_dps * (32768.0f / 2000.0f)),
        sim_clamp_i16(-gyro_pitch_dps * (32768.0f / 2000.0f))
    };
    for (unsigned k = 0u; k < 6u; k++) {
        uint16_t u = (uint16_t)raw[k];
        p[1u + k * 2u] = (uint8_t)(u & 0xFFu);
        p[2u + k * 2u] = (uint8_t)(u >> 8);
    }
    g_bus.fifo_count++;
}

void phon_sim_icm_trigger_wom(uint8_t int_status2_bits) { g_bus.icm_b0[0x3B] = (uint8_t)(int_status2_bits & 0x07u); }
uint8_t phon_sim_icm_peek_reg(uint8_t reg) { return g_bus.icm_b0[reg]; }
uint8_t phon_sim_icm_peek_mreg1(uint8_t maddr) { return g_bus.icm_m1[maddr]; }
bool phon_sim_icm_is_vdd_powered(void) { return g_bus.icm_vdd_on; }

int phon_hal_os_spawn_task(const char *name, phon_hal_task_fn_t fn, void *priv,
                           const phon_hal_task_cfg_t *cfg)
{
    (void)name;
    (void)fn;
    (void)priv;
    (void)cfg;
    return PHON_OK;
}

void phon_hal_os_sleep_ms(uint32_t ms)
{
    phon_hal_delay_ms(ms);
}

void phon_hal_os_yield(void) {}
uint32_t phon_hal_os_core_id(void) { return 0u; }

static uint32_t g_sim_clk_mhz = 192u;
int phon_hal_pm_set_sys_clk_mhz(uint32_t mhz)
{
    if (mhz < 24u || mhz > 240u) { return PHON_ERR_ARG; }
    g_sim_clk_mhz = mhz;
    return PHON_OK;
}
uint32_t phon_hal_pm_get_sys_clk_mhz(void) { return g_sim_clk_mhz; }
uint32_t phon_hal_mem_free_bytes(void) { return 340u * 1024u; }
