#ifndef PHON_SIM_HARNESS_H
#define PHON_SIM_HARNESS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "phon/hal/adc.h"
#include "phon/hal/audio_hw.h"
#include "phon/hal/bt_radio.h"
#include "phon/hal/flash.h"
#include "phon/hal/gpio.h"
#include "phon/hal/i2c.h"
#include "phon/hal/led.h"
#include "phon/hal/pm.h"
#include "phon/hal/touch.h"
#include "phon/hal/types.h"
#include "phon/hal/usb.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 1. Global Reset, Deterministic Clock, PM, WDT & P11 Inspection */
void phon_sim_reset_all(void);
void phon_sim_advance_ms(uint32_t delta_ms);
void phon_sim_set_uptime_ms(uint32_t now_ms);

bool phon_sim_is_wdt_hw_reset_armed(void);
uint32_t phon_sim_get_wdt_kick_count(void);

void phon_sim_set_vbus(bool present);
uint32_t phon_sim_get_reboot_count(void);
bool phon_sim_did_enter_maskrom_dfu(void);
bool phon_sim_did_enter_smart_soff(void);
bool phon_sim_did_enter_hard_poweroff(void);
uint16_t phon_sim_get_charger_max_ma(void);

bool phon_sim_is_p11_wom_staged(void);
uint8_t phon_sim_get_p11_wom_thr_mg(void);
int phon_sim_get_p11_wom_int_pin(void);

/* 2. GPIO, SARADC & Virtual ICM-42607-P (0x69 / WHO_AM_I 0x60) I2C Device */
phon_gpio_mode_t phon_sim_gpio_get_mode(uint8_t pin);
bool phon_sim_gpio_get_level(uint8_t pin);
void phon_sim_gpio_set_ext_input(uint8_t pin, bool high);
uint32_t phon_sim_gpio_get_pc07_touch_count(void);

void phon_sim_adc_set_adkey_raw(uint16_t raw_10bit);
void phon_sim_adc_set_vbat_vbg(uint16_t vbat_raw, uint16_t vbg_raw);
void phon_sim_adc_set_hpvdd_mv(uint16_t mv);

void phon_sim_touch_set_khz(uint8_t ch, uint16_t khz);
void phon_sim_touch_set_ready(uint8_t ch, bool ready);
void phon_sim_led_get_raw(bool *out_red, bool *out_white);
void phon_sim_led_get_pwm(uint16_t *out_red_q10k, uint16_t *out_white_q10k);

void phon_sim_icm_configure_chip(uint8_t whoami, int wired_int1_pin, int wired_int2_pin);
void phon_sim_icm_push_earcup_sample(float acc_up_g, float acc_fwd_g, float acc_right_g,
                                    float gyro_pitch_dps, float gyro_roll_dps, float gyro_yaw_dps,
                                    bool include_gyro);
void phon_sim_icm_trigger_wom(uint8_t int_status2_bits);
uint8_t phon_sim_icm_peek_reg(uint8_t reg);
uint8_t phon_sim_icm_peek_mreg1(uint8_t maddr);
bool phon_sim_icm_is_vdd_powered(void);

/* 3. Simulated 2 MB SPI NOR Flash (1->0 Physics + Dual-Bank UBoot Selector) */
void phon_sim_flash_reset_with_bank1(uint16_t initial_seq);
void phon_sim_flash_ignore_next_write(uint32_t addr);
uint8_t *phon_sim_flash_raw_ptr(void);
void phon_sim_flash_set_active_bank(uint32_t bank_base);
uint32_t phon_sim_flash_get_erase_count(uint32_t sector_addr);
void phon_sim_flash_select_bank_like_uboot(void);

/* 4. Differential DAC Cue Ring, Hardware JL_EQ Slots & Hybrid ANC State */
bool phon_sim_audio_is_diff_dac_inited(void);
size_t phon_sim_audio_get_cue_frames(int16_t *out_stereo_lr, size_t max_frames, uint32_t *out_sr_hz);
uint32_t phon_sim_audio_get_cue_write_count(void);
bool phon_sim_audio_last_cue_was_blocking(void);
void phon_sim_audio_clear_cues(void);

size_t phon_sim_eq_get_pushed_count(float *out_preamp_l_db, float *out_preamp_r_db);
void phon_sim_eq_set_unavailable(bool unavailable);
void phon_sim_eq_set_output_rate(uint32_t sample_rate_hz);
int phon_sim_eq_get_slot(size_t idx, float out_l[5], float out_r[5]);
uint8_t phon_sim_anc_get_sdk_mode(uint16_t *out_fade_q14, uint16_t *out_wind_q14, bool *out_adaptive);

/* 5. USB-C Composite (CDC ACM + Custom HID) & Bluetooth / BLE GATT Harness */
bool phon_sim_usb_is_enumerated(void);
void phon_sim_usb_inject_cdc_rx(const void *data, size_t len);
size_t phon_sim_usb_drain_cdc_tx(char *out_buf, size_t max_len);
void phon_sim_usb_inject_hid_rx(const uint8_t *report, size_t len);
size_t phon_sim_usb_get_last_hid_tx(uint8_t *out_buf, size_t max_len);

void phon_sim_bt_fire_event(phon_bt_event_id_t evt, uint32_t arg);
int phon_sim_gatt_send_cmd(const uint8_t *rx, uint16_t rx_len, uint8_t *tx, uint16_t *tx_inout_len);
int phon_sim_gatt_send_ota_chunk(const uint8_t *chunk, uint16_t len);
uint8_t phon_sim_bt_poll_bat_cb(void);
uint8_t phon_sim_bt_get_last_notified_bat_pct(void);
uint8_t phon_sim_bt_get_last_beacon_flags(void);
uint16_t phon_sim_gatt_get_last_telemetry(uint8_t *out_evt_id, uint8_t *out_payload,
                                         uint16_t max_len, uint32_t *out_count);

bool phon_sim_bt_is_ldac_enabled(void);
bool phon_sim_bt_is_lea_cis_enabled(void);
uint32_t phon_sim_bt_classic_disconnect_all_count(void);
uint32_t phon_sim_bt_classic_reconnect_count(void);
bool phon_sim_bt_is_auracast_scanning(void);
uint32_t phon_sim_bt_get_auracast_joined_id(bool *out_encrypted, uint8_t out_code16[16]);

#ifdef __cplusplus
}
#endif

#endif /* PHON_SIM_HARNESS_H */
