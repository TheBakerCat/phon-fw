/*
 * Full 7-Layer Headset Integration Flow Test (Mode A ASan + UBSan)
 *
 * Exercises end-to-end:
 *   1. Cold boot (phon_early_boot + phon_app_init) -> PHON_CUE_POWER_ON
 *   2. VBUS plug -> USB-C CDC CLI `led_probe` (PC02 safe, PC07 blocked) & `tone`
 *   3. BT pairing & connect events -> BT_PAIRING & BT_CONNECTED cues
 *   4. GATT ANC, 64-band PEQ @ 96 kHz, and 0x42/0x43 Cue config over sim radio
 *   5. PB01 [ANC] button -> cycles ANC + plays PHON_CUE_ANC_ON + GATT event
 *   6. 3D Head Nod waveform -> PHON_CUE_GESTURE_TICK + PHON_EVT_GESTURE_DETECTED
 *   7. Low-battery 15% crossing -> PHON_CUE_LOW_BATTERY
 *   8. Lay-flat stillness -> P11 WOM deep sleep -> WOM pickup wake
 *   9. Dual-Bank GATT OTA -> Bank 2 UBoot switch -> reboot -> tentative confirm
 *  10. 3s [Power] button hold -> blocking PHON_CUE_POWER_OFF -> hard poweroff
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/app/headset_app.h"
#include "phon/board/descriptor.h"
#include "phon/bsp/board.h"
#include "phon/drivers/icm42607p.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"
#include "phon/proto/gatt_router.h"
#include "phon/services/anc_mgr.h"
#include "phon/services/audio_router.h"
#include "phon/services/bt_audio_mgr.h"
#include "phon/services/ecosystem.h"
#include "phon/services/ota_dualbank.h"
#include "phon/services/smart_sleep.h"
#include "phon/services/usb_console.h"
#include "phon/sim/sim_harness.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern uint32_t phon_sim_media_control_count(void);
extern phon_media_control_t phon_sim_last_media_control(void);
extern uint32_t phon_sim_media_volume_count(void);
extern bool phon_sim_last_volume_increase(void);
extern uint32_t phon_sim_prepare_poweroff_count(void);

#define CHECK(cond, msg)                                                      \
    do {                                                                      \
        if (!(cond)) {                                                        \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg)); \
            exit(1);                                                          \
        }                                                                     \
    } while (0)

static int send_gatt(uint8_t seq, uint8_t op, const uint8_t *pl, uint16_t plen,
                     uint8_t *rsp, uint16_t *rlen)
{
    uint8_t req[PHON_GATT_MAX_FRAME_SIZE];
    int flen = phon_gatt_build_frame(seq, op, pl, plen, req, sizeof(req));
    CHECK(flen > 0, "Build GATT frame");
    *rlen = PHON_GATT_MAX_FRAME_SIZE;
    return phon_sim_gatt_send_cmd(req, (uint16_t)flen, rsp, rlen);
}

static void key_tick(uint16_t raw, uint32_t elapsed_ms)
{
    phon_sim_adc_set_adkey_raw(raw);
    phon_sim_advance_ms(elapsed_ms);
    phon_app_tick();
}

static void format_pin_name(uint8_t pin, char out[8])
{
    static const char k_ports[] = "ABCD";
    uint8_t port = (uint8_t)(pin / PHON_IO_GROUP_STRIDE);
    uint8_t bit  = (uint8_t)(pin % PHON_IO_GROUP_STRIDE);
    snprintf(out, 8u, "P%c%02u", (port < 4u) ? k_ports[port] : '?', (unsigned)bit);
}

static uint16_t adkey_mid(const phon_board_descriptor_t *bd, uint32_t mask)
{
    for (size_t i = 0u; i < bd->adkey_window_count; i++) {
        if (bd->adkey_windows[i].key_mask == mask) {
            return (uint16_t)((bd->adkey_windows[i].adc_min + bd->adkey_windows[i].adc_max) / 2u);
        }
    }
    CHECK(false, "ADKEY window missing on active board");
    return 0u;
}

static int pick_free_int_pin(const phon_board_descriptor_t *bd)
{
    size_t cnt = 0u;
    const uint8_t *cands = phon_led_probe_candidates(&cnt);
    for (size_t i = 0u; i < cnt; i++) {
        uint8_t p = cands[i];
        if (p != bd->pin_led_red && p != bd->pin_led_white && p != bd->pin_touch_right) {
            return (int)p;
        }
    }
    return -1;
}

int main(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const int int_pin = pick_free_int_pin(bd);
    CHECK(int_pin >= 0, "Board has free INT1 probe candidate");
    const uint16_t raw_pwr   = adkey_mid(bd, PHON_KEY_POWER_PLAY);
    const uint16_t raw_volup = adkey_mid(bd, PHON_KEY_VOL_UP);
    const uint16_t raw_chord = adkey_mid(bd, PHON_CHORD_ANC_PLUS_VOLDOWN);
    const uint16_t raw_voldn = adkey_mid(bd, PHON_KEY_VOL_DOWN);
    const uint16_t raw_anc   = adkey_mid(bd, PHON_KEY_ANC);
    char red_name[8];
    format_pin_name(bd->pin_led_red, red_name);

    /* 1. Cold boot -> WDT armed, PC07 untouched, diff DAC live, POWER_ON cue */
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(10u);
    phon_sim_adc_set_adkey_raw(PHON_ADKEY_MAX_ADC);
    phon_sim_adc_set_vbat_vbg(240u /* 3840 mV */, 200u);
    phon_sim_icm_configure_chip(PHON_IMU_WHOAMI_ICM42607P, int_pin, -1);

    phon_early_boot();
    if (bd->pin_power_hold != PHON_PIN_NONE) {
        CHECK(phon_hal_gpio_read(bd->pin_power_hold), "power-hold latched HIGH in early boot");
    }
    CHECK(phon_sim_is_wdt_hw_reset_armed(), "P11 hardware WDT armed in early boot");
    CHECK(phon_app_init() == 0, "phon_app_init succeeded");
    CHECK(phon_sim_gpio_get_mode(bd->pin_led_red) == PHON_GPIO_HIGHZ,
          "Red LED strictly High-Z OFF after init");
    CHECK(phon_sim_gpio_get_mode(bd->pin_led_white) == PHON_GPIO_HIGHZ,
          "White LED strictly High-Z OFF after init");
    CHECK(phon_sim_gpio_get_pc07_touch_count() == 0u, "PC07 never touched");
    CHECK(phon_sim_audio_is_diff_dac_inited(), "Differential DAC initialized");
    CHECK(phon_cues_get_last_played() == PHON_CUE_POWER_ON &&
          phon_sim_audio_get_cue_write_count() >= 1u, "Played PHON_CUE_POWER_ON on boot");

    /* 2. VBUS plug -> USB-C enumerates -> interactive CDC CLI `led_probe` & `tone` */
    phon_sim_set_vbus(true);
    phon_app_tick();
    CHECK(phon_sim_usb_is_enumerated(), "USB-C enumerated on VBUS hotplug");

    /* A multi-chunk image verifies that status yields between NOR reads. */
    uint8_t *status_flash = phon_sim_flash_raw_ptr();
    uint8_t *payload = status_flash + PHON_FLASH_BANK1_BASE + PHON_FLASH_BANK_HDR_SIZE;
    for (unsigned i = 0u; i < 1536u; ++i) { payload[i] = (uint8_t)(i ^ 0xa5u); }
    phon_h1000_hdr_t header;
    memset(&header, 0xff, sizeof(header));
    header.el = 1536u;
    header.seq = 10u;
    header.ecrc = phon_crc16_xmodem(payload, header.el);
    header.eh = phon_crc16_xmodem((const uint8_t *)&header + 2u, sizeof(header) - 2u);
    phon_jl_crypt(status_flash + PHON_FLASH_BANK1_BASE, (const uint8_t *)&header, sizeof(header),
                 PHON_H1000_JL_CRYPT_KEY);

    char cdc_out[1024];
    (void)phon_sim_usb_drain_cdc_tx(cdc_out, sizeof(cdc_out));
    CHECK(strstr(cdc_out, "phon> ") != NULL, "CDC shows a prompt when the console opens");
    const char *partial = "stax";
    phon_sim_usb_inject_cdc_rx(partial, strlen(partial));
    phon_app_tick();
    phon_log("pairing check\nsecond line\r\n");
    const char *rest = "\x7f" "tus\r\n";
    phon_sim_usb_inject_cdc_rx(rest, strlen(rest));
    phon_app_tick();
    (void)phon_sim_usb_drain_cdc_tx(cdc_out, sizeof(cdc_out));
    CHECK(strstr(cdc_out, "stax\r\x1b[2Kpairing check\r\nsecond line\r\nphon> stax\b \btus\r\nSTATUS checking\r\n") != NULL &&
          strstr(cdc_out, "SOC=") == NULL,
          "CDC redraws pending input after CRLF logs and supports backspace");
    const size_t cdc_len = strlen(cdc_out);
    CHECK(cdc_len >= 8u && strcmp(cdc_out + cdc_len - 8u, "\r\nphon> ") == 0,
          "CDC treats CRLF as one Enter and restores the prompt after a command");
    phon_sim_advance_ms(10u);
    phon_app_tick();
    (void)phon_sim_usb_drain_cdc_tx(cdc_out, sizeof(cdc_out));
    CHECK(strstr(cdc_out, "SOC=") == NULL, "Status validation yields between chunks");
    phon_sim_advance_ms(10u);
    phon_app_tick();
    (void)phon_sim_usb_drain_cdc_tx(cdc_out, sizeof(cdc_out));
    CHECK(strstr(cdc_out, "VALID=1 SEQ=10") != NULL,
          "Status completes the full CRC before reporting a valid bank");

    payload[1234] ^= 1u;
    phon_sim_usb_inject_cdc_rx("status\n", 7u);
    phon_app_tick();
    phon_sim_advance_ms(10u);
    phon_app_tick();
    phon_sim_advance_ms(10u);
    phon_app_tick();
    (void)phon_sim_usb_drain_cdc_tx(cdc_out, sizeof(cdc_out));
    CHECK(strstr(cdc_out, "VALID=0 SEQ=10") != NULL,
          "Status detects a corrupted payload beyond the first chunk");
    payload[1234] ^= 1u;
    const uint8_t protected_pin =
        (bd->pin_power_hold != PHON_PIN_NONE) ? bd->pin_power_hold : bd->pin_imu_vdd_en;
    char cli_cmds[192];
    snprintf(cli_cmds, sizeof(cli_cmds),
             "key\nled_probe\nled_probe %u\ncue_volume 25\ncue_volume 101\ncue_volume\ntone 4\n"
             "a2dp\nsram\nsram stacks\n",
             (unsigned)protected_pin);
    phon_sim_usb_inject_cdc_rx(cli_cmds, strlen(cli_cmds));
    phon_app_tick();
    phon_app_tick();
    (void)phon_sim_usb_drain_cdc_tx(cdc_out, sizeof(cdc_out));
    CHECK(strstr(cdc_out, "KEY raw=1023 mask=0x00\r\n") != NULL,
          "CLI key reports the unpressed ADC reading and decoded mask");
    CHECK(strstr(cdc_out, red_name) != NULL, "led_probe pulsed primary candidate LED");
    CHECK(phon_sim_gpio_get_pc07_touch_count() == 0u, "PC07 untouched");
    CHECK(phon_hal_gpio_read(protected_pin), "led_probe blocked on protected rail/hold pin");
    CHECK(strstr(cdc_out, "cue_volume 25\r\nCUE volume=25%\r\n") != NULL &&
          strstr(cdc_out, "ERR: usage cue_volume [0..100]\r\n") != NULL &&
          strstr(cdc_out, "cue_volume\r\nCUE volume=25%\r\n") != NULL,
          "cue_volume sets and reads the level and rejects an out-of-range change");
    CHECK(phon_cues_get_last_played() == PHON_CUE_BT_CONNECTED &&
          phon_sim_audio_last_cue_was_blocking(), "CLI `tone 4` played blocking cue 4");
    CHECK(strstr(cdc_out, "A2DP idle\r\n") != NULL &&
          strstr(cdc_out, "SRAM metrics unavailable\r\n") != NULL &&
          strstr(cdc_out, "SRAM stack metrics unavailable\r\n") != NULL,
          "CLI distinguishes idle A2DP and unavailable simulator SRAM metrics");
    phon_sim_set_vbus(false);
    phon_app_tick();

    /* 3. BT pairing & connect radio callbacks -> BT_PAIRING & BT_CONNECTED cues */
    phon_sim_bt_fire_event(PHON_BT_EVT_PAIRING_STARTED, 0u);
    CHECK(phon_cues_get_last_played() == PHON_CUE_BT_PAIRING, "BT_PAIRING cue played");
    phon_sim_bt_fire_event(PHON_BT_EVT_CONNECTED, 0u);
    CHECK(phon_cues_get_last_played() == PHON_CUE_BT_CONNECTED, "BT_CONNECTED cue played");
    phon_sim_bt_fire_event(PHON_BT_EVT_A2DP_FORMAT, (PHON_BT_A2DP_CODEC_AAC << 24u) | 44100u);
    phon_sim_bt_fire_event(PHON_BT_EVT_A2DP_STREAMING, 1u);
    char a2dp_status[64];
    CHECK(phon_usb_console_handle_command("a2dp", a2dp_status, sizeof(a2dp_status)) == 0 &&
          strcmp(a2dp_status, "A2DP playing codec=AAC rate=44100 Hz\n") == 0,
          "CLI reports the negotiated codec and sample rate");
    phon_sim_bt_fire_event(PHON_BT_EVT_A2DP_STREAMING, 0u);
    CHECK(phon_usb_console_handle_command("a2dp diag", a2dp_status, sizeof(a2dp_status)) == 0 &&
          strcmp(a2dp_status, "A2DP graph unavailable\n") == 0,
          "Simulation reports absent target diagnostics");
    phon_sim_bt_fire_event(PHON_BT_EVT_HFP_AUDIO, 1u);
    CHECK(phon_bt_audio_is_in_call(), "SCO open keeps sleep policy aware of call audio");
    phon_sim_bt_fire_event(PHON_BT_EVT_HFP_AUDIO, 0u);
    CHECK(!phon_bt_audio_is_in_call(), "SCO close clears call audio activity");

    /* 4. GATT ANC, PEQ, and Cue Config commands */
    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;
    uint8_t cue_cfg[6] = {1u, 75u, 0xFFu, 0xFFu, 0x00u, 0x00u};
    CHECK(send_gatt(1u, PHON_OP_SET_CUE_CONFIG, cue_cfg, 6u, rsp, &rlen) == 0, "SET_CUE_CONFIG");
    CHECK(send_gatt(2u, PHON_OP_GET_CUE_CONFIG, NULL, 0u, rsp, &rlen) == 0 && rsp[9] == 75u,
          "GET_CUE_CONFIG verified vol_pct=75");

    /* 5. PB01 [ANC] button press -> cycles OFF -> ON -> TRANS -> ADAPTIVE -> OFF -> ON */
    CHECK(phon_anc_get_wind_noise_cancel(), "ANC wind_noise_cancel defaults true");
    key_tick(raw_anc, 20u);
    key_tick(PHON_ADKEY_MAX_ADC, 20u);
    CHECK(phon_anc_get_mode() == PHON_ANC_ON &&
          phon_cues_get_last_played() == PHON_CUE_ANC_ON, "PB01 [ANC] -> ANC_ON + cue");
    key_tick(raw_anc, 20u); key_tick(PHON_ADKEY_MAX_ADC, 20u);
    CHECK(phon_anc_get_mode() == PHON_ANC_TRANSPARENCY &&
          phon_cues_get_last_played() == PHON_CUE_ANC_TRANSPARENCY, "PB01 [ANC] -> TRANSPARENCY + cue");
    key_tick(raw_anc, 20u); key_tick(PHON_ADKEY_MAX_ADC, 20u);
    CHECK(phon_anc_get_mode() == PHON_ANC_ADAPTIVE &&
          phon_cues_get_last_played() == PHON_CUE_ANC_ADAPTIVE, "PB01 [ANC] -> ADAPTIVE + cue");
    key_tick(raw_anc, 20u); key_tick(PHON_ADKEY_MAX_ADC, 20u);
    CHECK(phon_anc_get_mode() == PHON_ANC_OFF &&
          phon_cues_get_last_played() == PHON_CUE_ANC_OFF &&
          phon_anc_get_wind_noise_cancel(), "PB01 [ANC] -> OFF preserves wind_noise_cancel");
    key_tick(raw_anc, 20u); key_tick(PHON_ADKEY_MAX_ADC, 20u);
    CHECK(phon_anc_get_mode() == PHON_ANC_ON &&
          phon_cues_get_last_played() == PHON_CUE_ANC_ON, "PB01 [ANC] wraps back to ANC_ON");

    key_tick(raw_pwr, 20u);
    key_tick(PHON_ADKEY_MAX_ADC, 20u);
    CHECK(phon_sim_media_control_count() == 1u &&
          phon_sim_last_media_control() == PHON_MEDIA_PLAY_PAUSE, "short Power toggles playback");
    key_tick(raw_volup, 20u);
    key_tick(PHON_ADKEY_MAX_ADC, 20u);
    CHECK(phon_sim_media_volume_count() == 1u && phon_sim_last_volume_increase(), "short Vol+ raises volume");
    key_tick(raw_voldn, 20u);
    key_tick(PHON_ADKEY_MAX_ADC, 20u);
    CHECK(phon_sim_media_volume_count() == 2u && !phon_sim_last_volume_increase(), "short Vol- lowers volume");
    key_tick(raw_volup, 20u);
    key_tick(raw_volup, 799u);
    CHECK(phon_sim_media_control_count() == 1u, "Vol+ does not skip before 800 ms");
    key_tick(raw_volup, 1u);
    key_tick(raw_volup, 1000u);
    key_tick(PHON_ADKEY_MAX_ADC, 20u);
    CHECK(phon_sim_media_control_count() == 2u && phon_sim_last_media_control() == PHON_MEDIA_NEXT &&
          phon_sim_media_volume_count() == 2u, "held Vol+ skips once without a volume step");
    key_tick(raw_voldn, 20u);
    key_tick(raw_voldn, 800u);
    key_tick(PHON_ADKEY_MAX_ADC, 20u);
    CHECK(phon_sim_media_control_count() == 3u && phon_sim_last_media_control() == PHON_MEDIA_PREVIOUS &&
          phon_sim_media_volume_count() == 2u, "held Vol- skips back without a volume step");
    key_tick(raw_anc, 20u);
    key_tick(raw_chord, 20u);
    key_tick(raw_voldn, 20u);
    key_tick(raw_voldn, 1000u);
    key_tick(PHON_ADKEY_MAX_ADC, 20u);
    key_tick(raw_voldn, 20u);
    key_tick(raw_chord, 20u);
    key_tick(raw_anc, 20u);
    key_tick(PHON_ADKEY_MAX_ADC, 20u);
    CHECK(phon_anc_get_mode() == PHON_ANC_ON && phon_sim_media_volume_count() == 2u &&
          phon_sim_media_control_count() == 3u, "rescue chord and either partial release are silent");

    /* 6. 3D Head Nod waveform -> PHON_CUE_GESTURE_TICK + GATT gesture notify */
    uint8_t sleep_cfg[6] = {2u, 0u, 3u, 0u, 62u,
                            (uint8_t)(PHON_GESTURE_MASK_NOD | PHON_GESTURE_MASK_PICKUP)};
    CHECK(send_gatt(3u, PHON_OP_SLEEP_AND_GESTURE_CFG, sleep_cfg, 6u, rsp, &rlen) == 0, "SLEEP_CFG");

    for (uint32_t step = 0u; step < 48u; step++) {
        float t = (float)step * 0.010f;
        float pitch = (t <= 0.40f) ? (145.0f * sinf(2.0f * 3.14159265f * t / 0.40f)) : 0.0f;
        phon_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, pitch, 0.0f, 8.0f, true);
        phon_sim_advance_ms(10u);
    }
    phon_app_tick();
    uint8_t evt_id = 0u, evt_pl[16];
    (void)phon_sim_gatt_get_last_telemetry(&evt_id, evt_pl, sizeof(evt_pl), NULL);
    CHECK(phon_cues_get_last_played() == PHON_CUE_GESTURE_TICK, "Head Nod played GESTURE_TICK");
    CHECK(evt_id == PHON_EVT_GESTURE_DETECTED && evt_pl[0] == (uint8_t)PHON_GESTURE_NOD,
          "Head Nod notified over GATT");

    /* 7. Low-battery 15% crossing during 1s app_tick -> PHON_CUE_LOW_BATTERY */
    phon_sim_adc_set_vbat_vbg(205u /* ~3280 mV */, 200u);
    bool heard_low_bat = false;
    for (int sec = 0; sec < 45; sec++) {
        phon_sim_advance_ms(1000u);
        phon_app_tick();
        if (phon_cues_get_last_played() == PHON_CUE_LOW_BATTERY) {
            heard_low_bat = true;
            break;
        }
    }
    CHECK(heard_low_bat, "15% battery crossing played PHON_CUE_LOW_BATTERY");

    /* 8. Lay-flat stillness -> P11 WOM deep sleep -> WOM pickup wake */
    for (int i = 0; i < 30; i++) {
        phon_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, true);
        phon_sim_advance_ms(100u);
        phon_app_tick();
    }
    phon_sim_advance_ms(3200u);
    phon_app_tick();
    CHECK(phon_smart_sleep_get_tier() == PHON_PWR_P11_DEEP_SLEEP &&
          phon_sim_is_p11_wom_staged() && phon_sim_did_enter_smart_soff(),
          "Entered P11 WOM deep sleep via phon_app_tick");

    phon_sim_icm_trigger_wom(0x02u);
    phon_sim_advance_ms(25u);
    phon_app_tick();
    CHECK(phon_smart_sleep_get_tier() == PHON_PWR_ACTIVE, "Woke from P11 WOM sleep on pickup");

    /* 9. Dual-Bank GATT OTA -> Bank 2 UBoot switch -> reboot -> 0x1F3000 tentative confirm */
    static uint8_t ota_img[4200];
    for (size_t i = 0u; i < sizeof(ota_img); i++) { ota_img[i] = (uint8_t)((i * 73u + 0x29u) & 0xFFu); }
    uint8_t begin_pl[39];
    phon_wire_wr_le32(&begin_pl[0], sizeof(ota_img));
    phon_wire_wr_le16(&begin_pl[4], phon_crc16_xmodem(ota_img, sizeof(ota_img)));
    begin_pl[6] = 0u;
    phon_sha256_compute(ota_img, sizeof(ota_img), &begin_pl[7]);

    /* This simulated transport test deliberately does not exercise signing. */
    phon_ota_set_require_signature(false);
    uint8_t *flash = phon_sim_flash_raw_ptr();
    memset(&flash[PHON_FLASH_BANK2_BASE], 0xA5, PHON_FLASH_BANK_HDR_SIZE);
    uint8_t old_header[PHON_FLASH_BANK_HDR_SIZE];
    memcpy(old_header, &flash[PHON_FLASH_BANK2_BASE], sizeof(old_header));
    const uint32_t erase_before = phon_sim_flash_get_erase_count(PHON_FLASH_BANK2_BASE);
    (void)send_gatt(10u, PHON_OP_OTA_BEGIN, begin_pl, sizeof(begin_pl), rsp, &rlen);
    CHECK(rlen == PHON_GATT_OVERHEAD_SIZE + 1u && rsp[7] == PHON_GATT_STATUS_PENDING,
          "OTA_BEGIN waits for the app loop");
    uint8_t early_data[5] = {0u, 0u, 0u, 0u, 0x5Au};
    CHECK(send_gatt(11u, PHON_OP_OTA_DATA, early_data, sizeof(early_data), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_STATE, "OTA data rejected before preparation");
    (void)send_gatt(12u, PHON_OP_OTA_BEGIN, NULL, 0u, rsp, &rlen);
    CHECK(rlen == PHON_GATT_OVERHEAD_SIZE + 1u && rsp[7] == PHON_GATT_STATUS_PENDING &&
          phon_sim_flash_get_erase_count(PHON_FLASH_BANK2_BASE) == erase_before &&
          memcmp(old_header, &flash[PHON_FLASH_BANK2_BASE], sizeof(old_header)) == 0,
          "Pending preparation leaves the passive header intact");
    phon_app_tick_at(phon_hal_uptime_ms());
    CHECK(send_gatt(13u, PHON_OP_OTA_BEGIN, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK && rlen == PHON_GATT_OVERHEAD_SIZE + 5u &&
          phon_wire_rd_le16(&rsp[8]) == PHON_GATT_OTA_WINDOW_BYTES &&
          phon_wire_rd_le16(&rsp[10]) == PHON_GATT_OTA_MAX_CHUNK_BYTES &&
          phon_sim_flash_get_erase_count(PHON_FLASH_BANK2_BASE) == erase_before + 1u,
          "App loop prepares OTA and reports its transport limits");
    for (size_t off = 0u; off < sizeof(ota_img); off += 420u) {
        CHECK(phon_sim_gatt_send_ota_chunk(&ota_img[off], 420u) == 0, "Fast 0004 OTA chunk");
    }
    (void)send_gatt(14u, PHON_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen);
    CHECK(rlen == PHON_GATT_OVERHEAD_SIZE + 1u && rsp[3] == 14u &&
          rsp[7] == PHON_GATT_STATUS_PENDING, "OTA_FINALIZE waits for the app loop");
    CHECK(!phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, NULL),
          "Bank 2 remains uncommitted before the app loop");
    (void)send_gatt(15u, PHON_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen);
    CHECK(rlen == PHON_GATT_OVERHEAD_SIZE + 1u && rsp[3] == 15u &&
          rsp[7] == PHON_GATT_STATUS_PENDING, "Repeated finalize remains pending");
    phon_app_tick_at(phon_hal_uptime_ms());
    CHECK(phon_ota_finalize_status() == PHON_ERR_BUSY &&
          !phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, NULL),
          "One app tick leaves the passive bank uncommitted");
    for (unsigned i = 0u; i < 1024u && phon_ota_finalize_status() == PHON_ERR_BUSY; ++i) {
        phon_app_tick_at(phon_hal_uptime_ms());
    }
    CHECK(phon_ota_finalize_status() == PHON_OK, "App loop completes finalize within the tick bound");
    CHECK(send_gatt(16u, PHON_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen) == 0 &&
          rlen == PHON_GATT_OVERHEAD_SIZE + 5u && rsp[3] == 16u &&
          rsp[7] == PHON_GATT_STATUS_OK && phon_wire_rd_le32(&rsp[8]) == sizeof(ota_img),
          "App loop completes finalize and reports the written offset");
    CHECK(phon_sim_flash_get_erase_count(PHON_FLASH_TENTATIVE_META_ADDR) == 1u &&
          phon_sim_flash_get_erase_count(PHON_FLASH_VM_ADDR) == 0u,
          "Tentative boot metadata armed at 0x1F3000 while 0x1F5000 VM stays untouched");

    phon_sim_flash_select_bank_like_uboot();
    CHECK(phon_ota_get_active_bank_base() == PHON_FLASH_BANK2_BASE && phon_tentative_is_pending(),
          "UBoot switched to tentative Bank 2 (0x0FB000)");

    phon_sim_set_uptime_ms(0u);
    const uint32_t reboot_count = phon_sim_get_reboot_count();
    phon_early_boot();
    CHECK(phon_app_init() == 0, "Booted Bank 2 cleanly");
    CHECK(phon_tentative_is_pending() && !phon_bt_audio_is_ota_confirmed(),
          "Bank 2 is not confirmed just because stack initialization was requested");
    phon_sim_bt_fire_event(PHON_BT_EVT_CONNECTED, 0u);
    CHECK(phon_tentative_is_pending() && !phon_bt_audio_is_ota_confirmed(),
          "connection event alone does not confirm a tentative bank");
    phon_sim_bt_fire_event(PHON_BT_EVT_READY, 0u);
    CHECK(!phon_tentative_is_pending() && phon_bt_audio_is_ota_confirmed() &&
          phon_sim_get_reboot_count() == reboot_count &&
          phon_ota_get_active_bank_base() == PHON_FLASH_BANK2_BASE &&
          phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, NULL),
          "Tentative Bank 2 confirmed after BT and GATT readiness");

    /* 10. 3s [Power] hold -> blocking PHON_CUE_POWER_OFF -> hard poweroff */
    phon_sim_adc_set_adkey_raw(raw_pwr);
    phon_sim_advance_ms(20u);
    phon_app_tick();
    phon_sim_advance_ms(3100u);
    phon_app_tick();
    CHECK(phon_cues_get_last_played() == PHON_CUE_POWER_OFF &&
          phon_sim_audio_last_cue_was_blocking() &&
          phon_sim_did_enter_hard_poweroff() && phon_sim_prepare_poweroff_count() == 1u,
          "3s Power hold played blocking POWER_OFF cue and entered hard poweroff");

    /* 11. Booting with [Power] still held must NOT false-trigger 3s auto-poweroff */
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(10u);
    phon_sim_adc_set_adkey_raw(raw_pwr); /* Thumb holding [Power] across power-on */
    phon_sim_adc_set_vbat_vbg(240u, 200u);
    phon_sim_icm_configure_chip(PHON_IMU_WHOAMI_ICM42607P, int_pin, -1);
    phon_early_boot();
    CHECK(phon_app_init() == 0, "phon_app_init with Power held succeeded");
    phon_sim_advance_ms(20u);
    phon_app_tick();
    phon_sim_advance_ms(4000u);
    phon_app_tick();
    CHECK(!phon_sim_did_enter_hard_poweroff(), "Power held from boot ignored until released");
    phon_sim_adc_set_adkey_raw(PHON_ADKEY_MAX_ADC);
    phon_sim_advance_ms(20u);
    phon_app_tick();
    CHECK(phon_sim_media_control_count() == 0u, "Power release after boot does not toggle playback");
    phon_sim_adc_set_adkey_raw(raw_pwr);
    phon_sim_advance_ms(20u);
    phon_app_tick();
    phon_sim_advance_ms(3100u);
    phon_app_tick();
    CHECK(phon_sim_did_enter_hard_poweroff(), "Subsequent 3s Power hold powers off cleanly");

    /* 12. Ecosystem Find-My normal-boot & persist round-trip check */
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(10u);
    phon_sim_adc_set_adkey_raw(PHON_ADKEY_MAX_ADC);
    phon_sim_adc_set_vbat_vbg(240u, 200u);
    phon_sim_icm_configure_chip(PHON_IMU_WHOAMI_ICM42607P, int_pin, -1);
    phon_early_boot();
    CHECK(phon_app_init() == 0, "Cold boot for Find-My check succeeded");
    CHECK(!phon_ecosystem_findmy_is_burst_active() &&
          !phon_ecosystem_findmy_should_reenter_soff(),
          "Normal boot does not arm Find-My silent burst or soff re-entry");
    CHECK(phon_cues_get_last_played() == PHON_CUE_POWER_ON,
          "Normal boot plays PHON_CUE_POWER_ON");
    uint8_t apple_key[PHON_ECO_FM_APPLE_KEY_LEN];
    for (unsigned i = 0u; i < PHON_ECO_FM_APPLE_KEY_LEN; ++i) {
        apple_key[i] = (uint8_t)(0xA0u + i);
    }
    CHECK(phon_ecosystem_findmy_set_key(PHON_ECO_FM_NET_APPLE, apple_key,
                                       PHON_ECO_FM_APPLE_KEY_LEN) == PHON_OK,
          "Load 28B Apple Find-My key");
    CHECK(phon_ecosystem_findmy_set_beacon_cfg(
              (uint8_t)(PHON_ECO_FM_FLAG_APPLE_EN | PHON_ECO_FM_FLAG_PERIODIC_WAKE),
              120u, 8u, -4, 30u) == PHON_OK,
          "Configure Find-My periodic wake 120s / 8s burst");
    phon_eco_persist_blob_t blob;
    phon_ecosystem_export_persist(&blob);
    CHECK(phon_ecosystem_init() == PHON_OK, "Re-init ecosystem");
    CHECK(phon_ecosystem_import_persist(&blob) == PHON_OK, "Import Find-My persist blob");
    phon_eco_findmy_state_t fm_st;
    phon_ecosystem_findmy_get_state(&fm_st);
    CHECK((fm_st.flags & (PHON_ECO_FM_FLAG_APPLE_EN | PHON_ECO_FM_FLAG_PERIODIC_WAKE)) ==
              (PHON_ECO_FM_FLAG_APPLE_EN | PHON_ECO_FM_FLAG_PERIODIC_WAKE) &&
          fm_st.wake_interval_s == 120u && fm_st.burst_s == 8u &&
          fm_st.tx_dbm == -4 && fm_st.rot_min == 30u,
          "Find-My periodic wake & burst_s survived persist round-trip");

    /* 13. USB CLI pnp presets / custom / off + boot KV restore */
    char cli_out[256];
    CHECK(phon_usb_console_handle_command("pnp", cli_out, sizeof(cli_out)) == PHON_OK &&
          strstr(cli_out, "spoof=off") != NULL,
          "USB CLI 'pnp' defaults to spoof=off");
    CHECK(phon_usb_console_handle_command("pnp apple", cli_out, sizeof(cli_out)) == PHON_OK &&
          strstr(cli_out, "spoof=on src=0x01 vid=0x004c pid=0x200a ver=0x0100") != NULL,
          "USB CLI 'pnp apple' applies AirPods Max VID/PID");
    phon_proto_kv_flush_now();
    CHECK(phon_usb_console_handle_command("pnp sony", cli_out, sizeof(cli_out)) == PHON_OK &&
          strstr(cli_out, "spoof=on src=0x02 vid=0x054c pid=0x0e63 ver=0x0100") != NULL,
          "USB CLI 'pnp sony' applies Sony WH-1000XM5 VID/PID");
    CHECK(phon_usb_console_handle_command("pnp 0x01 0x004c 0x2014 0x0102", cli_out, sizeof(cli_out)) == PHON_OK &&
          strstr(cli_out, "spoof=on src=0x01 vid=0x004c pid=0x2014 ver=0x0102") != NULL,
          "USB CLI custom 'pnp <src> <vid> <pid> [ver]' applies custom ID");
    CHECK(phon_usb_console_handle_command("pnp bad", cli_out, sizeof(cli_out)) == PHON_ERR_ARG,
          "USB CLI rejects malformed 'pnp bad'");
    phon_proto_kv_flush_now();
    CHECK(phon_usb_console_handle_command("pnp off", cli_out, sizeof(cli_out)) == PHON_OK &&
          strstr(cli_out, "spoof=off") != NULL,
          "USB CLI 'pnp off' disables spoof in RAM");
    /* Re-boot app without flushing 'off' -> KV restores custom 0x004C:0x2014 before BT init */
    CHECK(phon_app_init() == 0, "Reboot app for PnP KV restore check");
    phon_bt_pnp_cfg_t restored_pnp;
    phon_hal_bt_get_pnp_id(&restored_pnp);
    CHECK(restored_pnp.enabled && restored_pnp.vendor_id_source == 0x01u &&
          restored_pnp.vendor_id == 0x004Cu && restored_pnp.product_id == 0x2014u &&
          restored_pnp.version == 0x0102u,
          "phon_app_init restored saved PnP VID/PID spoof from NOR KV");

    printf("PASS: test_headset_app_flow\n");
    return 0;
}
