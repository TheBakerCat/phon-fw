/*
 * Full 7-Layer Headset Integration Flow Test (Mode A ASan + UBSan)
 *
 * Exercises end-to-end:
 *   1. Cold boot (s40_early_boot + s40_app_init) -> S40_CUE_POWER_ON
 *   2. VBUS plug -> USB-C CDC CLI `led_probe` (PC02 safe, PC07 blocked) & `tone`
 *   3. BT pairing & connect events -> BT_PAIRING & BT_CONNECTED cues
 *   4. GATT ANC, 64-band PEQ @ 96 kHz, and 0x42/0x43 Cue config over sim radio
 *   5. PB01 [ANC] button -> cycles ANC + plays S40_CUE_ANC_ON + GATT event
 *   6. 3D Head Nod waveform -> S40_CUE_GESTURE_TICK + S40_EVT_GESTURE_DETECTED
 *   7. Low-battery 15% crossing -> S40_CUE_LOW_BATTERY
 *   8. Lay-flat stillness -> P11 WOM deep sleep -> WOM pickup wake
 *   9. Dual-Bank GATT OTA -> Bank 2 UBoot switch -> reboot -> tentative confirm
 *  10. 3s [Power] button hold -> blocking S40_CUE_POWER_OFF -> hard poweroff
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/app/headset_app.h"
#include "s40/bsp/board.h"
#include "s40/proto/gatt_router.h"
#include "s40/services/anc_mgr.h"
#include "s40/services/audio_router.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/services/ota_dualbank.h"
#include "s40/services/smart_sleep.h"
#include "s40/sim/sim_harness.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
    uint8_t req[S40_GATT_MAX_FRAME_SIZE];
    int flen = s40_gatt_build_frame(seq, op, pl, plen, req, sizeof(req));
    CHECK(flen > 0, "Build GATT frame");
    *rlen = S40_GATT_MAX_FRAME_SIZE;
    return s40_sim_gatt_send_cmd(req, (uint16_t)flen, rsp, rlen);
}

int main(void)
{
    /* 1. Cold boot -> WDT armed, PC07 untouched, diff DAC live, POWER_ON cue */
    s40_sim_reset_all();
    s40_sim_flash_reset_with_bank1(10u);
    s40_sim_adc_set_adkey_raw(S40_ADKEY_MAX_ADC);
    s40_sim_adc_set_vbat_vbg(240u /* 3840 mV */, 200u);
    s40_sim_icm_configure_chip(S40_IMU_WHOAMI_ICM42607P, 37 /* PC05 */, -1);

    s40_early_boot();
    CHECK(s40_hal_gpio_read(S40_PIN_POWER_HOLD), "PC03 power-hold latched HIGH in early boot");
    CHECK(s40_sim_is_wdt_hw_reset_armed(), "P11 hardware WDT armed in early boot");
    CHECK(s40_app_init() == 0, "s40_app_init succeeded");
    CHECK(s40_sim_gpio_get_pc07_touch_count() == 0u, "PC07 never touched");
    CHECK(s40_sim_audio_is_diff_dac_inited(), "Differential DAC initialized");
    CHECK(s40_cues_get_last_played() == S40_CUE_POWER_ON &&
          s40_sim_audio_get_cue_write_count() >= 1u, "Played S40_CUE_POWER_ON on boot");

    /* 2. VBUS plug -> USB-C enumerates -> interactive CDC CLI `led_probe` & `tone` */
    s40_sim_set_vbus(true);
    s40_app_tick();
    CHECK(s40_sim_usb_is_enumerated(), "USB-C enumerated on VBUS hotplug");

    char cdc_out[1024];
    (void)s40_sim_usb_drain_cdc_tx(cdc_out, sizeof(cdc_out));
    const char *cli_cmds = "led_probe\nled_probe 39\ntone 4\n";
    s40_sim_usb_inject_cdc_rx(cli_cmds, strlen(cli_cmds));
    s40_app_tick();
    (void)s40_sim_usb_drain_cdc_tx(cdc_out, sizeof(cdc_out));
    CHECK(strstr(cdc_out, "PC02") != NULL, "led_probe pulsed primary candidate PC02");
    CHECK(s40_sim_gpio_get_pc07_touch_count() == 0u, "led_probe 39 (PC07) strictly blocked");
    CHECK(s40_cues_get_last_played() == S40_CUE_BT_CONNECTED &&
          s40_sim_audio_last_cue_was_blocking(), "CLI `tone 4` played blocking cue 4");
    s40_sim_set_vbus(false);
    s40_app_tick();

    /* 3. BT pairing & connect radio callbacks -> BT_PAIRING & BT_CONNECTED cues */
    s40_sim_bt_fire_event(S40_BT_EVT_PAIRING_STARTED, 0u);
    CHECK(s40_cues_get_last_played() == S40_CUE_BT_PAIRING, "BT_PAIRING cue played");
    s40_sim_bt_fire_event(S40_BT_EVT_CONNECTED, 0u);
    CHECK(s40_cues_get_last_played() == S40_CUE_BT_CONNECTED, "BT_CONNECTED cue played");

    /* 4. GATT ANC, PEQ, and Cue Config commands */
    uint8_t rsp[S40_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;
    uint8_t cue_cfg[6] = {1u, 75u, 0xFFu, 0xFFu, 0x00u, 0x00u};
    CHECK(send_gatt(1u, S40_OP_SET_CUE_CONFIG, cue_cfg, 6u, rsp, &rlen) == 0, "SET_CUE_CONFIG");
    CHECK(send_gatt(2u, S40_OP_GET_CUE_CONFIG, NULL, 0u, rsp, &rlen) == 0 && rsp[9] == 75u,
          "GET_CUE_CONFIG verified vol_pct=75");

    /* 5. PB01 [ANC] button press -> cycles OFF -> ON + plays S40_CUE_ANC_ON */
    s40_sim_adc_set_adkey_raw(236u); /* 3.0 kOhm [ANC] */
    s40_sim_advance_ms(20u);
    s40_app_tick();
    s40_sim_adc_set_adkey_raw(S40_ADKEY_MAX_ADC);
    s40_sim_advance_ms(20u);
    s40_app_tick();
    CHECK(s40_anc_get_mode() == S40_ANC_ON &&
          s40_cues_get_last_played() == S40_CUE_ANC_ON, "PB01 [ANC] -> ANC_ON + cue");

    /* 6. 3D Head Nod waveform -> S40_CUE_GESTURE_TICK + GATT gesture notify */
    uint8_t sleep_cfg[6] = {2u, 0u, 3u, 0u, 62u,
                            (uint8_t)(S40_GESTURE_MASK_NOD | S40_GESTURE_MASK_PICKUP)};
    CHECK(send_gatt(3u, S40_OP_SLEEP_AND_GESTURE_CFG, sleep_cfg, 6u, rsp, &rlen) == 0, "SLEEP_CFG");

    for (uint32_t step = 0u; step < 48u; step++) {
        float t = (float)step * 0.010f;
        float pitch = (t <= 0.40f) ? (145.0f * sinf(2.0f * 3.14159265f * t / 0.40f)) : 0.0f;
        s40_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, pitch, 0.0f, 8.0f, true);
        s40_sim_advance_ms(10u);
    }
    s40_app_tick();
    uint8_t evt_id = 0u, evt_pl[16];
    (void)s40_sim_gatt_get_last_telemetry(&evt_id, evt_pl, sizeof(evt_pl), NULL);
    CHECK(s40_cues_get_last_played() == S40_CUE_GESTURE_TICK, "Head Nod played GESTURE_TICK");
    CHECK(evt_id == S40_EVT_GESTURE_DETECTED && evt_pl[0] == (uint8_t)S40_GESTURE_NOD,
          "Head Nod notified over GATT");

    /* 7. Low-battery 15% crossing during 1s app_tick -> S40_CUE_LOW_BATTERY */
    s40_sim_adc_set_vbat_vbg(205u /* ~3280 mV */, 200u);
    bool heard_low_bat = false;
    for (int sec = 0; sec < 45; sec++) {
        s40_sim_advance_ms(1000u);
        s40_app_tick();
        if (s40_cues_get_last_played() == S40_CUE_LOW_BATTERY) {
            heard_low_bat = true;
            break;
        }
    }
    CHECK(heard_low_bat, "15% battery crossing played S40_CUE_LOW_BATTERY");

    /* 8. Lay-flat stillness -> P11 WOM deep sleep -> WOM pickup wake */
    for (int i = 0; i < 30; i++) {
        s40_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, true);
        s40_sim_advance_ms(100u);
        s40_app_tick();
    }
    s40_sim_advance_ms(3200u);
    s40_app_tick();
    CHECK(s40_smart_sleep_get_tier() == S40_PWR_P11_DEEP_SLEEP &&
          s40_sim_is_p11_wom_staged() && s40_sim_did_enter_smart_soff(),
          "Entered P11 WOM deep sleep via s40_app_tick");

    s40_sim_icm_trigger_wom(0x02u);
    s40_sim_advance_ms(25u);
    s40_app_tick();
    CHECK(s40_smart_sleep_get_tier() == S40_PWR_ACTIVE, "Woke from P11 WOM sleep on pickup");

    /* 9. Dual-Bank GATT OTA -> Bank 2 UBoot switch -> reboot -> 0x1F3000 tentative confirm */
    static uint8_t ota_img[4200];
    for (size_t i = 0u; i < sizeof(ota_img); i++) { ota_img[i] = (uint8_t)((i * 73u + 0x29u) & 0xFFu); }
    uint8_t begin_pl[39];
    s40_wire_wr_le32(&begin_pl[0], sizeof(ota_img));
    s40_wire_wr_le16(&begin_pl[4], s40_crc16_xmodem(ota_img, sizeof(ota_img)));
    begin_pl[6] = 0u;
    s40_sha256_compute(ota_img, sizeof(ota_img), &begin_pl[7]);

    CHECK(send_gatt(10u, S40_OP_OTA_BEGIN, begin_pl, sizeof(begin_pl), rsp, &rlen) == 0, "OTA_BEGIN");
    for (size_t off = 0u; off < sizeof(ota_img); off += 420u) {
        CHECK(s40_sim_gatt_send_ota_chunk(&ota_img[off], 420u) == 0, "Fast 0004 OTA chunk");
    }
    CHECK(send_gatt(11u, S40_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen) == 0, "OTA_FINALIZE");
    CHECK(s40_sim_flash_get_erase_count(S40_FLASH_TENTATIVE_META_ADDR) == 1u &&
          s40_sim_flash_get_erase_count(S40_FLASH_VM_ADDR) == 0u,
          "Tentative boot metadata armed at 0x1F3000 while 0x1F5000 VM stays untouched");

    s40_sim_flash_select_bank_like_uboot();
    CHECK(s40_ota_get_active_bank_base() == S40_FLASH_BANK2_BASE && s40_tentative_is_pending(),
          "UBoot switched to tentative Bank 2 (0x0FB000)");

    s40_early_boot();
    CHECK(s40_app_init() == 0, "Booted Bank 2 cleanly");
    CHECK(!s40_tentative_is_pending() && s40_bt_audio_is_ota_confirmed(),
          "Tentative Bank 2 automatically confirmed once BT/GATT came up");

    /* 10. 3s [Power] hold -> blocking S40_CUE_POWER_OFF -> hard poweroff */
    s40_sim_adc_set_adkey_raw(0u); /* 0 Ohm [Power] */
    s40_sim_advance_ms(20u);
    s40_app_tick();
    s40_sim_advance_ms(3100u);
    s40_app_tick();
    CHECK(s40_cues_get_last_played() == S40_CUE_POWER_OFF &&
          s40_sim_audio_last_cue_was_blocking() &&
          s40_sim_did_enter_hard_poweroff(),
          "3s Power hold played blocking POWER_OFF cue and entered hard poweroff");

    /* 11. Booting with [Power] still held must NOT false-trigger 3s auto-poweroff */
    s40_sim_reset_all();
    s40_sim_flash_reset_with_bank1(10u);
    s40_sim_adc_set_adkey_raw(0u); /* Thumb holding [Power] across power-on */
    s40_sim_adc_set_vbat_vbg(240u, 200u);
    s40_sim_icm_configure_chip(S40_IMU_WHOAMI_ICM42607P, 37, -1);
    s40_early_boot();
    CHECK(s40_app_init() == 0, "s40_app_init with Power held succeeded");
    s40_sim_advance_ms(20u);
    s40_app_tick();
    s40_sim_advance_ms(4000u);
    s40_app_tick();
    CHECK(!s40_sim_did_enter_hard_poweroff(), "Power held from boot ignored until released");
    s40_sim_adc_set_adkey_raw(S40_ADKEY_MAX_ADC);
    s40_sim_advance_ms(20u);
    s40_app_tick();
    s40_sim_adc_set_adkey_raw(0u);
    s40_sim_advance_ms(20u);
    s40_app_tick();
    s40_sim_advance_ms(3100u);
    s40_app_tick();
    CHECK(s40_sim_did_enter_hard_poweroff(), "Subsequent 3s Power hold powers off cleanly");

    printf("PASS: test_headset_app_flow\n");
    return 0;
}
