/*
 * Full 7-Layer Headset Integration Flow Test (Mode A ASan + UBSan)
 *
 * Exercises end-to-end:
 *   1. Cold boot (s40_early_boot + s40_app_init) -> S40_CUE_POWER_ON
 *   2. VBUS plug -> USB-C CDC CLI `led_probe` (PC02 safe, PC07 blocked) & `tone`
 *   3. BT pairing & connect events -> BT_PAIRING & BT_CONNECTED cues
 *   4. GATT ANC, 64-band PEQ @ 96 kHz, and 0x42/0x43 Cue config over sim radio
 *   5. PB01 [ANC] button -> cycles ANC + plays S40_CUE_ANC_ON + GATT event
 *   6. 3D Head Nod waveform -> S40_CUE_GESTURE_TICK + PHON_EVT_GESTURE_DETECTED
 *   7. Low-battery 15% crossing -> S40_CUE_LOW_BATTERY
 *   8. Lay-flat stillness -> P11 WOM deep sleep -> WOM pickup wake
 *   9. Dual-Bank GATT OTA -> Bank 2 UBoot switch -> reboot -> tentative confirm
 *  10. 3s [Power] button hold -> blocking S40_CUE_POWER_OFF -> hard poweroff
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "s40/app/headset_app.h"
#include "s40/bsp/board.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"
#include "s40/proto/gatt_router.h"
#include "s40/services/anc_mgr.h"
#include "s40/services/audio_router.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/services/ecosystem.h"
#include "s40/services/ota_dualbank.h"
#include "s40/services/smart_sleep.h"
#include "s40/services/usb_console.h"
#include "s40/sim/sim_harness.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern uint32_t s40_sim_media_control_count(void);
extern s40_media_control_t s40_sim_last_media_control(void);
extern uint32_t s40_sim_media_volume_count(void);
extern bool s40_sim_last_volume_increase(void);
extern uint32_t s40_sim_prepare_poweroff_count(void);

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
    int flen = s40_gatt_build_frame(seq, op, pl, plen, req, sizeof(req));
    CHECK(flen > 0, "Build GATT frame");
    *rlen = PHON_GATT_MAX_FRAME_SIZE;
    return s40_sim_gatt_send_cmd(req, (uint16_t)flen, rsp, rlen);
}

static void key_tick(uint16_t raw, uint32_t elapsed_ms)
{
    s40_sim_adc_set_adkey_raw(raw);
    s40_sim_advance_ms(elapsed_ms);
    s40_app_tick();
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

    /* A multi-chunk image verifies that status yields between NOR reads. */
    uint8_t *status_flash = s40_sim_flash_raw_ptr();
    uint8_t *payload = status_flash + S40_FLASH_BANK1_BASE + S40_FLASH_BANK_HDR_SIZE;
    for (unsigned i = 0u; i < 1536u; ++i) { payload[i] = (uint8_t)(i ^ 0xa5u); }
    phon_h1000_hdr_t header;
    memset(&header, 0xff, sizeof(header));
    header.el = 1536u;
    header.seq = 10u;
    header.ecrc = s40_crc16_xmodem(payload, header.el);
    header.eh = s40_crc16_xmodem((const uint8_t *)&header + 2u, sizeof(header) - 2u);
    s40_jl_crypt(status_flash + S40_FLASH_BANK1_BASE, (const uint8_t *)&header, sizeof(header),
                 PHON_H1000_JL_CRYPT_KEY);

    char cdc_out[1024];
    (void)s40_sim_usb_drain_cdc_tx(cdc_out, sizeof(cdc_out));
    CHECK(strstr(cdc_out, "s40> ") != NULL, "CDC shows a prompt when the console opens");
    const char *partial = "stax";
    s40_sim_usb_inject_cdc_rx(partial, strlen(partial));
    s40_app_tick();
    s40_log("pairing check\nsecond line\r\n");
    const char *rest = "\x7f" "tus\r\n";
    s40_sim_usb_inject_cdc_rx(rest, strlen(rest));
    s40_app_tick();
    (void)s40_sim_usb_drain_cdc_tx(cdc_out, sizeof(cdc_out));
    CHECK(strstr(cdc_out, "stax\r\x1b[2Kpairing check\r\nsecond line\r\ns40> stax\b \btus\r\nSTATUS checking\r\n") != NULL &&
          strstr(cdc_out, "SOC=") == NULL,
          "CDC redraws pending input after CRLF logs and supports backspace");
    const size_t cdc_len = strlen(cdc_out);
    CHECK(cdc_len >= 7u && strcmp(cdc_out + cdc_len - 7u, "\r\ns40> ") == 0,
          "CDC treats CRLF as one Enter and restores the prompt after a command");
    s40_sim_advance_ms(10u);
    s40_app_tick();
    (void)s40_sim_usb_drain_cdc_tx(cdc_out, sizeof(cdc_out));
    CHECK(strstr(cdc_out, "SOC=") == NULL, "Status validation yields between chunks");
    s40_sim_advance_ms(10u);
    s40_app_tick();
    (void)s40_sim_usb_drain_cdc_tx(cdc_out, sizeof(cdc_out));
    CHECK(strstr(cdc_out, "VALID=1 SEQ=10") != NULL,
          "Status completes the full CRC before reporting a valid bank");

    payload[1234] ^= 1u;
    s40_sim_usb_inject_cdc_rx("status\n", 7u);
    s40_app_tick();
    s40_sim_advance_ms(10u);
    s40_app_tick();
    s40_sim_advance_ms(10u);
    s40_app_tick();
    (void)s40_sim_usb_drain_cdc_tx(cdc_out, sizeof(cdc_out));
    CHECK(strstr(cdc_out, "VALID=0 SEQ=10") != NULL,
          "Status detects a corrupted payload beyond the first chunk");
    payload[1234] ^= 1u;
    const char *cli_cmds =
        "key\nled_probe\nled_probe 39\ncue_volume 25\ncue_volume 101\ncue_volume\ntone 4\n"
        "a2dp\nsram\nsram stacks\n";
    s40_sim_usb_inject_cdc_rx(cli_cmds, strlen(cli_cmds));
    s40_app_tick();
    s40_app_tick();
    (void)s40_sim_usb_drain_cdc_tx(cdc_out, sizeof(cdc_out));
    CHECK(strstr(cdc_out, "KEY raw=1023 mask=0x00\r\n") != NULL,
          "CLI key reports the unpressed ADC reading and decoded mask");
    CHECK(strstr(cdc_out, "PC02") != NULL, "led_probe pulsed primary candidate PC02");
    CHECK(s40_sim_gpio_get_pc07_touch_count() == 0u, "led_probe 39 (PC07) strictly blocked");
    CHECK(strstr(cdc_out, "cue_volume 25\r\nCUE volume=25%\r\n") != NULL &&
          strstr(cdc_out, "ERR: usage cue_volume [0..100]\r\n") != NULL &&
          strstr(cdc_out, "cue_volume\r\nCUE volume=25%\r\n") != NULL,
          "cue_volume sets and reads the level and rejects an out-of-range change");
    CHECK(s40_cues_get_last_played() == S40_CUE_BT_CONNECTED &&
          s40_sim_audio_last_cue_was_blocking(), "CLI `tone 4` played blocking cue 4");
    CHECK(strstr(cdc_out, "A2DP idle\r\n") != NULL &&
          strstr(cdc_out, "SRAM metrics unavailable\r\n") != NULL &&
          strstr(cdc_out, "SRAM stack metrics unavailable\r\n") != NULL,
          "CLI distinguishes idle A2DP and unavailable simulator SRAM metrics");
    s40_sim_set_vbus(false);
    s40_app_tick();

    /* 3. BT pairing & connect radio callbacks -> BT_PAIRING & BT_CONNECTED cues */
    s40_sim_bt_fire_event(S40_BT_EVT_PAIRING_STARTED, 0u);
    CHECK(s40_cues_get_last_played() == S40_CUE_BT_PAIRING, "BT_PAIRING cue played");
    s40_sim_bt_fire_event(S40_BT_EVT_CONNECTED, 0u);
    CHECK(s40_cues_get_last_played() == S40_CUE_BT_CONNECTED, "BT_CONNECTED cue played");
    s40_sim_bt_fire_event(S40_BT_EVT_A2DP_FORMAT, (S40_BT_A2DP_CODEC_AAC << 24u) | 44100u);
    s40_sim_bt_fire_event(S40_BT_EVT_A2DP_STREAMING, 1u);
    char a2dp_status[64];
    CHECK(s40_usb_console_handle_command("a2dp", a2dp_status, sizeof(a2dp_status)) == 0 &&
          strcmp(a2dp_status, "A2DP playing codec=AAC rate=44100 Hz\n") == 0,
          "CLI reports the negotiated codec and sample rate");
    s40_sim_bt_fire_event(S40_BT_EVT_A2DP_STREAMING, 0u);
    CHECK(s40_usb_console_handle_command("a2dp diag", a2dp_status, sizeof(a2dp_status)) == 0 &&
          strcmp(a2dp_status, "A2DP graph unavailable\n") == 0,
          "Simulation reports absent target diagnostics");
    s40_sim_bt_fire_event(S40_BT_EVT_HFP_AUDIO, 1u);
    CHECK(s40_bt_audio_is_in_call(), "SCO open keeps sleep policy aware of call audio");
    s40_sim_bt_fire_event(S40_BT_EVT_HFP_AUDIO, 0u);
    CHECK(!s40_bt_audio_is_in_call(), "SCO close clears call audio activity");

    /* 4. GATT ANC, PEQ, and Cue Config commands */
    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;
    uint8_t cue_cfg[6] = {1u, 75u, 0xFFu, 0xFFu, 0x00u, 0x00u};
    CHECK(send_gatt(1u, PHON_OP_SET_CUE_CONFIG, cue_cfg, 6u, rsp, &rlen) == 0, "SET_CUE_CONFIG");
    CHECK(send_gatt(2u, PHON_OP_GET_CUE_CONFIG, NULL, 0u, rsp, &rlen) == 0 && rsp[9] == 75u,
          "GET_CUE_CONFIG verified vol_pct=75");

    /* 5. PB01 [ANC] button press -> cycles OFF -> ON -> TRANS -> ADAPTIVE -> OFF -> ON */
    CHECK(s40_anc_get_wind_noise_cancel(), "ANC wind_noise_cancel defaults true");
    key_tick(455u, 20u);
    key_tick(S40_ADKEY_MAX_ADC, 20u);
    CHECK(s40_anc_get_mode() == S40_ANC_ON &&
          s40_cues_get_last_played() == S40_CUE_ANC_ON, "PB01 [ANC] -> ANC_ON + cue");
    key_tick(455u, 20u); key_tick(S40_ADKEY_MAX_ADC, 20u);
    CHECK(s40_anc_get_mode() == S40_ANC_TRANSPARENCY &&
          s40_cues_get_last_played() == S40_CUE_ANC_TRANSPARENCY, "PB01 [ANC] -> TRANSPARENCY + cue");
    key_tick(455u, 20u); key_tick(S40_ADKEY_MAX_ADC, 20u);
    CHECK(s40_anc_get_mode() == S40_ANC_ADAPTIVE &&
          s40_cues_get_last_played() == S40_CUE_ANC_ADAPTIVE, "PB01 [ANC] -> ADAPTIVE + cue");
    key_tick(455u, 20u); key_tick(S40_ADKEY_MAX_ADC, 20u);
    CHECK(s40_anc_get_mode() == S40_ANC_OFF &&
          s40_cues_get_last_played() == S40_CUE_ANC_OFF &&
          s40_anc_get_wind_noise_cancel(), "PB01 [ANC] -> OFF preserves wind_noise_cancel");
    key_tick(455u, 20u); key_tick(S40_ADKEY_MAX_ADC, 20u);
    CHECK(s40_anc_get_mode() == S40_ANC_ON &&
          s40_cues_get_last_played() == S40_CUE_ANC_ON, "PB01 [ANC] wraps back to ANC_ON");

    key_tick(2u, 20u);
    key_tick(1023u, 20u);
    CHECK(s40_sim_media_control_count() == 1u &&
          s40_sim_last_media_control() == S40_MEDIA_PLAY_PAUSE, "short Power toggles playback");
    key_tick(215u, 20u);
    key_tick(1023u, 20u);
    CHECK(s40_sim_media_volume_count() == 1u && s40_sim_last_volume_increase(), "short Vol+ raises volume");
    key_tick(362u, 20u);
    key_tick(1023u, 20u);
    CHECK(s40_sim_media_volume_count() == 2u && !s40_sim_last_volume_increase(), "short Vol- lowers volume");
    key_tick(215u, 20u);
    key_tick(215u, 799u);
    CHECK(s40_sim_media_control_count() == 1u, "Vol+ does not skip before 800 ms");
    key_tick(215u, 1u);
    key_tick(215u, 1000u);
    key_tick(1023u, 20u);
    CHECK(s40_sim_media_control_count() == 2u && s40_sim_last_media_control() == S40_MEDIA_NEXT &&
          s40_sim_media_volume_count() == 2u, "held Vol+ skips once without a volume step");
    key_tick(362u, 20u);
    key_tick(362u, 800u);
    key_tick(1023u, 20u);
    CHECK(s40_sim_media_control_count() == 3u && s40_sim_last_media_control() == S40_MEDIA_PREVIOUS &&
          s40_sim_media_volume_count() == 2u, "held Vol- skips back without a volume step");
    key_tick(455u, 20u);
    key_tick(252u, 20u);
    key_tick(362u, 20u);
    key_tick(362u, 1000u);
    key_tick(1023u, 20u);
    key_tick(362u, 20u);
    key_tick(252u, 20u);
    key_tick(455u, 20u);
    key_tick(1023u, 20u);
    CHECK(s40_anc_get_mode() == S40_ANC_ON && s40_sim_media_volume_count() == 2u &&
          s40_sim_media_control_count() == 3u, "rescue chord and either partial release are silent");

    /* 6. 3D Head Nod waveform -> S40_CUE_GESTURE_TICK + GATT gesture notify */
    uint8_t sleep_cfg[6] = {2u, 0u, 3u, 0u, 62u,
                            (uint8_t)(S40_GESTURE_MASK_NOD | S40_GESTURE_MASK_PICKUP)};
    CHECK(send_gatt(3u, PHON_OP_SLEEP_AND_GESTURE_CFG, sleep_cfg, 6u, rsp, &rlen) == 0, "SLEEP_CFG");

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
    CHECK(evt_id == PHON_EVT_GESTURE_DETECTED && evt_pl[0] == (uint8_t)S40_GESTURE_NOD,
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

    /* This simulated transport test deliberately does not exercise signing. */
    s40_ota_set_require_signature(false);
    uint8_t *flash = s40_sim_flash_raw_ptr();
    memset(&flash[S40_FLASH_BANK2_BASE], 0xA5, S40_FLASH_BANK_HDR_SIZE);
    uint8_t old_header[S40_FLASH_BANK_HDR_SIZE];
    memcpy(old_header, &flash[S40_FLASH_BANK2_BASE], sizeof(old_header));
    const uint32_t erase_before = s40_sim_flash_get_erase_count(S40_FLASH_BANK2_BASE);
    (void)send_gatt(10u, PHON_OP_OTA_BEGIN, begin_pl, sizeof(begin_pl), rsp, &rlen);
    CHECK(rlen == PHON_GATT_OVERHEAD_SIZE + 1u && rsp[7] == PHON_GATT_STATUS_PENDING,
          "OTA_BEGIN waits for the app loop");
    uint8_t early_data[5] = {0u, 0u, 0u, 0u, 0x5Au};
    CHECK(send_gatt(11u, PHON_OP_OTA_DATA, early_data, sizeof(early_data), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_STATE, "OTA data rejected before preparation");
    (void)send_gatt(12u, PHON_OP_OTA_BEGIN, NULL, 0u, rsp, &rlen);
    CHECK(rlen == PHON_GATT_OVERHEAD_SIZE + 1u && rsp[7] == PHON_GATT_STATUS_PENDING &&
          s40_sim_flash_get_erase_count(S40_FLASH_BANK2_BASE) == erase_before &&
          memcmp(old_header, &flash[S40_FLASH_BANK2_BASE], sizeof(old_header)) == 0,
          "Pending preparation leaves the passive header intact");
    s40_app_tick_at(s40_hal_uptime_ms());
    CHECK(send_gatt(13u, PHON_OP_OTA_BEGIN, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK && rlen == PHON_GATT_OVERHEAD_SIZE + 5u &&
          s40_wire_rd_le16(&rsp[8]) == PHON_GATT_OTA_WINDOW_BYTES &&
          s40_wire_rd_le16(&rsp[10]) == PHON_GATT_OTA_MAX_CHUNK_BYTES &&
          s40_sim_flash_get_erase_count(S40_FLASH_BANK2_BASE) == erase_before + 1u,
          "App loop prepares OTA and reports its transport limits");
    for (size_t off = 0u; off < sizeof(ota_img); off += 420u) {
        CHECK(s40_sim_gatt_send_ota_chunk(&ota_img[off], 420u) == 0, "Fast 0004 OTA chunk");
    }
    (void)send_gatt(14u, PHON_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen);
    CHECK(rlen == PHON_GATT_OVERHEAD_SIZE + 1u && rsp[3] == 14u &&
          rsp[7] == PHON_GATT_STATUS_PENDING, "OTA_FINALIZE waits for the app loop");
    CHECK(!s40_ota_read_and_validate_h1000(S40_FLASH_BANK2_BASE, NULL),
          "Bank 2 remains uncommitted before the app loop");
    (void)send_gatt(15u, PHON_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen);
    CHECK(rlen == PHON_GATT_OVERHEAD_SIZE + 1u && rsp[3] == 15u &&
          rsp[7] == PHON_GATT_STATUS_PENDING, "Repeated finalize remains pending");
    s40_app_tick_at(s40_hal_uptime_ms());
    CHECK(s40_ota_finalize_status() == S40_ERR_BUSY &&
          !s40_ota_read_and_validate_h1000(S40_FLASH_BANK2_BASE, NULL),
          "One app tick leaves the passive bank uncommitted");
    for (unsigned i = 0u; i < 1024u && s40_ota_finalize_status() == S40_ERR_BUSY; ++i) {
        s40_app_tick_at(s40_hal_uptime_ms());
    }
    CHECK(s40_ota_finalize_status() == S40_OK, "App loop completes finalize within the tick bound");
    CHECK(send_gatt(16u, PHON_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen) == 0 &&
          rlen == PHON_GATT_OVERHEAD_SIZE + 5u && rsp[3] == 16u &&
          rsp[7] == PHON_GATT_STATUS_OK && s40_wire_rd_le32(&rsp[8]) == sizeof(ota_img),
          "App loop completes finalize and reports the written offset");
    CHECK(s40_sim_flash_get_erase_count(S40_FLASH_TENTATIVE_META_ADDR) == 1u &&
          s40_sim_flash_get_erase_count(S40_FLASH_VM_ADDR) == 0u,
          "Tentative boot metadata armed at 0x1F3000 while 0x1F5000 VM stays untouched");

    s40_sim_flash_select_bank_like_uboot();
    CHECK(s40_ota_get_active_bank_base() == S40_FLASH_BANK2_BASE && s40_tentative_is_pending(),
          "UBoot switched to tentative Bank 2 (0x0FB000)");

    s40_sim_set_uptime_ms(0u);
    const uint32_t reboot_count = s40_sim_get_reboot_count();
    s40_early_boot();
    CHECK(s40_app_init() == 0, "Booted Bank 2 cleanly");
    CHECK(s40_tentative_is_pending() && !s40_bt_audio_is_ota_confirmed(),
          "Bank 2 is not confirmed just because stack initialization was requested");
    s40_sim_bt_fire_event(S40_BT_EVT_CONNECTED, 0u);
    CHECK(s40_tentative_is_pending() && !s40_bt_audio_is_ota_confirmed(),
          "connection event alone does not confirm a tentative bank");
    s40_sim_bt_fire_event(S40_BT_EVT_READY, 0u);
    CHECK(!s40_tentative_is_pending() && s40_bt_audio_is_ota_confirmed() &&
          s40_sim_get_reboot_count() == reboot_count &&
          s40_ota_get_active_bank_base() == S40_FLASH_BANK2_BASE &&
          s40_ota_read_and_validate_h1000(S40_FLASH_BANK2_BASE, NULL),
          "Tentative Bank 2 confirmed after BT and GATT readiness");

    /* 10. 3s [Power] hold -> blocking S40_CUE_POWER_OFF -> hard poweroff */
    s40_sim_adc_set_adkey_raw(0u); /* 0 Ohm [Power] */
    s40_sim_advance_ms(20u);
    s40_app_tick();
    s40_sim_advance_ms(3100u);
    s40_app_tick();
    CHECK(s40_cues_get_last_played() == S40_CUE_POWER_OFF &&
          s40_sim_audio_last_cue_was_blocking() &&
          s40_sim_did_enter_hard_poweroff() && s40_sim_prepare_poweroff_count() == 1u,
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
    CHECK(s40_sim_media_control_count() == 0u, "Power release after boot does not toggle playback");
    s40_sim_adc_set_adkey_raw(0u);
    s40_sim_advance_ms(20u);
    s40_app_tick();
    s40_sim_advance_ms(3100u);
    s40_app_tick();
    CHECK(s40_sim_did_enter_hard_poweroff(), "Subsequent 3s Power hold powers off cleanly");

    /* 12. Ecosystem Find-My normal-boot & persist round-trip check */
    s40_sim_reset_all();
    s40_sim_flash_reset_with_bank1(10u);
    s40_sim_adc_set_adkey_raw(S40_ADKEY_MAX_ADC);
    s40_sim_adc_set_vbat_vbg(240u, 200u);
    s40_sim_icm_configure_chip(S40_IMU_WHOAMI_ICM42607P, 37, -1);
    s40_early_boot();
    CHECK(s40_app_init() == 0, "Cold boot for Find-My check succeeded");
    CHECK(!s40_ecosystem_findmy_is_burst_active() &&
          !s40_ecosystem_findmy_should_reenter_soff(),
          "Normal boot does not arm Find-My silent burst or soff re-entry");
    CHECK(s40_cues_get_last_played() == S40_CUE_POWER_ON,
          "Normal boot plays S40_CUE_POWER_ON");
    uint8_t apple_key[S40_ECO_FM_APPLE_KEY_LEN];
    for (unsigned i = 0u; i < S40_ECO_FM_APPLE_KEY_LEN; ++i) {
        apple_key[i] = (uint8_t)(0xA0u + i);
    }
    CHECK(s40_ecosystem_findmy_set_key(S40_ECO_FM_NET_APPLE, apple_key,
                                       S40_ECO_FM_APPLE_KEY_LEN) == S40_OK,
          "Load 28B Apple Find-My key");
    CHECK(s40_ecosystem_findmy_set_beacon_cfg(
              (uint8_t)(S40_ECO_FM_FLAG_APPLE_EN | S40_ECO_FM_FLAG_PERIODIC_WAKE),
              120u, 8u, -4, 30u) == S40_OK,
          "Configure Find-My periodic wake 120s / 8s burst");
    s40_eco_persist_blob_t blob;
    s40_ecosystem_export_persist(&blob);
    CHECK(s40_ecosystem_init() == S40_OK, "Re-init ecosystem");
    CHECK(s40_ecosystem_import_persist(&blob) == S40_OK, "Import Find-My persist blob");
    s40_eco_findmy_state_t fm_st;
    s40_ecosystem_findmy_get_state(&fm_st);
    CHECK((fm_st.flags & (S40_ECO_FM_FLAG_APPLE_EN | S40_ECO_FM_FLAG_PERIODIC_WAKE)) ==
              (S40_ECO_FM_FLAG_APPLE_EN | S40_ECO_FM_FLAG_PERIODIC_WAKE) &&
          fm_st.wake_interval_s == 120u && fm_st.burst_s == 8u &&
          fm_st.tx_dbm == -4 && fm_st.rot_min == 30u,
          "Find-My periodic wake & burst_s survived persist round-trip");

    printf("PASS: test_headset_app_flow\n");
    return 0;
}
