/*
 * Unit Test Suite: Wave 2/3 Right-Cup Touch (E2), Bi-Color Red/White LED (F2),
 * GATT 0x20 color_mask Auto-Heal, Mode-Change Preview Blink, Connected Beacon,
 * 0x27 Find-My Locate LEDs, and 0x16 Convolver Upload Cleanup.
 */

#include "phon/board/descriptor.h"
#include "phon/bsp/board.h"
#include "phon/proto/gatt_router.h"
#include "phon/services/anc_mgr.h"
#include "phon/services/led_mgr.h"
#include "phon/services/touch_mgr.h"
#include "phon/sim/sim_harness.h"
#include "phon/util/kv_store.h"
#include "phon/hal/flash.h"
#include "phon/hal/flash_layout.h"
#include "phon/hal/pm.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int g_failures = 0;

#define CHECK_TRUE(cond, label)                                                 \
    do {                                                                        \
        if (!(cond)) {                                                          \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (label)); \
            g_failures++;                                                       \
        }                                                                       \
    } while (0)

static phon_touch_evt_t g_last_evt = PHON_TOUCH_EVT_NONE;
static uint32_t        g_evt_count = 0u;

static void on_touch_evt(phon_touch_evt_t evt)
{
    g_last_evt = evt;
    g_evt_count++;
}

static int send_gatt_cmd(uint8_t seq, uint8_t op, const uint8_t *pl, uint16_t plen,
                         uint8_t *rsp_pl, uint16_t *out_plen, phon_gatt_status_t *out_status)
{
    uint8_t req[PHON_GATT_MAX_FRAME_SIZE];
    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    int flen = phon_gatt_build_frame(seq, op, pl, plen, req, sizeof(req));
    if (flen <= 0) { return -1; }
    uint16_t rlen = sizeof(rsp);
    if (phon_gatt_handle_packet(req, (uint16_t)flen, rsp, &rlen) != 0) {
        return -1;
    }
    phon_gatt_parsed_frame_t parsed;
    if (phon_gatt_parse_frame(rsp, rlen, &parsed) != PHON_GATT_STATUS_OK || parsed.payload_len < 1u) {
        return -1;
    }
    if (out_status != NULL) { *out_status = (phon_gatt_status_t)parsed.payload[0]; }
    uint16_t body_len = (uint16_t)(parsed.payload_len - 1u);
    if (out_plen != NULL) { *out_plen = body_len; }
    if (rsp_pl != NULL && body_len > 0u) {
        memcpy(rsp_pl, &parsed.payload[1], body_len);
    }
    return 0;
}

static void test_led_mgr_strict_off_and_modes(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    phon_sim_reset_all();
    CHECK_TRUE(phon_bsp_init() == 0, "phon_bsp_init succeeds before LED init");
    phon_led_mgr_init();

    bool red = true, white = true;
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(!red && !white, "LEDs strictly OFF at boot");
    CHECK_TRUE(phon_sim_gpio_get_mode(bd->pin_led_red) == PHON_GPIO_HIGHZ,
               "Red LED GPIO strictly High-Z OFF after bsp+led_mgr init");
    CHECK_TRUE(phon_sim_gpio_get_mode(bd->pin_led_white) == PHON_GPIO_HIGHZ,
               "White LED GPIO strictly High-Z OFF after bsp+led_mgr init");

    /* Idle disconnected ticks keep both LEDs OFF */
    for (uint32_t t = 0u; t < 5000u; t += 100u) {
        phon_led_mgr_tick(t);
    }
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(!red && !white, "LEDs strictly OFF during normal idle");
    CHECK_TRUE(phon_sim_gpio_get_mode(bd->pin_led_red) == PHON_GPIO_HIGHZ,
               "Red LED GPIO remains High-Z OFF during normal idle");
    CHECK_TRUE(phon_sim_gpio_get_mode(bd->pin_led_white) == PHON_GPIO_HIGHZ,
               "White LED GPIO remains High-Z OFF during normal idle");

    /* Silent mode suppresses pairing, charging, and find-me */
    const phon_led_cfg_t silent = { PHON_LED_MODE_OFF_SILENT, 100u, PHON_LED_COLOR_BOTH };
    CHECK_TRUE(phon_led_mgr_set_cfg(&silent) == 0, "set silent LED mode");
    phon_led_mgr_set_pairing(true);
    phon_led_mgr_set_charging(true, false, 1000u);
    phon_led_mgr_trigger_find_me(1000u, 2000u);
    for (uint32_t t = 1000u; t < 2000u; t += 50u) {
        phon_led_mgr_tick(t);
        phon_sim_led_get_raw(&red, &white);
        CHECK_TRUE(!red && !white, "silent mode keeps both LEDs OFF");
    }

    /* Standard mode lights up during pairing/find-me, returns strictly OFF when cleared */
    const phon_led_cfg_t std = { PHON_LED_MODE_STANDARD, 100u, PHON_LED_COLOR_BOTH };
    CHECK_TRUE(phon_led_mgr_set_cfg(&std) == 0, "set standard LED mode");
    phon_led_mgr_stop_find_me();
    phon_led_mgr_set_charging(false, false, 3000u);
    bool saw_active = false;
    for (uint32_t t = 3000u; t < 4500u; t += 50u) {
        phon_led_mgr_tick(t);
        phon_sim_led_get_raw(&red, &white);
        if (red || white) saw_active = true;
    }
    CHECK_TRUE(saw_active, "standard mode drives pairing LED");

    phon_led_mgr_set_pairing(false);
    phon_led_mgr_tick(5000u);
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(!red && !white, "LEDs return strictly OFF when pairing ends and disconnected");
}

static int test_kv_read(void *ctx, uint32_t addr, uint8_t *buf, size_t len)
{
    (void)ctx;
    return phon_hal_flash_read(addr, buf, len);
}
static int test_kv_erase(void *ctx, uint32_t addr)
{
    (void)ctx;
    return phon_hal_flash_erase_4k(addr);
}
static int test_kv_write(void *ctx, uint32_t addr, const uint8_t *buf, size_t len)
{
    (void)ctx;
    return phon_hal_flash_write(addr, buf, len);
}

static void test_led_color_mask_auto_heal_and_preview_blink(void)
{
    phon_sim_reset_all();
    phon_gatt_router_reset();
    phon_led_mgr_init();

    /* 1. Direct phon_led_mgr_set_cfg auto-heals color_mask=0 when mode != OFF_SILENT */
    const phon_led_cfg_t zero_mask = { PHON_LED_MODE_STANDARD, 100u, 0x00u };
    CHECK_TRUE(phon_led_mgr_set_cfg(&zero_mask) == 0, "set_cfg with color_mask=0 succeeds");
    phon_led_cfg_t got;
    phon_led_mgr_get_cfg(&got);
    CHECK_TRUE(got.color_mask == PHON_LED_COLOR_BOTH, "set_cfg auto-healed color_mask 0x00 -> 0x03");

    /* 2. Immediate 320 ms confirmation double-blink (120 ON -> 80 OFF -> 120 ON White) */
    bool red = false, white = false;
    phon_led_mgr_tick(1000u);
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(!red && white, "preview pulse 1 ON White at +0 ms");

    phon_led_mgr_tick(1150u);
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(!red && !white, "preview 80 ms gap OFF at +150 ms");

    phon_led_mgr_tick(1250u);
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(!red && white, "preview pulse 2 ON White at +250 ms");

    phon_led_mgr_tick(1330u);
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(!red && !white, "preview finishes cleanly at >= 320 ms");

    /* Red-only fallback for preview blink when WHITE disabled */
    const phon_led_cfg_t red_only = { PHON_LED_MODE_MINIMAL, 100u, PHON_LED_COLOR_RED };
    CHECK_TRUE(phon_led_mgr_set_cfg(&red_only) == 0, "set_cfg Red-only");
    phon_led_mgr_tick(2000u);
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(red && !white, "preview falls back to Red when White disabled");
    phon_led_mgr_tick(2400u);

    /* Boot restore (phon_led_mgr_restore_cfg) must NOT trigger confirmation blink */
    const phon_led_cfg_t boot_cfg = { PHON_LED_MODE_MINIMAL, 100u, 0x00u };
    CHECK_TRUE(phon_led_mgr_restore_cfg(&boot_cfg) == 0, "restore_cfg OK");
    phon_led_mgr_get_cfg(&got);
    CHECK_TRUE(got.color_mask == PHON_LED_COLOR_BOTH, "restore_cfg auto-heals 0x00 -> 0x03");
    phon_led_mgr_tick(3000u);
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(!red && !white, "boot restore_cfg does not flash preview blink");

    /* 3. GATT 0x20 extended SET with color_mask=0 heals on wire & in state */
    uint8_t p20[16] = {
        60u, 0u, 0x08u, 0x07u, 62u, 0x0Fu, /* sleep + gestures */
        0x0Fu, 30u, 80u,                   /* touch */
        (uint8_t)PHON_LED_MODE_STANDARD, 85u, 0x00u, /* LED with stale 0x00 mask */
        0x09u, 0u, 0u, 0u
    };
    uint8_t rsp[32];
    uint16_t rlen = 0u;
    phon_gatt_status_t st = PHON_GATT_STATUS_ERR_STATE;
    CHECK_TRUE(send_gatt_cmd(1u, PHON_OP_SLEEP_AND_GESTURE_CFG, p20, 16u, rsp, &rlen, &st) == 0 &&
               st == PHON_GATT_STATUS_OK && rlen == 16u, "GATT 0x20 SET OK");
    CHECK_TRUE(rsp[11] == PHON_LED_COLOR_BOTH, "GATT 0x20 response healed color_mask to 0x03");

    /* 4. KV boot restore heals legacy saved 0x00 color_mask without blinking */
    phon_sim_reset_all();
    phon_gatt_router_reset();
    phon_led_mgr_init();
    const phon_kv_flash_ops_t kv_ops = { NULL, test_kv_read, test_kv_erase, test_kv_write };
    phon_kv_t kv;
    CHECK_TRUE(phon_kv_mount(&kv, &kv_ops, PHON_FLASH_KV_SECTOR_A_ADDR,
                            PHON_FLASH_KV_SECTOR_B_ADDR) == PHON_KV_OK, "mount KV");
    p20[9]  = (uint8_t)PHON_LED_MODE_MINIMAL;
    p20[11] = 0x00u; /* Stale saved zero color_mask */
    CHECK_TRUE(phon_kv_put(&kv, PHON_KV_KEY_PERIPH_CFG, p20, 16u) == PHON_KV_OK, "seed stale KV");

    phon_proto_restore_saved_configs();
    phon_led_mgr_get_cfg(&got);
    CHECK_TRUE(got.mode == (uint8_t)PHON_LED_MODE_MINIMAL && got.color_mask == PHON_LED_COLOR_BOTH,
               "phon_proto_restore_saved_configs healed saved color_mask 0x00 -> 0x03");
    phon_led_mgr_tick(5000u);
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(!red && !white, "KV boot restore stays dark without preview blink");
}

static void test_led_standard_connected_pulse_vs_minimal_stealth_and_findmy(void)
{
    phon_sim_reset_all();
    phon_gatt_router_reset();
    phon_led_mgr_init();
    phon_led_mgr_set_connected(true);

    bool red = false, white = false;

    /* 1. STANDARD (2) when connected on battery: 180 ms White pulse every 5000 ms */
    const phon_led_cfg_t std = { PHON_LED_MODE_STANDARD, 100u, PHON_LED_COLOR_BOTH };
    CHECK_TRUE(phon_led_mgr_restore_cfg(&std) == 0, "configure STANDARD");
    phon_led_mgr_tick(1000u); /* pat_start_ms = 1000, elapsed = 0 -> ON */
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(!red && white, "STANDARD connected pulse ON White at 0..179 ms");

    phon_led_mgr_tick(1200u); /* elapsed = 200 ms -> OFF */
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(!red && !white, "STANDARD connected pulse OFF at 200 ms");

    phon_led_mgr_tick(5900u); /* elapsed = 4900 ms -> still OFF */
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(!red && !white, "STANDARD connected pulse OFF at 4900 ms");

    phon_led_mgr_tick(6020u); /* elapsed = 5020 ms -> next 5 s cycle ON */
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(!red && white, "STANDARD connected pulse repeats at 5000 ms");

    /* Red fallback when only Red is enabled in color_mask */
    const phon_led_cfg_t std_red = { PHON_LED_MODE_STANDARD, 100u, PHON_LED_COLOR_RED };
    CHECK_TRUE(phon_led_mgr_restore_cfg(&std_red) == 0, "configure STANDARD Red-only");
    phon_led_mgr_tick(6030u);
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(red && !white, "STANDARD connected pulse falls back to Red");

    /* 2. MINIMAL (1) when connected on battery: 100% stealth (0 periodic flashes) */
    const phon_led_cfg_t min_cfg = { PHON_LED_MODE_MINIMAL, 100u, PHON_LED_COLOR_BOTH };
    CHECK_TRUE(phon_led_mgr_restore_cfg(&min_cfg) == 0, "configure MINIMAL");
    for (uint32_t t = 7000u; t <= 17000u; t += 40u) {
        phon_led_mgr_tick(t);
        phon_sim_led_get_raw(&red, &white);
        CHECK_TRUE(!red && !white, "MINIMAL stays 100% stealth while connected on battery");
    }

    /* 3. CHARGING_ONLY (3): OFF on battery (even pairing/connected), active on VBUS */
    const phon_led_cfg_t chg_only = { PHON_LED_MODE_CHARGING_ONLY, 100u, PHON_LED_COLOR_BOTH };
    CHECK_TRUE(phon_led_mgr_restore_cfg(&chg_only) == 0, "configure CHARGING_ONLY");
    phon_led_mgr_set_pairing(true);
    phon_led_mgr_tick(18000u);
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(!red && !white, "CHARGING_ONLY suppresses pairing on battery");
    phon_led_mgr_set_pairing(false);
    phon_led_mgr_set_charging(true, false, 18100u);
    phon_led_mgr_tick(18100u);
    phon_led_mgr_tick(18300u); /* Breath rises seamlessly from 0 -> glowing by +200 ms */
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(red && !white, "CHARGING_ONLY lights Red on VBUS");
    phon_led_mgr_set_charging(false, false, 19000u);
    phon_led_mgr_tick(19000u);

    /* 3b. Smooth hardware PWM breathing & brightness dimming (gamma-2.2 curve, no bottom stall) */
    phon_led_mgr_set_charging(true, false, 20000u);
    phon_led_mgr_tick(20000u);
    phon_led_mgr_tick(20250u);
    uint16_t pwm_r0 = 0u, pwm_w0 = 0u, pwm_rmid = 0u, pwm_wmid = 0u, pwm_rtail = 0u, pwm_rend = 0u, pwm_wend = 0u;
    phon_sim_led_get_pwm(&pwm_r0, &pwm_w0);
    phon_led_mgr_tick(21400u); /* Peak of 2800 ms organic breathing curve */
    phon_sim_led_get_pwm(&pwm_rmid, &pwm_wmid);
    phon_led_mgr_tick(22650u); /* Deep exhale tail: smoothly dips below old 15u stall floor */
    phon_sim_led_get_pwm(&pwm_rtail, &pwm_wend);
    phon_led_mgr_tick(23000u); /* Dark rest phase (2800..3400 ms) */
    phon_sim_led_get_pwm(&pwm_rend, &pwm_wend);
    CHECK_TRUE(pwm_r0 > 0u && pwm_r0 < pwm_rmid && pwm_rmid > 4000u &&
               pwm_rtail < 15u && pwm_rend == 0u &&
               pwm_w0 == 0u && pwm_wmid == 0u && pwm_wend == 0u,
               "CHARGING breathes smoothly via gamma-2.2 PWM without bottom stall (0 -> peak -> <15 -> 0)");
    const phon_led_cfg_t chg_dim = { PHON_LED_MODE_CHARGING_ONLY, 40u, PHON_LED_COLOR_BOTH };
    CHECK_TRUE(phon_led_mgr_restore_cfg(&chg_dim) == 0, "configure 40% brightness");
    phon_led_mgr_tick(21400u);
    uint16_t pwm_rdim = 0u, pwm_wdim = 0u;
    phon_sim_led_get_pwm(&pwm_rdim, &pwm_wdim);
    CHECK_TRUE(pwm_rdim > 0u && pwm_rdim < (pwm_rmid / 2u),
               "brightness_pct=40% perceptually dims hardware PWM duty");
    phon_led_mgr_set_charging(false, false, 24000u);
    phon_led_mgr_tick(24000u);

    /* 3c. Calm single-color LED FX choreography (never overlaps or mixes Red+White) */
    CHECK_TRUE(phon_led_mgr_restore_cfg(&std) == 0, "restore STANDARD for FX test");
    phon_led_mgr_trigger_fx(PHON_LED_FX_POWER_ON);
    phon_led_mgr_tick(25000u);
    phon_led_mgr_tick(25430u); /* Peak of serene 860 ms white sunrise breath */
    uint16_t fx_r = 0u, fx_w = 0u;
    phon_sim_led_get_pwm(&fx_r, &fx_w);
    CHECK_TRUE(phon_led_mgr_get_active_pattern() == PHON_LED_PAT_FX && fx_r == 0u && fx_w > 4000u,
               "PHON_LED_FX_POWER_ON drives clean single-color White PWM breath");
    phon_led_mgr_trigger_fx(PHON_LED_FX_CONNECTED); /* Must NOT interrupt active POWER_ON */
    phon_led_mgr_tick(25500u);
    CHECK_TRUE(phon_led_mgr_get_active_pattern() == PHON_LED_PAT_FX,
               "transient link FX does not interrupt POWER_ON");
    phon_led_mgr_tick(26000u);
    CHECK_TRUE(phon_led_mgr_get_active_pattern() != PHON_LED_PAT_FX,
               "PHON_LED_FX_POWER_ON completes cleanly");

    /* 4. GATT 0x27 Find-My SET_SIREN drives and stops Find-Me LEDs */
    CHECK_TRUE(phon_led_mgr_restore_cfg(&min_cfg) == 0, "restore MINIMAL for Find-My");
    uint8_t siren_on[4]  = { PHON_FINDMY_ACT_SET_SIREN, 1u, 80u, 15u };
    uint8_t siren_off[4] = { PHON_FINDMY_ACT_SET_SIREN, 0u, 80u, 15u };
    uint8_t rsp[24];
    uint16_t rlen = 0u;
    phon_gatt_status_t st = PHON_GATT_STATUS_ERR_STATE;
    CHECK_TRUE(send_gatt_cmd(2u, PHON_OP_FIND_MY_CMD, siren_on, 4u, rsp, &rlen, &st) == 0 &&
               st == PHON_GATT_STATUS_OK, "0x27 SET_SIREN ON");
    phon_led_mgr_tick(phon_hal_uptime_ms() + 20u);
    CHECK_TRUE(phon_led_mgr_get_active_pattern() == PHON_LED_PAT_FIND_ME,
               "0x27 SET_SIREN ON activates Find-Me LED pattern");

    CHECK_TRUE(send_gatt_cmd(3u, PHON_OP_FIND_MY_CMD, siren_off, 4u, rsp, &rlen, &st) == 0 &&
               st == PHON_GATT_STATUS_OK, "0x27 SET_SIREN OFF");
    phon_led_mgr_tick(phon_hal_uptime_ms() + 40u);
    phon_sim_led_get_raw(&red, &white);
    CHECK_TRUE(phon_led_mgr_get_active_pattern() != PHON_LED_PAT_FIND_ME && !red && !white,
               "0x27 SET_SIREN OFF stops Find-Me LEDs");
}

static uint32_t g_mock_conv_clears = 0u;
static uint32_t g_mock_conv_loads  = 0u;
static bool     g_mock_clear_before_load = false;

static void mock_conv_clear(void) { g_mock_conv_clears++; }
static int mock_conv_load_ir(const float *l, const float *r, uint16_t taps, uint8_t ch, uint32_t sr)
{
    (void)l; (void)r; (void)taps; (void)ch; (void)sr;
    if (g_mock_conv_clears > 0u) { g_mock_clear_before_load = true; }
    g_mock_conv_loads++;
    return 0;
}

static void test_convolver_upload_clears_prior_ir(void)
{
    phon_sim_reset_all();
    phon_gatt_router_reset();
    g_mock_conv_clears = 0u;
    g_mock_conv_loads  = 0u;
    g_mock_clear_before_load = false;

    const phon_audio_fx_ops_t ops = {
        .conv_clear   = mock_conv_clear,
        .conv_load_ir = mock_conv_load_ir,
    };
    phon_proto_register_audio_fx_ops(&ops);

    /* Upload 4-tap mono PCM16 IR: begin -> chunk -> commit */
    uint8_t begin_pl[9] = { PHON_CONV_ACT_UPLOAD_BEGIN, 1u, 4u, 0u, 0x80u, 0xBBu, 0x00u, 0x00u, 0u };
    uint8_t rsp[24];
    uint16_t rlen = 0u;
    phon_gatt_status_t st = PHON_GATT_STATUS_ERR_STATE;
    CHECK_TRUE(send_gatt_cmd(10u, PHON_OP_CONVOLVER_CMD, begin_pl, 9u, rsp, &rlen, &st) == 0 &&
               st == PHON_GATT_STATUS_OK, "0x16 UPLOAD_BEGIN OK");
    CHECK_TRUE(g_mock_conv_clears >= 1u, "UPLOAD_BEGIN cleared existing convolver before staging");

    uint8_t chunk_pl[5 + 8] = {
        PHON_CONV_ACT_UPLOAD_CHUNK, 0u, 0u, 8u, 0u,
        0x00u, 0x40u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u
    };
    CHECK_TRUE(send_gatt_cmd(11u, PHON_OP_CONVOLVER_CMD, chunk_pl, sizeof(chunk_pl), rsp, &rlen, &st) == 0 &&
               st == PHON_GATT_STATUS_OK, "0x16 UPLOAD_CHUNK OK");

    /* Compute XMODEM CRC16 over the 8 PCM bytes */
    uint16_t crc = 0u;
    for (size_t i = 5u; i < sizeof(chunk_pl); i++) {
        crc ^= (uint16_t)((uint16_t)chunk_pl[i] << 8u);
        for (uint8_t b = 0u; b < 8u; b++) {
            crc = ((crc & 0x8000u) != 0u) ? (uint16_t)((crc << 1u) ^ 0x1021u) : (uint16_t)(crc << 1u);
        }
    }
    uint8_t commit_pl[3] = { PHON_CONV_ACT_UPLOAD_COMMIT, (uint8_t)(crc & 0xFFu), (uint8_t)(crc >> 8u) };
    CHECK_TRUE(send_gatt_cmd(12u, PHON_OP_CONVOLVER_CMD, commit_pl, 3u, rsp, &rlen, &st) == 0 &&
               st == PHON_GATT_STATUS_OK, "0x16 UPLOAD_COMMIT OK");
    CHECK_TRUE(g_mock_clear_before_load && g_mock_conv_loads == 1u,
               "UPLOAD_COMMIT cleared old IR before loading new IR");

    phon_proto_register_audio_fx_ops(NULL);
}

static void test_touch_palm_to_transparency(void)
{
    phon_sim_reset_all();
    CHECK_TRUE(phon_anc_mgr_init() == 0, "anc init");
    CHECK_TRUE(phon_anc_set_mode(PHON_ANC_ON, PHON_ANC_DEPTH_DEEP, false) == 0, "start in ANC_ON");

    g_last_evt  = PHON_TOUCH_EVT_NONE;
    g_evt_count = 0u;
    phon_touch_mgr_init(on_touch_evt);

    /* Seed idle baseline at HW-1 confirmed PB00 frequency: 1221 kHz */
    uint32_t t = 100u;
    for (int i = 0; i < 6; i++, t += 20u) {
        phon_sim_touch_set_khz(PHON_TOUCH_LPCTMU_CH_RIGHT_CUP, 1221u);
        (void)phon_touch_mgr_tick(t);
    }
    CHECK_TRUE(!phon_touch_mgr_is_palm_active(), "idle not palm active");

    /* Cover right cup with palm: 1221 -> 808 kHz (d = 413 kHz) for >300 ms */
    bool got_palm_start = false;
    for (int i = 0; i < 25; i++, t += 20u) {
        phon_sim_touch_set_khz(PHON_TOUCH_LPCTMU_CH_RIGHT_CUP, 808u);
        if (phon_touch_mgr_tick(t) == PHON_TOUCH_EVT_PALM_START) {
            got_palm_start = true;
        }
    }
    CHECK_TRUE(got_palm_start && phon_touch_mgr_is_palm_active(), "palm hold activates transparency");
    CHECK_TRUE(phon_anc_get_mode() == PHON_ANC_TRANSPARENCY, "ANC switched to Transparency");

    /* Lift palm back to 1221 kHz -> exits palm and restores ANC_ON */
    bool got_palm_end = false;
    for (int i = 0; i < 10; i++, t += 20u) {
        phon_sim_touch_set_khz(PHON_TOUCH_LPCTMU_CH_RIGHT_CUP, 1221u);
        if (phon_touch_mgr_tick(t) == PHON_TOUCH_EVT_PALM_END) {
            got_palm_end = true;
        }
    }
    CHECK_TRUE(got_palm_end && !phon_touch_mgr_is_palm_active(), "palm release ends transparency");
    CHECK_TRUE(phon_anc_get_mode() == PHON_ANC_ON, "previous ANC_ON mode restored");
    CHECK_TRUE(g_evt_count >= 2u && g_last_evt == PHON_TOUCH_EVT_PALM_END, "callback delivered palm events");
}

int main(void)
{
    test_led_mgr_strict_off_and_modes();
    test_led_color_mask_auto_heal_and_preview_blink();
    test_led_standard_connected_pulse_vs_minimal_stealth_and_findmy();
    test_convolver_upload_clears_prior_ir();
    test_touch_palm_to_transparency();

    if (g_failures == 0) {
        printf("[PASS] test_touch_and_led: all E2/F2/0x20/0x27/0x16 checks passed\n");
        return 0;
    }
    fprintf(stderr, "[FAIL] test_touch_and_led: %d failure(s)\n", g_failures);
    return 1;
}
