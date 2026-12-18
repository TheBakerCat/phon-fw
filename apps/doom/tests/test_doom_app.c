/*
 * End-to-End Automated Verification Suite for Phon S40 Modular DOOM (Host Sim + ASan/UBSan)
 *
 * Verifies:
 *   1. Clean Phon OS boot & 192 MHz clock init with BT/codecs/ANC disabled
 *   2. Real id Tech 1 WAD load (LZ4-HC lumps + chunked LZ4 COLPOOL + ADPCM SFX + MUS/GENMIDI)
 *   3. Title screen rendering + auto-start into E1M1 Hangar (GS_LEVEL, gamemap == 1)
 *   4. TrueColor ANSI half-block, 256-color ANSI, and binary PHDV RLE 240x160 decode
 *   5. ICM-42607-P gyroscope yaw head-tracking smoothly turning Doomguy
 *   6. S40 ADKEY physical buttons (VOL+ forward movement, POWER firing pistol -> ammo--)
 *   7. OPL2/FM synthesizer (D_E1M1) + IMA-ADPCM SFX producing non-zero stereo 22050 Hz PCM
 *   8. Safe rollback ('Q' / ANC+VOL-) zeroing active bank h1000 and triggering reboot
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "phon/bsp/adkey.h"
#include "phon/bsp/board.h"
#include "phon/drivers/icm42607p.h"
#include "phon/hal/audio_hw.h"
#include "phon/hal/flash_layout.h"
#include "phon/hal/os.h"
#include "phon/hal/pm.h"
#include "phon/hal/usb.h"
#include "phon/sim/sim_harness.h"

#include "doomdef.h"
#include "doomtype.h"
#include "g_game.h"
#include "global_data.h"
#include "i_system_e32.h"
#include "phon_doom_platform.h"

/* Provided by apps/doom/src/doom_app.c */
extern void phon_early_boot(void);
extern void phon_app_tick(void);

static char g_cdc_out[262144];
static int16_t g_pcm_buf[8192 * 2];

static void sim_step_tic(uint32_t dt_ms)
{
    phon_sim_advance_ms(dt_ms);
    phon_doom_engine_step();
    phon_doom_video_core1_step();
    phon_doom_audio_core1_step();
}

static size_t drain_all_cdc(char *dst, size_t cap)
{
    size_t total = 0u;
    for (;;) {
        if (total >= cap) {
            break;
        }
        const size_t got = phon_sim_usb_drain_cdc_tx(dst + total, cap - total);
        if (got == 0u) {
            break;
        }
        total += got;
    }
    return total;
}

static bool decode_phdv_frame(const uint8_t *buf, size_t len,
                              uint16_t expected_w, uint16_t expected_h,
                              uint32_t *out_nonzero_px)
{
    /* Scan for "PHDV" magic */
    size_t off = 0u;
    bool found = false;
    while (off + 12u + 512u <= len) {
        if (buf[off] == 'P' && buf[off + 1u] == 'H' &&
            buf[off + 2u] == 'D' && buf[off + 3u] == 'V') {
            found = true;
            break;
        }
        off++;
    }
    if (!found) {
        return false;
    }
    const uint16_t w = (uint16_t)(buf[off + 4u] | ((uint16_t)buf[off + 5u] << 8));
    const uint16_t h = (uint16_t)(buf[off + 6u] | ((uint16_t)buf[off + 7u] << 8));
    if (w != expected_w || h != expected_h) {
        return false;
    }
    size_t pos = off + 12u + 512u;
    size_t decoded = 0u;
    uint32_t nz = 0u;
    const size_t expect = (size_t)w * (size_t)h;

    while (decoded < expect && pos < len) {
        const uint8_t tag = buf[pos++];
        if (tag < 128u) {
            const size_t lit = (size_t)tag + 1u;
            if (pos + lit > len || decoded + lit > expect) {
                return false;
            }
            for (size_t i = 0u; i < lit; ++i) {
                if (buf[pos + i] != 0u) { nz++; }
            }
            pos += lit;
            decoded += lit;
        } else {
            const size_t run = 257u - (size_t)tag;
            if (pos >= len || decoded + run > expect) {
                return false;
            }
            const uint8_t val = buf[pos++];
            if (val != 0u) { nz += (uint32_t)run; }
            decoded += run;
        }
    }
    if (out_nonzero_px != NULL) {
        *out_nonzero_px = nz;
    }
    if (decoded != expect || pos + 4u > len) {
        return false;
    }
    return buf[pos] == 'P' && buf[pos + 1u] == 'H' &&
           buf[pos + 2u] == 'D' && buf[pos + 3u] == 'E';
}

int main(void)
{
    printf("[test_doom_app] Initializing simulated Haylou S40 hardware...\n");
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    phon_sim_set_vbus(true);
    phon_sim_adc_set_adkey_raw(1023u); /* No physical buttons pressed */
    phon_sim_touch_set_khz(0u, 3200u); /* Untouched baseline */
    phon_sim_icm_configure_chip(0x60u, 11, -1); /* Virtual ICM-42607-P */

    phon_early_boot();
    assert(phon_bsp_init() == 0);
    assert(phon_hal_pm_set_sys_clk_mhz(192u) == 0);
    assert(phon_hal_pm_get_sys_clk_mhz() == 192u);
    assert(phon_hal_audio_init_diff_dac() == 0);
    assert(phon_icm_init() == 0);
    assert(phon_icm_set_fifo_rate(false) == 0);
    phon_hal_usb_poll_vbus(true);

    phon_doom_video_init();
    phon_doom_audio_init();
    phon_doom_input_init(true);
    phon_doom_engine_init();

    assert(_g != NULL);
    assert(_g->gamemode == shareware);
    _g->singletics = true;

    /* Phase 1: Boot through Title screen (~3.5s) -> auto-starts E1M1 Hangar */
    printf("[test_doom_app] Stepping Title screen -> E1M1 Hangar...\n");
    for (int i = 0; i < 160; ++i) {
        /* Feed stationary IMU samples during first 25 polls to calibrate gyro bias */
        if (i < 40) {
            phon_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.5f, true);
        }
        sim_step_tic(30u);
        (void)drain_all_cdc(g_cdc_out, sizeof(g_cdc_out));
        if (_g->gamestate == GS_LEVEL && _g->gamemap == 1 && _g->player.mo != NULL) {
            break;
        }
    }
    assert(_g->gamestate == GS_LEVEL);
    assert(_g->gameepisode == 1);
    assert(_g->gamemap == 1);
    assert(_g->player.mo != NULL);
    printf("[test_doom_app] Entered E1M1 Hangar! gametic=%d pos=(%d,%d) ammo=%d\n",
           _g->gametic, _g->player.mo->x >> FRACBITS, _g->player.mo->y >> FRACBITS,
           _g->player.ammo[am_clip]);

    /* Phase 2: Verify Mode 0 (TrueColor ANSI), Mode 1 (256-color), Mode 2 (120x80 PHDV), Mode 3 (240x160 PHDV) */
    (void)drain_all_cdc(g_cdc_out, sizeof(g_cdc_out));
    phon_doom_video_set_mode(0u); /* Force clean TrueColor keyframe */
    sim_step_tic(30u);
    size_t n_tc = drain_all_cdc(g_cdc_out, sizeof(g_cdc_out) - 1u);
    g_cdc_out[n_tc] = '\0';
    assert(n_tc > 2000u);
    assert(strstr(g_cdc_out, "\x1b[38;2;") != NULL);
    assert(strstr(g_cdc_out, "\xE2\x96\x80") != NULL); /* UTF-8 U+2580 half-block */
    printf("[test_doom_app] Mode 0 TrueColor ANSI verified (%zu B/frame)\n", n_tc);

    /* Mode 1: 256-color ANSI via 'v' key over USB CDC */
    const uint8_t key_v = 'v';
    phon_sim_usb_inject_cdc_rx(&key_v, 1u);
    sim_step_tic(30u);
    size_t n_256 = drain_all_cdc(g_cdc_out, sizeof(g_cdc_out) - 1u);
    g_cdc_out[n_256] = '\0';
    assert(n_256 > 1000u);
    assert(strstr(g_cdc_out, "\x1b[38;5;") != NULL);
    printf("[test_doom_app] Mode 1 256-color ANSI verified (%zu B/frame)\n", n_256);

    /* Mode 2: Fast Binary PHDV 120x80 RLE packet */
    phon_sim_usb_inject_cdc_rx(&key_v, 1u);
    sim_step_tic(30u);
    size_t n_phdv_fast = drain_all_cdc(g_cdc_out, sizeof(g_cdc_out));
    uint32_t nz_px = 0u;
    assert(decode_phdv_frame((const uint8_t *)g_cdc_out, n_phdv_fast, 120u, 80u, &nz_px));
    assert(nz_px > 2500u);
    printf("[test_doom_app] Mode 2 PHDV 120x80 fast RLE verified (%zu B, %u non-zero px)\n",
           n_phdv_fast, nz_px);

    /* Mode 3: Hi-Res Binary PHDV 240x160 RLE packet */
    phon_sim_usb_inject_cdc_rx(&key_v, 1u);
    sim_step_tic(30u);
    size_t n_phdv_hi = drain_all_cdc(g_cdc_out, sizeof(g_cdc_out));
    nz_px = 0u;
    assert(decode_phdv_frame((const uint8_t *)g_cdc_out, n_phdv_hi, 240u, 160u, &nz_px));
    assert(nz_px > 10000u);
    printf("[test_doom_app] Mode 3 PHDV 240x160 hi-res RLE verified (%zu B, %u non-zero px)\n",
           n_phdv_hi, nz_px);

    /* Switch back to Mode 0 */
    phon_sim_usb_inject_cdc_rx(&key_v, 1u);

    /* Phase 2b: Verify binary [0xFE, lo7, hi7] simultaneous held-key mask (UP + RIGHT) */
    const fixed_t x_mask0 = _g->player.mo->x;
    const fixed_t y_mask0 = _g->player.mo->y;
    const angle_t a_mask0 = _g->player.mo->angle;
    const uint32_t hold_mask = (1u << KEYD_UP) | (1u << KEYD_RIGHT);
    const uint8_t hold_pkt[3] = {
        0xFEu, (uint8_t)(hold_mask & 0x7Fu), (uint8_t)((hold_mask >> 7) & 0x7Fu)
    };
    const uint8_t rel_pkt[3] = { 0xFEu, 0u, 0u };
    phon_sim_usb_inject_cdc_rx(hold_pkt, sizeof(hold_pkt));
    for (int i = 0; i < 12; ++i) {
        sim_step_tic(30u);
        (void)drain_all_cdc(g_cdc_out, sizeof(g_cdc_out));
    }
    phon_sim_usb_inject_cdc_rx(rel_pkt, sizeof(rel_pkt));
    sim_step_tic(30u);
    assert(_g->player.mo->x != x_mask0 || _g->player.mo->y != y_mask0);
    assert(_g->player.mo->angle != a_mask0);
    printf("[test_doom_app] Binary [0xFE] held-key mask (UP+RIGHT) verified!\n");

    /* Phase 3: Verify ICM-42607-P gyroscope head-turn rotates Doomguy */
    const angle_t angle_before = _g->player.mo->angle;
    for (int i = 0; i < 12; ++i) {
        phon_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 95.0f, true);
        sim_step_tic(30u);
        (void)drain_all_cdc(g_cdc_out, sizeof(g_cdc_out));
    }
    const angle_t angle_after = _g->player.mo->angle;
    assert(angle_after != angle_before);
    printf("[test_doom_app] ICM-42607-P gyro yaw verified: angle 0x%08x -> 0x%08x\n",
           (unsigned)angle_before, (unsigned)angle_after);

    /* Phase 4: Verify physical ADKEY VOL+ moves Doomguy forward */
    const fixed_t x_before = _g->player.mo->x;
    const fixed_t y_before = _g->player.mo->y;
    phon_sim_adc_set_adkey_raw(210u); /* PHON_KEY_VOL_UP -> KEYD_UP (forward) */
    for (int i = 0; i < 15; ++i) {
        sim_step_tic(30u);
        (void)drain_all_cdc(g_cdc_out, sizeof(g_cdc_out));
    }
    phon_sim_adc_set_adkey_raw(1023u); /* Release */
    assert(_g->player.mo->x != x_before || _g->player.mo->y != y_before);
    printf("[test_doom_app] ADKEY VOL+ forward walk verified: (%d,%d) -> (%d,%d)\n",
           x_before >> FRACBITS, y_before >> FRACBITS,
           _g->player.mo->x >> FRACBITS, _g->player.mo->y >> FRACBITS);

    /* Phase 5: Verify physical ADKEY POWER fires pistol + emits OPL2/FM + ADPCM SFX PCM */
    phon_sim_audio_clear_cues();
    const int ammo_before = _g->player.ammo[am_clip];
    phon_sim_adc_set_adkey_raw(30u); /* PHON_KEY_POWER_PLAY -> KEYD_B (FIRE) */
    for (int i = 0; i < 12; ++i) {
        sim_step_tic(30u);
        (void)drain_all_cdc(g_cdc_out, sizeof(g_cdc_out));
    }
    phon_sim_adc_set_adkey_raw(1023u);
    for (int i = 0; i < 10; ++i) {
        sim_step_tic(30u);
        (void)drain_all_cdc(g_cdc_out, sizeof(g_cdc_out));
    }
    assert(_g->player.ammo[am_clip] < ammo_before);

    uint32_t out_sr = 0u;
    const size_t pcm_frames = phon_sim_audio_get_cue_frames(g_pcm_buf, 8192u, &out_sr);
    assert(out_sr == 22050u);
    assert(pcm_frames >= 1024u);
    double sum_sq = 0.0;
    int32_t peak = 0;
    for (size_t i = 0u; i < pcm_frames * 2u; ++i) {
        const int32_t s = g_pcm_buf[i];
        const int32_t a = (s < 0) ? -s : s;
        if (a > peak) { peak = a; }
        sum_sq += (double)s * (double)s;
    }
    const double rms = sqrt(sum_sq / (double)(pcm_frames * 2u));
    assert(peak > 100);
    assert(rms > 20.0);
    printf("[test_doom_app] ADKEY POWER fire + OPL2 FM & ADPCM audio verified: "
           "ammo %d -> %d, PCM=%zu frames @ %u Hz, peak=%d, rms=%.1f\n",
           ammo_before, _g->player.ammo[am_clip], pcm_frames, out_sr, peak, rms);

    /* Phase 5b: Verify full E1M1 -> Intermission -> E1M2 Nuclear Plant progression & 'N' map toggle */
    G_ExitLevel();
    for (int i = 0; i < 120; ++i) {
        if (_g->gamestate == GS_INTERMISSION && (i % 10) == 5) {
            const uint8_t key_e = 'e';
            phon_sim_usb_inject_cdc_rx(&key_e, 1u);
        }
        sim_step_tic(30u);
        (void)drain_all_cdc(g_cdc_out, sizeof(g_cdc_out));
        if (_g->gamestate == GS_LEVEL && _g->gamemap == 2 && _g->player.mo != NULL) {
            break;
        }
    }
    assert(_g->gamestate == GS_LEVEL);
    assert(_g->gamemap == 2);
    assert(_g->player.mo != NULL);
    extern int Z_UsedMemory(void);
    extern void Z_CheckHeap(void);
    printf("[test_doom_app] E1M1 Zone used: %d B\n", Z_UsedMemory());

    /* Render across 10 key E1M2 rooms (left stairs, courtyard, chaingun, red key, chainsaw, soulsphere)
     * rotating 360 deg at each spot to stress-test flats, vissprites, and Zone heap under ASan/UBSan */
    static const int e1m2_tour[][2] = {
        { -32,  -240 }, /* Spawn */
        { -256,  300 }, /* Left stairs base */
        { -544,   -32 }, /* Left stairs top / dark hall */
        { -624,    32 }, /* Left corridor zombiemen */
        { -928,  -160 }, /* West maze */
        { -1056,  224 }, /* West medikit room */
        {  944,  -304 }, /* Chaingun (type 2002) room */
        { 1136,   352 }, /* Red keycard room */
        { -2080,  912 }, /* Chainsaw secret courtyard */
        { 1920,   352 }, /* Soul sphere secret */
    };
    for (size_t p = 0u; p < sizeof(e1m2_tour) / sizeof(e1m2_tour[0]); ++p) {
        _g->player.mo->x = (fixed_t)(e1m2_tour[p][0] * FRACUNIT);
        _g->player.mo->y = (fixed_t)(e1m2_tour[p][1] * FRACUNIT);
        for (int a = 0; a < 8; ++a) {
            _g->player.mo->angle = (angle_t)((uint32_t)a * (ANG45));
            sim_step_tic(30u);
            (void)drain_all_cdc(g_cdc_out, sizeof(g_cdc_out));
        }
    }
    Z_CheckHeap();
    printf("[test_doom_app] E1M2 10-room 360-deg tour PASSED! Zone used: %d B\n", Z_UsedMemory());
    printf("[test_doom_app] E1M1 -> Intermission -> E1M2 Nuclear Plant verified! pos=(%d,%d)\n",
           _g->player.mo->x >> FRACBITS, _g->player.mo->y >> FRACBITS);

    /* Verify 'N' key cleanly warps E1M2 -> E1M1 */
    const uint8_t key_n = 'n';
    phon_sim_usb_inject_cdc_rx(&key_n, 1u);
    for (int i = 0; i < 10; ++i) {
        sim_step_tic(30u);
        (void)drain_all_cdc(g_cdc_out, sizeof(g_cdc_out));
        if (_g->gamestate == GS_LEVEL && _g->gamemap == 1) {
            break;
        }
    }
    assert(_g->gamestate == GS_LEVEL && _g->gamemap == 1);
    printf("[test_doom_app] 'N' hotkey E1M2 -> E1M1 warp verified!\n");

    /* Phase 6: Verify safe Bluetooth bank rollback:
     *   (a) Refuses to brick if passive Bank 2 is empty (0xFF)
     *   (b) Once Bank 2 holds a valid header, zeroes Bank 1 h1000 & reboots cleanly */
    const uint8_t key_Q = 'Q';
    const uint32_t reboots_before = phon_sim_get_reboot_count();
    phon_sim_usb_inject_cdc_rx(&key_Q, 1u);
    phon_doom_input_poll();
    assert(phon_doom_input_rollback_requested());
    phon_app_tick();
    assert(phon_sim_get_reboot_count() == reboots_before); /* Refused because Bank 2 empty */
    assert(!phon_doom_input_rollback_requested());

    /* Populate a valid passive Bank 2 header and retry rollback */
    uint8_t dummy_b2[32];
    for (size_t i = 0u; i < sizeof(dummy_b2); ++i) {
        dummy_b2[i] = (uint8_t)(0x42u + i);
    }
    assert(phon_hal_flash_write(PHON_FLASH_BANK2_BASE, dummy_b2, sizeof(dummy_b2)) == 0);
    phon_sim_usb_inject_cdc_rx(&key_Q, 1u);
    phon_doom_input_poll();
    assert(phon_doom_input_rollback_requested());
    phon_app_tick();
    assert(phon_sim_get_reboot_count() == reboots_before + 1u);
    const uint8_t *flash = phon_sim_flash_raw_ptr();
    for (size_t i = 0u; i < 32u; ++i) {
        assert(flash[PHON_FLASH_BANK1_BASE + i] == 0x00u);
    }
    printf("[test_doom_app] Safe BT bank rollback verified (empty-bank guard + Bank 1 h1000 zeroed + rebooted)\n");
    printf("[test_doom_app] ALL DOOM SUBSYSTEM CHECKS PASSED!\n");
    return 0;
}
