/*
 * Phon S40 DOOM Input Layer: ICM-42607-P Gyroscope Head-Turn, ADKEY Buttons,
 * Capacitive Right-Earcup Touch Pad, and USB CDC Keyboard Bridge.
 *
 * Pure C11 over phon_hal + phon_bsp + phon_drivers (zero vendor SDK includes).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "phon/board/descriptor.h"
#include "phon/bsp/adkey.h"
#include "phon/drivers/icm42607p.h"
#include "phon/hal/pm.h"
#include "phon/hal/touch.h"
#include "phon/hal/usb.h"

#include "doomdef.h"
#include "doomtype.h"
#include "d_event.h"
#include "d_main.h"
#include "i_system_e32.h"
#include "phon_doom_platform.h"

#define PHON_KEY_SLOTS            16u
#define PHON_KB_HOLD_MS           130u
#define PHON_GYRO_WARMUP_SAMPLES  10u
#define PHON_GYRO_CAL_SAMPLES     20u
#define PHON_GYRO_DEADZONE_DPS    5.0f
#define PHON_GYRO_INVALID_DPS     1500.0f /* ICM-42607-P -32768 startup sentinel */
#define PHON_GYRO_SENSITIVITY     28.0f   /* deg/s -> id Tech 1 angleturn/tic */
#define PHON_GYRO_MAX_TURN        2200
#define PHON_TOUCH_DELTA_KHZ      110u
#define PHON_ROLLBACK_HOLD_MS     2000u

static bool     g_imu_enabled = false;
static bool     g_gyro_user_enabled = true;
static float    g_gyro_bias_dps = 0.0f;
static float    g_gyro_cal_sum = 0.0f;
static uint32_t g_gyro_warmup_cnt = 0u;
static uint32_t g_gyro_cal_cnt = 0u;
static bool     g_gyro_calibrated = false;
static int      g_pending_gyro_turn = 0;

static uint16_t g_touch_baseline_khz = 0u;
static bool     g_touch_active = false;
static uint32_t g_last_touch_ms = 0u;
static uint32_t g_last_imu_ms = 0u;

static uint32_t g_hw_key_mask = 0u;
static uint32_t g_host_key_mask = 0u;
static uint32_t g_host_mask_expire_ms = 0u;
static uint32_t g_kb_expire_ms[PHON_KEY_SLOTS];
static uint32_t g_emitted_key_mask = 0u;

static uint8_t  g_esc_state = 0u;
static uint32_t g_esc_since_ms = 0u;
static uint8_t  g_pkt_state = 0u;
static uint8_t  g_pkt_lo = 0u;
static uint32_t g_chord_since_ms = 0u;
static volatile bool g_rollback_requested = false;
static volatile bool g_dfu_requested = false;
static volatile bool g_quit_requested = false;

static void post_doom_key(int keyd, bool down)
{
    event_t ev;
    ev.type  = down ? ev_keydown : ev_keyup;
    ev.data1 = keyd;
    ev.data2 = 0;
    ev.data3 = 0;
    D_PostEvent(&ev);
}

static void kb_press(int keyd, uint32_t now_ms, uint32_t hold_ms)
{
    if (keyd <= 0 || keyd >= (int)PHON_KEY_SLOTS) {
        return;
    }
    const uint32_t exp = now_ms + hold_ms;
    g_kb_expire_ms[keyd] = (exp == 0u) ? 1u : exp;
}

void phon_doom_input_init(bool imu_ready)
{
    g_imu_enabled = imu_ready;
    g_gyro_user_enabled = true;
    g_gyro_bias_dps = 0.0f;
    g_gyro_cal_sum = 0.0f;
    g_gyro_warmup_cnt = 0u;
    g_gyro_cal_cnt = 0u;
    g_gyro_calibrated = false;
    g_pending_gyro_turn = 0;
    g_touch_baseline_khz = 0u;
    g_touch_active = false;
    g_last_touch_ms = 0u;
    g_last_imu_ms = 0u;
    g_hw_key_mask = 0u;
    g_host_key_mask = 0u;
    g_host_mask_expire_ms = 0u;
    g_emitted_key_mask = 0u;
    g_esc_state = 0u;
    g_esc_since_ms = 0u;
    g_pkt_state = 0u;
    g_pkt_lo = 0u;
    g_chord_since_ms = 0u;
    g_rollback_requested = false;
    g_dfu_requested = false;
    g_quit_requested = false;
    memset(g_kb_expire_ms, 0, sizeof(g_kb_expire_ms));
}

void phon_doom_input_recenter_gyro(void)
{
    g_gyro_cal_sum = 0.0f;
    g_gyro_warmup_cnt = 0u;
    g_gyro_cal_cnt = 0u;
    g_gyro_calibrated = false;
    g_pending_gyro_turn = 0;
}

void phon_doom_input_toggle_gyro(void)
{
    g_gyro_user_enabled = !g_gyro_user_enabled;
    g_pending_gyro_turn = 0;
    if (g_gyro_user_enabled) {
        phon_doom_input_recenter_gyro();
    }
}

bool phon_doom_input_is_gyro_enabled(void)
{
    return g_imu_enabled && g_gyro_user_enabled;
}

int phon_doom_input_get_gyro_turn(void)
{
    if (!g_gyro_user_enabled) {
        g_pending_gyro_turn = 0;
        return 0;
    }
    const int t = g_pending_gyro_turn;
    g_pending_gyro_turn = 0;
    return t;
}

bool phon_doom_input_rollback_requested(void) { return g_rollback_requested; }
void phon_doom_input_clear_rollback(void)     { g_rollback_requested = false; g_chord_since_ms = 0u; }
bool phon_doom_input_dfu_requested(void)      { return g_dfu_requested; }
bool phon_doom_input_quit_requested(void)     { return g_quit_requested; }

static void poll_imu_gyro(uint32_t now_ms)
{
    if (!g_imu_enabled || !g_gyro_user_enabled || (now_ms - g_last_imu_ms) < 20u) {
        return;
    }
    g_last_imu_ms = now_ms;

    phon_icm_sample_t samples[16];
    size_t count = 0u;
    if (phon_icm_read_fifo(samples, 16u, now_ms, &count) != 0 || count == 0u) {
        return;
    }

    float yaw_sum = 0.0f;
    unsigned valid = 0u;
    for (size_t i = 0u; i < count; ++i) {
        if (!samples[i].has_gyro) { continue; }
        const float yaw = samples[i].gyro_yaw_dps;
        /* Reject ICM-42607-P -32768 (+-2000 dps) startup/invalid sentinel samples */
        if (yaw > PHON_GYRO_INVALID_DPS || yaw < -PHON_GYRO_INVALID_DPS) {
            continue;
        }
        if (!g_gyro_calibrated) {
            if (g_gyro_warmup_cnt < PHON_GYRO_WARMUP_SAMPLES) {
                g_gyro_warmup_cnt++;
                continue;
            }
            /* Only accumulate stationary samples during ZRO calibration */
            if (yaw > 250.0f || yaw < -250.0f) {
                continue;
            }
            g_gyro_cal_sum += yaw;
            g_gyro_cal_cnt++;
            if (g_gyro_cal_cnt >= PHON_GYRO_CAL_SAMPLES) {
                g_gyro_bias_dps = g_gyro_cal_sum / (float)g_gyro_cal_cnt;
                g_gyro_calibrated = true;
            }
            continue;
        }
        yaw_sum += (yaw - g_gyro_bias_dps);
        valid++;
    }

    if (valid == 0u) {
        g_pending_gyro_turn = 0;
        return;
    }
    const float avg_yaw = yaw_sum / (float)valid;
    if (avg_yaw > PHON_GYRO_DEADZONE_DPS || avg_yaw < -PHON_GYRO_DEADZONE_DPS) {
        /* Positive yaw in S40 earcup frame -> turn left (+angleturn in DOOM) */
        const float mag = (avg_yaw > 0.0f)
                              ? (avg_yaw - PHON_GYRO_DEADZONE_DPS)
                              : (avg_yaw + PHON_GYRO_DEADZONE_DPS);
        int turn = (int)(mag * PHON_GYRO_SENSITIVITY);
        if (turn > PHON_GYRO_MAX_TURN) { turn = PHON_GYRO_MAX_TURN; }
        if (turn < -PHON_GYRO_MAX_TURN) { turn = -PHON_GYRO_MAX_TURN; }
        g_pending_gyro_turn = turn;
    } else {
        g_pending_gyro_turn = 0;
    }
}

static void poll_hw_buttons_and_touch(uint32_t now_ms)
{
    const uint32_t raw_mask = phon_adkey_read_mask();
    uint32_t new_hw = 0u;

    /* Rescue chord ANC + VOL- held >= 2s -> safe rollback to Bluetooth headset bank */
    if ((raw_mask & PHON_CHORD_ANC_PLUS_VOLDOWN) == PHON_CHORD_ANC_PLUS_VOLDOWN) {
        if (g_chord_since_ms == 0u) {
            g_chord_since_ms = now_ms;
        } else if ((now_ms - g_chord_since_ms) >= PHON_ROLLBACK_HOLD_MS) {
            g_rollback_requested = true;
        }
    } else {
        g_chord_since_ms = 0u;
    }

    if ((raw_mask & PHON_KEY_VOL_UP) != 0u)     { new_hw |= (1u << KEYD_UP); }
    if ((raw_mask & PHON_KEY_VOL_DOWN) != 0u)   { new_hw |= (1u << KEYD_DOWN); }
    if ((raw_mask & PHON_KEY_POWER_PLAY) != 0u) { new_hw |= (1u << KEYD_B); } /* FIRE */
    if ((raw_mask & PHON_KEY_ANC) != 0u)        { new_hw |= (1u << KEYD_A); } /* USE / RUN / SELECT */

    /* Capacitive right-earcup touch pad @ 25 Hz -> FIRE! */
    if ((now_ms - g_last_touch_ms) >= 40u) {
        g_last_touch_ms = now_ms;
        const phon_board_descriptor_t *bd = phon_board_descriptor();
        uint16_t khz = 0u;
        if (bd != NULL && phon_hal_touch_read_lpctmu_khz(bd->touch_lpctm_ch, &khz) && khz > 200u) {
            if (g_touch_baseline_khz == 0u) {
                g_touch_baseline_khz = khz;
            } else if (!g_touch_active && khz > g_touch_baseline_khz) {
                /* Slowly track upward baseline drift when untouched */
                g_touch_baseline_khz = (uint16_t)((g_touch_baseline_khz * 7u + khz) / 8u);
            }
            g_touch_active = (g_touch_baseline_khz > khz) &&
                             ((g_touch_baseline_khz - khz) >= PHON_TOUCH_DELTA_KHZ);
        }
    }
    if (g_touch_active) {
        new_hw |= (1u << KEYD_B);
    }

    g_hw_key_mask = new_hw;
}

static void poll_usb_keyboard(uint32_t now_ms)
{
    uint8_t rx[32];
    size_t total = 0u;
    for (unsigned burst = 0u; burst < 4u; ++burst) {
        const size_t n = phon_hal_usb_cdc_read(rx, sizeof(rx));
        if (n == 0u) {
            break;
        }
        total += n;
        for (size_t i = 0u; i < n; ++i) {
            const uint8_t c = rx[i];
            /* Binary 3-byte held-key mask packet from doom_term.py: [0xFE, lo7, hi7] */
            if (g_pkt_state == 1u) {
                g_pkt_lo = c & 0x7Fu;
                g_pkt_state = 2u;
                continue;
            } else if (g_pkt_state == 2u) {
                g_host_key_mask = (uint32_t)g_pkt_lo | ((uint32_t)(c & 0x7Fu) << 7);
                g_host_mask_expire_ms = (now_ms + 450u) | 1u;
                g_pkt_state = 0u;
                continue;
            }
            if (c == 0xFEu) {
                g_pkt_state = 1u;
                g_esc_state = 0u;
                continue;
            }

            if (g_esc_state == 1u) {
                if (c == '[') {
                    g_esc_state = 2u;
                    continue;
                }
                g_esc_state = 0u;
                kb_press(KEYD_START, now_ms, 140u);
            } else if (g_esc_state == 2u) {
                g_esc_state = 0u;
                switch (c) {
                case 'A': kb_press(KEYD_UP, now_ms, PHON_KB_HOLD_MS); break;
                case 'B': kb_press(KEYD_DOWN, now_ms, PHON_KB_HOLD_MS); break;
                case 'C': kb_press(KEYD_RIGHT, now_ms, PHON_KB_HOLD_MS); break;
                case 'D': kb_press(KEYD_LEFT, now_ms, PHON_KB_HOLD_MS); break;
                default: break;
                }
                continue;
            }

            switch (c) {
            case 0x1Bu: g_esc_state = 1u; g_esc_since_ms = now_ms; break;
            case 'w': case 'W': kb_press(KEYD_UP, now_ms, PHON_KB_HOLD_MS); break;
            case 's': case 'S': kb_press(KEYD_DOWN, now_ms, PHON_KB_HOLD_MS); break;
            case 'a': case 'A': kb_press(KEYD_LEFT, now_ms, PHON_KB_HOLD_MS); break;
            case 'd': case 'D': kb_press(KEYD_RIGHT, now_ms, PHON_KB_HOLD_MS); break;
            case 'z': case 'Z': case ',': kb_press(KEYD_L, now_ms, PHON_KB_HOLD_MS); break;
            case 'x': case 'X': case '.': kb_press(KEYD_R, now_ms, PHON_KB_HOLD_MS); break;
            case 'j': case 'J': kb_press(KEYD_LEFT, now_ms, PHON_KB_HOLD_MS); break;
            case 'k': case 'K': kb_press(KEYD_RIGHT, now_ms, PHON_KB_HOLD_MS); break;
            case ' ': case 'f': case 'F': kb_press(KEYD_B, now_ms, 180u); break;
            case 'e': case 'E': case '\r': case '\n': kb_press(KEYD_A, now_ms, 180u); break;
            case '\t': case 'm': case 'M': kb_press(KEYD_SELECT, now_ms, 140u); break;
            case 'p': case 'P': kb_press(KEYD_START, now_ms, 140u); break;
            case 'v': case 'V': phon_doom_video_cycle_mode(); break;
            case '0': phon_doom_video_set_mode(0u); break;
            case '1': phon_doom_video_set_mode(1u); break;
            case '2': phon_doom_video_set_mode(2u); break;
            case '3': phon_doom_video_set_mode(3u); break;
            case 'g': case 'G': phon_doom_input_toggle_gyro(); break;
            case 'r': case 'R': phon_doom_input_recenter_gyro(); break;
            case 'n': case 'N': phon_doom_warp_next_map(); break;
            case '+': case '=': case ']': {
                const uint8_t v = phon_doom_audio_get_volume();
                phon_doom_audio_set_volume((v <= 90u) ? (uint8_t)(v + 10u) : 100u);
                break;
            }
            case '-': case '_': case '[': {
                const uint8_t v = phon_doom_audio_get_volume();
                phon_doom_audio_set_volume((v >= 10u) ? (uint8_t)(v - 10u) : 0u);
                break;
            }
            case 'Q': g_rollback_requested = true; break;
            case 'U': g_dfu_requested = true; break;
            case 'q': g_quit_requested = true; break;
            default: break;
            }
        }
    }
    /* Lone ESC timeout (>= 60 ms with no follow-up '[') -> menu toggle */
    if (g_esc_state == 1u && total == 0u && (now_ms - g_esc_since_ms) >= 60u) {
        g_esc_state = 0u;
        kb_press(KEYD_START, now_ms, 140u);
    }
}

void phon_doom_input_poll(void)
{
    const uint32_t now_ms = phon_hal_uptime_ms();
    poll_imu_gyro(now_ms);
    poll_hw_buttons_and_touch(now_ms);
    poll_usb_keyboard(now_ms);

    uint32_t combined = g_hw_key_mask;
    if (g_host_mask_expire_ms != 0u) {
        if ((int32_t)(now_ms - g_host_mask_expire_ms) < 0) {
            combined |= g_host_key_mask;
        } else {
            g_host_key_mask = 0u;
            g_host_mask_expire_ms = 0u;
        }
    }
    for (unsigned k = 1u; k < PHON_KEY_SLOTS; ++k) {
        if (g_kb_expire_ms[k] != 0u) {
            if ((int32_t)(now_ms - g_kb_expire_ms[k]) < 0) {
                combined |= (1u << k);
            } else {
                g_kb_expire_ms[k] = 0u;
            }
        }
    }

    const uint32_t diff = combined ^ g_emitted_key_mask;
    if (diff != 0u) {
        for (unsigned k = 1u; k < PHON_KEY_SLOTS; ++k) {
            if ((diff & (1u << k)) != 0u) {
                post_doom_key((int)k, (combined & (1u << k)) != 0u);
            }
        }
        g_emitted_key_mask = combined;
    }
}

void I_ProcessKeyEvents(void)
{
    phon_doom_input_poll();
}
