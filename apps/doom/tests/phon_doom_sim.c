/*
 * Interactive Host Terminal Simulator for Phon S40 DOOM
 *
 * Runs the exact same id Tech 1 + Phon HAL + USB CDC ANSI renderer on macOS/Linux
 * terminal using platform/sim so you can playtest controls and visuals locally.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "phon/bsp/board.h"
#include "phon/drivers/icm42607p.h"
#include "phon/hal/audio_hw.h"
#include "phon/hal/os.h"
#include "phon/hal/pm.h"
#include "phon/hal/usb.h"
#include "phon/sim/sim_harness.h"
#include "phon_doom_platform.h"

extern void phon_early_boot(void);

static struct termios g_orig_term;
static bool g_term_raw = false;

static void restore_terminal(void)
{
    if (g_term_raw) {
        (void)tcsetattr(STDIN_FILENO, TCSANOW, &g_orig_term);
        const char *rst = "\x1b[0m\x1b[?25h\r\n";
        (void)write(STDOUT_FILENO, rst, strlen(rst));
        g_term_raw = false;
    }
}

static uint64_t monotonic_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)(ts.tv_nsec / 1000000L);
}

int main(void)
{
    if (isatty(STDIN_FILENO)) {
        if (tcgetattr(STDIN_FILENO, &g_orig_term) == 0) {
            struct termios raw = g_orig_term;
            raw.c_lflag &= (tcflag_t)~(ICANON | ECHO);
            raw.c_cc[VMIN] = 0;
            raw.c_cc[VTIME] = 0;
            if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0) {
                g_term_raw = true;
                atexit(restore_terminal);
            }
        }
        const int fl = fcntl(STDIN_FILENO, F_GETFL, 0);
        if (fl >= 0) {
            (void)fcntl(STDIN_FILENO, F_SETFL, fl | O_NONBLOCK);
        }
    }

    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    phon_sim_set_vbus(true);
    phon_sim_adc_set_adkey_raw(1023u);
    phon_sim_icm_configure_chip(0x60u, 11, -1);

    phon_early_boot();
    (void)phon_bsp_init();
    (void)phon_hal_pm_set_sys_clk_mhz(192u);
    (void)phon_hal_audio_init_diff_dac();
    (void)phon_icm_init();
    phon_hal_usb_poll_vbus(true);

    phon_doom_video_init();
    phon_doom_audio_init();
    phon_doom_input_init(true);
    phon_doom_engine_init();

    const uint64_t t0 = monotonic_ms();
    char out_buf[32768];

    while (!phon_doom_input_quit_requested() && !phon_doom_input_rollback_requested()) {
        uint8_t in_buf[32];
        const ssize_t rn = read(STDIN_FILENO, in_buf, sizeof(in_buf));
        if (rn > 0) {
            phon_sim_usb_inject_cdc_rx(in_buf, (size_t)rn);
        }

        phon_sim_set_uptime_ms((uint32_t)(monotonic_ms() - t0));
        phon_doom_engine_step();
        phon_doom_video_core1_step();
        phon_doom_audio_core1_step();
        phon_sim_audio_clear_cues();

        for (;;) {
            const size_t got = phon_sim_usb_drain_cdc_tx(out_buf, sizeof(out_buf));
            if (got == 0u) {
                break;
            }
            (void)write(STDOUT_FILENO, out_buf, got);
        }
        usleep(14000);
    }

    restore_terminal();
    return 0;
}
