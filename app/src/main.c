/*
 * Phon S40 Firmware — Portable Firmware Entry Point
 *
 * Provides default weak app_main() bringing up phon_early_boot(), phon_app_init(),
 * and phon_app_tick(); platform RTOS trampolines may override app_main() strongly
 * to spawn dedicated OS tasks around phon_app_init() and phon_app_tick().
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/app/headset_app.h"

__attribute__((weak)) void app_main(void)
{
    phon_early_boot();
    if (phon_app_init() == 0) {
        phon_app_tick();
    }
}
