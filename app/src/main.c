/*
 * Haylou S40 Clean-Slate Open Firmware — Portable Firmware Entry Point
 *
 * Provides default weak app_main() bringing up s40_early_boot(), s40_app_init(),
 * and s40_app_tick(); platform RTOS trampolines may override app_main() strongly
 * to spawn dedicated OS tasks around s40_app_init() and s40_app_tick().
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/app/headset_app.h"

__attribute__((weak)) void app_main(void)
{
    s40_early_boot();
    if (s40_app_init() == 0) {
        s40_app_tick();
    }
}
