#ifndef PHON_HAL_OS_H
#define PHON_HAL_OS_H

/*
 * Portable RTOS Task, Clock, and Heap Query HAL (pure C11 contract).
 *
 * Implemented over uCOS/JL on BR50 silicon (Core 0 / Core 1 affinity configured
 * in platform task tables) and over POSIX threads on the host simulator.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*phon_hal_task_fn_t)(void *priv);

typedef enum {
    PHON_TASK_PRIO_LOW    = 1u,
    PHON_TASK_PRIO_NORMAL = 2u,
    PHON_TASK_PRIO_HIGH   = 3u,
} phon_hal_task_prio_t;

#define PHON_TASK_CORE_ANY (-1)

typedef struct {
    uint32_t             stack_words; /* 32-bit stack words (0 = platform default) */
    uint16_t             queue_depth; /* OS message queue entries */
    phon_hal_task_prio_t priority;
    int8_t               core_hint;   /* 0, 1, or PHON_TASK_CORE_ANY (-1) */
} phon_hal_task_cfg_t;

/* Spawn a named OS task dynamically without requiring static platform task tables.
 * If `cfg == NULL`, falls back to platform defaults / static task table lookup. */
int      phon_hal_os_spawn_task(const char *name, phon_hal_task_fn_t fn, void *priv,
                                const phon_hal_task_cfg_t *cfg);

/* Sleep current task cooperatively for at least `ms` milliseconds. */
void     phon_hal_os_sleep_ms(uint32_t ms);

/* Yield current CPU slice cooperatively. */
void     phon_hal_os_yield(void);

/* Return current CPU core index (0 or 1 on dual-core silicon, 0 on single-core/host). */
uint32_t phon_hal_os_core_id(void);

/* Request system CPU clock frequency in MHz (e.g. 192 MHz on JL7083F6). */
int      phon_hal_pm_set_sys_clk_mhz(uint32_t mhz);

/* Read active system CPU clock frequency in MHz. */
uint32_t phon_hal_pm_get_sys_clk_mhz(void);

/* Return current free physical RAM bytes available to dynamic allocation. */
uint32_t phon_hal_mem_free_bytes(void);

#ifdef __cplusplus
}
#endif

#endif /* PHON_HAL_OS_H */
