#include "phon/hal/sram.h"

#include <stddef.h>
#include <string.h>

#include "system/malloc.h"
#include "system/task.h"

extern const char RAM0_BEG[];
extern const char RAM0_END[];
extern const char _HEAP_BEGIN[];
extern const char _HEAP_END[];
extern const char bss_begin[];
extern const char bss_end[];
extern const char data_size[];
extern const char data_code_size[];
extern const char data_code_z_size[];
extern const char os_data_code_size[];
extern const char __report_overlay_begin[];
extern const char __report_overlay_end[];

#define PHON_TASK_SCAN_LIMIT 24u

static SIMPLE_TASK_INFO g_task_scan[PHON_TASK_SCAN_LIMIT];

static uint32_t g_physical_total;
static uint32_t g_physical_free;
static uint32_t g_physical_free_low;
static uint32_t g_samples;

void phon_hal_sram_poll(void)
{
    const size_t total = memory_get_size(P_MEMORY_TOTAL);
    const size_t unused = memory_get_size(P_MEMORY_UNUSED);

    if (total == 0u || unused > total) { return; }
    g_physical_total = (uint32_t)total;
    g_physical_free = (uint32_t)unused;
    if (g_samples == 0u || unused < g_physical_free_low) {
        g_physical_free_low = (uint32_t)unused;
    }
    if (g_samples != UINT32_MAX) { ++g_samples; }
}

void phon_hal_sram_get(phon_sram_stats_t *out)
{
    if (out == NULL) { return; }
    phon_hal_sram_poll();
    *out = (phon_sram_stats_t) {
        .ram_begin = (uintptr_t)RAM0_BEG,
        .ram_end = (uintptr_t)RAM0_END,
        .heap_begin = (uintptr_t)_HEAP_BEGIN,
        .heap_end = (uintptr_t)_HEAP_END,
        .bss_begin = (uintptr_t)bss_begin,
        .bss_end = (uintptr_t)bss_end,
        .static_bytes = (uint32_t)((uintptr_t)_HEAP_BEGIN - (uintptr_t)RAM0_BEG),
        .data_bytes = (uint32_t)(uintptr_t)data_size,
        .ram_code_bytes = (uint32_t)((uintptr_t)data_code_size +
            (uintptr_t)data_code_z_size + (uintptr_t)os_data_code_size),
        .overlay_reserved_bytes = (uint32_t)((uintptr_t)__report_overlay_end -
                                              (uintptr_t)__report_overlay_begin),
        .physical_total = g_physical_total,
        .physical_free = g_physical_free,
        .physical_used = g_physical_total - g_physical_free,
        .physical_free_low = g_physical_free_low,
        .samples = g_samples,
        .physical_valid = g_samples != 0u,
    };
}

unsigned phon_hal_sram_get_stacks(phon_sram_stack_t *out, unsigned capacity)
{
    static const char *const names[] = {
        "app_core", "btctrler", "btstack", "jlstream", "jlstream_0", "phon_peq",
        "jlstream_1", "a2dp_dec", "usb_stack",
    };
    if (out == NULL || capacity == 0u) { return 0u; }

    const unsigned count = simple_task_info_list_get(g_task_scan, PHON_TASK_SCAN_LIMIT);
    unsigned written = 0u;
    for (unsigned i = 0u; i < sizeof(names) / sizeof(names[0]) && written < capacity; ++i) {
        for (unsigned j = 0u; j < count; ++j) {
            if (strncmp(g_task_scan[j].task_name, names[i], SIMPLE_TASK_INFO_NAME_MAX_LEN) != 0) {
                continue;
            }
            phon_sram_stack_t *stack = &out[written++];
            memcpy(stack->name, g_task_scan[j].task_name, SIMPLE_TASK_INFO_NAME_MAX_LEN);
            stack->name[SIMPLE_TASK_INFO_NAME_MAX_LEN] = '\0';
            stack->used_bytes = g_task_scan[j].stack_used * 4u;
            stack->max_bytes = g_task_scan[j].stack_max * 4u;
            stack->sampled_peak_bytes = g_task_scan[j].stack_hwm * 4u;
            break;
        }
    }
    return written;
}
