#ifndef S40_HAL_SRAM_H
#define S40_HAL_SRAM_H

#include <stdbool.h>
#include <stdint.h>

/* Addresses are half-open ranges. Sizes and allocator measurements are bytes. */
typedef struct {
    uintptr_t ram_begin;
    uintptr_t ram_end;
    uintptr_t heap_begin;
    uintptr_t heap_end;
    uintptr_t bss_begin;
    uintptr_t bss_end;
    uint32_t static_bytes;
    /* These are parts of static_bytes, not additional allocations. */
    uint32_t data_bytes;
    uint32_t ram_code_bytes;
    uint32_t overlay_reserved_bytes;
    uint32_t physical_total;
    uint32_t physical_free;
    uint32_t physical_used;
    uint32_t physical_free_low;
    uint32_t samples;
    bool physical_valid;
} s40_sram_stats_t;

typedef struct {
    char name[17];
    uint32_t used_bytes;
    uint32_t max_bytes;
    uint32_t sampled_peak_bytes;
} s40_sram_stack_t;

/* Call both functions from app_core; low water covers only sampled values. */
void s40_hal_sram_poll(void);
void s40_hal_sram_get(s40_sram_stats_t *out);
/* SDK stack peaks are sampled saved stack pointers, not a stack-fill scan. */
unsigned s40_hal_sram_get_stacks(s40_sram_stack_t *out, unsigned capacity);

#endif
