#ifndef S40_BR50_FLASH_TRACE_H
#define S40_BR50_FLASH_TRACE_H

#include <stdint.h>

/* Best-effort panic snapshot of the latest HAL call observed on each CPU. */
typedef struct {
    uint32_t address;
    uint32_t length;
    uint8_t operation; /* 1 read, 2 erase, 3 write, bit 7 set on return */
} s40_flash_trace_t;

extern volatile s40_flash_trace_t g_s40_flash_trace[2];

#endif
