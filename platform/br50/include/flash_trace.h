#ifndef S40_BR50_FLASH_TRACE_H
#define S40_BR50_FLASH_TRACE_H

#include <stdint.h>

typedef enum {
    S40_FLASH_MS_NONE        = 0u,
    S40_FLASH_MS_ENTER       = 1u,
    S40_FLASH_MS_MUTEX_WAIT  = 2u,
    S40_FLASH_MS_SUSPEND_REQ = 3u,
    S40_FLASH_MS_SPI_DONE    = 4u,
    S40_FLASH_MS_RESUME_DONE = 5u,
} s40_flash_milestone_t;

/* Best-effort panic snapshot of the latest HAL call and SFC peer-suspend state on each CPU. */
typedef struct {
    uint32_t address;
    uint32_t length;
    uint32_t seq;
    uint32_t suspend_seq;
    uint8_t  operation;  /* 1 read, 2 erase, 3 write, bit 7 set on return */
    uint8_t  milestone;  /* s40_flash_milestone_t */
    uint8_t  owner_core; /* core holding SFC operation, 0xFF when idle */
} s40_flash_trace_t;

extern volatile s40_flash_trace_t g_s40_flash_trace[2];

void s40_flash_trace_milestone(uint8_t milestone);

#endif
