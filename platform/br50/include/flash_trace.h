#ifndef PHON_BR50_FLASH_TRACE_H
#define PHON_BR50_FLASH_TRACE_H

#include <stdint.h>

typedef enum {
    PHON_FLASH_MS_NONE        = 0u,
    PHON_FLASH_MS_ENTER       = 1u,
    PHON_FLASH_MS_MUTEX_WAIT  = 2u,
    PHON_FLASH_MS_SUSPEND_REQ = 3u,
    PHON_FLASH_MS_SPI_DONE    = 4u,
    PHON_FLASH_MS_RESUME_DONE = 5u,
} phon_flash_milestone_t;

/* Best-effort panic snapshot of the latest HAL call and SFC peer-suspend state on each CPU. */
typedef struct {
    uint32_t address;
    uint32_t length;
    uint32_t seq;
    uint32_t suspend_seq;
    uint8_t  operation;  /* 1 read, 2 erase, 3 write, bit 7 set on return */
    uint8_t  milestone;  /* phon_flash_milestone_t */
    uint8_t  owner_core; /* core holding SFC operation, 0xFF when idle */
} phon_flash_trace_t;

extern volatile phon_flash_trace_t g_phon_flash_trace[2];

void phon_flash_trace_milestone(uint8_t milestone);

#endif
