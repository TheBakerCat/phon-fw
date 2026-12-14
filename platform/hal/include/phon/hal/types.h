#ifndef PHON_HAL_TYPES_H
#define PHON_HAL_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PHON_OK = 0,
    PHON_ERR_ARG = -22,
    PHON_ERR_IO = -5,
    PHON_ERR_CRC = -84,
    PHON_ERR_SIG = -13,
    PHON_ERR_BUSY = -16,
    PHON_ERR_STATE = -114,
    PHON_ERR_NOSUP = -95
} phon_err_t;

#ifdef __cplusplus
}
#endif

#endif /* PHON_HAL_TYPES_H */
