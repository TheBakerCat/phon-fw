#ifndef S40_HAL_TYPES_H
#define S40_HAL_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    S40_OK = 0,
    S40_ERR_ARG = -22,
    S40_ERR_IO = -5,
    S40_ERR_CRC = -84,
    S40_ERR_SIG = -13,
    S40_ERR_BUSY = -16,
    S40_ERR_STATE = -114,
    S40_ERR_NOSUP = -95
} s40_err_t;

#ifdef __cplusplus
}
#endif

#endif /* S40_HAL_TYPES_H */
