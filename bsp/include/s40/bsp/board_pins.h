#ifndef S40_BSP_BOARD_PINS_H
#define S40_BSP_BOARD_PINS_H

/*
 * Compatibility proxy header for board pinout, electrical invariants, and
 * LiPo voltage curve. Canonical board definitions live under boards/<board>/.
 */

#include <stddef.h>
#include <stdint.h>

#include "s40/boards/haylou_s40.h"

#ifdef __cplusplus
extern "C" {
#endif

const uint16_t *s40_bsp_get_battery_curve_mv(size_t *out_points);

#ifdef __cplusplus
}
#endif

#endif /* S40_BSP_BOARD_PINS_H */
