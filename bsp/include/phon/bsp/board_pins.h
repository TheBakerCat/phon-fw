#ifndef PHON_BSP_BOARD_PINS_H
#define PHON_BSP_BOARD_PINS_H

/*
 * Compatibility proxy header for board pinout, electrical invariants, and
 * LiPo voltage curve. Canonical board definitions live under boards/<board>/.
 */

#include <stddef.h>
#include <stdint.h>

#include "phon/board/descriptor.h"
#include "phon/board/active_board.h"

#ifdef __cplusplus
extern "C" {
#endif

const uint16_t *phon_bsp_get_battery_curve_mv(size_t *out_points);

#ifdef __cplusplus
}
#endif

#endif /* PHON_BSP_BOARD_PINS_H */
