/*
 * JL7083F6 (br50) USB-C UAC 1.0 Speaker Player (0xDC8D -> 0xD96F S40_PEQ -> DAC)
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef S40_BR50_UAC_PLAYER_H
#define S40_BR50_UAC_PLAYER_H

#include <stdbool.h>
#include <stdint.h>

void s40_br50_uac_poll(uint32_t now_ms);
void s40_br50_uac_hold(bool hold);
void s40_br50_uac_on_usb_detach(void);
void s40_br50_uac_shutdown(void);
bool s40_br50_uac_is_active(void);

#endif /* S40_BR50_UAC_PLAYER_H */
