/*
 * JL7083F6 (br50) USB-C UAC 1.0 Speaker Player (0xDC8D -> 0xD96F PHON_PEQ -> DAC)
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef PHON_BR50_UAC_PLAYER_H
#define PHON_BR50_UAC_PLAYER_H

#include <stdbool.h>
#include <stdint.h>

void phon_br50_uac_poll(uint32_t now_ms);
void phon_br50_uac_hold(bool hold);
void phon_br50_uac_on_usb_detach(void);
void phon_br50_uac_shutdown(void);
bool phon_br50_uac_is_active(void);

#endif /* PHON_BR50_UAC_PLAYER_H */
