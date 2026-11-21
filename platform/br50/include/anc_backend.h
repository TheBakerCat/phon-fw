#ifndef S40_BR50_ANC_BACKEND_H
#define S40_BR50_ANC_BACKEND_H

#include <stdbool.h>
#include <stdint.h>

/* The app_core task owns ANC transitions and the HFP graph reservation. */
void s40_br50_anc_poll(uint32_t now_ms);
bool s40_br50_anc_hfp_reserve(uint32_t now_ms);
void s40_br50_anc_hfp_release(void);
void s40_br50_anc_shutdown(void);

#endif
