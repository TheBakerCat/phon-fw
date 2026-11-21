/* Read-only clock-tree snapshot for the PEQ diagnostic. */
#include "s40/hal/audio_profile.h"

#include "system/includes.h"
#include "clock.h"

bool s40_hal_eq_clock_diag(s40_eq_clock_diag_t *out)
{
    if (out == NULL) { return false; }

    *out = (s40_eq_clock_diag_t){
        .sys_hz = clk_get("sys"),
        .hsb_hz = 0u,
        .eq_hz = 0u,
        .hsb_sel = JL_HSBCLK->HSB_SEL,
        .hsb_div = JL_HSBCLK->HSB_DIV,
    };
    return true;
}
