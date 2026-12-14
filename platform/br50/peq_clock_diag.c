/* Read-only clock-tree snapshot for the PEQ diagnostic. */
#include "s40/hal/audio_profile.h"

#include "system/includes.h"
#include "clock.h"

bool s40_hal_eq_clock_diag(s40_eq_clock_diag_t *out)
{
    if (out == NULL) { return false; }

    const uint32_t sys_hz  = (uint32_t)clk_get("sys");
    const uint32_t hsb_div = (uint32_t)JL_HSBCLK->HSB_DIV;
    const uint32_t div_val = (hsb_div & 0xFFu) + 1u;

    *out = (s40_eq_clock_diag_t){
        .sys_hz  = sys_hz,
        .hsb_hz  = sys_hz / div_val,
        .eq_hz   = (uint32_t)clk_get("lsb"),
        .hsb_sel = JL_HSBCLK->HSB_SEL,
        .hsb_div = hsb_div,
    };
    return true;
}
