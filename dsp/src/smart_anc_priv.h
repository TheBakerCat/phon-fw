#ifndef S40_DSP_SMART_ANC_PRIV_H
#define S40_DSP_SMART_ANC_PRIV_H

#include "s40/dsp/smart_anc_dsp.h"

void s40_smart_anc_hum_reset(s40_smart_anc_hum_t *hum);
void s40_smart_anc_hum_push(s40_smart_anc_hum_t *hum, float ff_mid,
                            const s40_smart_anc_cfg_t *cfg, s40_smart_anc_out_t *out);
void s40_smart_anc_compute_out(const s40_smart_anc_dsp_t *st, bool anc_is_on,
                               bool trans_is_on, s40_smart_anc_out_t *out);

#endif /* S40_DSP_SMART_ANC_PRIV_H */
