#ifndef PHON_DSP_SMART_ANC_PRIV_H
#define PHON_DSP_SMART_ANC_PRIV_H

#include "phon/dsp/smart_anc_dsp.h"

void phon_smart_anc_hum_reset(phon_smart_anc_hum_t *hum);
void phon_smart_anc_hum_push(phon_smart_anc_hum_t *hum, float ff_mid,
                            const phon_smart_anc_cfg_t *cfg, phon_smart_anc_out_t *out);
void phon_smart_anc_compute_out(const phon_smart_anc_dsp_t *st, bool anc_is_on,
                               bool trans_is_on, phon_smart_anc_out_t *out);

#endif /* PHON_DSP_SMART_ANC_PRIV_H */
