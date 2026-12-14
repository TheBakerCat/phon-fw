#ifndef PHON_BR50_AUDIO_DIAGNOSTICS_H
#define PHON_BR50_AUDIO_DIAGNOSTICS_H

#include "phon/hal/audio_hw.h"
#include "audio_dac.h"
#include <limits.h>

extern struct audio_dac_hdl dac_hdl;

void phon_br50_dac_trace_begin(void);
void phon_br50_dac_trace_pre_peq(int frames);
void phon_br50_dac_trace_write(int frames);
bool phon_br50_dac_trace_freeze(uint32_t ticks, int frames);

/* Read-only samples of the queued frames, not an underrun interrupt count. */
static inline int phon_br50_sample_dac_queue(volatile phon_dac_queue_diag_t *diag)
{
    if (!audio_dac_is_working(&dac_hdl)) { return INT_MIN; }
    const int frames = audio_dac_buffered_frames(&dac_hdl);
    if (diag->samples == 0u || frames < diag->min_frames) { diag->min_frames = frames; }
    if (diag->samples == 0u || frames > diag->max_frames) { diag->max_frames = frames; }
    if (frames <= 64) { ++diag->at_most_64; }
    if (frames <= 0) { ++diag->nonpositive; }
    ++diag->samples;
    return frames;
}

#endif
