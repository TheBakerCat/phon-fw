/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * dsp/src/bt_timestamp.c
 *
 * Portable pure-C11 Bluetooth A2DP delay-sync & eSCO timestamp tracker
 * (zero heap, zero SDK headers, stack <= 512 B).
 */

#include "phon/dsp/bt_timestamp.h"

#include <string.h>

static inline bool u32_reached(uint32_t cur, uint32_t target)
{
    return (int32_t)(cur - target) >= 0;
}

static inline int32_t i32_abs(int32_t v)
{
    return (v < 0) ? -v : v;
}

static inline int16_t clamp_i16(int32_t v)
{
    if (v > INT16_MAX) {
        return INT16_MAX;
    }
    if (v < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)v;
}

void phon_a2dp_ts_init(phon_a2dp_ts_t *ts, int32_t sample_rate,
                       uint32_t timestamp_slots, uint8_t factor)
{
    if (ts == NULL) {
        return;
    }
    memset(ts, 0, sizeof(*ts));
    ts->factor = (factor != 0u) ? factor : 1u;
    ts->sample_rate = (sample_rate > 0) ? sample_rate : 44100;
    ts->pts_base = (uint32_t)((uint64_t)timestamp_slots * 625ULL * (uint64_t)ts->factor);
}

uint32_t phon_a2dp_ts_update(phon_a2dp_ts_t *ts, uint16_t seqn, uint32_t dts)
{
    (void)seqn;
    if (ts == NULL || ts->sample_rate <= 0) {
        return 0u;
    }

    const uint32_t cur_dts = dts + ts->dts_offset;
    const int32_t sr_before = ts->sample_rate + ((ts->delay_sync == 6u) ? 0 : (int32_t)ts->sample_rate_offset);
    const int32_t safe_sr_before = (sr_before > 1000) ? sr_before : ts->sample_rate;

    uint32_t delta = cur_dts - ts->dts_base;
    if (delta >= (uint32_t)safe_sr_before && (int32_t)delta > 0) {
        const uint32_t secs = delta / (uint32_t)safe_sr_before;
        ts->pts_base += (uint32_t)((uint64_t)secs * (uint64_t)ts->factor * 1000000ULL);
        ts->dts_base += secs * (uint32_t)safe_sr_before;
        delta = cur_dts - ts->dts_base;
    }

    /* Delay-sync FSM: smoothly absorb buffer distance without audible pitch jump */
    if (ts->delay_sync == 1u) {
        ts->sync_from_dts = ts->dts_base + (uint32_t)ts->sample_rate;
        ts->delay_sync = 2u;
    } else if (ts->delay_sync == 2u) {
        if (u32_reached(cur_dts, ts->sync_from_dts)) {
            const int32_t half_ms_samples = ts->sample_rate / 2000;
            const int32_t scaled = (int32_t)ts->delay_offset * half_ms_samples;
            if (i32_abs(scaled) <= 9) {
                ts->sample_rate_offset = 0;
                ts->delay_offset = 0;
                ts->delay_sync = 0u;
            } else {
                const int32_t lim = 6 * (ts->sample_rate / 1000);
                int32_t new_off = scaled / 10;
                if (new_off > lim) {
                    new_off = lim;
                } else if (new_off < -lim) {
                    new_off = -lim;
                }
                int32_t applied_off = new_off - (int32_t)ts->sample_rate_drift;
                ts->sample_rate += (int32_t)ts->sample_rate_drift;
                if (ts->sample_rate < 8000) {
                    ts->sample_rate = 8000;
                }
                ts->sample_rate_offset = clamp_i16(applied_off);

                int32_t run_secs = 10;
                const int32_t abs_off = i32_abs((int32_t)ts->sample_rate_offset);
                if (abs_off > 0) {
                    const int32_t needed = (int32_t)(((int64_t)ts->sample_rate *
                        (int64_t)i32_abs((int32_t)ts->delay_offset) / 1000LL) / (int64_t)abs_off);
                    if (needed < 1) {
                        run_secs = 1;
                    } else if (needed < 10) {
                        run_secs = needed;
                    }
                }
                ts->delay_sync_run_secs = (int16_t)run_secs;
                const int32_t run_sr = ts->sample_rate + (int32_t)ts->sample_rate_offset;
                ts->sync_to_dts = cur_dts + (uint32_t)((run_sr > 1000 ? run_sr : ts->sample_rate) * run_secs);
                ts->delay_sync = 3u;
            }
        }
    } else if (ts->delay_sync == 3u) {
        if (u32_reached(cur_dts, ts->sync_to_dts)) {
            ts->prev_sample_rate_offset = ts->sample_rate_offset;
            ts->sample_rate_offset = 0;
            ts->delay_sync = 0u;
        }
    }

    const int32_t eff_sr_raw = ts->sample_rate + (int32_t)ts->sample_rate_offset;
    const int32_t eff_sr = (eff_sr_raw > 1000) ? eff_sr_raw : ts->sample_rate;

    if (eff_sr != safe_sr_before) {
        /* Fold accumulated sub-second delta at old rate so timeline stays continuous */
        const int64_t signed_delta = (int64_t)(int32_t)(cur_dts - ts->dts_base);
        const int64_t fold = (signed_delta * (int64_t)ts->factor * 1000000LL) / (int64_t)safe_sr_before;
        ts->pts_base = (uint32_t)((int64_t)ts->pts_base + fold);
        ts->dts_base = cur_dts;
        delta = 0u;
    }

    const int64_t signed_delta = (int64_t)(int32_t)delta;
    const int64_t offset_pts = (signed_delta * (int64_t)ts->factor * 1000000LL) / (int64_t)eff_sr;
    return (uint32_t)((int64_t)ts->pts_base + offset_pts);
}

void phon_a2dp_ts_delay_offset_update(phon_a2dp_ts_t *ts, int32_t distance_ms)
{
    if (ts == NULL) {
        return;
    }

    ts->distance_buf[ts->distance_index] = clamp_i16(distance_ms);
    ts->distance_index = (uint8_t)((ts->distance_index + 1u) % PHON_BT_TS_DIST_BUF_LEN);
    if (ts->distance_count < PHON_BT_TS_DIST_BUF_LEN) {
        ts->distance_count++;
        if (ts->distance_count < PHON_BT_TS_DIST_BUF_LEN) {
            return;
        }
    }

    int16_t max_d = ts->distance_buf[0];
    for (uint8_t i = 1u; i < PHON_BT_TS_DIST_BUF_LEN; ++i) {
        if (ts->distance_buf[i] > max_d) {
            max_d = ts->distance_buf[i];
        }
    }
    ts->distance_count = 0u;

    if (ts->delay_sync != 0u) {
        return;
    }

    if (ts->prev_sample_rate_offset == 0) {
        if (ts->distance_result_num == 0u) {
            ts->buffered_distance = max_d;
            ts->distance_result_num = 1u;
            return;
        }
        const bool same_sign = (max_d > 0 && ts->buffered_distance > 0) ||
                               (max_d < 0 && ts->buffered_distance < 0);
        if (!same_sign) {
            ts->buffered_distance = max_d;
            return;
        }
        ts->distance_result_num = 0u;
    }

    const int32_t target = (i32_abs((int32_t)max_d) >= 10) ? (int32_t)max_d : ((int32_t)max_d / 2);
    if (ts->prev_sample_rate_offset != 0 && ts->delay_sync_run_secs > 0) {
        const int32_t run_s = (int32_t)ts->delay_sync_run_secs;
        const int64_t num = (int64_t)ts->prev_sample_rate_offset * (int64_t)run_s -
            ((int64_t)ts->sample_rate * (int64_t)((int32_t)ts->delay_offset - target)) / 1000LL;
        const int32_t drift = (int32_t)(num / (int64_t)run_s);
        int32_t step = i32_abs((int32_t)ts->prev_sample_rate_offset) / 4;
        if (step < 1) {
            step = 1;
        }
        if (drift > 0) {
            ts->sample_rate_drift = clamp_i16(step);
        } else if (drift < 0) {
            ts->sample_rate_drift = clamp_i16(-step);
        } else {
            ts->sample_rate_drift = 0;
        }
    } else {
        ts->sample_rate_drift = 0;
    }

    ts->delay_offset = clamp_i16(target);
    ts->delay_sync = 1u;
}

int32_t phon_a2dp_ts_sample_rate(const phon_a2dp_ts_t *ts)
{
    if (ts == NULL) {
        return 0;
    }
    return ts->sample_rate + (int32_t)ts->sample_rate_offset;
}

void phon_esco_ts_init(phon_esco_ts_t *ts, uint8_t frame_clkn,
                       uint32_t delay_time_ms, uint8_t factor)
{
    if (ts == NULL) {
        return;
    }
    ts->factor = (factor != 0u) ? factor : 1u;
    ts->frame_clkn = frame_clkn;
    ts->delay_time = (delay_time_ms > UINT16_MAX) ? UINT16_MAX : (uint16_t)delay_time_ms;
}

uint32_t phon_esco_ts_update(const phon_esco_ts_t *ts, uint32_t clkn)
{
    if (ts == NULL) {
        return 0u;
    }
    return (uint32_t)ts->factor * (clkn * 625u + (uint32_t)ts->delay_time * 1000u);
}
