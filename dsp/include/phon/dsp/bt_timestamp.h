/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * dsp/include/phon/dsp/bt_timestamp.h
 *
 * Portable pure-C11 Bluetooth A2DP & eSCO audio timestamp tracker
 * (zero heap, zero SDK headers, stack <= 512 B).
 */

#ifndef PHON_DSP_BT_TIMESTAMP_H
#define PHON_DSP_BT_TIMESTAMP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_BT_TS_DIST_BUF_LEN 20u

typedef struct {
    uint8_t  factor;
    uint8_t  delay_sync;
    uint8_t  distance_count;
    uint8_t  distance_index;
    uint8_t  distance_result_num;
    int32_t  sample_rate;
    uint32_t dts_offset;
    uint32_t dts_base;
    uint32_t pts_base;
    int16_t  delay_offset;
    int16_t  sample_rate_offset;
    int16_t  prev_sample_rate_offset;
    int16_t  sample_rate_drift;
    int16_t  delay_sync_run_secs;
    int16_t  buffered_distance;
    uint32_t sync_from_dts;
    uint32_t sync_to_dts;
    int16_t  distance_buf[PHON_BT_TS_DIST_BUF_LEN];
} phon_a2dp_ts_t;

typedef struct {
    uint8_t  factor;
    uint8_t  frame_clkn;
    uint16_t delay_time;
} phon_esco_ts_t;

/* Initialize A2DP timestamp tracker. timestamp_slots is in BT 625-us slots. */
void phon_a2dp_ts_init(phon_a2dp_ts_t *ts, int32_t sample_rate,
                       uint32_t timestamp_slots, uint8_t factor);

/* Advance A2DP timeline for packet (seqn, dts) and return presentation timestamp
 * in (1 / factor) microsecond ticks. */
uint32_t phon_a2dp_ts_update(phon_a2dp_ts_t *ts, uint16_t seqn, uint32_t dts);

/* Feed signed buffer distance (in ms) into the delay-sync & drift estimator. */
void phon_a2dp_ts_delay_offset_update(phon_a2dp_ts_t *ts, int32_t distance_ms);

/* Return effective tracking sample rate (nominal + active delay-sync offset). */
int32_t phon_a2dp_ts_sample_rate(const phon_a2dp_ts_t *ts);

/* Initialize eSCO timestamp converter. */
void phon_esco_ts_init(phon_esco_ts_t *ts, uint8_t frame_clkn,
                       uint32_t delay_time_ms, uint8_t factor);

/* Convert eSCO Bluetooth CLKN (625-us slots) to presentation timestamp. */
uint32_t phon_esco_ts_update(const phon_esco_ts_t *ts, uint32_t clkn);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_BT_TIMESTAMP_H */
