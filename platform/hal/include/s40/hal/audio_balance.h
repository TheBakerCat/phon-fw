#ifndef S40_HAL_AUDIO_BALANCE_H
#define S40_HAL_AUDIO_BALANCE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t rx_packets;
    uint32_t rx_sequence;
    uint32_t rx_queue_bytes;
    uint32_t rx_limit_bytes;
    uint32_t rx_capacity_checks;
    uint32_t rx_backpressure;
    uint32_t rx_clear_drops;
    uint32_t rx_mute_drops;
    uint32_t rx_prunes;
    uint32_t pulled_packets;
    uint32_t pulled_bytes;
    uint32_t pulled_rtp;
    uint32_t decoder_frames;
    uint32_t sync_offered;
    uint32_t sync_consumed;
    uint32_t sync_produced;
    uint32_t sync_delivered;
    uint32_t peq_in;
    uint32_t peq_out;
    uint32_t dac_requested;
    uint32_t dac_accepted;
    uint32_t dac_writes;
    uint32_t dac_partial;
    uint32_t dac_zero;
    uint32_t dac_errors;
    uint32_t dac_silence;
    uint32_t invalid;
} s40_audio_balance_counts_t;

typedef struct {
    uint32_t elapsed_us;
    int32_t dac_queued;
    s40_audio_balance_counts_t counts;
} s40_audio_balance_sample_t;

/* One startup trace per profiled A2DP graph. Index zero is its baseline. */
uint32_t s40_hal_audio_balance_run(unsigned *points);
bool s40_hal_audio_balance_read(unsigned index, s40_audio_balance_sample_t *out);

#endif
