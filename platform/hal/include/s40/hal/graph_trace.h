#ifndef S40_HAL_GRAPH_TRACE_H
#define S40_HAL_GRAPH_TRACE_H

#include <stdbool.h>
#include <stdint.h>

enum s40_graph_stage {
    S40_GRAPH_SOURCE, S40_GRAPH_DECODER, S40_GRAPH_PLC, S40_GRAPH_SYNC,
    S40_GRAPH_SRC, S40_GRAPH_VOLUME, S40_GRAPH_CONVERT, S40_GRAPH_MIXER,
    S40_GRAPH_PEQ, S40_GRAPH_LIMITER, S40_GRAPH_DAC,
    S40_GRAPH_OTHER, S40_GRAPH_STAGE_COUNT,
};


typedef struct {
    uint16_t pend_us, blocked_us, ready_to_dispatch_us;
    uint8_t calls, queued, parked, readied, dispatched, fast, errors;
} s40_graph_event_wait_t;

typedef struct {
    s40_graph_event_wait_t wait;
    uint16_t mutex_us, irq_to_ready_us, go_irq_us;
} s40_graph_eq_wait_t;

typedef struct {
    s40_graph_event_wait_t wait;
    uint16_t function_us;
    uint8_t entries;
    uint8_t without_pend;
} s40_graph_src_wait_t;

typedef struct {
    uint32_t peer;
    uint32_t ready_us;
    uint16_t ready_out, blocked_out;
    uint8_t priority, last_blocked_state;
} s40_graph_switch_t;

typedef struct {
    uint32_t begin_ticks;
    uint32_t end_ticks;
    uint32_t wait_ticks;
    uint32_t submit_to_resume_ticks;
    uint32_t run_ticks;
    uint32_t dispatched_ticks[2];
    uint32_t stage_ticks[S40_GRAPH_STAGE_COUNT];
    uint32_t rx_bytes;
    uint32_t pulled_packets;
    uint32_t pulled_bytes;
    uint32_t rtp;
    uint32_t dac_accepted;
    uint16_t dac_min;
    uint16_t dac_last;
    uint16_t source_empty;
    uint16_t source_gate;
    uint16_t source_results[6];
    uint16_t iterations;
    uint16_t notification_count;
    uint16_t notification_errors;
    uint16_t partial_writes;
    uint16_t zero_writes;
    uint16_t eq_jobs;
    uint32_t eq_dma_irq_ticks;
    uint32_t eq_post_irq_ticks;
    uint16_t flags;
    uint8_t core_first;
    uint8_t core_last;
    uint8_t notification_core_mask;
    s40_graph_eq_wait_t eq_wait;
    s40_graph_src_wait_t src_wait;
    s40_graph_switch_t switches[2];
} s40_graph_trace_point_t;

typedef struct {
    uint32_t run;
    uint32_t first_zero_ticks;
    unsigned count;
    bool triggered;
    bool sealed;
} s40_graph_trace_status_t;

bool s40_hal_graph_trace_status(s40_graph_trace_status_t *out);
bool s40_hal_graph_trace_read(unsigned index, s40_graph_trace_point_t *out);
const char *s40_hal_graph_task_name(uint32_t peer);

#endif
