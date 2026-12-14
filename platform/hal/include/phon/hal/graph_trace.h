#ifndef PHON_HAL_GRAPH_TRACE_H
#define PHON_HAL_GRAPH_TRACE_H

#include <stdbool.h>
#include <stdint.h>

enum phon_graph_stage {
    PHON_GRAPH_SOURCE, PHON_GRAPH_DECODER, PHON_GRAPH_PLC, PHON_GRAPH_SYNC,
    PHON_GRAPH_SRC, PHON_GRAPH_VOLUME, PHON_GRAPH_CONVERT, PHON_GRAPH_MIXER,
    PHON_GRAPH_PEQ, PHON_GRAPH_LIMITER, PHON_GRAPH_DAC,
    PHON_GRAPH_OTHER, PHON_GRAPH_STAGE_COUNT,
};


typedef struct {
    uint16_t pend_us, blocked_us, ready_to_dispatch_us;
    uint8_t calls, queued, parked, readied, dispatched, fast, errors;
} phon_graph_event_wait_t;

typedef struct {
    phon_graph_event_wait_t wait;
    uint16_t mutex_us, irq_to_ready_us, go_irq_us;
} phon_graph_eq_wait_t;

typedef struct {
    phon_graph_event_wait_t wait;
    uint16_t function_us;
    uint8_t entries;
    uint8_t without_pend;
} phon_graph_src_wait_t;

typedef struct {
    uint32_t peer;
    uint32_t ready_us;
    uint16_t ready_out, blocked_out;
    uint8_t priority, last_blocked_state;
} phon_graph_switch_t;

typedef struct {
    uint32_t begin_ticks;
    uint32_t end_ticks;
    uint32_t wait_ticks;
    uint32_t submit_to_resume_ticks;
    uint32_t run_ticks;
    uint32_t dispatched_ticks[2];
    uint32_t stage_ticks[PHON_GRAPH_STAGE_COUNT];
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
    phon_graph_eq_wait_t eq_wait;
    phon_graph_src_wait_t src_wait;
    phon_graph_switch_t switches[2];
} phon_graph_trace_point_t;

typedef struct {
    uint32_t run;
    uint32_t first_zero_ticks;
    unsigned count;
    bool triggered;
    bool sealed;
} phon_graph_trace_status_t;

bool phon_hal_graph_trace_status(phon_graph_trace_status_t *out);
bool phon_hal_graph_trace_read(unsigned index, phon_graph_trace_point_t *out);
const char *phon_hal_graph_task_name(uint32_t peer);

#endif
