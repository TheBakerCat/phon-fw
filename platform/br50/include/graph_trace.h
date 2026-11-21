#ifndef S40_BR50_GRAPH_TRACE_H
#define S40_BR50_GRAPH_TRACE_H

#include <stdint.h>

struct jlstream;

void s40_graph_trace_begin(struct jlstream *stream);
void s40_graph_trace_end(void);
void s40_graph_trace_disarm(void);
void s40_graph_trace_dac(int frames);
void s40_graph_trace_eq(unsigned jobs, uint32_t dma_irq_us, uint32_t post_irq_us);
void s40_graph_trace_pull(unsigned bytes, unsigned rtp);
void s40_graph_trace_rx(uint32_t queued);
void s40_graph_trace_write(unsigned accepted, int requested, int written);
void s40_graph_trace_eq_go(const void *channel);
void s40_graph_trace_eq_irq(const void *channel);

#endif
