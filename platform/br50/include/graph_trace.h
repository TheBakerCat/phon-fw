#ifndef PHON_BR50_GRAPH_TRACE_H
#define PHON_BR50_GRAPH_TRACE_H

#include <stdint.h>

struct jlstream;

void phon_graph_trace_begin(struct jlstream *stream);
void phon_graph_trace_end(void);
void phon_graph_trace_disarm(void);
void phon_graph_trace_dac(int frames);
void phon_graph_trace_eq(unsigned jobs, uint32_t dma_irq_us, uint32_t post_irq_us);
void phon_graph_trace_pull(unsigned bytes, unsigned rtp);
void phon_graph_trace_rx(uint32_t queued);
void phon_graph_trace_write(unsigned accepted, int requested, int written);
void phon_graph_trace_eq_go(const void *channel);
void phon_graph_trace_eq_irq(const void *channel);

#endif
