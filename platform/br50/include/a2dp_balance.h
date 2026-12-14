#ifndef PHON_BR50_A2DP_BALANCE_H
#define PHON_BR50_A2DP_BALANCE_H

#include <stdbool.h>
#include <stdint.h>

struct jlstream;
struct stream_node;
struct stream_frame;
struct stream_fmt;

enum phon_balance_edge {
    PHON_BALANCE_DECODER,
    PHON_BALANCE_SYNC_OFFERED,
    PHON_BALANCE_SYNC_DELIVERED,
    PHON_BALANCE_PEQ_IN,
    PHON_BALANCE_PEQ_OUT,
};

void phon_br50_balance_begin(struct jlstream *stream);
void phon_br50_balance_end(void);
void phon_br50_balance_bind_peq(struct stream_node *node);
bool phon_br50_balance_is_peq(const struct stream_node *node);
void phon_br50_balance_pcm(enum phon_balance_edge edge, const struct stream_frame *frame,
                          const struct stream_fmt *format);
void phon_br50_balance_pull(unsigned bytes, unsigned rtp);
void phon_br50_balance_point(int queued);

#endif
