#ifndef S40_BR50_A2DP_BALANCE_H
#define S40_BR50_A2DP_BALANCE_H

#include <stdbool.h>
#include <stdint.h>

struct jlstream;
struct stream_node;
struct stream_frame;
struct stream_fmt;

enum s40_balance_edge {
    S40_BALANCE_DECODER,
    S40_BALANCE_SYNC_OFFERED,
    S40_BALANCE_SYNC_DELIVERED,
    S40_BALANCE_PEQ_IN,
    S40_BALANCE_PEQ_OUT,
};

void s40_br50_balance_begin(struct jlstream *stream);
void s40_br50_balance_end(void);
void s40_br50_balance_bind_peq(struct stream_node *node);
bool s40_br50_balance_is_peq(const struct stream_node *node);
void s40_br50_balance_pcm(enum s40_balance_edge edge, const struct stream_frame *frame,
                          const struct stream_fmt *format);
void s40_br50_balance_pull(unsigned bytes, unsigned rtp);
void s40_br50_balance_point(int queued);

#endif
