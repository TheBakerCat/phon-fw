/* Nonprinting A2DP balance checkpoints. Counts are cumulative modulo 2^32. */
#include "a2dp_balance.h"
#include "audio_diagnostics.h"
#include "audio_profile.h"
#include "graph_trace.h"
#include "jlstream.h"
#include "media/audio_base.h"
#include "system/includes.h"
#include "phon/hal/audio_balance.h"

#define PHON_SYNC_SUBID 28u
#define PHON_BALANCE_POINTS 36u
#define PHON_BALANCE_FIRST_RATE_US 100000u
#define PHON_BALANCE_LATE_RATE_US 250000u

static struct jlstream *g_stream;
static struct stream_node *g_peq;
static volatile phon_audio_balance_counts_t g_counts;
static volatile phon_audio_balance_sample_t g_trace[PHON_BALANCE_POINTS];
static volatile unsigned g_points;
static volatile uint32_t g_version;
static volatile uint32_t g_run;
static uint32_t g_start_ticks;
static uint32_t g_last_us;
static volatile uint32_t g_rx_epoch[3];

static bool recording(void)
{
    return g_stream != NULL && phon_audio_profile_ready();
}

static unsigned sample_bytes(unsigned bit_wide)
{
    switch (bit_wide) {
    case DATA_BIT_WIDE_16BIT: return 2u;
    case DATA_BIT_WIDE_24BIT:
    case DATA_BIT_WIDE_32BIT: return 4u;
    default: return 0u;
    }
}

static unsigned pcm_frames(unsigned bytes, unsigned bit_wide, unsigned channels)
{
    const unsigned stride = sample_bytes(bit_wide) * channels;
    if (stride == 0u || bytes % stride != 0u) {
        ++g_counts.invalid;
        return 0u;
    }
    return bytes / stride;
}

void phon_br50_balance_pcm(enum phon_balance_edge edge, const struct stream_frame *frame,
                          const struct stream_fmt *format)
{
    if (!recording() || frame == NULL) { return; }
    if (format == NULL || frame->offset > frame->len || frame->len > frame->size) {
        ++g_counts.invalid;
        return;
    }
    const unsigned count = pcm_frames(frame->len - frame->offset, frame->bit_wide,
                                      AUDIO_CH_NUM(format->channel_mode));
    switch (edge) {
    case PHON_BALANCE_DECODER:        g_counts.decoder_frames += count; break;
    case PHON_BALANCE_SYNC_OFFERED:   g_counts.sync_offered += count; break;
    case PHON_BALANCE_SYNC_DELIVERED: g_counts.sync_delivered += count; break;
    case PHON_BALANCE_PEQ_IN:         g_counts.peq_in += count; break;
    case PHON_BALANCE_PEQ_OUT:        g_counts.peq_out += count; break;
    }
}

void phon_sync_balance_seen(struct stream_iport *port, uint32_t consumed_bytes,
                           uint32_t produced_bytes, uint32_t bypass)
{
    if (!recording() || port->node->subid != PHON_SYNC_SUBID || port->prev == NULL) { return; }
    const struct stream_fmt *input = &port->prev->fmt;
    const struct stream_fmt *output = bypass ? input : &port->node->oport->fmt;
    g_counts.sync_consumed += pcm_frames(consumed_bytes, input->bit_wide, AUDIO_CH_NUM(input->channel_mode));
    g_counts.sync_produced += pcm_frames(produced_bytes, output->bit_wide, AUDIO_CH_NUM(output->channel_mode));
}

void phon_br50_balance_pull(unsigned bytes, unsigned rtp)
{
    if (!recording()) { return; }
    ++g_counts.pulled_packets;
    g_counts.pulled_bytes += bytes;
    g_counts.pulled_rtp = rtp;
    phon_graph_trace_pull(bytes, rtp);
}

/* RX can produce data before graph startup, so count it for the whole timer session. */
__attribute__((section(".volatile_ram_code")))
void phon_a2dp_rx_packet_seen(uint32_t seq)
{
    if (!phon_audio_profile_ready()) { return; }
    ++g_rx_epoch[0];
    ++g_counts.rx_packets;
    g_counts.rx_sequence = seq;
    __asm__ volatile("csync" ::: "memory");
    ++g_rx_epoch[0];
}

__attribute__((section(".volatile_ram_code")))
void phon_a2dp_rx_capacity_seen(uint32_t queued, uint32_t incoming, uint32_t limit, uint32_t started)
{
    if (!phon_audio_profile_ready()) { return; }
    ++g_rx_epoch[1];
    g_counts.rx_queue_bytes = queued;
    phon_graph_trace_rx(queued);
    g_counts.rx_limit_bytes = limit;
    ++g_counts.rx_capacity_checks;
    if (started != 0u && queued + incoming >= limit) { ++g_counts.rx_backpressure; }
    __asm__ volatile("csync" ::: "memory");
    ++g_rx_epoch[1];
}

__attribute__((section(".volatile_ram_code")))
void phon_a2dp_rx_discard_seen(uint32_t reason)
{
    if (!phon_audio_profile_ready()) { return; }
    ++g_rx_epoch[2];
    if (reason == 1u) { ++g_counts.rx_clear_drops; }
    else if (reason == 2u) { ++g_counts.rx_mute_drops; }
    else if (reason == 3u) { ++g_counts.rx_prunes; }
    __asm__ volatile("csync" ::: "memory");
    ++g_rx_epoch[2];
}

void phon_dac_balance_write(uint8_t scene, int requested, int written)
{
    if (scene != STREAM_SCENE_A2DP || !recording()) { return; }
    ++g_counts.dac_writes;
    if (requested <= 0 || written > requested || dac_hdl.pd == NULL) {
        ++g_counts.invalid;
        return;
    }
    const unsigned bit_wide = dac_hdl.pd->bit_width;
    const unsigned channels = dac_hdl.channel;
    g_counts.dac_requested += pcm_frames((unsigned)requested, bit_wide, channels);
    unsigned accepted = 0u;
    if (written < 0) { ++g_counts.dac_errors; }
    else if (written == 0) { ++g_counts.dac_zero; }
    else {
        if (written < requested) { ++g_counts.dac_partial; }
        accepted = pcm_frames((unsigned)written, bit_wide, channels);
        g_counts.dac_accepted += accepted;
    }
    phon_graph_trace_write(accepted, requested, written);
}

void phon_dac_balance_silence(uint8_t scene, int requested, int written)
{
    if (scene != STREAM_SCENE_A2DP || !recording()) { return; }
    if (written > 0 && written <= requested) { g_counts.dac_silence += (uint32_t)written; }
}

static void record_point(uint32_t elapsed_us, int queued)
{
    const unsigned index = g_points;
    if (index >= PHON_BALANCE_POINTS) { return; }
    for (unsigned attempt = 0u; attempt < 3u; ++attempt) {
        const uint32_t received = g_rx_epoch[0];
        const uint32_t queue = g_rx_epoch[1];
        const uint32_t discarded = g_rx_epoch[2];
        if (((received | queue | discarded) & 1u) != 0u) { continue; }
        const phon_audio_balance_counts_t counts = g_counts;
        __asm__ volatile("csync" ::: "memory");
        if (received != g_rx_epoch[0] || queue != g_rx_epoch[1] || discarded != g_rx_epoch[2]) { continue; }
        g_trace[index] = (phon_audio_balance_sample_t){ .elapsed_us = elapsed_us,
            .dac_queued = queued, .counts = counts };
        __asm__ volatile("csync" ::: "memory");
        g_points = index + 1u;
        g_last_us = elapsed_us;
        return;
    }
}

void phon_br50_balance_begin(struct jlstream *stream)
{
    g_stream = NULL;
    g_peq = NULL;
    if (!phon_audio_profile_ready()) { return; }
    ++g_version;
    g_start_ticks = phon_audio_profile_ticks();
    g_last_us = 0u;
    g_points = 0u;
    ++g_run;
    record_point(0u, -1);
    g_stream = stream;
    __asm__ volatile("csync" ::: "memory");
    ++g_version;
}

void phon_br50_balance_end(void)
{
    g_stream = NULL;
    g_peq = NULL;
}

void phon_br50_balance_bind_peq(struct stream_node *node)
{
    if (recording() && jlstream_for_node(node) == g_stream) { g_peq = node; }
}

bool phon_br50_balance_is_peq(const struct stream_node *node)
{
    return node == g_peq && recording();
}

void phon_br50_balance_point(int queued)
{
    if (!recording() || queued < 0 || g_points >= PHON_BALANCE_POINTS) { return; }
    const uint32_t elapsed_us = (phon_audio_profile_ticks() - g_start_ticks) / 3u;
    const unsigned interval = elapsed_us < 2000000u ? PHON_BALANCE_FIRST_RATE_US : PHON_BALANCE_LATE_RATE_US;
    if (g_points <= 1u || elapsed_us - g_last_us >= interval) { record_point(elapsed_us, queued); }
}

uint32_t phon_hal_audio_balance_run(unsigned *points)
{
    const uint32_t version = g_version;
    const uint32_t run = g_run;
    const unsigned count = g_points;
    if ((version & 1u) != 0u || g_version != version) { return 0u; }
    if (points != NULL) { *points = count; }
    return run;
}

bool phon_hal_audio_balance_read(unsigned index, phon_audio_balance_sample_t *out)
{
    const uint32_t version = g_version;
    if (out == NULL || (version & 1u) != 0u || index >= g_points) { return false; }
    *out = g_trace[index];
    __asm__ volatile("csync" ::: "memory");
    return g_version == version;
}
