/* A2DP graph lifecycle and 64-frame raised-cosine PEQ transitions. */
#include "peq_internal.h"
#include "audio_fx_chain.h"
#include "a2dp_balance.h"
#include "a2dp_player.h"
#include "graph_trace.h"
#include "audio_diagnostics.h"
#include "audio_profile.h"
#include "media/audio_base.h"
#include "generic/jiffies.h"
#include <string.h>

_Static_assert(PHON_PEQ_SAMPLES * sizeof(int32_t) <= UINT16_MAX,
               "SDK EQ run accepts a 16-bit byte length");

static const uint16_t k_fade[PHON_PEQ_FRAMES] = {
    20, 79, 177, 315, 491, 705, 958, 1247,
    1573, 1935, 2331, 2761, 3224, 3719, 4244, 4799,
    5381, 5990, 6624, 7282, 7961, 8661, 9379, 10114,
    10864, 11628, 12403, 13188, 13980, 14778, 15580, 16384,
    17188, 17990, 18788, 19580, 20365, 21140, 21904, 22654,
    23389, 24107, 24807, 25486, 26144, 26778, 27387, 27969,
    28524, 29049, 29544, 30007, 30437, 30833, 31195, 31521,
    31810, 32063, 32277, 32453, 32591, 32689, 32748, 32768,
};

#ifdef PHON_AUDIO_TRACE
static phon_peq_dac_event_t g_dac_event;
static phon_peq_dac_event_t g_first_dac_event;

static bool read_dac_event(phon_peq_dac_event_t *out, const phon_peq_dac_event_t *event)
{
    if (out == NULL || !g_peq.initialized || os_mutex_pend(&g_peq.mutex, 1) != 0) { return false; }
    *out = *event; os_mutex_post(&g_peq.mutex); return true;
}
bool phon_hal_eq_dac_event(phon_peq_dac_event_t *out) { return read_dac_event(out, &g_dac_event); }
bool phon_hal_eq_dac_first(phon_peq_dac_event_t *out) { return read_dac_event(out, &g_first_dac_event); }
#endif

static void peq_blend(int32_t *pcm, unsigned frames, unsigned active, unsigned next)
{
    for (unsigned i = 0; i < frames; ++i) {
        const unsigned weight = k_fade[g_peq.fade - 1u + i];
        for (unsigned ch = 0; ch < 2u; ++ch) {
            const unsigned pos = 2u * i + ch;
            const int64_t old = g_peq.output[active][pos];
            const int64_t cur = g_peq.output[next][pos];
            pcm[pos] = (int32_t)((old * (32768u - weight) + cur * weight) / 32768);
        }
    }
    g_peq.fade += frames;
    if (g_peq.fade <= PHON_PEQ_FRAMES) { return; }
    g_peq.fade = 0u;
    g_peq.active = next;
    g_peq.prepared = false;
    ++g_peq.crossfades_completed;
    /* Both passes completed, so the previous bank no longer owns live DMA. */
    if (!phon_peq_close_bank(&g_peq.bank[active])) {
        ++g_peq.hardware_failures;
    }
    if (g_peq.has_staged) {
        g_peq.has_staged = false;
        if (g_peq.staged.rate == g_peq.rate) {
            if (phon_peq_open_bank(active, &g_peq.staged)) {
                g_peq.prepared = true;
            } else {
                ++g_peq.hardware_failures;
            }
        }
    }
}

#ifdef PHON_AUDIO_TRACE
static void peq_measure_pcm(phon_eq_pcm_diag_t *meter, const int32_t *pcm, unsigned frames,
                            const int32_t *previous)
{
    const unsigned offsets[] = { 0u, frames / 2u, frames - 1u };
    for (unsigned i = 0u; i < 3u; ++i) {
        if (i != 0u && offsets[i] == offsets[i - 1u]) { continue; }
        for (unsigned ch = 0u; ch < 2u; ++ch) {
            const int32_t value = pcm[2u * offsets[i] + ch];
            const uint32_t peak = value < 0 ? 0u - (uint32_t)value : (uint32_t)value;
            if (peak > meter->peak[ch]) { meter->peak[ch] = peak; }
            if (value <= -8388608 || value >= 8388607) { ++meter->rail_samples[ch]; }
        }
    }
    if (previous == NULL) { return; }
    for (unsigned ch = 0u; ch < 2u; ++ch) {
        const uint32_t step = (pcm[ch] >= previous[ch]) ?
            (uint32_t)pcm[ch] - (uint32_t)previous[ch] :
            (uint32_t)previous[ch] - (uint32_t)pcm[ch];
        if (step > meter->boundary_step[ch]) { meter->boundary_step[ch] = step; }
    }
}
#endif

static void peq_note_peak(const int32_t *pcm, unsigned frames)
{
    const unsigned step = (frames >= 16u) ? (frames >> 4u) : 1u;
    uint32_t pk = 0u, sum = 0u, cnt = 0u;
    for (unsigned i = 0u; i < frames; i += step, ++cnt) {
        int32_t l = pcm[i * 2u], r = pcm[i * 2u + 1u];
        uint32_t ul = (l < 0) ? (0u - (uint32_t)l) : (uint32_t)l, ur = (r < 0) ? (0u - (uint32_t)r) : (uint32_t)r;
        if (ul > 8388607u) { ul = 8388607u; } if (ur > 8388607u) { ur = 8388607u; }
        uint32_t m = (ul > ur) ? ul : ur; if (m > pk) { pk = m; } sum += (ul + ur) >> 1u;
    }
    uint32_t q15 = (cnt > 0u) ? (((sum / cnt) >> 8u) + (pk >> 11u)) : 0u; phon_br50_a2dp_note_pcm_peak(q15 > 32767u ? 32767u : (uint16_t)q15);
}

void phon_peq_process_frame(struct stream_frame *frame, bool balance,
                           struct phon_peq_job_timing *worker)
{
    const unsigned frame_bytes = 2u * sizeof(int32_t);
    if (!g_peq.initialized || g_peq.channels != 2u ||
        frame->bit_wide != DATA_BIT_WIDE_24BIT ||
        frame->len > frame->size || frame->offset >= frame->len ||
        frame->offset % frame_bytes != 0u || frame->len % frame_bytes != 0u ||
        ((uintptr_t)frame->data % sizeof(int32_t)) != 0u) {
        return;
    }
    int32_t *pcm = (int32_t *)&frame->data[frame->offset];
    const unsigned frames = (frame->len - frame->offset) / frame_bytes;
    uint32_t rate = g_peq.graph_started ? g_peq.rate : 0u;
#ifdef PHON_AUDIO_TRACE
    const bool timed = phon_audio_profile_ready();
    const uint32_t lock_start = timed ? phon_audio_profile_ticks() : 0u;
#else
    (void)balance;
#endif
    if (os_mutex_pend(&g_peq.mutex, worker != NULL ? 0 : 1) == 0) {
#ifdef PHON_AUDIO_TRACE
        const uint32_t lock_end = timed ? phon_audio_profile_ticks() : 0u;
#endif
        if (!g_peq.graph_started || g_peq.rate == 0u) {
            os_mutex_post(&g_peq.mutex);
            return;
        }
        rate = g_peq.rate;
        if (g_peq.bank[g_peq.active].config.rate == rate) {
            if (frames > g_peq.max_input_frames) { g_peq.max_input_frames = frames; }
#ifdef PHON_AUDIO_TRACE
            const int dac_before = phon_br50_sample_dac_queue(&g_peq.dac_before);
            phon_br50_dac_trace_pre_peq(dac_before);
            if (balance) {
                phon_br50_balance_point(dac_before);
                phon_graph_trace_dac(dac_before);
            }
#else
            (void)phon_br50_sample_dac_queue(&g_peq.dac_before);
#endif
            if (g_peq.bank[g_peq.active].eq[0] == NULL && !g_peq.prepared && g_peq.fade == 0u) {
                g_peq.frames_processed += frames;
                const int dac_after = phon_br50_sample_dac_queue(&g_peq.dac_after);
#ifdef PHON_AUDIO_TRACE
                if (balance) { phon_graph_trace_dac(dac_after); }
#else
                (void)dac_after;
#endif
            } else {
#ifdef PHON_AUDIO_TRACE
                const unsigned long frame_start = jiffies_usec();
                phon_eq_frame_timing_t timing;
                if (timed) { phon_eq_profile_frame_begin(&timing); }
                const uint32_t prof_start = timed ? phon_audio_profile_ticks() : 0u;
                int32_t last_input[2];
#endif
                for (unsigned at = 0; at < frames && !g_peq.fault; ) {
                    const unsigned remaining = frames - at;
                    const unsigned active = g_peq.active;
                    const unsigned next = active ^ 1u;
                    if (g_peq.fade == 0u && g_peq.prepared &&
                        g_peq.requested.generation != g_peq.bank[active].config.generation &&
                        g_peq.requested.rate == g_peq.rate) {
                        g_peq.fade = 1u;
                    }
                    /* The two banks overlap for exactly the 64 fade frames. */
                    const unsigned limit = g_peq.fade == 0u ? PHON_PEQ_BLOCK_FRAMES :
                                           PHON_PEQ_FRAMES + 1u - g_peq.fade;
                    const unsigned n = remaining < limit ? remaining : limit;
                    const unsigned bytes = n * 2u * sizeof(int32_t);
#ifdef PHON_AUDIO_TRACE
                    const unsigned long started = jiffies_usec();
#endif
                    memcpy(g_peq.input, &pcm[at * 2u], bytes);
                    if (!phon_peq_run_bank(active, bytes) ||
                        (g_peq.fade != 0u && !phon_peq_run_bank(next, bytes))) {
                        g_peq.fault = true;
                        ++g_peq.hardware_failures;
                        break;
                    }
                    if (g_peq.fade == 0u) {
                        memcpy(&pcm[at * 2u], g_peq.output[active], bytes);
                    } else {
                        peq_blend(&pcm[at * 2u], n, active, next);
                    }
#ifdef PHON_AUDIO_TRACE
                    const int work_us = jiffies_usec2offset(started, jiffies_usec());
                    if (work_us >= 0) {
                        if ((uint32_t)work_us > g_peq.peak_us) { g_peq.peak_us = (uint32_t)work_us; }
                        if ((uint32_t)work_us > n * 1000000u / g_peq.rate) { ++g_peq.late_blocks; }
                    } else {
                        ++g_peq.clock_errors;
                    }
                    peq_measure_pcm(&g_peq.pcm_in, g_peq.input, n, at == 0u ? NULL : last_input);
                    peq_measure_pcm(&g_peq.pcm_out, &pcm[at * 2u], n,
                                    at == 0u ? NULL : &pcm[(at - 1u) * 2u]);
                    last_input[0] = g_peq.input[2u * (n - 1u)];
                    last_input[1] = g_peq.input[2u * (n - 1u) + 1u];
                    ++g_peq.measured_blocks;
#endif
                    g_peq.frames_processed += n;
                    at += n;
                }
#ifdef PHON_AUDIO_TRACE
                const int frame_us = jiffies_usec2offset(frame_start, jiffies_usec());
                if (frame_us > 0 && (uint32_t)frame_us > g_peq.frame_peak_us) {
                    g_peq.frame_peak_us = (uint32_t)frame_us;
                }
                const int dac_after = phon_br50_sample_dac_queue(&g_peq.dac_after);
                if (timed) { phon_eq_profile_frame_end(); }
                if (worker != NULL && timed) {
                    *worker = (struct phon_peq_job_timing){ timing.jobs, timing.total.dma_us,
                                                           timing.total.completion_us };
                }
                if (balance && timed) {
                    phon_graph_trace_eq(timing.jobs, timing.total.dma_us, timing.total.completion_us);
                    phon_graph_trace_dac(dac_after);
                }
                if (timed && dac_before != INT_MIN && dac_after != INT_MIN && dac_after <= 0 &&
                    phon_audio_profile_ready()) {
                    const uint32_t end = phon_audio_profile_ticks();
                    const int prof_us = phon_audio_profile_us(prof_start, end);
                    if (prof_us >= 0) {
                        ++g_dac_event.count;
                        g_dac_event.ticks = end;
                        g_dac_event.frame_us = (uint32_t)prof_us;
                        const int lock_us = phon_audio_profile_us(lock_start, lock_end);
                        g_dac_event.lock_us = lock_us < 0 ? UINT32_MAX : (uint32_t)lock_us;
                        g_dac_event.before_frames = dac_before;
                        g_dac_event.after_frames = dac_after;
                        g_dac_event.input_frames = frames;
                        g_dac_event.eq = timing;
                        if (phon_br50_dac_trace_freeze(prof_start, dac_before)) {
                            g_first_dac_event = g_dac_event;
                        }
                    }
                }
#else
                (void)phon_br50_sample_dac_queue(&g_peq.dac_after);
#endif
            }
        }
        os_mutex_post(&g_peq.mutex);
    }
    if (rate != 0u) {
        phon_br50_fx_process_24bit(pcm, frames, rate);
        peq_note_peak(pcm, frames);
    }
}

static void peq_handle_frame(struct stream_iport *iport, struct stream_note *note)
{
    phon_peq_worker_publish(iport, note);
    if (phon_peq_worker_offer(iport, note)) { return; }
    struct stream_frame *frame = jlstream_pull_frame(iport, note);
    if (frame != NULL) {
#ifdef PHON_AUDIO_TRACE
        const bool balance = phon_br50_balance_is_peq(iport->node);
        const struct stream_fmt *input = iport->prev == NULL ? NULL : &iport->prev->fmt;
        if (balance) { phon_br50_balance_pcm(PHON_BALANCE_PEQ_IN, frame, input); }
        phon_peq_process_frame(frame, balance, NULL);
        if (balance) { phon_br50_balance_pcm(PHON_BALANCE_PEQ_OUT, frame, &iport->node->oport->fmt); }
#else
        phon_peq_process_frame(frame, false, NULL);
#endif
        /* jlstream runs the downstream nodes after the adapter returns. */
        jlstream_push_frame(iport->node->oport, frame);
    }
}

static int peq_ioctl(struct stream_iport *iport, int cmd, int arg)
{
    (void)arg;
    if (!g_peq.initialized) { return 0; }
    if (cmd == NODE_IOC_START && iport->prev != NULL) {
        if (os_mutex_pend(&g_peq.mutex, 0) != 0) { return -1; }
#ifdef PHON_AUDIO_TRACE
        phon_br50_balance_bind_peq(iport->node);
        memset(&g_first_dac_event, 0, sizeof(g_first_dac_event));
#endif
        g_peq.rate = iport->prev->fmt.sample_rate;
        g_peq.channels = (uint8_t)(iport->prev->fmt.channel_mode >> 4u);
        if (g_peq.channels == 0u) { g_peq.channels = 2u; }
        g_peq.active = 0u;
        g_peq.fade = 0u;
        g_peq.prepared = false;
        g_peq.has_staged = false;
        g_peq.fault = false;
        g_peq.graph_started = true;
        g_peq.fault = !phon_peq_open_for_rate(g_peq.rate);
        if (g_peq.fault) { ++g_peq.hardware_failures; }
        const uint32_t start_rate = g_peq.rate;
        os_mutex_post(&g_peq.mutex);
        phon_br50_fx_stream_start(start_rate);
    } else if (cmd == NODE_IOC_STOP || cmd == NODE_IOC_SUSPEND) {
        phon_peq_worker_stop(iport);
        if (os_mutex_pend(&g_peq.mutex, 0) != 0) { return -1; }
        g_peq.graph_started = false;
        g_peq.prepared = false;
        g_peq.has_staged = false;
        g_peq.fade = 0u;
        const bool first_closed = phon_peq_close_bank(&g_peq.bank[0]);
        const bool second_closed = phon_peq_close_bank(&g_peq.bank[1]);
        if (!first_closed || !second_closed) {
            g_peq.fault = true;
        }
        os_mutex_post(&g_peq.mutex);
    }
    return 0;
}

/* jlstream calls bind and release unconditionally. STOP owns the EQ handles. */
static int peq_bind(struct stream_node *node, u16 uuid)
{
    (void)node;
    (void)uuid;
    return 0;
}

static void peq_release(struct stream_node *node)
{
    (void)node;
}

REGISTER_STREAM_NODE_ADAPTER(phon_peq_node_adapter) = {
    .uuid = PHON_PEQ_NODE_UUID,
    .bind = peq_bind,
    .ioctl = peq_ioctl,
    .release = peq_release,
    .handle_frame = peq_handle_frame,
    .ability_channel_in = 1 | 2,
    .ability_channel_out = 1 | 2,
};
