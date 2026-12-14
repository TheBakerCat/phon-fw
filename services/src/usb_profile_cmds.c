#include "usb_profile_cmds.h"
#include "phon/hal/audio_profile.h"
#include "phon/hal/audio_balance.h"
#include "phon/hal/graph_trace.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"
#include "phon/services/bt_audio_mgr.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static size_t print_timing(char *out, size_t size, const char *name, const phon_timing_summary_t *timing)
{
    const int n = snprintf(out, size, "%s n=%u mean_us=%u p50_us=%u p99_us=%u max_us=%u total_us=%u invalid=%u\n",
                           name, (unsigned)timing->count, (unsigned)timing->mean_us,
                           (unsigned)timing->p50_us, (unsigned)timing->p99_us,
                           (unsigned)timing->max_us, (unsigned)timing->total_us,
                           (unsigned)timing->invalid);
    return n > 0 && (size_t)n < size ? (size_t)n : size;
}

static void print_eq(char *out, size_t size, bool bench, const phon_eq_profile_t *profile)
{
    const int n = snprintf(out, size, "PEQ %s bands=%u frames=%u mode=%s cores=0x%x work_frames=%u work_us=%u\n",
                           bench ? "bench" : "profile", (unsigned)profile->bands,
                           (unsigned)profile->frames, profile->synchronous ? "sync" : "async",
                           (unsigned)profile->core_mask, (unsigned)profile->work_frames,
                           (unsigned)profile->work_us);
    if (n < 0 || (size_t)n >= size) { return; }
    size_t at = (size_t)n;
    at += print_timing(out + at, size - at, "EQ call", &profile->call);
    at += print_timing(out + at, size - at, "EQ submit", &profile->submit);
    at += print_timing(out + at, size - at, "EQ dma", &profile->dma);
    (void)print_timing(out + at, size - at, "EQ completion", &profile->completion);
}

static void print_ldac(char *out, size_t size, const phon_ldac_profile_t *profile)
{
    const int n = snprintf(out, size, "LDAC profile rate=%u frames=%u cores=0x%x output_calls=%u output_pending=%u\n",
                           (unsigned)profile->sample_rate_hz, (unsigned)profile->pcm_frames,
                           (unsigned)profile->core_mask, (unsigned)profile->output_calls,
                           (unsigned)profile->output_partial);
    if (n < 0 || (size_t)n >= size) { return; }
    size_t at = (size_t)n;
    at += print_timing(out + at, size - at, "LDAC decode", &profile->decode);
    at += print_timing(out + at, size - at, "LDAC header", &profile->header);
    (void)print_timing(out + at, size - at, "LDAC output", &profile->output);
}

static bool audio_busy(void)
{
    return phon_bt_audio_is_streaming() || phon_bt_audio_is_in_call();
}

static void print_balance(char *out, size_t size, const phon_audio_balance_sample_t *point,
                          unsigned run, unsigned index)
{
    const phon_audio_balance_counts_t *c = &point->counts;
    (void)snprintf(out, size,
        "Balance run=%u index=%u elapsed_us=%u queued=%d\n"
        "Balance RX packets=%u seq=%u q_bytes=%u limit=%u checks=%u backpressure=%u clear=%u mute=%u prune=%u\n"
        "Balance pull packets=%u bytes=%u rtp=%u\n"
        "Balance PCM dec=%u offered=%u consumed=%u produced=%u delivered=%u peq_in=%u peq_out=%u\n"
        "Balance DAC requested=%u accepted=%u writes=%u partial=%u zero=%u errors=%u silence=%u invalid=%u\n",
        run, index, (unsigned)point->elapsed_us, (int)point->dac_queued,
        (unsigned)c->rx_packets, (unsigned)c->rx_sequence, (unsigned)c->rx_queue_bytes,
        (unsigned)c->rx_limit_bytes, (unsigned)c->rx_capacity_checks, (unsigned)c->rx_backpressure,
        (unsigned)c->rx_clear_drops, (unsigned)c->rx_mute_drops, (unsigned)c->rx_prunes,
        (unsigned)c->pulled_packets, (unsigned)c->pulled_bytes, (unsigned)c->pulled_rtp,
        (unsigned)c->decoder_frames, (unsigned)c->sync_offered, (unsigned)c->sync_consumed,
        (unsigned)c->sync_produced, (unsigned)c->sync_delivered,
        (unsigned)c->peq_in, (unsigned)c->peq_out,
        (unsigned)c->dac_requested, (unsigned)c->dac_accepted, (unsigned)c->dac_writes,
        (unsigned)c->dac_partial, (unsigned)c->dac_zero, (unsigned)c->dac_errors,
        (unsigned)c->dac_silence, (unsigned)c->invalid);
}

static bool balance_command(const char *cmd, char *out, size_t size, int *result)
{
    unsigned points = 0u;
    if (strcmp(cmd, "a2dp balance") == 0) {
        const uint32_t run = phon_hal_audio_balance_run(&points);
        (void)snprintf(out, size, "Balance run=%u points=%u\n", (unsigned)run, points);
        *result = run != 0u ? PHON_OK : PHON_ERR_STATE;
        return true;
    }
    if (strncmp(cmd, "a2dp balance ", 13u) == 0) {
        char *end;
        const char *value = cmd + 13u;
        const unsigned long index = strtoul(value, &end, 10);
        const uint32_t run = phon_hal_audio_balance_run(&points);
        phon_audio_balance_sample_t point;
        if (end != value && *end == '\0' && index < points &&
            phon_hal_audio_balance_read((unsigned)index, &point) && run == phon_hal_audio_balance_run(NULL)) {
            print_balance(out, size, &point, (unsigned)run, (unsigned)index);
            *result = PHON_OK;
        } else {
            (void)snprintf(out, size, "Balance sample unavailable\n");
            *result = PHON_ERR_STATE;
        }
        return true;
    }
    return false;
}

static void print_dac_profile(char *out, size_t size, const phon_dac_profile_t *p)
{
    (void)snprintf(out, size,
        "DAC profile run=%u rate=%u len_reg=%u pns=%u hw_protect_ms=%d irq_points=%u\n"
        "DAC attr seen=%u delay_ms=%u protect_ms=%u mode=%u\n"
        "DAC channel_start seen=%u queued=%u pns=%u prepare_points=%u delay_points=%u start_points=%u\n"
        "DAC before_peq n=%u min=%u p50_upper=%u max=%u\n"
        "DAC after_full_write n=%u min=%u p50_upper=%u max=%u\n"
        "DAC trace start=%u history=%u frozen=%u\n",
        (unsigned)p->run, (unsigned)p->rate_hz, (unsigned)p->ring_len, (unsigned)p->pns,
        (int)p->hw_protect_ms, (unsigned)p->irq_points, (unsigned)p->attr_seen,
        (unsigned)p->delay_ms, (unsigned)p->protect_ms, (unsigned)p->write_mode,
        (unsigned)p->start_seen, (unsigned)p->start_queued, (unsigned)p->start_pns,
        (unsigned)p->prepare_points, (unsigned)p->delay_points, (unsigned)p->start_points,
        (unsigned)p->before_peq.samples, (unsigned)p->before_peq.min_frames,
        (unsigned)p->before_peq.median_frames, (unsigned)p->before_peq.max_frames,
        (unsigned)p->after_write.samples, (unsigned)p->after_write.min_frames,
        (unsigned)p->after_write.median_frames, (unsigned)p->after_write.max_frames,
        (unsigned)p->startup_count, (unsigned)p->history_count, (unsigned)p->frozen);
}

static void print_peq_event(char *out, size_t size, const phon_peq_dac_event_t *event)
{
    const phon_eq_job_timing_t *total = &event->eq.total;
    const phon_eq_job_timing_t *slowest = &event->eq.slowest;
    (void)snprintf(out, size,
        "PEQ zero count=%u ticks=%u now_ticks=%u frames=%d/%d frame_us=%u lock_us=%u input_frames=%u\n"
        "PEQ zero EQ jobs=%u invalid=%u eq_frames=%u call_us=%u pre_us=%u dma_irq_us=%u post_us=%u\n"
        "PEQ zero slowest frames=%u call_us=%u pre_us=%u dma_irq_us=%u post_us=%u\n",
        (unsigned)event->count, (unsigned)event->ticks, (unsigned)phon_hal_audio_profile_counter(),
        (int)event->before_frames, (int)event->after_frames, (unsigned)event->frame_us, (unsigned)event->lock_us,
        (unsigned)event->input_frames, (unsigned)event->eq.jobs, (unsigned)event->eq.invalid_jobs,
        (unsigned)total->frames, (unsigned)total->call_us, (unsigned)total->submit_us,
        (unsigned)total->dma_us, (unsigned)total->completion_us, (unsigned)slowest->frames,
        (unsigned)slowest->call_us, (unsigned)slowest->submit_us, (unsigned)slowest->dma_us,
        (unsigned)slowest->completion_us);
}

static size_t print_eq_wait(char *out, size_t size, const char *name, const phon_graph_eq_wait_t *p)
{
    const phon_graph_event_wait_t *w = &p->wait;
    const int n = snprintf(out, size,
        "Wait %s n=%u queued=%u parked=%u ready=%u dispatch=%u fast=%u err=%u mutex_us=%u pend_us=%u blocked_us=%u go_irq_us=%u irq_ready_us=%u ready_dispatch_us=%u\n",
        name, (unsigned)w->calls, (unsigned)w->queued, (unsigned)w->parked, (unsigned)w->readied,
        (unsigned)w->dispatched, (unsigned)w->fast, (unsigned)w->errors,
        (unsigned)p->mutex_us, (unsigned)w->pend_us, (unsigned)w->blocked_us,
        (unsigned)p->go_irq_us, (unsigned)p->irq_to_ready_us, (unsigned)w->ready_to_dispatch_us);
    return n > 0 && (size_t)n < size ? (size_t)n : size;
}

static void print_graph_waits(char *out, size_t size, unsigned run, unsigned index,
                              const phon_graph_trace_point_t *p)
{
    const int n = snprintf(out, size, "Wait run=%u index=%u ticks=%u/%u flags=%x\n",
        run, index, (unsigned)p->begin_ticks, (unsigned)p->end_ticks, (unsigned)p->flags);
    if (n < 0 || (size_t)n >= size) { return; }
    size_t at = (size_t)n;
    at += print_eq_wait(out + at, size - at, "peq", &p->eq_wait);
    const phon_graph_src_wait_t *src = &p->src_wait;
    const phon_graph_event_wait_t *w = &src->wait;
    const int src_len = snprintf(out + at, size - at,
        "Wait src fn=%u no_pend=%u n=%u queued=%u parked=%u ready=%u dispatch=%u fast=%u err=%u fn_us=%u pend_us=%u blocked_us=%u ready_dispatch_us=%u\n",
        (unsigned)src->entries, (unsigned)src->without_pend, (unsigned)w->calls, (unsigned)w->queued,
        (unsigned)w->parked, (unsigned)w->readied, (unsigned)w->dispatched, (unsigned)w->fast,
        (unsigned)w->errors, (unsigned)src->function_us, (unsigned)w->pend_us,
        (unsigned)w->blocked_us, (unsigned)w->ready_to_dispatch_us);
    if (src_len < 0 || (size_t)src_len >= size - at) { return; }
    at += (size_t)src_len;
    for (unsigned cpu = 0u; cpu < 2u && at < size; ++cpu) {
        const phon_graph_switch_t *s = &p->switches[cpu];
        const int written = snprintf(out + at, size - at,
            "Switch cpu=%u ready_out=%u blocked_out=%u ready_us=%u peer=0x%08x name=%s prio=%u blocked_state=%02x\n",
            cpu, (unsigned)s->ready_out, (unsigned)s->blocked_out, (unsigned)s->ready_us,
            (unsigned)s->peer, phon_hal_graph_task_name(s->peer), (unsigned)s->priority,
            (unsigned)s->last_blocked_state);
        if (written < 0 || (size_t)written >= size - at) { break; }
        at += (size_t)written;
    }
}

static int graph_trace_command(const char *arg, bool waits, char *out, size_t size)
{
    phon_graph_trace_status_t state;
    if (!phon_hal_graph_trace_status(&state)) {
        (void)snprintf(out, size, "Graph trace unavailable\n");
        return PHON_ERR_STATE;
    }
    if (*arg == '\0') {
        (void)snprintf(out, size, "Graph trace run=%u points=%u trigger=%u zero_ticks=%u sealed=%u\n",
                       (unsigned)state.run, state.count, (unsigned)state.triggered,
                       (unsigned)state.first_zero_ticks, (unsigned)state.sealed);
        return PHON_OK;
    }
    char *end;
    const unsigned long index = strtoul(arg + 1, &end, 10);
    phon_graph_trace_point_t p;
    if (end == arg + 1 || *end != '\0' || index >= state.count ||
        !phon_hal_graph_trace_read((unsigned)index, &p)) {
        (void)snprintf(out, size, "Graph sample unavailable\n");
        return PHON_ERR_STATE;
    }
    if (waits) {
        print_graph_waits(out, size, (unsigned)state.run, (unsigned)index, &p);
        return PHON_OK;
    }
    const uint32_t *t = p.stage_ticks;
    (void)snprintf(out, size,
        "Graph %u %lu ticks=%u/%u wait=%u post_resume=%u run=%u dispatch=%u/%u core=%u/%u n=%u flags=%x\n"
        "Nodes src=%u dec=%u plc=%u sync=%u src_inner=%u vol=%u cvt=%u mix=%u peq=%u lim=%u dac=%u other=%u\n"
        "Flow rx=%u pull=%u/%u rtp=%u accepted=%u q=%u/%u short=%u zero=%u\n"
        "Wake n=%u err=%u cores=%x no_data=%u sleep=%u source=%u/%u/%u/%u/%u/%u\n"
        "EQ n=%u dma_irq=%u post_irq=%u\n",
        (unsigned)state.run, index, (unsigned)p.begin_ticks, (unsigned)p.end_ticks,
        (unsigned)p.wait_ticks, (unsigned)p.submit_to_resume_ticks, (unsigned)p.run_ticks,
        (unsigned)p.dispatched_ticks[0], (unsigned)p.dispatched_ticks[1],
        (unsigned)p.core_first, (unsigned)p.core_last, (unsigned)p.iterations, (unsigned)p.flags,
        (unsigned)t[PHON_GRAPH_SOURCE], (unsigned)t[PHON_GRAPH_DECODER], (unsigned)t[PHON_GRAPH_PLC],
        (unsigned)t[PHON_GRAPH_SYNC], (unsigned)t[PHON_GRAPH_SRC], (unsigned)t[PHON_GRAPH_VOLUME],
        (unsigned)t[PHON_GRAPH_CONVERT], (unsigned)t[PHON_GRAPH_MIXER],
        (unsigned)t[PHON_GRAPH_PEQ], (unsigned)t[PHON_GRAPH_LIMITER], (unsigned)t[PHON_GRAPH_DAC],
        (unsigned)t[PHON_GRAPH_OTHER], (unsigned)p.rx_bytes, (unsigned)p.pulled_packets,
        (unsigned)p.pulled_bytes, (unsigned)p.rtp, (unsigned)p.dac_accepted,
        (unsigned)p.dac_min, (unsigned)p.dac_last, (unsigned)p.partial_writes, (unsigned)p.zero_writes,
        (unsigned)p.notification_count, (unsigned)p.notification_errors, (unsigned)p.notification_core_mask,
        (unsigned)p.source_empty, (unsigned)p.source_gate, (unsigned)p.source_results[0],
        (unsigned)p.source_results[1], (unsigned)p.source_results[2], (unsigned)p.source_results[3],
        (unsigned)p.source_results[4], (unsigned)p.source_results[5],
        (unsigned)p.eq_jobs, (unsigned)p.eq_dma_irq_ticks, (unsigned)p.eq_post_irq_ticks);
    return PHON_OK;
}

bool phon_usb_profile_command(const char *cmd, char *out, size_t size, int *result)
{
    const bool waits = strncmp(cmd, "a2dp waits ", 11u) == 0;
    if (waits || (strncmp(cmd, "a2dp trace", 10u) == 0 && (cmd[10] == '\0' || cmd[10] == ' '))) {
        *result = graph_trace_command(cmd + 10u, waits, out, size);
        return true;
    }
    if (strncmp(cmd, "a2dp balance", 12u) == 0 &&
        balance_command(cmd, out, size, result)) { return true; }
    const bool start = strcmp(cmd, "audio profile start") == 0;
    if (start || strcmp(cmd, "audio profile stop") == 0) {
        *result = start && audio_busy() ? PHON_ERR_BUSY : phon_hal_audio_profile_set_enabled(start);
        uint32_t check_ticks = 0u;
        uint32_t check_ms = 0u;
        if (start && *result == PHON_OK) {
            const uint32_t ms = phon_hal_uptime_ms();
            const uint32_t ticks = phon_hal_audio_profile_counter();
            phon_hal_delay_ms(80u);
            check_ticks = phon_hal_audio_profile_counter() - ticks;
            check_ms = phon_hal_uptime_ms() - ms;
        }
        (void)snprintf(out, size, "Audio profile enabled=%u rc=%d check_ticks=%u check_ms=%u\n",
                       (unsigned)phon_hal_audio_profile_enabled(), *result,
                       (unsigned)check_ticks, (unsigned)check_ms);
        return true;
    }
    const bool first = strcmp(cmd, "peq dac first") == 0;
    if (first || strcmp(cmd, "peq dac event") == 0) {
        phon_peq_dac_event_t event;
        const bool available = first ? phon_hal_eq_dac_first(&event) : phon_hal_eq_dac_event(&event);
        *result = available ? PHON_OK : PHON_ERR_STATE;
        if (*result == PHON_OK) {
            print_peq_event(out, size, &event);
        } else {
            (void)snprintf(out, size, "PEQ zero unavailable\n");
        }
        return true;
    }
    if (strcmp(cmd, "a2dp dac profile") == 0) {
        phon_dac_profile_t profile;
        *result = phon_hal_dac_profile(&profile) ? PHON_OK : PHON_ERR_STATE;
        if (*result == PHON_OK) { print_dac_profile(out, size, &profile); }
        else { (void)snprintf(out, size, "DAC profile unavailable\n"); }
        return true;
    }
    if (strncmp(cmd, "a2dp dac trace ", 15u) == 0) {
        const char *kind = cmd + 15u;
        const bool startup = strncmp(kind, "start ", 6u) == 0;
        const bool history = strncmp(kind, "history ", 8u) == 0;
        const char *value = kind + (startup ? 6u : history ? 8u : 0u);
        char *end;
        const unsigned long index = strtoul(value, &end, 10);
        phon_dac_trace_point_t point;
        *result = PHON_ERR_ARG;
        if ((startup || history) && end != value && *end == '\0' && index < 40u &&
            phon_hal_dac_trace(startup, (unsigned)index, &point)) {
            *result = PHON_OK;
            (void)snprintf(out, size, "DAC trace %s index=%u elapsed_ms=%u frames=%u\n",
                           startup ? "start" : "history", (unsigned)index,
                           (unsigned)point.elapsed_ms, (unsigned)point.frames);
        } else {
            (void)snprintf(out, size, "DAC trace unavailable\n");
        }
        return true;
    }
    if (strcmp(cmd, "peq clock") == 0) {
        phon_eq_clock_diag_t clock;
        *result = phon_hal_eq_clock_diag(&clock) ? PHON_OK : PHON_ERR_NOSUP;
        if (*result == PHON_OK) {
            (void)snprintf(out, size, "EQ clock sys_hz=%u hsb_hz=%u eq_hz=%u hsb_sel=0x%08x hsb_div=0x%08x\n",
                           (unsigned)clock.sys_hz, (unsigned)clock.hsb_hz, (unsigned)clock.eq_hz,
                           (unsigned)clock.hsb_sel, (unsigned)clock.hsb_div);
        } else {
            (void)snprintf(out, size, "EQ clock unavailable\n");
        }
        return true;
    }
    if (strcmp(cmd, "ldac profile") == 0) {
        phon_ldac_profile_t profile;
        *result = phon_hal_ldac_profile(&profile) ? PHON_OK : PHON_ERR_STATE;
        if (*result == PHON_OK) { print_ldac(out, size, &profile); }
        else { (void)snprintf(out, size, "LDAC profile unavailable\n"); }
        return true;
    }
    const bool bench = strncmp(cmd, "peq bench ", 10u) == 0;
    if (bench || strncmp(cmd, "peq profile ", 12u) == 0) {
        const char *value = cmd + (bench ? 10u : 12u);
        char *tail;
        const unsigned long bands = strtoul(value, &tail, 10);
        phon_eq_profile_t profile;
        if (tail == value || *tail != '\0' ||
            (bands != 16u && bands != 20u && bands != 24u && bands != 32u && bands != 64u)) {
            *result = PHON_ERR_ARG;
        } else if (bench) {
            *result = audio_busy() ? PHON_ERR_BUSY : phon_hal_eq_bench((unsigned)bands, &profile);
        } else {
            *result = phon_hal_eq_profile((unsigned)bands, &profile) ? PHON_OK : PHON_ERR_STATE;
        }
        if (*result == PHON_OK) { print_eq(out, size, bench, &profile); }
        else { (void)snprintf(out, size, "PEQ profile rc=%d\n", *result); }
        return true;
    }
    return false;
}
